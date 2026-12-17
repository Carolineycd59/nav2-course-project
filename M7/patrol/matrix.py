"""Run fresh Nav2 loopback patrols. Never reuse or delete an existing trial."""
import argparse, concurrent.futures, hashlib, json, os, signal, subprocess as sp, time, traceback
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[2]
os.chdir(ROOT)
parser=argparse.ArgumentParser()
parser.add_argument('--out',type=Path,required=True)
parser.add_argument('--profile',type=Path,default=Path('profiles/example_student_profile.yaml'))
parser.add_argument('--base-domain',type=int,default=71)
parser.add_argument('--jobs',type=int,choices=[1,2,3,4],default=1)
parser.add_argument('--only',nargs='*',help='e.g. normal/v1/run_1 keepout/v2/run_2')
parser.add_argument('--bottleneck-only',action='store_true',help='run only the six V3 trials')
parser.add_argument('--ablation',action='store_true',help='V2, V3 and uncapped on a normal map, 3 repeats')
a=parser.parse_args()
if a.ablation and a.bottleneck_only:
    parser.error('choose a single experiment')
a.out=a.out.resolve()
profile=yaml.safe_load(a.profile.read_text())
pkg=Path('src/njnu_nav2_course_project/njnu_nav2_course_project')
def stop(proc):
    if proc is None: return
    for sig,delay in [(signal.SIGINT,8),(signal.SIGTERM,4),(signal.SIGKILL,2)]:
        try: os.killpg(proc.pid,sig)
        except ProcessLookupError: break
        try: proc.wait(timeout=delay)
        except sp.TimeoutExpired: continue
        time.sleep(.4)
def info(*args):
    print(time.strftime('%F %T'),*args,flush=True)
def run(job):
    i,scene,algo,rep=job
    rel=f'{scene}/{algo}/run_{rep}'
    d=a.out/rel
    d.mkdir(parents=True,exist_ok=False)
    domain=str(a.base_domain+i)
    env=dict(os.environ,ROS_DOMAIN_ID=domain,ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        ROS_LOG_DIR=str(d/'ros'),ROS_HOME=str(d/'ros_home'),OPENBLAS_NUM_THREADS='1',
        NJNU_PATROL_OUT_ROOT=str(d))
    for key in ['NJNU_ROUTE_MAP','NJNU_ROUTE_MODE','ROS_LOCALHOST_ONLY','ROS_DISCOVERY_SERVER','ROS_STATIC_PEERS']:
        env.pop(key,None)
    if algo=='v3': env['NJNU_ROUTE_MODE']='bottleneck'
    if algo=='uncapped': env['NJNU_ROUTE_MODE']='uncapped'
    if algo in ('v2','v3','uncapped'): env['NJNU_ROUTE_MAP']=str(ROOT/'maps/course_map.yaml')
    (d/'ros').mkdir()
    nav=['bash','scripts/run_nav2.sh','--profile',str(a.profile),'--planner',profile['planner_pair'][0],
         '--controller',profile['controller_pair'][0],'--no-rviz']
    if scene=='keepout': nav+=['--keepout',profile['keepout_mask']]
    patrol=['bash','scripts/run_patrol.sh',str(a.profile),'-p','route_method:='+('given' if algo=='given' else 'student'),'-p','recovery_policy:=baseline']
    files=[a.profile,Path('config/waypoint_catalog.yaml'),Path('maps/course_map.yaml'),Path('maps/course_map.pgm'),pkg/'student_extensions.py',pkg/'route_cost.py',pkg/'patrol_manager.py',pkg/'bottleneck.py',Path(profile['keepout_mask']),Path(profile['keepout_mask']).with_suffix('.pgm')]
    meta=dict(ros_domain_id=domain,scene=scene,algo=algo,rep=rep,nav=nav,patrol=patrol,profile=profile,
              map_for_optimizer=env.get('NJNU_ROUTE_MAP'),mode=env.get('NJNU_ROUTE_MODE'),sha256={str(f):hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    (d/'run.json').write_text(json.dumps(meta,indent=2))
    n=t=p=None
    def spawn(cmd,file):
        with (d/file).open('w') as log:
            return sp.Popen(cmd,env=env,stdout=log,stderr=sp.STDOUT,start_new_session=True)
    try:
        info('BEGIN',rel,domain)
        start=time.monotonic()
        n=spawn(nav,'nav.log')
        while True:
            time.sleep(.5)
            if n.poll() is not None or time.monotonic()-start>70: raise RuntimeError('Nav2 readiness')
            log=(d/'nav.log').read_text(errors='replace')
            active=any('lifecycle_manager_navigation' in line and 'Managed nodes are active' in line for line in log.splitlines())
            mask=all(any(k+'_costmap.' in line and 'Received filter mask from' in line for line in log.splitlines()) for k in ('local','global'))
            if active and (mask==(scene=='keepout')): break
        raw=Path(log.splitlines()[0])
        if raw.is_file() and raw.name.endswith('_params.yaml'):
            (d/'runtime.yaml').write_bytes(raw.read_bytes())
        t=spawn(['python3','M7/patrol/track.py',str(d/'poses.csv')],'track.log')
        time.sleep(max(3,13-(time.monotonic()-start)))
        if t.poll() is not None or not (d/'poses.csv').exists(): raise RuntimeError('TF recorder failed')
        rows=(d/'poses.csv').read_text().splitlines()
        home=yaml.safe_load(Path('config/waypoint_catalog.yaml').read_text())['waypoints']['HOME']
        if len(rows)<3 or any(abs(float(v)-home[k])>.02 for v,k in zip(rows[-1].split(',')[2:4],('x','y'))):
            raise RuntimeError('HOME TF not ready')
        info('ACTIVE',rel,rows[-1])
        p=spawn(patrol,'patrol.log')
        rc=p.wait(timeout=180+profile['timeout_sec']*(1+len(profile['waypoint_ids'])*(profile['max_retries']+1)))
        if rc: raise RuntimeError(f'patrol rc={rc}')
        f,=d.glob('*/summary.json')
        x=json.loads(f.read_text())
        if algo in ('v2','v3','uncapped') and json.dumps({'version':algo})[1:-1] not in (d/'patrol.log').read_text(): raise RuntimeError('optimizer fallback')
        info('DONE',rel,x['success_count'],x['returned_home'],x['navigation_time_sec'])
        return True
    except Exception:
        (d/'error.txt').write_text(traceback.format_exc())
        info('ERROR',rel,traceback.format_exc())
        return False
    finally:
        for proc in (p,t,n): stop(proc)
jobs=[]
for rep in [1,2,3]:
    for scene in (['normal','keepout'] if rep!=2 else ['keepout','normal']):
        for j in range(3):
            algo=['given','v1','v2'][(j+rep-1)%3]
            ix=len(jobs)
            jobs.append((ix,scene,algo,rep))
if a.bottleneck_only:
    jobs=[(i,s,'v3',i//2+1) for i,s in enumerate(['normal','keepout','keepout','normal','normal','keepout'])]
if a.ablation:
    methods=['v2','v3','uncapped']
    jobs=[(i,'normal',methods[(i+i//3)%3],i//3+1) for i in range(9)]
if a.only: jobs=[job for job in jobs if '%s/%s/run_%s'%job[1:] in a.only]
assert jobs and 0<=a.base_domain<=101-max(j[0] for j in jobs)
assert all(not (a.out/f'{s}/{m}/run_{r}').exists() for i,s,m,r in jobs), 'use a new output dir'
with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as pool:
    outcomes=list(pool.map(run,jobs))
info('FINISHED',sum(outcomes),'of',len(outcomes))
raise SystemExit(0 if all(outcomes) else 1)
