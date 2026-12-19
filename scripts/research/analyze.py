"""Recompute evidence from raw data. Run in the project root; no ROS needed."""
from pathlib import Path
import csv, json, math, itertools, os, statistics as st, argparse, hashlib
from collections import Counter
import numpy as np
from PIL import Image
ROOT=Path(__file__).resolve().parents[2]
os.chdir(ROOT)
out=Path('results/analysis')
out.mkdir(exist_ok=True,parents=True)

def rows(path):
    with Path(path).open(encoding='utf-8-sig') as f: return list(csv.DictReader(f))
def js(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))
def lines(path):
    return [json.loads(x) for x in Path(path).read_text(encoding='utf-8').splitlines() if x]
def save(name,items):
    folder = out
    if name.removeprefix('transfer_') in ('SUMMARY_MASTER', 'patrol', 'attempts'):
        folder = ROOT / 'M7/patrol/analysis'
    folder.mkdir(parents=True, exist_ok=True)
    with (folder/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(items[0]),lineterminator='\n'); wr.writeheader(); wr.writerows(items)
def stats(dataset,keys):
    result={}
    for k in keys:
        v=[float(row[k]) for row in dataset]
        result[k]=round(st.mean(v),6)
        result[k+'_sd']=round(st.stdev(v),6) if len(v)>1 else ''
    return result

def localization():
    root=Path('results/M2/localization'); truth=np.load(root/'truth.npz'); times=truth['stamps']
    estimates=[]; samples=[]
    for f in [root/'historical.csv',*sorted((root/'replays').glob('*/estimates.csv'))]:
        name='historical' if f.name=='historical.csv' else f.parent.name
        src=rows(f); matched=[]
        for r in src:
            stamp=int(r['source_ns']); i=np.argmin(abs(times-stamp))
            delta=abs(stamp-times[i])*1e-9
            if delta>.1: continue
            x,y,a=truth['gt'][i]
            pe=math.hypot(float(r['x'])-x,float(r['y'])-y)
            err=float(r['yaw'])-a
            angle=math.degrees(math.atan2(math.sin(err),math.cos(err)))
            matched.append(dict(run=name,t_s=(stamp-times[0])*1e-9,delta_s=delta,e_m=pe,e_deg=angle,
                        x_true=x,y_true=y,yaw_true=a,**r))
        k=next((i+5 for i in range(len(matched)-4) if all(a['e_m']<.2 and abs(a['e_deg'])<10. for a in matched[i:i+5])),None)
        es=np.array([r['e_m'] for r in matched]); angles=np.array([r['e_deg'] for r in matched])
        estimates.append(dict(run=name,measurements=len(src),matched=len(matched),unmatched=len(src)-len(matched),
               max_dt_s=max(r['delta_s'] for r in matched),pos_rmse_m=np.sqrt(np.mean(es**2)),yaw_rmse_deg=np.sqrt(np.mean(angles**2)),
               max_m=es.max(),last_m=es[-1],first_window_end_1based=k,window_time_s=matched[k-1]['t_s'] if k else '',
               within_both=int(np.sum((es<.20)&(abs(angles)<10))),source=str(f)))
        samples.extend(matched)
    assert len(estimates)==7
    save('localization',estimates); save('localization_series',samples)
    areas=[]
    for p in sorted(Path('results/M2').glob('**/*.pgm')):
        im=np.asarray(Image.open(p)); h,w=im.shape
        assert set(np.unique(im))=={0,205,254}
        areas.append(dict(group=p.stem if p.stem!='map' else p.parent.name,cols=w,rows=h,
            free=int((im==254).sum()),obstacle=int((im==0).sum()),unknown=int((im==205).sum()),
            free_m2=round((im==254).sum()*.05**2,4),unknown_pct=round(100*(im==205).mean(),3),source=str(p)))
    assert len(areas)==5
    save('maps',areas)

def probes():
    for name,f,keys in [('planner','results/M3/planner_probe.csv',['planning_time_sec','path_length_m','pose_count']),
                   ('controller','results/M4/controller_probe.csv',['nav_time_sec','actual_distance_m','planned_path_length_m'])]:
        src=rows(f); dst=[]
        for label in dict.fromkeys(r['label'] for r in src):
            g=[r for r in src if r['label']==label]
            assert sorted(r['rep'] for r in g)==['1','2','3']
            dst.append(dict(label=label,n=len(g),success=sum(r['success']=='True' for r in g),**stats(g,keys),source=f))
        save(name,dst)

def patrol(partial,transfer=False):
    root=Path('M7/patrol/results/transfer' if transfer else 'M7/patrol/results/matrix')
    methods=['given','v1','v2','v3']
    scenes=['normal','keepout']
    design=js('M7/patrol/results/design/model.json')
    if transfer:
        scenes=['normal']
        methods=['v2','v3']
        design={'routes':{}}
    data=[]; segments=[]; groups=[]; missing=[]
    for scene,method,rep in itertools.product(scenes,methods,range(1,4)):
        d=root/scene/method/f'run_{rep}'
        files=list(d.glob('*/summary.json'))
        if not files and partial:
            missing.append(str(d)); continue
        assert len(files)==1 and not (d/'error.txt').exists(),d
        sd=files[0].parent
        s=js(files[0]); meta=js(d/'run.json')
        assert (meta['scene'],meta['algo'],meta['rep'])==(scene,method,rep)
        assert (meta.get("mode")=='bottleneck')==(method=='v3')
        assert bool(meta['map_for_optimizer'])==(method in ('v2','v3'))
        assert meta['profile']['profile_code']==s['profile_code']==('TEST1234' if transfer else 'DEMO001')
        for file,sha in meta['sha256'].items():
            f=Path(file)
            if not transfer and method!='v3' and f.name=='student_extensions.py':f=Path('M7/patrol/history/pre_v3/student_extensions.py')
            elif f.name in ('student_extensions.py','bottleneck.py'):
                # The historical trials used the code before the uncapped arm.
                f=Path('M7/patrol/history/pre_ablation') / f.name
            assert hashlib.sha256(f.read_bytes()).hexdigest()==sha,(d,f)
        gl=rows(sd/'goal_records.csv')
        events=lines(sd/'recovery_events.jsonl'); tasks=lines(sd/'inspection_records.jsonl')
        route=list(dict.fromkeys(r['name'] for r in gl if r['name']!='HOME'))
        assert sorted(route)==sorted(meta['profile']['waypoint_ids'])
        if transfer:
            design['routes'].setdefault(method,route)
        assert route==design['routes'][method] and gl[-1]['name']=='HOME'
        assert s['returned_home']==(gl[-1]['status']=='SUCCEEDED')
        ok=[r['name'] for r in gl[:-1] if r['status']=='SUCCEEDED']
        assert len(ok)==s['success_count']==len(tasks) and ok==[e['waypoint'] for e in tasks]
        assert len(events)==s['recovery_events']
        assert [e['effective_action'] for e in events]==[r['decision'] for r in gl[:-1] if r['status']!='SUCCEEDED']
        assert abs(sum(float(r['nav_time_sec']) for r in gl)-s['navigation_time_sec'])<.00001
        assert abs(sum(float(r['planned_length_m'] or 0) for r in gl)-s['planned_route_length_m'])<.00001
        log=(d/'nav.log').read_text(errors='replace')
        for namespace in ('local','global'):
            mask=any(namespace+'_costmap.' in l and 'Received filter mask from /keepout_filter_mask' in l for l in log.splitlines())
            assert mask==(scene=='keepout'),d
        assert 'planner=navfn_dijkstra controller=dwb' in log
        import yaml
        params=yaml.safe_load((d/'runtime.yaml').read_text())
        planner=params['planner_server']['ros__parameters']['GridBased']
        controller=params['controller_server']['ros__parameters']['FollowPath']
        assert planner['plugin'].endswith('NavfnPlanner') and not planner['use_astar']
        assert controller['plugin'].endswith('DWBLocalPlanner') and controller['max_vel_x']==.32
        changes=(d/'patrol.log').read_text()
        cost_time=0.
        if method in ('v2','v3'):
            md,=[json.loads(z[len('[route_cost] '):]) for z in changes.splitlines() if z.startswith('[route_cost] {')]
            assert md['version']==method and md['order']==route
            cost_time=md['planning_time_sec']
        poses=np.loadtxt(d/'poses.csv',skiprows=1,delimiter=',')
        x=poses[(poses[:,0]>=s['started_at'])&(poses[:,0]<=s['finished_at'])]
        assert len(x)>100 and np.linalg.norm(x[0,2:4]-[-4.7,-3.1])<.02
        path=np.linalg.norm(np.diff(x[:,2:4],axis=0),axis=1)
        # Each pose timestamp is from the logger clock. Avoid interpolating across holes.
        for r in gl:
            pts=x[(x[:,0]>=float(r['start_wall']))&(x[:,0]<=float(r['end_wall']))]
            delta=np.linalg.norm(pts[-1,2:4]-pts[0,2:4]) if len(pts)>1 else 0
            segments.append(dict(scene=scene,method=method,rep=rep,**r,elapsed_s=float(r['end_wall'])-s['started_at'],
                 samples=len(pts),start_x=pts[0,2] if len(pts) else '',start_y=pts[0,3] if len(pts) else '',
                 end_x=pts[-1,2] if len(pts) else '',end_y=pts[-1,3] if len(pts) else '',
                 displacement_m=delta,tf_path_m=np.linalg.norm(np.diff(pts[:,2:4],axis=0),axis=1).sum()))
        data.append(dict(profile=s['profile_code'],scene=scene,method=method,rep=rep,planner='navfn_dijkstra',controller='dwb',
               order='-'.join(route),success_rate=s['success_rate'],success_count=s['success_count'],task_time_sec=s['task_time_sec'],
               navigation_time_sec=s['navigation_time_sec'],path_length_m=round(path.sum(),6),planned_m=s['planned_route_length_m'],
               plan_missing=sum(not r['planned_length_m'] for r in gl),recovery_events=len(events),retries=s['recoveries'],
               skipped=s['skipped'],canceled=sum(r['status']=='CANCELED' for r in gl),failed=sum(r['status']=='FAILED' for r in gl),
               returned_home=s['returned_home'],status=s['mission_status'],extra_metric=s['student_metric_value'],
               cost_builder_s=round(cost_time,6),progress_failures=log.count('Failed to make progress'),
               poses=len(x),max_gap_s=round(np.diff(x[:,0]).max(),4),max_step_m=round(path.max(),4),
               domain=meta['ros_domain_id'],source_dir=str(sd)))
    assert len({r['domain'] for r in data})==len(data)
    for scene,method in itertools.product(scenes,methods):
        g=[r for r in data if (r['scene'],r['method'])==(scene,method)]
        if not g:continue
        groups.append(dict(scene=scene,method=method,n=len(g),goals=sum(r['success_count'] for r in g),assigned=4*len(g),
               full=sum(r['status']=='SUCCEEDED' for r in g),home=sum(r['returned_home'] for r in g),
               **{k:sum(r[k] for r in g) for k in ['canceled','failed','retries','skipped','recovery_events','progress_failures']},
               **stats(g,['success_rate','navigation_time_sec','task_time_sec','path_length_m','planned_m','cost_builder_s'])))
    prefix='transfer_' if transfer else ''
    if not data and partial: return
    save(prefix+'SUMMARY_MASTER',data);save(prefix+'attempts',segments);save(prefix+'patrol',groups)
    print('complete',len(data),'pending',len(missing))
    for a in groups:print(a['scene'],a['method'],a['goals'],a['assigned'],a['home'],a['navigation_time_sec'],a['task_time_sec'],a['path_length_m'],a['canceled'])
if __name__=='__main__':
    args=argparse.ArgumentParser()
    args.add_argument('--partial', action='store_true')
    partial=args.parse_args().partial
    localization(); probes(); patrol(partial); patrol(partial,True)
