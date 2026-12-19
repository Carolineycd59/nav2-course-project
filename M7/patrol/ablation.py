"""Rebuild the TEST2456 tables from the nine Nav2 trials and verify inputs."""
import argparse
import csv
import hashlib
import itertools
import json
from pathlib import Path
import statistics as st
import sys
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/njnu_nav2_course_project'))
from njnu_nav2_course_project import route_cost, bottleneck
from njnu_nav2_course_project.waypoint_loader import select_waypoints

MODES = {'v2': None, 'v3': 'bottleneck', 'uncapped': 'uncapped'}


def save(folder, name, items):
    with (folder/name).open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(items[0]), lineterminator='\n')
        w.writeheader()
        w.writerows(items)


def summarize(folder):
    profile = yaml.safe_load((ROOT/'profiles/test_2456.yaml').read_text())
    h, points = select_waypoints(ROOT/'config/waypoint_catalog.yaml',profile['waypoint_ids'])
    model = route_cost.build_cost_model(h, points, 'time', ROOT/'maps/course_map.yaml')
    permutations = {}
    for order in itertools.permutations(range(1,5)):
        route = tuple(model.nodes[k].name for k in order)
        permutations[route] = bottleneck.evaluate(model.costs, order)
    best = min(r[0] for r in permutations.values())
    runs, legs, groups = [], [], []
    for method, mode in MODES.items():
        for rep in (1,2,3):
            d = folder / 'normal' / method / f'run_{rep}'
            meta = json.loads((d/'run.json').read_text())
            assert not (d/'error.txt').exists() and meta['profile']==profile
            assert (meta['scene'],meta['algo'],meta['mode'],meta['rep'])==('normal',method,mode,rep)
            for path, digest in meta['sha256'].items():
                assert hashlib.sha256((ROOT/path).read_bytes()).hexdigest()==digest, path
            params = yaml.safe_load((d/'runtime.yaml').read_text())
            planner = params['planner_server']['ros__parameters']['GridBased']
            controller = params['controller_server']['ros__parameters']['FollowPath']
            assert planner['plugin'].endswith('NavfnPlanner') and not planner['use_astar']
            assert controller['plugin'].endswith('DWBLocalPlanner') and controller['max_vel_x']==.32
            nav = (d/'nav.log').read_text(errors='replace')
            assert 'keepout=disabled' in nav and 'Received filter mask' not in nav
            log = (d/'patrol.log').read_text()
            choice, = [json.loads(l.split(' ',1)[1]) for l in log.splitlines() if l.startswith('[route_cost] {')]
            order = tuple(choice['order'])
            total, peak, estimates = permutations[order]
            assert choice['version']==method and abs(total-choice['model']['cost']) < 1e-6
            if method=='v2':
                # For this particular set the V2 heuristic finds the exact minimum.
                assert abs(total-best)<1e-6
            else:
                cap = 1.1*best if method=='v3' else float('inf')
                assert (peak,total)==min((p,t) for t,p,_ in permutations.values() if t<=cap+1e-9)
                assert choice['model']['slack']==(.1 if method=='v3' else None)
            f, = d.glob('*/summary.json')
            summary = json.loads(f.read_text())
            with (f.parent/'goal_records.csv').open(encoding='utf-8-sig') as infile:
                records = list(csv.DictReader(infile))
            assert tuple(dict.fromkeys(r['name'] for r in records))==order+('HOME',)
            assert summary['returned_home']==(records[-1]['status']=='SUCCEEDED')
            assert summary['success_count']==sum(r['status']=='SUCCEEDED' for r in records[:-1])
            events = [json.loads(l) for l in (f.parent/'recovery_events.jsonl').read_text().splitlines() if l]
            assert [e['effective_action'] for e in events]==[r['decision'] for r in records[:-1] if r['status']!='SUCCEEDED']
            assert abs(sum(float(r['nav_time_sec']) for r in records)-summary['navigation_time_sec'])<1e-5
            x = np.loadtxt(d/'poses.csv', skiprows=1,delimiter=',')
            x = x[(x[:,0]>=summary['started_at']) & (x[:,0]<=summary['finished_at'])]
            assert len(x)>100 and np.linalg.norm(x[0,2:4]-[h.x,h.y])<.02
            length = np.linalg.norm(np.diff(x[:,2:4],axis=0),axis=1).sum()
            actual = []
            for src,dst,pred in zip(('HOME',)+order, order+('HOME',), estimates):
                attempts = [r for r in records if r['name']==dst]
                actual.append(sum(float(r['nav_time_sec']) for r in attempts))
                legs.append(dict(method=method,rep=rep,origin=src,goal=dst,estimated_s=round(pred,6),
                                 nav_s=round(actual[-1],6),attempts=len(attempts),status=attempts[-1]['status']))
            runs.append(dict(method=method,rep=rep,domain=meta['ros_domain_id'],order='-'.join(order),
                             estimate_s=round(total,6),estimate_peak_s=round(peak,6),nav_s=summary['navigation_time_sec'],
                             peak_s=round(max(actual),6),task_s=summary['task_time_sec'],distance_m=round(length,6),
                             goals=summary['success_count'],home=summary['returned_home'],retries=summary['recoveries'],
                             skips=summary['skipped'],tf_samples=len(x),max_gap_s=round(np.diff(x[:,0]).max(),5)))
        part = runs[-3:]
        assert len({r['order'] for r in part})==1
        group = dict(method=method,order=part[0]['order'],n=len(part))
        for k in ('goals','home','retries','skips'):
            group[k] = sum(r[k] for r in part)
        for k in ('estimate_s','estimate_peak_s','nav_s','peak_s','task_s','distance_m'):
            values = [r[k] for r in part]
            group[k] = round(st.mean(values),6)
            if not k.startswith('estimate'):
                group[k+'_sd'] = round(st.stdev(values),6)
        groups.append(group)
        print(group)
    assert len({r['domain'] for r in runs})==len(runs)==9
    save(folder,'summary.csv',groups)
    save(folder,'runs.csv',runs)
    save(folder,'legs.csv',legs)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',nargs='?',type=Path,default=ROOT/'M7/patrol/results/ablation')
    summarize(parser.parse_args().folder)
