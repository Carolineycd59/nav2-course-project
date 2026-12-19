"""Check all 4-of-6 sets without running Nav2, plus 24 orders for the actual profile."""
import csv, itertools, json, os, sys, statistics
from pathlib import Path
import yaml
ROOT=Path(__file__).resolve().parents[2]
os.chdir(ROOT)
sys.path.insert(0,str(ROOT/'src/njnu_nav2_course_project'))
from njnu_nav2_course_project import route_cost as rc, bottleneck as risk
from njnu_nav2_course_project.waypoint_loader import load_catalog
from njnu_nav2_course_project.student_extensions import _nearest_neighbor, _two_opt
def export(f,rows):
    with f.open('w',encoding='utf-8-sig',newline='') as fh:
        w=csv.DictWriter(fh,fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)
def main():
    root=Path('M7/patrol/results/design')
    root.mkdir(parents=True,exist_ok=True)
    h,pts=load_catalog('config/waypoint_catalog.yaml')
    names=yaml.safe_load(Path('profiles/example_student_profile.yaml').read_text())['waypoint_ids']
    assigned=[pts[k] for k in names]
    model=rc.build_cost_model(h,assigned,'time','maps/course_map.yaml')
    def name(r):return '-'.join(model.nodes[k].name for k in r)
    def idx(p):return tuple(model.nodes.index(x) for x in p)
    old=_two_opt(h,_nearest_neighbor(h,assigned))
    new,_=rc.optimize_with_model(model,assigned,old)
    rob,info=risk.optimize(model,assigned,old)
    orders=dict(given=assigned,v1=old,v2=new,v3=rob)
    rows=[]
    for r in itertools.permutations(range(1,5)):
        cost,peak,legs=risk.evaluate(model.costs,r)
        assert abs(rc.tour_cost(model,[model.nodes[i] for i in r])-cost)<1.e-8
        rows.append(dict(method=','.join(k for k,v in orders.items() if idx(v)==r),route=name(r),total_s=cost,
                         max_leg_s=peak,feasible_110=cost<=info['cap']+1e-9,**{f'leg{i+1}_s':v for i,v in enumerate(legs)}))
    rows.sort(key=lambda d:d['total_s'])
    export(root/'all_orders.csv',rows)
    meta=dict(node_order=[p.name for p in model.nodes],radius_m=model.radius,linear_mps=model.linear_speed,
              angular_radps=model.angular_speed,length_m=model.path_lengths,cost_s=model.costs,
              expanded=model.expanded_cells,build_sec=model.planning_time_sec,v3=info,
              routes={k:[x.name for x in v] for k,v in orders.items()})
    (root/'model.json').write_text(json.dumps(meta,indent=2))
    # Each unordered pair's A* search direction depends on its position in
    # the input. Preserve DEMO001 order in this subset, sort the other sets.
    ab=[]
    for ids in itertools.combinations(pts,4):
        if set(ids)==set(names):ids=names
        p=[pts[k] for k in ids]
        m=rc.build_cost_model(h,p,'time','maps/course_map.yaml')
        raw,init=risk.choose(m.costs,0.)
        for tol in [0.,.02,.05,.10,.20,1.0]:
            r,stats=risk.choose(m.costs,tol)
            assert stats['cost']<=init['cost']*(1+tol)+1e-8
            assert stats['peak']<=init['peak']+1e-8
            ab.append(dict(points='-'.join(ids),slack=tol,changed=r!=raw,order='-'.join(m.nodes[k].name for k in r),
                           total_s=stats['cost'],peak_s=stats['peak'],increase_pc=100*(stats['cost']/init['cost']-1),
                           peak_reduction_pc=100*(1-stats['peak']/init['peak'])))
    export(root/'sensitivity.csv',ab)
    print('DEMO001',meta['routes'])
    for tol in sorted({x['slack'] for x in ab}):
        part=[x for x in ab if x['slack']==tol]
        print(tol, len(part),sum(x['changed'] for x in part),statistics.mean(x['increase_pc'] for x in part),statistics.mean(x['peak_reduction_pc'] for x in part))
if __name__=='__main__':main()
