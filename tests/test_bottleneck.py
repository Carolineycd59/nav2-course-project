"""Independent bounded-search checks. Run with /usr/bin/python3 tests/test_bottleneck.py."""
import sys, os, math, tempfile, itertools, random, unittest
from pathlib import Path
from unittest.mock import patch
import yaml
from PIL import Image
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/njnu_nav2_course_project'))
from njnu_nav2_course_project import bottleneck as b, route_cost as rc
from njnu_nav2_course_project.waypoint_loader import select_waypoints,Waypoint
from njnu_nav2_course_project.student_extensions import personalize_route

class TestBottleneck(unittest.TestCase):
    def test_200_random_directed_cases(self):
        rng=random.Random(1216)
        for i in range(200):
            n=i%6
            costs=[[0 if x==y else rng.randint(1,120) for x in range(n+1)] for y in range(n+1)]
            alts=[]
            for cand in itertools.permutations(range(1,n+1)):
                legs=[costs[a][z] for a,z in zip([0,*cand],[*cand,0])]
                alts.append((sum(legs),max(legs),cand))
            actual,info=b.choose(costs,None)
            self.assertIsNone(info['cap'])
            self.assertEqual((info['peak'],info['cost'],actual), min((m,t,r) for t,m,r in alts))
            best=min(alts)[0]
            for slack in (0.,.1,.2):
                peak,total,ref=min((mx,t,p) for t,mx,p in alts if t<=(1+slack)*best+1e-9)
                actual,d=b.choose(costs,slack)
                self.assertEqual((d['peak'],d['cost'],actual),(peak,total,ref))
    def test_seeded_profile_and_order(self):
        for f in ['example_student_profile','test_four','smoke_profile']:
            c=yaml.safe_load((ROOT/'profiles'/f'{f}.yaml').read_text())
            h,p=select_waypoints(ROOT/'config/waypoint_catalog.yaml',c['waypoint_ids'])
            before=p.copy()
            with patch.dict(os.environ,NJNU_ROUTE_MAP=str(ROOT/'maps/course_map.yaml'),NJNU_ROUTE_MODE='bottleneck'):
                for g in [p[:0],p[:1],p[:2],p]:
                    a=personalize_route(h,g,c['optimization_objective'])
                    self.assertCountEqual(a,g)
                    self.assertEqual(a,personalize_route(h,g,c['optimization_objective']))
            self.assertEqual(before,p)
    def test_invalid(self):
        for bad in (-1,math.nan,math.inf):
            with self.assertRaises(ValueError):b.choose([[0]],bad)
            with self.assertRaises(ValueError):b.choose([[0,bad],[1,0]])
    def test_rotated_origin_conversions_and_no_corner_cutting(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp); Image.new('L',(5,4),254).save(p/'tmp.pgm')
            f=p/'grid.yaml'
            f.write_text(yaml.safe_dump(dict(image='tmp.pgm',origin=[-1.,-2.,math.pi/2],resolution=.1)))
            m=rc.StaticMap(f)
            self.assertEqual(m.world_to_cell(-1.05,-1.95),(3,0))
            for r in range(4):
                for c in range(5):
                    self.assertEqual(m.world_to_cell(*m.cell_to_world(r,c)),(r,c))
            blocked=np.zeros((4,5),bool)
            blocked[0,1]=blocked[1,0]=True
            with self.assertRaises(rc.RouteCostError):
                rc.astar_points(m,blocked,m.cell_to_world(0,0),m.cell_to_world(1,1))
            with self.assertRaises(rc.RouteCostError):
                rc.astar_points(m,blocked,(-9,-9),m.cell_to_world(1,1))
            pts,_=rc.astar_points(m,blocked,(-1.05,-1.95),(-1.07,-1.95))
            self.assertAlmostEqual(rc.polyline_length(pts),.02)
    def test_fail_safe(self):
        h,p=select_waypoints(ROOT/'config/waypoint_catalog.yaml',['P2','P6','P3','P4'])
        with patch.dict(os.environ,NJNU_ROUTE_MAP='',NJNU_ROUTE_MODE='bottleneck'):
            v1=personalize_route(h,p,'time')
            os.environ['NJNU_ROUTE_MAP']='/no/map/here.yaml'
            self.assertEqual(v1,personalize_route(h,p,'time'))
    def test_stable_tie(self):
        self.assertEqual(b.choose([[0,2,2],[2,0,2],[2,2,0]])[0],(1,2))
if __name__=='__main__': unittest.main(verbosity=2)
