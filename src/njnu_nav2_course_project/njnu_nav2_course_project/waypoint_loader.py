from __future__ import annotations
from dataclasses import dataclass
from .common import load_yaml

@dataclass(frozen=True)
class Waypoint:
    name: str; x: float; y: float; yaw: float=0.0; task: str='observe'; priority: int=1

def load_catalog(path):
    d=load_yaml(path); raw=d['waypoints']; home_id=d.get('home','HOME')
    def make(name,v): return Waypoint(name=name,x=float(v['x']),y=float(v['y']),yaw=float(v.get('yaw',0.0)),task=str(v.get('task','observe')),priority=int(v.get('priority',1)))
    home=make(home_id, raw[home_id])
    points={k:make(k,v) for k,v in raw.items() if k != home_id}
    return home, points

def select_waypoints(catalog_path, ids):
    home, points=load_catalog(catalog_path)
    missing=[x for x in ids if x not in points]
    if missing: raise KeyError(f'unknown waypoint ids: {missing}')
    return home,[points[x] for x in ids]
