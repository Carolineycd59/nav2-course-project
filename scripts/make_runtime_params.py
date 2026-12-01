#!/usr/bin/env python3
from pathlib import Path
import argparse
import copy
import yaml

PLANNERS = ('navfn_astar', 'navfn_dijkstra', 'smac2d', 'theta_star')
CONTROLLERS = ('rpp', 'dwb')

def merge(a,b):
    out=copy.deepcopy(a)
    for k,v in b.items():
        if isinstance(v,dict) and isinstance(out.get(k),dict): out[k]=merge(out[k],v)
        else: out[k]=copy.deepcopy(v)
    return out

def load(p):
    if not p: return {}
    q=Path(p)
    if not q.is_file():
        raise FileNotFoundError(f'configuration file not found: {q}')
    data=yaml.safe_load(q.read_text(encoding='utf-8')) or {}
    if not isinstance(data,dict):
        raise ValueError(f'configuration root must be a mapping: {q}')
    return data

def main():
    ap=argparse.ArgumentParser(description='Merge the fixed Jazzy base with exactly one planner/controller and optional Keepout/student overrides.')
    ap.add_argument('--base',default='config/nav2_base.yaml'); ap.add_argument('--planner',required=True,choices=PLANNERS); ap.add_argument('--controller',required=True,choices=CONTROLLERS)
    ap.add_argument('--keepout',action='store_true'); ap.add_argument('--student-overrides',default='config/student_overrides.yaml'); ap.add_argument('--out',required=True)
    ns=ap.parse_args(); data=load(ns.base); data=merge(data,load(f'config/planners/{ns.planner}.yaml')); data=merge(data,load(f'config/controllers/{ns.controller}.yaml'))
    if ns.keepout: data=merge(data,load('config/keepout_enabled.yaml'))
    data=merge(data,load(ns.student_overrides)); out=Path(ns.out); out.parent.mkdir(parents=True,exist_ok=True); out.write_text(yaml.safe_dump(data,sort_keys=False),encoding='utf-8')
    print(out.resolve())
if __name__=='__main__': main()
