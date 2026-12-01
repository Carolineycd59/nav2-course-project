from __future__ import annotations
from dataclasses import dataclass
from pathlib import Path
from .common import load_yaml

ALLOWED_PLANNERS = {'navfn_astar','navfn_dijkstra','smac2d','theta_star'}
ALLOWED_CONTROLLERS = {'rpp','dwb'}

@dataclass(frozen=True)
class Pose2D:
    x: float; y: float; yaw: float=0.0

@dataclass(frozen=True)
class StudentProfile:
    profile_code: str
    seed: int
    waypoint_ids: tuple[str,...]
    planner_pair: tuple[str,str]
    controller_pair: tuple[str,str]
    keepout_mask: str
    blocked_waypoint: str
    timeout_sec: float
    max_retries: int
    required_metric: str
    trace_target: str
    optimization_objective: str
    route_method: str='given'

    @staticmethod
    def from_file(path):
        d=load_yaml(path)
        req=['profile_code','seed','waypoint_ids','planner_pair','controller_pair','keepout_mask','blocked_waypoint','timeout_sec','max_retries','required_metric','trace_target','optimization_objective']
        miss=[k for k in req if k not in d]
        if miss: raise ValueError(f'profile missing keys: {miss}')
        p=StudentProfile(
            profile_code=str(d['profile_code']), seed=int(d['seed']), waypoint_ids=tuple(d['waypoint_ids']),
            planner_pair=tuple(d['planner_pair']), controller_pair=tuple(d['controller_pair']), keepout_mask=str(d['keepout_mask']),
            blocked_waypoint=str(d['blocked_waypoint']), timeout_sec=float(d['timeout_sec']), max_retries=int(d['max_retries']),
            required_metric=str(d['required_metric']), trace_target=str(d['trace_target']), optimization_objective=str(d['optimization_objective']),
            route_method=str(d.get('route_method','given')))
        if p.blocked_waypoint not in p.waypoint_ids: raise ValueError('blocked_waypoint must be in waypoint_ids')
        if p.max_retries < 0 or p.timeout_sec <= 0: raise ValueError('invalid timeout/retries')
        if len(p.waypoint_ids) != 4 or len(set(p.waypoint_ids)) != 4:
            raise ValueError('waypoint_ids must contain exactly four unique waypoint ids')
        if len(p.planner_pair) != 2 or len(set(p.planner_pair)) != 2 or not set(p.planner_pair) <= ALLOWED_PLANNERS:
            raise ValueError('planner_pair must contain two different supported planners')
        if len(p.controller_pair) != 2 or len(set(p.controller_pair)) != 2 or not set(p.controller_pair) <= ALLOWED_CONTROLLERS:
            raise ValueError('controller_pair must contain rpp and dwb in the assigned order')
        if not p.keepout_mask.endswith('.yaml'):
            raise ValueError('keepout_mask must name a YAML map metadata file')
        return p
