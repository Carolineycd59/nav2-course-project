from __future__ import annotations
from pathlib import Path
import math, yaml

def load_yaml(path):
    return yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}

def deep_merge(base, override):
    if not isinstance(base, dict) or not isinstance(override, dict):
        return override
    out = dict(base)
    for k,v in override.items():
        out[k] = deep_merge(out[k], v) if k in out else v
    return out

def yaw_to_zw(yaw: float):
    return math.sin(yaw/2.0), math.cos(yaw/2.0)

def euclidean(a,b):
    return math.hypot(float(a.x)-float(b.x), float(a.y)-float(b.y))

def polyline_length_xy(points):
    pts=list(points)
    return sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a,b in zip(pts,pts[1:]))
