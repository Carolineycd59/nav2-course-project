from __future__ import annotations
from .common import euclidean

def order_waypoints(home, points, method='given'):
    pts=list(points)
    if method=='given': return pts
    if method=='nearest':
        remaining=pts[:]; out=[]; cur=home
        while remaining:
            nxt=min(remaining, key=lambda p:(euclidean(cur,p),p.name))
            out.append(nxt); remaining.remove(nxt); cur=nxt
        return out
    raise ValueError(f'unknown route method: {method}')
