"""Student-owned extension points.

The supplied implementations are intentionally simple but runnable. Students must
modify at least one function according to student_profile.yaml and document the
before/after experiment. Do not change function signatures.
"""
from __future__ import annotations

import sys
import os
import json

from .common import euclidean


def _tour_cost(home, order):
    """Closed-tour length: HOME -> ordered points -> HOME."""
    sequence = [home] + list(order) + [home]
    return sum(euclidean(a, b) for a, b in zip(sequence, sequence[1:]))


def _nearest_neighbor(home, points):
    """Greedy nearest-neighbor ordering with a deterministic tie-break."""
    remaining = list(points)
    ordered = []
    current = home
    while remaining:
        nxt = min(
            remaining,
            key=lambda p: (
                euclidean(current, p),
                -int(getattr(p, 'priority', 1)),
                getattr(p, 'name', ''),
            ),
        )
        ordered.append(nxt)
        remaining.remove(nxt)
        current = nxt
    return ordered


def _two_opt(home, order):
    """Improve an open order with 2-opt while keeping HOME fixed at both ends."""
    route = list(order)
    if len(route) < 3:
        return route
    improved = True
    while improved:
        improved = False
        current_cost = _tour_cost(home, route)
        for i in range(len(route) - 1):
            for j in range(i + 1, len(route)):
                candidate = route[:i] + list(reversed(route[i:j + 1])) + route[j + 1:]
                candidate_cost = _tour_cost(home, candidate)
                if candidate_cost + 1e-12 < current_cost:
                    route = candidate
                    current_cost = candidate_cost
                    improved = True
    return route


def personalize_route(home, points, objective='distance'):
    """Route ordering with static-map cost (v2) and v1 fallback.

    v1 is nearest-neighbour + 2-opt on Euclidean chord length.  v2 adds a
    static-map A* cost (path length for ``distance``; path length / v plus
    turn time for ``time``).  If the map is not available or any required path
    is infeasible, this function returns the v1 order and prints the reason;
    a fallback result is never labelled as v2 in experiment logs.
    """
    points = list(points)
    if len(points) <= 2:
        return points
    v1_order = _two_opt(home, _nearest_neighbor(home, points))
    if objective not in ('distance', 'time') or not os.environ.get('NJNU_ROUTE_MAP'):
        print('[route_cost] v1: no route map or unsupported objective', file=sys.stderr)
        return v1_order
    try:
        from . import route_cost
        model = route_cost.build_cost_model(home, points, objective)
    except (ImportError, RuntimeError, OSError, ValueError) as exc:
        print(f"[route_cost] v2 unavailable, falling back to v1: {exc}", file=sys.stderr)
        return v1_order
    from . import bottleneck
    mode = os.getenv('NJNU_ROUTE_MODE')
    risk = (mode in ('bottleneck', 'uncapped') and objective == 'time'
            and len(points) <= bottleneck.MAX_EXACT)
    if risk:
        version = 'uncapped' if mode == 'uncapped' else 'v3'
        slack = None if mode == 'uncapped' else bottleneck.SLACK
        order, info = bottleneck.optimize(model, points, v1_order, slack)
    else:
        version = 'v2'
        order, info = route_cost.optimize_with_model(model, points, v1_order)
    print('[route_cost] ' + json.dumps(dict(
        version=version, objective=objective, order=[p.name for p in order],
        planning_time_sec=model.planning_time_sec, expanded=model.expanded_cells,
        model=info)), file=sys.stderr)
    return order


def personalize_recovery(context):
    """Baseline: retry within the quota, otherwise skip."""
    return 'retry' if context.retries < context.max_retries else 'skip'


def extra_metric(home, route, records):
    """Baseline extra metric: route chord length in metres."""
    if not route:
        return {'student_metric_name': 'route_chord_length_m', 'student_metric_value': 0.0}
    seq = [home] + list(route) + [home]
    value = sum(euclidean(a, b) for a, b in zip(seq, seq[1:]))
    return {'student_metric_name': 'route_chord_length_m', 'student_metric_value': round(value, 4)}
