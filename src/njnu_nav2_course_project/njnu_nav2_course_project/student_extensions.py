"""Student-owned extension points.

The supplied implementations are intentionally simple but runnable. Students must
modify at least one function according to student_profile.yaml and document the
before/after experiment. Do not change function signatures.
"""
from __future__ import annotations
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
    """Nearest-neighbor + 2-opt route ordering.

    The same geometry is used for ``distance`` and ``time`` because the course
    map has no speed-limit layer. Other objectives still receive a valid,
    deterministic complete permutation; this keeps the function safe for
    hidden profiles while avoiding hard-coded waypoint names.
    """
    points = list(points)
    if len(points) <= 2:
        return points
    ordered = _nearest_neighbor(home, points)
    return _two_opt(home, ordered)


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
