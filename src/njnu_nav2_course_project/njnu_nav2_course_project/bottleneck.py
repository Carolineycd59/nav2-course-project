"""Bound total predicted time first, then minimize the longest directed leg.

For the four-point course contract the search is exact. Use map NN + 2-opt
as a bounded-runtime fallback on unusually large custom routes.
"""
from itertools import permutations
from math import fsum, isfinite
from .route_cost import optimize_with_model

SLACK = 0.10
MAX_EXACT = 8

def evaluate(costs, route):
    loop = (0, *route, 0)
    legs = [costs[i][j] for i, j in zip(loop, loop[1:])]
    if any(not isfinite(t) or t < 0 for t in legs):
        raise ValueError("edge times must be finite and nonnegative")
    return fsum(legs), max(legs), legs

def choose(costs, slack=SLACK):
    """Minimize max leg under sum <= (1+slack) * optimum. None removes the budget for the control arm."""
    if slack is not None and (not isfinite(slack) or slack < 0):
        raise ValueError("invalid slack")
    n = len(costs) - 1
    if not 0 <= n <= MAX_EXACT or any(len(row) != n+1 for row in costs):
        raise ValueError('need a square cost matrix for at most eight visits')
    def candidates():
        for route in permutations(range(1, n+1)):
            total, peak, legs = evaluate(costs, route)
            yield peak, total, route, legs
    best_total = min(row[1] for row in candidates())
    cap = None if slack is None else (1+slack) * best_total
    peak, total, route, legs = min(row for row in candidates() if cap is None or row[1] <= cap + 1e-9)
    return route, dict(method='bottleneck', slack=slack, optimum=best_total,
                       cap=cap, cost=total, peak=peak, legs=legs, indices=route)

def optimize(model, points, v1_order, slack=SLACK):
    if len(points) > MAX_EXACT or model.objective != 'time':
        return optimize_with_model(model, points, v1_order)
    idx, details = choose(model.costs, slack)
    return [points[k-1] for k in idx], details
