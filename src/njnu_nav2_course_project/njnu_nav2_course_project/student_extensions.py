"""Student-owned extension points.

The supplied implementations are intentionally simple but runnable. Students must
modify at least one function according to student_profile.yaml and document the
before/after experiment. Do not change function signatures.
"""
from __future__ import annotations
from .common import euclidean


def personalize_route(home, points, objective='distance'):
    """Baseline: preserve the assigned order. TODO(student): implement your assigned strategy."""
    return list(points)


def personalize_recovery(context):
    """Baseline: retry within the quota, otherwise skip. TODO(student): design and justify a policy."""
    return 'retry' if context.retries < context.max_retries else 'skip'


def extra_metric(home, route, records):
    """Baseline extra metric. TODO(student): replace with the metric assigned in your profile."""
    if not route:
        return {'student_metric_name':'route_chord_length_m','student_metric_value':0.0}
    seq=[home]+list(route)+[home]
    value=sum(euclidean(a,b) for a,b in zip(seq,seq[1:]))
    return {'student_metric_name':'route_chord_length_m','student_metric_value':round(value,4)}
