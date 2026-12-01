"""Pure-Python guards for student extension points.

These guards keep hidden profiles safe even when a student implementation has
an edge-case bug. They deliberately contain no route-optimization solution.
"""
from __future__ import annotations

from collections import Counter
import math


ALLOWED_RECOVERY_ACTIONS = {"retry", "skip", "abort"}


def validate_route(points, candidate):
    original = list(points)
    try:
        proposed = list(candidate)
    except TypeError as exc:
        raise ValueError("personalize_route must return an iterable of waypoints") from exc
    original_names = [point.name for point in original]
    proposed_names = [getattr(point, "name", None) for point in proposed]
    if len(proposed) != len(original) or Counter(proposed_names) != Counter(original_names):
        raise ValueError(
            "personalize_route must return every assigned waypoint exactly once; "
            f"expected={original_names}, got={proposed_names}"
        )
    return proposed


def guard_recovery_action(context, requested):
    if requested not in ALLOWED_RECOVERY_ACTIONS:
        return "abort", True, f"unsupported recovery action: {requested!r}"
    if requested == "retry" and context.retries >= context.max_retries:
        return "skip", True, "retry limit reached; framework changed retry to skip"
    return requested, False, ""


def validate_extra_metric(metric):
    if not isinstance(metric, dict):
        raise ValueError("extra_metric must return a dict")
    name = metric.get("student_metric_name")
    value = metric.get("student_metric_value")
    if not isinstance(name, str) or not name.strip():
        raise ValueError("student_metric_name must be a non-empty string")
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
        raise ValueError("student_metric_value must be a finite number")
    return metric
