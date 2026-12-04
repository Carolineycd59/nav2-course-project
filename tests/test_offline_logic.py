import json
import math
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/njnu_nav2_course_project'))

from njnu_nav2_course_project.metrics import GoalRecord, MetricsLogger
from njnu_nav2_course_project.mission_tasks import execute
from njnu_nav2_course_project.profile import StudentProfile
from njnu_nav2_course_project.recovery_policy import RecoveryContext, decide
from njnu_nav2_course_project.route_optimizer import order_waypoints
from njnu_nav2_course_project.student_contract import (
    guard_recovery_action,
    validate_extra_metric,
    validate_route,
)
from njnu_nav2_course_project.student_extensions import (
    extra_metric,
    personalize_recovery,
    personalize_route,
)
from njnu_nav2_course_project.waypoint_loader import load_catalog


def _catalog_selection():
    home, points = load_catalog(ROOT / 'config/waypoint_catalog.yaml')
    return home, [points['P1'], points['P3'], points['P4'], points['P6']]


def test_route_optimizer():
    home, selected = _catalog_selection()
    given = order_waypoints(home, selected, 'given')
    nearest = order_waypoints(home, selected, 'nearest')
    assert {point.name for point in given} == {point.name for point in nearest}


def test_recovery_baseline():
    context = RecoveryContext('P1', 0, 1)
    assert decide(context, 'baseline') == 'retry'
    context = RecoveryContext('P1', 1, 1)
    assert decide(context, 'baseline') == 'skip'


def test_metrics_and_task():
    with tempfile.TemporaryDirectory() as temp_dir:
        metrics = MetricsLogger('T', assigned_goal_names=['P1'])
        metrics.add(GoalRecord('P1', 'FAILED', 0, 1, 0, 2.5, 1.0, 'temperature', 'NOT_RUN', 1, 'retry'))
        metrics.add(GoalRecord('P1', 'SUCCEEDED', 1, 2, 1, 2.0, 1.0, 'temperature', 'OK', 2, 'complete'))
        metrics.returned_home = True
        metrics.home_status = 'SUCCEEDED'
        metrics.add(GoalRecord('HOME', 'SUCCEEDED', 2, 3, 0, 1.0, 1.0, 'home', 'OK'))
        metrics.save(temp_dir)
        summary = json.loads((Path(temp_dir) / 'summary.json').read_text())
        assert summary['goal_count'] == 1
        assert summary['attempt_count'] == 2
        assert summary['success_count'] == 1
        assert summary['success_rate'] == 1.0
        assert summary['returned_home'] is True
        assert abs(summary['planned_route_length_m'] - 5.5) < 1e-9
        first = execute('temperature', 'P1', 'T', temp_dir)
        second = execute('temperature', 'P1', 'T', temp_dir)
        assert first['temperature_c'] == second['temperature_c']


def test_profile_contract():
    profile = StudentProfile.from_file(ROOT / 'profiles/smoke_profile.yaml')
    assert len(profile.waypoint_ids) == 4
    assert len(set(profile.waypoint_ids)) == 4
    assert profile.blocked_waypoint in profile.waypoint_ids


def test_student_route_contract_zero_one_many():
    home, selected = _catalog_selection()
    for points in ([], selected[:1], selected):
        proposed = personalize_route(home, points, 'distance')
        checked = validate_route(points, proposed)
        # M7 allows the student route strategy to reorder points; the contract is
        # a complete permutation (no loss, no duplicate), not the original order.
        assert len(checked) == len(points)
        assert sorted(point.name for point in checked) == sorted(point.name for point in points)
    try:
        validate_route(selected, selected[:-1])
    except ValueError:
        pass
    else:
        raise AssertionError('a route that drops a waypoint must fail')
    try:
        validate_route(selected, selected[:-1] + [selected[0]])
    except ValueError:
        pass
    else:
        raise AssertionError('a route with a duplicate waypoint must fail')


def test_student_recovery_contract_and_hard_limit():
    before_limit = RecoveryContext('P1', 0, 1)
    requested = personalize_recovery(before_limit)
    effective, guarded, _ = guard_recovery_action(before_limit, requested)
    assert effective in {'retry', 'skip', 'abort'} and guarded is False

    at_limit = RecoveryContext('P1', 1, 1)
    effective, guarded, _ = guard_recovery_action(at_limit, 'retry')
    assert effective == 'skip' and guarded is True
    effective, guarded, _ = guard_recovery_action(at_limit, 'forever')
    assert effective == 'abort' and guarded is True


def test_student_metric_contract():
    home, selected = _catalog_selection()
    metric = validate_extra_metric(extra_metric(home, selected, []))
    assert isinstance(metric['student_metric_name'], str)
    assert math.isfinite(float(metric['student_metric_value']))
    for bad in ({}, {'student_metric_name': 'x', 'student_metric_value': float('nan')}, 'bad'):
        try:
            validate_extra_metric(bad)
        except ValueError:
            pass
        else:
            raise AssertionError(f'invalid metric must fail: {bad!r}')
