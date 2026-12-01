from __future__ import annotations

from pathlib import Path
import time

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

from .metrics import GoalRecord, MetricsLogger
from .mission_tasks import execute
from .profile import StudentProfile
from .recovery_policy import RecoveryContext, decide
from .ros_helpers import nav2_wait_loopback, path_length, pose_stamped
from .route_optimizer import order_waypoints
from .student_contract import guard_recovery_action, validate_extra_metric, validate_route
from .student_extensions import extra_metric, personalize_recovery, personalize_route
from .waypoint_loader import select_waypoints


def _status_name(result):
    return getattr(result, 'name', 'UNKNOWN')


def navigate_one(nav, point, timeout_sec):
    goal = pose_stamped(nav, point.x, point.y, point.yaw)
    # use_start=False makes Nav2 use the robot's current pose; the placeholder is ignored.
    planned = nav.getPath(pose_stamped(nav, 0.0, 0.0, 0.0), goal, use_start=False)
    planned_length = path_length(planned)
    accepted = nav.goToPose(goal)
    if accepted is False:
        return TaskResult.FAILED, 0.0, planned_length
    started = time.monotonic()
    while not nav.isTaskComplete():
        if time.monotonic() - started > timeout_sec:
            nav.cancelTask()
            deadline = time.monotonic() + 2.0
            while not nav.isTaskComplete() and time.monotonic() < deadline:
                time.sleep(0.02)
            return TaskResult.CANCELED, time.monotonic() - started, planned_length
        time.sleep(0.02)
    return nav.getResult(), time.monotonic() - started, planned_length


def run_patrol(nav, profile, catalog_path, output_dir, route_method='given', recovery_policy='baseline'):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    # The manual requires the three core files even when no inspection succeeds.
    (output_dir / 'inspection_records.jsonl').touch(exist_ok=True)

    home, points = select_waypoints(catalog_path, profile.waypoint_ids)
    if route_method == 'student':
        route = validate_route(points, personalize_route(home, points, profile.optimization_objective))
    else:
        route = order_waypoints(home, points, route_method)

    logger = MetricsLogger(profile.profile_code, assigned_goal_names=[point.name for point in route])
    recent_failures = 0
    aborted = False

    for index, point in enumerate(route):
        retries = 0
        while True:
            start_wall = time.time()
            result, nav_time, planned_length = navigate_one(nav, point, profile.timeout_sec)
            end_wall = time.time()
            status = _status_name(result)
            task_result = 'NOT_RUN'
            effective_action = 'complete'
            guard_reason = ''

            if result == TaskResult.SUCCEEDED:
                task_result = execute(
                    point.task, point.name, profile.profile_code, output_dir
                ).get('status', 'OK')
                recent_failures = 0
            else:
                recent_failures += 1
                context = RecoveryContext(
                    point.name,
                    retries,
                    profile.max_retries,
                    point.priority,
                    len(route) - index - 1,
                    recent_failures,
                )
                requested_action = (
                    personalize_recovery(context)
                    if recovery_policy == 'student'
                    else decide(context, recovery_policy)
                )
                effective_action, guard_applied, guard_reason = guard_recovery_action(
                    context, requested_action
                )
                logger.add_recovery_event({
                    'timestamp': end_wall,
                    'goal': point.name,
                    'attempt': retries + 1,
                    'retries_used': retries,
                    'max_retries': profile.max_retries,
                    'requested_action': requested_action,
                    'effective_action': effective_action,
                    'guard_applied': guard_applied,
                    'guard_reason': guard_reason,
                    'recent_failures': recent_failures,
                })

            logger.add(GoalRecord(
                point.name,
                status,
                start_wall,
                end_wall,
                retries,
                planned_length,
                nav_time,
                point.task,
                task_result,
                attempt=retries + 1,
                decision=effective_action,
            ))
            nav.get_logger().info(
                f'goal={point.name} attempt={retries + 1} status={status} '
                f'decision={effective_action}'
            )

            if result == TaskResult.SUCCEEDED:
                break
            if effective_action == 'retry':
                retries += 1
                logger.recoveries += 1
                logger.replans += 1
                nav.get_logger().warning(
                    f'recovery goal={point.name}: clearAllCostmaps then retry '
                    f'({retries}/{profile.max_retries})'
                )
                nav.clearAllCostmaps()
                continue
            if effective_action == 'skip':
                logger.skipped += 1
                nav.get_logger().warning(f'recovery goal={point.name}: skip')
                break
            aborted = True
            logger.aborted = True
            nav.get_logger().error(
                f'recovery goal={point.name}: abort'
                + (f' ({guard_reason})' if guard_reason else '')
            )
            break
        if aborted:
            break

    # Returning HOME is always attempted so every mission has a clear terminal state.
    start_wall = time.time()
    result, nav_time, planned_length = navigate_one(nav, home, profile.timeout_sec)
    end_wall = time.time()
    home_status = _status_name(result)
    logger.home_status = home_status
    logger.returned_home = result == TaskResult.SUCCEEDED
    logger.add(GoalRecord(
        'HOME',
        home_status,
        start_wall,
        end_wall,
        0,
        planned_length,
        nav_time,
        'home',
        'OK' if logger.returned_home else 'NOT_REACHED',
        attempt=1,
        decision='complete' if logger.returned_home else 'home_failed',
    ))

    summary = logger.summary()
    try:
        summary.update(validate_extra_metric(extra_metric(home, route, logger.records)))
    except ValueError as exc:
        summary['student_metric_error'] = str(exc)
        logger.save(output_dir, summary_override=summary)
        raise
    logger.save(output_dir, summary_override=summary)
    return summary


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='course_patrol_manager')
    nav.declare_parameter('profile_file', 'profiles/example_student_profile.yaml')
    nav.declare_parameter('catalog_file', 'config/waypoint_catalog.yaml')
    nav.declare_parameter('output_dir', 'results/M5')
    nav.declare_parameter('route_method', 'given')
    nav.declare_parameter('recovery_policy', 'baseline')
    profile = StudentProfile.from_file(nav.get_parameter('profile_file').value)
    home, _ = select_waypoints(nav.get_parameter('catalog_file').value, profile.waypoint_ids)
    nav.setInitialPose(pose_stamped(nav, home.x, home.y, home.yaw))
    nav2_wait_loopback(nav)
    output_dir = Path(nav.get_parameter('output_dir').value)
    nav.get_logger().info(f'output_dir={output_dir}')
    try:
        summary = run_patrol(
            nav,
            profile,
            nav.get_parameter('catalog_file').value,
            output_dir,
            nav.get_parameter('route_method').value,
            nav.get_parameter('recovery_policy').value,
        )
        nav.get_logger().info('mission summary: ' + str(summary))
    finally:
        nav.destroyNode()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
