from pathlib import Path
import csv
import math
import time

import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry

from .ros_helpers import nav2_wait_loopback, path_length, pose_stamped


def main():
    rclpy.init()
    nav = BasicNavigator(node_name='controller_probe')
    defaults = [
        ('start_x', -4.7), ('start_y', -3.1),
        ('goal_x', 4.55), ('goal_y', 2.8),
        ('repetitions', 3), ('label', 'controller'),
        ('timeout_sec', 90.0), ('output_csv', 'results/M4/controller_probe.csv'),
    ]
    for name, value in defaults:
        nav.declare_parameter(name, value)

    tracker = {'active': False, 'last': None, 'distance': 0.0}

    def on_odom(message: Odometry):
        xy = (message.pose.pose.position.x, message.pose.pose.position.y)
        if tracker['active'] and tracker['last'] is not None:
            tracker['distance'] += math.hypot(
                xy[0] - tracker['last'][0], xy[1] - tracker['last'][1]
            )
        tracker['last'] = xy

    nav.create_subscription(Odometry, '/odom', on_odom, 20)
    start = pose_stamped(
        nav, nav.get_parameter('start_x').value, nav.get_parameter('start_y').value, 0.0
    )
    goal = pose_stamped(
        nav, nav.get_parameter('goal_x').value, nav.get_parameter('goal_y').value, 0.0
    )
    nav.setInitialPose(start)
    nav2_wait_loopback(nav)
    rows = []

    for index in range(int(nav.get_parameter('repetitions').value)):
        nav.setInitialPose(start)
        time.sleep(0.5)
        path = nav.getPath(start, goal, use_start=True)
        planned_length = path_length(path)
        if not path:
            rows.append({
                'label': nav.get_parameter('label').value,
                'rep': index + 1,
                'nav_time_sec': None,
                'path_length_m': None,
                'actual_distance_m': None,
                'planned_path_length_m': None,
                'success': False,
            })
            continue

        tracker.update(active=True, last=None, distance=0.0)
        accepted = nav.followPath(path, controller_id='FollowPath')
        started = time.monotonic()
        timeout = float(nav.get_parameter('timeout_sec').value)
        timed_out = False
        if accepted is False:
            result = TaskResult.FAILED
        else:
            while not nav.isTaskComplete():
                if time.monotonic() - started > timeout:
                    timed_out = True
                    nav.cancelTask()
                    deadline = time.monotonic() + 2.0
                    while not nav.isTaskComplete() and time.monotonic() < deadline:
                        time.sleep(0.02)
                    break
                time.sleep(0.02)
            result = nav.getResult()
        tracker['active'] = False
        actual_distance = tracker['distance']
        rows.append({
            'label': nav.get_parameter('label').value,
            'rep': index + 1,
            'nav_time_sec': time.monotonic() - started,
            # Kept for manual compatibility; this is now the controller's actual odometry distance.
            'path_length_m': actual_distance,
            'actual_distance_m': actual_distance,
            'planned_path_length_m': planned_length,
            'success': (not timed_out and result == TaskResult.SUCCEEDED),
        })

    output = Path(nav.get_parameter('output_csv').value)
    output.parent.mkdir(parents=True, exist_ok=True)
    exists = output.exists()
    with output.open('a', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        if not exists:
            writer.writeheader()
        writer.writerows(rows)
    nav.destroyNode()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
