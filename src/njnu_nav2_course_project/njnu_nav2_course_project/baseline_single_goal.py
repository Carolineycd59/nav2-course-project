import time, rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from .ros_helpers import pose_stamped, nav2_wait_loopback

def main():
    rclpy.init(); nav=BasicNavigator(node_name='course_single_goal')
    for n,v in [('start_x',-4.7),('start_y',-3.1),('start_yaw',0.0),('goal_x',-4.6),('goal_y',2.8),('goal_yaw',0.0),('timeout_sec',60.0)]: nav.declare_parameter(n,v)
    start=pose_stamped(nav,nav.get_parameter('start_x').value,nav.get_parameter('start_y').value,nav.get_parameter('start_yaw').value)
    goal=pose_stamped(nav,nav.get_parameter('goal_x').value,nav.get_parameter('goal_y').value,nav.get_parameter('goal_yaw').value)
    nav.setInitialPose(start); nav2_wait_loopback(nav)
    accepted=nav.goToPose(goal)
    if accepted is False: nav.get_logger().error('goal rejected'); nav.destroyNode(); rclpy.shutdown(); raise SystemExit(2)
    t0=time.monotonic(); timeout=float(nav.get_parameter('timeout_sec').value)
    while not nav.isTaskComplete():
        fb=nav.getFeedback()
        if fb is not None: nav.get_logger().info(f'remaining={fb.distance_remaining:.2f} m',throttle_duration_sec=1.0)
        if time.monotonic()-t0>timeout: nav.get_logger().warning('timeout -> cancelTask()'); nav.cancelTask(); break
    # allow cancel response to settle
    settle=time.monotonic()+2.0
    while not nav.isTaskComplete() and time.monotonic()<settle: time.sleep(0.02)
    result=nav.getResult(); nav.get_logger().info(f'result={result.name if result else "UNKNOWN"}')
    nav.destroyNode(); rclpy.shutdown()
    if result not in (TaskResult.SUCCEEDED,TaskResult.CANCELED): raise SystemExit(1)
if __name__=='__main__': main()
