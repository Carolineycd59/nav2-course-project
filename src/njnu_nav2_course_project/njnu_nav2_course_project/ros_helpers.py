import math
from geometry_msgs.msg import PoseStamped

def pose_stamped(node, x, y, yaw=0.0, frame='map'):
    m=PoseStamped(); m.header.frame_id=frame; m.header.stamp=node.get_clock().now().to_msg(); m.pose.position.x=float(x); m.pose.position.y=float(y); m.pose.orientation.z=math.sin(float(yaw)/2.0); m.pose.orientation.w=math.cos(float(yaw)/2.0); return m

def nav2_wait_loopback(navigator):
    # Jazzy BasicNavigator treats 'robot_localization' as a non-lifecycle localizer and skips AMCL waiting.
    navigator.waitUntilNav2Active(localizer='robot_localization')

def path_length(path):
    if path is None: return None
    ps=path.poses; return sum(math.hypot(b.pose.position.x-a.pose.position.x,b.pose.position.y-a.pose.position.y) for a,b in zip(ps,ps[1:]))
