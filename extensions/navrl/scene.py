"""Visualize the live positions from the planar NavRL demo in RViz."""
import math
from geometry_msgs.msg import Point, TransformStamped
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

COLORS = '49d9ff ffa654 87e997 da91ff ff7b90 fee66d 54ecd7 a4b8ff'.split()


class Scene:
    def __init__(self, node):
        self.pub = node.create_publisher(MarkerArray, '/navrl/markers', 2)
        self.tf = StaticTransformBroadcaster(node)
        frame = TransformStamped()
        frame.header.frame_id = 'world'
        frame.child_frame_id = 'map'
        frame.header.stamp = node.get_clock().now().to_msg()
        frame.transform.rotation.w = 1.
        self.tf.sendTransform(frame)
        self.trails = [[] for _ in COLORS]

    def draw(self, states, goals, obstacles, elapsed, cross, arrived, replies):
        frame = MarkerArray()

        def marker(kind, color, scale, pos=(0., 0., 0.), text=''):
            m = Marker(id=len(frame.markers), type=kind, text=text)
            m.header.frame_id = 'map'
            m.pose.orientation.w = 1.
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, pos)
            m.scale.x, m.scale.y, m.scale.z = map(float, scale)
            m.color.r, m.color.g, m.color.b = (c/255 for c in bytes.fromhex(color))
            m.color.a = 1.
            frame.markers.append(m)
            return m

        grid = marker(Marker.LINE_LIST, '34465c', (.05, 0, 0))
        for i in range(-20, 21, 5):
            for x, y in [(-20, i), (20, i), (i, -20), (i, 20)]:
                grid.points.append(Point(x=float(x), y=float(y)))
        for x, y, r in obstacles:
            marker(Marker.CYLINDER, '8094ab', (2*r, 2*r, 1.5), (x, y, .75))
        for i, (c, start, goal, p) in enumerate(zip(COLORS, states[0], goals, states[-1])):
            marker(Marker.CUBE, c, (.58, .58, .3), (*start, 1.6))
            ring = marker(Marker.LINE_STRIP, c, (.11, 0, 0))
            for j in range(33):
                a = j*math.pi/16
                ring.points.append(Point(x=goal[0]+.57*math.cos(a), y=goal[1]+.57*math.sin(a), z=1.6))
            trail = self.trails[i]
            if not trail:
                trail.append(Point(x=start[0], y=start[1], z=1.55))
            trail.append(Point(x=p[0], y=p[1], z=1.55))
            marker(Marker.LINE_STRIP, c, (.14, 0, 0)).points = trail
            marker(Marker.SPHERE, c, (.84, .84, .84), (*p, 2.))
            marker(Marker.TEXT_VIEW_FACING, c, (0, 0, .78), (p[0]+.68, p[1]+.65, 2.5), str(i+1))
        title = 'Crossing goals' if cross else 'Parallel goals'
        marker(Marker.TEXT_VIEW_FACING, 'ffffff', (0, 0, 1.12), (0, 22, 2),
               f'NavRL    /    {title}    /    ROS 2 Jazzy')
        marker(Marker.TEXT_VIEW_FACING, '71eadb', (0, 0, 1.), (0, -22, 2),
               f'{elapsed:.1f} s    |    {arrived} / 8 arrived    |    {replies} PPO commands')
        self.pub.publish(frame)
