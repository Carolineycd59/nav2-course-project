"""Display the driven TF trace and assigned stops in RViz. No control topic is written."""
from pathlib import Path
import argparse
import yaml
import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as Trace
from visualization_msgs.msg import Marker, MarkerArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('profile', nargs='?', default='profiles/example_student_profile.yaml')
    args = parser.parse_args()
    ids = yaml.safe_load(Path(args.profile).read_text())['waypoint_ids']
    catalog = yaml.safe_load(Path('config/waypoint_catalog.yaml').read_text())
    rclpy.init()
    node = rclpy.create_node('patrol_view')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    line = node.create_publisher(Trace, '/course/track', 5)
    labels = node.create_publisher(MarkerArray, '/course/waypoints', 5)
    trace = Trace()
    trace.header.frame_id = 'map'
    markers = MarkerArray()
    for i, name in enumerate([catalog['home'], *ids]):
        p = catalog['waypoints'][name]
        for j, kind in enumerate([Marker.CYLINDER, Marker.TEXT_VIEW_FACING]):
            m = Marker()
            m.header.frame_id = 'map'
            m.id = i * 2 + j
            m.type = kind
            m.action = Marker.ADD
            m.pose.position.x = float(p['x'])
            m.pose.position.y = float(p['y']) + j * .38
            m.pose.position.z = .025 + .18 * j
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = .17
            m.scale.z = .04 if not j else .30
            m.color.r, m.color.g, m.color.b, m.color.a = (.05, .16, .35, 1.)
            if j:
                m.text = name
            markers.markers.append(m)

    robot = Marker()
    robot.header.frame_id = 'map'
    robot.id = len(markers.markers)
    robot.type = Marker.ARROW
    robot.action = Marker.ADD
    robot.scale.x, robot.scale.y, robot.scale.z = .43, .14, .16
    robot.color.r, robot.color.g, robot.color.b, robot.color.a = (.02, .62, .27, 1.)
    markers.markers.append(robot)

    def update():
        try:
            trans = buffer.lookup_transform('map', 'base_footprint', Time())
        except TransformException:
            return
        pose = PoseStamped()
        pose.header = trans.header
        pose.pose.position.x = trans.transform.translation.x
        pose.pose.position.y = trans.transform.translation.y
        pose.pose.position.z = .055
        pose.pose.orientation = trans.transform.rotation
        robot.pose = pose.pose
        labels.publish(markers)
        trace.header = trans.header
        trace.poses.append(pose)
        line.publish(trace)

    node.create_timer(.2, update)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
