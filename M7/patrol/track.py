"""Read-only 2D map poses composed from the two dynamic TF edges."""
import csv, math, sys, time
import rclpy
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node('course_tf_logger')
last={}
def receive(msg):
    for tr in msg.transforms:
        edge=(tr.header.frame_id,tr.child_frame_id)
        if edge not in [('map','odom'),('odom','base_footprint')]:
            continue
        t,q=tr.transform.translation,tr.transform.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        if edge[0]=='map':
            last['map']=(t.x,t.y,yaw)
        elif 'map' in last:
            x,y,a=last['map']
            c,s=math.cos(a),math.sin(a)
            stamp=tr.header.stamp.sec+tr.header.stamp.nanosec*1e-9
            w.writerow([f'{time.time():.6f}',f'{stamp:.6f}',f'{x+c*t.x-s*t.y:.6f}',f'{y+s*t.x+c*t.y:.6f}',f'{a+yaw:.6f}'])
sub=node.create_subscription(TFMessage,'/tf',receive,qos_profile_sensor_data)
with open(sys.argv[1],'x',buffering=1) as out:
    w=csv.writer(out)
    w.writerow(['wall_s','tf_s','x_m','y_m','yaw_rad'])
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
