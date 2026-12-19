"""SLAM parameter ablation using the identical scan / odometry stream. No map prior."""
import argparse, os, signal, subprocess as sp, time
from pathlib import Path
import yaml, numpy as np
import rclpy
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from replay_amcl import new_tf, setxy, setrot, ready

def run(n):
    data=np.load('results/M2/localization/inputs.npz')
    stamps, odom, ranges, laser=[data[k] for k in ('stamps','odom','ranges','laser')]
    dyn=TransformBroadcaster(n); static=StaticTransformBroadcaster(n)
    scan=n.create_publisher(LaserScan,'/scan',10)
    od=n.create_publisher(Odometry,'/odom',10)
    st=n.get_clock().now().to_msg()
    static.sendTransform([new_tf(st,'base_footprint','base_link'),new_tf(st,'base_link','base_scan')])
    ready(n,'slam_toolbox')
    time.sleep(1.5)
    assert scan.get_subscription_count()
    t0=time.monotonic(); base=n.get_clock().now().nanoseconds
    for i,(ts,(x,y,yaw),readings) in enumerate(zip(stamps,odom,ranges)):
        dt=int(ts-stamps[0])
        time.sleep(max(0,t0+dt/1e9-time.monotonic()))
        st=rclpy.time.Time(nanoseconds=base+dt).to_msg()
        dyn.sendTransform(new_tf(st,'odom','base_footprint',x,y,yaw))
        msg=Odometry()
        msg.header.stamp=st; msg.header.frame_id='odom'; msg.child_frame_id='base_footprint'
        setxy(msg.pose.pose.position,x,y); setrot(msg.pose.pose.orientation,yaw)
        od.publish(msg)
        s=LaserScan(); s.header.stamp=st; s.header.frame_id='base_scan'
        s.angle_min,s.angle_max,s.angle_increment,s.range_min,s.range_max,s.scan_time=map(float,laser)
        s.ranges=readings.tolist()
        scan.publish(s)
    print('sent',len(stamps),'scans at 1x')
    time.sleep(4.)
def main():
    a=argparse.ArgumentParser()
    a.add_argument('out',type=Path); a.add_argument('travel',type=float); args=a.parse_args()
    d=args.out.resolve()
    d.mkdir(parents=True,exist_ok=False)
    os.environ['ROS_LOG_DIR']=str(d/'ros')
    cfg=yaml.safe_load(Path('config/slam/mapper_params.yaml').read_text())
    cfg['slam_toolbox']['ros__parameters']['minimum_travel_distance']=args.travel
    (d/'params.yaml').write_text(yaml.safe_dump(cfg))
    cmd=['/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node','--ros-args',
         '-r','__node:=slam_toolbox','--params-file',str(d/'params.yaml'),'-p','use_sim_time:=false']
    with (d/'slam.log').open('w') as fh:
        p=sp.Popen(cmd,stdout=fh,stderr=sp.STDOUT,start_new_session=True)
    rclpy.init(); n=rclpy.create_node('slam_replay')
    try:
        run(n)
        sp.run(['/opt/ros/jazzy/lib/nav2_map_server/map_saver_cli','-f','map','--ros-args','-p','save_map_timeout:=8.0'],
               cwd=d,check=True,timeout=25)
        assert (d/'map.pgm').is_file()
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try: p.wait(timeout=6)
            except sp.TimeoutExpired: p.terminate()
        n.destroy_node(); rclpy.try_shutdown()
if __name__=='__main__': main()
