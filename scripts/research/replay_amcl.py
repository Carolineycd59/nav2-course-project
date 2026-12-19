"""Replay only measured input channels to fresh AMCL processes. Run after sourcing Jazzy."""
import argparse, csv, math, os, signal, subprocess as sp, sys, time
from pathlib import Path
import numpy as np
import rclpy
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.qos import qos_profile_sensor_data

def setrot(q,yaw):
    q.z=math.sin(yaw/2); q.w=math.cos(yaw/2)
def setxy(p,x,y):
    p.x=float(x); p.y=float(y)
def new_tf(stamp,parent,child,x=0.,y=0.,yaw=0.):
    m=TransformStamped()
    m.header.frame_id=parent; m.header.stamp=stamp; m.child_frame_id=child
    setxy(m.transform.translation,x,y)
    setrot(m.transform.rotation,yaw)
    return m

def ready(node,name):
    change=node.create_client(ChangeState,'/'+name+'/change_state')
    get=node.create_client(GetState,'/'+name+'/get_state')
    assert change.wait_for_service(timeout_sec=15.) and get.wait_for_service(timeout_sec=10.)
    for step in [1,3]:
        req=ChangeState.Request(); req.transition.id=step
        f=change.call_async(req); rclpy.spin_until_future_complete(node,f,timeout_sec=12.)
        assert f.done() and f.result().success, (name,step)
    f=get.call_async(GetState.Request()); rclpy.spin_until_future_complete(node,f,timeout_sec=8.)
    assert f.done() and f.result().current_state.label=='active'
    print(name,'active',flush=True)

def run(node,record,alpha):
    raw=np.load('results/M2/localization/inputs.npz')
    stamps,odom,ranges=raw['stamps'],raw['odom'],raw['ranges']
    laser=raw['laser']; init=raw['initial']
    scan=node.create_publisher(LaserScan,'/scan',10)
    od=node.create_publisher(Odometry,'/odom',10)
    ip=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    dyn=TransformBroadcaster(node); static=StaticTransformBroadcaster(node)
    # The recorded ray caster uses the base centre. Match this in BOTH arms.
    stamp=node.get_clock().now().to_msg()
    static.sendTransform([new_tf(stamp,'base_footprint','base_link'),new_tf(stamp,'base_link','base_scan')])
    base=None
    def onpose(m):
        if base is None: return
        t=m.header.stamp.sec*10**9+m.header.stamp.nanosec-base+int(stamps[0])
        p=m.pose.pose; q=p.orientation; cov=m.pose.covariance
        record.writerow([t,p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),cov[0],cov[7],cov[35]])
    sub=node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',onpose,qos_profile_sensor_data)
    ready(node,'map_server'); ready(node,'amcl')
    def until(t):
        while time.monotonic()<t:
            rclpy.spin_once(node,timeout_sec=min(.02,max(.0001,t-time.monotonic())))
    until(time.monotonic()+1.0)
    assert scan.get_subscription_count() and ip.get_subscription_count()
    t0=time.monotonic(); base=node.get_clock().now().nanoseconds
    for i,(ts,(x,y,yaw),readings) in enumerate(zip(stamps,odom,ranges)):
        dt=int(ts-stamps[0])
        until(t0+dt/1e9)
        st=rclpy.time.Time(nanoseconds=base+dt).to_msg()
        dyn.sendTransform(new_tf(st,'odom','base_footprint',x,y,yaw))
        msg=Odometry()
        msg.header.stamp=st; msg.header.frame_id='odom'; msg.child_frame_id='base_footprint'
        setxy(msg.pose.pose.position,x,y); setrot(msg.pose.pose.orientation,yaw)
        od.publish(msg)
        if i==25:
            m=PoseWithCovarianceStamped()
            m.header.frame_id='map'
            setxy(m.pose.pose.position,*init[:2]); setrot(m.pose.pose.orientation,init[2])
            m.pose.covariance=raw['initial_cov'].tolist()
            ip.publish(m)
        s=LaserScan()
        s.header.stamp=st; s.header.frame_id='base_scan'
        s.angle_min,s.angle_max,s.angle_increment,s.range_min,s.range_max,s.scan_time=map(float,laser)
        s.ranges=readings.tolist()
        scan.publish(s)
    until(time.monotonic()+1)
    print('sent',len(stamps),'scans at 1x, alpha1..4=',alpha,'static offset 0.0 m')
def main():
    a=argparse.ArgumentParser()
    a.add_argument('out',type=Path); a.add_argument('alpha',type=float); args=a.parse_args()
    d=args.out.resolve()
    d.mkdir(parents=True,exist_ok=False)
    os.environ['ROS_LOG_DIR']=str(d/'ros')
    procs=[]
    rclpy.init(); node=rclpy.create_node('replay_controller')
    try:
        for executable,params in [('nav2_map_server/map_server',{'yaml_filename':str(Path('maps/course_map.yaml').resolve())}),
              ('nav2_amcl/amcl',{'base_frame_id':'base_footprint','scan_topic':'/scan','min_particles':500,
                  'max_particles':2000,**{f'alpha{i}':args.alpha for i in range(1,5)}})]:
            cmd=['/opt/ros/jazzy/lib/'+executable,'--ros-args','-p','use_sim_time:=false']
            for name,val in params.items():cmd+=['-p',f'{name}:={val}']
            with (d/(executable.split('/')[1]+'.log')).open('w') as log:
                print(cmd,flush=True)
                procs.append(sp.Popen(cmd,stdout=log,stderr=sp.STDOUT,start_new_session=True))
        with (d/'estimates.csv').open('x',buffering=1) as fh:
            w=csv.writer(fh)
            w.writerow(['source_ns','x','y','yaw','covxx','covyy','covtheta'])
            run(node,w,args.alpha)
        assert len((d/'estimates.csv').read_text().splitlines())>40,'insufficient updates'
    finally:
        for p in procs[::-1]:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try: p.wait(timeout=5)
                except sp.TimeoutExpired: p.terminate()
        node.destroy_node(); rclpy.try_shutdown()
if __name__=='__main__': main()
