from __future__ import annotations
from pathlib import Path
import math, random, yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PGMMap:
    def __init__(self, path, resolution, origin):
        self.res=float(resolution); self.ox=float(origin[0]); self.oy=float(origin[1])
        with open(path,'rb') as f:
            if f.readline().strip()!=b'P5': raise ValueError('only binary P5 PGM supported')
            line=f.readline()
            while line.startswith(b'#'): line=f.readline()
            self.w,self.h=map(int,line.split()); maxv=int(f.readline()); self.data=f.read(self.w*self.h)
            if maxv!=255 or len(self.data)!=self.w*self.h: raise ValueError('invalid PGM')
    def occupied(self,x,y):
        mx=int((x-self.ox)/self.res); my=int((y-self.oy)/self.res)
        if mx<0 or my<0 or mx>=self.w or my>=self.h: return True
        row=self.h-1-my
        return self.data[row*self.w+mx] < 80
    def ray(self,x,y,a,rmin=0.05,rmax=12.0,step=0.04):
        r=rmin
        while r<=rmax:
            if self.occupied(x+r*math.cos(a),y+r*math.sin(a)): return r
            r+=step
        return float('inf')


def interp_route(route,t,speed):
    seg=[]; total=0.0
    for a,b in zip(route,route[1:]):
        length=math.hypot(b[0]-a[0],b[1]-a[1]); dt=length/max(speed,1e-6)
        seg.append((total,total+dt,a,b)); total+=dt
    if not seg: return route[0][0],route[0][1],0.0,total
    tt=min(max(t,0.0),max(total-1e-9,0.0))
    for t0,t1,a,b in seg:
        if tt<=t1:
            q=(tt-t0)/max(t1-t0,1e-9)
            x=a[0]+q*(b[0]-a[0]); y=a[1]+q*(b[1]-a[1]); yaw=math.atan2(b[1]-a[1],b[0]-a[0])
            return x,y,yaw,total
    a,b=seg[-1][2],seg[-1][3]
    return b[0],b[1],math.atan2(b[1]-a[1],b[0]-a[0]),total


class SyntheticSLAM(Node):
    def __init__(self):
        super().__init__('synthetic_slam_publisher')
        self.declare_parameter('map_yaml','maps/course_map.yaml')
        self.declare_parameter('trajectory_yaml','config/slam/trajectory_A.yaml')
        self.declare_parameter('rate_hz',10.0)
        self.declare_parameter('seed',7)
        self.declare_parameter('start_still_sec',0.0)
        self.declare_parameter('publish_ground_truth',False)
        self.start_still=float(self.get_parameter('start_still_sec').value)
        self.publish_gt=bool(self.get_parameter('publish_ground_truth').value)
        my=Path(self.get_parameter('map_yaml').value)
        meta=yaml.safe_load(my.read_text(encoding='utf-8')); pgm=(my.parent/meta['image']).resolve()
        self.map=PGMMap(pgm,meta['resolution'],meta['origin'])
        self.cfg=yaml.safe_load(Path(self.get_parameter('trajectory_yaml').value).read_text(encoding='utf-8'))
        self.route=self.cfg['route']; self.rate=float(self.get_parameter('rate_hz').value)
        self.rng=random.Random(int(self.get_parameter('seed').value))
        self.scan_pub=self.create_publisher(LaserScan,'scan',10); self.odom_pub=self.create_publisher(Odometry,'odom',10)
        self.gt_pub=self.create_publisher(PoseStamped,'/ground_truth',10) if self.publish_gt else None
        self.tf=TransformBroadcaster(self); self.stf=StaticTransformBroadcaster(self)
        self.start=self.get_clock().now(); self.last_xy=None; self.done=False
        self.odom_x=float(self.route[0][0]); self.odom_y=float(self.route[0][1]); self.odom_yaw=0.0
        self._static(); self.timer=self.create_timer(1.0/self.rate,self.tick)
    def _static(self):
        now=self.get_clock().now().to_msg(); arr=[]
        for parent,child,x in [('base_footprint','base_link',0.0),('base_link','base_scan',0.08)]:
            tr=TransformStamped(); tr.header.stamp=now; tr.header.frame_id=parent; tr.child_frame_id=child
            tr.transform.translation.x=x; tr.transform.rotation.w=1.0; arr.append(tr)
        self.stf.sendTransform(arr)
    def tick(self):
        t_raw=(self.get_clock().now()-self.start).nanoseconds/1e9
        t=max(0.0,t_raw-self.start_still)
        x,y,yaw,total=interp_route(self.route,t,float(self.cfg['linear_speed']))
        if t>total:
            self.get_logger().info('trajectory completed')
            self.done=True; self.timer.cancel(); return
        if self.last_xy is None: self.last_xy=(x,y,yaw)
        lx,ly,lyaw=self.last_xy
        dist=math.hypot(x-lx,y-ly)*float(self.cfg.get('odom_linear_scale',1.0))
        dyaw=wrap(yaw-lyaw)+float(self.cfg.get('odom_yaw_bias',0.0))
        self.odom_x += dist*math.cos(self.odom_yaw); self.odom_y += dist*math.sin(self.odom_yaw); self.odom_yaw=wrap(self.odom_yaw+dyaw)
        self.last_xy=(x,y,yaw)
        now=self.get_clock().now().to_msg()
        od=Odometry(); od.header.stamp=now; od.header.frame_id='odom'; od.child_frame_id='base_footprint'
        od.pose.pose.position.x=self.odom_x; od.pose.pose.position.y=self.odom_y
        od.pose.pose.orientation.z=math.sin(self.odom_yaw/2); od.pose.pose.orientation.w=math.cos(self.odom_yaw/2); self.odom_pub.publish(od)
        tr=TransformStamped(); tr.header.stamp=now; tr.header.frame_id='odom'; tr.child_frame_id='base_footprint'
        tr.transform.translation.x=self.odom_x; tr.transform.translation.y=self.odom_y
        tr.transform.rotation.z=math.sin(self.odom_yaw/2); tr.transform.rotation.w=math.cos(self.odom_yaw/2); self.tf.sendTransform(tr)
        sc=LaserScan(); sc.header.stamp=now; sc.header.frame_id='base_scan'; sc.angle_min=-math.pi; sc.angle_max=math.pi
        sc.angle_increment=math.radians(2.0); sc.range_min=0.05; sc.range_max=12.0; sc.scan_time=1.0/self.rate; sc.time_increment=0.0
        n=int(round((sc.angle_max-sc.angle_min)/sc.angle_increment))+1; noise=float(self.cfg.get('scan_noise_std',0.0)); ranges=[]
        for i in range(n):
            rr=self.map.ray(x,y,yaw+sc.angle_min+i*sc.angle_increment,sc.range_min,sc.range_max)
            if math.isfinite(rr): rr=max(sc.range_min,min(sc.range_max,rr+self.rng.gauss(0.0,noise)))
            ranges.append(rr)
        sc.ranges=ranges; self.scan_pub.publish(sc)
        if self.gt_pub is not None:
            gt=PoseStamped(); gt.header.stamp=now; gt.header.frame_id='map'
            gt.pose.position.x=x; gt.pose.position.y=y
            gt.pose.orientation.z=math.sin(yaw/2); gt.pose.orientation.w=math.cos(yaw/2)
            self.gt_pub.publish(gt)


def main():
    rclpy.init(); node=SyntheticSLAM()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node,timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
