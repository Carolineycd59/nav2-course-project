"""Extract readings and header-aligned truth, excluding old map->odom estimates."""
import sys, math, hashlib, json
from pathlib import Path
import numpy as np
import rosbag2_py as b
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def pose(p):
    return [p.position.x,p.position.y,yaw(p.orientation)]
def stamp(m):
    return m.header.stamp.sec*10**9+m.header.stamp.nanosec

def extract(source,d):
    d.mkdir(exist_ok=True,parents=True)
    r=b.SequentialReader()
    r.open(b.StorageOptions(uri=str(source),storage_id='mcap'),b.ConverterOptions('',''))
    topics=['/scan','/odom','/amcl_pose','/ground_truth','/initialpose']
    r.set_filter(b.StorageFilter(topics=topics))
    types={t.name:get_message(t.type) for t in r.get_all_topics_and_types() if t.name in topics}
    scan,odom,gt,amcl={},{},{},{}
    while r.has_next():
        topic,data,_=r.read_next()
        m=deserialize_message(data,types[topic])
        t=stamp(m)
        if topic=='/scan':
            scan[t]=np.asarray(m.ranges)
            meta=[m.angle_min,m.angle_max,m.angle_increment,m.range_min,m.range_max,m.scan_time]
        if topic=='/odom': odom[t]=pose(m.pose.pose)
        if topic=='/ground_truth': gt[t]=pose(m.pose)
        if topic=='/amcl_pose':
            cov=m.pose.covariance
            amcl[t]=pose(m.pose.pose)+[cov[0],cov[7],cov[35]]
        if topic=='/initialpose':
            init=pose(m.pose.pose); init_cov=list(m.pose.covariance)
    assert scan.keys()==gt.keys()==odom.keys()
    times=sorted(scan)
    np.savez_compressed(d/'inputs.npz',stamps=times,ranges=[scan[t] for t in times],laser=meta,
                        odom=[odom[t] for t in times],initial=init,initial_cov=init_cov)
    np.savez_compressed(d/'truth.npz',stamps=times,gt=[gt[t] for t in times])
    import csv
    with (d/'historical.csv').open('w') as fh:
        w=csv.writer(fh); w.writerow(['source_ns','x','y','yaw','covxx','covyy','covtheta'])
        w.writerows([[t,*v] for t,v in sorted(amcl.items())])
    info=dict(source=source.name,frames=len(times),unique_amcl=len(amcl),init=init,files={
        f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in source.glob('*.mcap')})
    (d/'input.json').write_text(json.dumps(info,indent=2))
    print(info)
if __name__=='__main__': extract(Path(sys.argv[1]),Path(sys.argv[2]))
