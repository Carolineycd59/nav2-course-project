from pathlib import Path
import csv,time,rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator
from .ros_helpers import pose_stamped,nav2_wait_loopback,path_length

def main():
    rclpy.init(); nav=BasicNavigator(node_name='planner_probe')
    for n,v in [('start_x',-4.7),('start_y',-3.1),('goal_x',4.55),('goal_y',2.8),('repetitions',3),('label','planner'),('output_csv','results/M3/planner_probe.csv')]: nav.declare_parameter(n,v)
    start=pose_stamped(nav,nav.get_parameter('start_x').value,nav.get_parameter('start_y').value,0.0); goal=pose_stamped(nav,nav.get_parameter('goal_x').value,nav.get_parameter('goal_y').value,0.0)
    nav.setInitialPose(start); nav2_wait_loopback(nav); rows=[]
    for i in range(int(nav.get_parameter('repetitions').value)):
        t0=time.perf_counter(); path=nav.getPath(start,goal,use_start=True); dt=time.perf_counter()-t0
        rows.append({'label':nav.get_parameter('label').value,'rep':i+1,'planning_time_sec':dt,'path_length_m':path_length(path),'pose_count':len(path.poses) if path else 0,'success':bool(path and path.poses)})
    p=Path(nav.get_parameter('output_csv').value); p.parent.mkdir(parents=True,exist_ok=True); exists=p.exists()
    with p.open('a',newline='',encoding='utf-8-sig') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]));
        if not exists: wr.writeheader()
        wr.writerows(rows)
    nav.destroyNode(); rclpy.shutdown()
if __name__=='__main__': main()
