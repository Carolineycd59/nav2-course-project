"""ROS 2 bridge for NavRL's multi-robot quick demo. Use --cross for reversed goals."""
import time, runpy, sys, os, json
from pathlib import Path
import torch,numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Float32MultiArray
import agent
torch.set_num_threads(1)
torch.manual_seed(0)
cross='--cross' in sys.argv
name='cross' if cross else 'multi-robot'
rclpy.init(args=[])
world=rclpy.create_node('navrl_world')
policy=rclpy.create_node('navrl_ppo')
loop=SingleThreadedExecutor()
for node in [world,policy]:loop.add_node(node)
obs=world.create_publisher(Float32MultiArray,'/navrl/observation',10)
cmd=policy.create_publisher(Float32MultiArray,'/navrl/velocity',10)
show=plt.show
plt.show=lambda:None
d=runpy.run_path(str(Path(agent.__file__).parent/'multi-robot-navigation.py'))['update'].__globals__
plt.show=show
ani=d['ani']
ani._draw_was_started=True
ani._fig.canvas.mpl_disconnect(ani._first_draw_id)
ani.event_source.stop()
if cross:
    d['goals'].reverse()
    d['target_dirs']=[g-p for g,p in zip(d['goals'],d['robot_positions'])]
    for g,dot in zip(d['goals'],d['goal_dots']):dot.set_data([g[0]],[g[1]])
model=d['agent'].plan
received=[]
def infer(msg):
    seq=msg.data[0]
    vals=torch.tensor(msg.data[1:],dtype=torch.float32)
    inputs=[v.view(shape) for v,shape in zip(vals.split([8,144,50,3]),[(1,8),(1,1,36,4),(1,1,5,10),(1,1,3)])]
    with torch.no_grad(): v=model(*inputs)
    cmd.publish(Float32MultiArray(data=[seq,float(v[0]),float(v[1])]))
policy.create_subscription(Float32MultiArray,'/navrl/observation',infer,10)
world.create_subscription(Float32MultiArray,'/navrl/velocity',lambda m:received.append(list(m.data)),10)
def wait(check):
    deadline=time.monotonic()+5
    while not check():
        loop.spin_once(timeout_sec=.02)
        if time.monotonic()>deadline:raise TimeoutError('ROS topic timeout')
wait(lambda:obs.get_subscription_count() and cmd.get_subscription_count())
def request(*args):
    seq=len(received)
    data=[float(seq)]+torch.cat([x.flatten() for x in args]).tolist()
    obs.publish(Float32MultiArray(data=data))
    wait(lambda:len(received)>seq)
    assert received[-1][0]==seq
    return np.array(received[-1][1:],dtype=np.float32)
d['agent'].plan=request
fig=d['fig']; ax=d['ax']
fig.set_size_inches(8,7.6)
fig.subplots_adjust(left=.10,right=.95,top=.88,bottom=.10)
fig.canvas.manager.set_window_title('NavRL ROS2 CPU simulation')
fig.suptitle('NavRL   /   Eight robots   /   '+('Crossing goals' if cross else 'Parallel goals'),fontsize=15,fontweight='bold',y=.97)
ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
label=fig.text(.5,.017,'',ha='center',fontsize=10)
states=[np.array(d['robot_positions'])]
view=None
if '--rviz' in sys.argv:
    from scene import Scene
    view=Scene(world)
    wait(lambda:view.pub.get_subscription_count()>0)
else:
    plt.show(block=False)
for t in range(1,301):
    d['update'](t-1)
    p=np.array(d['robot_positions'])
    states.append(p)
    n=int((np.linalg.norm(p-d['goals'],axis=1)<.3).sum())
    if view:
        view.draw(states,d['goals'],d['obstacles'],t/10,cross,n,len(received))
        time.sleep(.04)
    elif t%2==0 or n==8:
        ax.set_title(f'ROS 2 Jazzy    |    PPO on CPU    |    t = {t/10:.1f} s    |    Arrived {n}/8',fontsize=11)
        label.set_text(f'/navrl/observation    →    /navrl/velocity     ·     {len(received)} replies')
        fig.canvas.draw()
        fig.canvas.flush_events()
    if t in (97,171) and os.environ.get('NAVRL_CAPTURE'):
        Path(f'snap_{name}_{t}').touch()
        time.sleep(2) if view else plt.pause(1.3)
    if n==8:break
np.savez_compressed(name+'_ros.npz',position=states,commands=received)
ref=Path(name+'.npz')
err=float(np.max(np.abs(np.load(ref)['position'][:len(states)]-states))) if ref.exists() else None
print(json.dumps(dict(case=name,arrived=n,steps=t,replies=len(received),max_error=err)),flush=True)
if os.environ.get('NAVRL_CAPTURE'):Path(f'snap_{name}_end').touch()
time.sleep(4) if view else plt.pause(3)
plt.close(fig)
loop.shutdown()
for node in [world,policy]:node.destroy_node()
rclpy.shutdown()
