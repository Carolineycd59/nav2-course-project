"""Render the two ROS trajectories. Requires ffmpeg on PATH."""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.animation import FFMpegWriter
import os
matplotlib.rcParams['animation.ffmpeg_path']=os.getenv('FFMPEG','ffmpeg')
fig,axs=plt.subplots(1,2,figsize=(14,8),facecolor='#101c2c')
fig.subplots_adjust(left=.04,right=.96,bottom=.10,top=.87,wspace=.08)
fig.text(.05,.932,'NavRL    /    ROS 2 Jazzy',color='white',fontsize=21,weight='bold')
fig.text(.05,.042,'Square   start        Star   goal        Circle   current position             |             100 static obstacles     ·     0.1 s simulation step',color='#bbccde',fontsize=13)
timer=fig.text(.95,.932,'',ha='right',fontsize=20,color='#67e6d5')
pal=['#0066c0','#ce4c13','#189e5c','#904cc6','#ec3264','#067e88','#88562a','#778022']
cases=[]
for ax,n,title in zip(axs,['multi-robot','cross'],['Parallel goals','Crossing goals']):
    ref=np.load(n+'.npz')
    p=np.load(n+'_ros.npz')['position']
    assert np.array_equal(p,ref['position'][:len(p)])
    g=ref['goal'][0]
    ax.set(aspect='equal',xlim=(-20,20),ylim=(-20,20),xticks=[],yticks=[],facecolor='#f5f8fc')
    for x,y,r in ref['obstacles']: ax.add_patch(Circle((x,y),r,color='#929fb0'))
    ax.scatter(*p[0].T,c=pal,s=55,marker='s')
    ax.scatter(*g.T,c=pal,s=140,marker='*')
    lines=[ax.plot([],[],lw=2.1,color=c)[0] for c in pal]
    pts=ax.scatter(*p[0].T,c=pal,s=68,edgecolors='white',zorder=4)
    label=ax.set_title('',color='white',pad=10,fontsize=15)
    cases.append((p,g,title,lines,pts,label))
w=FFMpegWriter(fps=10,codec='libx264',extra_args=['-pix_fmt','yuv420p','-crf','18','-threads','3'])
with w.saving(fig,'NavRL.mp4',100):
    for t in range(311):
        timer.set_text(f'{min(t,300)*.1:04.1f} s')
        for p,g,title,lines,pts,label in cases:
            j=min(t,len(p)-1)
            for k,line in enumerate(lines):line.set_data(*p[:j+1,k].T)
            pts.set_offsets(p[j])
            label.set_text(f'{title}       {sum(np.linalg.norm(p[j]-g,axis=1)<.3)}/8 arrived')
        w.grab_frame()
