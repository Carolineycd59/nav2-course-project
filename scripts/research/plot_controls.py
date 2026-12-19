"""Plots of measured TF paths."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[2]
NAV = ROOT/'M7/patrol/results/ablation'


def read(f):
    with f.open(encoding='utf-8-sig') as fin:
        return list(csv.DictReader(fin))


def patrol():
    pts = yaml.safe_load((ROOT/'config/waypoint_catalog.yaml').read_text())['waypoints']
    meta = yaml.safe_load((ROOT/'maps/course_map.yaml').read_text())
    img = np.array(Image.open(ROOT/'maps/course_map.pgm'))
    x, y = meta['origin'][:2]
    h, w = np.array(img.shape)*meta['resolution']
    fig, axes = plt.subplots(1,3,figsize=(12.8,3.48),layout='constrained')
    for ax,row,title,color in zip(axes,read(NAV/'summary.csv'),['V2','V3 (+10%)','No cap'],['#285D9B','#008371','#B2562C']):
        ax.imshow(np.where(img<100,0.24,0.98),cmap='gray',vmin=0,vmax=1,extent=[x,x+w,y,y+h])
        for i in range(1,4):
            data=np.loadtxt(NAV/'normal'/row['method']/f'run_{i}'/'poses.csv',delimiter=',',skiprows=1)
            ax.plot(data[:,2],data[:,3],color=color,lw=1.6,alpha=.63)
        for k in ['HOME']+row['order'].split('-'):
            a,b=pts[k]['x'],pts[k]['y']
            ax.scatter(a,b,s=30,edgecolor='white',c=color,zorder=5)
            offset={'HOME':(-12,11),'P6':(-14,3),'P2':(-15,-3),'P4':(11,8),'P5':(0,13)}
            ax.annotate(k,(a,b),xytext=offset[k],textcoords='offset points',
                        ha='center',color='#132336',fontsize=9,weight='bold')
        ax.set_title(f"{title}    {float(row['nav_s']):.2f} s",color=color,weight='bold',pad=9)
        ax.set_xlabel('  →  '.join(row['order'].split('-')))
        ax.set_xticks([])
        ax.set_yticks([])
    fig.savefig(NAV/'paths.png',dpi=155)
    plt.close(fig)



if __name__ == "__main__":
    patrol()
