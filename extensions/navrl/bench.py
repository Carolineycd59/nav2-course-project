import runpy, os, csv, sys, time, json
from pathlib import Path
import numpy as np, torch
import matplotlib.pyplot as plt
import agent
plt.show=lambda:None
torch.set_num_threads(1)
torch.manual_seed(0)
def run(case, mask=False, cross=False):
    mode=('cross' if cross else case)+('_masked' if mask else '')
    start=time.perf_counter()
    d=runpy.run_path(str(Path(agent.__file__).parent/(case+'-navigation.py')))['update'].__globals__
    d['ani']._draw_was_started=True
    d['ani'].event_source.stop()
    if cross:
        d['goals'].reverse()
        d['target_dirs']=[g-p for g,p in zip(d['goals'],d['robot_positions'])]
    if mask:d['get_dyn_obs_state']=lambda *a,**kw:torch.zeros(1,1,5,10)
    multi=case=='multi-robot'
    def snapshot():
        return np.array(d['robot_positions'] if multi else [d['robot_pos']]),np.array(d['goals'] if multi else [d['goal']])
    pp,gg=[ [x] for x in snapshot() ]
    positions=pp; goals=gg
    with torch.no_grad():
        for t in range(300):
            d['update'](t)
            p,g=snapshot()
            positions.append(p);goals.append(g)
    plt.close(d['fig'])
    p=np.array(positions);g=np.array(goals);o=np.array(d['obstacles'])
    assert np.isfinite(p).all()
    np.savez_compressed(mode+'.npz',position=p,goal=g,obstacles=o)
    dist=np.linalg.norm(p-g,axis=-1)
    hits=dist<d['GOAL_REACHED_THRESHOLD']
    first=[int(h.argmax()) if h.any() else None for h in hits.T]
    lengths=np.linalg.norm(np.diff(p,axis=0),axis=-1).sum(0)
    def minimum(v,delta):
        s=np.clip(-(v*delta).sum(-1)/np.maximum(1e-15,(delta*delta).sum(-1)),0,1)
        return np.linalg.norm(v+s[...,None]*delta,axis=-1)
    clearance=(minimum(p[:-1,:,None]-o[None,None,:,:2],np.diff(p,axis=0)[:,:,None])-o[:,2]).min((0,2))
    pair=None
    if multi:
        a,b=np.triu_indices(8,1)
        dif=p[:,a]-p[:,b]
        pair=float(minimum(dif[:-1],np.diff(dif,axis=0)).min())
    data=dict(case=mode,steps=300,dt=d['DT'],seed=d['SEED'],obstacles=len(o),first_steps=first,arrivals=int(hits.any(0).sum()) if case!='random' else int(np.any(g[1:]!=g[:-1],axis=-1).sum()+hits[-1].sum()),lengths=lengths.tolist(),min_center_to_static_boundary=clearance.tolist(),min_pair_center_distance=pair,wall_seconds=time.perf_counter()-start)
    print(data,flush=True)
    json.dump(data,open(mode+'.json','w'),indent=2)
if __name__=='__main__':
    for case in ('simple','random','multi-robot'):run(case)
    run('multi-robot',True)
    for mask in (False,True):run('multi-robot',mask,True)
