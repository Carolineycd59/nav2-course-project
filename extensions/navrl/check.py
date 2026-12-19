"""Validate stored trajectory data and export a compact comparison table."""
from pathlib import Path
import csv, json, sys
import numpy as np
root=Path(sys.argv[1]) if len(sys.argv)>1 else Path('results')
with (root/'summary.csv').open('w',newline='') as stream:
    writer=csv.writer(stream)
    writer.writerow(['case','seed','obstacles','arrivals','mean_length_m','min_pair_distance_m','min_center_to_static_edge_m','static_intrusions_robots'])
    for name in ['simple','random','multi-robot','multi-robot_masked','cross','cross_masked']:
        row=json.loads((root/(name+'.json')).read_text())
        data=np.load(root/(name+'.npz'))
        p=data['position']
        assert p.shape[0]==301 and np.isfinite(p).all()
        assert np.allclose(np.linalg.norm(np.diff(p,axis=0),axis=-1).sum(0),row['lengths'])
        if name!='random':
            assert row['arrivals']==int(np.sum(np.linalg.norm(p[-1]-data['goal'][-1],axis=1)<.3))
        if name in ('multi-robot','cross'):
            masked=np.load(root/(name+'_masked.npz'))
            assert np.array_equal(data['obstacles'],masked['obstacles'])
            assert np.array_equal(data['goal'],masked['goal'])
            ros=np.load(root/(name+'_ros.npz'))
            assert np.array_equal(p[:len(ros['position'])],ros['position'])
            assert np.array_equal(ros['commands'][:,0],np.arange(len(ros['commands'])))
        margins=np.array(row['min_center_to_static_boundary'])
        writer.writerow([name,row['seed'],row['obstacles'],row['arrivals'],np.mean(row['lengths']),row['min_pair_center_distance'],margins.min(),(margins<0).sum()])
