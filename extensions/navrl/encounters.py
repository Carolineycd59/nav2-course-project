"""Locate closest approaches by synchronous linear interpolation between samples."""
from pathlib import Path
import csv
import json
import sys
import numpy as np
import matplotlib.pyplot as plt


def closest(v):
    delta = np.diff(v, axis=0)
    u = np.clip(-(v[:-1]*delta).sum(-1) / np.maximum(1e-15, (delta**2).sum(-1)), 0, 1)
    distance = np.linalg.norm(v[:-1]+u[..., None]*delta, axis=-1)
    return distance, u


def analyze(root):
    fig, axes = plt.subplots(2, 1, figsize=(8.4, 5.6), sharex=True, layout='constrained')
    a, b = np.triu_indices(8, 1)
    rows = []
    for name, label, color in [('cross', 'Full observation', '#006c86'),
                               ('cross_masked', 'Neighbor states zeroed', '#bb4f21')]:
        data = np.load(root / (name+'.npz'))
        meta = json.loads((root / (name+'.json')).read_text())
        p, o = data['position'], data['obstacles']
        pair, u = closest(p[:, a]-p[:, b])
        edge, w = closest(p[:, :, None]-o[:, :2])
        edge -= o[:, 2]
        assert np.isclose(pair.min(), meta['min_pair_center_distance'])
        assert np.allclose(edge.min(axis=(0, 2)), meta['min_center_to_static_boundary'])
        t, j = np.unravel_index(pair.argmin(), pair.shape)
        k, r, h = np.unravel_index(edge.argmin(), edge.shape)
        dt = meta['dt']
        rows.append([name, a[j]+1, b[j]+1, (t+u[t,j])*dt, pair[t,j],
                     r+1, h+1, (k+w[k,r,h])*dt, edge[k,r,h]])
        for ax, values, stamp in zip(axes, (pair, edge), (rows[-1][3], rows[-1][-2])):
            y = values.reshape(len(values), -1).min(1)
            ax.plot((np.arange(len(y))+.5)*dt, y, lw=1.6, color=color, label=label)
            ax.scatter(stamp, y.min(), s=40, color=color, edgecolors='white', zorder=5)
    for ax, title in zip(axes, ('Closest robot pair (m)', 'Minimum signed clearance to obstacle boundary (m)')):
        ax.set_title(title, loc='left', fontsize=11)
        ax.grid(alpha=.2)
        ax.spines[['right','top']].set_visible(False)
        ax.set_xlim(0, 30)
    axes[0].legend(frameon=False, loc='lower right', bbox_to_anchor=(1, 1), ncol=2, fontsize=9)
    axes[1].axhline(0, ls='--', lw=1, color='#555555')
    axes[1].set_xlabel('Simulation time (s)')
    fig.savefig(root/'cross-distances.png', dpi=240)
    with (root/'encounters.csv').open('w', newline='') as stream:
        out = csv.writer(stream, lineterminator='\n')
        out.writerow(['case','robot_a','robot_b','pair_time_s','pair_distance_m',
                      'robot','obstacle','edge_time_s','edge_clearance_m'])
        out.writerows(rows)


if __name__ == '__main__':
    analyze(Path(sys.argv[1] if len(sys.argv)>1 else 'results'))
