"""Verify matched runs and export map-level statistics and trajectory arrays."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
from repeat import CASES, SEEDS
from encounters import closest

OUT = Path(__file__).resolve().parent / 'results' / 'repeated'
METRICS = ('arrival_pct', 'min_pair_m', 'min_edge_m', 'mean_path_m')


def save(name, rows):
    with (OUT/name).open('w', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def collect(root):
    positions, maps, goals = [], [], []
    for seed in SEEDS:
        batch = []
        for i, case in enumerate(CASES):
            path = root / f'{seed:02d}' / case
            meta = json.loads(path.with_suffix('.json').read_text())
            assert (meta['seed'], meta['case'], meta['steps'], meta['dt']) == (seed, case, 300, .1)
            with np.load(path.with_suffix('.npz')) as data:
                p, o, g = (data[k] for k in ('position', 'obstacles', 'goal'))
            assert p.shape == (301, 8, 2) and o.shape == (100, 3)
            assert np.isfinite(p).all() and np.isfinite(o).all()
            if i == 0:
                maps.append(o)
            assert np.array_equal(maps[-1], o)
            if seed == 0:
                with np.load(OUT.parent / (case+'.npz')) as original:
                    for key, value in [('position', p), ('goal', g), ('obstacles', o)]:
                        assert np.array_equal(original[key], value), (case, key)
                goals.append(g[0])
            if seed == 0 and i == 0:
                starts = p[0]
            assert np.array_equal(p[0], starts) and np.all(g == goals[i])
            batch.append(p)
        positions.append(batch)
    assert len({x.tobytes() for x in maps}) == len(SEEDS)
    assert np.array_equal(goals[0], goals[1]) and np.array_equal(goals[2], goals[3])
    assert np.array_equal(goals[0][::-1], goals[2])
    np.savez_compressed(OUT/'trajectories.npz', position=positions, obstacles=maps,
                        goal=goals, seed=list(SEEDS), case=CASES, dt=.1)


def analyze():
    with np.load(OUT/'trajectories.npz') as data:
        assert list(data['case']) == list(CASES) and list(data['seed']) == list(SEEDS)
        positions, maps, goals = data['position'], data['obstacles'], data['goal']
    rows, summary, comparisons = [], [], []
    a, b = np.triu_indices(8, 1)
    for i, case in enumerate(CASES):
        group = []
        for seed, o in enumerate(maps):
            p = positions[seed, i]
            hits = np.linalg.norm(p[-1]-goals[i], axis=-1) < .3
            pair = closest(p[:, a]-p[:, b])[0].min()
            edge = (closest(p[:, :, None]-o[:, :2])[0]-o[:, 2]).min(axis=(0, 2))
            lengths = np.linalg.norm(np.diff(p, axis=0), axis=-1).sum(0)
            group.append(dict(case=case, seed=seed, arrivals=hits.sum(), arrival_pct=100*hits.mean(),
                              min_pair_m=pair, min_edge_m=edge.min(), mean_path_m=lengths.mean(),
                              intruding_robots=(edge < 0).sum()))
        rows.extend(group)
        stats = dict(case=case, maps=len(group), arrivals=sum(r['arrivals'] for r in group),
                     attempts=len(group)*8, all_arrived_maps=sum(r['arrivals']==8 for r in group),
                     intrusion_maps=sum(r['min_edge_m']<0 for r in group))
        for metric in METRICS:
            values = [r[metric] for r in group]
            stats[metric+'_mean'] = np.mean(values)
            stats[metric+'_sd'] = np.std(values, ddof=1)
        summary.append(stats)
        if i % 2:
            for metric in METRICS:
                diff = np.array([r[metric]-m[metric] for r, m in zip(full, group)])
                comparisons.append(dict(scene=CASES[i-1], metric=metric, mean_full_minus_masked=diff.mean(),
                                        sd=diff.std(ddof=1), positive=(diff>0).sum(),
                                        equal=(diff==0).sum(), negative=(diff<0).sum()))
        else:
            full = group
    save('by_seed.csv', rows)
    save('summary.csv', summary)
    save('paired.csv', comparisons)


if __name__ == '__main__':
    OUT.mkdir(parents=True, exist_ok=True)
    if len(sys.argv) > 1:
        collect(Path(sys.argv[1]))
    analyze()
