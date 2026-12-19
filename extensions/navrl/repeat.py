"""Run matched NavRL experiments on 20 maps, one directory per seed."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import os
from pathlib import Path

SEEDS = range(20)
CASES = ('multi-robot', 'multi-robot_masked', 'cross', 'cross_masked')


def run_seed(job):
    seed, root = job
    os.environ['NAVRL_MAP_SEED'] = str(seed)
    import bench
    folder = root / f'{seed:02d}'
    folder.mkdir(parents=True, exist_ok=True)
    os.chdir(folder)
    for cross in (False, True):
        for mask in (False, True):
            bench.torch.manual_seed(0)
            bench.run('multi-robot', mask, cross)
    print('finished', seed, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--workers', type=int, default=2)
    parser.add_argument('--output', type=Path, default=Path('runs'))
    args = parser.parse_args()
    os.environ.update(MPLBACKEND='Agg', CUDA_VISIBLE_DEVICES='', OMP_NUM_THREADS='1',
                      OPENBLAS_NUM_THREADS='1')
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        list(pool.map(run_seed, [(s, args.output.resolve()) for s in SEEDS]))
