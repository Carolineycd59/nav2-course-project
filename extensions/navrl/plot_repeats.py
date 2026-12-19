"""Plot matched map-level outcomes. Requires Noto Sans CJK JP."""
import csv
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np
from summarize import OUT, CASES, SEEDS

plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'axes.unicode_minus': False,
                     'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.edgecolor': '#a7b2bb', 'text.color': '#172f43'})
colors = ['#006c86', '#cc5428']
labels = ['保留邻机状态', '邻机状态置零']
with (OUT/'by_seed.csv').open() as stream:
    rows = {(r['case'], int(r['seed'])): r for r in csv.DictReader(stream)}


def values(case, key):
    return np.array([float(rows[case, seed][key]) for seed in SEEDS])


def finish(fig, name):
    handles = [Line2D([], [], marker='o', lw=0, color=c, label=l) for c, l in zip(colors, labels)]
    fig.legend(handles=handles, ncol=2, loc='upper right', frameon=False, bbox_to_anchor=(.98,.99))
    fig.savefig(OUT/name, dpi=240, facecolor='white')


fig, axes = plt.subplots(2, 2, figsize=(10, 7.2))
fig.subplots_adjust(left=.09, right=.98, top=.85, bottom=.09, hspace=.46, wspace=.24)
fig.suptitle('八机避障实验   /   每点代表一张地图，横线为均值', x=.04, ha='left', y=.965, fontsize=14)
for ax, (key, label) in zip(axes.flat, [
        ('arrival_pct','到达率（%）'), ('min_pair_m','最小机间中心距（m）'),
        ('min_edge_m','最小静态边界余量（m）'), ('mean_path_m','平均行程（m）')]):
    ax.set_title(label, loc='left', fontsize=12)
    ax.grid(axis='y', alpha=.22)
    for i, case in enumerate(CASES):
        y = values(case, key)
        ax.scatter(i+np.linspace(-.22,.22,len(y)), y, s=24, color=colors[i%2], alpha=.72)
        ax.hlines(y.mean(), i-.29, i+.29, color='#132e44', lw=2.2)
    ax.set_xticks(range(4), ['平行·保留','平行·置零','交叉·保留','交叉·置零'])
    ax.margins(y=.13)
    if key=='min_edge_m':
        ax.axhline(0, color='#555555', ls='--', lw=1)
finish(fig, 'overview.png')

fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
fig.subplots_adjust(left=.09, right=.98, top=.86, bottom=.10, hspace=.45)
fig.suptitle('交叉目标   /   同一地图上的两次运行', x=.04, ha='left', y=.965, fontsize=15)
for ax, (key, label) in zip(axes, [('arrivals','到达数量（台）'), ('min_pair_m','最小机间中心距（m）'),
                                   ('min_edge_m','最小静态边界余量（m）')]):
    ax.set_title(label, loc='left', fontsize=12)
    ax.grid(axis='y', alpha=.22)
    pair = [values(case,key) for case in CASES[2:]]
    x = np.array(SEEDS)
    ax.plot([x-.08,x+.08], pair, color='#a7b2bb', lw=1.6, zorder=1)
    for j, y in enumerate(pair):
        ax.scatter(x+(j-.5)*.16, y, s=36, color=colors[j], zorder=3)
    ax.margins(y=.14, x=.025)
    if key == 'min_edge_m':
        ax.axhline(0, color='#555555', ls='--', lw=1)
    if key == 'arrivals':
        ax.set_yticks(range(int(np.min(pair)),9))
axes[-1].set_xticks(list(SEEDS))
axes[-1].set_xlabel('地图随机种子')
finish(fig, 'cross-paired.png')
