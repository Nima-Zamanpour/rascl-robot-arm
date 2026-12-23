#!/usr/bin/env python3
"""Draw the README figures from the calibration and trajectory files.

Usage: python3 tools/plot_task1.py   (needs numpy, pyyaml and matplotlib)
"""

import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from generate_task1 import PACKAGE, REPO, load_polar  # noqa: E402
from rascl_wp3_ss26_group2.trajectory import read_csv  # noqa: E402

INK, MUTED, GRID = '#191919', '#666666', '#e4e4e4'
BLUE, ORANGE = '#257de0', '#f47230'
IMAGES = REPO / 'docs' / 'images'

plt.rcParams.update({
    'font.size': 10, 'text.color': INK, 'axes.labelcolor': MUTED,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'axes.edgecolor': GRID,
    'axes.spines.top': False, 'axes.spines.right': False, 'savefig.dpi': 160,
})


def plot_workspace(plane):
    layout = yaml.safe_load((PACKAGE / 'data' / 'task1_layout.yaml').read_text(encoding='utf-8'))
    with (REPO / 'calib_points.csv').open(newline='') as stream:
        points = np.array([[float(v) for v in row[3:]] for row in csv.reader(stream)][6:])
    points = np.unique(points, axis=0)

    fig, ax = plt.subplots(figsize=(7.2, 4.9))
    angle = np.linspace(0, np.pi, 200)
    ox, oy = plane.origin * 1000
    inner, outer = plane.radius_min * 1000, plane.radius_max * 1000
    ax.fill(np.r_[ox + outer * np.cos(angle), ox + inner * np.cos(angle[::-1])],
            np.r_[oy + outer * np.sin(angle), oy + inner * np.sin(angle[::-1])],
            color=BLUE, alpha=0.10, lw=0)
    ax.text(ox, oy + 62, f'reachable ring\n{inner:.0f} to {outer:.0f} mm', ha='center', color=MUTED)
    ax.plot(ox, oy, '+', color=INK, ms=12, mew=2)
    ax.text(ox + 10, oy + 6, 'robot base', color=MUTED)
    ax.scatter(points[:, 0], points[:, 1], s=64, color=BLUE, edgecolor='white', lw=2, zorder=3,
               label='measured calibration square')
    spots = {'cube1': 'cube 1', 'pair': 'cubes 2 + 3', 'park': 'parking spot', 'goal': 'tower'}
    xy = np.array([layout[key] for key in spots])
    ax.scatter(xy[:, 0], xy[:, 1], s=190, marker='s', facecolor='none', edgecolor=ORANGE, lw=2,
               zorder=4, label='Task 1 cube position')
    for (x, y), name in zip(xy, spots.values()):
        ax.annotate(name, (x, y), xytext=(0, 12), textcoords='offset points', ha='center')
    ax.set(xlabel='plate x (mm)', ylabel='plate y (mm)', aspect='equal',
           xlim=(-290, 290), ylim=(-15, 285))
    ax.grid(color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=2)
    fig.savefig(IMAGES / 'workspace.png', bbox_inches='tight', facecolor='white')


def plot_trajectory():
    _, points = read_csv(PACKAGE / 'data' / 'task1_trajectory.csv')
    time = np.array([p.time for p in points])
    positions = np.array([p.positions for p in points])
    titles = ('Shoulder (rad)', 'Upper arm (rad)', 'Lower arm (rad)',
              'Gripper shaft (rad, 0 = open)')
    fig, axes = plt.subplots(4, 1, figsize=(7.2, 6.4), sharex=True)
    for ax, values, title in zip(axes, positions.T, titles):
        ax.plot(time, values, color=BLUE, lw=2)
        ax.set_title(title, loc='left', fontsize=10)
        ax.grid(color=GRID, lw=0.6)
        ax.margins(x=0.01, y=0.12)
    axes[-1].set_xlabel('time (s)')
    fig.tight_layout()
    fig.savefig(IMAGES / 'task1_trajectory.png', facecolor='white')


if __name__ == '__main__':
    IMAGES.mkdir(parents=True, exist_ok=True)
    plot_workspace(load_polar()[0])
    plot_trajectory()
