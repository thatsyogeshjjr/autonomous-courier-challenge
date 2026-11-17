#!/usr/bin/env python3
"""Analyse the M3 localization tests and maps.

Reads data/raw/m3/<label>_goals_trace.csv and <label>_goals_results.csv for each label in
LABELS (written by scripts/localization_test.py through run_m3_localization.sh).

Localization error = |map->base_link estimate - true pose| (xy, m), sampled at 10 Hz.
Odometry error     = |odom->base_link - true pose| (the odom origin is the start pose).

Writes:
  results/reports/m3_localization_table.md
  results/plots/m3_localization_error.png
  results/plots/m3_maps.png
"""

import csv
import math
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW = os.path.join(REPO, 'data', 'raw', 'm3')
REPORTS = os.path.join(REPO, 'results', 'reports')
PLOTS = os.path.join(REPO, 'results', 'plots')

# label -> description (one controlled change between consecutive rows)
LABELS = {
    'baseline': 'front-scan map + AMCL on front scan (original)',
    'newmap_amcl_front_scan': 'omni-scan map + AMCL on front scan',
    'newmap_amcl_omni_scan': 'omni-scan map + AMCL on omni scan',
}


def read(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def read_pgm(path):
    with open(path, 'rb') as f:
        f.readline()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(), np.uint8).reshape(h, w)


def main():
    os.makedirs(PLOTS, exist_ok=True)
    lines = ['# M3 localization and goal reaching', '',
             'Error = |estimate − ground truth| in the map frame, sampled at 10 Hz while driving the goal '
             'sequence. Goal distance is the true distance from the goal when Nav2 returned.', '',
             '| Configuration | Samples | Mean loc. err (m) | 95th pct (m) | Max (m) | Max odom err (m) | '
             'Goals SUCCEEDED | Max true goal dist on success (m) |',
             '|---|---|---|---|---|---|---|---|']
    fig, ax = plt.subplots(figsize=(9, 4.5))
    goal_tables = []
    for label, desc in LABELS.items():
        tpath = os.path.join(RAW, f'{label}_goals_trace.csv')
        rpath = os.path.join(RAW, f'{label}_goals_results.csv')
        if not (os.path.exists(tpath) and os.path.exists(rpath)):
            continue
        tr = read(tpath)
        res = read(rpath)
        t = np.array([fnum(r['t_s']) for r in tr])
        e = np.array([fnum(r['err_xy_m']) for r in tr])
        oe = np.array([fnum(r.get('odom_err_xy_m')) for r in tr])
        ok = [r for r in res if r['status'] == 'SUCCEEDED']
        max_ok = max((fnum(r['true_dist_to_goal_m']) for r in ok), default=math.nan)
        odom_max = f'{np.nanmax(oe):.3f}' if np.isfinite(oe).any() else 'not logged'
        lines.append(f'| {desc} | {len(e)} | {np.nanmean(e):.3f} | {np.nanpercentile(e, 95):.3f} | '
                     f'{np.nanmax(e):.3f} | {odom_max} | {len(ok)}/{len(res)} | {max_ok:.3f} |')
        ax.plot(t - t[0], e, label=desc, lw=1.2)
        goal_tables.append((desc, res))
    lines += ['', '## Per-goal results', '']
    for desc, res in goal_tables:
        lines += [f'**{desc}**', '', '| Goal (m) | Plan ends from goal (m) | Nav2 | True dist (m) | '
                  'Loc. err at end (m) | Time (s) |', '|---|---|---|---|---|---|']
        for r in res:
            lines.append(f'| ({fnum(r["goal_x"]):g}, {fnum(r["goal_y"]):g}) | {fnum(r["plan_end_to_goal_m"]):.2f} | '
                         f'{r["status"]} | {fnum(r["true_dist_to_goal_m"]):.2f} | {fnum(r["amcl_err_m"]):.2f} | '
                         f'{fnum(r["nav_time_s"]):.1f} |')
        lines.append('')
    ax.set_xlabel('time since test start (s, simulated)')
    ax.set_ylabel('localization error |est − true| (m)')
    ax.set_yscale('symlog', linthresh=0.1)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title('M3 localization error while driving the goal sequence')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'm3_localization_error.png'), dpi=130)

    # Map comparison
    maps = [('maps/courier_map_front_scan.yaml', 'front scan (5 m, ±84°)'),
            ('maps/courier_map.yaml', 'omni scan slice (20 m, 360°)')]
    fig, axes = plt.subplots(1, 2, figsize=(11, 7))
    wp = yaml.safe_load(open(os.path.join(REPO, 'ros2_ws/src/courier_bringup/config/waypoints.yaml')))['waypoints']
    for a, (path, title) in zip(axes, maps):
        meta = yaml.safe_load(open(os.path.join(REPO, path)))
        img = read_pgm(os.path.join(REPO, os.path.dirname(path), meta['image']))
        res, (ox, oy) = meta['resolution'], meta['origin'][:2]
        h, w = img.shape
        a.imshow(img, cmap='gray', vmin=0, vmax=255, extent=(ox, ox + w * res, oy, oy + h * res))
        a.plot([p['x'] for p in wp], [p['y'] for p in wp], 'o--', color='tab:red', ms=5, label='M4 waypoints')
        a.plot(0, 0, 'g^', ms=8, label='start')
        a.set_xlim(-19, 13)
        a.set_ylim(-19, 22)
        a.set_title(title)
        a.set_xlabel('map x (m)')
        a.set_ylabel('map y (m)')
    axes[1].legend(loc='lower left', fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, 'm3_maps.png'), dpi=110)

    with open(os.path.join(REPORTS, 'm3_localization_table.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
