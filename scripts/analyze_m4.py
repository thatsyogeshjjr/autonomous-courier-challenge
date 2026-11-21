#!/usr/bin/env python3
"""Analyse M4 mission trials.

Reads data/raw/m4/trials.csv (one row per trial, written by mission_manager) and the per-trial
traces data/raw/m4/<trial_id>_trace.csv.

Success definition (fixed before testing, see mission_manager.py): all waypoints SUCCEEDED,
true position within 0.5 m of each goal when Nav2 reported success, no collision (body
clearance from the front/back lidars never below 0.02 m), mission time within 900 s.

Writes:
  results/reports/m4_mission_summary.md   per-config success rate and metric statistics,
                                          plus the full per-trial table
  results/plots/m4_trajectories.png        true trajectories of every trial on the map
"""

import csv
import math
import os
import statistics
import sys

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
REPORTS = os.path.join(REPO, 'results', 'reports')
PLOTS = os.path.join(REPO, 'results', 'plots')


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def stat(vals):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return 'n/a'
    if len(vals) == 1:
        return f'{vals[0]:.2f}'
    return f'{statistics.mean(vals):.2f} ± {statistics.stdev(vals):.2f}'


def read_pgm(path):
    with open(path, 'rb') as f:
        f.readline()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        return np.frombuffer(f.read(), np.uint8).reshape(h, w)


def summarize(rows):
    by_cfg = {}
    for r in rows:
        by_cfg.setdefault(r['config_id'], []).append(r)
    out = ['| Config | Trials | Success | Success rate | Mission time (s) | Actual path (m) | '
           'Path efficiency | Min clearance (m) | Collisions | Recovery events | Final goal err (m) |',
           '|---|---|---|---|---|---|---|---|---|---|---|']
    for cfg, rs in by_cfg.items():
        n = len(rs)
        s = sum(int(fnum(r['success']) == 1) for r in rs)
        ok = [r for r in rs if fnum(r['success']) == 1]
        out.append(
            f'| {cfg} | {n} | {s} | {100 * s / n:.0f} % | {stat([fnum(r["mission_time_s"]) for r in ok])} | '
            f'{stat([fnum(r["actual_len_m"]) for r in ok])} | {stat([fnum(r["path_efficiency"]) for r in ok])} | '
            f'{min((fnum(r["min_clearance_m"]) for r in rs), default=math.nan):.2f} | '
            f'{sum(int(fnum(r["collision"]) == 1) for r in rs)} | '
            f'{sum(int(fnum(r["recovery_events"]) or 0) for r in rs if not math.isnan(fnum(r["recovery_events"])))} | '
            f'{stat([fnum(r["final_goal_err_m"]) for r in rs])} |')
    out.append('')
    out.append('Statistics are mean ± sample standard deviation over successful trials; min clearance, '
               'collisions and recovery events are over all trials.')
    return out


def main():
    data_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(REPO, 'data', 'raw', 'm4')
    tag = sys.argv[2] if len(sys.argv) > 2 else 'm4'
    with open(os.path.join(data_dir, 'trials.csv'), newline='') as f:
        rows = list(csv.DictReader(f))
    lines = [f'# {tag.upper()} mission trials', '', *summarize(rows), '', '## All trials', '',
             '| Trial | Config | Success | Termination | Goals | Time (s) | Planned (m) | Actual (m) | '
             'Min clear. (m) | Collision | Nav2 rec. | Retries | Final goal err (m) | Final loc. err (m) | Outcomes |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append(' | '.join(['', r['trial_id'], r['config_id'], r['success'], r['termination'],
                                 f'{r["goals_reached"]}/{r["goals_total"]}', r['mission_time_s'],
                                 r['planned_len_m'], r['actual_len_m'], r['min_clearance_m'], r['collision'],
                                 r['nav2_recoveries'], r['mission_retries'], r['final_goal_err_m'],
                                 r['final_loc_err_m'], r['goal_outcomes'], '']).strip())
    os.makedirs(REPORTS, exist_ok=True)
    with open(os.path.join(REPORTS, f'{tag}_mission_summary.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    meta = yaml.safe_load(open(os.path.join(REPO, 'maps', 'courier_map.yaml')))
    img = read_pgm(os.path.join(REPO, 'maps', meta['image']))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = img.shape
    wp = yaml.safe_load(open(os.path.join(REPO, 'ros2_ws/src/courier_bringup/config/waypoints.yaml')))['waypoints']
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=(ox, ox + w * res, oy, oy + h * res))
    for r in rows:
        p = os.path.join(data_dir, f'{r["trial_id"]}_trace.csv')
        if not os.path.exists(p):
            continue
        with open(p, newline='') as f:
            tr = list(csv.DictReader(f))
        x = [fnum(t['true_x']) for t in tr]
        y = [fnum(t['true_y']) for t in tr]
        ok = fnum(r['success']) == 1
        ax.plot(x, y, lw=0.8, alpha=0.7, color='tab:blue' if ok else 'tab:red')
    ax.plot([p['x'] for p in wp], [p['y'] for p in wp], 'o', color='orange', ms=8, label='waypoints')
    for i, p in enumerate(wp):
        ax.annotate(str(i + 1), (p['x'], p['y']), xytext=(5, 5), textcoords='offset points', color='orange')
    ax.plot([], [], color='tab:blue', label='successful trial (true path)')
    ax.plot([], [], color='tab:red', label='failed trial (true path)')
    ax.set_xlim(-16, 12)
    ax.set_ylim(-10, 12)
    ax.set_xlabel('map x (m)')
    ax.set_ylabel('map y (m)')
    ax.legend(loc='lower left', fontsize=8)
    ax.set_title(f'{tag.upper()}: true robot trajectories, {len(rows)} trials')
    fig.tight_layout()
    os.makedirs(PLOTS, exist_ok=True)
    fig.savefig(os.path.join(PLOTS, f'{tag}_trajectories.png'), dpi=120)


if __name__ == '__main__':
    main()
