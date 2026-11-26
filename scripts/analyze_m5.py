#!/usr/bin/env python3
"""Analyse the M5 controlled experiments (tests A-E).

Inputs
  A  results/reports/m2_tuning_summary.csv         (M2 tuning runs, 3 per controller; analyze_m2_tuning.py)
  B,D,E  data/raw/m5/trials.csv + per-trial traces and plans (10 trials per configuration)
         reference: the 10 baseline trials of the M4 gate set, data/raw/m4_gate (same frozen
         configuration, run on its own)
         harness failures: a trial that produced no result at all (the mission never started, see
         docs/05) is replaced by its re-run from data/raw/m5_reruns (same id and noise seed); the
         number replaced is reported in the table
  C  data/raw/m5/C_planner/<planner>.csv            (deterministic planning benchmark)

Definitions
  path tracking error  for every trace sample (5 Hz) while a goal is active, the distance from
                       the true robot position to the global plan of that goal attempt (first
                       plan, polyline); reported as the mean over the mission
  final pose error     final_loc_err_m: |estimate - truth| when the mission ends (m)
  min clearance        smallest body clearance seen by the front/back lidars (m)
  path clearance (C)   smallest distance from a planned pose to an occupied map cell (m)

Writes results/reports/m5_tables.md and results/plots/m5_<test>.png
"""

import csv
import math
import os
import statistics

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
M4 = os.path.join(REPO, 'data', 'raw', 'm4_gate')
RERUNS = os.path.join(REPO, 'data', 'raw', 'm5_reruns')
M5 = os.path.join(REPO, 'data', 'raw', 'm5')
REPORTS = os.path.join(REPO, 'results', 'reports')
PLOTS = os.path.join(REPO, 'results', 'plots')

TESTS = {
    'B': ('Maximum linear speed', 'speed_limit_mps',
          [('baseline', 0.3), ('B_speed_0.2', 0.2), ('B_speed_0.5', 0.5)]),
    'D': ('Odometry noise level', 'noise',
          [('baseline', 'none'), ('D_noise_low', 'low'), ('D_noise_high', 'high')]),
    'E': ('Obstacle density (boxes on route)', 'obstacles',
          [('baseline', 0), ('E_density_2', 2), ('E_density_4', '4 (2 off route)'),
           ('E_density_4_route', '4 on route')]),
}


def fnum(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def read(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def ms(vals, fmt='{:.2f}'):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return 'n/a'
    if len(vals) == 1:
        return fmt.format(vals[0])
    return f'{fmt.format(statistics.mean(vals))} ± {fmt.format(statistics.stdev(vals))}'


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy)


def tracking_error(data_dir, trial_id):
    """Mean distance (m) from the true path to the active goal's plan; nan if no plans file."""
    pp = os.path.join(data_dir, f'{trial_id}_plans.csv')
    tp = os.path.join(data_dir, f'{trial_id}_trace.csv')
    if not (os.path.exists(pp) and os.path.exists(tp)):
        return math.nan
    plans = {}
    for r in read(pp):
        plans.setdefault(int(r['goal']), {}).setdefault(int(r['attempt']), []).append((float(r['x']), float(r['y'])))
    errs = []
    for r in read(tp):
        if r['state'] != 'ACTIVE':
            continue
        g = int(r['goal'])
        if g not in plans:
            continue
        pts = plans[g][max(plans[g])]
        p = (float(r['true_x']), float(r['true_y']))
        errs.append(min(seg_dist(p, pts[i], pts[i + 1]) for i in range(len(pts) - 1)) if len(pts) > 1 else math.nan)
    errs = [e for e in errs if not math.isnan(e)]
    return statistics.mean(errs) if errs else math.nan


def load_trials():
    rows = []
    for d in (M4, M5):
        p = os.path.join(d, 'trials.csv')
        if os.path.exists(p):
            for r in read(p):
                r['_dir'] = d
                rows.append(r)
    reruns = {}
    p = os.path.join(RERUNS, 'trials.csv')
    if os.path.exists(p):
        for r in read(p):
            r['_dir'] = RERUNS
            r['_rerun'] = True
            reruns[r['trial_id']] = r
    out = []
    for r in rows:
        if r['termination'].startswith('no result') and r['trial_id'] in reruns:
            out.append(reruns[r['trial_id']])
        else:
            out.append(r)
    return out


def test_table(rows, key, title, var, configs):
    lines = [f'### Test {key}: {title}', '',
             f'| Config | {var} | n | Re-run | Success | Mission time (s) | Path tracking err (m) | Final pose err (m) | '
             'Final goal err (m) | Recovery events | Min clearance (m) | Collisions |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    data = {}
    for cfg, val in configs:
        rs = [r for r in rows if r['config_id'] == cfg and (cfg != 'baseline' or r['_dir'] == M4)]
        if not rs:
            continue
        n = len(rs)
        succ = sum(fnum(r['success']) == 1 for r in rs)
        te = [tracking_error(r['_dir'], r['trial_id']) for r in rs]
        d = dict(
            time=[fnum(r['mission_time_s']) for r in rs if fnum(r['success']) == 1],
            track=te,
            loc=[fnum(r['final_loc_err_m']) for r in rs],
            goal=[fnum(r['final_goal_err_m']) for r in rs],
            rec=[fnum(r['recovery_events']) for r in rs],
            clear=[fnum(r['min_clearance_m']) for r in rs],
            coll=sum(fnum(r['collision']) == 1 for r in rs), n=n, succ=succ)
        data[val] = d
        rerun = sum(bool(r.get('_rerun')) for r in rs)
        lines.append(f'| {cfg} | {val} | {n} | {rerun} | {succ}/{n} ({100 * succ / n:.0f} %) | {ms(d["time"], "{:.1f}")} | '
                     f'{ms(d["track"], "{:.3f}")} | {ms(d["loc"], "{:.3f}")} | {ms(d["goal"], "{:.3f}")} | '
                     f'{ms(d["rec"], "{:.1f}")} | {min(d["clear"]):.3f} | {d["coll"]} |')
    lines += ['', 'Mission time over successful trials; other columns over all trials; mean ± sample std. '
              '"Re-run": trials whose first run produced no result (harness failure, docs/05) and were '
              're-run with the same id and seed.', '']
    return lines, data


def plot_test(key, title, var, data, metrics):
    fig, axes = plt.subplots(1, len(metrics), figsize=(4.2 * len(metrics), 3.6))
    labels = [str(v) for v in data]
    for ax, (m, ylabel) in zip(np.atleast_1d(axes), metrics):
        vals = [[x for x in data[v][m] if not math.isnan(x)] for v in data]
        ax.boxplot(vals, labels=labels, showmeans=True)  # 'labels' (matplotlib < 3.9 on Jazzy)
        for i, vs in enumerate(vals):
            ax.scatter(np.full(len(vs), i + 1) + np.linspace(-0.08, 0.08, len(vs)), vs, s=10, alpha=0.6)
        ax.set_xlabel(var)
        ax.set_ylabel(ylabel)
        ax.grid(alpha=0.3)
    fig.suptitle(f'M5 test {key}: {title} (n per box shown in m5_tables.md)')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, f'm5_test_{key}.png'), dpi=120)


def test_a():
    p = os.path.join(REPORTS, 'm2_tuning_summary.csv')
    rows = read(p)
    lines = ['### Test A: P, PI and PID wheel-speed control (M2 tuning runs, ramp reference 1.0 m/s², '
             '0.3 m/s plateau)', '',
             '| Controller | Gains | n | RMSE (% of cmd) | Steady RMSE (%) | Overshoot (%) | Settling 2 % (s) |',
             '|---|---|---|---|---|---|---|']
    ctrls = [('none (feedforward only, step)', '—', 'open_loop'), ('P', 'kp 0.5', 'ramp_P_kp0.5'),
             ('PI (selected)', 'kp 0.5, ki 1.0', 'ramp_PI_kp0.5_ki1'),
             ('PID', 'kp 0.5, ki 0.5, kd 0.01', 'ramp_PID_kp0.5_ki0.5_kd0.01')]
    for c, gains, cfg in ctrls:
        rs = [r for r in rows if r['config'] == cfg]
        settle = [fnum(r['settling_s']) for r in rs]
        unsettled = sum(math.isnan(s) for s in settle)
        lines.append(f'| {c} | {gains} | {len(rs)} | {ms([fnum(r["rmse_pct"]) for r in rs])} | '
                     f'{ms([fnum(r["steady_rmse_pct"]) for r in rs])} | {ms([fnum(r["overshoot_pct"]) for r in rs])} | '
                     f'{ms(settle)}{f" ({unsettled} not settled)" if unsettled else ""} |')
    return lines + ['', 'Deterministic simulation: repeated runs differ only through scheduling jitter, so 3 runs per '
                    'controller suffice (standard deviations above). Full sweep and windup test: docs/03, '
                    '`results/reports/m2_tuning_table.md`.', '']


def read_map():
    meta = yaml.safe_load(open(os.path.join(REPO, 'maps', 'courier_map.yaml')))
    with open(os.path.join(REPO, 'maps', meta['image']), 'rb') as f:
        f.readline()
        line = f.readline()
        while line.startswith(b'#'):
            line = f.readline()
        w, h = map(int, line.split())
        f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    return img, meta['resolution'], meta['origin'][:2]


def test_c():
    from scipy import ndimage
    img, res, (ox, oy) = read_map()
    h = img.shape[0]
    dist = ndimage.distance_transform_edt(img != 0) * res
    lines = ['### Test C: global planner (deterministic; 6 route legs × 10 repetitions each)', '',
             '| Planner | Requests | Succeeded | Route length (m) | Distinct paths per leg | '
             'Round-trip time median (ms) | 90th pct (ms) | Min path clearance to map obstacles (m) |',
             '|---|---|---|---|---|---|---|---|']
    names = {'navfn': 'NavFn (Dijkstra, baseline)', 'navfn_astar': 'NavFn (A*)', 'smac2d': 'Smac 2D',
             'thetastar': 'Theta*'}
    per_leg = {}
    times = {}
    for key, name in names.items():
        p = os.path.join(M5, 'C_planner', f'{key}.csv')
        if not os.path.exists(p):
            continue
        rs = read(p)
        ok = [r for r in rs if r['ok'] == '1']
        legs = sorted({int(r['leg']) for r in rs})
        distinct = max(len({r['length_m'] for r in rs if int(r['leg']) == leg}) for leg in legs)
        length = sum(fnum(next(r['length_m'] for r in ok if int(r['leg']) == leg)) for leg in legs)
        per_leg[name] = [fnum(next(r['length_m'] for r in ok if int(r['leg']) == leg)) for leg in legs]
        w = sorted(fnum(r['wall_ms']) for r in rs)
        times[name] = w
        # Path clearance: the benchmark stores lengths only, so re-derive from the plans of the
        # baseline M5 trials is not possible per planner; clearance is computed by replanning
        # offline below when path points are available.
        cl = path_clearance(key, dist, res, ox, oy, h)
        lines.append(f'| {name} | {len(rs)} | {len(ok)} | {length:.2f} | {distinct} | {statistics.median(w):.1f} | '
                     f'{w[int(0.9 * len(w))]:.1f} | {cl} |')
    lines += ['', 'Round-trip time is wall clock from sending the ComputePathToPose goal to receiving the '
              'path, measured while four simulation workers ran in parallel (all planners under the same load). '
              'The planner-reported planning_time is in simulated time with 10 ms resolution and is not used.', '']
    if per_leg:
        fig, axes = plt.subplots(1, 2, figsize=(10, 3.8))
        x = np.arange(1, 7)
        for i, (name, ls) in enumerate(per_leg.items()):
            axes[0].bar(x + (i - 1.5) * 0.2, ls, width=0.2, label=name)
        axes[0].set_xlabel('route leg')
        axes[0].set_ylabel('planned length (m)')
        axes[0].legend(fontsize=7)
        axes[0].grid(alpha=0.3)
        axes[1].boxplot(list(times.values()), labels=[n.split(' (')[0] for n in times], showmeans=True)
        axes[1].set_ylabel('request round trip (ms, wall)')
        axes[1].grid(alpha=0.3)
        fig.suptitle('M5 test C: planner comparison')
        fig.tight_layout()
        fig.savefig(os.path.join(PLOTS, 'm5_test_C.png'), dpi=120)
    return lines


def path_clearance(key, dist, res, ox, oy, h):
    p = os.path.join(M5, 'C_planner', f'{key}_paths.csv')
    if not os.path.exists(p):
        return 'n/a'
    best = math.inf
    for r in read(p):
        c = int((float(r['x']) - ox) / res)
        row = h - 1 - int((float(r['y']) - oy) / res)
        best = min(best, dist[row, c])
    return f'{best:.2f}'


def main():
    os.makedirs(PLOTS, exist_ok=True)
    rows = load_trials()
    lines = ['# M5 controlled experiments', '',
             'Baseline (frozen): `worlds/tugbot_warehouse_m1.sdf`, start world (3, −3, 0), '
             '`maps/courier_map.yaml`, route `config/waypoints.yaml` (6 goals, ≈ 52 m), '
             '`config/nav2_params.yaml` (NavFn, Regulated Pure Pursuit at 0.3 m/s, AMCL on the omni scan), '
             'no added odometry noise, no extra obstacles. Baseline trials: `data/raw/m4_gate` (M4 gate set, config `baseline`).', '']
    lines += test_a()
    for key, (title, var, configs) in TESTS.items():
        t, data = test_table(rows, key, title, var, configs)
        lines += t
        if key == 'B':
            plot_test(key, title, var, data, [('time', 'mission time (s)'), ('track', 'mean tracking error (m)')])
        elif key == 'D':
            plot_test(key, title, var, data, [('loc', 'final pose error (m)'), ('rec', 'recovery events')])
        else:
            plot_test(key, title, var, data, [('time', 'mission time (s)'), ('clear', 'min body clearance (m)')])
    lines += test_c()
    with open(os.path.join(REPORTS, 'm5_tables.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
