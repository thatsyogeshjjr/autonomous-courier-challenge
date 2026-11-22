#!/usr/bin/env python3
"""Analyse the M2 tuning runs (data/raw/m2_tuning, from scripts/run_m2_tuning.py).

Per run, per wheel (then averaged over left and right), with r_max = commanded steady speed:
  RMSE           sqrt(mean((ref - meas)^2)) over all samples with ref > 0 (zero-speed samples
                 excluded, as the brief requires), as % of r_max
  steady RMSE    same over the last 3 s of the plateau (ref == r_max)
  overshoot      (max meas during the plateau - r_max) / r_max, %
  settling       time from the first non-zero reference until |meas - ref| stays within 2 % of
                 r_max for the rest of the plateau (s); blank if it never settles
  peak correction  max |out - ref|: how hard the PID pushes beyond the feedforward (rad/s)
Open loop: the actuator acceleration is the slope of the measured rise (rad/s^2).

Writes results/reports/m2_tuning_summary.csv, results/reports/m2_tuning_table.md and
results/plots/m2_tuning.png
"""

import csv
import glob
import math
import os
import re
import statistics

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW = os.path.join(REPO, 'data', 'raw', 'm2_tuning')
REPORTS = os.path.join(REPO, 'results', 'reports')
PLOTS = os.path.join(REPO, 'results', 'plots')
STEADY = 3.0
BAND = 0.02


def load(path):
    with open(path, newline='') as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def wheel_metrics(rows, side):
    ref, meas, out = f'ref_{side}_radps', f'meas_{side}_radps', f'out_{side}_radps'
    active = [r for r in rows if r[ref] > 1e-6]
    if not active:
        return None
    rmax = max(r[ref] for r in active)
    t0 = active[0]['t_s']
    plateau = [r for r in active if r[ref] >= rmax - 1e-9]
    t_end = plateau[-1]['t_s']
    plateau = [r for r in active if r['t_s'] <= t_end]  # rise + plateau, before ramp-down
    rmse = math.sqrt(sum((r[ref] - r[meas]) ** 2 for r in active) / len(active))
    steady = [r for r in plateau if r['t_s'] >= t_end - STEADY]
    srmse = math.sqrt(sum((r[ref] - r[meas]) ** 2 for r in steady) / len(steady))
    overshoot = max(0.0, (max(r[meas] for r in plateau) - rmax) / rmax) * 100
    settle = math.nan
    for i in range(len(plateau)):
        if all(abs(r[ref] - r[meas]) <= BAND * rmax for r in plateau[i:]):
            settle = plateau[i]['t_s'] - t0
            break
    corr = max(abs(r[out] - r[ref]) for r in active)
    # Rise slope (open loop): fit between 10 % and 90 % of r_max on the first rise.
    rise = [r for r in plateau if 0.1 * rmax <= r[meas] <= 0.9 * rmax]
    slope = math.nan
    if len(rise) >= 3:
        n = len(rise)
        mt = sum(r['t_s'] for r in rise) / n
        my = sum(r[meas] for r in rise) / n
        den = sum((r['t_s'] - mt) ** 2 for r in rise)
        if den > 0:
            slope = sum((r['t_s'] - mt) * (r[meas] - my) for r in rise) / den
    return dict(rmse_pct=100 * rmse / rmax, steady_rmse_pct=100 * srmse / rmax, overshoot_pct=overshoot,
                settling_s=settle, peak_correction=corr, rise_slope=slope, r_max=rmax)


def avg(a, b):
    out = {}
    for k in a:
        vals = [v for v in (a[k], b[k]) if not math.isnan(v)]
        out[k] = sum(vals) / len(vals) if vals else math.nan
    return out


def ms(vals, d=2):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return 'not settled'
    if len(vals) == 1:
        return f'{vals[0]:.{d}f}'
    return f'{statistics.mean(vals):.{d}f} ± {statistics.stdev(vals):.{d}f}'


def main():
    runs = {}
    for path in sorted(glob.glob(os.path.join(RAW, '*_r*.csv'))):
        m = re.match(r'(.+)_r(\d+)\.csv$', os.path.basename(path))
        rows = load(path)
        left, right = wheel_metrics(rows, 'left'), wheel_metrics(rows, 'right')
        if left is None or right is None:
            continue
        runs.setdefault(m.group(1), []).append((int(m.group(2)), avg(left, right), rows))
    os.makedirs(REPORTS, exist_ok=True)
    with open(os.path.join(REPORTS, 'm2_tuning_summary.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['config', 'run', 'rmse_pct', 'steady_rmse_pct', 'overshoot_pct', 'settling_s',
                    'peak_correction_radps', 'rise_slope_radps2'])
        for cfg, rs in runs.items():
            for rep, met, _ in sorted(rs, key=lambda x: x[0]):
                w.writerow([cfg, rep] + [f'{met[k]:.4f}' for k in ('rmse_pct', 'steady_rmse_pct', 'overshoot_pct',
                                                                      'settling_s', 'peak_correction', 'rise_slope')])
    lines = ['# M2 tuning, characterisation and windup', '',
             '| Config | n | RMSE (% of cmd) | Steady RMSE (%) | Overshoot (%) | Settling 2 % (s) | '
             'Peak correction (rad/s) |', '|---|---|---|---|---|---|---|']
    for cfg, rs in runs.items():
        mets = [m for _, m, _ in rs]
        unsettled = sum(math.isnan(m['settling_s']) for m in mets)
        lines.append(f'| {cfg} | {len(rs)} | {ms([m["rmse_pct"] for m in mets])} | '
                     f'{ms([m["steady_rmse_pct"] for m in mets])} | {ms([m["overshoot_pct"] for m in mets])} | '
                     f'{ms([m["settling_s"] for m in mets])}{f" ({unsettled} not settled)" if unsettled and unsettled < len(mets) else ""} | '
                     f'{ms([m["peak_correction"] for m in mets], 3)} |')
    if 'open_loop' in runs:
        sl = [m['rise_slope'] for _, m, _ in runs['open_loop']]
        lines += ['', f'Open-loop rise slope (actuator acceleration limit): {ms(sl)} rad/s² '
                  f'= {statistics.mean(sl) * 0.195:.2f} m/s² at the wheel rim (n = {len(sl)}).']
    with open(os.path.join(REPORTS, 'm2_tuning_table.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    panels = [('Step (open loop) vs ramp reference', ['open_loop', 'ramp_P_kp0.5']),
              ('kp = 0.5: P, PI (ki 1), PID (ki 0.5, kd 0.01)',
               ['ramp_P_kp0.5', 'ramp_PI_kp0.5_ki1', 'ramp_PID_kp0.5_ki0.5_kd0.01']),
              ('Windup: anti-windup on vs off', ['windup_aw_on', 'windup_aw_off'])]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4))
    for ax, (title, cfgs) in zip(axes, panels):
        for cfg in cfgs:
            if cfg not in runs:
                continue
            rows = sorted(runs[cfg], key=lambda x: x[0])[0][2]
            t0 = next(r['t_s'] for r in rows if r['ref_left_radps'] > 1e-6)
            t = [r['t_s'] - t0 for r in rows]
            line, = ax.plot(t, [r['meas_left_radps'] for r in rows], label=f'{cfg} measured')
            ax.plot(t, [r['ref_left_radps'] for r in rows], '--', color=line.get_color(), alpha=0.6,
                    label=f'{cfg} reference')
        ax.set_xlim(-0.2, 3.0)
        ax.set_title(title)
        ax.set_xlabel('time from reference start (s)')
        ax.set_ylabel('left wheel speed (rad/s)')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
    fig.tight_layout()
    os.makedirs(PLOTS, exist_ok=True)
    fig.savefig(os.path.join(PLOTS, 'm2_tuning.png'), dpi=120)


if __name__ == '__main__':
    main()
