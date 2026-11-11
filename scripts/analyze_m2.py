#!/usr/bin/env python3
"""Analyse the M2 wheel-speed step tests.

Reads data/raw/m2/<controller>_run<rep>.csv written by wheel_pid. For each run,
on the left and right wheel separately, over the step window (reference > 0):

  RMSE_w       sqrt(mean((ref - meas)^2)) over the step, as % of the commanded speed
  steady RMSE  same, over the last 3 s of the step
  overshoot    (max meas - ref) / ref, in %
  settling     first time after which |meas - ref| stays within 2 % of ref until the
               step ends (s after the step starts); blank if it never settles

Zero-speed samples (ref = 0) are excluded from RMSE, as the brief requires.

Writes:
  results/reports/m2_pid_summary.csv
  results/reports/m2_pid_table.md
  results/plots/m2_step_response.png
"""

import csv
import glob
import math
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW_DIR = os.path.join(REPO_DIR, 'data', 'raw', 'm2')
REPORT_DIR = os.path.join(REPO_DIR, 'results', 'reports')
PLOT_DIR = os.path.join(REPO_DIR, 'results', 'plots')
STEADY_WINDOW = 3.0  # s
SETTLE_BAND = 0.02  # fraction of the commanded speed


def read_rows(path):
    with open(path, newline='') as f:
        return [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]


def metrics_for_wheel(rows, ref_key, meas_key):
    step = [r for r in rows if r[ref_key] > 1e-6]
    if not step:
        return None
    ref = step[0][ref_key]
    t0 = step[0]['t_s']
    rmse = math.sqrt(sum((r[ref_key] - r[meas_key]) ** 2 for r in step) / len(step))
    steady = [r for r in step if r['t_s'] - t0 >= (step[-1]['t_s'] - t0) - STEADY_WINDOW]
    steady_rmse = math.sqrt(sum((r[ref_key] - r[meas_key]) ** 2 for r in steady) / len(steady))
    overshoot = max(0.0, (max(r[meas_key] for r in step) - ref) / ref) * 100.0

    settle = None
    band = SETTLE_BAND * ref
    for i in range(len(step)):
        if all(abs(r[ref_key] - r[meas_key]) <= band for r in step[i:]):
            settle = step[i]['t_s'] - t0
            break

    return {
        'rmse_pct': 100.0 * rmse / ref,
        'steady_rmse_pct': 100.0 * steady_rmse / ref,
        'overshoot_pct': overshoot,
        'settling_s': settle,
    }


def analyse_file(path):
    rows = read_rows(path)
    left = metrics_for_wheel(rows, 'ref_left_radps', 'meas_left_radps')
    right = metrics_for_wheel(rows, 'ref_right_radps', 'meas_right_radps')
    # Average the two wheels; they run the same reference on a straight step.
    keys = ('rmse_pct', 'steady_rmse_pct', 'overshoot_pct')
    summary = {k: (left[k] + right[k]) / 2.0 for k in keys}
    settles = [m['settling_s'] for m in (left, right) if m['settling_s'] is not None]
    summary['settling_s'] = max(settles) if len(settles) == 2 else None
    return summary


def fmt(value, digits=2):
    if value is None:
        return 'not settled'
    return f'{value:.{digits}f}'


def main():
    os.makedirs(REPORT_DIR, exist_ok=True)
    os.makedirs(PLOT_DIR, exist_ok=True)
    results = []
    for path in sorted(glob.glob(os.path.join(RAW_DIR, '*_run*.csv'))):
        name = os.path.basename(path)[:-4]
        controller, run = name.split('_run')
        m = analyse_file(path)
        results.append({'controller': controller, 'run': int(run), **m})

    with open(os.path.join(REPORT_DIR, 'm2_pid_summary.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['controller', 'run', 'rmse_pct', 'steady_rmse_pct', 'overshoot_pct', 'settling_s'])
        writer.writeheader()
        writer.writerows(results)

    lines = [
        '# M2 wheel-speed step response',
        '',
        'Step: 0.3 m/s straight for 6 s, then stop (wheel reference 1.538 rad/s). Averages of the left and right wheels.',
        '',
        '| Controller | Run | RMSE (% of cmd) | Steady RMSE (% of cmd) | Overshoot (%) | Settling 2 % (s) |',
        '|---|---|---|---|---|---|',
    ]
    for r in results:
        lines.append(
            f"| {r['controller']} | {r['run']} | {fmt(r['rmse_pct'])} | {fmt(r['steady_rmse_pct'])} | "
            f"{fmt(r['overshoot_pct'])} | {fmt(r['settling_s'])} |"
        )
    with open(os.path.join(REPORT_DIR, 'm2_pid_table.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True)
    for ax, controller in zip(axes, ('P', 'PI', 'PID')):
        rows = read_rows(os.path.join(RAW_DIR, f'{controller}_run1.csv'))
        t = [r['t_s'] for r in rows]
        t0 = next(x for x, r in zip(t, rows) if r['ref_left_radps'] > 1e-6)
        ax.plot([x - t0 for x in t], [r['ref_left_radps'] for r in rows], 'k--', label='reference')
        ax.plot([x - t0 for x in t], [r['meas_left_radps'] for r in rows], label='measured (left wheel)')
        ax.set_ylabel('rad/s')
        ax.set_title(controller)
        ax.legend(loc='upper right')
    axes[-1].set_xlabel('time since step (s, sim)')
    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, 'm2_step_response.png'), dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    main()
