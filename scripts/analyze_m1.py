#!/usr/bin/env python3
"""Plot the M1 kinematic runs and write the summary table as markdown.

Reads data/raw/m1/*.csv and results/reports/m1_kinematics_summary.csv written by
scripts/run_m1_kinematics.sh. Writes:
  results/plots/m1_square_paths.png   odometry paths of the square runs
  results/plots/m1_commanded_vs_measured.png   wheel-derived vs commanded speed
  results/reports/m1_kinematics_table.md      summary table with the 10 % check
"""

import csv
import os

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
RAW_DIR = os.path.join(REPO_DIR, 'data', 'raw', 'm1')
PLOT_DIR = os.path.join(REPO_DIR, 'results', 'plots')
REPORT_DIR = os.path.join(REPO_DIR, 'results', 'reports')
SUMMARY_PATH = os.path.join(REPORT_DIR, 'm1_kinematics_summary.csv')
TOLERANCE_PCT = 10.0


def read_csv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def floats(rows, key):
    return [float(r[key]) for r in rows]


def plot_square_paths():
    fig, ax = plt.subplots(figsize=(6, 6))
    for rep in (1, 2, 3):
        rows = read_csv(os.path.join(RAW_DIR, f'square_run{rep}.csv'))
        x = floats(rows, 'odom_x_m')
        y = floats(rows, 'odom_y_m')
        ax.plot(x, y, label=f'run {rep}')
    ax.plot([0, 1, 1, 0, 0], [0, 0, 1, 1, 0], 'k--', linewidth=1, label='ideal 1 m square')
    ax.set_aspect('equal')
    ax.set_xlabel('x in odom frame (m)')
    ax.set_ylabel('y in odom frame (m)')
    ax.set_title('Square trajectory: odometry')
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, 'm1_square_paths.png'), dpi=150)
    plt.close(fig)


def plot_commanded_vs_measured():
    fig, (ax_v, ax_w) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    rows = read_csv(os.path.join(RAW_DIR, 'straight_run1.csv'))
    ax_v.plot(floats(rows, 't_s'), floats(rows, 'cmd_v_mps'), 'k--', label='commanded v')
    ax_v.plot(floats(rows, 't_s'), floats(rows, 'wheel_v_mps'), label='wheel-derived v')
    ax_v.set_ylabel('v (m/s)')
    ax_v.set_title('Straight run (run 1)')
    ax_v.legend()

    rows = read_csv(os.path.join(RAW_DIR, 'rotate_run1.csv'))
    ax_w.plot(floats(rows, 't_s'), floats(rows, 'cmd_w_radps'), 'k--', label='commanded w')
    ax_w.plot(floats(rows, 't_s'), floats(rows, 'wheel_w_radps'), label='wheel-derived w')
    ax_w.set_ylabel('w (rad/s)')
    ax_w.set_xlabel('time (s, sim)')
    ax_w.set_title('Rotate-in-place run (run 1)')
    ax_w.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(PLOT_DIR, 'm1_commanded_vs_measured.png'), dpi=150)
    plt.close(fig)


def write_table(summary):
    lines = [
        '# M1 kinematic check',
        '',
        f'Pass criterion: measured path or rotation within {TOLERANCE_PCT:.0f} % of the value integrated from the commanded velocities.',
        '',
        '| Profile | Run | Expected path (m) | Odom path (m) | Path err (%) | Expected yaw (rad) | Odom yaw (rad) | Yaw err (%) | Closure (m) | Pass |',
        '|---|---|---|---|---|---|---|---|---|---|',
    ]
    for r in summary:
        path_err = r['path_error_pct']
        yaw_err = r['yaw_error_pct']
        errs = [float(e) for e in (path_err, yaw_err) if e not in ('', 'nan')]
        passed = 'yes' if errs and all(e <= TOLERANCE_PCT for e in errs) else 'no'
        lines.append(
            f"| {r['profile']} | {r['repetition']} | {r['expected_path_m']} | {r['odom_path_m']} | {path_err} | "
            f"{r['expected_yaw_rad']} | {r['odom_yaw_rad']} | {yaw_err} | {r['closure_m']} | {passed} |"
        )
    path = os.path.join(REPORT_DIR, 'm1_kinematics_table.md')
    with open(path, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    return path


def main():
    os.makedirs(PLOT_DIR, exist_ok=True)
    os.makedirs(REPORT_DIR, exist_ok=True)
    plot_square_paths()
    plot_commanded_vs_measured()
    with open(SUMMARY_PATH, newline='') as f:
        summary = list(csv.DictReader(f))
    print(write_table(summary))


if __name__ == '__main__':
    main()
