#!/usr/bin/env python3
"""Run the M5 experiment matrix (config/experiments.yaml) with parallel isolated workers.

Each trial runs through scripts/run_one_trial.sh in its own Gazebo partition and ROS domain.
Trials of all configurations are interleaved (round-robin by trial number), so slow drifts in
machine load do not line up with one configuration.

Usage: python3 scripts/run_experiment.py [--workers 3] [--only B_speed_0.2,...] [--trials N]
Output: data/raw/m5/trials.csv plus per-trial event and trace CSVs.
"""

import argparse
import os
import queue
import subprocess
import threading

import yaml

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
CFG = os.path.join(REPO, 'ros2_ws', 'src', 'courier_bringup', 'config')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--workers', type=int, default=3)
    ap.add_argument('--only', default='')
    ap.add_argument('--trials', type=int)
    ap.add_argument('--data-dir', default=os.path.join(REPO, 'data', 'raw', 'm5'))
    ap.add_argument('--log-dir', default=os.environ.get('TMPDIR', '/tmp'))
    ap.add_argument('--matrix', default=os.path.join(CFG, 'experiments.yaml'))
    ap.add_argument('--rerun', default='',
                    help='re-run only these trials, e.g. B_speed_0.2:2,D_noise_high:9 (same id and seed)')
    a = ap.parse_args()
    spec = yaml.safe_load(open(a.matrix))
    default_n = a.trials or spec['trials_per_config']
    configs = {k: v for k, v in spec['configs'].items() if not a.only or k in a.only.split(',')}
    os.makedirs(a.data_dir, exist_ok=True)
    jobs = queue.Queue()
    counts = {name: (c or {}).get('trials', default_n) for name, c in configs.items()}
    if a.rerun:
        for item in a.rerun.split(','):
            name, t = item.rsplit(':', 1)
            jobs.put((name, int(t), spec['configs'][name] or {}))
    else:
        for t in range(1, max(counts.values()) + 1):
            for name, c in configs.items():
                if t <= counts[name]:
                    jobs.put((name, t, c or {}))
    lock = threading.Lock()

    def worker(w):
        while True:
            try:
                name, t, c = jobs.get_nowait()
            except queue.Empty:
                return
            tid = f'{name}_t{t:02d}'
            args = []
            for k, v in (c.get('args') or {}).items():
                if k in ('params_file', 'waypoints'):
                    v = os.path.join(CFG, v)
                args.append(f'{k}:={v}')
            if 'odom_noise' in (c.get('args') or {}):
                args.append(f'odom_noise_seed:={t}')
            env = dict(os.environ, LOG_DIR=a.log_dir, **{k: str(v) for k, v in (c.get('env') or {}).items()})
            cmd = [os.path.join(REPO, 'scripts', 'run_one_trial.sh'), str(w), tid, name, a.data_dir, *args]
            out = subprocess.run(cmd, env=env, capture_output=True, text=True)
            with lock:
                print(f'[w{w}] {tid}: {out.stdout.strip().splitlines()[-1] if out.stdout.strip() else out.stderr[-300:]}',
                      flush=True)

    threads = [threading.Thread(target=worker, args=(w,)) for w in range(a.workers)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()
    print('EXPERIMENT DONE', flush=True)


if __name__ == '__main__':
    main()
