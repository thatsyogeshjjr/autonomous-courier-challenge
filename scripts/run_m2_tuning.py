#!/usr/bin/env python3
"""M2 completion / M5 test A: actuator characterisation, gain sweep and windup test.

Every run: fresh isolated simulator (own GZ_PARTITION and ROS_DOMAIN_ID) + bridge, the wheel_pid
node with the run's gains, and one reference profile from scripts/pid_step_test.py. The
wheel-speed loop is logged to data/raw/m2_tuning/<config>_r<rep>.csv.

Configurations (all 3 repetitions):
  open_loop          kp = ki = kd = 0: the feedforward alone, i.e. the actuator's own response
  ramp_*             the M2 profile (0.3 m/s for 6 s) with the reference ramped at 1.0 m/s^2,
                     below the measured actuator limit (1.73 m/s^2 at the wheel rim)
  windup_aw_on/off   PI with a correction limit of 0.5 rad/s, 1.0 m/s step: the correction
                     saturates during the acceleration-limited rise; anti-windup on vs off

Usage: python3 scripts/run_m2_tuning.py [--workers 2] [--only name,...]
"""

import argparse
import os
import queue
import subprocess
import threading

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
OUT = os.path.join(REPO, 'data', 'raw', 'm2_tuning')

RAMP = dict(speed=0.3, step=6.0, accel=1.0, limit=3.0, aw=True)
CONFIGS = {
    'open_loop': dict(kp=0.0, ki=0.0, kd=0.0, speed=0.3, step=6.0, accel=0.0, limit=3.0, aw=True),
    'ramp_P_kp0.5': dict(kp=0.5, ki=0.0, kd=0.0, **RAMP),
    'ramp_P_kp1': dict(kp=1.0, ki=0.0, kd=0.0, **RAMP),
    'ramp_P_kp2': dict(kp=2.0, ki=0.0, kd=0.0, **RAMP),
    'ramp_PI_ki0.5': dict(kp=1.0, ki=0.5, kd=0.0, **RAMP),
    'ramp_PI_ki1': dict(kp=1.0, ki=1.0, kd=0.0, **RAMP),
    'ramp_PI_ki2': dict(kp=1.0, ki=2.0, kd=0.0, **RAMP),
    'ramp_PID_kd0.01': dict(kp=1.0, ki=1.0, kd=0.01, **RAMP),
    'ramp_PID_kd0.05': dict(kp=1.0, ki=1.0, kd=0.05, **RAMP),
    # Stage 3: integral and derivative at the selected kp = 0.5 (stage 2 above used kp = 1.0,
    # which oscillates on its own, so its I/D effects were confounded; see docs/03).
    'ramp_PI_kp0.5_ki0.5': dict(kp=0.5, ki=0.5, kd=0.0, **RAMP),
    'ramp_PI_kp0.5_ki1': dict(kp=0.5, ki=1.0, kd=0.0, **RAMP),
    'ramp_PID_kp0.5_ki0.5_kd0.01': dict(kp=0.5, ki=0.5, kd=0.01, **RAMP),
    'windup_aw_on': dict(kp=0.5, ki=4.0, kd=0.0, speed=1.0, step=4.0, accel=0.0, limit=0.5, aw=True),
    'windup_aw_off': dict(kp=0.5, ki=4.0, kd=0.0, speed=1.0, step=4.0, accel=0.0, limit=0.5, aw=False),
}

RUN = r'''
set -o pipefail
export GZ_PARTITION=courier_m2_$W ROS_DOMAIN_ID=$((40 + W))
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash
setsid gz sim -s -r --headless-rendering worlds/tugbot_warehouse_m1.sdf > "$LOG/gz_$NAME.log" 2>&1 & GZ=$!
setsid ros2 launch courier_bringup bridge.launch.py > "$LOG/bridge_$NAME.log" 2>&1 & BR=$!
trap 'kill -INT -- -$GZ -$BR ${PID:+-$PID} 2>/dev/null; sleep 2; kill -KILL -- -$GZ -$BR ${PID:+-$PID} 2>/dev/null' EXIT
timeout 120 bash -c 'until ros2 topic echo /joint_state --once >/dev/null 2>&1; do sleep 1; done' || exit 3
sleep 3
setsid ros2 run courier_bringup wheel_pid --ros-args -p use_sim_time:=true -p kp:=$KP -p ki:=$KI -p kd:=$KD \
  -p output_limit:=$LIMIT -p anti_windup:=$AW -p log_path:="$CSV" > "$LOG/pid_$NAME.log" 2>&1 & PID=$!
sleep 3
timeout 120 python3 scripts/pid_step_test.py --speed $SPEED --step-duration $STEP --tail-duration 2 --accel $ACCEL
sleep 1
# Valid only if the reference actually reached the loop (one early run logged zeros only).
awk -F, 'NR > 1 && $2 + 0 > 0 { n++ } END { exit !(n > 100) }' "$CSV" || exit 4
# ... and the actuator must have responded (in one run the command never reached the wheels).
awk -F, 'NR > 1 { if ($2 + 0 > r) r = $2 + 0; if ($4 + 0 > m) m = $4 + 0 } END { exit !(m > 0.5 * r) }' "$CSV" || exit 6
# A ramp run is valid only if the reference really ramped: under heavy CPU load the step
# driver's loop can stall, so its first published sample is already far up the ramp.
if [ "$ACCEL" != "0.0" ]; then
  awk -F, 'NR > 1 && $2 + 0 > 0 { ok = ($2 + 0 <= 0.2); found = 1; exit } END { exit !(found && ok) }' "$CSV" || exit 5
fi
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--reps', type=int, default=3)
    ap.add_argument('--only', default='')
    ap.add_argument('--missing', action='store_true', help='only runs without a valid CSV yet')
    ap.add_argument('--log-dir', default=os.environ.get('TMPDIR', '/tmp'))
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    jobs = queue.Queue()
    for rep in range(1, a.reps + 1):
        for name, c in CONFIGS.items():
            if a.missing and os.path.exists(os.path.join(OUT, f'{name}_r{rep}.csv')):
                continue
            if not a.only or name in a.only.split(','):
                jobs.put((name, rep, c))
    lock = threading.Lock()

    def worker(w):
        while True:
            try:
                name, rep, c = jobs.get_nowait()
            except queue.Empty:
                return
            tag = f'{name}_r{rep}'
            env = dict(os.environ, W=str(w), NAME=tag, LOG=a.log_dir, CSV=os.path.join(OUT, f'{tag}.csv'),
                       KP=str(c['kp']), KI=str(c['ki']), KD=str(c['kd']), LIMIT=str(c['limit']),
                       AW='true' if c['aw'] else 'false', SPEED=str(c['speed']), STEP=str(c['step']),
                       ACCEL=str(c['accel']))
            for attempt in (1, 2):  # one retry for an invalid run; both attempts are reported
                r = subprocess.run(['bash', '-c', RUN], cwd=REPO, env=env, capture_output=True, text=True)
                with lock:
                    print(f'[w{w}] {tag} attempt {attempt}: {"ok" if r.returncode == 0 else "FAILED " + str(r.returncode)}',
                          flush=True)
                if r.returncode == 0:
                    break
            else:
                # Keep no invalid data: both attempts failed validation.
                if os.path.exists(env['CSV']):
                    os.rename(env['CSV'], env['CSV'] + '.invalid')

    ths = [threading.Thread(target=worker, args=(w,)) for w in range(a.workers)]
    for t in ths:
        t.start()
    for t in ths:
        t.join()
    print('M2 TUNING DONE', flush=True)


if __name__ == '__main__':
    main()
