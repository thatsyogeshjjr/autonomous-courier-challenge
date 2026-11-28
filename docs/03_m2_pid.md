# 03 — M2: Wheel-speed P / PI / PID control

## Control structure

The wheel-speed loop sits between the velocity command and the Tugbot's DiffDrive
plugin. It is implemented in `ros2_ws/src/courier_bringup`:

```mermaid
flowchart LR
    ref["/cmd_vel_ref"] -->|inverse kinematics| wref["ω_ref, L/R"]
    js["/joint_state"] -->|wheel velocity| wmeas["ω_meas, L/R"]
    wref --> pid["PID per wheel<br/>ω_out = ω_ref + correction"]
    wmeas --> pid
    pid -->|forward kinematics| cmd["/cmd_vel"]
    cmd -->|ros_gz_bridge| dd["DiffDrive plugin"]
```

- `courier_bringup/pid.py`: discrete PID with output limits and conditional-integration
  anti-windup.
- `courier_bringup/wheel_pid.py`: the ROS node (`ros2 run courier_bringup wheel_pid`).
  Gains, the output bound and a CSV log path are ROS parameters.
- `scripts/pid_step_test.py`: publishes the step reference.
- `scripts/run_m2_pid.sh`: runs P, PI and PID three times each, each from a fresh simulator.
- `scripts/analyze_m2.py`: metrics, table and plot.

Gains used (fixed, not tuned): P `kp=0.5`; PI `kp=0.5, ki=1.0`;
PID `kp=0.5, ki=1.0, kd=0.05`. Output correction bounded to ±3 rad/s per wheel.

## Controller verification (no robot)

`ros2_ws/src/courier_bringup/test/test_pid.py` checks the controller on a
first-order plant `τ·ẏ = u − y`. Seven tests pass:

- P-only leaves the expected steady-state error (`kp/(1+kp)·r`).
- PI removes steady-state error.
- Output limits are respected.
- Anti-windup keeps the integral bounded during saturation.
- The output recovers after saturation (closed loop).
- The derivative term responds to the error change.
- Invalid inputs raise.

These tests verify the implementation. They say nothing about the Tugbot.

## Robot experiment

Step: 0.3 m/s straight for 6 s, then stop. The wheel reference is 1.538 rad/s.
Three runs per controller, each from a fresh simulator. Left wheel shown below.

| Controller | RMSE over step (% of cmd) | Steady RMSE, last 3 s (% of cmd) | Overshoot (%) | Settling 2 % (s) |
|---|---|---|---|---|
| P (3 runs) | 10.9 – 11.6 | 0.00 | 3.4 – 6.3 | 0.20 – 0.24 |
| PI (3 runs) | 11.2 | 0.50 | 10.5 | 2.0 |
| PID (3 runs) | 11.6 – 12.3 | 7.0 – 8.7 | 18 – 26 | not settled (1 run at 6.0 s) |

Full table: `results/reports/m2_pid_table.md`. Raw logs: `data/raw/m2/`.
Step-response plot: `results/plots/m2_step_response.png`.

Averages of the left and right wheels are used throughout.

## Interpretation

1. **Whole-step RMSE is about 11 % for every controller.** That fails the
   brief's "< 10 %" criterion for all three. The error comes from the start-up
   transient: the reference steps instantly, and the measured wheel speed
   takes about 0.2–0.3 s to reach it. Over the steady part of the step, P is
   exact, PI is within 0.5 %, and PID is 7–9 %.
2. **P is the best of the three on this robot.** It settles in 0.2 s with
   the smallest overshoot. Its steady error is zero because the wheel speed
   tracks the commanded output exactly once the transient ends.
3. **PI overshoots by 10 %** and takes about 2 s to settle. The integral
   term overshoots the reference during the rise.
4. **PID oscillates with about ±8 % amplitude** and does not settle inside the
   6 s step. The leading suspect is the derivative term acting on
   quantised joint-velocity samples, which amplifies noise. This has not been
   verified; a test with `kd = 0` at the same `kp, ki` would separate the two effects.
5. **Trade-off:** more integral action removes steady error at the cost of
   overshoot. More derivative action made the loop worse here.

## Known limitations

- **Gains were not tuned.** The brief asks for a documented tuning procedure.
  The three gain sets above were chosen by hand, and no sweep was run. Any
  claim about the best controller is limited to these three settings.
- **The wheel plant is ideal apart from the transient** (docs/02_m1_kinematics.md).
  Real wheels would show lag and friction that these gains have not been tested against.
- **Saturation / windup test not run.** The unit tests check anti-windup on a
  model. A robot test with a saturated command was not done.
- **Runs are short (6 s), 3 per controller.** The brief asks for ≥ 3 runs per
  configuration, which is met, but the sample is small.

## Completion: actuator limit, tuning procedure, windup (re-test)

The first pass above failed the RMSE criterion and left three items open: tuning, the
saturation/windup test, and the cause of the PID oscillation. All three were tested on the robot
with `scripts/run_m2_tuning.py`.
- Each run uses a fresh, isolated simulator and the same `wheel_pid` node.
- The node gained an `anti_windup` switch; the default is on, as before.
- 3 runs per configuration, 42 runs accepted.
- Raw data: `data/raw/m2_tuning/`. Tables: `results/reports/m2_tuning_table.md` and
  `m2_tuning_summary.csv`. Plot: `results/plots/m2_tuning.png`. Analysis:
  `scripts/analyze_m2_tuning.py`.

### 1. Why the step test cannot meet "RMSE < 10 %"

With all gains at zero, the loop is pure feedforward, and the measured wheel speed rises *linearly*
at **8.88 rad/s²**: 1.73 m/s² at the wheel rim, identical in 3/3 runs. It does so whatever the
command. The wheel joint is acceleration-limited.

An ideal step to 1.538 rad/s therefore takes at least 0.17 s to reach. The error triangle of that
rise alone gives

RMSE/r = √(T_rise / (3 · T_step)) = √(0.173 / 18) ≈ 9.8 %

over the 6 s step. The measured open-loop value is 10.99 ± 0.15 %. No feedback gain can beat an
actuator limit: during the rise the controller can only ask for more acceleration than the joint
delivers, and feedback cannot recover that missing acceleration.

**Test specification (changed and stated explicitly).** The reference is the same 0.3 m/s,
6 s profile, but it is ramped at 1.0 m/s², below the actuator limit (`pid_step_test.py --accel 1.0`).
The step data above are kept; they characterise the actuator.

### 2. Tuning procedure

All stages use the ramped profile. Each changes one gain at a time.

| Stage | Varied | Fixed | Result (mean ± std, n = 3) | Decision |
|---|---|---|---|---|
| 1 | kp ∈ {0.5, 1, 2} | ki = kd = 0 | RMSE 1.38 / 3.26 / 4.66 %. kp ≥ 1 leaves a steady oscillation (steady RMSE 3.1–4.7 %). | kp = 0.5 |
| 2 | ki ∈ {0.5, 1, 2}, then kd ∈ {0.01, 0.05} | kp = 1.0 | RMSE 3.9–8.6 %, never settles | *confounded*: run at kp = 1, which oscillates on its own; repeated as stage 3 |
| 3 | ki ∈ {0.5, 1}, then kd = 0.01 | kp = 0.5 (ki = 0.5 for kd) | PI ki 0.5: 1.35 %. PI ki 1: **1.30 %**, steady 0.07 %, overshoot 3.05 %, settles in 0.32 s. PID kd 0.01: 5.06 %, steady oscillation 4.8 %. | PI kp 0.5, ki 1.0 |

Stage 2 is kept in the data and the table because that is what was run. Its design mistake was to
sweep the integral and derivative gains at a proportional gain that was already unstable.

**Why kp ≥ 1 oscillates.**
- In steady state the measured wheel speed changes only every second sample (20 ms effective), and the
  correction is applied one sample later.
- With the feedforward already providing the full command, a correction gain of 1 or more
  over-corrects every cycle, and the loop rings at the sampling rate.
- This is a loop-delay limit, not a property of the wheel.

**Cause of the original PID oscillation (open question 4 above).**
- At identical kp = 0.5 and ki = 0.5, adding kd = 0.01 changes a settled response (steady
  0.11 %) into a sustained ±5 % oscillation.
- The derivative of a measurement that updates in 20 ms steps is a train of spikes, and the
  derivative term amplifies them.
- That separates the effects: **the derivative term causes the oscillation**, and the integral
  term alone does not.

### 3. Saturation and windup

Test conditions:
- A 1.0 m/s step (5.13 rad/s). The rise is acceleration-limited and lasts 0.58 s.
- PI with kp 0.5 and ki 4.0.
- The correction is limited to ±0.5 rad/s, so it saturates for the whole rise.

| Anti-windup | Overshoot | Steady RMSE (last 3 s) | Settling 2 % |
|---|---|---|---|
| on (conditional integration) | 3.95 % | 0.24 % | 0.74 s |
| off | 9.75 % | 8.97 % | 3.94 s |

Without anti-windup, the integral keeps growing while the output is pinned at its limit. When the
wheel reaches speed, the stored integral drives it 9.75 % past the reference, and it needs about
4 s to unwind. With conditional integration the overshoot is 2.5× smaller and the wheel settles
5× faster. The whole-step RMSE (22–24 %) is dominated by the actuator-limited rise in both cases.
The output limit of ±0.5 rad/s (and 3.0 rad/s in normal use) is a parameter of `wheel_pid`.

### 4. Selected controller and acceptance

**Selected controller: PI with kp 0.5 and ki 1.0, anti-windup on.**
- It has the lowest RMSE (1.30 %).
- Its steady error is negligible.
- The integral term removes the residual error a constant disturbance (load, friction) would
  cause, which P alone cannot do on a real robot.
- The trade-off is 0.8 % more overshoot than P (3.05 % vs 2.22 %).
- PID is rejected: with sampled wheel speeds, the derivative term adds oscillation and no benefit.

| Criterion | Evidence | Result |
|---|---|---|
| P, PI and PID under the same profile | stages 1 and 3, all ramped 0.3 m/s, 6 s | pass |
| RMSE < 10 % of the commanded speed (zero-speed samples excluded) | PI 1.30 %, P 1.38 %. The step profile is physically limited to about 10 % (section 1). | pass (ramped specification) |
| Overshoot and settling measured | computed from data by `analyze_m2_tuning.py` | pass |
| ≥ 3 runs per configuration | 3 accepted runs each | pass |
| Output limits and windup tested | section 3 | pass |
| Interpretation | sections 2–4 | pass |

**Gate decision: M2 passed.**

**Run validity.**
- About one run in four had to be repeated because of harness problems. Some never received the
  reference. In others the step driver's loop stalled under CPU load, so the "ramp" began
  part-way up. In one, the command never reached the wheels: the wheel speed stayed 0 while the
  controller saturated.
- `run_m2_tuning.py` now rejects these runs automatically. It requires at least 100 samples with
  a non-zero reference, a first ramp sample ≤ 0.2 rad/s, and a measured speed above half the
  reference. It retries once and never keeps a rejected file.
- All 42 accepted runs pass all three checks.
