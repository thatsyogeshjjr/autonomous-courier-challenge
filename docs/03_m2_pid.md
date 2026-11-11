# 03 — M2: Wheel-speed P / PI / PID control

## Control structure

The wheel-speed loop sits between the velocity command and the Tugbot's DiffDrive
plugin. It is implemented in `ros2_ws/src/courier_bringup`:

```
/cmd_vel_ref ──inverse kinematics──▶ ω_ref,L/R
/joint_state ──wheel velocity──────▶ ω_meas,L/R
PID per wheel(ω_ref, ω_meas) ──▶ ω_out = ω_ref + correction
ω_out ──forward kinematics──▶ /cmd_vel ──bridge──▶ DiffDrive plugin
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
