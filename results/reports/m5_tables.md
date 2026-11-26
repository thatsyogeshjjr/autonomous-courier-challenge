# M5 controlled experiments

Baseline (frozen): `worlds/tugbot_warehouse_m1.sdf`, start world (3, −3, 0), `maps/courier_map.yaml`, route `config/waypoints.yaml` (6 goals, ≈ 52 m), `config/nav2_params.yaml` (NavFn, Regulated Pure Pursuit at 0.3 m/s, AMCL on the omni scan), no added odometry noise, no extra obstacles. Baseline trials: `data/raw/m4_gate` (M4 gate set, config `baseline`).

### Test A: P, PI and PID wheel-speed control (M2 tuning runs, ramp reference 1.0 m/s², 0.3 m/s plateau)

| Controller | Gains | n | RMSE (% of cmd) | Steady RMSE (%) | Overshoot (%) | Settling 2 % (s) |
|---|---|---|---|---|---|---|
| none (feedforward only, step) | — | 3 | 10.99 ± 0.15 | 0.00 ± 0.00 | 0.00 ± 0.00 | 0.18 ± 0.00 |
| P | kp 0.5 | 3 | 1.38 ± 0.00 | 0.00 ± 0.00 | 2.22 ± 0.00 | 0.32 ± 0.00 |
| PI (selected) | kp 0.5, ki 1.0 | 3 | 1.30 ± 0.00 | 0.07 ± 0.00 | 3.05 ± 0.00 | 0.32 ± 0.00 |
| PID | kp 0.5, ki 0.5, kd 0.01 | 3 | 5.06 ± 0.00 | 4.82 ± 0.00 | 6.67 ± 0.00 | n/a (3 not settled) |

Deterministic simulation: repeated runs differ only through scheduling jitter, so 3 runs per controller suffice (standard deviations above). Full sweep and windup test: docs/03, `results/reports/m2_tuning_table.md`.

### Test B: Maximum linear speed

| Config | speed_limit_mps | n | Re-run | Success | Mission time (s) | Path tracking err (m) | Final pose err (m) | Final goal err (m) | Recovery events | Min clearance (m) | Collisions |
|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 0.3 | 10 | 0 | 10/10 (100 %) | 195.8 ± 2.1 | 0.075 ± 0.003 | 0.164 ± 0.050 | 0.133 ± 0.019 | 0.0 ± 0.0 | 0.260 | 0 |
| B_speed_0.2 | 0.2 | 10 | 1 | 10/10 (100 %) | 281.4 ± 3.1 | 0.075 ± 0.004 | 0.133 ± 0.048 | 0.143 ± 0.031 | 0.0 ± 0.0 | 0.252 | 0 |
| B_speed_0.5 | 0.5 | 10 | 0 | 10/10 (100 %) | 126.0 ± 2.6 | 0.071 ± 0.002 | 0.133 ± 0.054 | 0.136 ± 0.039 | 0.0 ± 0.0 | 0.267 | 0 |

Mission time over successful trials; other columns over all trials; mean ± sample std. "Re-run": trials whose first run produced no result (harness failure, docs/05) and were re-run with the same id and seed.

### Test D: Odometry noise level

| Config | noise | n | Re-run | Success | Mission time (s) | Path tracking err (m) | Final pose err (m) | Final goal err (m) | Recovery events | Min clearance (m) | Collisions |
|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline | none | 10 | 0 | 10/10 (100 %) | 195.8 ± 2.1 | 0.075 ± 0.003 | 0.164 ± 0.050 | 0.133 ± 0.019 | 0.0 ± 0.0 | 0.260 | 0 |
| D_noise_low | low | 10 | 1 | 10/10 (100 %) | 195.5 ± 0.8 | 0.074 ± 0.006 | 0.145 ± 0.045 | 0.140 ± 0.019 | 0.0 ± 0.0 | 0.253 | 0 |
| D_noise_high | high | 10 | 1 | 10/10 (100 %) | 198.8 ± 2.3 | 0.156 ± 0.128 | 0.158 ± 0.075 | 0.130 ± 0.026 | 0.2 ± 0.4 | 0.260 | 0 |

Mission time over successful trials; other columns over all trials; mean ± sample std. "Re-run": trials whose first run produced no result (harness failure, docs/05) and were re-run with the same id and seed.

### Test E: Obstacle density (boxes on route)

| Config | obstacles | n | Re-run | Success | Mission time (s) | Path tracking err (m) | Final pose err (m) | Final goal err (m) | Recovery events | Min clearance (m) | Collisions |
|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 0 | 10 | 0 | 10/10 (100 %) | 195.8 ± 2.1 | 0.075 ± 0.003 | 0.164 ± 0.050 | 0.133 ± 0.019 | 0.0 ± 0.0 | 0.260 | 0 |
| E_density_2 | 2 | 10 | 0 | 10/10 (100 %) | 197.8 ± 1.4 | 0.114 ± 0.006 | 0.138 ± 0.065 | 0.141 ± 0.029 | 0.0 ± 0.0 | 0.271 | 0 |
| E_density_4 | 4 (2 off route) | 10 | 0 | 10/10 (100 %) | 197.4 ± 1.0 | 0.113 ± 0.004 | 0.111 ± 0.041 | 0.153 ± 0.034 | 0.0 ± 0.0 | 0.273 | 0 |
| E_density_4_route | 4 on route | 10 | 0 | 10/10 (100 %) | 199.3 ± 1.2 | 0.083 ± 0.008 | 0.144 ± 0.052 | 0.149 ± 0.028 | 0.0 ± 0.0 | 0.215 | 0 |

Mission time over successful trials; other columns over all trials; mean ± sample std. "Re-run": trials whose first run produced no result (harness failure, docs/05) and were re-run with the same id and seed.

### Test C: global planner (deterministic; 6 route legs × 10 repetitions each)

| Planner | Requests | Succeeded | Route length (m) | Distinct paths per leg | Round-trip time median (ms) | 90th pct (ms) | Min path clearance to map obstacles (m) |
|---|---|---|---|---|---|---|---|
| NavFn (Dijkstra, baseline) | 60 | 60 | 53.13 | 1 | 21.7 | 36.7 | 0.54 |
| NavFn (A*) | 60 | 60 | 53.70 | 1 | 17.2 | 30.1 | 0.52 |
| Smac 2D | 60 | 60 | 53.47 | 1 | 14.2 | 26.1 | 0.49 |
| Theta* | 60 | 60 | 52.97 | 1 | 12.1 | 23.1 | 0.53 |

Round-trip time is wall clock from sending the ComputePathToPose goal to receiving the path, measured while four simulation workers ran in parallel (all planners under the same load). The planner-reported planning_time is in simulated time with 10 ms resolution and is not used.

