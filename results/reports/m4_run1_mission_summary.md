# M4_RUN1 mission trials

| Config | Trials | Success | Success rate | Mission time (s) | Actual path (m) | Path efficiency | Min clearance (m) | Collisions | Recovery events | Final goal err (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 10 | 10 | 100 % | 196.21 ± 2.96 | 52.19 ± 0.08 | 1.02 ± 0.00 | 0.25 | 0 | 0 | 0.13 ± 0.03 |
| obstacle_late | 3 | 3 | 100 % | 203.30 ± 12.99 | 52.55 ± 0.09 | 1.01 ± 0.00 | 0.27 | 0 | 0 | 0.11 ± 0.04 |
| unreachable_goal | 2 | 0 | 0 % | n/a | n/a | n/a | 0.28 | 0 | 2 | 0.16 ± 0.00 |
| blocked_wp4 | 2 | 0 | 0 % | n/a | n/a | n/a | 0.00 | 1 | 47 | 0.12 ± 0.02 |

Statistics are mean ± sample standard deviation over successful trials; min clearance, collisions and recovery events are over all trials.

## All trials

| Trial | Config | Success | Termination | Goals | Time (s) | Planned (m) | Actual (m) | Min clear. (m) | Collision | Nav2 rec. | Retries | Final goal err (m) | Final loc. err (m) | Outcomes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline_t01 | baseline | 1 | DONE | 6/6 | 203.40 | 53.340 | 52.312 | 0.292 | 0 | 0 | 0 | 0.076 | 0.246 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t02 | baseline | 1 | DONE | 6/6 | 194.40 | 53.338 | 52.115 | 0.279 | 0 | 0 | 0 | 0.194 | 0.048 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t03 | baseline | 1 | DONE | 6/6 | 193.60 | 53.386 | 52.159 | 0.284 | 0 | 0 | 0 | 0.124 | 0.160 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t04 | baseline | 1 | DONE | 6/6 | 194.00 | 53.386 | 52.268 | 0.287 | 0 | 0 | 0 | 0.145 | 0.142 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t05 | baseline | 1 | DONE | 6/6 | 197.60 | 53.358 | 52.183 | 0.278 | 0 | 0 | 0 | 0.124 | 0.159 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t06 | baseline | 1 | DONE | 6/6 | 194.30 | 53.434 | 52.135 | 0.280 | 0 | 0 | 0 | 0.117 | 0.181 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t07 | baseline | 1 | DONE | 6/6 | 197.90 | 53.324 | 52.183 | 0.247 | 0 | 0 | 0 | 0.149 | 0.090 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t08 | baseline | 1 | DONE | 6/6 | 195.20 | 53.355 | 52.238 | 0.275 | 0 | 0 | 0 | 0.106 | 0.157 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t09 | baseline | 1 | DONE | 6/6 | 196.90 | 53.345 | 52.232 | 0.284 | 0 | 0 | 0 | 0.118 | 0.208 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t10 | baseline | 1 | DONE | 6/6 | 194.80 | 53.349 | 52.034 | 0.276 | 0 | 0 | 0 | 0.180 | 0.060 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t01 | obstacle_late | 1 | DONE | 6/6 | 218.30 | 53.290 | 52.652 | 0.278 | 0 | 0 | 0 | 0.073 | 0.206 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t02 | obstacle_late | 1 | DONE | 6/6 | 195.80 | 53.402 | 52.515 | 0.279 | 0 | 0 | 0 | 0.131 | 0.158 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t03 | obstacle_late | 1 | DONE | 6/6 | 195.80 | 53.318 | 52.470 | 0.265 | 0 | 0 | 0 | 0.138 | 0.182 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| unreachable_goal_t01 | unreachable_goal | 0 | goals failed | 5/6 | 193.70 | 53.214 | 52.096 | 0.279 | 0 | 0 | 1 | 0.159 | 0.164 | SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED SUCCEEDED |
| unreachable_goal_t02 | unreachable_goal | 0 | goals failed | 5/6 | 200.10 | 53.075 | 52.040 | 0.299 | 0 | 0 | 1 | 0.156 | 0.112 | SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED SUCCEEDED |
| blocked_wp4_t01 | blocked_wp4 | 0 | goals failed | 5/6 | 330.60 | 45.907 | 69.134 | 0.055 | 0 | 20 | 1 | 0.131 | 0.210 | SUCCEEDED SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED |
| blocked_wp4_t02 | blocked_wp4 | 0 | goals failed | 5/6 | 391.90 | 45.855 | 84.395 | 0.000 | 1 | 25 | 1 | 0.109 | 0.067 | SUCCEEDED SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED |
