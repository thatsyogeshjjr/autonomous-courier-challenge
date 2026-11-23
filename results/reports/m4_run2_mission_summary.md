# M4_RUN2 mission trials

| Config | Trials | Success | Success rate | Mission time (s) | Actual path (m) | Path efficiency | Min clearance (m) | Collisions | Recovery events | Final goal err (m) |
|---|---|---|---|---|---|---|---|---|---|---|
| unreachable_goal | 2 | 0 | 0 % | n/a | n/a | n/a | 0.26 | 0 | 2 | 0.16 ± 0.03 |
| baseline | 10 | 7 | 70 % | 195.31 ± 0.91 | 52.19 ± 0.08 | 1.02 ± 0.00 | 0.27 | 0 | 0 | 0.15 ± 0.02 |
| obstacle_late | 3 | 3 | 100 % | 197.00 ± 0.35 | 52.55 ± 0.05 | 1.02 ± 0.00 | 0.26 | 0 | 0 | 0.14 ± 0.02 |
| blocked_wp4 | 2 | 0 | 0 % | n/a | n/a | n/a | 0.06 | 0 | 52 | 0.14 ± 0.04 |

Statistics are mean ± sample standard deviation over successful trials; min clearance, collisions and recovery events are over all trials.

## All trials

| Trial | Config | Success | Termination | Goals | Time (s) | Planned (m) | Actual (m) | Min clear. (m) | Collision | Nav2 rec. | Retries | Final goal err (m) | Final loc. err (m) | Outcomes |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| unreachable_goal_t01 | unreachable_goal | 0 | goals failed | 5/6 | 193.00 | 53.145 | 52.086 | 0.260 | 0 | 0 | 1 | 0.184 | 0.084 | SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t01 | baseline | 1 | DONE | 6/6 | 194.50 | 53.335 | 52.215 | 0.266 | 0 | 0 | 0 | 0.160 | 0.122 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t01 | obstacle_late | 1 | DONE | 6/6 | 196.80 | 53.313 | 52.505 | 0.284 | 0 | 0 | 0 | 0.163 | 0.125 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| blocked_wp4_t01 | blocked_wp4 | 0 | goals failed | 5/6 | 309.70 | 45.972 | 67.258 | 0.059 | 0 | 35 | 1 | 0.174 | 0.137 | SUCCEEDED SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED |
| unreachable_goal_t02 | unreachable_goal | 0 | goals failed | 5/6 | 193.30 | 53.078 | 52.107 | 0.285 | 0 | 0 | 1 | 0.140 | 0.160 | SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t02 | baseline | 1 | DONE | 6/6 | 196.30 | 53.393 | 52.233 | 0.283 | 0 | 0 | 0 | 0.160 | 0.115 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t02 | obstacle_late | 1 | DONE | 6/6 | 196.80 | 53.418 | 52.602 | 0.300 | 0 | 0 | 0 | 0.129 | 0.160 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| blocked_wp4_t02 | blocked_wp4 | 0 | goals failed | 5/6 | 272.90 | 45.810 | 53.765 | 0.108 | 0 | 15 | 1 | 0.112 | 0.194 | SUCCEEDED SUCCEEDED SUCCEEDED FAILED SUCCEEDED SUCCEEDED |
| baseline_t03 | baseline | 1 | DONE | 6/6 | 195.00 | 53.371 | 52.159 | 0.297 | 0 | 0 | 0 | 0.158 | 0.113 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| obstacle_late_t03 | obstacle_late | 1 | DONE | 6/6 | 197.40 | 53.355 | 52.553 | 0.259 | 0 | 0 | 0 | 0.125 | 0.193 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t06 | baseline | 1 | DONE | 6/6 | 194.00 | 53.392 | 52.122 | 0.280 | 0 | 0 | 0 | 0.136 | 0.135 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t07 | baseline | 1 | DONE | 6/6 | 196.00 | 53.340 | 52.199 | 0.271 | 0 | 0 | 0 | 0.152 | 0.126 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t08 | baseline | 1 | DONE | 6/6 | 196.30 | 53.458 | 52.330 | 0.282 | 0 | 0 | 0 | 0.124 | 0.149 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t10 | baseline | 1 | DONE | 6/6 | 195.10 | 53.291 | 52.093 | 0.285 | 0 | 0 | 0 | 0.129 | 0.119 | SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED SUCCEEDED |
| baseline_t04 | baseline | 0 | no result (launch exit 124) | 0/ |  |  |  |  |  |  |  |  |  |  |
| baseline_t05 | baseline | 0 | no result (launch exit 124) | 0/ |  |  |  |  |  |  |  |  |  |  |
| baseline_t09 | baseline | 0 | no result (launch exit 124) | 0/ |  |  |  |  |  |  |  |  |  |  |
