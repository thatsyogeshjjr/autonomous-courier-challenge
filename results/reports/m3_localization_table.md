# M3 localization and goal reaching

Error = |estimate − ground truth| in the map frame, sampled at 10 Hz while driving the goal sequence. Goal distance is the true distance from the goal when Nav2 returned.

| Configuration | Samples | Mean loc. err (m) | 95th pct (m) | Max (m) | Max odom err (m) | Goals SUCCEEDED | Max true goal dist on success (m) |
|---|---|---|---|---|---|---|---|
| front-scan map + AMCL on front scan (original) | 827 | 2.280 | 6.868 | 7.084 | 0.719 | 1/3 | 0.463 |
| omni-scan map + AMCL on front scan | 2388 | 0.108 | 0.210 | 0.399 | 3.386 | 6/6 | 0.311 |
| omni-scan map + AMCL on omni scan | 2207 | 0.045 | 0.106 | 0.224 | 3.038 | 6/6 | 0.248 |

## Per-goal results

**front-scan map + AMCL on front scan (original)**

| Goal (m) | Plan ends from goal (m) | Nav2 | True dist (m) | Loc. err at end (m) | Time (s) |
|---|---|---|---|---|---|
| (2, 0) | 0.22 | SUCCEEDED | 0.46 | 0.03 | 6.9 |
| (0, 3) | 0.00 | ABORTED | 0.82 | 0.40 | 32.7 |
| (-2, -1) | 0.25 | ABORTED | 4.58 | 0.90 | 39.9 |

**omni-scan map + AMCL on front scan**

| Goal (m) | Plan ends from goal (m) | Nav2 | True dist (m) | Loc. err at end (m) | Time (s) |
|---|---|---|---|---|---|
| (6, -2) | 0.00 | SUCCEEDED | 0.14 | 0.11 | 25.1 |
| (8, 4) | 0.00 | SUCCEEDED | 0.31 | 0.15 | 26.2 |
| (-3, 6) | 0.00 | SUCCEEDED | 0.26 | 0.04 | 60.6 |
| (-12, 6) | 0.00 | SUCCEEDED | 0.13 | 0.15 | 50.3 |
| (-6, -1) | 0.00 | SUCCEEDED | 0.31 | 0.08 | 38.0 |
| (0, -5) | 0.00 | SUCCEEDED | 0.18 | 0.12 | 36.2 |

**omni-scan map + AMCL on omni scan**

| Goal (m) | Plan ends from goal (m) | Nav2 | True dist (m) | Loc. err at end (m) | Time (s) |
|---|---|---|---|---|---|
| (6, -2) | 0.00 | SUCCEEDED | 0.21 | 0.04 | 25.0 |
| (8, 4) | 0.00 | SUCCEEDED | 0.22 | 0.04 | 27.1 |
| (-3, 6) | 0.00 | SUCCEEDED | 0.20 | 0.07 | 48.9 |
| (-12, 6) | 0.00 | SUCCEEDED | 0.25 | 0.04 | 42.3 |
| (-6, -1) | 0.00 | SUCCEEDED | 0.18 | 0.06 | 38.4 |
| (0, -5) | 0.00 | SUCCEEDED | 0.12 | 0.14 | 36.0 |

