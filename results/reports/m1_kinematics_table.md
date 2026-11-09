# M1 kinematic check

Pass criterion: measured path or rotation within 10 % of the value integrated from the commanded velocities.

| Profile | Run | Expected path (m) | Odom path (m) | Path err (%) | Expected yaw (rad) | Odom yaw (rad) | Yaw err (%) | Closure (m) | Pass |
|---|---|---|---|---|---|---|---|---|---|
| straight | 1 | 1.2 | 1.1884 | 0.96 | 0.0 | 0.0 | nan | 1.1884 | yes |
| straight | 2 | 1.2 | 1.1224 | 6.46 | 0.0 | 0.0 | nan | 1.1224 | yes |
| straight | 3 | 1.2 | 1.1944 | 0.46 | 0.0 | 0.0 | nan | 1.1944 | yes |
| rotate | 1 | 0.0 | 0.0003 | nan | 2.0 | 1.9743 | 1.28 | 0.0002 | yes |
| rotate | 2 | 0.0 | 0.0003 | nan | 2.0 | 1.9743 | 1.28 | 0.0002 | yes |
| rotate | 3 | 0.0 | 0.0003 | nan | 2.0 | 1.9643 | 1.78 | 0.0002 | yes |
| square | 1 | 4.0 | 4.0277 | 0.69 | 6.2832 | 6.1227 | 2.55 | 0.0595 | yes |
| square | 2 | 4.0 | 4.0307 | 0.77 | 6.2832 | 6.1177 | 2.63 | 0.0801 | yes |
| square | 3 | 4.0 | 4.0367 | 0.92 | 6.2832 | 6.1077 | 2.79 | 0.0995 | yes |
