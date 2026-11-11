# M2 wheel-speed step response

Step: 0.3 m/s straight for 6 s, then stop (wheel reference 1.538 rad/s). Averages of the left and right wheels.

| Controller | Run | RMSE (% of cmd) | Steady RMSE (% of cmd) | Overshoot (%) | Settling 2 % (s) |
|---|---|---|---|---|---|
| PID | 1 | 11.60 | 8.67 | 25.94 | 6.00 |
| PID | 2 | 11.99 | 7.04 | 18.32 | not settled |
| PID | 3 | 12.31 | 8.25 | 25.82 | not settled |
| PI | 1 | 11.16 | 0.51 | 10.46 | 1.99 |
| PI | 2 | 11.16 | 0.50 | 10.46 | 2.00 |
| PI | 3 | 11.15 | 0.50 | 10.46 | 1.99 |
| P | 1 | 10.91 | 0.00 | 3.38 | 0.20 |
| P | 2 | 10.91 | 0.00 | 3.38 | 0.20 |
| P | 3 | 11.64 | 0.00 | 6.26 | 0.24 |
