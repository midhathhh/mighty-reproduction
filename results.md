### 1. Static forest, 305 m, 569 pillars

| | Quarter speed, 2 cores | Near real time, 4 cores | Paper (Table IV) |
|---|---|---|---|
| Reached the goal | 10 of 10 | 10 of 10 | 10 of 10 |
| Success (goal reached, no collision) | 10 of 10 | 8 of 10 | 10 of 10 |
| Travel time (s) | 79.0 ± 0.2 | 79.5 ± 0.4 | 79.0 |
| Path length (m) | 309.8 ± 0.3 | 310.2 ± 0.6 | 310.9 |
| Optimisation time (ms) | 10.9 ± 0.5 | 13.3 ± 0.8 | 10.5 |
| Jerk integral (m/s²) | 410.4 ± 14.0 | 428.4 ± 28.8 | 522.2 |
| RMS jerk (m/s³) | 8.5 ± 0.2 | 8.4 ± 0.4 | 9.4 |
| Velocity / acceleration / jerk limit violations (%) | 0.02 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.0 / 0.0 / 0.0 |
| Closest gap, drone centre to pillar surface (m) | 0.11 | -0.03 | not given |
| Speed compared with real time | 0.25 | 0.93 | not given |

### 2. Moving obstacles, 105 m

| | 100 moving boxes, quarter speed | 50 boxes + 130 pillars, quarter speed | same, avoidance radius 1.3 m | 50 boxes + 130 pillars, near real time | same, avoidance radius 1.3 m |
|---|---|---|---|---|---|
| Success, this reproduction | 10 of 10 | 12 of 20 | 20 of 20 | 13 of 20 | 20 of 20 |
| Success, paper | 10 of 10 | 10 of 10 | - | 10 of 10 | - |
| Avoided every moving box | 10 of 10 | 20 of 20 | 20 of 20 | 20 of 20 | 20 of 20 |
| Flights that hit a pillar | 0 of 10 | 8 of 20 | 0 of 20 | 7 of 20 | 0 of 20 |
| Closest centre-to-centre distance (m) | 0.98 | 1.10 | 0.97 | 1.06 | 0.98 |
| Same, paper (m) | 0.8 | 1.0 | - | 1.0 | - |
| Closest gap to a box surface (m) | 0.42 | 0.43 | 0.30 | 0.38 | 0.25 |
| Travel time (s) | 56.6 ± 2.4 | 56.0 ± 3.1 | 53.8 ± 0.1 | 55.4 ± 1.3 | 53.7 ± 0.2 |
| Speed compared with real time | 0.25 | 0.25 | 0.25 | 0.78 | 0.78 |

### 3. My addition: how far must the drone see at 4 m/s?

| Sensor range (m) | Reached goal | No collision | Success | Closest gap (m) | Travel time when reached (s) |
|---|---|---|---|---|---|
| 1.5 | 3 of 3 | 0 of 3 | 0 of 3 | -1.31 | 81.4 ± 0.4 |
| 2 | 3 of 3 | 0 of 3 | 0 of 3 | -0.78 | 86.7 ± 1.2 |
| 3 | 3 of 3 | 1 of 3 | 1 of 3 | -0.26 | 81.6 ± 0.5 |
| 4 | 3 of 3 | 3 of 3 | 3 of 3 | 0.20 | 79.7 ± 0.3 |
| 6 | 3 of 3 | 3 of 3 | 3 of 3 | 0.15 | 79.4 ± 0.2 |
| 8 | 3 of 3 | 3 of 3 | 3 of 3 | 0.16 | 78.9 ± 0.2 |
| 12 | 3 of 3 | 3 of 3 | 3 of 3 | 0.15 | 78.9 ± 0.3 |
| 20 | 10 of 10 | 10 of 10 | 10 of 10 | 0.11 | 79.0 ± 0.2 |
