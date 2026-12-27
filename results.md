### 1. Static forest, 305 m, 569 pillars

| | This reproduction | Paper (Table IV) |
|---|---|---|
| Success | 10 of 10 | 10 of 10 |
| Travel time (s) | 79.0 ± 0.2 | 79.0 |
| Path length (m) | 309.8 ± 0.3 | 310.9 |
| Optimisation time (ms) | 10.9 ± 0.5 | 10.5 |
| Jerk integral (m/s²) | 410.4 ± 14.0 | 522.2 |
| RMS jerk (m/s³) | 8.5 ± 0.2 | 9.4 |
| Velocity / acceleration / jerk limit violations (%) | 0.02 / 0.00 / 0.00 | 0.0 / 0.0 / 0.0 |
| Closest gap, drone centre to pillar surface (m) | 0.11 | not given |

### 2. Moving obstacles, 105 m

| | 100 moving boxes | 50 moving boxes + 130 pillars | same 10 scenes, avoidance radius 1.3 m |
|---|---|---|---|
| Success, this reproduction | 10 of 10 | 6 of 10 | 10 of 10 |
| Success, paper | 10 of 10 | 10 of 10 | - |
| Avoided every moving box | 10 of 10 | 10 of 10 | 10 of 10 |
| Flights that hit a pillar | 0 of 10 | 4 of 10 | 0 of 10 |
| Closest centre-to-centre distance (m) | 0.98 | 1.10 | 1.01 |
| Same, paper (m) | 0.8 | 1.0 | - |
| Closest gap to a box surface (m) | 0.42 | 0.43 | 0.30 |
| Travel time (s) | 56.6 ± 2.4 | 56.9 ± 4.3 | 53.8 ± 0.1 |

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
