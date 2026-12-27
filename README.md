# Reproducing MIGHTY, a drone trajectory planner from MIT

Midhat Fatima, NUST PNEC Karachi

This repo reproduces the forest and moving-obstacle tests of **MIGHTY** (MIT Aerospace Controls Lab, IEEE RA-L 2026, [arXiv 2511.10822](https://arxiv.org/abs/2511.10822)) on small computers without Gazebo, and adds two experiments of its own. It uses 131 simulated flights.

**Main results**

- **Static forest: reproduced in slow motion.** 10 of 10 flights succeed over 305 m, in 79.0 s on average. The paper reports 10 of 10 and 79.0 s.
- **Close to real time: 8 of 10.** On a 4-core cloud computer all ten flights reach the goal, in 79.5 s on average, but two clip a pillar.
- **100 moving boxes: reproduced.** 10 of 10 flights succeed.
- **Moving boxes and pillars together: not reproduced at first.** With the paper's settings, 8 of 20 flights hit a pillar in slow motion and 7 of 20 near real time. All 17 contacts happened with a moving box within 3 m of the drone. Over whole flights, a box is that close only about 22% of the time.
- **A shorter avoidance radius fixes it.** On the same 20 scenes, success rises from 12 to 20 of 20 in slow motion (paired sign test, p = 0.008) and from 13 to 20 of 20 near real time (p = 0.016).
- **The drone needs to see about 4 m ahead** to fly this forest safely at 4 m/s.

![Ten flights seen from above](figures/forest_paths.png)

## 1. Static forest: 305 m, 569 pillars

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

Near real time, the two contacts are at the same narrow spot, 69 m along the course. The planner needs 13.3 ms per optimisation there, against 10.5 ms on the paper's Core i9 computer. A slower computer reacts later, which may explain them, but I have not tested that.

The jerk values are lower than the paper's. I have not found out why.

## 2. Moving obstacles: 105 m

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

"Avoidance radius" is the distance at which a moving obstacle starts to push the path away (`planner_Cw`). The paper uses 3.0 m with weight 10. The columns marked 1.3 m use weight 1000, the values in MIT's later release v0.0.8. Nothing else changes.

My explanation: both the pillars and the moving boxes are soft penalties. With a 3 m radius the penalty grows with the sixth power of distance, so a box 2 to 3 m away can outweigh a pillar right next to the drone. I saw this on seeds 0 to 9 first, then repeated both settings on ten new scenes (seeds 10 to 19) without changing anything: 6 of 10 against 10 of 10 again. My scenes may differ from the paper's, which does not give its random seeds.

The result does not depend on slow motion. At 78% of real time on 4 cores, the paper's settings fail in 7 scenes, five of them the same as in slow motion (seeds 4, 7, 9, 12 and 13), and the shorter radius passes all 20.

![Same scene with two settings](figures/avoidance_radius.png)

## 3. How far must the drone see at 4 m/s?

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

Below 4 m the drone starts to crash, and at 2 m or less it always does.

![Sensor range](figures/sensor_range.png)

## What is different from the paper

- **Planner version:** MIT's first public commit (`565ac01`, 7 Nov 2025), a week before the paper. The newest release has been retuned for other robots and did not pass the static test in my setup.
- **Changes to the planner:** none to the planning code. `prepare.py` builds only the planner program and moves its timers to the ROS clock.
- **No Gazebo:** `static_test.py` and `moving_test.py` play the world. The drone follows commands perfectly, as in MIT's own `fake_sim`.
- **Lidar:** ideal 2D ray casting, 20 m range, 10 Hz, no noise. Pillars are seen at their full height as soon as one side is visible.
- **Slow motion:** in all flights except the real-time ones, 1 simulated second takes 4 real ones, so that 2 cores can keep up. The planner therefore gets its answers about four times faster, in simulated time, than on a real drone with this computer. In the static forest 10 of 10 flights succeed in slow motion and 8 of 10 near real time.
- **Near real time:** the simulated clock ran at 93% of real time in the static forest and 78% in the mixed scenes, where my script sends 2,500 box messages per second. The 100-box and sensor-range tests ran in slow motion only. An earlier single flight at half speed passed 0.06 m from a pillar, which I also count as a collision.
- **Moving boxes:** the planner receives their exact paths, as MIT's obstacle node publishes them. MIT's camera-based tracker is not used. Each flight has its own random seed.
- **Success** means the goal is reached and no surface comes within 0.1 m of the drone's centre, the radius in MIT's collision checker. For the boxes I measure to the box surface, which is stricter than MIT's centre-to-centre check.

## Run it

Linux, no root needed. The build takes about 5 minutes.

```
bash setup.sh
RATE=0.25 bash run.sh static_test.py first 60 60      # short test, about 1 minute
RATE=0.25 bash run.sh static_test.py full 305 160     # the paper's course, about 6 minutes
bash batch.sh                                         # the 81 slow-motion flights, about 5 hours
bash realtime.sh                                      # the ten real-time forest flights, needs 4 cores, about 17 minutes
bash realtime_mixed.sh                                # the 40 real-time mixed flights, needs 4 cores, about 55 minutes
```

## Files

- `static_test.py`, `moving_test.py`: the simulated world and the measurements
- `prepare.py`, `setup.sh`, `run.sh`, `batch.sh`, `realtime.sh`, `realtime_mixed.sh`: build and run
- `analyse.py`: makes the tables and figures
- `results.zip`: summary, and flight path at 20 points per second, for all 131 flights. `analyse.py` unpacks it
- `results.csv`: every number in one table

## Mistakes I fixed on the way

- The first moving-box flights failed because my simulator placed the boxes differently from the formula sent to the planner. `moving_test.py` now checks this before every flight.
- The first mixed flights used the wrong forest, with the goal 3 cm from a pillar. Those runs are not counted.

## Credit

MIGHTY is by Kota Kondo and co-authors at MIT: [mit-acl/mighty](https://github.com/mit-acl/mighty). `setup.sh` downloads their code; none of it is copied here. The test scripts were written with the help of an AI assistant (Claude).
