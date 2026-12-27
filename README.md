# Reproducing MIGHTY, a drone trajectory planner from MIT

Midhat Fatima, NUST PNEC Karachi

This repo reproduces the forest and moving-obstacle tests of **MIGHTY** (MIT Aerospace Controls Lab, IEEE RA-L 2026, [arXiv 2511.10822](https://arxiv.org/abs/2511.10822)) on a 2-core computer without Gazebo, and adds two experiments of its own.

**Main results**

- **Static forest: reproduced.** 10 of 10 flights succeed over 305 m, in 79.0 s on average. The paper reports 10 of 10 and 79.0 s.
- **100 moving boxes: reproduced.** 10 of 10 flights succeed.
- **Moving boxes and pillars together: not reproduced at first.** With the paper's settings, 4 of 10 flights hit a pillar. All five contacts happened while a moving box was within 3 m.
- **A shorter avoidance radius fixes it.** On the same 10 scenes, success rises from 6 of 10 to 10 of 10.
- **The drone needs to see about 4 m ahead** to fly this forest safely at 4 m/s.

![Ten flights seen from above](figures/forest_paths.png)

## 1. Static forest: 305 m, 569 pillars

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

The jerk values are lower than the paper's. I have not found out why.

## 2. Moving obstacles: 105 m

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

"Avoidance radius" is the distance at which a moving obstacle starts to push the path away (`planner_Cw`). The paper uses 3.0 m with weight 10. The last column uses 1.3 m with weight 1000, the values in MIT's later release v0.0.8. Nothing else changes.

My explanation: both the pillars and the moving boxes are soft penalties. With a 3 m radius the penalty grows with the sixth power of distance, so a box 2 to 3 m away can outweigh a pillar right next to the drone. Ten scenes is a small sample, so this needs more flights to confirm. My scenes may also differ from the paper's, which does not give its random seeds.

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
- **Slow motion:** 1 simulated second takes 4 real ones, so that 2 cores can keep up. The planner therefore gets its answers about four times faster, in simulated time, than on a real drone with this computer. The result does depend on this: an earlier single flight at half speed took 79.7 s but passed only 0.06 m from a pillar, which I count as a collision. One flight in real time finished without a collision, but took 94 s because the computer could only send 84% of the commands.
- **Moving boxes:** the planner receives their exact paths, as MIT's obstacle node publishes them. MIT's camera-based tracker is not used. Each flight has its own random seed.
- **Success** means the goal is reached and no surface comes within 0.1 m of the drone's centre, the radius in MIT's collision checker. For the boxes I measure to the box surface, which is stricter than MIT's centre-to-centre check.

## Run it

Linux, no root needed. The build takes about 5 minutes.

```
bash setup.sh
RATE=0.25 bash run.sh static_test.py first 60 60      # short test, about 1 minute
RATE=0.25 bash run.sh static_test.py full 305 160     # the paper's course, about 6 minutes
bash batch.sh                                         # all 61 flights, about 4 hours
```

## Files

- `static_test.py`, `moving_test.py`: the simulated world and the measurements
- `prepare.py`, `setup.sh`, `run.sh`, `batch.sh`: build and run
- `analyse.py`: makes the tables and figures
- `results.zip`: summary, and flight path at 20 points per second, for all 61 flights. `analyse.py` unpacks it
- `results.csv`: every number in one table

## Mistakes I fixed on the way

- The first moving-box flights failed because my simulator placed the boxes differently from the formula sent to the planner. `moving_test.py` now checks this before every flight.
- The first mixed flights used the wrong forest, with the goal 3 cm from a pillar. Those runs are not counted.

## Credit

MIGHTY is by Kota Kondo and co-authors at MIT: [mit-acl/mighty](https://github.com/mit-acl/mighty). `setup.sh` downloads their code; none of it is copied here. The test scripts were written with the help of an AI assistant (Claude).
