# MIGHTY reproduction

I am trying to reproduce the static forest test from **MIGHTY** (MIT Aerospace Controls Lab, RA-L 2026, [arXiv 2511.10822](https://arxiv.org/abs/2511.10822)), a trajectory planner for drones. The planner is the authors' own code, from [mit-acl/mighty](https://github.com/mit-acl/mighty). This repo holds my build and test scripts, not the planner.

**Status: work in progress. No result here matches the paper yet.**

## What is different from the paper

- No Gazebo. I use the authors' light simulator, which assumes the drone follows commands perfectly.
- The 569 pillars come from the authors' `hard_forest.world`. `forest.py` turns them into a point cloud.
- The drone sees every obstacle within a set range, instead of using a simulated lidar.
- It runs on a GitHub Codespace, so planning times cannot be compared with the paper.

## Files

- `Dockerfile` builds ROS 2 Humble and MIGHTY v0.0.8 without Gazebo
- `forest.py` flies the paper's forest and measures time, path length and distance to the nearest pillar
- `smoke_test.py` is a short flight through a small random forest, to check the build
- `diag.py` shows where a flight was slow or close to an obstacle

## Run

```
docker build -t mighty-lab .
docker run --rm --shm-size=1g -v $PWD:/lab mighty-lab bash -ic 'python3 /lab/forest.py run1 305 4 400'
```

## Log

Single flights, 27 Dec 2026. Speed limit 4 m/s.

| Course | Machine | Sensor | Result |
|---|---|---|---|
| 60 m | 2 cores | 5 m, 30 Hz | Not reached in 90 s, hit a pillar |
| 60 m | 4 cores | 5 m, 30 Hz | Reached in 18.2 s, hit pillars |
| 60 m | 4 cores | 15 m, 30 Hz | Reached in 19.3 s, no collision |
| 305 m | 4 cores | 15 m, 30 Hz | Hit pillars, stuck at about 195 m |
| 305 m | 4 cores | 10 m, 10 Hz | Hit pillars, stuck at about 80 m |

The paper reports 10 of 10 flights reaching the goal, in 79.0 s on average.

- On 2 cores the planner sent about 9 flight commands a second instead of 100, so the drone flew in slow motion.
- Next: find out why the planner flies straight at pillars on the full course. I suspect map updates arrive late.
