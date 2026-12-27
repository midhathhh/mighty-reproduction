#!/bin/bash
# The 20 mixed scenes in real time (RATE=1) with both settings, one flight at a time. Needs about 4 cores. Takes about 45 minutes.
# If it stops with "rmw handle is invalid", shared memory is too small: sudo mount -o remount,size=4G /dev/shm
cd "$(dirname "$0")"; export RATE=1 FOREST=1 WORLD=dynamic_forest.world
for s in $(seq 0 19); do
  bash run.sh moving_test.py rtmixed_$s $s
  SET='{planner_Cw: 1.3, dynamic_weight: 1000.0}' bash run.sh moving_test.py rtnear_$s $s
done
