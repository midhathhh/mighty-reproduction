#!/bin/bash
# Repeats the 81 quarter-speed flights, two at a time. Takes about 5 hours on 2 cores. realtime.sh and realtime_mixed.sh do the others.
cd "$(dirname "$0")"; export RATE=${RATE:-0.25}; n=20
run() { while [ $(jobs -rp | wc -l) -ge ${JOBS:-2} ]; do wait -n; done; n=$((n+1)); ROS_DOMAIN_ID=$n "$@" & }
for i in 01 02 03 04 05 06 07 08 09 10; do run bash run.sh static_test.py static_$i 305 160; done
for s in 0 1 2 3 4 5 6 7 8 9; do run bash run.sh moving_test.py dyn100_$s $s; done
export FOREST=1 WORLD=dynamic_forest.world
for s in $(seq 0 19); do run bash run.sh moving_test.py mixed_$s $s; done
for s in $(seq 0 19); do run env SET='{planner_Cw: 1.3, dynamic_weight: 1000.0}' bash run.sh moving_test.py near_$s $s; done
unset FOREST WORLD
for i in 1 2 3; do for r in 1.5 2 3 4 6 8 12; do run env RANGE=$r bash run.sh static_test.py range${r}_$i 305 160; done; done
wait; bash run.sh analyse.py
