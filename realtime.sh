#!/bin/bash
# The paper's course ten times in real time (RATE=1), one flight at a time. Needs about 4 cores. Takes about 17 minutes.
# If it stops with "rmw handle is invalid", shared memory is too small: sudo mount -o remount,size=4G /dev/shm
cd "$(dirname "$0")"; export RATE=1
for i in 01 02 03 04 05 06 07 08 09 10; do bash run.sh static_test.py realtime_$i 305 160; done
