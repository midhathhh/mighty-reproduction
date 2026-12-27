#!/bin/bash
# run.sh SCRIPT ARGS...   RATE=0.25 means 1 simulated second takes 4 real ones
HERE=$(cd "$(dirname "$0")" && pwd); export MAMBA_ROOT_PREFIX=$HERE/work/root FASTRTPS_DEFAULT_PROFILES_FILE=$HERE/fastdds.xml
eval "$($HERE/work/bin/micromamba shell hook -s bash)"; micromamba activate ros; source $HERE/work/install/setup.bash
cd $HERE && python3 "$@"
