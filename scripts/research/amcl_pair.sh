#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1
out="${1:?new output directory required}"
mkdir "$out"
for i in 1 2 3; do
    ROS_DOMAIN_ID=$((88+i*2)) python3 scripts/research/replay_amcl.py "$out/base_$i" 0.2 > "$out/base_$i.log" 2>&1 &
    p1=$!
    ROS_DOMAIN_ID=$((89+i*2)) python3 scripts/research/replay_amcl.py "$out/low_$i" 0.005 > "$out/low_$i.log" 2>&1 &
    p2=$!
    wait "$p1"
    wait "$p2"
    echo "pair $i complete"
done
