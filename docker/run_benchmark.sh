#!/bin/bash
# Headless MRRP benchmark (see Dockerfile header). Prints "[demo] RESULT: PASS|FAIL".
set -u
WS=/catkin_ws/src/tuw_multi_robot
D=$WS/docker
OUT=${OUT:-/results}
TRIALS=${TRIALS:-30}
ROBOTS=${ROBOTS:-"4 8 14 18 24"}
VARIANTS=${VARIANTS:-"pp_none,pp_bt,srrp,pp_pr,full"}
W200_ROBOTS=${W200_ROBOTS:-"10 20 30 40 50 60 80 100"}
W200_TRIALS=${W200_TRIALS:-5}
W200_VARIANTS=${W200_VARIANTS:-"pp_none,srrp,pp_pr,full"}
TIME_LIMIT=${TIME_LIMIT:-10}
SUITES=${SUITES:-"warehouse warehouse_hard warehouse200"}
mkdir -p $OUT
CSV=$OUT/results.csv
rm -f $CSV
echo "[demo] ROS_MASTER_URI=$ROS_MASTER_URI  nproc=$(nproc)  load: $(cat /proc/loadavg)"

roscore -p $ROS_MASTER_PORT > $OUT/roscore.log 2>&1 &
CORE=$!
for i in $(seq 50); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done

run_suite () {  # label map_yaml mode robots trials variants radius [extra args]
  local label=$1 map=$2 mode=$3 robots=$4 trials=$5 variants=$6 radius=$7; shift 7
  echo "[demo] ===== $label ($mode, robots: $robots, trials: $trials, variants: $variants, radius $radius m) ====="
  rm -rf /tmp/graph_cache; mkdir -p /tmp/graph_cache
  roslaunch --wait $D/bench.launch map_yaml:=$map > $OUT/launch_$label.log 2>&1 &
  local L=$!
  python3 $D/benchmark.py --map $map --label $label --mode $mode --robots "$robots" --trials $trials \
      --variants $variants --radius $radius --time_limit $TIME_LIMIT --out $CSV "$@" 2>&1 | grep -v "^\s*$"
  kill -INT $L; wait $L 2>/dev/null
}

R=$WS/tuw_multi_robot_router/cfg/maps
M=$WS/tuw_multi_robot_demo/cfg/maps
for s in $SUITES; do
  case $s in
    warehouse)      run_suite warehouse      $R/warehouse/map.yaml      random "$ROBOTS" $TRIALS $VARIANTS 0.45 --seed 1 ;;
    warehouse_hard) run_suite warehouse_hard $R/warehouse_hard/map.yaml random "$ROBOTS" $TRIALS $VARIANTS 0.45 --seed 1 ;;
    warehouse200)   run_suite warehouse200   $M/warehouse200/map.yaml   goalfiles "$W200_ROBOTS" $W200_TRIALS $W200_VARIANTS 0.3 \
                        --goal_dir $WS/tuw_multi_robot_demo/cfg/goals/warehouse200 --stage_world $M/warehouse200/stage.world ;;
  esac
done
kill -INT $CORE; wait $CORE 2>/dev/null
echo "[demo] load after: $(cat /proc/loadavg)"
python3 $D/summarize.py $CSV
