#!/bin/bash
# SVIn+ headless demo on a synthetic underwater sequence (stereo + IMU + pressure depth + DVL).
# Runs okvis_node twice on the same bag:
#   1) svin_plus : tightly coupled visual-inertial + depth + DVL (isDepthUsed/isDVLUsed true)
#   2) vio_only  : same config with depth and DVL disabled (plain OKVIS-style VIO)
# and prints the ATE of each run. PASS if the SVIn+ run tracks the whole sequence with
# ATE below ATE_MAX (default 0.30 m).
# Env: DURATION (s, default 40), TURBID (low-visibility segment "a:b" s, default 20:23),
#      RATE (bag playback rate, default 0.5), ATE_MAX (m, default 0.30)
set +u
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
DURATION=${DURATION:-40}; TURBID=${TURBID:-20:23}; RATE=${RATE:-0.5}; ATE_MAX=${ATE_MAX:-0.30}
OUT=${OUT:-/tmp/svin_demo}
echo "[demo] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} duration=${DURATION}s turbid=${TURBID} rate=${RATE}"
python3 /ws/docker/make_synthetic_bag.py --out $OUT --duration $DURATION --turbid "$TURBID" || { echo "[demo] RESULT: FAIL (data generation)"; exit 1; }
mkdir -p /tmp/svin_out

run_mode () {
  local mode=$1 cfg=$OUT/config_$1.yaml
  cp /ws/docker/config_synthetic.yaml $cfg
  if [ "$mode" = vio_only ]; then
    sed -i 's/^isDepthUsed: true/isDepthUsed: false/; s/^isDVLUsed: true/isDVLUsed: false/' $cfg
  fi
  rm -f $OUT/stop_$mode
  /ws/install/okvis_ros/lib/okvis_ros/okvis_node --ros-args -p config_filename:=$cfg \
     -r camera0:=/cam0/image_raw -r camera1:=/cam1/image_raw > $OUT/okvis_$mode.log 2>&1 &
  local okvis_pid=$!
  python3 /ws/docker/record_and_eval.py $OUT/groundtruth.csv $OUT/$mode $OUT/stop_$mode > $OUT/eval_$mode.log 2>&1 &
  local eval_pid=$!
  sleep 4
  echo "[demo] [$mode] playing bag ..."
  local t0=$(date +%s)
  ros2 bag play $OUT/bag -r $RATE > $OUT/play_$mode.log 2>&1
  sleep 3
  echo "[demo] [$mode] bag played in $(( $(date +%s) - t0 )) s"
  touch $OUT/stop_$mode
  wait $eval_pid
  kill -INT $okvis_pid 2>/dev/null; sleep 2; kill -9 $okvis_pid 2>/dev/null
  wait $okvis_pid 2>/dev/null; pkill -9 -f lib/okvis_ros/okvis_node 2>/dev/null; sleep 1
  echo "[demo] [$mode] okvis_node: $(grep -c 'scaled mean_depth' $OUT/okvis_$mode.log) depth factors logged, $(grep -c 'DVL Measurement Processing' $OUT/okvis_$mode.log) DVL factors logged"
  grep '^\[eval\]' $OUT/eval_$mode.log
}

run_mode svin_plus
run_mode vio_only

ATE=$(grep -o 'svin_plus ATE_RMSE=[0-9.na]*' $OUT/eval_svin_plus.log | cut -d= -f2)
MATCH=$(grep -o 'svin_plus.*matched=[0-9]*/[0-9]*' $OUT/eval_svin_plus.log | grep -o 'matched=[0-9]*/[0-9]*' | cut -d= -f2)
echo "[demo] SVIn+ (VI+depth+DVL) ATE_RMSE=${ATE} m, matched frames=${MATCH}"
if [ -n "$ATE" ] && [ "$ATE" != nan ] && python3 -c "import sys; a,(m,n)=float('$ATE'),map(int,'$MATCH'.split('/')); sys.exit(0 if a<$ATE_MAX and m>0.8*n else 1)"; then
  echo "[demo] RESULT: PASS"
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
