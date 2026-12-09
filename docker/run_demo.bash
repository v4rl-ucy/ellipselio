#!/bin/bash
# Headless EllipseLIO run on a ROS 2 bag, with trajectory recording and evo evaluation.
# usage: run_demo.bash <bag_dir> <config (name in share/config, or absolute path)> <gt.tum|-> <out_dir> [rate]
# (no "set -u" before sourcing ROS: its setup scripts use unset variables)
BAG=$1; CFG=$2; GT=$3; OUT=$4; RATE=${5:-1.0}
source /opt/ros/humble/setup.bash
source /ellipselio_ws/install/setup.bash
set -u
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-/ellipselio_ws/src/ellipselio/docker/fastdds.xml}
mkdir -p "$OUT"
if [[ "$CFG" == /* ]]; then CPATH=$(dirname "$CFG"); CFILE=$(basename "$CFG");
else CPATH=$(ros2 pkg prefix ellipselio)/share/ellipselio/config; CFILE=$CFG; fi
LIDT=$(python3 -c "import yaml,sys;d=yaml.safe_load(open('$CPATH/$CFILE'));p=d['/**']['ros__parameters'];print(p['lidar']['topic'],p['imu']['topic'])")
IMU_RATE=$(python3 -c "import yaml;print(yaml.safe_load(open('$CPATH/$CFILE'))['/**']['ros__parameters']['imu']['rate'])")
echo "[demo] bag=$BAG config=$CPATH/$CFILE topics=$LIDT rate=$RATE OMP_NUM_THREADS=$OMP_NUM_THREADS"
echo "[demo] host load at start: $(cat /proc/loadavg)"

ros2 launch ellipselio ellipselio_standalone.launch.py config_path:=$CPATH config_file:=$CFILE rviz:=false \
    > "$OUT/ellipselio.log" 2>&1 &
LPID=$!
python3 /ellipselio_ws/src/ellipselio/docker/record_odom.py "$OUT" > "$OUT/recorder.log" 2>&1 &
RPID=$!
sleep 6
T0=$(date +%s)
ros2 bag play "$BAG" --clock $IMU_RATE --rate $RATE --topics $LIDT > "$OUT/play.log" 2>&1
T1=$(date +%s)
sleep 5
echo "[demo] playback done in $((T1-T0)) s; host load at end: $(cat /proc/loadavg)"
kill -INT $RPID; sleep 2
kill -INT $LPID; sleep 3; pkill -INT -f component_container 2>/dev/null; wait 2>/dev/null

NKF=$(wc -l < "$OUT/traj_kf.tum"); NOD=$(wc -l < "$OUT/traj_imu.tum")
echo "[demo] scan-rate poses: $NKF, imu-rate odometry msgs: $NOD"
echo "[demo] node ERROR lines: $(grep -c ERROR "$OUT/ellipselio.log") (startup 'no new data' messages are normal)"
python3 - "$OUT" <<'PY'
import sys, numpy as np
d = np.genfromtxt(f'{sys.argv[1]}/analytics.csv', delimiter=',', names=True)
if d.size:
    tt = d['total_time'] * 1000
    print(f"[demo] per-scan time (ms): mean {tt.mean():.1f} median {np.median(tt):.1f} p95 {np.percentile(tt,95):.1f} "
          f"max {tt.max():.1f} | node mean {d['total_mean'][-1]*1000:.1f} | scan pts {d['scan_size'].mean():.0f} "
          f"| map pts {int(d['map_size'][-1])} | RAM {int(d['ram_usage'][-1])} | cpu {d['cpu_usage'].mean():.0f}")
PY
RES=FAIL
if [ "$NKF" -gt 10 ]; then RES=PASS; fi
if [ "$GT" != "-" ] && [ "$NKF" -gt 10 ]; then
  EST="$OUT/traj_kf.tum"
  # EST_TO_GT="tx ty tz qx qy qz qw": pose of the ground-truth body frame in the IMU frame (optional; for
  # Oxford Spires the GT frame is rotated ~90 deg in yaw w.r.t. the IMU, which matters for RPE, not for APE)
  if [ -n "${EST_TO_GT:-}" ]; then
    python3 /ellipselio_ws/src/ellipselio/docker/to_sensor_frame.py "$OUT/traj_kf.tum" "$OUT/traj_kf_gtframe.tum" $EST_TO_GT
    EST="$OUT/traj_kf_gtframe.tum"
  fi
  evo_ape tum "$GT" "$EST" -a --t_max_diff 0.02 --save_results "$OUT/ape.zip" --no_warnings > "$OUT/ape.txt" 2>&1
  evo_rpe tum "$GT" "$EST" -a --delta 1 --delta_unit m --all_pairs --t_max_diff 0.02 --no_warnings > "$OUT/rpe.txt" 2>&1
  evo_rpe tum "$GT" "$EST" -a --delta 1 --delta_unit m --all_pairs -r angle_deg --t_max_diff 0.02 --no_warnings > "$OUT/rpe_rot.txt" 2>&1
  APE=$(awk '/rmse/{print $2}' "$OUT/ape.txt"); RPE=$(awk '/rmse/{print $2}' "$OUT/rpe.txt"); RPER=$(awk '/rmse/{print $2}' "$OUT/rpe_rot.txt")
  LEN=$(evo_traj tum "$EST" 2>/dev/null | grep -o "[0-9.]*m path length")
  echo "[demo] trajectory: $NKF poses, $LEN"
  echo "[demo] APE (SE3 Umeyama, rmse) = ${APE} m; RPE (1 m, all pairs, rmse) = ${RPE} m / ${RPER} deg"
  python3 -c "import sys; sys.exit(0 if float('${APE:-1e9}') < 10 else 1)" || { RES=FAIL; echo "[demo] diverged (APE >= 10 m)"; }
fi
echo "[demo] RESULT: $RES"
