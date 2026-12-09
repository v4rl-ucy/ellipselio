#!/bin/bash
# Run DLIO (baseline) headless on a Spires bag, record /dlio/odom_node/odom as TUM and evaluate with evo.
# usage: run_dlio.bash <bag_dir> <gt.tum|-> <out_dir> [voxel_res=0.25] [rate=1.0]
BAG=$1; GT=$2; OUT=$3; VOX=${4:-0.25}; RATE=${5:-1.0}
source /opt/ros/humble/setup.bash
source /dlio_ws/install/setup.bash
source /ellipselio_ws/install/setup.bash
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-/ellipselio_ws/src/ellipselio/docker/fastdds.xml}
H=/ellipselio_ws/src/ellipselio/docker/baseline_dlio
mkdir -p "$OUT"
echo "[dlio] bag=$BAG voxel=$VOX rate=$RATE; host load at start: $(cat /proc/loadavg)"
ros2 run direct_lidar_inertial_odometry dlio_odom_node --ros-args \
    --params-file $H/dlio_spires.yaml --params-file $H/dlio_params.yaml \
    -p use_sim_time:=true -p odom/preprocessing/voxelFilter/res:=$VOX -p map/sparse/leafSize:=$VOX \
    -r pointcloud:=/hesai/pandar -r imu:=/alphasense_driver_ros/imu -r odom:=/dlio/odom_node/odom \
    > "$OUT/dlio.log" 2>&1 &
python3 $H/record_dlio.py "$OUT" > "$OUT/recorder.log" 2>&1 &
RPID=$!
sleep 5
T0=$(date +%s)
ros2 bag play "$BAG" --clock 400 --rate $RATE --topics /hesai/pandar /alphasense_driver_ros/imu > "$OUT/play.log" 2>&1
T1=$(date +%s); sleep 5
echo "[dlio] playback done in $((T1-T0)) s; host load at end: $(cat /proc/loadavg)"
kill -INT $RPID; sleep 2; pkill -INT -f dlio_odom_node; sleep 5; pkill -KILL -f dlio_odom_node 2>/dev/null; wait 2>/dev/null  # DLIO sometimes ignores SIGINT
N=$(wc -l < "$OUT/traj.tum"); echo "[dlio] odometry poses: $N"
python3 - "$OUT" <<'PY'
import sys, re
t = re.findall(r'Computation Time :: +([0-9.]+) ms +// Avg: +([0-9.]+) / Max: +([0-9.]+)', open(f'{sys.argv[1]}/dlio.log', errors='ignore').read())
if t: print(f'[dlio] per-scan time (ms): mean {float(t[-1][1]):.1f} max {float(t[-1][2]):.1f} over {len(t)} reports (DLIO console stat)')
PY
if [ "$GT" != "-" ] && [ "$N" -gt 10 ]; then
  EST="$OUT/traj.tum"
  if [ -n "${EST_TO_GT:-}" ]; then   # same meaning as in docker/run_demo.bash (base_link = IMU here)
    python3 /ellipselio_ws/src/ellipselio/docker/to_sensor_frame.py "$OUT/traj.tum" "$OUT/traj_gtframe.tum" $EST_TO_GT
    EST="$OUT/traj_gtframe.tum"
  fi
  evo_ape tum "$GT" "$EST" -a --t_max_diff 0.02 --no_warnings > "$OUT/ape.txt" 2>&1
  evo_rpe tum "$GT" "$EST" -a --delta 1 --delta_unit m --all_pairs --t_max_diff 0.02 --no_warnings > "$OUT/rpe.txt" 2>&1
  evo_rpe tum "$GT" "$EST" -a --delta 1 --delta_unit m --all_pairs -r angle_deg --t_max_diff 0.02 --no_warnings > "$OUT/rpe_rot.txt" 2>&1
  echo "[dlio] APE (SE3 Umeyama, rmse) = $(awk '/rmse/{print $2}' "$OUT/ape.txt") m; RPE (1 m, all pairs, rmse) = $(awk '/rmse/{print $2}' "$OUT/rpe.txt") m / $(awk '/rmse/{print $2}' "$OUT/rpe_rot.txt") deg"
fi
