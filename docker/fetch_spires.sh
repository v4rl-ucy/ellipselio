#!/bin/bash
# Download one Oxford Spires sequence (LiDAR scans + IMU + ground truth only; no images) from the public
# Hugging Face dataset ori-drs/oxford_spires_dataset (no account needed), then build a ROS 2 bag with
# docker/spires_to_ros2bag.py inside the image.
# usage: fetch_spires.sh <data_dir> [sequence=2024-03-13-observatory-quarter-01]
#   observatory-quarter-01: lidar-clouds.zip 2.1 GB, imu.csv 16 MB, gt-tum.txt 1 MB; bag ~5.3 GB
set -e
DATA=$1; SEQ=${2:-2024-03-13-observatory-quarter-01}
U=https://huggingface.co/datasets/ori-drs/oxford_spires_dataset/resolve/main/sequences/$SEQ
OUTD=$DATA/${SEQ#*-*-*-}
mkdir -p "$OUTD"
curl -fsSL -C - -o "$OUTD/imu.csv" "$U/raw/imu.csv"
curl -fsSL -o "$OUTD/gt-tum.txt" "$U/processed/trajectory/gt-tum.txt"
curl -fsSL -C - -o "$OUTD/lidar-clouds.zip" "$U/raw/lidar-clouds.zip"
echo "downloaded to $OUTD; now convert:"
echo "docker run --rm -u \$(id -u):\$(id -g) -v $DATA:/data osrr/v4rl-ucy__ellipselio:demo bash -lc \\"
echo "  'source /opt/ros/humble/setup.bash; python3 /ellipselio_ws/src/ellipselio/docker/spires_to_ros2bag.py /data/${SEQ#*-*-*-}/lidar-clouds.zip /data/${SEQ#*-*-*-}/imu.csv /data/${SEQ#*-*-*-}/bag'"
