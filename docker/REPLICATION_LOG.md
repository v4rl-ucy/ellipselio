---
venue: RAL
year: 2026
repo: v4rl-ucy__ellipselio
url: https://github.com/v4rl-ucy/ellipselio
commit: 15655fe
paper: "EllipseLIO: Adaptive LiDAR Inertial Odometry With an Ellipsoid Representation"
languages: C++
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash, docker/record_odom.py, docker/to_sensor_frame.py, docker/fastdds.xml, docker/config/qt64_spires_headless.yaml, docker/fetch_spires.sh, docker/spires_to_ros2bag.py, docker/baseline_dlio/ (Dockerfile, run_dlio.bash, record_dlio.py, dlio_spires.yaml, dlio_params.yaml)
base_image: ros:humble
gpu_required: "no"
data: downloaded Oxford Spires observatory-quarter-01 + keble-college-02 raw LiDAR PCDs + IMU csv + GT (public Hugging Face ori-drs/oxford_spires_dataset, 2.1 + 2.2 GB, no account) -> LiDAR+IMU ROS 2 bags (5.3 / 5.5 GB)
demo: plays an Oxford Spires ROS 2 bag at 1x through the EllipseLIO component headless, records per-scan poses and /analytics timing, evo APE/RPE vs ground truth; DLIO baseline on the same bags
run_command: docker build --network=host -t osrr/v4rl-ucy__ellipselio:demo . && docker/fetch_spires.sh <data> && docker run --rm --cpus=3 --shm-size=1g -e ROS_DOMAIN_ID=348 -e EST_TO_GT="0.0187 -0.0078 -0.0706 -0.0002 0.0018 -0.7110 0.7032" -v <data>:/data osrr/v4rl-ucy__ellipselio:demo /ellipselio_ws/src/ellipselio/docker/run_demo.bash /data/observatory-quarter-01/bag /ellipselio_ws/src/ellipselio/docker/config/qt64_spires_headless.yaml /data/observatory-quarter-01/gt-tum.txt /data/out 1.0
result: success
result_detail: "Oxford Spires at 1x, 3 CPUs, host load ~7-16: EllipseLIO APE 0.054 m observatory-01 / 0.055 m keble-02 (paper 0.06 / 0.05), RPE(1 m) 0.031 / 0.033 m, 20-23 ms per scan; DLIO baseline (0.25 m) APE 0.184 / 0.080 m (paper 0.18 / 0.06); RESULT: PASS"
fixes: Spires raw PCD scans + imu.csv converted to a ROS 2 bag with rosbags (Hesai point layout repacked 48 -> 32 bytes); FastDDS profile with domainIDGain=100 (ROS_DOMAIN_ID 348 > 232 overflows RTPS ports) and 32 MB SHM segment for ~2 MB scans; bag kept in page cache (busy HDD starved ros2 bag play); GT frame differs from the IMU frame by ~90 deg yaw, trajectory re-expressed before RPE; headless config copy (map/scan/markers off, no RViz)
image_size: 3.5 GB (+0.06 GB DLIO layer)
build_minutes: 9
work_minutes: 70
date: "2026-12-07"
---

## Summary

EllipseLIO is a tightly coupled LiDAR-inertial odometry (IKFoM iterated error-state Kalman
filter, FAST-LIO2 lineage) whose map is a set of i-Octrees over range bins with per-point
ellipsoids from tensor voting; the registration residual adapts to plane / line / ball
primitives. The repository is a single ROS 2 (Humble/Jazzy) package with configs for 11
dataset/sensor combinations, no Docker files and no data. I built it in `ros:humble`, wrote a
headless demo that plays a ROS 2 bag at real time through the composable node, records the
per-scan filter pose (TF `odom_ellipselio -> imu_ellipselio`) and the node's own `/analytics`
timing, and evaluates with evo. Data: two Oxford Spires sequences from the paper's Table I
(observatory-01, keble-02), built from the public Hugging Face raw files (Hesai QT64 PCD scans +
Alphasense IMU csv + ground-truth TUM), without the multi-GB camera rosbags. EllipseLIO reproduces
the paper's APE (0.054 / 0.055 m vs 0.06 / 0.05 m), and the DLIO baseline (one of the paper's
four baselines, ROS 2 branch) reproduces its Table I entry on observatory-01 (0.18 m vs 0.18 m).

## Repository

- `src/map_processing.cpp` (`MappingNode`): parameters, timers driven by `/clock`, scan/IMU
  synchronisation, IEKF update with `TensorRegistration`, incremental ellipsoid map, publishers
  (`/ellipselio_odom`, `/analytics`, TF, map/scan/markers).
- `src/lidar_processing.cpp`: per-sensor point types (Livox, Velodyne, Ouster, Hesai, Gazebo,
  Isaac Sim), range bins with adaptive octree resolution; `include/ioctree/` i-Octree.
- `src/imu_processing.cpp`: IMU init, propagation, undistortion; `include/ikfom/` IKFoM/MTK.
- `config/*.yaml`: Newer College (os64/os128), Oxford Spires (qt64), BotanicGarden, GEODE
  (vlp16/os64/avia), GRACO, GrandTour (vlp16/xt32/mid360), HDMapping.
- `launch/ellipselio_standalone.launch.py`: component container + node (+ RViz by default).

## Steps

1. Read README, CMake, launch, configs and the paper (arXiv 2605.21150v2). Paper: 36 sequences in
   5 datasets (Newer College, Oxford Spires, Botanic Garden, GRACO, GEODE), metric APE RMSE with
   SE(3) Umeyama alignment in evo; baselines DLIO, FAST-LIO2, LIO-SAM, iG-LIO (at 0.1 m and tuned
   resolution); runtime 35 ms per scan on parkland-mound (i9-13905H).
2. Data choice: Newer College downloads go through a request form (skipped: no sign-ups). Oxford
   Spires is on Hugging Face (`ori-drs/oxford_spires_dataset`, not gated). Its rosbags are 5-20 GB
   because of the cameras, but each sequence also has `raw/lidar-clouds.zip` (one binary PCD per
   Hesai scan with `x y z intensity timestamp ring`, absolute per-point times),
   `raw/imu.csv` and `processed/trajectory/gt-tum.txt`. I picked the two smallest paper sequences:
   observatory-quarter-01 (2.1 GB zip, 289 s, 2894 scans) and keble-college-02 (2.2 GB, 300 s).
3. `Dockerfile`: `ros:humble` + pcl_ros, cv_bridge, image_transport, rclcpp_components, PCL,
   OpenCV, Boost, evo 1.31.1, rosbags 0.10.9 (numpy<2). `colcon build` with `MAKEFLAGS=-j3
   --parallel-workers 1`: compiled cleanly in 59 s (whole image 6.6 min). No source fixes needed.
4. `docker/spires_to_ros2bag.py` converts the zip + csv into a ROS 2 sqlite3 bag with
   `/hesai/pandar` (PointCloud2, header stamp = PCD filename = scan start) and
   `/alphasense_driver_ros/imu`, the topics in `config/qt64_spires.yaml` (`lidar.type: 4` Hesai).
5. First run failed with FastDDS `Calculated port number is too high. Probably the domainId is
   over 232`: ROS_DOMAIN_ID 348 overflows the default port mapping. Fix: `docker/fastdds.xml` with
   `domainIDGain=100` (as in the Super-LIO replication) and a 32 MB SHM segment for 2-3 MB scans.
6. Second run: `Lidar has no new data` and `rosbag2_player: Message queue starved`; IMU arrived at
   20 Hz instead of 400 Hz. The 7.9 GB bag on the busy /data HDD read at ~29 MB/s. Fix: repack the
   48-byte Hesai points to 32 bytes (bag 5.3 GB) and read the bag once so it sits in page cache
   (the README note says to put the bag on a fast disk).
7. Run 1 (observatory-01): APE 0.054 m, but RPE(1 m) 1.40 m = sqrt(2) x 1 m, the signature of a
   90 deg rotation between the estimated body frame (IMU) and the GT body frame. A Kabsch fit of
   body-frame displacements gave R_gt<-imu = Rz(+90 deg), i.e. the inverse of the `r_imu_lidar`
   quaternion in the config. `docker/to_sensor_frame.py` re-expresses the IMU trajectory in the GT
   frame (`EST_TO_GT` = inverse of the config extrinsic); RPE drops to 0.031 m, APE unchanged
   (0.054 m; Umeyama alignment absorbs the rotation).
8. Baseline: DLIO `feature/ros2` @ c8acc37 (paper baseline) in `docker/baseline_dlio/Dockerfile`
   layered on the demo image (1.8 min build). base_link = IMU, lidar extrinsic from the
   EllipseLIO config, voxel 0.25 m (the paper's tuned DLIO resolution), DLIO auto-detects the Hesai
   `timestamp` field. Same bag, same evo settings.
9. Rebuilt the image with the final `docker/` files and reran both sequences from the image.
   On keble-02 the DLIO node ignored SIGINT at the end of the run; `run_dlio.bash` now sends
   SIGKILL after 5 s.

## Result

EllipseLIO, final image, observatory-quarter-01 (`--cpus=3`, `OMP_NUM_THREADS=3`, rate 1.0):

```
[demo] host load at start: 6.89 9.76 11.66 2/1301 40
[demo] playback done in 290 s; host load at end: 12.96 11.42 11.74 7/1426 145
[demo] scan-rate poses: 2744, imu-rate odometry msgs: 28671
[demo] per-scan time (ms): mean 20.2 median 18.6 p95 34.2 max 56.9 | node mean 20.3 | scan pts 2812 | map pts 361351 | RAM 836 | cpu 4
[demo] trajectory: 2744 poses, 395.508m path length
[demo] APE (SE3 Umeyama, rmse) = 0.053981 m; RPE (1 m, all pairs, rmse) = 0.031268 m / 0.331021 deg
[demo] RESULT: PASS
```

keble-college-02:

```
[demo] host load at start: 10.40 10.93 11.54 6/1374 40
[demo] playback done in 301 s; host load at end: 10.44 11.97 11.90 6/1408 145
[demo] scan-rate poses: 2891, imu-rate odometry msgs: 29877
[demo] per-scan time (ms): mean 20.4 median 19.1 p95 36.5 max 53.5 | node mean 20.5 | scan pts 2451 | map pts 221401 | RAM 767 | cpu 4
[demo] trajectory: 2891 poses, 293.705m path length
[demo] APE (SE3 Umeyama, rmse) = 0.055370 m; RPE (1 m, all pairs, rmse) = 0.033496 m / 0.486641 deg
[demo] RESULT: PASS
```

Comparison with the paper (Table I, APE RMSE in m; DLIO column = tuned 0.25 m):

| Sequence | EllipseLIO (ours) | EllipseLIO (paper) | DLIO 0.25 (ours) | DLIO 0.25 (paper) | FAST-LIO2 0.5 / iG-LIO 0.5 (paper) |
|---|---|---|---|---|---|
| observatory-01 | 0.054 (first run 0.054) | 0.06 | 0.184 | 0.18 | 0.08 / 0.09 |
| keble-02 | 0.055 | 0.05 | 0.080 | 0.06 (0.08 at 0.1 m) | 0.05 / 0.07 |

RPE (1 m segments, all pairs, after re-expressing in the GT frame): EllipseLIO 0.031 / 0.033 m,
0.33 / 0.49 deg; DLIO observatory-01 0.131 m / 1.24 deg, keble-02 0.040 m / 1.50 deg.

Runtime: EllipseLIO's own `/analytics` timing (undistortion + IEKF update + map update) is
20-23 ms mean per scan (p95 ~35 ms, max ~57 ms) on 3 cores of a shared host (load 7-16 on 16
cores), against the paper's 35 ms on parkland-mound (os128 Newer College, a denser sensor) on an
i9-13905H; RAM ~0.8 GB (paper 2.4 GB on parkland-mound). Real time was kept (no scan backlog).
DLIO's console "Computation Time" was ~99 ms per scan, but with real-time playback it includes
waiting for the IMU messages that cover the scan (CPU use was ~0.7 core), so it is not comparable.

## How to reproduce

```sh
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/v4rl-ucy__ellipselio.git
cd v4rl-ucy__ellipselio
docker build --network=host -t osrr/v4rl-ucy__ellipselio:demo .

# data (public Hugging Face, no account): ~2.1 GB download per sequence, ~5.3 GB bag
docker/fetch_spires.sh <data> 2024-03-13-observatory-quarter-01
docker run --rm -u $(id -u):$(id -g) -v <data>:/data osrr/v4rl-ucy__ellipselio:demo bash -lc \
  'source /opt/ros/humble/setup.bash; python3 /ellipselio_ws/src/ellipselio/docker/spires_to_ros2bag.py \
   /data/observatory-quarter-01/lidar-clouds.zip /data/observatory-quarter-01/imu.csv /data/observatory-quarter-01/bag'

# EllipseLIO, headless, real time
docker run --rm --cpus=3 --shm-size=1g -e ROS_DOMAIN_ID=348 -e OMP_NUM_THREADS=3 \
  -e EST_TO_GT="0.0187 -0.0078 -0.0706 -0.0002 0.0018 -0.7110 0.7032" -v <data>:/data \
  osrr/v4rl-ucy__ellipselio:demo /ellipselio_ws/src/ellipselio/docker/run_demo.bash \
  /data/observatory-quarter-01/bag /ellipselio_ws/src/ellipselio/docker/config/qt64_spires_headless.yaml \
  /data/observatory-quarter-01/gt-tum.txt /data/out_obs01 1.0

# DLIO baseline on the same bag
docker build --network=host -t osrr/v4rl-ucy__ellipselio:dlio -f docker/baseline_dlio/Dockerfile .
docker run --rm --cpus=3 --shm-size=1g -e ROS_DOMAIN_ID=348 -e OMP_NUM_THREADS=3 \
  -e EST_TO_GT="0.0187 -0.0078 -0.0706 -0.0002 0.0018 -0.7110 0.7032" -v <data>:/data \
  osrr/v4rl-ucy__ellipselio:dlio /ellipselio_ws/src/ellipselio/docker/baseline_dlio/run_dlio.bash \
  /data/observatory-quarter-01/bag /data/observatory-quarter-01/gt-tum.txt /data/out_obs01_dlio 0.25 1.0
```

For keble-college-02 use `2024-03-12-keble-college-02` / `keble-college-02`. Outputs in
`<out>`: `traj_kf.tum` (per-scan IMU pose), `traj_kf_gtframe.tum`, `traj_imu.tum` (IMU-rate),
`analytics.csv`, `ape.txt`, `rpe.txt`, node logs.

## Limitations / notes

- 2 of the paper's 36 sequences (both Oxford Spires). Newer College needs a request form;
  Botanic Garden, GRACO and GEODE were not tried (time box, download sizes).
- The bags are built from the raw PCD scans and `imu.csv` instead of the official rosbags (which
  carry the same sensors plus cameras); per-point timestamps, ring and intensity are kept.
- The node is timer driven on `/clock`; results depend on CPU availability during real-time
  playback. Runs were on 3 CPUs on a shared host (load 7-16 on 16 cores); two runs on
  observatory-01 gave the same APE (0.054 m) with mean scan times of 23.0 and 20.2 ms.
- The bag must be read fast enough (~20 MB/s): on a busy HDD `ros2 bag play` starved and the node
  got no LiDAR; page cache or an SSD fixes it.
- GT frame vs IMU frame: APE is unaffected (SE(3) alignment), RPE needs `EST_TO_GT`; the value is
  the inverse of the config extrinsic, confirmed by a Kabsch fit of body-frame motion
  (residual 2 cm over 1.7 m segments).
- FAST-LIO2 / iG-LIO were not run: FAST-LIO2 has no Hesai point type and iG-LIO is ROS 1;
  DLIO (ROS 2 branch) was the easy paper baseline.
- GPU not used (CPU-only method).
