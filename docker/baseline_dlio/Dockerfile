# Baseline for comparison: DLIO (Chen et al., ICRA 2023), ROS 2 branch, layered on the EllipseLIO image
# (same ROS 2 Humble, evo, recorder and bag tools). DLIO is one of the paper's baselines (Table I).
#
# Build (after the main image):
#   docker build --network=host -t osrr/v4rl-ucy__ellipselio:dlio -f docker/baseline_dlio/Dockerfile .
# Run on the same bag as the EllipseLIO demo:
#   docker run --rm --cpus=3 --shm-size=1g -e ROS_DOMAIN_ID=348 -e OMP_NUM_THREADS=3 -v <data>:/data \
#       osrr/v4rl-ucy__ellipselio:dlio /ellipselio_ws/src/ellipselio/docker/baseline_dlio/run_dlio.bash \
#           <bag_dir> <gt.tum|-> <out_dir> [voxel_res=0.25] [rate=1.0]
FROM osrr/v4rl-ucy__ellipselio:demo
RUN mkdir -p /dlio_ws/src && cd /dlio_ws/src \
    && git clone -b feature/ros2 https://github.com/vectr-ucla/direct_lidar_inertial_odometry.git dlio \
    && cd dlio && git checkout c8acc37 \
    && cd /dlio_ws && . /opt/ros/humble/setup.sh \
    && MAKEFLAGS=-j3 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log
COPY docker /ellipselio_ws/src/ellipselio/docker
