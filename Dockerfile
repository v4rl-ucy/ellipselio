# EllipseLIO (RA-L 2026) - adaptive LiDAR-inertial odometry with an ellipsoid map, ROS 2 Humble, headless.
#
# Build:   docker build --network=host -t osrr/v4rl-ucy__ellipselio:demo .
#
# Run the headless bag demo (plays a ROS 2 bag through the node, records /ellipselio_odom and
# /analytics, writes a TUM trajectory + per-scan timing, and evaluates ATE/RPE with evo when a
# ground-truth TUM file is given):
#   docker run --rm --network=host --cpus=3 -e ROS_DOMAIN_ID=348 -e OMP_NUM_THREADS=3 \
#       -v <data>:/data osrr/v4rl-ucy__ellipselio:demo \
#       /ellipselio_ws/src/ellipselio/docker/run_demo.bash \
#           <bag_dir> <config.yaml> <gt.tum|-> <out_dir> [rate]
#   e.g. run_demo.bash /data/ncd_quad_easy os128_ncd.yaml /data/gt_quad_easy.tum /data/out_quad 1.0
#
# Helpers inside the image:
#   python3 /ellipselio_ws/src/ellipselio/docker/convert_bag.py   (rosbags ROS1 -> ROS2 conversion, see docker/)
#   evo_ape / evo_rpe                                            (trajectory evaluation)
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}

ENV DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3-pip python3-colcon-common-extensions \
        ros-${ROS_DISTRO}-pcl-ros ros-${ROS_DISTRO}-pcl-conversions ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-image-transport ros-${ROS_DISTRO}-common-interfaces \
        ros-${ROS_DISTRO}-rclcpp-components ros-${ROS_DISTRO}-std-srvs \
        ros-${ROS_DISTRO}-rosbag2-storage-mcap ros-${ROS_DISTRO}-rosbag2-py \
        libeigen3-dev libpcl-dev libopencv-dev libboost-all-dev \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install "numpy<2" evo==1.31.1 rosbags==0.10.9

COPY . /ellipselio_ws/src/ellipselio
WORKDIR /ellipselio_ws
RUN . /opt/ros/${ROS_DISTRO}/setup.sh && MAKEFLAGS=-j3 colcon build --parallel-workers 1 \
        --packages-select ellipselio --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

ENV OMP_NUM_THREADS=3 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
RUN echo "source /ellipselio_ws/install/setup.bash" >> /root/.bashrc
CMD ["bash", "-lc", "source /ellipselio_ws/install/setup.bash && ros2 pkg executables ellipselio"]
