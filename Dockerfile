# tuw_multi_robot (MRRP, IROS 2019) -- ROS 1 Noetic, headless router benchmark.
#
# Build:   docker build --progress=plain -t osrr/tuw-robotics__tuw_multi_robot:demo .
#
# Run the headless benchmark (default command, no stage/RViz). For each map it starts
# map_server + voronoi graph generator + multi robot router, sends identical
# problems to the router for several variants (switched with dynamic_reconfigure)
# and records success + planning time from /planner_status:
#   warehouse / warehouse_hard (router cfg/maps, thesis environments one/two):
#       random start/goal pairs, 4..24 robots
#   warehouse200 (demo map): bundled goal sets goals_NNN_robots_KKK.txt, starts from stage.world
# Variants: full MRRP (avoidance resolver + priority + speed rescheduling) and the
# prioritized-planning baselines with those features switched off.
#
#   docker run --rm --cpus=3 --name osrr_tuwmrr -e ROS_DOMAIN_ID=276 \
#       osrr/tuw-robotics__tuw_multi_robot:demo
#
# Options (environment variables):
#   SUITES="warehouse warehouse_hard warehouse200"  maps to run (default all three)
#   ROBOTS="4 8 14 18 24"  robot counts on warehouse/warehouse_hard (random problems)
#   TRIALS=30           random problems per robot count (warehouse, warehouse_hard)
#   W200_ROBOTS="10 20 30 40 50 60 80 100", W200_TRIALS=5  bundled goal sets on warehouse200 (max 100 per count)
#   VARIANTS="pp_none,pp_bt,srrp,pp_pr,full"  (also nosr; W200_VARIANTS for warehouse200), see docker/benchmark.py
#   TIME_LIMIT=10       router_time_limit_s
#   ROS_MASTER_PORT     default 11300+ROS_DOMAIN_ID
#   Results CSV: /results/results.csv (mount -v $PWD/out:/results to keep it).
#
# Interactive / original demo (needs X11 + stage, not installed here):
#   roslaunch tuw_multi_robot_demo demo.launch room:=warehouse200 nr_of_robots:=50

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        git build-essential libdxflib-dev libeigen3-dev python3-catkin-tools \
        ros-noetic-map-server ros-noetic-cv-bridge ros-noetic-tf ros-noetic-dynamic-reconfigure \
        ros-noetic-nav-msgs ros-noetic-geometry-msgs ros-noetic-rospy ros-noetic-nodelet \
        ros-noetic-message-generation ros-noetic-message-runtime \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws/src
# Dependencies (noetic branches, pinned)
RUN git clone --branch noetic https://github.com/tuw-robotics/tuw_geometry.git \
    && git -C tuw_geometry checkout b3d1c25d75c42a74d4d1c025eafab981dec4086f \
    && git clone --branch noetic https://github.com/tuw-robotics/tuw_msgs.git \
    && git -C tuw_msgs checkout 2f2f96bc185b0f3ad3ec7b32189b9ed9358421c7

COPY . /catkin_ws/src/tuw_multi_robot
# rviz plugin needs Qt/rviz (GUI only) -> skipped in this headless image
RUN touch /catkin_ws/src/tuw_multi_robot/tuw_multi_robot_rviz/CATKIN_IGNORE \
    && apt-get update \
    && rosdep update --rosdistro noetic \
    && rosdep install --from-paths /catkin_ws/src --ignore-src -r -y --rosdistro noetic \
         --skip-keys "stage_ros rviz rqt_gui rqt_gui_cpp" \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
RUN source /opt/ros/noetic/setup.bash \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -p1 -j3 --no-status

RUN mkdir -p /results && chmod +x /catkin_ws/src/tuw_multi_robot/docker/*.sh
ENTRYPOINT ["/catkin_ws/src/tuw_multi_robot/docker/entrypoint.sh"]
CMD ["/catkin_ws/src/tuw_multi_robot/docker/run_benchmark.sh"]
