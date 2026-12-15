#### Headless, CPU-only replication image for "Task-driven SLAM Benchmarking for Robot Navigation"
#### (IROS 2025): ROS 1 Noetic + Gazebo 11 (Ubuntu 20.04, as tested upstream).
####
#### Workspace: this package + the Turtlebot2 simulation stack from turtlebot2.rosinstall (kobuki,
#### kobuki_desktop, turtlebot, yujin_ocs, turtlebot_msgs), the AWS small-house world from
#### closedloop_nav_slam.rosinstall, and the ivalab fork of slam_toolbox (2D-laser SLAM used in
#### the paper; provides launch/closedloop_nav_slam/nav_slam_test.launch). All pinned to commits.
#### (The hospital world is only cloned because gazebo_turtlebot.launch resolves its $(find) default.)
#### move_base + teb_local_planner, gmapping and map_server come from the ROS apt repository.
#### Builds with catkin -j3 (MAKEFLAGS=-j3).
####
#### Build (from the repository root):
####   docker build --progress=plain -t osrr/ivalab__task_driven_slam_benchmarking:demo .
####
#### Run (default demo: gzserver with the AWS small-house world, scripts/nodes/onekey.py drives the
#### Turtlebot2 with slam_toolbox + move_base/TEB around configs/path/aws_small_house/path0.txt
#### (12 waypoints) for DEMO_LOOPS loops; then the repository's cl_sim evaluation prints per-waypoint
#### accuracy / precision across loops and "[demo] RESULT: PASS|FAIL"; ~12 min on 3 CPU cores):
####   docker run --rm --name osrr_tdslam --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
####     -e ROS_DOMAIN_ID=8 osrr/ivalab__task_driven_slam_benchmarking:demo
#### Options: -e DEMO_LOOPS=3 -e DEMO_SLAM=slam_toolbox|gmapping -e DEMO_TIMEOUT=3600
####          -e DEMO_MIN_COMPLETENESS=0.8 -e DEMO_OUTPUT_DIR=/output (with -v <dir>:/output)
#### The ROS master listens on 11311+ROS_DOMAIN_ID inside the container. No GPU is needed.
FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
      git python3-catkin-tools python3-pip python-is-python3 \
      ros-noetic-navigation ros-noetic-teb-local-planner ros-noetic-gmapping \
      ros-noetic-kobuki-msgs ros-noetic-kobuki-core ros-noetic-kobuki-dock-drive \
      ros-noetic-ecl-exceptions ros-noetic-ecl-threads ros-noetic-ecl-geometry ros-noetic-ecl-streams \
      ros-noetic-ecl-sigslots ros-noetic-ecl-time ros-noetic-ecl-linear-algebra \
      ros-noetic-sparse-bundle-adjustment ros-noetic-cmake-modules ros-noetic-topic-tools \
      libceres-dev libsuitesparse-dev liblapack-dev libtbb-dev qtbase5-dev nlohmann-json3-dev \
    && rm -rf /var/lib/apt/lists/*

# Evaluation dependencies (scripts/evaluation/closedloop_nav_slam): evo, scipy, matplotlib.
# rosbags pinned: evo 1.25 imports rosbags.serde.serdes, which is missing in recent rosbags (e.g. 0.9.23).
RUN pip3 install --no-cache-dir "evo==1.25.2" "rosbags==0.9.19" "scipy==1.10.1" "matplotlib==3.7.5" "numpy==1.24.4" pyyaml

WORKDIR /ws/src
RUN set -e; \
    clone() { git clone -q "https://github.com/$1.git" "$3" && git -C "$3" checkout -q "$2"; }; \
    clone yujinrobot/kobuki 4f7f1beea87a kobuki_ros/kobuki; \
    clone ivaros/kobuki_desktop 0611388c155e kobuki_ros/kobuki_desktop; \
    clone ivaros/turtlebot e957a7f573d0 turtlebot2/turtlebot; \
    clone turtlebot/turtlebot_msgs 834c448fb313 turtlebot2/turtlebot_msgs; \
    clone ivaros/yujin_ocs cd0b2fa50105 yocs/yujin_ocs; \
    clone aws-robotics/aws-robomaker-small-house-world dd44be6205b2 aws-robomaker-small-house-world; \
    clone aws-robotics/aws-robomaker-hospital-world 39969a9 aws-robomaker-hospital-world; \
    clone ivalab/slam_toolbox 699966a80533 slam_toolbox; \
    touch slam_toolbox/slam_toolbox_rviz/CATKIN_IGNORE; \
    find . -name .git -type d -prune -exec rm -rf {} +

COPY . /ws/src/closedloop_nav_slam

WORKDIR /ws
ENV MAKEFLAGS=-j3
RUN source /opt/ros/noetic/setup.bash \
    && catkin init \
    && catkin config --extend /opt/ros/noetic --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build -j3 -p1 --no-status --summarize \
         closedloop_nav_slam slam_toolbox kobuki_gazebo_plugins kobuki_description kobuki_bumper2pc \
         turtlebot_description turtlebot_bringup yocs_cmd_vel_mux yocs_velocity_smoother \
         aws_robomaker_small_house_world aws_robomaker_hospital_world

RUN useradd -m -u 1000 demo \
    && chown -R demo:demo /ws/src/closedloop_nav_slam/configs
USER demo
WORKDIR /home/demo
CMD ["/ws/src/closedloop_nav_slam/docker/demo/run_demo.bash"]
