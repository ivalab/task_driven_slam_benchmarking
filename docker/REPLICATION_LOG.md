---
venue: IROS
year: 2025
repo: ivalab__task_driven_slam_benchmarking
url: https://github.com/ivalab/task_driven_slam_benchmarking
commit: d5ccab7
paper: Task-driven SLAM Benchmarking for Robot Navigation
languages: Python, C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.bash, docker/demo/evaluate.py, docker/demo/dummy_cameras.py, docker/urdf/kobuki_hexagons_mpu_6000_laser_only.urdf.xacro
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: "bundled maps/paths + cloned AWS small-house world (Gazebo, simulated)"
demo: "headless Gazebo closed-loop benchmark: onekey.py drives a Turtlebot2 with slam_toolbox (ivalab fork) + move_base/TEB around the 12-waypoint aws_small_house path0 for 3 loops; the repo's cl_sim evaluation computes per-waypoint accuracy/precision across loops"
run_command: docker build --progress=plain -t osrr/ivalab__task_driven_slam_benchmarking:demo . && docker run --rm --name osrr_tdslam --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=8 osrr/ivalab__task_driven_slam_benchmarking:demo
result: partial
result_detail: "slam_toolbox, AWS small house, 3 loops x 12 waypoints: 36/36 reached (completeness 1.00), SLAM APE rmse 0.8-1.2 cm, mean accuracy 11.8 cm / 6.8 deg, mean precision 1.2 cm / 1.5 deg; [demo] RESULT: PASS in 12 min wall; other SLAM methods (visual, 3D LiDAR), other worlds and real-world experiments not run"
fixes: slam_toolbox fork needs nlohmann-json3-dev; gazebo_turtlebot.launch resolves $(find aws_robomaker_hospital_world) in its default even when world_file is overridden -> clone and build the hospital world; camera-less URDF variant passed via urdf_file (gzserver headless without GPU); waypoints_navigator saves camera snapshots unconditionally -> dummy image publisher; evo 1.25.2 needs rosbags==0.9.19 (rosbags.serde.serdes); demo config.yaml/loops written into the container copy of the package
image_size: 5.7 GB
build_minutes: 10
work_minutes: 110
date: "2026-12-16"
---

## Summary

The repository is the ROS 1 Noetic package `closedloop_nav_slam`: a closed-loop benchmark in which a Turtlebot2
repeatedly drives a waypoint sequence with move_base + TEB while a SLAM method provides localization; SLAM
quality is judged by the **precision** (spread of the true robot poses at each waypoint across visits) and
accuracy of the reached waypoints, using Gazebo ground truth. I built a headless, CPU-only Docker image (Turtlebot2
sim stack, AWS worlds, ivalab slam_toolbox fork) and ran the repository's own orchestrator (`onekey.py`) and
evaluation code (`cl_sim`) end to end with slam_toolbox in the AWS small-house world: 3 loops, all 36 waypoint
visits reached, precision 1.2 cm / 1.5 deg. Only one SLAM method and one world were run, so the paper's
multi-method comparison is not reproduced (`partial`).

## Repository

- `scripts/nodes/onekey.py` (orchestrator), `waypoints_navigator.py` (goals, logging),
  `ground_truth_odometry_publisher.py`; `scripts/closedloop_nav_slam/utils/{slam_module,node_module}.py`
  (SLAM / move_base launch commands); `launch/` (Gazebo, nav, SLAM, real-world); `configs/` (params, maps,
  paths, URDFs, worlds); `scripts/evaluation/closedloop_nav_slam/` (cl_sim / cl_real / ol_real evaluation).
- No Dockerfile upstream. Dependencies via `turtlebot2.rosinstall` and `closedloop_nav_slam.rosinstall`, plus
  external SLAM forks (slam_toolbox, hector_slam, ORB_SLAM3, GF-ORB-SLAM2, DSOL, FAST-LIO2, LIO-SAM...).
- The included test `tests/closedloop_nav_slam/test_onekey.py` imports a module path that no longer exists
  (`closedloop_nav_slam.ros.onekey`) and was not used.

## Steps

1. Read README, onekey/navigator/slam modules, launch files and cl_sim evaluation. Chose slam_toolbox (the
   paper's 2D-LiDAR method; the ivalab fork `noetic-devel-roboslam` provides `launch/closedloop_nav_slam/nav_slam_test.launch`
   that `slam_module.py` calls) and the AWS small-house world (small, has a path and a cl_sim env yaml).
2. Dockerfile on `osrf/ros:noetic-desktop-full` (apt via snapshots.ros.org works): apt navigation, TEB, gmapping,
   kobuki/ecl, ceres etc.; clone kobuki, kobuki_desktop, turtlebot, turtlebot_msgs, yujin_ocs (from
   turtlebot2.rosinstall), AWS small-house + hospital worlds, slam_toolbox fork, all pinned; `catkin build -j3`
   (MAKEFLAGS=-j3) of only the needed packages; containers run with `--cpus=3`.
   - `E: Unable to locate package ros-noetic-yocs-controllers / ar-track-alvar-msgs` -> dropped (built from source).
   - slam_toolbox: `fatal error: nlohmann/json.hpp: No such file or directory` -> `nlohmann-json3-dev`.
3. First run: `Resource not found: ... $(find aws_robomaker_hospital_world)` - roslaunch evaluates the default of
   `world_file` even when overridden -> clone and build the hospital world (143 MB).
4. `no such command [['/opt/ros/noetic/share/xacro/xacro', ...]]` with my `urdf_file` override -> use `xacro <file>`.
   The URDF variant (docker/urdf) drops the fisheye stereo cameras (not needed for 2D-laser SLAM, and camera
   sensors need rendering in a GPU-less gzserver).
5. `waypoints_navigator.py` saves front/up camera snapshots at every waypoint (real-robot cameras); without images
   it would crash on `None` -> `docker/demo/dummy_cameras.py` publishes 8x8 placeholder frames.
6. 2-loop test: navigation ran at real-time factor ~1 (496 s wall), 24/24 waypoints, files saved. Evaluation failed:
   `ModuleNotFoundError: No module named 'rosbags.serde.serdes'` (evo 1.25.2 with rosbags 0.9.23) -> pinned
   `rosbags==0.9.19` (tested). Evaluation then: precision 1.4 cm / 1.0 deg, PASS.
7. Final default run (3 loops) from the rebuilt image, below.

## Result

```
[demo] env=aws_small_house slam=slam_toolbox loops=3 output=/output master=http://localhost:11319
[demo] /scan is publishing
[demo] running onekey.py (timeout 3600s) ...
[eval] env=aws_small_house method=slam_toolbox path=path0 waypoints=12 rounds(loops)=3
[eval]   round 0: reached 12/12 waypoints, SLAM APE rmse 0.011 m, traj 46.7 m
[eval]   round 1: reached 12/12 waypoints, SLAM APE rmse 0.012 m, traj 45.1 m
[eval]   round 2: reached 12/12 waypoints, SLAM APE rmse 0.008 m, traj 45.0 m
[eval]   wpt  visits  accuracy_xy[cm]  accuracy_theta[deg]  precision_xy[cm]  precision_theta[deg]
[eval]     0       3             12.4                  8.6               1.0                   2.8
[eval]     1       3             14.6                 11.0               0.6                   0.7
[eval]     2       3              8.0                  5.9               1.4                   2.1
...
[eval]    11       3              9.3                  7.3               0.7                   1.0
[eval] SUMMARY completeness 1.00  mean accuracy 11.8 cm / 6.8 deg  mean precision 1.2 cm / 1.5 deg
[eval] PASS (min completeness 0.8)
[demo] RESULT: PASS
EXIT 0 wall 729s
```

Accuracy (~12 cm) is bounded by the navigation goal tolerance (`goal_reached_thresh` 0.2 m); precision (repeatability)
is what the paper uses to rank SLAM methods, and the ~1 cm value for slam_toolbox in simulation is in line with the
paper's finding that 2D-LiDAR slam_toolbox is among the most precise methods in simulation (only qualitative
comparison; the paper's per-world numbers come from more loops/worlds).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ivalab__task_driven_slam_benchmarking.git
cd ivalab__task_driven_slam_benchmarking
docker build --progress=plain -t osrr/ivalab__task_driven_slam_benchmarking:demo .
docker run --rm --name osrr_tdslam --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=8 \
  -v <out>:/output -e DEMO_OUTPUT_DIR=/output osrr/ivalab__task_driven_slam_benchmarking:demo
# options: -e DEMO_LOOPS=6 (paper's slam_toolbox.yaml default), -e DEMO_SLAM=gmapping, -e DEMO_TIMEOUT=3600
```
`<out>` must be writable by uid 1000 (the container user). Outputs: `runs/gazebo/aws_small_house/<slam>/path0/trial0/`
(act/est poses, visited waypoints), `evaluation.txt`, gazebo/onekey logs.

## Limitations / notes

- Only slam_toolbox in the AWS small-house world, 1 trial x 3 loops; the paper compares many SLAM methods
  (GF-GG, ORB_SLAM3, DSOL, SVO, MSCKF, FAST-LIO2, LIO-SAM, hector...) in several worlds and on a real robot
  (overhead AprilTag cameras); those external SLAM builds, the stereo/VLP-16 sensor simulation and the real-world
  setup were not attempted. `DEMO_SLAM=gmapping` is wired but was not run.
- Stereo cameras were removed from the simulated robot (CPU-only gzserver); visual SLAM methods would need them
  and GPU/Xvfb rendering.
- The demo writes its `config.yaml` and the `loops` value of `configs/params/slam/<method>.yaml` into the
  container's copy of the package (upstream `config.yaml` points to the authors' real-world setup and a home path).
- `launch/slam/amcl.launch` points to an absolute map path on the authors' machine.
- CPU only; the GPU was not used. Real-time factor ~1 on 3 cores.

## Reviewer note (main session, 2026-12-16)
Partial confirmed. The repo's own closed-loop pipeline ran end to end (onekey.py orchestrator, waypoints_navigator, cl_sim evaluation), but with only slam_toolbox, in one simulated world, with 3 loops instead of 6. The paper's multi-method comparison (visual and 3D LiDAR SLAM), its other worlds and its real-robot experiments were not run. Gazebo ran headless with the cameras removed and placeholder camera frames, so the visual-SLAM part of the benchmark cannot run in this setup.
