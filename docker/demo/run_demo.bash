#!/bin/bash
# Headless closed-loop SLAM benchmarking demo (see the Dockerfile header for usage).
#
# 1. roscore + gzserver with the AWS small-house world and a laser-equipped Turtlebot2
#    (launch/gazebo/gazebo_turtlebot.launch, camera-less URDF from docker/urdf/).
# 2. scripts/nodes/onekey.py runs one trial: waypoints_navigator + SLAM (default slam_toolbox,
#    ivalab fork) + move_base/TEB, driving DEMO_LOOPS loops over configs/path/<env>/path0.txt.
# 3. docker/demo/evaluate.py runs the repository's cl_sim evaluation (accuracy / precision per
#    waypoint across loops) and prints "[demo] RESULT: PASS|FAIL".
set -u

ENV_NAME="${DEMO_ENV:-aws_small_house}"
SLAM="${DEMO_SLAM:-slam_toolbox}"
LOOPS="${DEMO_LOOPS:-3}"
TIMEOUT="${DEMO_TIMEOUT:-3600}"
MIN_COMPLETENESS="${DEMO_MIN_COMPLETENESS:-0.8}"
OUT_DIR="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
mkdir -p "${OUT_DIR}"

# shellcheck disable=SC1091
source /ws/devel/setup.bash
PKG="$(rospack find closedloop_nav_slam)"
DOMAIN="${ROS_DOMAIN_ID:-0}"
export ROS_MASTER_URI="http://localhost:$((11311 + DOMAIN))"
export GAZEBO_MASTER_URI="http://localhost:$((11345 + DOMAIN))"

case "${ENV_NAME}" in
  aws_small_house)     WORLD="$(rospack find aws_robomaker_small_house_world)/worlds/small_house.world"; POSE=(0 0 0 0) ;;
  *) echo "[demo] unsupported DEMO_ENV=${ENV_NAME}"; exit 2 ;;
esac
MAP="${PKG}/configs/map/aws/${ENV_NAME}.yaml"

echo "[demo] env=${ENV_NAME} slam=${SLAM} loops=${LOOPS} output=${OUT_DIR} master=${ROS_MASTER_URI}"

# Demo configuration (written into the container's copy of the package; the repository is unchanged).
cat > "${PKG}/configs/params/config.yaml" <<YAML
result_dir: ${OUT_DIR}/runs/
test_type: "gazebo"
gt_odom_topic: "/ground_truth/odom"
robot_odom_topic: "/odom"
et_odom_topic: "/visual/odom"
gt_pose_topic: "/slam/pose"
et_pose_topic: "/visual/pose"
save_results: true
env_name: "${ENV_NAME}"
robot_init_pose: [${POSE[0]}, ${POSE[1]}, ${POSE[2]}, ${POSE[3]}]
path_files: ["path0"]
trials: 1
goal_reached_orient_thresh: 0.25
goal_reached_thresh: 0.2
nav_name: "teb"
move_base_prefix: "/move_base/TebLocalPlannerROS"
slam_methods: ["${SLAM}"]
enable_gt_slam_method: false
enable_wheel_odometry: false
save_map: false
YAML
sed -i "s/^loops:.*/loops: ${LOOPS}/" "${PKG}/configs/params/slam/${SLAM}.yaml"

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
  pkill -KILL -f gzserver 2>/dev/null
  pkill -KILL -f roslaunch 2>/dev/null
}
trap cleanup EXIT

roscore -p $((11311 + DOMAIN)) > "${OUT_DIR}/roscore.log" 2>&1 &
PIDS+=($!)
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 1; done

roslaunch closedloop_nav_slam gazebo_turtlebot.launch \
  world_file:="${WORLD}" map_file:="${MAP}" \
  start_x:="${POSE[0]}" start_y:="${POSE[1]}" start_z:="${POSE[2]}" start_yaw:="${POSE[3]}" \
  urdf_file:="xacro /ws/src/closedloop_nav_slam/docker/urdf/kobuki_hexagons_mpu_6000_laser_only.urdf.xacro" \
  verbose:=false > "${OUT_DIR}/gazebo.log" 2>&1 &
GZ_PID=$!
PIDS+=("${GZ_PID}")

echo "[demo] waiting for gzserver and /ground_truth/odom ..."
for _ in $(seq 300); do
  kill -0 "${GZ_PID}" 2>/dev/null || break
  timeout 5 rostopic echo -n 1 /ground_truth/odom/header > /dev/null 2>&1 && break
done
if ! timeout 10 rostopic echo -n 1 /ground_truth/odom/header > /dev/null 2>&1; then
  echo "[demo] gazebo did not come up; tail of gazebo.log:"; tail -30 "${OUT_DIR}/gazebo.log"
  echo "[demo] RESULT: FAIL"; exit 1
fi
timeout 60 rostopic echo -n 1 /scan/header > /dev/null 2>&1 && echo "[demo] /scan is publishing"

python3 /ws/src/closedloop_nav_slam/docker/demo/dummy_cameras.py > "${OUT_DIR}/dummy_cameras.log" 2>&1 &
PIDS+=($!)

echo "[demo] running onekey.py (timeout ${TIMEOUT}s) ..."
START=$(date +%s)
(cd "${PKG}/scripts/nodes" && timeout -s INT "${TIMEOUT}" python3 onekey.py) > "${OUT_DIR}/onekey.log" 2>&1
RC=$?
echo "[demo] onekey.py exited with ${RC} after $(( $(date +%s) - START )) s (wall)"
grep -E "Loop:|Sequencing finished|Failed to reach|Bumper|Task Completion|Saved|Done Trial" "${OUT_DIR}/onekey.log" | sed 's/^/[onekey] /' | head -60

TRIAL_DIR="${OUT_DIR}/runs/gazebo/${ENV_NAME}/${SLAM}/path0/trial0"
ls -l "${TRIAL_DIR}" 2>/dev/null | sed 's/^/[demo] /'

# cl_sim expects <data_dir>/<mode>/<env>/<method>/<path>/trial0.
ln -sfn "${OUT_DIR}/runs/gazebo" "${OUT_DIR}/localization"
python3 /ws/src/closedloop_nav_slam/docker/demo/evaluate.py "${OUT_DIR}" "${ENV_NAME}" "${SLAM}" "${LOOPS}" "${MIN_COMPLETENESS}" 2>&1 | tee "${OUT_DIR}/evaluation.txt"
if [ "${PIPESTATUS[0]}" -eq 0 ]; then
  echo "[demo] RESULT: PASS"; exit 0
fi
echo "[demo] RESULT: FAIL"; exit 1
