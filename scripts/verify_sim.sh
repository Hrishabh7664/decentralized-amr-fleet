#!/usr/bin/env bash
set -euo pipefail

ROS_DISTRO="${ROS_DISTRO:-humble}"
WORKSPACE="${WORKSPACE:-/root/ros2_ws}"
TIMEOUT_SEC="${VERIFY_TIMEOUT_SEC:-120}"
REQUIRED_MODELS=("robot_1" "robot_2" "robot_3")
REQUIRED_TOPICS=(
  "/fleet/robot_1/state"
  "/fleet/robot_2/state"
  "/fleet/robot_3/state"
  "/fleet/active_robots"
)

# Temporarily disable nounset while sourcing ROS setup scripts
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${WORKSPACE}/install/setup.bash" ]]; then
  source "${WORKSPACE}/install/setup.bash"
fi
set -u

if [[ -f "${WORKSPACE}/config/cyclonedds.xml" ]]; then
  export CYCLONEDDS_URI="file://${WORKSPACE}/config/cyclonedds.xml"
fi

deadline=$(( $(date +%s) + TIMEOUT_SEC ))

# 1. Wait for /spawn_entity service
echo "[verify_sim] Waiting for /spawn_entity service (timeout: ${TIMEOUT_SEC}s)..."
spawn_ok=false
while [[ $(date +%s) -lt $deadline ]]; do
  if ros2 service list 2>/dev/null | grep -qx "/spawn_entity"; then
    spawn_ok=true
    break
  fi
  sleep 2
done
if [[ "$spawn_ok" != "true" ]]; then
  echo "FAIL: /spawn_entity service did not appear within ${TIMEOUT_SEC}s"
  exit 1
fi
echo "[verify_sim] /spawn_entity service is available."

# 2. Poll /get_model_list until robot_1, robot_2, robot_3 are all present
echo "[verify_sim] Polling /get_model_list for ${REQUIRED_MODELS[*]}..."
models_ok=false
missing_models=()
while [[ $(date +%s) -lt $deadline ]]; do
  model_out="$(ros2 service call /get_model_list gazebo_msgs/srv/GetModelList 2>/dev/null || true)"
  missing_models=()
  for m in "${REQUIRED_MODELS[@]}"; do
    if ! grep -q "'${m}'" <<< "$model_out"; then
      missing_models+=("$m")
    fi
  done
  if [[ ${#missing_models[@]} -eq 0 ]]; then
    models_ok=true
    break
  fi
  sleep 2
done
if [[ "$models_ok" != "true" ]]; then
  echo "FAIL: Missing Gazebo models in /get_model_list: ${missing_models[*]}"
  exit 1
fi
echo "[verify_sim] All required robot models present in Gazebo: ${REQUIRED_MODELS[*]}"

# 3. Confirm /fleet/robot_N/state and /fleet/active_robots topics exist
echo "[verify_sim] Checking fleet topics..."
topics_ok=false
missing_topics=()
while [[ $(date +%s) -lt $deadline ]]; do
  topic_list="$(ros2 topic list 2>/dev/null || true)"
  missing_topics=()
  for t in "${REQUIRED_TOPICS[@]}"; do
    if ! grep -qx "$t" <<< "$topic_list"; then
      missing_topics+=("$t")
    fi
  done
  if [[ ${#missing_topics[@]} -eq 0 ]]; then
    topics_ok=true
    break
  fi
  sleep 2
done
if [[ "$topics_ok" != "true" ]]; then
  echo "FAIL: Missing ROS 2 topics: ${missing_topics[*]}"
  exit 1
fi

echo "PASS: /spawn_entity available, models (${REQUIRED_MODELS[*]}) spawned, and fleet topics (${REQUIRED_TOPICS[*]}) active."
exit 0
