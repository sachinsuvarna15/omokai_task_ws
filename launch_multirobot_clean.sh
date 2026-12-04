#!/usr/bin/env bash
set -eo pipefail
WS="${HOME}/omokai_ws"
exec env \
  -u AMENT_PREFIX_PATH \
  -u CMAKE_PREFIX_PATH \
  -u COLCON_PREFIX_PATH \
  -u PYTHONPATH \
  -u GZ_SIM_SYSTEM_PLUGIN_PATH \
  -u IGN_GAZEBO_SYSTEM_PLUGIN_PATH \
  HOME="${HOME}" \
  WS="${WS}" \
  bash --noprofile --norc -c '
    set -eo pipefail
    set +u
    source /opt/ros/jazzy/setup.bash
    source "${WS}/install/setup.bash"
    set -u
    echo "[CLEAN PREFIX] omokai_robot_sim=$(ros2 pkg prefix omokai_robot_sim)"
    echo "[CLEAN PREFIX] omokai_navigation=$(ros2 pkg prefix omokai_navigation)"
    ros2 launch omokai_robot_sim multirobot_bookstore_nav2.launch.py \
      2>&1 | tee "${HOME}/bootstrap_tf_cache_fixed_test.log"
    exit ${PIPESTATUS[0]}
  '
