#!/usr/bin/env bash
# Activate the staged ArctosInterface hardware plugin and spawn MoveIt 2 controllers.
set -euo pipefail

controllers_yaml="$(ros2 pkg prefix --share arctos_bringup)/config/ros2_controllers.yaml"

# Transition arctos_interface from unconfigured -> inactive -> active
ros2 control set_hardware_component_state arctos_interface inactive
ros2 control set_hardware_component_state arctos_interface active

# Spawn joint state feedback and the FollowJointTrajectory controller used by MoveIt 2
ros2 run controller_manager spawner \
  joint_state_broadcaster \
  arctos_controller \
  --controller-manager /controller_manager \
  --controller-manager-timeout 30 \
  --param-file "${controllers_yaml}"
