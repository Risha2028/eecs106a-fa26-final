# Set up a terminal for this project. Use with `source`, from anywhere:
#   source ~/finalproj1/scripts/ros_env.sh
# Sources ROS and our workspace, and works around colcon sometimes not adding
# makeup_robot to AMENT_PREFIX_PATH (its ament_prefix_path hook goes missing).
_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
[ -f /home/ff/ee106a/robot_workspaces/ur/install/setup.bash ] && \
  source /home/ff/ee106a/robot_workspaces/ur/install/setup.bash
if [ ! -f "$_repo/ros_ws/install/setup.bash" ]; then
  echo "No build yet: cd $_repo/ros_ws && colcon build"; return 1 2>/dev/null
fi
source "$_repo/ros_ws/install/setup.bash"
case ":$AMENT_PREFIX_PATH:" in
  *":$_repo/ros_ws/install/makeup_robot:"*) ;;
  *) export AMENT_PREFIX_PATH="$_repo/ros_ws/install/makeup_robot:$AMENT_PREFIX_PATH" ;;
esac
if ros2 pkg prefix makeup_robot >/dev/null 2>&1; then
  echo "Ready: makeup_robot found ($(git -C "$_repo" rev-parse --abbrev-ref HEAD))"
else
  echo "makeup_robot still not found: run ./scripts/send_logs.sh and tell Claude"
fi
unset _repo
