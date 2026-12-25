# ros_env.sh: load ROS 2 and your workspace. Use it with "source", never with "./".
#
#   source ros_env.sh [workspace]      # default workspace: $ROS_WS, then ~/ros2_ws
#
# --8<-- [start:env]
_ros_source() {
  # setup.bash reads variables that may not exist, so "set -u" must be off while it runs
  local had_u=0
  case $- in *u*) had_u=1; set +u ;; esac
  # shellcheck disable=SC1090
  source "$1"
  local status=$?
  [ "$had_u" = 1 ] && set -u
  return "$status"
}

ros_env() {
  local distro_setup="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
  local ws="${1:-${ROS_WS:-$HOME/ros2_ws}}"

  if [ ! -f "$distro_setup" ]; then
    echo "ros_env: $distro_setup not found: ROS 2 is not installed here" >&2
    return 1
  fi
  _ros_source "$distro_setup" || return                 # 1. underlay

  if [ -f "$ws/install/local_setup.bash" ]; then
    _ros_source "$ws/install/local_setup.bash" || return # 2. overlay
  else
    echo "ros_env: no $ws/install yet: only /opt/ros is loaded (run colcon build)" >&2
  fi

  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-14}"            # same as ROS_DOMAIN_ID in robot_config.h
  export ROS_WS="$ws"
}
# --8<-- [end:env]

ros_env "$@"
