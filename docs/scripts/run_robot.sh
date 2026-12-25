#!/usr/bin/env bash
# run_robot.sh: start several ROS 2 programs, stop all of them when one dies or on Ctrl+C.
#
#   ./run_robot.sh                          # the list in COMMANDS below
#   ./run_robot.sh "sleep 100" "sleep 200"  # your own list, one command per argument
#
# --8<-- [start:strict]
set -Eeuo pipefail
trap 'echo "error at line $LINENO: $BASH_COMMAND" >&2' ERR
# --8<-- [end:strict]

HERE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
LOG_DIR="${LOG_DIR:-$HOME/robot_logs/$(date +%Y%m%d_%H%M%S)}"

COMMANDS=(
  "ros2 launch amr_bringup bringup.launch.py agent:=none rviz:=false"
  "python3 $HERE/fake_esp32_base.py"
)
if [ "$#" -gt 0 ]; then
  COMMANDS=("$@")
else
  # shellcheck source=/dev/null
  source "$HERE/ros_env.sh"
fi

# --8<-- [start:lock]
exec 9>"${LOCK_FILE:-/tmp/run_robot.lock}"
if ! flock -n 9; then
  echo "run_robot is already running: stop it first" >&2
  exit 1
fi
# --8<-- [end:lock]

# --8<-- [start:stop]
groups=()

alive() { kill -0 -- "-$1" 2>/dev/null; }                 # is anything left in group $1?

stop_all() {
  local signal group
  trap '' INT TERM                                        # do not get interrupted while cleaning
  for signal in INT TERM KILL; do
    for group in "${groups[@]}"; do
      if alive "$group"; then kill "-$signal" -- "-$group" 2>/dev/null || true; fi
    done
    for _ in $(seq 50); do                                # up to 5 s before the next, harder signal
      local left=0
      for group in "${groups[@]}"; do if alive "$group"; then left=1; fi; done
      if [ "$left" = 0 ]; then return 0; fi
      sleep 0.1
    done
  done
}
trap stop_all EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# --8<-- [end:stop]

# --8<-- [start:start]
mkdir -p "$LOG_DIR"
for i in "${!COMMANDS[@]}"; do
  # setsid: each command gets its own process group, so one kill reaches its children too
  setsid env --default-signal=INT,QUIT bash -c "exec ${COMMANDS[$i]}" >"$LOG_DIR/$i.log" 2>&1 9>&- &
  groups+=("$!")
  echo "started [$!] ${COMMANDS[$i]}"
done
echo "logs: $LOG_DIR"

status=0
wait -n || status=$?                                      # returns when the FIRST command ends
echo "one command ended with status $status: stopping the others" >&2
exit "$status"
# --8<-- [end:start]
