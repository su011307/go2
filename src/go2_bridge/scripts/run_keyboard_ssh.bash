#!/usr/bin/env bash
# Run from the local PC. All ROS keyboard processing runs on Jetson.
set -eo pipefail
if [[ $# != 2 || "$2" != /* ]]; then
  echo 'Usage: run_keyboard_ssh.bash user@jetson /absolute/remote/planner_ws' >&2
  exit 2
fi
go2_ssh_options=(-t -o ServerAliveInterval=1 -o ServerAliveCountMax=3)
if [[ -n ${GO2_SSH_PORT:-} ]]; then
  go2_ssh_options+=(-p "$GO2_SSH_PORT")
fi
printf -v go2_remote_command \
  'cd %q && source /opt/ros/humble/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=10 ROS_LOCALHOST_ONLY=1 && exec ros2 run go2_bridge go2_keyboard.py' "$2"
printf -v go2_remote_shell '%q ' /bin/bash --noprofile --norc -c "$go2_remote_command"
exec ssh "${go2_ssh_options[@]}" -- "$1" "$go2_remote_shell"
