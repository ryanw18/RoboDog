#!/usr/bin/env bash
# usage: rec.sh NAME SECONDS -- command ...
# Records a bag while COMMAND runs for SECONDS, then stops both cleanly.
set -m   # job control: background jobs keep SIGINT (a plain script makes them ignore it)
name=$1; secs=$2; shift 3
out=~/RoboDog/bags/$name
if [ -e "$out" ]; then echo "rec.sh: $out exists, delete it first"; exit 1; fi
mkdir -p ~/RoboDog/bags
# stdin from /dev/null: with job control, a background job that touches the terminal gets stopped
ros2 bag record -o "$out" --topics /motor_state /handle_force_true /handle_force_est /admittance_state /cmd_vel /cmd_vel_nav_safe /odom < /dev/null &
bag=$!
stop_bag() {
  kill -INT "$bag" 2>/dev/null
  for _ in $(seq 50); do kill -0 "$bag" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$bag" 2>/dev/null && kill -TERM "$bag"
  wait "$bag" 2>/dev/null
}
trap 'stop_bag; exit 130' INT TERM
sleep 2                       # let the recorder find the topics first
timeout -s INT "$secs" "$@"
sleep 1
stop_bag
if [ -f "$out/metadata.yaml" ]; then echo "rec.sh: saved $out"; else echo "rec.sh: FAILED, no bag at $out"; exit 1; fi
