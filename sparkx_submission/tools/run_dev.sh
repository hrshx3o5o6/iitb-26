#!/usr/bin/env bash
# Dev run of the practice mission: clean start, wait until the sensors and the SLAM map are live, then start the clock.
# usage: run_dev.sh <run_name> [world]
NAME=${1:-dev}; WORLD=${2:-practice_small_day}
OUT=/root/runs/$NAME; mkdir -p $OUT
source /opt/ros/jazzy/setup.bash; source /root/SparkXRelease/sparkx_ws/install/setup.bash
# 1. kill anything left from earlier runs (patterns written so they do not match this shell)
pgrep -f "[/]opt/ros|[/]root/SparkXRelease|[g]z sim|[r]os2 launch|[p]arameter_bridge|[p]ointcloud" | grep -vx $$ | xargs -r kill -9 2>/dev/null
sleep 6
T0=$(date +%s)
ros2 launch sparkx_bringup practice.launch.py world:=$WORLD auto_start:=false dashboard_token:=dev > $OUT/launch.log 2>&1 &
stamp() { echo "$(( $(date +%s) - T0 )) s  $1" | tee -a $OUT/timeline.txt; }
waitfor() { # topic, timeout
  local t=$1 limit=$2 i=0
  while [ $i -lt $limit ]; do
    timeout 4 ros2 topic echo $t --once >/dev/null 2>&1 && return 0
    i=$((i+4))
  done; return 1; }
for topic in /lidar/points /thermal/image_raw /camera/depth/image_raw /scan /map; do
  if waitfor $topic 400; then stamp "first $topic"; else stamp "TIMEOUT waiting for $topic"; fi
done
sleep 5
curl -s -X POST http://127.0.0.1:8080/admin/start/dev > $OUT/start.json; stamp "mission started: $(cat $OUT/start.json | cut -c1-80)"
# 2. wait for the mission to finish
while true; do
  S=$(timeout 6 ros2 topic echo /sparkx/mission/status --once 2>/dev/null | grep -E "^state:" | awk '{print $2}')
  [ "$S" = "3" ] && break; sleep 10
done
sleep 15
stamp "mission finished"
grep -E "FINAL SCORE" $OUT/launch.log | tail -1 | tee -a $OUT/timeline.txt
