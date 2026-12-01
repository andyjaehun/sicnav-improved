#!/usr/bin/env bash
# 남아 있는 시뮬레이션/SICNav 프로세스 전부 종료 (실행이 꼬였을 때, 다시 실행하기 전에)
#   bash stop_all.sh
PAT='gz sim|ros2 launch sicnav_airport_bringup|square_tb4\.launch\.py|figure8_tb4\.launch\.py|circle_tb4\.launch\.py|infinite_tb4\.launch\.py|run_airport\.sh|run_sicnav\.sh|rmf_traffic|rmf_fleet_adapter|rmf_demos|fleet_adapter|fleet_manager|rmf_visualization|rmf_building_map|parameter_bridge|ros_gz_bridge|turtlebot4_node|robot_state_publisher|joint_state_publisher|controller_manager/spawner|irobot_create|jmid_worker\.py|sicnav_acados_server\.py|live_jmid_bridge\.py|live_sicnav_controller\.py|select_3_humans\.py'
# 자기 자신과 부모(이 스크립트를 부른 run_crossing.sh / 터미널)는 제외
SELF=" $$ "; p=$$
while [[ "$p" -gt 1 ]]; do p=$(ps -o ppid= -p "$p" | tr -d ' '); [[ -z "$p" ]] && break; SELF+="$p "; done
pids() { for x in $(pgrep -f -- "$PAT"); do [[ "$SELF" == *" $x "* ]] || echo "$x"; done; }

P=$(pids)
if [[ -z "$P" ]]; then
  [[ "$1" != "--quiet" ]] && echo "[stop_all] 실행 중인 프로세스 없음"
else
  [[ "$1" != "--quiet" ]] && echo "[stop_all] $(echo $P | wc -w)개 프로세스 종료 중..."
  kill -INT $P 2>/dev/null; sleep 3
  P=$(pids); [[ -n "$P" ]] && { kill -TERM $P 2>/dev/null; sleep 2; }
  P=$(pids); [[ -n "$P" ]] && kill -KILL $P 2>/dev/null
fi
rm -f /tmp/sicnav_jmid.sock /tmp/sicnav_acados.sock /tmp/sicnav_scenario_start
[[ "$1" != "--quiet" ]] && echo "[stop_all] 완료"
exit 0
