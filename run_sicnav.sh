#!/usr/bin/env bash
# SICNav 자율주행 실행 (run_airport.sh로 시뮬레이션을 먼저 켜고 TurtleBot4 ready 이후 실행)
#
#   bash run_sicnav.sh                 # 목표 (141.0, -41.7), 로봇에 명령 발행
#   bash run_sicnav.sh 136.5 -41.7     # 목표 지정
#   NO_CMD=1 bash run_sicnav.sh        # 명령 발행 없이 계산만
#   ROUND_TRIP=0 bash run_sicnav.sh    # 목표까지만 (기본: 목표 갔다가 출발점으로 복귀)
#   LAPS=3 bash run_sicnav.sh          # 목표 ↔ 출발점 왕복 3번
#   WAYPOINTS="3,-3;3,3;-3,3;-3,-3" LAPS=3 bash run_sicnav.sh   # 경유점 순서대로 3바퀴 (사각형)
#   SICNAV_WARMSTART=0 bash run_sicnav.sh   # warm-start 끔 (팀원 원래 설정, 출력이 0이 됨)
#   SICNAV_TUNED=0 bash run_sicnav.sh       # 회피 튜닝 끄기 (원본 SICNav 값)
#
# 회피 튜닝 (기본 ON, 2026-11-10 정지 보행자 테스트로 결정):
#   SICNAV_HUMAN_RADIUS=0.4  MPC가 가정하는 사람 반지름 (원본 0.2 → 접촉 거리까지 붙음, 0.45/0.6은 급회전·후진)
#   SICNAV_ROBOT_MAX_SPEED=0.5  로봇 최고 속도 m/s (원본 0.95)
#   SICNAV_PRED_TOL=0.15     예측이 확실할 때 MPC 속 사람이 예측에서 벗어날 수 있는 거리
#                            (원본은 이 경우 ~2 m 허용 → 서 있는 사람도 비켜줄 거라 가정)
#
# 조건: outdoor_robot_setting=True, isSim=False, 보행자 3명 + JMID
#       → Acados SQP 4 / QP 5 (자동 선택), controller 10 Hz
#
# 띄우는 것: JMID 워커, SICNav/Acados 서버 (conda env "sicnav"),
#            보행자 3명 선택, live_jmid_bridge, live_sicnav_controller
# Ctrl+C로 전부 종료. 로그: /tmp/sicnav_logs/
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO="$PROJECT_ROOT/social_nav_ws/src/sicnav-rmf-airport"
GOAL_X="${1:-141.0}"
GOAL_Y="${2:--41.7}"
if [[ "${SICNAV_TUNED:-1}" != "0" ]]; then
  export SICNAV_HUMAN_RADIUS="${SICNAV_HUMAN_RADIUS:-0.4}"
  export SICNAV_PRED_TOL="${SICNAV_PRED_TOL:-0.15}"
  export SICNAV_ROBOT_MAX_SPEED="${SICNAV_ROBOT_MAX_SPEED:-0.5}"
else
  unset SICNAV_HUMAN_RADIUS SICNAV_PRED_TOL SICNAV_ROBOT_MAX_SPEED
fi
LOG_DIR=/tmp/sicnav_logs
mkdir -p "$LOG_DIR"

PIDS=()
cleanup() {
  echo; echo "[run_sicnav] 종료 중..."
  for ((i=${#PIDS[@]}-1; i>=0; i--)); do kill -INT "${PIDS[i]}" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done
  rm -f /tmp/sicnav_jmid.sock /tmp/sicnav_acados.sock
  # If we fail before resuming, the sim stays paused with the humans still
  # waiting, so run_sicnav.sh can simply be started again.
}
trap cleanup INT TERM EXIT

wait_for() {  # wait_for <socket> <log> <name>
  for _ in $(seq 1 600); do
    [[ -S "$1" ]] && return 0
    if grep -q Traceback "$2" 2>/dev/null; then
      echo "[run_sicnav] $3 시작 실패. 로그: $2" >&2; tail -20 "$2" >&2; exit 1
    fi
    sleep 1
  done
  echo "[run_sicnav] $3 시작 시간 초과" >&2; exit 1
}

# ---- 시나리오 출발 동기화 ---------------------------------------------
# run_airport.sh SCENARIO=... 는 사람을 HUMAN_START 초까지 대기시키고 그 직전에
# 시뮬레이션을 일시정지함. 여기서는 준비가 끝나면 재개하고, 로봇도 같은 sim 시각에 출발.
sim_sec() { timeout 3 gz topic -e -t /stats -n 1 2>/dev/null | awk '/^sim_time/{f=1} f&&/sec:/{print $2; exit}'; }
sim_pause() { gz service -s /world/sim_world/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 3000 --req "pause: $1" >/dev/null 2>&1; }
START_ARGS=()
if [[ -f /tmp/sicnav_scenario_start ]]; then
  HUMAN_START=$(cat /tmp/sicnav_scenario_start)
  # Gazebo가 아직 로딩 중이면 /stats가 없어 NOW가 비고, 재개를 안 해서 sim이 58s에 영원히 멈춤 → 읽힐 때까지 대기
  NOW=$(sim_sec)
  for _ in $(seq 1 300); do
    [[ -n "$NOW" ]] && break
    (( _ == 1 )) && echo "[run_sicnav] Gazebo 시뮬레이션 시각 기다리는 중 (run_airport.sh 로딩 중?)..."
    sleep 1; NOW=$(sim_sec)
  done
  [[ -z "$NOW" ]] && { echo "[run_sicnav] Gazebo 응답 없음. run_airport.sh 먼저 실행했는지 확인" >&2; exit 1; }
  if [[ -n "$NOW" ]] && (( NOW < HUMAN_START )); then
    sim_pause true
    START_ARGS=(--start-sim-time "$HUMAN_START")
    echo "[run_sicnav] 사람 출발 sim ${HUMAN_START}s (현재 ${NOW}s, 일시정지). 준비되면 같이 출발"
  else
    echo "[run_sicnav] 경고: 사람이 이미 걷고 있음 (sim ${NOW}s >= ${HUMAN_START}s). 동시 출발하려면 시뮬레이션 재시작" >&2
  fi
fi

# ---- 알고리즘 서버 (Python 3.8 conda) --------------------------------
rm -f /tmp/sicnav_jmid.sock /tmp/sicnav_acados.sock
(
  source "$HOME/sicnav/env.sh"
  cd "$REPO"
  exec python -u sicnav_bridge/jmid_worker.py
) > "$LOG_DIR/jmid_worker.log" 2>&1 &
PIDS+=($!)
(
  source "$HOME/sicnav/env.sh"
  cd "$REPO"
  exec python -u sicnav_bridge/sicnav_acados_server.py
) > "$LOG_DIR/sicnav_server.log" 2>&1 &
PIDS+=($!)

echo "[run_sicnav] JMID 모델 로딩..."
wait_for /tmp/sicnav_jmid.sock "$LOG_DIR/jmid_worker.log" "JMID 워커"
echo "[run_sicnav] SICNav/Acados 준비 (첫 실행은 컴파일로 몇 분 걸림)..."
wait_for /tmp/sicnav_acados.sock "$LOG_DIR/sicnav_server.log" "SICNav 서버"

# ---- ROS 쪽 (Python 3.12) -------------------------------------------
source /opt/ros/jazzy/setup.bash
if [[ "${SICNAV_DYNAMIC_HUMANS:-0}" == "1" ]]; then
  # 사람이 3명보다 많을 때: 브리지가 전원 이력을 유지하고 매 순간 가장 가까운 3명 선택
  echo "[run_sicnav] 사람 선택: 매 순간 로봇에 가장 가까운 3명 (SICNAV_DYNAMIC_HUMANS=1)"
  python3 -u "$REPO/sicnav_bridge/live_jmid_bridge.py" > "$LOG_DIR/bridge.log" 2>&1 &
  PIDS+=($!)
else
  python3 -u "$PROJECT_ROOT/tools/select_3_humans.py" > "$LOG_DIR/select_3_humans.log" 2>&1 &
  PIDS+=($!)
  python3 -u "$REPO/sicnav_bridge/live_jmid_bridge.py" \
    --ros-args -r /sicnav/state_frame:=/sicnav/state_frame_3 > "$LOG_DIR/bridge.log" 2>&1 &
  PIDS+=($!)
fi

CMD_ARGS=(--publish-cmd)
[[ "${NO_CMD:-0}" == "1" ]] && CMD_ARGS=()
if [[ -n "${WAYPOINTS:-}" ]]; then
  CMD_ARGS+=(--waypoints "$WAYPOINTS" --laps "${LAPS:-1}")   # e.g. square loop
  # LOOKAHEAD (m): follow the waypoints as a path with a look-ahead goal (e.g. 3 for the figure 8)
  [[ -n "${LOOKAHEAD:-}" ]] && CMD_ARGS+=(--lookahead "$LOOKAHEAD")
else
  [[ "${ROUND_TRIP:-1}" == "1" ]] && CMD_ARGS+=(--return-to-start --laps "${LAPS:-1}")
fi
echo "[run_sicnav] 목표 ($GOAL_X, $GOAL_Y)$([[ "${ROUND_TRIP:-1}" == "1" ]] && echo " → 출발점 복귀")  명령 발행: $([[ "${NO_CMD:-0}" == "1" ]] && echo OFF || echo ON)"
echo "[run_sicnav] 사람 반지름 ${SICNAV_HUMAN_RADIUS:-0.2(원본)}  예측 허용 ${SICNAV_PRED_TOL:-원본}  로봇 최고속도 ${SICNAV_ROBOT_MAX_SPEED:-0.95(원본)}"
echo "[run_sicnav] Ctrl+C로 종료"
python3 -u "$REPO/sicnav_bridge/live_sicnav_controller.py" \
  --goal-x "$GOAL_X" --goal-y "$GOAL_Y" "${CMD_ARGS[@]}" "${START_ARGS[@]}" > >(tee "$LOG_DIR/controller.log") 2>&1 &
PIDS+=($!)
if [[ ${#START_ARGS[@]} -gt 0 ]]; then
  sleep 3   # let bridge/controller connect before time runs again
  sim_pause false
  echo "[run_sicnav] 시뮬레이션 재개 → sim ${HUMAN_START}s에 로봇·사람 동시 출발"
fi
wait "${PIDS[-1]}"
