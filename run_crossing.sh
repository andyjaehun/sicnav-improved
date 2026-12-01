#!/usr/bin/env bash
# 시뮬레이션 + SICNav 한 번에 실행 (run_airport.sh → 준비되면 run_sicnav.sh 자동 실행)
#
#   bash run_crossing.sh                    # crossing 시나리오, 목표 (150.2, -39.1)
#   bash run_crossing.sh 141.0 -41.7        # 목표 지정
#   SCENARIO=static bash run_crossing.sh    # 다른 시나리오 (scenarios/ 폴더 이름)
#   (run_sicnav.sh 환경변수 NO_CMD, ROUND_TRIP, SICNAV_* 도 그대로 적용됨)
#
# Ctrl+C 한 번으로 SICNav와 시뮬레이션 모두 종료.
# 로그: /tmp/sicnav_logs/airport.log (시뮬레이션), 나머지는 run_sicnav.sh와 동일
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export SCENARIO="${SCENARIO:-crossing}"
GOAL_X="${1:-150.2}"
GOAL_Y="${2:--39.1}"
LOG_DIR=/tmp/sicnav_logs
mkdir -p "$LOG_DIR"
AIRPORT_LOG="$LOG_DIR/airport.log"

# 이전 시뮬레이션이 남아 있으면 두 개가 섞여서 안 움직임 → 먼저 정리하게 함
if pgrep -f "gz sim -s" >/dev/null || pgrep -f "ros2 launch sicnav_airport_bringup" >/dev/null; then
  echo "[run_crossing] 이전 시뮬레이션이 아직 실행 중입니다. 먼저 종료하세요:" >&2
  echo "    bash $PROJECT_ROOT/stop_all.sh" >&2
  exit 1
fi

AIRPORT_PGID=""
cleanup() {
  trap - INT TERM EXIT
  echo; echo "[run_crossing] 시뮬레이션 종료 중..."
  if [[ -n "$AIRPORT_PGID" ]]; then
    kill -INT -- -"$AIRPORT_PGID" 2>/dev/null
    for _ in $(seq 1 10); do kill -0 -- -"$AIRPORT_PGID" 2>/dev/null || break; sleep 1; done
    kill -KILL -- -"$AIRPORT_PGID" 2>/dev/null
  fi
  bash "$PROJECT_ROOT/stop_all.sh" --quiet
  echo "[run_crossing] 종료 완료"
}
trap cleanup INT TERM EXIT

# 시뮬레이션은 별도 프로세스 그룹으로 → 종료 시 그룹째 정리
: > "$AIRPORT_LOG"
setsid bash "$PROJECT_ROOT/run_airport.sh" > "$AIRPORT_LOG" 2>&1 &
AIRPORT_PGID=$!
disown "$AIRPORT_PGID"   # 종료 시 "Killed" 메시지 안 뜨게
echo "[run_crossing] 시뮬레이션 시작 (SCENARIO=$SCENARIO). 로그: $AIRPORT_LOG"

# run_airport.sh 진행 메시지만 화면에 표시
tail -n +1 -F "$AIRPORT_LOG" 2>/dev/null | grep --line-buffered "^\[run_airport\]" &
TAIL_PID=$!

# 준비 완료 신호: 시나리오 → 사람 출발 직전 일시정지, rmf → Gazebo 창 열림
if [[ "$SCENARIO" == "rmf" ]]; then READY='Gazebo 창 여는 중'; else READY='시뮬레이션 일시정지'; fi
for _ in $(seq 1 900); do
  grep -q "$READY" "$AIRPORT_LOG" && break
  if ! kill -0 "$AIRPORT_PGID" 2>/dev/null; then
    kill "$TAIL_PID" 2>/dev/null
    echo "[run_crossing] 시뮬레이션이 중간에 종료됨. 로그 마지막:" >&2; tail -20 "$AIRPORT_LOG" >&2; exit 1
  fi
  sleep 1
done
kill "$TAIL_PID" 2>/dev/null
if ! grep -q "$READY" "$AIRPORT_LOG"; then
  echo "[run_crossing] 15분 안에 시뮬레이션 준비가 안 됨. 로그: $AIRPORT_LOG" >&2; exit 1
fi
[[ "$SCENARIO" == "rmf" ]] && sleep 10   # 창/컨트롤러 안정화

echo "[run_crossing] 시뮬레이션 준비 완료 → SICNav 시작"
bash "$PROJECT_ROOT/run_sicnav.sh" "$GOAL_X" "$GOAL_Y"
