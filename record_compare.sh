#!/usr/bin/env bash
# 원래 SICNav vs 개선 SICNav를 같은 시나리오로 차례로 돌리면서 Gazebo 화면 녹화
#
#   bash record_compare.sh                         # front3, 사람이 로봇 무시 (CROWD_REACTIVE=0)
#   SCENARIO=crossing bash record_compare.sh       # 다른 시나리오
#   CROWD_REACTIVE=scenario bash record_compare.sh # 시나리오 기본 (사람이 로봇을 피함)
#   FULL=1 bash record_compare.sh                  # 왕복 전체 녹화 (기본: 목표 도착 + 8초)
#   ONLY=improved bash record_compare.sh           # 하나만 (original / improved)
#   SCENARIO=crowd7 CROWD_REACTIVE=scenario SICNAV_DYNAMIC_HUMANS=1 bash record_compare.sh
#                                                  # 7명이 자유롭게 움직이며 로봇을 피함
#   COMPOSE=1 bash record_compare.sh               # 좌우 비교 영상도 생성 (실험적)
#   ONLY=improved SCENARIO=crowd10 CROWD_REACTIVE=scenario SICNAV_DYNAMIC_HUMANS=1 \
#     LAPS=3 FULL=1 MAXREC=420 LABEL_EXTRA="10명, 3회 왕복" bash record_compare.sh
#                                                  # 붐비는 상황에서 여러 번 왕복 (긴 영상)
#   녹화와 함께 사람과의 거리도 기록: <scenario>_<name>_run.json, _stats.txt
#
# 결과: results/videos/<scenario>_original.mp4, <scenario>_improved.mp4
#       (COMPOSE=1이면 <scenario>_side_by_side.mp4 도: 좌 원래, 우 개선)
# 녹화 중에는 Gazebo 창을 가리거나 움직이지 말 것 (창 화면을 그대로 캡처함).
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SC="${SCENARIO:-front3}"
CR="${CROWD_REACTIVE:-0}"
OUT="$PROJECT_ROOT/results/videos"
[[ "${WORLD:-airport}" != "airport" ]] && OUT="$PROJECT_ROOT/results/compare/$WORLD"   # square / figure8 worlds
[[ -n "${OUT_DIR:-}" ]] && OUT="$OUT_DIR"
mkdir -p "$OUT"
LOGD=/tmp/sicnav_logs
mkdir -p "$LOGD"
FONT="Noto Sans CJK KR Bold 20"

# Camera: south of the route, 47 deg down, looking north (+y); route runs left -> right
CAM='pose: {position: {x: 143.4, y: -47.6, z: 7.8}, orientation: {x: -0.2842, y: 0.2842, z: 0.6475, w: 0.6475}}'
# WORLD=square: oblique view of the whole 6 m square (and the humans' outside paths)
[[ "${WORLD:-airport}" == "square" ]] && CAM='pose: {position: {x: 0, y: -5.5, z: 7.0}, orientation: {x: -0.3304, y: 0.3304, z: 0.6252, w: 0.6252}}'
# WORLD=figure8: same angle, further back (the 8 is 10 m wide)
[[ "${WORLD:-airport}" == "figure8" || "${WORLD:-airport}" == "infinite" ]] && CAM='pose: {position: {x: 0, y: -7.0, z: 8.6}, orientation: {x: -0.3304, y: 0.3304, z: 0.6252, w: 0.6252}}'
# WORLD=circle: 6 m circle, same view as the square
[[ "${WORLD:-airport}" == "circle" ]] && CAM='pose: {position: {x: 0, y: -6.0, z: 7.4}, orientation: {x: -0.3304, y: 0.3304, z: 0.6252, w: 0.6252}}'
[[ -n "${CAM_POSE:-}" ]] && CAM="$CAM_POSE"
# Crop of the Gazebo window to the 3D view (window 1200x1000: toolbar on top,
# side panel on the right, play buttons at the bottom)
CROP="top=168 right=418 bottom=230 left=0"

wait_line() {  # wait_line <file> <regex> <timeout_s>
  for _ in $(seq 1 "$3"); do
    grep -qE "$2" "$1" 2>/dev/null && return 0
    grep -qE "180초 안에 생성되지 않음|시작 실패|시간 초과|중간에 종료" "$1" 2>/dev/null && return 2
    sleep 1
  done
  return 1
}

run_one() {  # run_one <name> <script> <label>
  local name=$1 script=$2 label=$3
  local log="$LOGD/record_${name}.log" mp4="$OUT/${SC}_${name}.mp4"
  echo "[record] ===== $label ($SC, CROWD_REACTIVE=$CR, DYNAMIC_HUMANS=${SICNAV_DYNAMIC_HUMANS:-0}) ====="
  bash "$PROJECT_ROOT/stop_all.sh" --quiet
  : > "$log"
  CROWD_REACTIVE="$CR" SCENARIO="$SC" setsid bash "$PROJECT_ROOT/$script" > "$log" 2>&1 &
  local pg=$!
  if ! wait_line "$log" "Gazebo 창 여는 중" 400; then
    echo "[record] 시뮬레이션 시작 실패 ($log). 한 번 더 실행해 보세요." >&2
    kill -INT -- -"$pg" 2>/dev/null; sleep 5; bash "$PROJECT_ROOT/stop_all.sh" --quiet; return 1
  fi
  local win=""
  for _ in $(seq 1 90); do
    win=$(xwininfo -root -tree 2>/dev/null | grep '"Gazebo Sim": ("gz-sim-gui"' | awk '{print $1}' | head -1)
    [[ -n "$win" ]] && break
    sleep 1
  done
  [[ -z "$win" ]] && { echo "[record] Gazebo 창을 찾지 못함" >&2; kill -INT -- -"$pg"; return 1; }
  sleep 8   # let the scene finish loading
  for _ in 1 2 3; do
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
      --timeout 3000 --req "$CAM" >/dev/null 2>&1 && break
    sleep 2
  done
  echo "[record] 카메라 고정. SICNav 준비 대기..."
  if ! wait_line "$log" "Ctrl\+C로 종료" 900; then
    echo "[record] SICNav 시작 실패 ($log)" >&2
    kill -INT -- -"$pg" 2>/dev/null; sleep 5; bash "$PROJECT_ROOT/stop_all.sh" --quiet; return 1
  fi
  gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
    --timeout 3000 --req "$CAM" >/dev/null 2>&1
  echo "[record] 녹화 시작 -> $mp4"
  gst-launch-1.0 -q -e ximagesrc xid="$win" use-damage=false ! video/x-raw,framerate=15/1 \
    ! videoconvert ! videocrop $CROP \
    ! textoverlay text="$label${LABEL_EXTRA:+  $LABEL_EXTRA}" font-desc="$FONT" valignment=top halignment=left shaded-background=true \
    ! videoconvert ! video/x-raw,format=I420 ! x264enc speed-preset=veryfast bitrate=4000 \
    ! mp4mux ! filesink location="$mp4" &
  local gp=$!
  # distances to every human, saved next to the video (tools/run_stats.py)
  ( source /opt/ros/jazzy/setup.bash; exec python3 "$PROJECT_ROOT/tools/record_run.py" "$OUT/${SC}_${name}_run.json" \
      --goal 0 0 --timeout $(( ${MAXREC:-200} + 60 )) ) > /dev/null 2>&1 &
  local rp=$!
  if [[ "${FULL:-0}" == "1" ]]; then
    wait_line "$log" "route finished" "${MAXREC:-200}"
    sleep 3
  else
    wait_line "$log" "reached \(" 150
    sleep 8
  fi
  kill -INT "$gp" 2>/dev/null; wait "$gp" 2>/dev/null
  kill -INT "$rp" 2>/dev/null; wait "$rp" 2>/dev/null
  if [[ -s "$OUT/${SC}_${name}_run.json" ]]; then
    python3 "$PROJECT_ROOT/tools/run_stats.py" "$OUT/${SC}_${name}_run.json" | tee "$OUT/${SC}_${name}_stats.txt" | sed 's/^/[record] /'
  fi
  echo "[record] 녹화 끝. 시뮬레이션 종료 중..."
  kill -INT -- -"$pg" 2>/dev/null
  for _ in $(seq 1 40); do kill -0 "$pg" 2>/dev/null || break; sleep 1; done
  bash "$PROJECT_ROOT/stop_all.sh" --quiet
  gst-discoverer-1.0 "$mp4" 2>/dev/null | grep -m1 Duration | sed 's/^ */[record] 길이 /'
}

trap 'bash "$PROJECT_ROOT/stop_all.sh" --quiet; exit 130' INT TERM

case "${ONLY:-both}" in
  original) run_one original run_crossing.sh "원래 SICNav" ;;
  improved) run_one improved run_improved_crossing.sh "개선 SICNav" ;;
  *)
    run_one original run_crossing.sh "원래 SICNav" || exit 1
    run_one improved run_improved_crossing.sh "개선 SICNav" || exit 1
    ;;
esac

A="$OUT/${SC}_original.mp4"; B="$OUT/${SC}_improved.mp4"; S="$OUT/${SC}_side_by_side.mp4"
if [[ "${COMPOSE:-0}" == "1" && -s "$A" && -s "$B" ]]; then
  echo "[record] 좌우 비교 영상 만드는 중 -> $S"
  gst-launch-1.0 -q -e compositor name=c background=black \
      sink_0::xpos=0 sink_0::repeat-after-eos=true sink_1::xpos=786 sink_1::repeat-after-eos=true \
    ! videoconvert ! video/x-raw,format=I420 ! x264enc speed-preset=medium bitrate=6000 ! mp4mux ! filesink location="$S" \
    filesrc location="$A" ! qtdemux ! decodebin ! videoconvert ! c.sink_0 \
    filesrc location="$B" ! qtdemux ! decodebin ! videoconvert ! c.sink_1
  gst-discoverer-1.0 "$S" 2>/dev/null | grep -m1 Duration | sed 's/^ */[record] 길이 /'
fi
echo "[record] 완료: $OUT"
ls -la "$OUT"
