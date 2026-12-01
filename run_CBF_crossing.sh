#!/usr/bin/env bash
# run_crossing.sh 와 같은 실험인데, 사람 영역을 원 대신 "타원 social zone + CBF"로 회피
#   (Jang & Ghaffari, "Social Zone as a Barrier Function for Socially-Compliant
#    Robot Navigation", arXiv 2405.15101 아이디어를 SICNav MPC에 적용)
#
#   bash run_CBF_crossing.sh                  # crossing 시나리오, 목표 (150.2, -39.1)
#   bash run_CBF_crossing.sh 141.0 -41.7      # 목표 지정
#   SICNAV_ELLIPSE_FRONT=1.5 bash run_CBF_crossing.sh   # 앞쪽 영역 더 길게
#   SICNAV_CBF_GAMMA=0.5 bash run_CBF_crossing.sh       # CBF 덜 보수적으로
#
# 원 (기존 SICNav):   |로봇 - 사람| >= R            (R = 사람+로봇 반지름, 사방 동일)
# 타원 (이 스크립트):  옆/뒤는 R 그대로, 앞쪽만 R + FRONT x 사람속도 만큼 늘어남
#                     (1.2 m/s로 걷는 사람이면 앞쪽 약 2 m). 서 있는 사람은 원과 같음.
#                     방향은 MPC가 예측한 사람 속도 방향을 매 스텝 따라감
# CBF:  h(x_k+1) >= (1 - GAMMA) h(x_k)  (h = 타원 밖까지의 여유)
#       경계에 닿기 직전이 아니라, 여유가 줄어드는 속도 자체를 제한 → 멀리서부터 서서히 회피
#       GAMMA 작을수록 보수적 (1이면 그냥 타원 제약과 같음)
#
# 원본 비교:  bash run_crossing.sh        (같은 시나리오, 원)
# 처음 실행은 새 솔버를 컴파일해서 몇 분 더 걸림 (설정별로 acados_cache에 따로 저장)
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export SICNAV_HUMAN_SHAPE=ellipse
export SICNAV_ELLIPSE_FRONT="${SICNAV_ELLIPSE_FRONT:-1.0}"   # 초: 앞쪽 추가 길이 = FRONT x 속도
export SICNAV_CBF_GAMMA="${SICNAV_CBF_GAMMA:-0.3}"
echo "[run_CBF_crossing] 사람 영역: 타원 social zone (앞쪽 +${SICNAV_ELLIPSE_FRONT} s x 속도) + CBF gamma=${SICNAV_CBF_GAMMA}"
exec bash "$PROJECT_ROOT/run_crossing.sh" "$@"
