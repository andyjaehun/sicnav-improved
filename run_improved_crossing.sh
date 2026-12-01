#!/usr/bin/env bash
# run_crossing.sh 와 같은 실험을 "개선된 SICNav"로 실행
#
#   bash run_improved_crossing.sh                         # crossing, 목표 (150.2, -39.1)
#   SCENARIO=front3 bash run_improved_crossing.sh         # 다른 시나리오
#   CROWD_REACTIVE=0 bash run_improved_crossing.sh        # 사람이 로봇을 무시 (회피 성능을 제대로 보는 조건)
#   IMPROVED_ECBF=0 bash run_improved_crossing.sh         # 타원 social zone + CBF 끄기
#
# 개선 내용 (2026-11-22, tools/bench 오프라인 벤치마크로 검증):
#  1. JMID 회전 정규화 (SICNAV_JMID_CANON=1)
#     JMID 모델은 CrowdSim(로봇이 +y로 이동)에서 학습돼 회전 불변이 아님 →
#     y축이 아닌 방향으로 걷는 사람을 로봇 근처에서 "멈춘다"고 예측했음
#     (정면에서 오는 사람: 2초에 1.40 m 이동을 0.03 m로 예측).
#     사람마다 진행 방향이 +y가 되도록 장면을 회전해서 예측 후 되돌림.
#  2. 장기 서브골 (SICNAV_SUBGOAL=1)
#     MPC는 1초만 내다봄. 사람을 6초 앞까지 등속 연장해서 충돌이 예상되면
#     그 사람 옆(1.6 m)으로 임시 목표를 줘서 미리 비켜감. 방향은 사람의 진행
#     방향 기준: 마주 오면 서로 오른쪽(이미 한쪽에 있으면 그쪽 유지), 앞서 가는
#     사람은 왼쪽으로 추월, 가로지르는 사람은 그 사람 뒤쪽으로. 정한 방향은 유지.
#  3. 안전 실드 (SICNAV_SHIELD=1)
#     MPC가 2번 연속 실패하거나, MPC 명령대로 가면 1.5초 안에 0.8 m 이내로
#     붙을 것으로 예상되면, (속도, 회전) 후보를 2.5초 시뮬레이션해서 가장
#     안전하면서 목표로 가는 명령으로 대체.
#  4. 도착 보조 (SICNAV_ARRIVE=1)
#     목표 1 m 이내에서 MPC가 멈춰버리면(옆에서 접근한 경우) 방향 돌린 뒤 진입.
#  5. 타원 social zone + CBF (기본 ON, IMPROVED_ECBF=0으로 끔) — run_CBF_crossing.sh 참고
#
# 원본 비교:  bash run_crossing.sh  (같은 시나리오, 개선 전)
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export SICNAV_JMID_CANON=1
export SICNAV_SUBGOAL=1
export SICNAV_SUBGOAL_PASS="${SICNAV_SUBGOAL_PASS:-1.6}"
export SICNAV_SHIELD=1
export SICNAV_SHIELD_DCHECK="${SICNAV_SHIELD_DCHECK:-0.8}"
export SICNAV_ARRIVE=1
if [[ "${IMPROVED_ECBF:-1}" != "0" ]]; then
  export SICNAV_HUMAN_SHAPE=ellipse
  export SICNAV_ELLIPSE_FRONT="${SICNAV_ELLIPSE_FRONT:-1.0}"
  export SICNAV_CBF_GAMMA="${SICNAV_CBF_GAMMA:-0.3}"
fi
echo "[run_improved] JMID 회전 정규화 + 서브골 + 안전 실드 + 도착 보조$([[ "${IMPROVED_ECBF:-1}" != "0" ]] && echo " + 타원 social zone/CBF")"
exec bash "$PROJECT_ROOT/run_crossing.sh" "$@"
