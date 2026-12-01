# 코드 안내: 어디를 어떻게 바꿨나

알고리즘 설명은 [ALGORITHM.md](ALGORITHM.md)에 있고, 이 문서는 코드 위치만 정리합니다.
`B` = [`social_nav_ws/src/sicnav-rmf-airport/sicnav_bridge/`](../social_nav_ws/src/sicnav-rmf-airport/sicnav_bridge/)

## 1. 전체 흐름

```
Gazebo (사람·로봇 상태, sicnav_state_reader 플러그인)
   │  ROS 2 토픽
   ▼
live_jmid_bridge.py ── 사람 이력 6프레임 ──▶ jmid_worker.py (JMID 확산 예측, conda env)
   │  예측 + 전체 사람 위치(humans_all_t0)
   ▼
live_sicnav_controller.py ── 요청 ──▶ sicnav_acados_server.py (SICNav MPC + 개선 계층, conda env)
   │  (v, ω)
   ▼
/cmd_vel → TurtleBot4
```

- ROS 2(Python 3.12)와 SICNav/JMID(Python 3.8, conda)는 파이썬 버전이 달라서, 두 쪽을 유닉스 소켓으로 연결합니다.
  - `/tmp/sicnav_jmid.sock`
  - `/tmp/sicnav_acados.sock`
- 개선 기능은 모두 **환경 변수로 켜고 끕니다**. 기본값은 꺼짐이라, 아무것도 안 켜면 원래 SICNav와 같습니다.
  - [`run_crossing.sh`](../run_crossing.sh): 원래 SICNav
  - [`run_improved_crossing.sh`](../run_improved_crossing.sh): 개선 기능을 모두 켠 SICNav

## 2. 개선 계층별 코드 위치

| 개선 | 환경 변수 | 파일 : 함수 |
|---|---|---|
| ① JMID 회전 정규화 | `SICNAV_JMID_CANON=1` | `B/jmid_worker.py` : `predict_frames()` (L99), `predict_canonical()` (L131), 호출부 L280 |
| ② 장기 서브골 | `SICNAV_SUBGOAL=1`, `SICNAV_SUBGOAL_PASS=1.6` | `B/sicnav_acados_server.py` : `plan_subgoal()` (L159), 호출부 L365 |
| ③ 안전 실드 | `SICNAV_SHIELD=1`, `SICNAV_SHIELD_DCHECK=0.8` | `B/sicnav_acados_server.py` : `_rollout_clearance()` (L271), `shield()` (L290), 호출부 L654 |
| 도착 보조 | `SICNAV_ARRIVE=1` | `B/sicnav_acados_server.py` : `arrive_assist()` (L335), 호출부 L659 |
| 타원 social zone + CBF | `SICNAV_HUMAN_SHAPE=ellipse`, `SICNAV_CBF_GAMMA=0.3` | upstream 패치: `mpc_env_new.py`의 타원 충돌 제약, `get_cbf_constraints()` |
| 사람 3명 초과 처리 | `SICNAV_DYNAMIC_HUMANS=1` | `B/live_jmid_bridge.py` : `select_nearest()` (L129), `humans_all_t0` (L592) |

**한 번의 제어 주기(10 Hz) 동안 실행 순서** (`solve_request()`, `sicnav_acados_server.py` L351)
1. `plan_subgoal()`: 6초 앞까지 충돌을 예상해서 MPC 목표를 임시 목표로 바꿉니다.
2. SICNav MPC: 원래 알고리즘(ORCA-KKT 이중 수준 최적화)을 풉니다.
3. `shield()`: MPC가 실패했거나 접촉이 예상되면 더 안전한 명령으로 바꿉니다.
4. `arrive_assist()`: 목표 근처에서 멈춰 버리면 방향을 돌린 뒤 들어갑니다.

②~④는 MPC가 고려하는 3명만이 아니라 **모든 사람**(`humans_all_t0`)을 봅니다.

## 3. upstream SICNav 수정 (패치)

- SICNav 본체는 [sepsamavi/safe-interactive-crowdnav](https://github.com/sepsamavi/safe-interactive-crowdnav)의 커밋 `c702fb8`를 씁니다.
- 수정 사항은 [`patches/sicnav_upstream_changes.patch`](../social_nav_ws/src/sicnav-rmf-airport/patches/sicnav_upstream_changes.patch) 하나에 모두 들어 있습니다.

| 파일 | 바꾼 내용 |
|---|---|
| `sicnav_diffusion/utils/mpc_utils/mpc_env_new.py` | 타원 social zone 충돌 제약, 이산 CBF 제약 `h(x_{k+1}) ≥ (1−γ)h(x_k)` 추가 |
| `sicnav/utils/mpc_utils/sicnav_acados/campc_acados_opt.py` | 위 옵션이 바뀌면 solver를 다시 생성하도록 캐시 키 추가. 반복 횟수(SQP/QP) 조정 옵션 |
| `sicnav_diffusion/policy/sicnav_acados.py` | 실시간 실행 설정(10 Hz 재계획), warmstart 다시 켬 |
| `sicnav_diffusion/utils/mpc_utils/orca_casadi_new.py` | 선형 solver를 HSL 대신 CasADi 내장 `ldl`로 변경 (HSL 라이브러리 없이 동작) |
| `sicnav/utils/mpc_utils/orca_c_wrapper.py` | 로봇 속도 인덱스 버그 수정 (상태 벡터가 `[x, y, sinθ, cosθ, v]`) |
| `sicnav_diffusion/JMID/MID/mid.py` | 평균 위치를 더할 때 numpy와 torch 텐서 타입이 섞이는 오류 수정 |

## 4. 실험 도구

| 파일 | 역할 |
|---|---|
| [`run_airport.sh`](../run_airport.sh) | Gazebo, 사람, TurtleBot4 실행. `WORLD=square/circle/infinite`로 흰 바닥 월드 선택 |
| [`run_sicnav.sh`](../run_sicnav.sh) | JMID, SICNav 서버, 브리지, 제어기 실행. `WAYPOINTS`, `LAPS`, `LOOKAHEAD` |
| [`record_compare.sh`](../record_compare.sh) | 원래 버전과 개선 버전을 차례로 실행하며 화면 녹화와 거리 기록 |
| [`tools/make_*_world.py`](../tools/) | 사각형, 원형, 8자 월드와 사람 배치 생성. `SQUARE_BLIND=N`으로 로봇을 무시하는 사람 수 지정 |
| [`tools/record_run.py`](../tools/record_run.py) | 0.1 s마다 로봇과 사람 위치 저장 (`*_run.json`) |
| [`tools/square_compare.py`](../tools/square_compare.py) | 두 실행을 비교해 `*_compare.txt`, `*_compare.png` 생성 |
| [`tools/bench/`](../tools/bench/) | Gazebo 없이 JMID와 SICNav를 반복 실행하는 오프라인 벤치마크 |
| `B/live_sicnav_controller.py` | 제어 루프. 경로점을 lookahead 점으로 따라가는 `follow_path()` (L305) |
