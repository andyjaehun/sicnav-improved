## ▶ [비교 영상 · 결과 페이지 바로가기](https://andyjaehun.github.io/sicnav-improved/)

> 실험마다 기존 / 개선 SICNav 영상을 나란히 재생하고, 그 아래에 결과 표와 위에서 본 경로 그림이 있습니다.

# 사람이 로봇을 피하지 않을 때도 안전한 SICNav

SICNav(Safe and Interactive Crowd Navigation)는 **사람도 로봇을 보고 피한다**고 가정하고 로봇의 경로를 계획합니다. 사람의 반응은 ORCA로 모델링합니다.

이 저장소에서는 그 가정이 깨지는 상황을 시험했습니다. 사람이 휴대폰을 보며 걷는 것처럼 로봇을 무시하는 경우입니다.
- ROS 2 Jazzy, Gazebo Harmonic, TurtleBot4 환경에서 실험했습니다.
- 기존 SICNav가 사람과 부딪히는 알고리즘적 원인 3가지를 찾아 고쳤습니다.

![요약: 접촉 횟수](results/summary_contacts.png)

> 모든 실험에서 개선 버전의 접촉이 줄었습니다 (예: crowd10 17 → 1회, circle 7 → 0회). 8자(infinite)는 5 → 4회로 차이가 작았습니다.
> 기존 버전은 막히면 20~40초씩 멈추거나 후진했고, 개선 버전은 가장 오래 멈춘 시간이 3초 안팎입니다.
> 각 조건을 1회씩 실행한 결과입니다.

---

## 1. 무엇이 문제였나

![기존 vs 개선 파이프라인](docs/figs/fig1_pipeline.png)

| # | 현상 | 원인 | 개선 |
|---|---|---|---|
| ① | 정면에서 오는 사람을 "멈춘 사람"으로 예측 | JMID 예측 모델이 학습 데이터의 한 방향(+y)에 치우쳐 **회전 불변이 아님** | 사람마다 장면을 회전해서 예측 (**JMID 회전 정규화**) |
| ② | 1.7 m 앞에서야 반응 → 후진 → 충돌 | MPC가 **1초**만 내다보는데, 옆으로 비키는 데는 3~4초 필요 | 6초 앞을 보고 MPC 목표를 미리 옆으로 옮김 (**장기 서브골**) |
| ③ | 붐비면 돌진하거나 뒤로 도망침 | 실시간 solver가 실패하면 **이전 계획을 그대로 재사용** | 위험할 때만 개입하는 **안전 실드** (백업 제어기) |
| 부가 | 목표 0.4 m 앞에서 멈춤 | 옆으로 못 가는 로봇 + 짧은 MPC → 국소 최솟값 | **도착 보조** |
| 부가 | 사람 앞쪽과 옆쪽의 여유가 같음 | 충돌 제약이 원형 | **타원 social zone + CBF** |

SICNav의 핵심인 ORCA-KKT 이중 수준(bilevel) MPC는 그대로 두고, 그 **앞뒤에 계층을 덧붙였습니다.**
- 자세한 설명과 그림: [docs/ALGORITHM.md](docs/ALGORITHM.md)
- 코드 위치: [docs/CODE_GUIDE.md](docs/CODE_GUIDE.md)

## 2. 실험

- 모든 실험에서 사람 일부는 로봇을 **무시**합니다 (Menge `human_blind`). 나머지는 로봇을 보고 피합니다 (ORCA).
- 같은 조건에서 기존 SICNav와 개선 SICNav를 한 번씩 실행했습니다.
- 각 실험의 자세한 설정은 [results/compare/README.md](results/compare/README.md)에 있습니다.

| 실험 | 환경 / 경로 | 사람 (피함 / 무시) | 기존 접촉 | 개선 접촉 | 기존 최소 거리 | 개선 최소 거리 |
|---|---|---|---|---|---|---|
| [crowd10](results/compare/crowd10/) | 공항 터미널, 14 m 3회 왕복 | 10명 (8 / 2) | 17 | **1** | 0.04 m | **0.26 m** |
| [circle](results/compare/circle/) | 반지름 3 m 원, 3바퀴 | 5명 (3 / 2) | 7 | **0** | 0.26 m | **0.51 m** |
| [infinite](results/compare/infinite/) | 8자, 3바퀴 | 5명 (3 / 2) | 5 | **4** | 0.14 m | **0.34 m** |
| [square 1명](results/compare/square_numchange/1people/) | 6 m 사각형, 3바퀴 | 5명 (4 / 1) | 7 | **2** | 0.15 m | **0.48 m** |
| [square 2명](results/compare/square/) | 6 m 사각형, 3바퀴 | 5명 (3 / 2) | 4 | **1** | 0.13 m | **0.38 m** |
| [square 3명](results/compare/square_numchange/3people/) | 6 m 사각형, 3바퀴 | 5명 (2 / 3) | 10 | **3** | 0.34 m | **0.44 m** |
| [square 4명](results/compare/square_numchange/4people/) | 6 m 사각형, 3바퀴 | 5명 (1 / 4) | 12 | **5** | 0.07 m | **0.10 m** |

접촉은 로봇 중심과 사람 중심 사이가 0.5 m 미만으로 들어간 횟수입니다. 0.55 m 이상 멀어져야 다음 접촉으로 셉니다.
crowd10의 기존 버전은 녹화 시간 안에 3회 왕복을 끝내지 못했습니다 (2.5회).

### 영상

웹에서 바로 보려면 **[영상 페이지](https://andyjaehun.github.io/sicnav-improved/)** 를 여세요. 파일은 용량이 커서 [Releases](https://github.com/andyjaehun/sicnav-improved/releases)에 올려 두었습니다. 화면 왼쪽 위에 버전 이름이 표시됩니다.

| 실험 | 기존 SICNav | 개선 SICNav |
|---|---|---|
| crowd10 | [crowd10_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/crowd10_original.mp4) | [crowd10_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/crowd10_improved.mp4) |
| circle | [circle_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/circle_original.mp4) | [circle_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/circle_improved.mp4) |
| infinite | [infinite_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/infinite_original.mp4) | [infinite_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/infinite_improved.mp4) |
| square 1명 무시 | [square_blind1_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind1_original.mp4) | [square_blind1_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind1_improved.mp4) |
| square 2명 무시 | [square_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_original.mp4) | [square_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_improved.mp4) |
| square 3명 무시 | [square_blind3_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind3_original.mp4) | [square_blind3_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind3_improved.mp4) |
| square 4명 무시 | [square_blind4_original.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind4_original.mp4) | [square_blind4_improved.mp4](https://github.com/andyjaehun/sicnav-improved/releases/download/v1.0/square_blind4_improved.mp4) |

### 위에서 본 경로 (예: crowd10)

![crowd10 비교](results/compare/crowd10/crowd10_compare.png)

- 색은 시간, 주황 점은 후진, 빨간 X는 접촉입니다.
- 다른 실험의 그림은 각 폴더의 `*_compare.png`에 있습니다.

## 3. 한계

- **경로 위에서 정면으로 걸어오는 사람**은 개선 버전도 막지 못합니다. "4명 무시" 조건에서 최소 거리가 0.10 m였습니다.
- **곡선 경로**(circle, infinite)에서는 회피용 임시 목표와 경로 목표가 서로 충돌해서, 개선 버전이 경로를 벗어나 돌아다니는 구간이 있습니다.
- **조건마다 1회씩만 실행했습니다.** 사람 움직임이 무작위라 추세(무시하는 사람 수에 따른 변화)를 주장하려면 반복 실행이 필요합니다.
- 정규화 때문에 JMID 호출이 늘어서, 예측 시간이 평균 38 ms에서 51 ms가 됐습니다 (최대 약 90 ms).

## 4. 저장소 구조

```
├── run_airport.sh             # Gazebo + 사람 + TurtleBot4 (WORLD=square/circle/infinite, 기본 공항)
├── run_sicnav.sh              # JMID + SICNav 서버 + 브리지 + 제어기
├── run_crossing.sh            # 기존 SICNav로 실행
├── run_improved_crossing.sh   # 개선 SICNav로 실행 (개선 기능 환경 변수 ON)
├── record_compare.sh          # 기존/개선을 차례로 실행하며 녹화와 기록
├── stop_all.sh                # 남은 프로세스 정리
├── social_nav_ws/src/sicnav-rmf-airport/
│   ├── sicnav_bridge/         # ★ 개선 코드 (jmid_worker.py, sicnav_acados_server.py, ...)
│   ├── patches/               # ★ upstream SICNav 수정 패치 (타원 + CBF 등)
│   └── ros2/sicnav_state_reader/  # Gazebo 상태 읽기 플러그인
├── scenarios/                 # 공항 시나리오 (crowd10 등)
├── square/ circle/ infinite/  # 흰 바닥 실험 월드 (tools/make_*_world.py로 생성)
├── tools/                     # 월드 생성, 기록, 비교 그림, 오프라인 벤치마크 (tools/bench)
├── docs/                      # ALGORITHM.md, CODE_GUIDE.md, 그림
└── results/                   # 비교 결과 (txt, png, 기록 json)
```

## 5. 설치와 실행

**확인된 환경:** Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic

**1) ROS 2 쪽**
```bash
bash install_dependencies.sh      # apt 패키지 (sudo 필요)
# Open-RMF 데모 (공항 맵): rmf_ws/src 에 2.5.0 소스를 받음
mkdir -p rmf_ws/src && git clone -b 2.5.0 https://github.com/open-rmf/rmf_demos.git rmf_ws/src/rmf_demos
bash build_workspaces.sh
```

**2) SICNav / JMID 쪽** (Python 3.8 conda 환경, 기본 위치 `~/sicnav`)
```bash
git clone https://github.com/sepsamavi/safe-interactive-crowdnav.git ~/sicnav/upstream/safe-interactive-crowdnav
cd ~/sicnav/upstream/safe-interactive-crowdnav
git checkout c702fb8
git apply <이 저장소>/social_nav_ws/src/sicnav-rmf-airport/patches/sicnav_upstream_changes.patch
```
- acados v0.2.6, Python-RVO2, conda 환경 `sicnav`는 upstream README를 따라 설치합니다.
- `~/sicnav/env.sh`에서 이 환경을 켜도록 맞춥니다. 위치를 바꾸려면 `SICNAV_HOME`을 지정합니다.

**3) 실행**
```bash
# 공항에서 기존 / 개선 SICNav
bash run_crossing.sh
bash run_improved_crossing.sh

# 비교 실험 다시 돌리기 (예: 원형 경로)
WORLD=circle SCENARIO=circle CROWD_REACTIVE=scenario SICNAV_DYNAMIC_HUMANS=1 \
  WAYPOINTS="$(cat circle/waypoints.txt)" LOOKAHEAD=1.2 LAPS=3 FULL=1 MAXREC=600 \
  bash record_compare.sh
python3 tools/square_compare.py results/compare/circle

# 사각형에서 로봇을 무시하는 사람 수 바꾸기 (0~5)
SQUARE_BLIND=4 WORLD=square SCENARIO=square CROWD_REACTIVE=scenario SICNAV_DYNAMIC_HUMANS=1 \
  WAYPOINTS="3,-3;3,3;-3,3;-3,-3" LAPS=3 FULL=1 MAXREC=600 \
  OUT_DIR=results/compare/square_numchange/4people bash record_compare.sh

bash stop_all.sh   # 꼬였을 때 전부 종료
```

## 6. 출처

- **SICNav:** S. Samavi et al., [safe-interactive-crowdnav](https://github.com/sepsamavi/safe-interactive-crowdnav)
- **공항 + TurtleBot4 + JMID/SICNav 실시간 연동:** [shinmyungji/sicnav-rmf-airport](https://github.com/shinmyungji/sicnav-rmf-airport). 이 저장소의 `social_nav_ws/src/sicnav-rmf-airport`는 이것을 바탕으로 수정했습니다.
- **공항 맵:** [open-rmf/rmf_demos](https://github.com/open-rmf/rmf_demos) 2.5.0
- **타원 social zone:** Jang & Ghaffari, "Social Zone as a Barrier Function for Socially-Compliant Robot Navigation" (arXiv 2405.15101)
