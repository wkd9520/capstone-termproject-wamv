# 텀프로젝트 — WAM-V 자율운항 (가제보 `haeyangnuri`, KABOAT 7 구간)

가제보 월드 `haeyangnuri` 에서 WAM-V 가 **출발 → 게이트 6 쌍 → 위치유지 WP1 → 도킹 → 부표 탐색 3 개 → 위치유지 WP2 → 장애물 회피 → 종료 게이트**를 한 번에 돈다.

- **판단** — Stateflow 차트 하나 (`TP_vrx/Mission/MissionFSM`, 모드 13 개)
- **유도 · 제어 · 추력배분** — Simulink (선미 2 + 선수 1 추진기)
- **인지** — ROS 2 파이썬 노드: 카메라 OpenCV, 라이다 점군 띠 스캔
- **게이트 · 도킹** — RL 정책 (ONNX) 이 지령(속도 · 선회율)만 내고, PID 와 배분은 Simulink 가 한다
- **장애물** — VFH 회피기가 지령만 낸다

---

## 0. 채점자용 — 두 줄 + Run

```bash
git clone https://github.com/wkd9520/capstone-termproject-wamv.git && cd capstone-termproject-wamv
bash run_all.sh            # 월드 · 배 · 인지 노드 (Git Bash 또는 WSL 터미널)
```

1. `VRX 준비됨` 이 나오면 MATLAB R2024b 에서 이 폴더로 가서 `>> setup` 을 친다.
2. `TP_vrx` 를 열고 **Run (▶)** 을 누른다.
3. 끌 때는 `run_all.sh` 창에서 **Ctrl+C**, 또는 다른 창에서 `bash stop.sh` 를 친다. `gz sim` 까지 꺼진다.

| 환경변수 | 값 | 쓰는 곳 |
|---|---|---|
| `ROS_DOMAIN_ID` | **7** | WSL 노드 · 가제보 브리지 · Simulink (`tp_params.m` 의 `ros_domain_id`) |
| `GZ_PARTITION` | **hy1** | 가제보 · 순간이동 (`gz service`) |

두 값은 `run_all.sh` 가 직접 넣는다. 미리 `export` 할 필요가 없다.

---

## 1. 설치 (처음 한 번)

강의 설치 절차를 따른 컴퓨터를 기준으로 한다.

| 쪽 | 필요한 것 |
|---|---|
| Windows | MATLAB **R2024b** + Simulink · Stateflow · ROS Toolbox, Git Bash (Git for Windows) |
| WSL `Ubuntu-22.04` | ROS 2 Humble, Gazebo (gz sim 7) + `ros_gz`, Python 3.10 |
| WSL `~/Capstone-Design` | 강의 저장소. 월드 `haeyangnuri` 와 배 URDF 를 만드는 스크립트가 여기 있다 (수정하지 않고 부르기만 함) |

```bash
# WSL — 강의 저장소 (이미 있으면 git pull)
git clone https://github.com/wkyouncnu/Capstone-Design ~/Capstone-Design

# WSL — 파이썬 패키지
sudo apt install ros-humble-cv-bridge ros-humble-sensor-msgs-py   # 강의 설치에 들어 있으면 건너뜀
pip3 install --user -r requirements.txt                           # numpy<2 · opencv-python · onnxruntime
```

- **clone 위치:** Windows 쪽 폴더에 clone 한다 (예: `C:\work\`). 경로에 한글이나 공백이 있어도 된다.
- **MATLAB ROS 2 설정:** ROS Toolbox 의 Domain ID 를 **7** 로 둔다 (강의 설정과 같음). 값이 다르면 Run 할 때 `tp_init` 이 알려 주고 멈춘다.
- **확인:** `run_all.sh` 가 띄우기 전에 [`tools/preflight.sh`](tools/preflight.sh) 로 위 항목을 확인한다. 빠진 것이 있으면 무엇을 설치할지 알려 주고 멈춘다.

다른 자리에 둔 경우 아래 환경변수로 바꾼다.

| 환경변수 | 기본값 | 뜻 |
|---|---|---|
| `TP_WSL_DISTRO` | `Ubuntu-22.04` | WSL 배포판 이름 (Git Bash · MATLAB 에서 `wsl.exe -d` 에 씀) |
| `CAPSTONE_DIR` | `$HOME/Capstone-Design` | 강의 저장소 (WSL 경로) |
| `TP_COURSE_DIR` | (WSL 의 위 경로) | 모델을 **다시 지을 때만**: Windows 에서 본 `1_2026-2학기_강의자료` 폴더 |

---

## 2. 실행

### 2-1. `run_all.sh` 가 띄우는 것 (WSL)

| 무엇 | 파일 | 하는 일 |
|---|---|---|
| 월드 + 배 | 강의 `TP_haeyang/run_haeyang.sh lite gui` | `haeyangnuri` + WAM-V (3 추진기 · 3D 라이다 · 카메라) |
| 라이다 띠 스캔 | [`ros/tp_perception/cloud_band_scan.py`](ros/tp_perception/cloud_band_scan.py) | 점군 → 수면 위 높이 띠의 가상 LaserScan |
| 도킹 표식 | [`ros/tp_perception/placard_judge.py`](ros/tp_perception/placard_judge.py) | 지정 색 + 모양 표식의 방위 |
| 탐색 부표 색 | [`ros/tp_perception/search_color.py`](ros/tp_perception/search_color.py) | 가장 큰 부표의 색 · 방위 |
| 장애물 회피 | [`ros/tp_avoid/obs_avoid.py`](ros/tp_avoid/obs_avoid.py) | VFH 지령 (모드 12 에서만) |
| RL 지령 | [`rl/rl_pilot.py`](rl/rl_pilot.py) + [`rl/models/*.onnx`](rl/models) | 게이트 · 도킹 정책 → 속도 · 선회율 지령 |
| 접촉 기록 | [`tools/rec_contacts.py`](tools/rec_contacts.py) | 가제보 접촉 → `contacts.csv` |
| 보기 창 2 개 | `cam_view.py` · `avoid_view.py` | 카메라 인식 · 회피기 지도 (보기 전용) |

- **로그:** WSL `/tmp/tp_run/<시각>/` 에 노드 로그 · 판정 csv · `contacts.csv` 가 남는다.
- **보기 창 끄기:** `CAM_VIEW=0 AVOID_VIEW=0 bash run_all.sh`

### 2-2. Simulink

```matlab
>> setup                      % 경로 + 파라미터 (tp_params)
>> open_system('TP_vrx')      % 가제보 연동 — Run (▶)
>> open_system('TP_offline')  % 가제보 없이 운동모델로 — 같은 판단 · 제어
```

Run 을 누르면 `tp_init` 이 차례로 한다.
1. 도메인 7 과 토픽을 확인한다.
2. 배를 출발선으로 순간이동한다 (약 11 초).
3. RTF 를 재서 페이싱을 맞춘다.

끝나면 `tp_stop` 이 추력을 0 으로 돌리고 판정(`tp_eval`)을 찍는다.

### 2-3. GCS 창 (Run 하면 자동으로 뜸)

모델의 `GCS` 상자가 로그 줄을 받아 [`simulink/tp_gcs.m`](simulink/tp_gcs.m) 로 그린다. **모니터링 전용**이다 — 버튼 · 키 · 지도 클릭이 없고, 상자의 출력은 어디에도 이어지지 않는다 (규정 4.2(12)).

| 자리 | 보여 주는 것 | 요구 |
|---|---|---|
| 맨 위 띠 | 현재 모드 — Stateflow 상태 이름 그대로 (`모드 7 SearchRed`) · **RL 표시** (RL 정책이 배를 모는 동안 주황 `RL 사용 중 · 게이트/도킹 정책`, 감시가 넘기면 `RL 넘김`) · 지령 쪽 · 경과 시간 | D3 |
| 왼쪽 아래 | **지금 도는 로직** — 판단 (Stateflow 목표와 다음 모드로 넘어가는 조건) · 유도 (RL 정책 지령 값 / LOS / 로이터 / 위치제어 / VFH) · 제어 (Simulink PID → 추력배분) · 인지 (쓰는 ROS 노드) · 진행 (위치유지 초 · 선회 바퀴 · 베이 확정) | 설명 |
| 왼쪽 | 위성지도 (GPS 위경도) 위 노랑 항적 · 선체 (실제 선수각으로 돎, 색 = 지령 쪽: 주황 RL · 자홍 회피기 · 초록 위치제어 · 하늘 LOS) · 빨강 선수방향선, 코스 (게이트 · WP · 도크 · 탐색 부표 · 장애물 구간) | D1 · D2 |
| 오른쪽 | 실시간 플롯 — D4 ψ vs ψref · D5 u vs u_cmd · D6 v vs v_cmd · D7 x·y vs 목표. 제목에 주행 중 RMS 와 기준 충족 여부 | D4 ~ D7 |

- RMS 정의는 [`simulink/tp_rms.m`](simulink/tp_rms.m) 하나이다. 끝난 뒤 `tp_eval` 이 찍는 값과 화면 값이 같다.
- 위성지도는 Mapping Toolbox 와 인터넷이 필요하다. 타일을 못 받으면 지형도 → 바탕 없음으로 넘어가고, 항적 · 모드 · 플롯은 그대로 돈다.
- 끄려면 설정 블록의 `GCS 창` 을 끈다. 그리는 간격은 `tp_params` 의 `gcs_every` (기본 0.5 s) 이다.

**설정 블록** — 모델 맨 위 `설정` 블록을 더블클릭해 바꾼다.

| 항목 | 기본값 | 선택 |
|---|---|---|
| 도킹 베이 | 3 동쪽 — 빨강 삼각형 | 1 서쪽 파랑 네모 · 2 가운데 초록 원형 |
| 시작 구간 | 1 처음부터 | 2 장애물부터 |
| 실행 시간 | 500 s | |
| RL 게이트 · 도킹 | 켬 | 끔 |
| 장애물 회피기 | 켬 | 끔 |

MATLAB 에서 바꾸려면 `set_param('TP_vrx/설정', 'dock_bay', '1 서쪽 — 파랑 네모')` 처럼 한다 ([`simulink/tp_settings.m`](simulink/tp_settings.m)).

---

## 3. 결과 확인

1. **MATLAB 명령 창:** 판정 표가 찍힌다 ([`simulink/tp_eval.m`](simulink/tp_eval.m)) — 모드 전이 시각 · 게이트 6 쌍 통과 · 위치유지 · 도킹 베이 · 탐색 선회 방향과 바퀴 · RL 사용률 · 부표 여유.
2. **`results/`:** 같은 내용이 `<모델>_play_<시각>.{png,csv,mat}` 으로 남는다.
3. **접촉:** WSL `/tmp/tp_run/<시각>/contacts.csv` 를 본다. 비어 있으면 접촉 0 이다.

기준 주행 (2026-12-04, 처음부터 끝까지 한 번, 녹화본):

| 항목 | 결과 |
|---|---|
| 게이트 | 6 / 6 순서대로 (게이트 끝 78.8 s) |
| 위치유지 WP1 · WP2 | 성공 (97.1 s · 338.4 s) |
| 도킹 | 베이 3 (빨강 삼각형), 옆벽 여유 0.68 m |
| 탐색 | 빨강 · 초록 시계 · 노랑 반시계, 3 / 3 |
| 장애물 | 최소 여유 1.13 m, 회피기 사용 100 % |
| 종료 게이트 | 406.8 s |
| 접촉 | 0 |
| 실시간 플롯 RMS | 헤딩 0.98° · 전진속도 0.071 m/s · 횡속도 (도킹) 0.027 m/s · 위치 (위치유지) 0.70 m |

---

## 3-1. 가산 F4 — 강화학습

게이트 · 도킹을 Unity ML-Agents 로 학습한 정책 (ONNX) 이 몬다. **학습 곡선과 고전 제어 (LOS · 위치제어) 비교표**는 [`docs/f4/README.md`](docs/f4/README.md) 에 있다.

| 항목 (가제보 3 판씩 평균) | RL | 고전 |
|---|---|---|
| 게이트 통과 · 도킹 성공 · 접촉 | 6/6 · 3/3 · 0 | 6/6 · 3/3 · 0 |
| 게이트 시간 · 부표 최소 여유 · 선회율 RMS | 57.4 s · 0.49 m · 3.4 °/s | 48.2 s · 1.22 m · 6.5 °/s |
| 도킹 시간 · 옆벽 최소 여유 | 37.3 s · 0.65 m | 44.2 s · 1.02 m |

![학습 곡선](docs/f4/learning_curves.png)

---

## 4. 저장소 구조

```
setup.m              경로 + 파라미터 (제출물 2)
run_all.sh           월드 · 배 · 인지 노드 한 번에 (제출물 4)
stop.sh              모두 끄기, gz sim 까지 (제출물 5)
requirements.txt     WSL 파이썬 패키지
simulink/            TP_vrx.slx · TP_offline.slx + 생성 · 설정 스크립트 (제출물 1)
  build_tp_lecture.m   강의 W08 · W09 모델에서 두 모델을 다시 짓는다
  tp_params.m          모든 파라미터 (코스 좌표 · 게인 · 모드)
  tp_init.m · tp_stop.m · tp_eval.m · tp_run.m · tp_settings.m
  tp_gcs.m · tp_rms.m     GCS 창 (위성지도 · 모드 · 실시간 플롯) · RMS 정의
  tp_wsl.m · tp_course.m   WSL 호출 · 강의 저장소 찾기 (경로를 박지 않음)
ros/                 ROS 2 인지 · 회피 노드 (제출물 3) — ros/README.md
rl/                  RL 지령 노드 + 정책 ONNX (Unity ML-Agents 로 학습)
tools/               실행 보조 (tp_env.sh · preflight.sh · p3_side.sh · teleport_start.sh) 와 개발 중 실험 스크립트
docs/simulink/       Simulink 화면 캡처 (제출물 7) — tools/snap_simulink.m 으로 다시 만듦
docs/report/         보고서 (hwp · pdf) · 발표 자료 (pptx) (제출물 12)
docs/f4/             가산 F4 — 학습 곡선 · RL 대 고전 제어 비교 (tools/f4_curves.py · f4_compare.sh · f4_table.py)
docs/evidence/       구간별 실험 기록 (판정 로그 · 그림)
```

---

## 5. 제출물 (요구조건 8-1)

| 번호 | 제출물 | 자리 |
|---|---|---|
| 1 | Simulink · Stateflow 모델 + 생성 스크립트 | [`simulink/TP_vrx.slx`](simulink/TP_vrx.slx) · [`simulink/TP_offline.slx`](simulink/TP_offline.slx) · [`simulink/build_tp_lecture.m`](simulink/build_tp_lecture.m) |
| 2 | 모델 준비 스크립트 | [`setup.m`](setup.m) |
| 3 | ROS 2 인지 패키지 | [`ros/`](ros) + [`ros/README.md`](ros/README.md) |
| 4 | 실행 스크립트 | [`run_all.sh`](run_all.sh) |
| 5 | 종료 스크립트 | [`stop.sh`](stop.sh) |
| 6 | README | 이 파일 |
| 7 | Simulink 화면 캡처 | [`docs/simulink/`](docs/simulink) — 최상위 · 유도 · 미션 · Stateflow · 제어 (위치 · 헤딩/속도) · 추력배분 · GCS |
| 8 | GCS | [`simulink/tp_gcs.m`](simulink/tp_gcs.m) + 모델 `GCS` 상자 (Run 하면 뜸) · 녹화는 Releases — `gcs_x1.mp4` |
| 9 | 연속 완주 녹화 | Releases — `full_mission_x1.mp4` (원속) · `full_mission_x4.mp4` (4 배속) |
| 10 | 실시간 플롯 녹화 | GCS 창 오른쪽 네 칸 — Releases `gcs_x1.mp4` |
| 11 | 반복 시행 집계표 | (준비 중) |
| 12 | 보고서 | [`docs/report/`](docs/report) |

---

## 6. 안 될 때

| 증상 | 확인할 것 |
|---|---|
| Run 하면 `토픽이 없다` | `run_all.sh` 창에 `VRX 준비됨` 이 나왔는가 · MATLAB ROS Domain ID 가 7 인가 |
| `순간이동 실패` 경고 | `run_all.sh` 로 띄웠는가 (`~/tp_tools/teleport_start.sh` 를 복사함). 배가 있던 자리에서 그대로 시작한다 |
| `[없음] python3 모듈 …` | `pip3 install --user -r requirements.txt` |
| numpy 오류 (`_ARRAY_API`) | numpy 2.x 가 깔림 → `pip3 install --user 'numpy<2'` |
| 끈 뒤에도 느림 | `bash stop.sh` 를 한 번 더. 마지막 줄 `남은 것 없음` 을 확인 |
