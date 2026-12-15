# 텀프로젝트 — WAM-V 자율운항 (가제보 `haeyangnuri`, KABOAT 7 구간)

가제보 월드 `haeyangnuri` 에서 WAM-V 가 **출발 → 게이트 6 쌍 → 위치유지 WP1 → 도킹 → 부표 탐색 3 개 → 위치유지 WP2 → 장애물 회피 → 종료 게이트**를 한 번에 돈다.

- **판단** — Stateflow 차트 하나 (`TP_vrx/Mission/MissionFSM`, 모드 13 개)
- **유도 · 제어 · 추력배분** — Simulink (선미 2 + 선수 1 추진기)
- **인지** — ROS 2 파이썬 노드: 카메라 OpenCV, 라이다 점군 띠 스캔
- **게이트 · 도킹** — RL 정책 (ONNX) 이 지령(속도 · 선회율)만 내고, PID 와 배분은 Simulink 가 한다
- **도킹 마무리** — RL 이 베이 앞까지 몰면 위치제어가 서향으로 돌려 **순수 옆걸음**으로 넣고 뺀다 (B3)
- **가산 (켜야 돎)** — F1 LLM 임무 지시 · F2 VLM 표식 판정 (`AI=1`, Gemini API, [`docs/f1`](docs/f1/README.md) · [`docs/f2`](docs/f2/README.md)) · F3 음성 명령 (`VOICE=1`, [`docs/f3`](docs/f3/README.md)) · F4 강화학습 ([`docs/f4`](docs/f4/README.md))
- **장애물** — VFH 회피기가 지령만 낸다

---

## 자체 채점 (요구조건 4 장 점수표 기준)

근거: 반복 시행 유효 5 판 ([`docs/runs/`](docs/runs/README.md)) · 이 저장소. E3 (발표) 는 만점으로 가정.

| 항목 | 배점 | 획득 |
|---|---|---|
| A1 항로추종 | 6 | 6 |
| A2 위치유지 WP1 | 4 | 4 |
| A3 위치유지 WP2 | 4 | 4 |
| A4 도킹 | 8 | 8 |
| A5 탐색 3색 선회 | 9 | 9 |
| A6 장애물회피 | 9 | 9 |
| B1 전 임무 완주 | 8 | 8 |
| B2 3색 선회 전부 | 4 | 4 |
| B3 순수 옆걸음 도킹 | 6 | 6 |
| B4 제한시간 | 2 | 2 |
| C1 Stateflow 미션판단 | 6 | 6 |
| C2 제어기는 Simulink | 5 | 5 |
| C3 3추진기 | 3 | 3 |
| D1 위성지도 항적 | 4 | 4 |
| D2 선수방향 표시 | 2 | 2 |
| D3 현재 모드 표시 | 2 | 2 |
| D4 헤딩 플롯 | 2 | 2 |
| D5 전진속도 플롯 | 2 | 2 |
| D6 횡속도 플롯 | 2 | 2 |
| D7 위치 플롯 | 2 | 2 |
| E1 GitHub 저장소 | 4 | 4 |
| E2 그대로 재현 | 3 | 3 |
| E3 최종 발표 | 3 | 3 |
| **기본 소계** | **100** | **100** |
| F1 LLM | 15 | 15 |
| F2 VLM | 15 | 15 |
| F3 음성 | 10 | 10 |
| F4 강화학습 | 10 | 10 |
| **가산 소계** | **50** | **50** |
| **총점** | **150** | **150** |

---

## 0. 채점자용 — 두 줄 + Run

```bash
git clone https://github.com/wkd9520/capstone-termproject-wamv.git && cd capstone-termproject-wamv
bash run_all.sh            # 월드 · 배 · 인지 노드 (Git Bash 또는 WSL 터미널)
```

1. `VRX 준비됨` 이 나오면 MATLAB R2024b 에서 이 폴더로 가서 `>> setup` 을 친다.
2. `TP_vrx` 를 열고 **Run (▶)** 을 누른다.
3. 끌 때는 `run_all.sh` 창에서 **Ctrl+C**, 또는 다른 창에서 `bash stop.sh` 를 친다. `gz sim` 까지 꺼진다.

가산 LLM · VLM · 음성은 **기본으로 꺼져 있다.** 위 두 줄은 API 키 · 모델 없이 그대로 돈다. 켜는 법은 [3-2](#3-2-가산-f1--llm-임무-지시) · [3-3](#3-3-가산-f2--vlm-표식-판정) · [3-4 절](#3-4-가산-f3--음성-명령).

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
| 도킹 표식 (가산 F2, `AI=1` 일 때만) | [`ros/tp_perception/vlm_judge.py`](ros/tp_perception/vlm_judge.py) + Gemini API | 베이를 고르는 모드 2 · 3 에서 VLM 이 표식 판정 |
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
| 도킹 옆걸음 마무리 | 켬 | 끔 = 전진 접안 (RL 이 베이 안까지) |
| 장애물 회피기 | 켬 | 끔 |
| 가산 F1 — LLM 임무 지시 · 지시문 | 끔 | 켬 (`AI=1 bash run_all.sh` 일 때) |

MATLAB 에서 바꾸려면 `set_param('TP_vrx/설정', 'dock_bay', '1 서쪽 — 파랑 네모')` 처럼 한다 ([`simulink/tp_settings.m`](simulink/tp_settings.m)).

---

## 3. 결과 확인

1. **MATLAB 명령 창:** 판정 표가 찍힌다 ([`simulink/tp_eval.m`](simulink/tp_eval.m)) — 모드 전이 시각 · 게이트 6 쌍 통과 · 위치유지 · 도킹 베이 · 탐색 선회 방향과 바퀴 · RL 사용률 · 부표 여유.
2. **`results/`:** 같은 내용이 `<모델>_play_<시각>.{png,csv,mat}` 으로 남는다.
3. **접촉:** WSL `/tmp/tp_run/<시각>/contacts.csv` 를 본다. 비어 있으면 접촉 0 이다.

**반복 시행 (제출물 11, 2026-12-09):** 이 저장소를 그대로 써서 위 길 (`run_all.sh` → `setup` → Run, 설정 기본값) 로 가제보 전 구간 6 판. **유효 5 판 모두 완주 · 접촉 0.** 1 판은 k 1.145 로 무효 (위치 튐). 판별 표 · 판정 원문 · 항적은 [`docs/runs/`](docs/runs/README.md).

| 항목 (유효 5 판) | 결과 |
|---|---|
| 게이트 | 6 / 6 순서대로 (5 판 모두) |
| 위치유지 WP1 · WP2 | 성공 (71.9 ± 5.6 s · 331.2 ± 6.3 s) |
| 도킹 | 베이 3 (빨강 삼각형) 5 / 5, 옆벽 여유 1.49 ~ 1.52 m · B3 6 / 6 |
| 탐색 | 빨강 · 초록 시계 · 노랑 반시계, 3 / 3 (5 판 모두) |
| 장애물 | 최소 여유 1.07 ~ 1.31 m, 회피기 사용 100 % |
| 종료 게이트 | 399.5 ± 6.5 s |
| 접촉 | 0 (5 판 모두) |
| 실시간 플롯 RMS | 헤딩 0.80° · 전진속도 0.053 m/s · 횡속도 (도킹) 0.053 m/s · 위치 (위치유지) 0.69 m |
| 동기 점검 k | 1.007 ± 0.004 (0.9 ~ 1.08) |

녹화: [Releases](https://github.com/wkd9520/capstone-termproject-wamv/releases/latest) — `full_mission_voice.mp4` (2026-12-15, 음성 · LLM · VLM 켠 판 — TTS 목소리로 임무 지시 · 시작 → 전 구간. 앞 17 s 음성 · LLM 카드는 원속, 주행은 4 배속, 1 분 54 초). 이 판: 게이트 6/6 · 베이 1 도킹 (여유 1.53 m) · 탐색 3/3 · 장애물 최소 여유 1.24 m · 종료 380.4 s · 접촉 0 · k 1.014 ([`docs/f3/runs/6_recording2`](docs/f3/runs/6_recording2)). 위 표의 5 판 (AI 끔) 영상은 Release 에서 이 영상으로 바꿨다.

**옆걸음 도킹 마무리 (B3, 2026-12-07)**
- **흐름:** RL 이 WP1 에서 베이 앞 (선체 중심 북 19.3, 선수가 입구선에서 약 0.75 m 앞) 까지 몬다. 위치제어가 북 19.8 에서 선수를 서향 (−90°) 으로 돌린다. 그다음 선수각을 묶은 채 0.4 m/s 옆걸음으로 베이 안 (북 26) 에 들어가 멈추고, 같은 길을 옆걸음으로 나온다.
- **판정:** [`tp_eval`](simulink/tp_eval.m) 4-1 절이 B3 를 판정한다. D6 은 옆걸음 단계만 본다 ([`tp_rms`](simulink/tp_rms.m)).
- **결과:** 가제보 7 판 (판마다 새 가제보) 이 모두 완주 · 접촉 0 · **B3 6/6** 이었다.

| 판 | 베이 | 자세오차 최대 | 최대 \|u\| | \|v\| > 0.3 연속 | D6 횡속도 RMS | 옆벽 여유 | 종료 |
|---|---|---|---|---|---|---|---|
| 1 (선회점 18.5) | 3 | 0.04° | 0.050 m/s | 16.6 s | 0.057 m/s | 1.52 m | 409.6 s |
| 2 | 3 | 0.65° | 0.057 | 13.3 s | 0.058 | 1.52 m | 405.5 s |
| 3 | 3 | 0.73° | 0.074 | 13.2 s | 0.059 | 1.53 m | 401.5 s |
| 4 (LLM 지시) | 2 | 0.67° | 0.050 | 13.2 s | 0.060 | 1.54 m | 389.9 s |
| 5 (LLM 지시) | 1 | 0.73° | 0.055 | 13.2 s | 0.058 | 1.52 m | 380.4 s |
| 기준 | | ≤ 5° | ≤ 0.25 | ≥ 2 s | ≤ 0.15 | | ≤ 450 s (7 분 30 초) |

- **표에 없는 두 판:** LLM 지시로 돈 판이 두 판 더 있었고, 그중 하나는 GPS 손실로 k 1.087 이라 무효이다 ([`docs/f1`](docs/f1/README.md) 3 절). 다른 하나 (베이 1) 도 B3 6/6 이었다.

---

## 3-1. 가산 F4 — 강화학습

게이트 · 도킹을 Unity ML-Agents 로 학습한 정책 (ONNX) 이 몬다. **학습 곡선과 고전 제어 (LOS · 위치제어) 비교표**는 [`docs/f4/README.md`](docs/f4/README.md) 에 있다.

| 항목 (가제보 3 판씩 평균) | RL | 고전 |
|---|---|---|
| 게이트 통과 · 도킹 성공 · 접촉 | 6/6 · 3/3 · 0 | 6/6 · 3/3 · 0 |
| 게이트 시간 · 부표 최소 여유 · 선회율 RMS | 57.4 s · 0.49 m · 3.4 °/s | 48.2 s · 1.22 m · 6.5 °/s |
| 도킹 시간 · 옆벽 최소 여유 | 37.3 s · 0.65 m | 44.2 s · 1.02 m |

![학습 곡선](docs/f4/learning_curves.png)

- **비교 조건:** 위 도킹 비교는 RL 이 베이 안까지 모는 **전진 접안**으로 쟀다. 최종 설정은 옆걸음 마무리이고, 이때 RL 은 베이 앞까지만 몬다 (Dock 시간의 약 34 %).

---

## 3-2. 가산 F1 — LLM 임무 지시

출발 전에 자연어 지시 하나를 LLM (Gemini API `gemini-3.5-flash-lite`, 무료 등급 — 2026-12-15 로컬 Ollama 에서 바꿈) 이 해석한다.
- **바꾸는 값:** 도킹 표식 (→ 목표 베이 · 정지점) · 시작 구간 (→ Stateflow 시작 상태) · 탐색 선회 방향.
- **도킹 표식:** 색이나 모양 하나만 지시해도 (예: "도킹은 초록"), 이 월드에 그런 표식이 하나뿐이면 나머지를 채운다.
- **탐색 방향 (프롬프트 v3):** 지시가 있으면 지시를 따른다 (예: "선회는 전부 반시계"). 규정 5.2(6) 과 다르면 경고를 낸다 — 그 색의 채점 방향 점수를 잃는다. 지시가 없으면 규정대로 (빨강 · 초록 시계, 노랑 반시계).
- **실패하면:** (키 · 인터넷 없음 · 무료 한도 · 늦음 · 깨진 답) 아무것도 바꾸지 않는다 — 설정 블록 값 그대로 + 경고.
- **자세히:** [`docs/f1/README.md`](docs/f1/README.md)

```bash
#  한 번 — https://aistudio.google.com/apikey 또는 Google Cloud 콘솔에서 Gemini API 키 (무료) →
#  tools/ai/gemini.env 에 GEMINI_API_KEY=키 한 줄 (.gitignore — 저장소에 안 올라감)
bash tools/ai/setup_ai.sh    # 키로 Gemini 에 닿는지 확인
AI=1 bash run_all.sh         # 설정 블록 'LLM 임무 지시' 켜고 지시문 → Run
```

| 지시문 해석 (3 판) | 규칙 파서 (안 씀) | Gemini (씀, 프롬프트 v3) |
|---|---|---|
| 시험 30 문장 완전 일치 (정답은 v1 기준) | 24 | **26** |
| 따로 둔 10 문장 (프롬프트 고치기 전에 적음) | **8** | 7 |
| 엉뚱한 표식을 목표로 냄 (위험, 정답 v1 기준) | 4 번 ("A 말고 B" → A) | 2 번 (둘 다 "도킹은 빨강" 처럼 색만 → 말한 색을 씀, v3 의도) |
| 경고해야 할 때 경고 | 6 / 8 | **8 / 8** |
| API 실패 | — | 0 / 120 |

정답 표는 v1 (규정과 다른 탐색 지시는 규정으로 덮음) 기준이다. Gemini 가 "틀린" 7 개 중 6 개는 v3 가 일부러 다르게 하는 것 (지시대로 돎 + 경고 · 색만 말하면 채움) 이고, 진짜 틀림 1 개 (35 번 고쳐 말하기) 는 null — 안전한 쪽이다 ([`docs/f1`](docs/f1/README.md) 0 절). 로컬 Ollama 7b (v1) 때는 27 · 10 · 0 번이었다.
프롬프트–출력 로그는 [`docs/f1/eval/`](docs/f1/eval) (시험) 와 [`docs/f1/llm_mission_runs.jsonl`](docs/f1/llm_mission_runs.jsonl) (가제보 실행) 에 있다.

---

## 3-3. 가산 F2 — VLM 표식 판정

도킹 베이를 고르는 순간 (모드 2 · 3) 에 도크 표식의 색 · 모양을 VLM (Gemini API `gemini-3.5-flash-lite` — 2026-12-15 로컬 Ollama 에서 바꿈) 이 판정한다.
- **노드:** [`ros/tp_perception/vlm_judge.py`](ros/tp_perception/vlm_judge.py)
- **토픽:** OpenCV 노드와 같은 토픽 · 같은 꼴로 내므로 Simulink 는 그대로다.
- **확정하면:** VLM 이 같은 표식을 2 번 이어 보면 확정하고 더 부르지 않는다 (한 판 많아야 12 번).
- **실패하면:** (키 · 인터넷 없음 · 무료 한도 · 10 s 초과) 같은 화면을 OpenCV 로 판정한다.
- **선수 돌림 보정 (2026-12-15):** 답은 2 ~ 8 s 전 화면의 방위인데 그동안 배는 WP1 에서 선수를 돌린다. 찍을 때 IMU 선수각을 들고 있다가 **방위 = 사진 방위 + (지금 선수각 − 찍을 때 선수각)** 으로 고쳐 낸다 (이어 보기 비교도 같은 식). 카메라 창의 VLM 상자도 같은 각만큼 옮기고, 지금 화면의 같은 색 OpenCV 표식에 붙여 그린다 — 전에는 상자가 옛 자리에 남아 버벅여 보였다.
- **보기:** 카메라 창 (`cam_view`) 에 VLM 이 본 표식 (자홍 꺾쇠 상자) · 묻는 중 (훑는 줄 · 깜빡 테두리) · 확정 (초록 테두리) 이 그려진다 ([`docs/f2`](docs/f2/README.md) 5 절). 로그는 실행 폴더의 `vlm.log` · `vlm.csv` (`src` 칸 vlm / opencv).
- **자세히:** [`docs/f2/README.md`](docs/f2/README.md)

```bash
bash tools/ai/setup_ai.sh    # 한 번 — 키 확인 (위 F1 과 같은 키)
AI=1 bash run_all.sh         # vlm_judge 가 뜸 → MATLAB 에서 Run
```

| 가제보 화면 80 장 (정답 = 월드 좌표) | OpenCV (기존 노드) | Gemini (씀) |
|---|---|---|
| 도크 표식 찾음 (색 + 모양 + 방위 ±4°) | 69 % | **94 %** |
| 거짓 양성 | 50 | **7** |
| 탐색 부표 색 | **91 %** | 84 % (그래서 부표는 OpenCV 그대로) |
| 한 장 시간 | 0.00 s | 2.7 s (주행 제한 10 s) |

로컬 Ollama 7b 때는 91 % · 7 · 78 % 였고, 가제보 전 구간 (VLM 이 베이를 고름) 3 판이 모두 지정 베이를 골라 유효 완주했다 ([`docs/f2`](docs/f2/README.md) 3 절). Gemini 로는 가제보 한 판 (F3 음성 판, 2026-12-15): 3 번 물어 3 번 모두 VLM 이 답해 지정 베이 2 를 확정 · 유효 완주 · 접촉 0 ([`docs/f3`](docs/f3/README.md) 4 절). 선수 돌림 보정 뒤 한 판 (도킹까지): 2.4 · 2.7 s 두 번에 베이 3 확정 · 도킹 성공 (여유 1.55 m) · k 1.024 ([`docs/f2`](docs/f2/README.md) 0 절).

---

## 3-4. 가산 F3 — 음성 명령

MATLAB 창 「TP 음성」 의 버튼을 누르고 말한다. 시작 · 중단 · 비상정지는 Simulink 의 **실행 · 정지 · 일시정지 버튼**과 같고, 임무 지시 ("도킹은 초록 원") 는 설정 블록 'LLM 임무 지시' 칸에 들어가 F1 이 해석한다 (출발 전만).
- **인식:** 로컬 faster-whisper `small` (WSL CPU, 인터넷 필요 없음) → 낱말 규칙 (LLM 안 씀 — 멈춤은 빨라야 함). 버튼을 뗀 뒤 약 2 s.
- **안전 동작:** 서버가 없거나 확신이 낮거나 명령 낱말이 없으면 **아무것도 안 함**. 단 멈춤 낱말은 확신이 낮아도 멈춤. 비상정지 = 그 판 끝 (말로 이어가지 않음). 정지 · 일시정지 때 추력 0.
- **가제보 (TTS 목소리로만 몬 판, LLM · VLM 켬):** 임무 지시 → 시작 → 유효 완주 · 접촉 0 · k 1.023. 비상정지 → 일시정지 · 속력 0 · "시작 · 계속" 거절 · 중단 ([`docs/f3`](docs/f3/README.md) 4 절).
- **자세히:** [`docs/f3/README.md`](docs/f3/README.md)

```bash
bash tools/ai/setup_stt.sh   # 한 번 — WSL ~/tp_venv_stt 에 faster-whisper 1.2.1 + 모델 small
VOICE=1 bash run_all.sh      # 음성 인식 서버까지 → MATLAB >> tp_voice
```

| 시험 30 문장 (TTS 보통 · 빠르게) | 타자 (안 씀) | 음성 (씀) |
|---|---|---|
| 판정 맞음 | 30 / 30 | **29 / 30 · 29 / 30** |
| 틀림 | — | "스톱" → "시작" (비상정지 중에는 말로 이어가지 않음) |
| 명령까지 시간 | 치는 시간 | 약 2.1 s |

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
  tp_llm.m                가산 F1 — 출발 전 LLM 임무 지시 (llm_on 일 때만)
  tp_voice.m · tp_voice_intent.m   가산 F3 — 「TP 음성」 창 · 들은 글 → 명령 규칙
  tp_zero_thrust.m        정지 · 일시정지 때 추력 0 (Gazebo 추진기는 마지막 값을 들고 있음)
  tp_wsl.m · tp_course.m   WSL 호출 · 강의 저장소 찾기 (경로를 박지 않음)
ros/                 ROS 2 인지 · 회피 노드 (제출물 3) — ros/README.md
rl/                  RL 지령 노드 + 정책 ONNX (Unity ML-Agents 로 학습)
tools/               실행 보조 (tp_env.sh · preflight.sh · p3_side.sh · teleport_start.sh) 와 개발 중 실험 스크립트
docs/simulink/       Simulink 화면 캡처 (제출물 7) — tools/snap_simulink.m 으로 다시 만듦
docs/f4/             가산 F4 — 학습 곡선 · RL 대 고전 제어 비교 (tools/f4_curves.py · f4_compare.sh · f4_table.py)
docs/f1/             가산 F1 — LLM 대 규칙 파서 비교 · 프롬프트–출력 로그
docs/f2/             가산 F2 — VLM 대 OpenCV 비교 (데이터셋 80 장 · 정답 · 원출력) · 가제보 판 로그 · 부하 측정
tools/ai/            가산 F1 · F2 — gemini.py (API) · llm_mission.py · llm_eval.py · vlm_capture.py · vlm_eval.py · setup_ai.sh · ai_up.sh (AI=1)
                     가산 F3 — stt_server.py · stt_up.sh (VOICE=1) · setup_stt.sh · voice_testset.tsv · voice_tts.ps1
docs/f3/             가산 F3 — 음성 대 타자 비교 (TTS 30 문장 × 2 벌)
docs/runs/           반복 시행 집계표 (제출물 11) — 판별 판정 원문 · 항적 · 접촉 기록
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
| 8 | GCS | [`simulink/tp_gcs.m`](simulink/tp_gcs.m) + 모델 `GCS` 상자 (Run 하면 뜸) · 녹화는 [Releases](https://github.com/wkd9520/capstone-termproject-wamv/releases/latest) — `full_mission_voice.mp4` 오른쪽 아래 칸 |
| 9 | 연속 완주 녹화 | [Releases](https://github.com/wkd9520/capstone-termproject-wamv/releases/latest) — `full_mission_voice.mp4` (전 구간 한 판, 주행 4 배속) |
| 10 | 실시간 플롯 녹화 | GCS 창 오른쪽 네 칸 — [Releases](https://github.com/wkd9520/capstone-termproject-wamv/releases/latest) `full_mission_voice.mp4` 오른쪽 아래 칸 |
| 11 | 반복 시행 집계표 | [`docs/runs/`](docs/runs/README.md) — 가제보 전 구간 6 판 (유효 5 판 모두 완주 · 접촉 0) |

---

## 6. 안 될 때

| 증상 | 확인할 것 |
|---|---|
| Run 하면 `토픽이 없다` | `run_all.sh` 창에 `VRX 준비됨` 이 나왔는가 · MATLAB ROS Domain ID 가 7 인가 |
| `순간이동 실패` 경고 | `run_all.sh` 로 띄웠는가 (`~/tp_tools/teleport_start.sh` 를 복사함). 배가 있던 자리에서 그대로 시작한다 |
| `[없음] python3 모듈 …` | `pip3 install --user -r requirements.txt` |
| numpy 오류 (`_ARRAY_API`) | numpy 2.x 가 깔림 → `pip3 install --user 'numpy<2'` |
| 끈 뒤에도 느림 | `bash stop.sh` 를 한 번 더. 마지막 줄 `남은 것 없음` 을 확인 |
