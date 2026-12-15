# ROS 2 인지 · 회피 노드 (제출물 3)

ROS 2 Humble 의 파이썬 노드들이다. 빌드할 것은 없고 `python3 파일.py` 로 바로 돈다. 보통은 저장소 맨 위 `run_all.sh` 가 한 번에 띄운다 (`tools/p3_side.sh`).

파이썬은 **인지와 지령까지만** 한다 (요구조건 C2). 헤딩 · 속도 PID, 추력배분, 모드 판단은 모두 Simulink 와 Stateflow 에 있다. 노드가 낸 값은 Simulink 의 구독 블록이 받는다.

| 노드 | 받는 토픽 | 내는 토픽 | Simulink 쪽 |
|---|---|---|---|
| `tp_perception/cloud_band_scan.py` — 3D 점군에서 수면 위 높이 띠만 잘라 가상 스캔으로 만듦 | `/wamv/sensors/lidars/lidar_wamv_sensor/points` · `/wamv/sensors/imu/imu/data` | `/tp/band_scan` (라이다 좌표) · `/tp/band_scan_level` (롤 · 피치 수평 보정) | (RL · 회피 노드가 씀) |
| `tp_perception/placard_judge.py` — 지정 색 + 모양 도킹 표식의 방위 · 고각 | 카메라 `image_raw` · `camera_info` · `/tp/dock/target` | `/tp/dock/placard` (Point: 찾음 · 방위 · 고각) | `PerceptSubscriber` → `Guidance/DockSel` (베이 선택) |
| `tp_perception/vlm_judge.py` — **가산 F2 (`AI=1` 일 때만)**: 모드 2 · 3 에서 도킹 표식을 VLM (Gemini API gemini-3.5-flash-lite, 2026-12-15 — 전에는 로컬 Ollama) 으로 판정, 늦거나 실패하면 같은 화면을 OpenCV 로 | 카메라 · `camera_info` · `/usv/mission/mode` · `/tp/dock/target` | `/tp/dock/placard` (placard_judge 와 같은 꼴 — 그 모드에서 placard_judge 는 `--quiet-modes 2,3` 로 쉼) · `/tp/vlm/view` (보기용 JSON: 상태 · VLM 상자) | 같음 |
| `tp_perception/search_color.py` — 가장 큰 부표 덩어리의 색 · 방위 · 면적 | 카메라 `image_raw` · `camera_info` | `/tp/search/blob` (Point: 색 코드 · 방위 · 면적) | `PerceptSubscriber` → `Guidance/SearchDir` (선회 방향) |
| `tp_avoid/obs_avoid.py` — VFH + 격자 기억 + 가상 경계벽. 계산은 `vfh_core.py` | `/tp/band_scan_level` · GPS · IMU · `/usv/mission/mode` · `/tp/avoid/umax` | `/vfh/command` (Twist) · `/vfh/oa_flag` (모드 12 에서만 참) · `/vfh/debug` | `AvoidSeam` (9 주차 이음새) |
| `tp_perception/cam_view.py` — 보기 전용 창: 카메라에 판정 상자 · 모드, `AI=1` 이면 VLM 상자 · 상태 | 카메라 · 판정 토픽 · 모드 · `/tp/vlm/view` | — | — |
| `tp_avoid/avoid_view.py` — 보기 전용 창: 회피기 지도 · 고른 방향 | `/vfh/debug` · 모드 | — | — |

RL 지령 노드 `rl/rl_pilot.py` 는 저장소의 `rl/` 에 있다. 모드 1 (게이트) · 4 (도킹) 에서 `/rl/command` 와 `/rl/active` 를 내고, Simulink `RlSeam` 이 받는다.

## 의존

- **ROS 2 Humble:** `rclpy` · `cv_bridge` · `sensor_msgs_py` · `ros_gz_interfaces` (apt)
- **pip:** `numpy<2` · `opencv-python` · `onnxruntime` (`requirements.txt`)
- **강의 저장소:** `placard_judge.py` 는 강의 제공 `TP_vrx_lite/tp_percep.py` 의 색 · 모양 함수를 **고치지 않고** 불러 쓴다. 위치는 `CAPSTONE_DIR` (기본 `~/Capstone-Design`) 이다.
- **ROS 도메인:** `ROS_DOMAIN_ID=7` — `run_all.sh` 가 넣는다.

## 따로 돌리기

```bash
source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=7
python3 ros/tp_perception/search_color.py --log /tmp/search_color.csv
python3 ros/tp_perception/placard_judge.py --color 빨강 --shape 삼각형
python3 ros/tp_avoid/obs_avoid.py --log /tmp/avoid
```

각 파일 맨 위 설명에 인자 · 판정 규칙 · 좌표 규약 (방위는 우현 +) 이 있다.
