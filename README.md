# Zishen ROS

GENISOM/智深(Zishen) **zsl-1w 4족로봇** + **Livox Mid-360S** LiDAR 를 IPC(미니PC)에서
ROS 2 로 구동하기 위한 스크립트 모음. **SLAM 매핑 · Nav2 자율주행(실시간 회피) · YOLO 객체인식**,
그리고 **기존 M20 기준 관제(管制) 시스템에 드롭인으로 붙이는 브리지**까지 포함한다.

> 로봇에서는 모든 파일이 `/opt/zsrobot/` 에 평면 배치되어 동작한다. 스크립트 내부 경로가
> `/opt/zsrobot/...` 절대경로이므로, 이 저장소는 그 디렉터리의 미러 + 문서다.
> (서드파티/대용량은 제외 — 아래 "저장소에 없는 것" 참조)

---

## 시스템 구성

```
[Windows PC] --(WiFi 192.168.0.x)--> [IPC: und@192.168.0.68] ← ROS 2 Humble 실행 본체
                                          ├── LiDAR  Livox Mid-360S (192.168.1.162)
                                          └── 4족로봇 온보드 (192.168.168.168)
```

- **미들웨어**: ROS 2 Humble + `rmw_zenoh_cpp` (Zenoh, 기본 DDS 아님), `ROS_DOMAIN_ID=89`
- **SLAM**: FAST-LIO  ·  **위치추정**: NDT_OMP localization  ·  **자율주행**: Nav2(navigo 포크)
- **제어 SDK**: genisom `mc_sdk_zsl_1w_py` (UDP 43988/43997)
- **TF 트리(표준 Nav2)**: `map →(map_to_odom)→ odom →(SDK 브리지)→ base_link →(static)→ livox_frame`

---

## 구성 요소

### 1. 로봇 제어
| 파일 | 역할 |
|---|---|
| `cmd_vel_bridge.py` | **핵심.** `/cmd_vel` → SDK `move()` (50Hz) + odom→base_link TF/`/odom` 발행. 관제 STAND/SIT·배터리 훅 포함 |
| `map_to_odom.py` | `map→odom` TF 발행 = T_map_base(localization) × inv(T_odom_base(SDK)) |
| `cmd_monitor.py` | MPPI 출력(`/cmd_vel_smoothed`) 로깅 디버그 |
| `robot_checkconnect / standup / liedown / stop / move_test .py` | 단발 동작 확인용 |

### 2. 자율주행 (SLAM · Nav2)
| 파일 | 역할 |
|---|---|
| `start_nav_system.sh` | 라우터→라이다→위치추정→map_to_odom→스캔변환→Nav2 일괄 기동 |
| `navigo_params_real.yaml` | Nav2 파라미터 (DiffDrive, 글로벌 obstacle_layer, inflation 0.6, MPPI 튜닝) |
| `rviz_nav.sh` / `rviz_localization.sh` | rviz 뷰 |
| `publish_2d_map.py` / `publish_viz_map.py` / `downsample_map.py` / `republish_map.sh` | 맵 시각화·변환 유틸 |

### 3. 인지 (YOLO)
| 파일 | 역할 |
|---|---|
| `yolo_live.py` | 로봇 RTSP → YOLO11n 실시간 객체인식 → 웹 MJPEG 스트림(:8090). 저지연 2스레드 구조 |
| `yolo_snapshot.py` | 한 프레임 인식 → 이미지 저장 |

> YOLO 의존성은 ROS 와 충돌하지 않도록 **격리 venv**(`/opt/zsrobot/yolo_venv`, 저장소 제외)에만 설치.
> 실행: `/opt/zsrobot/yolo_venv/bin/python yolo_live.py`

### 4. 관제 연동 브리지 (M20 호환)
기존 관제는 산매 **M20 기준**으로 개발됨. Zishen은 **M20인 척하는 어댑터 브리지**로 붙어,
관제 코드를 한 줄도 바꾸지 않고 또 하나의 로봇으로 동작한다.

| 파일 | 역할 |
|---|---|
| `zishen_receiver.py` | **브리지.** UDP 40000(action JSON) + 30000(M20 ASDU) ↔ Nav2/cmd_vel/TF/initialpose 변환 |
| `start_kanje_bridge.sh` | 제어 브리지 + 관제 브리지 일괄 기동 |
| `kanje_test_client.py` | 관제 없이 프로토콜 검증용 (Backend 흉내) |

관제(repo: `UND-Magbot/Control_Systme_UND`)는 2채널 사용 — 40000(단순 action), 30000(ASDU 직접).
브리지가 둘 다 수신. 기능별 지원/미지원 분류는 `docs/04_관제연동_기능분류.txt` 참조.

---

## 빠른 실행

### 자율주행
```bash
# 터미널1: 전체 시스템
bash /opt/zsrobot/start_nav_system.sh
# 터미널2: 제어 브리지 (로봇 일어섬)
python3 /opt/zsrobot/cmd_vel_bridge.py /cmd_vel_smoothed
# 터미널3: rviz → 2D Pose Estimate(위치잡기) → Nav2 Goal(목적지)
bash /opt/zsrobot/rviz_nav.sh
```

### 관제 연동
```bash
bash /opt/zsrobot/start_nav_system.sh          # 자율주행 스택
bash /opt/zsrobot/start_kanje_bridge.sh         # 제어 + 관제 브리지(UDP 40000/30000)
# 관제 Backend: RECEIVER_IP=IPC IP:40000, ROBOT_IP=IPC IP:30000
python3 /opt/zsrobot/kanje_test_client.py POSITION   # 검증
```

### YOLO 실시간
```bash
/opt/zsrobot/yolo_venv/bin/python /opt/zsrobot/yolo_live.py
# 브라우저: http://<IPC_IP>:8090
```

---

## 문서 (`docs/`)
- `zsRobot_설정정리.md` — 개발 환경 종합 정리
- `01_세팅정리.txt` — 설치/환경/복구 절차
- `02_매핑_Nav2_메뉴얼.txt` — SLAM 매핑 · Nav2 자율주행 실행법
- `04_관제연동_기능분류.txt` — 관제 기능별 Zishen 지원/미지원 분류
- `작업일지_2026-06-23.txt` — 작업일지

---

## 저장소에 없는 것 (별도 준비 필요)
- `genisom_l1_sdk/` — genisom 제공 SDK (서드파티). 로봇 벤더에서 받아 `/opt/zsrobot/`에 배치
- `zsrobot_ws/` — ROS 2 워크스페이스 (localization/navigo 등 genisom 포크 빌드)
- `yolo_venv/`, `yolo11n.pt` — YOLO 격리 venv·모델 (재생성/재다운로드)
- 맵 데이터(`~/.jszr/map/`), 대용량 pcd/pdf

## 의존성
ROS 2 Humble · `rmw_zenoh_cpp` · Nav2 · pointcloud_to_laserscan · Livox ROS driver2(Mid-360S) ·
ultralytics(YOLO, venv) · genisom zsl-1w SDK
