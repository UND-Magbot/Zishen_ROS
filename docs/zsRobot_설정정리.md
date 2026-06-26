# zsRobot (GENISOM 4족로봇) 개발 환경 설정 정리

> 최종 정리: 2026-06-19
> GitHub org: https://github.com/zsibot (GENISOM AI / 중국 智深 Zhishen)

---

## 1. 시스템 구성 개요

```
[윈도우 PC] --(WiFi, 192.168.0.x 망)--> [IPC: und@192.168.0.68]  ← 메인, ROS2 여기서 실행
                                              ├── eno2(100M)  ── LiDAR (Livox Mid-360S, 192.168.1.162)
                                              └── enp3s0(1G)  ── 4족로봇 온보드보드 (192.168.168.168, SSH열림)
```

> ⚠️ **2026-06-19 실측으로 확정됨** — 문서 기존 가정(로봇 192.168.234.1)과 실제 배선이 다름. 실제값은 아래 §5 참조.

- **IPC(메인 컴퓨터)** 가 개발의 중심. LiDAR·SLAM·네비게이션·로봇 제어 노드가 전부 IPC에서 실행됨.
- 윈도우 PC에서 SSH로 원격 작업. (본격 편집은 VS Code **Remote-SSH** 권장 → 코드/빌드가 IPC에서 직접 실행)

---

## 2. 접속 정보

### IPC (메인 컴퓨터)
| 항목 | 값 |
|---|---|
| IP | `192.168.0.68` (WiFi 인터페이스 `wlo1`) |
| 계정 | `und` |
| 비밀번호 | `1234` |
| SSH 별칭 | `ssh zsrobot` (키 등록 완료 → 비번 불필요) |
| 호스트명 | `und-MINIPC-PL64` (미니PC) |
| OS / Arch | Ubuntu 22.04.5 LTS / x86_64 |

```bash
# 접속
ssh zsrobot
# 또는
ssh und@192.168.0.68     # 비번 1234
```

### 4족로봇 모션컨트롤러 (저수준 SDK 대상)
| 항목 | 값 |
|---|---|
| 기본 IP | `192.168.234.1` (SDK 기준, Wi-Fi/LAN) |
| 통신 포트 | `8082` |
| 프로토콜 | Protocol 1.2.0 |
| 제어 방식 | `genisom_robot_sdk` (C++, **ROS 무관**) |

```bash
# SDK 데모 실행 예시
./data 192.168.234.1 8082
```

---

## 3. GitHub 저장소 (zsibot / GENISOM AI)

| 저장소 | 언어 | 용도 |
|---|---|---|
| **genisom_roamerx_open** | C++ | **ROS2 Humble 네비게이션 스택** (SLAM·경로계획·자율주행) ← ROS 개발 핵심 |
| **genisom_robot_sdk** | C++ | 저수준 로봇 제어 SDK (M1 이상 플랫폼, ROS 무관, 192.168.234.1:8082) |
| genisom_l1_sdk | C | L1 "钢镚" 4족로봇 개발 키트 + 데모 |
| genisom_model | - | 로봇 URDF 모델 / 메쉬 |
| genisom_vln | Python | Vision-Language Navigation (LLM/VLM 기반 네비) |
| matrix / MATRiX_Python_SDK | Shell/Python | 시뮬레이션 플랫폼 (MuJoCo + Unreal Engine 5 + CARLA) |

---

## 4. ROS 2 (genisom_roamerx_open) 설정

| 항목 | 값 |
|---|---|
| ROS 버전 | **ROS 2 Humble Hawksbill** (Ubuntu 22.04) |
| 미들웨어(RMW) | **Zenoh** (`rmw_zenoh_cpp`) — ⚠️ 기본 DDS 아님 |
| ROS_DOMAIN_ID | `89` |
| SDK_CLIENT_IP | `127.0.0.1` (로컬 테스트 기준) |
| 빌드 | `./build.sh all` |
| 빌드 시스템 | colcon |

### 필수 환경변수
```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=89
export SDK_CLIENT_IP=127.0.0.1
```

### 설치 / 빌드 / 실행 절차
```bash
# 1) ROS2 Humble 설치 (apt 공식 저장소)  ※ 현재 IPC에 미설치 상태

# 2) 클론 + 의존성
git clone https://github.com/zsibot/genisom_roamerx_open.git
cd genisom_roamerx_open
chmod +x script/dep/install_all.sh
./script/dep/install_all.sh
sudo apt install -y ./robot-forward_0.2.6_amd64.deb

# 3) 빌드
source /opt/ros/humble/setup.bash
./build.sh all
source install/setup.bash

# 4) 네비게이션 실행
bash script/bash/start_navigation.sh nav
```

### 하드웨어 요구사항
- CPU: x86_64 또는 ARM64
- RAM: 최소 4GB (8GB 권장)
- 지원 플랫폼: Gazebo 시뮬레이션, NX/3588 하드웨어

---

## 5. IPC 네트워크 / 현재 상태 (2026-06-19 **실측 확정**)

| 인터페이스 | 속도 | IPC 호스트 IP | 연결 장치 | 비고 |
|---|---|---|---|---|
| `wlo1` (WiFi) | - | `192.168.0.68/24` | 사용자망 | SSH 경로, 기본 게이트웨이 |
| `eno2` (유선) | 100M | `192.168.1.5/24` | **LiDAR (Livox Mid-360S)** | 센서 `192.168.1.162` |
| `enp3s0` (유선) | 1G | `192.168.168.100/24` | **로봇 온보드보드** | 보드 `192.168.168.168` (SSH 22 열림) |

> ⚠️ 위 IPC 호스트 IP(`192.168.1.5`, `192.168.168.100`)는 `ip addr add`로 **임시 설정**한 상태 → 재부팅 시 사라짐. netplan으로 영구화 필요(§6).

### LiDAR — Livox Mid-360S (eno2)
| 항목 | 값 |
|---|---|
| 센서 IP | `192.168.1.162` |
| IPC(호스트) IP | `192.168.1.5` |
| 점군 UDP | 센서`:56300` → 호스트`:56301` (1380B 패킷) |
| IMU UDP | 센서`:56400` → 호스트`:56401` (60B 패킷) |
| 시간동기 | PTPv2 (eno2 상에서 관측됨) |
| ROS2 드라이버 | **`livox_ros_driver2`** (Humble), **`MID360s_config.json`** 사용 (✅ 발행 검증됨) |

### 로봇 온보드보드 (enp3s0) — 2026-06-22 SSH 조사 완료
| 항목 | 값 |
|---|---|
| 보드 IP | `192.168.168.168` (이더넷, DHCP 없음) / `192.168.234.1` (WiFi) |
| IPC(호스트) IP | `192.168.168.100` |
| **SSH** | `ssh firefly@192.168.168.168` **비번 `firefly`** (계정/비번 동일, 벤더 기본값) |
| 모델 | **wheel-foot (zsl-1w / ROBOT_TYPE=XGW)**, aarch64, Ubuntu 22.04 |
| 저장소 매핑 | **`genisom_l1_sdk`** (이더넷 168 대역 = 이 로봇), 제어=`genisom_robot_sdk` |

**로봇 보드에 이미 실행 중인 것** (`/opt/app_launch/`, 부팅 자동기동 `robot-launch.service`):
- `mc_ctrl r` (모션컨트롤, ROBOT_TYPE=XGW)
- **`robot_forward`** (로봇↔ROS2 브리지) — ⚠️ **robot-forward .deb가 로봇에 이미 설치됨** → IPC엔 불필요
- `ecal2ros` (eCAL↔ROS2), zenoh 라우터(`:7447`)
- 로봇 자체 nav 스택도 통째로 있음: `/opt/robot/robot_nav/`
- **로봇 ROS2 = `ROS_DOMAIN_ID=24` + `rmw_zenoh_cpp`** (IPC는 89 → 다름 주의!)

### 🎮 IPC→로봇 제어 경로 (genisom_roamerx_open)
**UDP highLevelCmd 프로토콜** (SDK 8082 TCP 아님):
- 속도명령: IPC `CLIENT:43988` → 로봇 `SERVER:43997`
- odom 회신: 로봇 → IPC (sdk_config `target_port:43988`)
- `robot_navigo`의 `vel_cmd_udp_publisher.cpp` **`platform_map`**이 (로봇IP, IPC IP) 결정:
  - 현재값: `NX_XG3588`→(192.168.3.120,192.168.3.100), `XG3588`/`UE`→(127.0.0.1,127.0.0.1)
  - ⚠️ **우리 대역(로봇192.168.168.168 / IPC192.168.168.100) 항목 없음 → 추가 필요** (3개 udp 소스 + 리빌드)

### 🔧 로봇 제어 연결 작업
**IPC측** → ✅ **2026-06-22 완료 (1단계)**: `vel_cmd_udp_publisher.cpp` platform_map에 **`ETH168`**={로봇 192.168.168.168, IPC 192.168.168.100} 추가 → `robot_navigo` 리빌드. 네비 실행 시 `platform:=ETH168` 사용.
  - (실제 기동 노드는 `vel_cmd_udp_pub` 1개만; odom은 IPC SLAM(/slam_odom) 사용이라 로봇 odom 수신노드 불필요)
**로봇측** → ✅ **2026-06-22 완료 (2단계)** — 3개 파일 백업(`.bak.20260622`) 후 변경, `systemctl restart robot-launch`로 적용. **mc_ctrl가 192.168.168.168:43997 바인딩 확인**, IPC `vel_cmd_udp_pub`(ETH168) 연결 성공(에러0), 로봇→IPC 상태전송 확인. (변경 절차 ↓, genisom_l1_sdk/docs/deploy.md 기반): SSH 후
- `/opt/export/config/sdk_config.yaml`: `target_ip: "192.168.168.100"` (현재 192.168.234.1)
- `/opt/app_launch/start_motion_control_xgw.sh` 끝에 `export SDK_CLIENT_IP="192.168.168.168"` 추가
- ⚠️ target_ip와 SDK_CLIENT_IP는 **같은 168 대역** 필수 / **변경 후 로봇 재시작** / 부팅시 네트워크 미초기화면 **리모컨 불가 위험**(faq.md 참조)

### ⚠️ 아직 남은 작업
1. ~~**ROS 2 Humble 미설치**~~ → ✅ **2026-06-19 설치 완료** (desktop 284pkg + rmw_zenoh_cpp + colcon/rosdep, talker/listener 동작 검증). `~/.bashrc`에 환경변수 등록됨.
2. ~~**유선 NIC IP 영구화**~~ → ✅ **완료** (NetworkManager 고정 프로필 `lidar-livox`=eno2/192.168.1.5, `robot-lan`=enp3s0/192.168.168.100, never-default). 재부팅 보존됨.
3. ~~**livox_ros_driver2**~~ → ✅ **2026-06-19 해결 완료!** `/livox/lidar`(9.99Hz, CustomMsg) + `/livox/imu`(200Hz) 정상 발행 검증.
   - **🔑 핵심**: 라이다가 구형 Mid-360이 아니라 **Livox Mid-360S(신형, 장치타입 35)**. 처음에 구형 `MID360_config.json`+`msg_MID360_launch.py`를 써서 핸드셰이크 실패(ICMP port-unreachable)했음. **360S 전용 `MID360s_config.json`+`msg_MID360s_launch.py`로 바꾸니 즉시 해결.**
   - 빌드 위치: `/opt/zsrobot/zsrobot_ws/src/livox_ros_driver2` (드라이버 v1.2.6 커밋 13eb05e, Mid-360s 지원)
   - config: `MID360s_config.json` (라이다 192.168.1.162 / 호스트 192.168.1.5, host_net_info 배열 구조)
   - Livox-SDK2 v1.3.1 `/usr/local`에 설치+ldconfig 완료 (`kLivoxLidarTypeMid360s=35` 지원)
   - **실행**: `ros2 launch livox_ros_driver2 msg_MID360s_launch.py` (단, Zenoh 라우터 먼저 기동)
4. ~~**genisom_roamerx_open 빌드**~~ → ✅ **2026-06-19 완료 (20/20 패키지)**. robot_slam(FAST-LIO)·localization·navigo_*(Nav2 포크) 전부 빌드됨.
   - **⚠️ 미니PC 빌드 주의**: build.sh 기본값 `--parallel-workers 8`(×12스레드=최대 96 동시컴파일)이 IPC를 **통째로 뻗게 함**(발열/전력). → 반드시 제한 빌드:
     `CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release` (load<1, ~50°C 안정)
   - **의존성 누락 2건 수동 해결**: ① `liblcm-dev`(robot_navigo의 lcm) ② 데비안 liblcm-dev엔 cmake config 없어서 `/usr/lib/x86_64-linux-gnu/cmake/lcm/lcmConfig.cmake` **심(shim) 직접 생성**(imported target `lcm`)
   - install: `/opt/zsrobot/zsrobot_ws/src/genisom_roamerx_open/install` (bashrc에 source 추가됨)
   - robot-forward(.deb)는 로봇 제어 런타임에만 필요 → 미설치 상태 (로봇 제어 단계에서)
5. **로봇 SDK 8082 미기동** → 보드(192.168.168.168) SSH 접속해 제어 서비스 기동 방법 확인
6. LiDAR는 점군/IMU 스트리밍 **정상 확인됨** → 드라이버만 붙이면 됨

### ROS2 사용법 메모
- `rmw_zenoh_cpp`는 **Zenoh 라우터 데몬이 떠 있어야** 노드 간 통신됨:
  `ros2 run rmw_zenoh_cpp rmw_zenohd` (별도 터미널/서비스로 상시 실행)
- 새 터미널은 `~/.bashrc`가 자동 source → `ros2` 바로 사용 가능

---

## 5-1. 🚀 라이다 빠른 기동 (2026-06-19 검증됨)

```bash
# 터미널 A — Zenoh 라우터 (상시)
ros2 run rmw_zenoh_cpp rmw_zenohd
# 터미널 B — 라이다 드라이버
ros2 launch livox_ros_driver2 msg_MID360s_launch.py
# 확인
ros2 topic hz /livox/lidar   # ≈10Hz, CustomMsg
ros2 topic hz /livox/imu     # ≈200Hz
```
원클릭 점검: `bash /opt/zsrobot/zsrobot_ws/test_lidar.sh`

> rviz로 점군 보기: `ros2 launch livox_ros_driver2 rviz_MID360s_launch.py`

---

## 5-2. ✅ SLAM 매핑 동작 (2026-06-19 완성)

**원클릭 실행**: `bash /opt/zsrobot/zsrobot_ws/start_mapping.sh`
(Zenoh 라우터 → 라이다(/front_lidar) → FAST-LIO → ACTIVE 호출까지 자동)

검증: `/slam_odom` ~9Hz, `/world_points`(누적맵) 발행 확인 (zenoh·fastrtps 둘 다 OK).

### 🔑 SLAM 가동까지 막혔던 2가지 (해결 완료)
1. **포인트 timestamp 절대→상대 변환**: livox 드라이버 PointCloud2의 `timestamp` 필드가 **절대 epoch(ns, ~1.78e18)**인데, genisom `lidar_process.cpp`는 이를 스캔내 상대시간으로 가정(`curvature=timestamp/1e6`) → `lidar_end_time`이 56년 후로 계산돼 **sync 영구 실패**(처리·경고 전혀 없음). → `lidar_process.cpp` 3곳에서 `(timestamp - ts_base)`로 첫 포인트 기준 차감하도록 수정. (상대 입력에도 하위호환)
2. **매핑 시작 = ACTIVE 서비스 호출 필수**: mapping 노드는 초기 `STABLE` 상태라 데이터만 버퍼링하고 처리 안 함. **`/slam_state_service`(robots_dog_msgs/srv/MapState) data:3** 호출해야 매핑 시작.
   - 상태값: 0=STABLE,1=PASSIVE,2=READY,**3=ACTIVE**,4=ERROR,**5=SAVE(맵저장)**

### 라이다 토픽 매칭 핵심 (정리)
- genisom robot_slam은 `/front_lidar`를 **`sensor_msgs/PointCloud2`로 구독** (CustomMsg 아님!) → 드라이버 **`xfer_format=0`**(PointCloud2) 필수. frame_id=`livox_frame`.
- 리맵 런치: `/opt/zsrobot/zsrobot_ws/front_lidar.launch.py` (`/livox/lidar→/front_lidar`, `/livox/imu→/front_lidar/imu`)
- SLAM config: `src/slam/src/config/config.yaml` (`lid_topic:/front_lidar`, `lidar_type:1`)

### 맵 저장 & rviz
```bash
ros2 service call /slam_state_service robots_dog_msgs/srv/MapState "{data: 5}"  # 맵 저장
ros2 run rviz2 rviz2   # /world_points 점군 시각화 (Fixed Frame: camera_init 또는 odom)
```

---

## 5-3. 🦿 로봇 제어 동작 확인 (2026-06-22)

**IPC에서 SDK 명령 → 로봇 물리 동작 성공!** `robot_standup.py` 실행 → 로봇 실제로 일어섬.

**✅ 2026-06-22: 일어서기·보행(move)·앉기 전부 IPC 명령으로 동작 확인!**

### 제어 도구 (`/opt/zsrobot/`, Python SDK `mc_sdk_zsl_1w_py`)
- SDK 위치: `/opt/zsrobot/genisom_l1_sdk/lib/zsl-1w/x86_64/` (IPC용 x86_64, Python 3.10)
- 연결: `app.initRobot("192.168.168.100", 43988, "192.168.168.168")` (IPC, 포트, 로봇)
- `robot_checkconnect.py` / `robot_standup.py` / `robot_liedown.py` / `robot_stop.py`(passive) / `robot_move_test.py`
- API: `standUp() / lieDown() / passive() / move(vx,vy,yaw_rate) / checkConnect()`

### 🔑 제어 핵심 규칙 (반드시 지킬 것)
1. **연속 통신 필수**: 운控은 SDK 데이터를 계속 받아야 함. **3초간 데이터 없으면 자동으로 댐핑모드로 엎드림(趴下)** = 안전기능. → 스크립트가 끝나면(세션 종료) 로봇이 앉는 건 정상.
2. **명령은 한 번만 호출**: SDK 내부 스레드가 마지막 명령을 자동 스트리밍(20~50Hz). `standUp()`을 루프로 재호출하면 일어서기가 계속 리셋돼 `transition to Move failed` 발생.
3. **순서**: `initRobot` → `checkConnect()`가 True 될 때까지 대기 → `standUp()` 1회 → ~5초 대기 → `move()` 1회 → 대기 → `lieDown()`. (각 명령 사이 충분한 대기, 스크립트는 동작 내내 살아있어야 함)
4. 게임패드 리모컨은 SDK 실행 중 비활성(SDK 우선순위). 비상시 스크립트 종료(Ctrl+C)하면 3초 후 자동 엎드림.
5. `ROBOT SDK is Running...InValid` / 초기 `connect time out`은 초기화 중 일시 메시지 — `checkConnect()` True 뜨고 ret=0이면 정상.

---

## 5-4. 🔗 네비→로봇 브리지 완성 (2026-06-22)

**`/cmd_vel` → 로봇 SDK move() 브리지 동작 확인!** (`ros2 topic pub /cmd_vel` → 로봇 전진 검증)

- 브리지: `/opt/zsrobot/cmd_vel_bridge.py` (rclpy + mc_sdk_zsl_1w_py)
  - 시작 시 일어서기 → 50Hz로 `move()` 연속 스트리밍(무통신 자동엎드림 방지)
  - `/cmd_vel`(Twist) 구독 → `move(vx,vy,wz)`, 안전속도 제한(전후0.4/좌우0.2/회전0.6), cmd 0.5초 끊기면 정지
  - 실행: `python3 /opt/zsrobot/cmd_vel_bridge.py` (zenoh 라우터 + 도메인89 필요). Ctrl+C → 앉기
- **검증된 전체 체인**: `네비 /cmd_vel → cmd_vel_bridge → UDP 43997 → mc_ctrl → 로봇 보행`

## 5-5. 📍 위치추정(localization) 성공 (2026-06-22)

저장된 지도 위에서 로봇 위치추정 동작 확인 — `Continuous Localization Successful!!!`, 위치 (6.15,-1.54) 추정.

**원클릭**: `bash /opt/zsrobot/zsrobot_ws/start_localization.sh [맵PCD]` (기본 `~/.jszr/map/map.pcd`)
- 라우터 → 라이다(`lidar_pc2.launch.py`, /livox/lidar PointCloud2) → `localization` 노드 → 맵로드 → 활성화
- localization 입력: `/livox/lidar`(PointCloud2)+`/livox/imu`, 출력: `/odom/localization_odom`(frame `map`→`base_link`), NDT_OMP 정합
- 제어 서비스: `/load_map_service`(LoadMap, pcd_path) → `/localization_state/service`(LocalizationState **data:2**=READY→자동ACTIVE, 4=정지)
- ⚠️ 로봇이 **지도 만든 영역 안**에 있어야 수렴. `send_tf_transforms=false`(odom 토픽만, TF 별도 필요 → Nav2 단계에서 odom→tf 처리)

## 6. 다음 단계 (남은 작업)
1. ~~ROS2 설치 / NIC IP / 라이다 / genisom 빌드 / SLAM 연결~~ → ✅ **전부 완료** (위 참조)
2. **실제 맵 제작** — `start_mapping.sh` 실행 후 로봇/라이다를 **천천히 이동**시키며 공간 스캔 → `data:5`로 맵 저장 (`map/` 디렉토리에 pgm/pcd 생성)
3. **네비게이션 실행** — `bash src/.../start_navigation.sh nav` (navigo, Nav2 기반). 단 기본이 `platform:=UE`(시뮬) → **실로봇용 파라미터(platform, communication_type)** 확인 필요
4. **로봇 제어 연결** — 보드 192.168.168.168 SDK(8082) 기동 + `robot-forward`(.deb, 런타임) 설치 → nav 속도명령(`vel_cmd_udp_pub`/`lcm`)이 로봇에 전달되게 연결
5. (권장) VS Code Remote-SSH로 IPC 직접 개발

### 현재 워크스페이스 도우미 스크립트 (`/opt/zsrobot/zsrobot_ws/`)
- `test_lidar.sh` — 라이다 단독 점검
- `front_lidar.launch.py` — 라이다 → /front_lidar (PointCloud2) 리맵 런치
- `start_mapping.sh` — **매핑 원클릭** (라우터+라이다+SLAM+ACTIVE)
