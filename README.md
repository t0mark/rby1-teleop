# RBY1 Web VR Teleop

Quest 3 브라우저(WebXR + Babylon.js)에서 Rainbow Robotics **RBY1** 휴머노이드의 양팔·Inspire 다지 손·머리를 원격 조작하는 웹 기반 텔레오퍼레이션 시스템이다.
조작자의 손 위치는 손등에 부착한 Quest 3 컨트롤러로, 손가락은 Manus 장갑으로 측정한다.
로봇 머리의 RealSense D455 컬러 영상을 VR 안에 카메라 시야에 맞춘 스크린으로 보여 준다.

- 서버: 서비스 4개(vr·glove·robot·hand)가 각자 Docker 컨테이너에서 돈다. 서비스끼리는 ROS 2 Jazzy로 통신한다
- 클라이언트: 별도 설치 없이 브라우저로 접속한다. Quest는 조작용, PC 브라우저는 모니터링·dev 조작용이다
- 통신: 브라우저는 HTTPS로 페이지를 받고, WebRTC DataChannel로 포즈·로봇 상태·카메라 영상을 주고받는다
- 외부 연동: 조작자 포즈·손 키포인트·제어 명령·로봇 상태가 ROS 2 토픽·서비스로 열려 있다 (1절 ROS 인터페이스)

---

## 목차

1. [시스템 구성](#1-시스템-구성)
2. [폴더 구조](#2-폴더-구조)
3. [호스트 준비 (최초 1회)](#3-호스트-준비-최초-1회)
4. [설치·기동](#4-설치기동)
5. [운영 명령](#5-운영-명령)
6. [접속과 조작](#6-접속과-조작)
7. [핵심 알고리즘](#7-핵심-알고리즘)
8. [설정 (config.py)](#8-설정-configpy)
9. [도구](#9-도구)
10. [문제 해결](#10-문제-해결)
11. [외부 자산·라이선스](#11-외부-자산라이선스)

---

## 1. 시스템 구성

### 장비

| 장비 | 역할 | 연결 |
|---|---|---|
| RBY1 (로봇 본체) | 토르소 6 + 양팔 7×2 + 머리 2 관절 | gRPC (`rby1.local:50051`, mDNS) |
| Inspire RH56E2 손 ×2 | 다지 손 (손가락 4 + 엄지 2 자유도) | Modbus TCP (USB-LAN, `192.168.11.21x:6000`), 외부 24V 전원 |
| Intel RealSense D455 | 로봇 머리 카메라 (depth + color) | USB |
| Manus 장갑 ×2 + 동글 | 조작자 손가락 측정 | 동글 USB (SDK Integrated 모드, Integrated 라이선스 필요) |
| Meta Quest 3 + 컨트롤러 ×2 | 조작자 시점·손 위치 (컨트롤러는 손등에 부착) | 유선 직결 (`10.42.0.1`) |

### 실행 모드

| 모드 | 로봇 | 손 | 카메라 | 용도 |
|---|---|---|---|---|
| `dev` | 시뮬레이션 (1차 지연 추종) | 시뮬레이션 | 합성 장면 | 하드웨어 없이 개발·시험 |
| `deploy` | 실로봇 (gRPC) | Inspire (Modbus TCP) | D455 | 운용 |

기동할 때의 모드는 `docker/.env`의 `TELEOP_MODE`로 정한다(기본값 `dev`).
기동한 뒤에는 PC 브라우저의 모드 버튼으로 dev와 deploy를 바꿀 수 있다. 단, 제어 중에는 전환을 거부한다.
deploy로 처음 기동할 때 로봇 연결에 실패하면 robot 서비스는 dev로 넘어가지 않고 종료한다.
모드는 robot 서비스가 정하고, hand 서비스는 robot이 `/hand/mode`로 알려 준 모드의 손(시뮬 또는 Inspire)을 띄운다.

### 서비스

| 서비스 (컨테이너) | 이미지 | 하는 일 | 장치 |
|---|---|---|---|
| `vr` (`airlab_hw_vr`) | operator | HTTPS·WebRTC 접속, **팔 리타게팅·머리 시선** → 팔·머리 목표, 로봇 상태 시각화(FK·WebXR 변환) | 없음 |
| `glove` (`airlab_hw_glove`) | operator | Manus raw skeleton → 손 키포인트 21개 → **손 리타게팅(DexPilot)** → 손 목표 | Manus 동글 (USB) |
| `robot` (`airlab_hw_robot`) | robot | 로봇 단위 목표 수신 → IK, 100Hz 제어, 모드 전환, 카메라 영상 발행(D455 JPEG) | D455 (USB·V4L) |
| `hand` (`airlab_hw_hand`) | robot | Inspire 손 또는 시뮬 손 구동, 측정값 발행 | 없음 (Modbus TCP) |

이미지는 두 개다. operator(사람 인터페이스: aiortc·Manus SDK·Pinocchio·dex-retargeting)와 robot(로봇 제어: Pinocchio·Pink·rby1-sdk·pyrealsense2)이며, 둘 다 RoboStack(conda) ROS 2 Jazzy + Python 3.12 기반이다.

**robot이 제어 인터페이스를 정하고, 입력 쪽이 그 단위에 맞춰 변환해 보낸다.** 인터페이스 단위는 rby1-sdk와 Inspire 공식 단위를 따른다.
사람 입력의 리타게팅은 그 입력을 다루는 서비스가 한다(팔·머리: vr, 손: glove). 학습 정책 등 외부 입력도 같은 목표 토픽으로 보내면 된다.

### ROS 인터페이스

정의: `teleop/ros/interfaces.py`, 커스텀 메시지: `ros/teleop_msgs/`

**robot 제어 인터페이스**

목표 토픽(`arm_target`·`joint_target`·`hand_target`)은 `header.stamp`가 필수다. stamp가 0이거나, 현재보다 `TARGET_STAMP_FUTURE_TOLERANCE_S`(0.1초) 넘게 미래이거나, 이미 신선도 한계(팔·관절 `POSE_STALE_S` 0.5초, 손 `HAND_TARGET_STALE_S` 0.5초)를 넘은 목표는 거부한다. 신선도는 stamp 기준이므로 보내는 PC와 시계를 동기화해야 한다.

| 이름 | 타입 | 방향 | 단위·내용 |
|---|---|---|---|
| `/robot/{left,right}/arm_target` | `geometry_msgs/PoseStamped` | → robot | `base` 기준 `link_{side}_arm_6` 포즈 (rby1-sdk Cartesian 목표와 같은 의미). cartesian 모드 팔만 쓴다. stamp가 0.5초 지난 팔은 현재 자세 유지 |
| `/robot/joint_target` | `sensor_msgs/JointState` | → robot | 관절 목표(rad): `torso_0~5`, `head_0·1`, joint 모드 팔의 `{side}_arm_0~6`. 일부 관절만 보내도 된다. 목표가 없는 관절은 현재 자세 유지 |
| `/robot/{left,right}/set_control_mode` | `teleop_msgs/SetMode` | → robot | 팔 제어 모드 `cartesian`(기본)·`joint` 전환. 다른 모드의 목표는 무시한다(진단에 횟수 표시) |
| `/robot/hand_target` | `sensor_msgs/JointState` | → robot | 손가락 `{side}_{little,ring,middle,index,thumb_bend,thumb_rotate}`, Inspire 각도 0~1000(1000 = 펼침, Inspire `Setangle` 단위). robot은 출처를 구분하지 않고 손별 최신 값을 쓴다. 여러 입력(glove·vision·dev 수동 조작)이 동시에 보내지 않게 하는 것은 입력 쪽 책임이다 |
| `/robot/{left,right}/arm_state` | `geometry_msgs/PoseStamped` | robot → | 현재 `link_{side}_arm_6` 포즈(IK 상태) |
| `/robot/control_state` | `std_msgs/String` (JSON, 마지막 값 유지) | robot → | `{mode: idle/returning/following, sync_epoch, arm_modes, disarm_reason}`. `sync_epoch`가 바뀌면 상대 매핑 앵커를 다시 잡는다 |
| `/robot/start` `/robot/ready` `/robot/stop` `/robot/home` | `std_srvs/Trigger` | → robot | 제어 명령 (우선순위 래치: stop > home > start·ready) |
| `/robot/set_mode` | `teleop_msgs/SetMode` | → robot | dev·deploy 전환 요청 (결과는 `/robot/mode_status`) |
| `/robot/joint_states` | `sensor_msgs/JointState` | robot → | 몸 관절 측정값: 위치(rad)·속도(rad/s)·토크(effort, Nm) (30Hz) |
| `/robot/{left,right}/ft_sensor` | `geometry_msgs/WrenchStamped` | robot → | 손목 FT 센서 힘(N)·토크(Nm), frame `FT_sensor_{L,R}` (30Hz) |
| `/robot/joint_commands` | `sensor_msgs/JointState` | robot → | 몸 관절 명령 (제어 중 100Hz) |
| `/robot/armed` | `std_msgs/Bool` (마지막 값 유지) | robot → | 제어 중 여부 |
| `/robot/status` | `std_msgs/String` (JSON, 마지막 값 유지) | robot → | 하드웨어 상태 `{connected, streaming, power, emo_pressed, ready, control_manager, battery}` (1Hz) |
| `/robot/control_diagnostics` | `std_msgs/String` (JSON) | robot → | 제어 진단: 모드·팔 제어 모드, 목표 수신 여부, 도달 범위·속도 클램프·무시한 목표 횟수(통계 구간 누적), 한계에 붙은 관절, 최근접 충돌 쌍과 거리 (10Hz) |
| `/operator/pose` | `teleop_msgs/OperatorPose` | vr → | 사람 입력 원본(기록용): 머리·양 손목 포즈(로봇 base 좌표, m), 클러치, 몸 관절 포즈 |
| `/operator/hand_keypoints/{left,right}` | `teleop_msgs/HandKeypoints` | glove → | 사람 입력 원본(기록용): 손별 키포인트 21개 (MediaPipe 순서) |
| `/hand/mode` | `std_msgs/String` (마지막 값 유지) | robot → hand | dev·deploy |
| `/hand/command` | `sensor_msgs/JointState` | robot → hand | 손가락 목표 12개 (`{side}_{손가락}`, 0=펼침 1=굽힘) |
| `/hand/joint_states` | `sensor_msgs/JointState` | hand → robot | 손가락 측정 12개 (position 0~1 굽힘, effort 손가락 힘 g) |
| `/hand/status` | `std_msgs/String` (JSON, 마지막 값 유지) | hand → | `{mode, hands: {side: {ready, frozen, errors, temperature}}}` (1Hz) |
| `/robot/mode_status` | `std_msgs/String` (JSON, 마지막 값 유지) | robot → | `{mode, switching, ok, message}` 현재 모드와 전환 결과 |
| `/robot/geometry` | `std_msgs/String` (JSON, 마지막 값 유지) | robot → | 입력 쪽 변환용 로봇 기하: `flange_to_tcp`(손별 link_arm_6 → 손 TCP 4x4), `head_gaze_zero`(머리 0,0의 카메라 시선 yaw·pitch rad) |
| `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | robot → | D455 컬러 영상 JPEG (최대 30Hz) |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` (마지막 값 유지) | robot → | 컬러 카메라 내부 파라미터 (모드 전환 시 갱신) |

DDS 탐색 범위는 기본 localhost다(`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`). 다른 PC에서 입력을 붙이려면 `docker/.env`에 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`과 `ROS_DOMAIN_ID`를 지정한다.

### 데이터 흐름

```
[Quest 브라우저]            [vr]                                          [robot]
 컨트롤러·body·head ─ WebRTC ─▶ RtcHub ─▶ RobotLink                         OperatorLink (목표 + 명령 래치)
                      (≤60Hz)  (포즈 소유권)  ├ ArmRetargeter(클러치 델타) ── /robot/*/arm_target ──▶ │
                                             ├ 시선 → 머리 관절각 ──── /robot/joint_target ─▶ │
                                             └ 명령 서비스 ─────────────────────────────────▶ │
 Manus 장갑 ─▶ [glove] ManusGlove → FingerRetarget(DexPilot) ── /robot/hand_target ──────▶ │
                                                                                         ▼
                                                                         RobotController (100Hz)
                                                     ◀── /robot/*/arm_state, control_state ──┤
                                                                          ├ link_arm_6·관절 목표 → ArmIkSolver (토르소 6 + 양팔 14, 자기 충돌 회피)
                                                                          ├ 속도·위치 클램프 → 로봇 백엔드 (임피던스 명령)
                                                                          └ RemoteHand ── /hand/command ──▶ [hand] Inspire 각도 명령
 로봇 모델 표시 ◀─ WebRTC ─ RtcHub ◀ RobotVisualizer(FK·WebXR) ◀── /robot/joint_states (30Hz), /hand/joint_states ── robot·hand
 카메라 스크린 표시 ◀─ WebRTC ─ RtcHub ◀── /camera/color/... ── ImagePublisher ◀ D455 (JPEG)
```

---

## 2. 폴더 구조

```
vr-teleop/
├── teleop/                      # Python 서비스 4개 (python -m teleop.<서비스>_main)
│   ├── vr_main.py               # vr 서비스: RtcHub + HTTPS 서버 + RobotLink + RobotVisualizer
│   ├── glove_main.py            # glove 서비스: Manus 장갑 → 손 키포인트 발행
│   ├── robot_main.py            # robot 서비스: 제어 스택 조립, ModeManager (dev/deploy 부품 소유·런타임 전환)
│   ├── hand_main.py             # hand 서비스: /hand/mode에 따라 시뮬·Inspire 손 구동, 측정값 발행
│   ├── robot/
│   │   ├── robot_controller.py  # 100Hz 고정 주기 제어 루프: 명령 처리, 목표 필터, IK 호출, 안전 클램프, 전송 스레드
│   │   ├── robot_model.py       # URDF 로드 (그리퍼 → Inspire 손 교체), IK용 축소 모델(토르소 6 + 양팔 14 DOF), FK
│   │   ├── robot_interface.py   # 로봇·손 백엔드 추상 인터페이스
│   │   ├── rby1_robot.py        # 실로봇 백엔드 (rby1-sdk gRPC)
│   │   ├── sim_robot.py         # 시뮬 로봇 백엔드 (dev)
│   │   ├── inspire_hand.py      # Inspire 손 백엔드 (Modbus TCP, 손마다 스레드 1개, hand 서비스)
│   │   ├── sim_hand.py          # 시뮬 손 백엔드 (dev, hand 서비스)
│   │   ├── remote_hand.py       # robot 쪽 손 프록시 (/hand/mode·/hand/command 발행, /hand/joint_states 수신)
│   │   └── operator_link.py     # 제어 인터페이스 ROS 창구 (목표 수신·명령 래치·로봇 상태·기하·모드 발행)
│   ├── ik/
│   │   ├── ik_solver.py         # 토르소·양팔 IK: Pink 미분 IK (QP, 관절 위치·속도 한계·자기 충돌은 제약으로 처리, robot 서비스)
│   │   └── collision_model.py   # 자기 충돌 모델: URDF 캡슐 + 손 캡슐, 검사 쌍(팔↔팔, 팔↔토르소)
│   ├── glove/
│   │   ├── manus_glove.py       # Manus SDK 접속·자동 페어링, raw skeleton → 손 키포인트 21개
│   │   ├── hand_retargeter.py   # 손 리타게팅: dex-retargeting DexPilot → Inspire 굽힘 6값
│   │   └── finger_retarget.py   # 손별 리타게팅 워커 (최신 키포인트만, 손별 주기 상한)
│   ├── camera/
│   │   ├── camera_interface.py  # 카메라 추상 인터페이스 (최신 프레임 1장 보관)
│   │   ├── d455_camera.py       # D455 캡처 (color, depth 사용 시 프리셋·후처리 필터·color 정렬)
│   │   ├── synthetic_camera.py  # 합성 카메라 (dev)
│   │   └── image_publisher.py   # 컬러 프레임 → JPEG → /camera/color/image_raw/compressed·camera_info 발행
│   ├── vr/
│   │   ├── rtc_hub.py           # WebRTC 시그널링·DataChannel·포즈 소유 피어
│   │   ├── web_server.py        # HTTPS 정적 서빙 (8443, 443 별칭, 80 리다이렉트)
│   │   ├── robot_link.py        # RtcHub ↔ ROS (리타게팅 목표 발행·명령 서비스 호출·모드 상태·카메라 영상 중계)
│   │   ├── arm_retargeter.py    # 팔 리타게팅 (클러치 델타)
│   │   └── robot_visualizer.py  # 로봇 상태 토픽 → 전체 모델 FK·WebXR 변환 → robot_config·robot_state 방송
│   ├── ros/
│   │   ├── node_runner.py       # rclpy 노드와 단일 스레드 실행기 (asyncio와 병행)
│   │   └── interfaces.py        # 토픽·서비스 이름, QoS, 메시지 변환
│   └── utils/
│       ├── config.py            # 모든 설정값 (8절)
│       ├── inputs.py            # 공통 업링크 샘플 형식과 접근자
│       ├── transforms.py        # WebXR ↔ 로봇 좌표 변환
│       └── log.py               # 콘솔 + 회전 파일 로그
├── web/                         # 브라우저 클라이언트 (정적 파일, 빌드 없음)
│   ├── index.html
│   ├── src/
│   │   ├── main.js              # 앱 기동, VR/데스크톱 분기, 메시지 라우팅, XR 수명주기
│   │   ├── manual_control.js    # dev 데스크톱 수동 조작 패널·키보드
│   │   ├── input/               # 컨트롤러·body tracking 입력 → 공통 샘플
│   │   ├── net/                 # RTC 링크 (state·image 채널)
│   │   ├── render/              # 씬, 로봇·아바타·카메라 영상 스크린·HUD 렌더링
│   │   └── xr/                  # WebXR 세션
│   └── vendor/                  # Babylon.js 번들
├── assets/
│   ├── rby1a/                   # RBY1 URDF·GLB (rby1-sdk 0.9.1의 models/rby1a)
│   ├── inspire_hand/            # Inspire 손 URDF 조각·GLB (시각화·IK 모델용, tools/build_inspire_hand.py 산출)
│   │   └── retarget/            # 손 리타게팅 계산용 Inspire URDF (dex-urdf, 손끝 링크·mimic 관절 포함)
│   ├── hand_meshes/             # Babylon WebXR 손 메시 (현재 코드에서는 참조하지 않음)
│   ├── avatar.glb               # 데스크톱 뷰 사람 아바타
│   └── d455.glb                 # 가상 로봇의 카메라 표시 메시
├── ros/
│   └── teleop_msgs/             # 커스텀 ROS 2 인터페이스 (OperatorPose, HandKeypoints, SetMode, 이미지 빌드 시 colcon 빌드)
├── tools/                       # 보조 도구 (9절)
├── docker/
│   ├── operator.Dockerfile      # 사람 인터페이스 이미지 (vr·glove)
│   ├── robot.Dockerfile         # 로봇 제어 이미지 (robot·hand)
│   ├── ros_entrypoint.sh        # 컨테이너 엔트리포인트 (conda ROS 2 환경·teleop_msgs 활성화)
│   ├── compose.yml              # 서비스 4개 정의 (host 네트워크·IPC, 자동 재시작)
│   └── .env                     # [gitignore] 호스트별 기동 모드·ROS 통신 범위
├── certs/                       # [gitignore] 자체 서명 HTTPS 인증서
├── logs/                        # [gitignore] 서비스별 로그 (vr.log, glove.log, robot.log, hand.log)
├── reference/                   # [gitignore] 외부 SDK·참고 코드 (Manus SDK 필수)
└── _tmp/                        # [gitignore] 작업용 임시 폴더
```

---

## 3. 호스트 준비 (최초 1회)

서버 PC 기준이다. `deploy` 모드를 쓰지 않는 개발 PC라면 3.1~3.2만 하면 된다.

### 3.1 Docker

Docker Engine과 Compose 플러그인을 설치한다. 다른 의존성(Python, ROS 2, Pinocchio, SDK 등)은 모두 이미지 안에 들어간다.

### 3.2 Manus SDK

MANUS 배포 SDK를 `reference/manusSDK/`에 풀어 둔다. `reference/`는 저장소에 포함되지 않는다.
operator 이미지를 빌드할 때 `reference/manusSDK/Python/manus_sdk`가 이미지에 복사된다(`docker/compose.yml`의 `additional_contexts`).

```
reference/manusSDK/Python/manus_sdk/   ← 이 폴더가 있어야 빌드된다
```

### 3.3 네트워크 (deploy)

| 연결 | 설정 |
|---|---|
| 로봇 gRPC | 로봇 내장 PC의 mDNS 이름 `rby1.local`로 접속한다(`config.ROBOT_ADDRESS`). 유선 경로로 해석되는지 확인한다 (10절) |
| Quest 직결 | 서버 PC 이더넷 포트를 NetworkManager **공유(Shared to other computers)** 모드로 설정한다. PC가 `10.42.0.1`이 되고 Quest는 DHCP로 주소를 받는다 |
| Inspire 손 | 손이 연결된 LAN 포트에 호스트 IP `192.168.11.222/24`를 붙인다. 손 주소는 오른손 `192.168.11.211:6000`, 왼손 `192.168.11.210:6000` |

Inspire 손 포트에 IP를 자동으로 붙이는 NetworkManager dispatcher 예시이다. 인터페이스 이름은 호스트마다 다르니 `ip -br link`로 확인해서 넣는다.

```bash
# /etc/NetworkManager/dispatcher.d/90-inspire-hand-ip  (root 소유, chmod 755)
HAND_IFACE="enx..."              # 손이 연결된 인터페이스 이름
HAND_HOST_ADDR="192.168.11.222/24"

if [ "$1" = "$HAND_IFACE" ] && [ "$2" = "up" ]; then
    ip addr replace "$HAND_HOST_ADDR" dev "$HAND_IFACE"
    logger -t inspire-hand-ip "$HAND_IFACE 에 $HAND_HOST_ADDR 추가"
fi
```

### 3.4 USB 장치 (deploy)

D455와 Manus 동글을 서버 PC에 연결한다. robot 컨테이너(D455)는 USB(189)·V4L(81), glove 컨테이너(Manus 동글)는 USB(189) 문자 장치만 허용한다(`compose.yml`의 `device_cgroup_rules`). 따라서 호스트에 별도 udev 설정은 필요 없다.

---

## 4. 설치·기동

```bash
cd docker

# 1) 이미지 빌드 (operator·robot 이미지 2개)
docker compose build

# 2) HTTPS 인증서 생성 (컨테이너를 띄우기 전에 해야 한다)
#    SAN 기본값: localhost, 127.0.0.1, 10.42.0.1. 다른 IP로도 접속하면 --ip로 추가한다
docker compose run --rm vr python /workspace/tools/make_https_cert.py
#    예) docker compose run --rm vr python /workspace/tools/make_https_cert.py --ip 10.42.0.1 192.168.0.6

# 3) 기동 모드 지정 (실물 하드웨어가 붙은 호스트만 작성, 없으면 dev)
echo "TELEOP_MODE=deploy" > .env

# 4) 기동 (vr·glove·robot·hand)
docker compose up -d
```

- 인증서가 없으면 vr 서비스가 기동 중에 종료되고, 재시작 정책 때문에 재시작이 반복된다. 인증서·개인키는 `certs/`에 생기며, 정적 서빙 루트(`web/`) 밖이라 브라우저에 노출되지 않는다.
- 서비스는 서로 독립적으로 기동한다. 상대 서비스가 늦게 떠도 ROS 2가 연결되면 이어서 동작한다.
- 컨테이너에는 `restart: unless-stopped`가 걸려 있다. PC를 재부팅하거나 서비스가 죽어도 자동으로 다시 뜬다. 단, `docker compose stop`으로 직접 멈췄다면 다시 뜨지 않는다.
- 저장소 전체가 컨테이너의 `/workspace`에 마운트된다. 그래서 코드를 고친 뒤에는 이미지를 다시 빌드할 필요 없이 재시작만 하면 된다.

---

## 5. 운영 명령

| 목적 | 명령 |
|---|---|
| 서비스 로그 (회전 파일) | `tail -f logs/robot.log` (`vr`·`glove`·`hand`도 같은 형식) |
| 콘솔 출력 (크래시 포함) | `docker logs -f airlab_hw_robot` (`airlab_hw_vr`·`_glove`·`_hand`) |
| 코드·`config.py` 변경 반영 | `cd docker && docker compose restart` (서비스 하나만: `docker restart airlab_hw_robot`) |
| Dockerfile·`compose.yml`·`ros/teleop_msgs` 변경 반영 | `cd docker && docker compose up -d --build` |
| 종료 (재부팅해도 다시 켜지 않음) | `cd docker && docker compose stop` |
| 컨테이너 셸 (ROS 2 환경 포함) | `docker exec -it airlab_hw_robot /ros_entrypoint.sh bash` |
| ROS 토픽 확인 | 컨테이너 셸에서 `ros2 topic list`, `ros2 topic hz /robot/joint_states` |

멈추거나 재시작할 때(`stop`·`restart`)는 종료 정리를 거친다. robot은 제어를 해제하고 로봇·카메라를 해제하며, hand는 손을 해제한다. 최대 30초(`stop_grace_period`)까지 기다린다.
robot만 멈추면 hand는 마지막 모드의 손을 계속 구동하고, 손은 마지막 목표를 유지한다.

주요 로그의 의미 (5초 주기):

| 서비스 | 로거 | 내용 |
|---|---|---|
| robot | `robot_controller` | 제어 상태, 루프 주기·넘침·처리 시간(평균·최대), IK 계산 시간, 전송률·전송 시간·건너뜀, 속도 클램프·추적 오차 재동기화 횟수 |
| robot | `operator_link` | 팔·머리·손 목표 수신률, 명령 수신 |
| glove | `finger_retarget` | 손별 키포인트 수신률, 리타게팅 주기·계산 시간, 손별 굽힘 6값 |
| vr | `robot_link` 팔 목표 발행률 | 팔 목표 발행률, robot 제어 상태 변화 |
| robot | `image_publisher` | 영상 발행률, JPEG 압축 시간·프레임 크기 |
| robot | `d455_camera` | 캡처 fps, 불완전 프레임 드롭 |
| hand | `hand_main` | 손 모드, 목표 수신률, 측정 발행률 |
| hand | `inspire_hand` | 손별 루프 주기, 실측 각도·힘·온도·에러 |
| glove | `manus_glove` | raw skeleton 주기, 손별 손 크기(cm), 배터리 |
| glove | `glove_main` | 손별 키포인트 발행률 |
| vr | `rtc_hub` | 업링크 수신률, 클라이언트 수, 형식 오류 샘플 |
| vr | `robot_link` | 포즈 발행률, 영상 수신률, robot 서비스 연결·제어 상태 |
| vr | `robot_visualizer` | 로봇 상태 방송률, 모드, 관절 측정값 수신 여부 |

---

## 6. 접속과 조작

### 6.1 접속

| 클라이언트 | 주소 | 비고 |
|---|---|---|
| Quest (조작) | `https://10.42.0.1` (유선 직결) | 최초 1회 인증서 예외를 허용한 뒤 `Enter VR` |
| PC 브라우저 (모니터링) | `https://localhost:8443` 또는 `https://<서버 IP>` | 좌상단 모드 버튼, 우상단 dev 수동 조작 패널 |

8443이 본 포트이고, 443은 별칭, 80은 HTTPS로 리다이렉트된다.

### 6.2 VR 조작 (Quest)

장비: Quest 3 헤드셋, 손등에 부착한 Quest 3 컨트롤러(양손), Manus 장갑(양손)

- **제어 시작**: `Enter VR` 2초 뒤 자동으로 시작한다. 로봇이 ready 자세로 이동한 다음 추종을 시작한다
- **팔**: 컨트롤러가 추적되는 동안 컨트롤러의 위치·자세 변화량(델타)을 1m = 1m로 따라간다
- **손가락**: Manus 장갑의 손 모양을 리타게팅한 값을 따라간다
- **머리**: 조작자 시선의 yaw·pitch를 따라간다. VR 시점은 로봇 머리 카메라 위치에 고정된다
- **토르소**: vr은 토르소 목표를 보내지 않으므로 현재 자세(시작 시 ready)를 유지한다
- **제어 종료**: Quest 시스템 메뉴로 VR을 끝내면 로봇이 ready 자세로 돌아간 뒤 제어를 해제한다
  - 브라우저가 꺼지는 등 종료 신호가 오지 않으면, 업링크가 3초 끊긴 시점에 그 자리에서 해제한다
  - 제어를 해제하면 명령 스트림만 닫는다. 서보는 켜진 채로 현재 자세를 유지한다
- Quest의 손 추적이 켜져 있어도 이 페이지는 컨트롤러 입력만 쓴다

### 6.3 dev 모드 수동 조작 (PC 브라우저)

우상단 패널의 체크박스나 `M` 키로 켠다. dev 모드에서 전환 중이 아닐 때만 보인다.

| 키 | 동작 (`Shift`를 누르고 있으면 왼손, 아니면 오른손) |
|---|---|
| `G` | grip 토글 (켜진 동안 추종 = 클러치) |
| `W` / `S` | 손 앞 / 뒤 |
| `A` / `D` | 손 좌 / 우 |
| `R` / `F` | 손 위 / 아래 |
| `T` (누르고 있기) | 손가락 굽힘 |
| `Enter` | A 버튼 = start (제어 시작) |
| `Backspace` | B 버튼 = stop (제어 해제) |

VR 없이 전체 시나리오(시작 → ready → 원운동 추종 → 손가락 굽힘 → 해제)를 돌려 보려면 다음을 실행한다.

```bash
docker exec airlab_hw_vr /ros_entrypoint.sh bash -c 'cd /workspace && python tools/fake_vr_client.py --cycles 1'
```

---

## 7. 핵심 알고리즘

### 7.1 팔: 클러치 델타 + Pink 미분 IK

1. **리타게팅** (vr 서비스, `vr/arm_retargeter.py`·`vr/robot_link.py`)
   - `follow`가 켜지는 순간 조작자 손 포즈와 로봇 손 TCP 포즈를 앵커로 잡는다.
   - 이후에는 손의 이동·회전량만 TCP 앵커에 더한다. 그래서 사람과 로봇의 체격 차이와 무관하고, 추종을 시작할 때 로봇이 튀지 않는다.
   - 이동 방향은 앵커 시점의 사람 몸통 방향(어깨선) 기준으로 해석한다.
   - 로봇 TCP 포즈는 `/robot/*/arm_state`(link_arm_6)에 `/robot/geometry`의 `flange_to_tcp`를 곱해 얻고, 목표 TCP는 역변환해 `link_arm_6` 목표로 보낸다.
   - robot이 `following`이 아니거나 `sync_epoch`가 바뀌면 클러치를 풀고, 체결 전 팔은 현재 `arm_state`를 목표로 보내 자세를 유지한다.
2. **제어 루프** (robot 서비스, `robot/robot_controller.py`): 입력 주기와 무관하게 고정 주기(`CONTROL_RATE_HZ`)로 돈다
   - 마감 시각을 누적해 다음 주기를 잡는다. 한 주기를 넘기면 넘침으로 세고, 한 주기 이상 밀리면 마감 시각을 현재로 다시 잡는다.
   - 입력(VR·비전 포즈 추정·정책)은 각자 주기로 최신 목표만 갱신한다. 루프는 최신 목표를 시간 기준 필터(α = 1 − exp(−dt/τ), 위치는 선형 보간, 회전은 slerp)로 따라간다. τ는 팔 `ARM_TARGET_FILTER_TAU_S`, 토르소·팔 관절 `JOINT_TARGET_FILTER_TAU_S`, 머리 `HEAD_TARGET_FILTER_TAU_S`다.
   - 팔 제어 모드는 입력 쪽이 `/robot/{side}/set_control_mode`로 명시적으로 바꾼다. cartesian 팔은 `arm_target`만, joint 팔은 `joint_target`의 그 팔 관절만 쓴다. 토르소는 관절 목표로만 움직인다.
   - 필터는 `sync_epoch`가 바뀌거나(팔 제어 모드 전환 포함) 목표가 끊기면 현재 IK 자세에서 다시 시작해 튀지 않는다.
   - 팔 목표의 손목 중심은 현재 IK 자세(토르소 반영)의 어깨 중심 기준 도달 범위(`ARM_REACH_MARGIN_M` 여유) 안으로 자른다.
   - IK는 제어 루프 안에서 바로 푼다(스레드 왕복이나 다른 작업 끼어들기가 없다).
   - 속도 클램프는 경과 시간을 한 주기로 잘라 쓴다. 명령은 한 주기 안에 도달하도록 보내므로, 루프가 늦어져도 속도 상한을 넘는 명령이 나가지 않는다.
   - 로봇 전송(gRPC)은 별도 스레드(`robot-command-send`)가 최신 명령만 보낸다. 제어 루프는 응답을 기다리지 않고, 전송 전에 새 명령이 오면 이전 명령은 건너뛴다. 전송이 실패하면 다음 주기에 제어를 해제한다.
   - 명령 유지 시간(`CONTROL_HOLD_TIME_S`, 0.5초)은 주기와 무관한 고정값이다. 새 명령이 그 시간 동안 끊기면 로봇이 명령을 만료한다.
   - 제어 상태(`/robot/control_state`)는 값이 바뀔 때만 발행한다(래치 토픽).
3. **IK** (robot 서비스, `ik/ik_solver.py`, Pink): 필터를 거친 `link_arm_6` 목표(손 TCP 목표로 변환)와 관절 목표를 한 QP로 푼다
   - 사람 팔 구조에 맞춘 제약 없이 로봇 관절을 모두 쓴다. IK는 토르소 6관절과 양팔 14관절(팔당 7관절)을 푼다. 사람에 맞춘 변환은 입력 쪽(리타게팅)에서 한다.
   - 관절 목표도 같은 QP를 거치므로 관절 한계·속도 한계·자기 충돌 제약이 똑같이 걸린다. 충돌 쪽 이동만 막고 나머지는 따라간다.
   - 손 장착(`assets/inspire_hand/*.urdf`의 `{side}_hand_mount`)은 FT 센서와 손 사이 3D 프린팅 어댑터(약 12 mm)와 장착 회전(오른손 −89.4°, 왼손 +97.7°)을 반영한다. 회전은 D455 depth 다중 장면 정합으로 추정한 값이다.
   - 매 주기 QP를 한 번 풀어 관절 속도를 구하고 적분한다.
   - 비용: 손 TCP 위치(가장 큼) > 손 자세 > 관절 목표(`IK_JOINT_TARGET_COST`, 목표 없는 관절은 이전 해 유지) > 자세 유지(`IK_POSTURE_COST`, cartesian 팔의 남는 1자유도가 떠돌지 않게 ready 자세 쪽으로 약하게 당긴다)
   - 관절 위치 한계(URDF)와 속도 한계는 **제약**으로 걸어서 해가 넘지 않는다
   - 자기 충돌(`ik/collision_model.py`): URDF 캡슐(토르소·팔)과 손 캡슐(`HAND_COLLISION_CAPSULE`)로 왼팔↔오른팔, 팔↔토르소 쌍을 검사한다. 가장 가까운 `IK_COLLISION_ACTIVE_PAIRS`개 쌍에 barrier 제약을 걸어 `IK_COLLISION_MIN_DISTANCE_M`(3cm) 안으로 들어가지 않게 한다
   - 손 TCP = ee 프레임 + `HAND_TCP_OFFSET` (파지 중심)
4. **안전 클램프** (`robot/robot_controller.py`)
   - 명령을 보내기 직전에 관절별 변화량을 속도 상한으로 다시 자르고 URDF 위치 한계로 자른다.
   - 명령과 측정값의 차이가 0.5 rad를 넘으면 측정 자세로 재동기화한다.

### 7.2 손: dex-retargeting (DexPilot)

1. (glove) Manus raw skeleton 노드에서 MediaPipe 순서의 키포인트 21개를 만든다(손목 + 손가락마다 관절 3개 + 끝). 원본은 `/operator/hand_keypoints/{left,right}`로도 발행한다(기록용).
2. (glove, `glove/finger_retarget.py`) 손목 프레임을 추정해 MANO 규약(x 손바닥 법선, y 검지 쪽, z 손가락 방향)으로 옮긴다.
3. DexPilot이 손목→손끝 벡터와 손끝↔손끝 벡터를 Inspire 손 FK와 맞추는 관절각을 푼다. 손끝 사이 관계가 보존되므로 집기에 유리하다.
4. 구동 관절 6개를 관절 한계 기준으로 0~1로 정규화하고, Inspire 각도 `1000 × (1 − 굽힘)`으로 바꿔 `/robot/hand_target`(출처 glove)으로 보낸다: `[little, ring, middle, index, thumb_bend, thumb_rotate]`
5. (robot → hand) 제어 중에만 `/hand/command`로 넘기고, hand 서비스가 Inspire 레지스터에 50Hz로 기록한다.

### 7.3 카메라 영상 스크린

- **발행** (robot, `camera/image_publisher.py`): 카메라 새 프레임을 JPEG(품질 `IMAGE_JPEG_QUALITY`)로 압축해 `/camera/color/image_raw/compressed`로 발행한다(최대 `IMAGE_RATE_HZ`). 내부 파라미터는 `/camera/color/camera_info`로 발행한다.
- **중계** (vr, `vr/robot_link.py`): JPEG를 다시 압축하지 않고 image 채널(비순서·재전송 없음)로 보낸다. 송신 대기가 쌓인 브라우저에는 그 프레임을 건너뛴다.
- **스크린 배치** (vr): 카메라 화각을 `IMAGE_SCREEN_DISTANCE_M`(2m) 거리에 펼친 꼭짓점 4개를 계산한다(픽셀 → 광학 방향 → `CAMERA_MOUNT_ROT` → 장착 링크 → WebXR 기저). 이를 `camera_screen` 메시지로 보낸다.
- **표시** (브라우저, `render/image_view.js`): 스크린을 머리 카메라 앵커 아래에 두어 로봇 머리를 따라 움직이게 한다. VR 시점이 카메라 위치에 고정되어 있어 영상 속 물체와 가상 로봇 팔이 대략 겹쳐 보인다. 영상은 단안이라 2m 거리의 평면으로 보인다.

---

## 8. 설정 (config.py)

모든 설정은 `teleop/utils/config.py` 한 곳에 있다(4개 서비스 공용). 바꾼 뒤에는 해당 서비스 컨테이너를 재시작해 반영한다(`cd docker && docker compose restart`).

| 그룹 | 주요 항목 |
|---|---|
| 모드·로그 | `TELEOP_MODE`(환경 변수, robot 서비스), `LOG_DIR` |
| 서비스 간 통신 | `HAND_STATE_RATE_HZ`, `HAND_STATE_STALE_S`, `ROS_STATS_INTERVAL_S` (토픽·QoS는 `teleop/ros/interfaces.py`) |
| 네트워크 | `ROBOT_ADDRESS`, `HAND_ADDRESSES`, `DIRECT_LINK_SERVER_IP`, `HTTPS_PORT` |
| 팔 IK | `IK_POSITION_COST`, `IK_ORIENTATION_COST`, `IK_LM_DAMPING`, `IK_VEL_FRACTION`, `IK_MAX_JOINT_VEL`, `IK_POSTURE_COST`, `IK_JOINT_TARGET_COST`, `HAND_TCP_OFFSET`, `ARM_SCALE` |
| 자기 충돌 | `IK_COLLISION_MIN_DISTANCE_M`, `IK_COLLISION_BARRIER_GAIN`, `IK_COLLISION_ACTIVE_PAIRS`, `HAND_COLLISION_CAPSULE` |
| 로봇 제어 | `CONTROL_RATE_HZ`, `CONTROL_HOLD_TIME_S`, `ARM_TARGET_FILTER_TAU_S`, `JOINT_TARGET_FILTER_TAU_S`, `HEAD_TARGET_FILTER_TAU_S`, `IMPEDANCE_GAINS`, `CONTROL_INPUT_TIMEOUT_S`, `CONTROL_MAX_TRACKING_ERR`, `CONTROL_BODY_VEL_FRACTION`, `CONTROL_HEAD_VEL_FRACTION` |
| 목표 stamp | `POSE_STALE_S`, `HAND_TARGET_STALE_S`, `TARGET_STAMP_FUTURE_TOLERANCE_S`, `TARGET_REJECT_LOG_INTERVAL_S` |
| 상태 발행 | `ROBOT_STATE_RATE_HZ`(관절·FT), `ROBOT_STATUS_RATE_HZ`, `CONTROL_DIAGNOSTICS_RATE_HZ`, `HAND_STATUS_RATE_HZ` |
| Inspire 손 | `HAND_RATE_HZ`, `HAND_SPEED`, `HAND_FORCE_LIMIT`, `HAND_FROZEN_S`, `HAND_FROZEN_MIN_GAP`(응답 정지 판정) |
| Manus·손 리타게팅 | `MANUS_AUTO_PAIR`, `MANUS_ALLOWED_GLOVE_IDS`(비우면 모든 장갑 허용), `HAND_RETARGET_SCALING`, `HAND_RETARGET_LOW_PASS_ALPHA`, `HAND_RETARGET_RATE_HZ`, `HAND_RETARGET_STALE_S` |
| 카메라 | `CAMERA_WIDTH/HEIGHT/FPS`, `CAMERA_DEPTH_ENABLED`(기본 끔: color만 캡처), `CAMERA_DEPTH_PRESET`, `CAMERA_SPATIAL_*`, `CAMERA_TEMPORAL_*`, `CAMERA_MOUNT_*`(장착 보정) |
| 카메라 영상 | `IMAGE_RATE_HZ`, `IMAGE_JPEG_QUALITY`, `IMAGE_SCREEN_DISTANCE_M`, `RTC_IMAGE_BUFFER_LIMIT_BYTES` |

---

## 9. 도구

| 도구 | 실행 위치 | 설명 |
|---|---|---|
| `tools/make_https_cert.py [--ip IP ...] [--days 825]` | vr 컨테이너 | 자체 서명 인증서를 `certs/`에 생성한다 (SAN에 접속 IP를 넣어야 한다) |
| `tools/fake_vr_client.py [--host] [--port] [--rate 50] [--cycles 1]` | vr 컨테이너 | VR 없이 합성 포즈로 21초 조작 시나리오를 재현한다 (dev 시험용) |
| `tools/build_inspire_hand.py <RH56E2-R STEP>` | 호스트 (`pip install cadquery-ocp open3d`) | Inspire STEP에서 링크별 GLB와 손 URDF 조각을 만든다 (1회성, 결과는 `assets/inspire_hand/`) |

---

## 10. 문제 해결

| 증상 | 확인 |
|---|---|
| 컨테이너가 계속 재시작된다 | `docker logs <컨테이너>`를 본다. vr은 `certs/`가 없는 경우, robot은 deploy 기동 시 로봇 연결에 실패한 경우다 |
| 웹에 로봇이 안 보이거나 명령이 안 먹는다 | `vr.log`의 `robot_link` 줄에서 `robot 서비스 연결` 여부를 본다. 컨테이너 셸에서 `ros2 topic list`로 토픽이 보이는지, 서비스들의 `ROS_DOMAIN_ID`가 같은지 확인한다 |
| 로봇이 무선 경로로 연결된다 | `rby1.local`은 로봇 PC의 모든 인터페이스 주소로 해석된다. 로그의 `로봇 연결:` 줄을 확인하고, 필요하면 mDNS가 유선 인터페이스에서만 응답하도록 설정한다 |
| Quest에서 접속이 안 된다 | 이더넷 공유 모드(`10.42.0.1`)와 인증서 SAN에 접속 IP가 들어 있는지 확인한다 |
| 손가락이 움직이지 않는다 | `glove.log`에서 동글·장갑 목록·페어링 상태와 키포인트 발행률, `glove.log`의 `finger_retarget` 리타게팅률·`손 목표 발행`률, `robot.log`의 `operator_link` 손 목표 수신률, `hand.log`의 목표 수신률을 차례로 본다. robot은 제어 중일 때만 손 목표를 보낸다 |
| 손가락 값이 이상하다 | `glove.log`의 `손 크기`가 17~20cm 정도인지 본다(값이 너무 작으면 노드 좌표 문제). 크기 차이는 `HAND_RETARGET_SCALING`으로 조정한다 |
| `inspire_hand` 로그에 `응답 정지` 오류 | 손 내부 컨트롤러가 멈춘 상태다(통신은 되지만 구동·측정 갱신 없음). 그 손의 24V 전원을 껐다 켠다. 측정값이 다시 변하면 자동으로 준비 상태로 돌아온다 |
| 목표를 보내는데 로봇이 움직이지 않는다 | `robot.log`의 `operator_link` `목표 거부` 경고를 본다. `stamp 없음`이면 header.stamp를 채우고, `미래 stamp`·`오래된 stamp`면 보내는 PC와 시계 동기화(chrony 등)를 확인한다. 거부가 없으면 `/robot/control_diagnostics`의 `arm_modes`·`ignored_targets`로 팔 제어 모드와 목표 종류가 맞는지 본다 |
| 팔이 목표 근처에서 멈춘다 | `/robot/control_diagnostics`의 `closest_collision` 거리가 3cm 근처면 자기 충돌 제약에 걸린 것이고, `joints_at_limit`에 관절이 있으면 관절 한계다 |
| 팔이 명령보다 처진다 | 임피던스 제어의 정상 특성이다(손·어댑터 무게). `IMPEDANCE_GAINS`의 팔 강성으로 줄인다 |
| Inspire 손이 연결되지 않는다 | 24V 전원과 호스트 IP(`192.168.11.222`)를 확인한다. 손이 연결되지 않아도 팔 제어는 동작하고, 손 스레드는 재접속을 계속 시도한다 |
| 카메라 영상이 안 보이거나 끊긴다 | `robot.log`의 `image_publisher`·`d455_camera` 발행률, `vr.log`의 `robot_link` 영상 수신률, 브라우저 HUD의 `영상: 수신/표시` 값을 차례로 본다. `스크린 대기`면 `camera_info`를 아직 못 받은 것이다 |
| 영상과 가상 로봇 팔 위치가 어긋난다 | 카메라 장착 보정값 `CAMERA_MOUNT_POS`·`CAMERA_MOUNT_ROT`를 확인한다 |
| `pinocchio` import 시 `CXXABI` 오류 | 시스템 libstdc++가 먼저 로드된 경우다. robot 이미지의 `LD_LIBRARY_PATH=/opt/venv/lib` 설정을 확인한다 |
| 컨테이너 셸에서 `rclpy`·`ros2`를 못 찾는다 | `docker exec ... bash`는 엔트리포인트를 거치지 않는다. `/ros_entrypoint.sh bash`로 들어간다 |

---

## 11. 외부 자산·라이선스

| 자산 | 출처 |
|---|---|
| `assets/rby1a/` | rby1-sdk v0.9.1의 `models/rby1a` (URDF·GLB). SDK 버전을 올리면 같은 태그로 갱신한다 |
| `assets/inspire_hand/` (URDF 조각·GLB) | Inspire 공식 RH56E2 STEP을 `tools/build_inspire_hand.py`로 변환한 것 |
| `assets/inspire_hand/retarget/` | [dex-urdf](https://github.com/dexsuite/dex-urdf)의 Inspire 손 URDF (`LICENSE.txt` 포함) |
| `assets/d455.glb` | Intel realsense-ros의 `d455.stl`을 변환한 것 |
| 손 리타게팅 | [dex-retargeting](https://github.com/dexsuite/dex-retargeting) (DexPilot) |
| 팔 IK | [Pink](https://github.com/stephane-caron/pink) (Pinocchio 기반 미분 IK) |
