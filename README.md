# interface

조작자 입력(카메라 포즈 추정 또는 VR 헤드셋·글러브)을 RB-Y1 로봇(팔·머리·Inspire 손) 명령으로 바꾸는 ROS 2 (Jazzy) 워크스페이스.
하드웨어 구동은 하지 않고 `/rby1/*`, `/rby1/hand/*` 인터페이스로 명령만 보냅니다. 같은 인터페이스를 `robot` 브랜치(실로봇 드라이버)와 `sim` 브랜치(MuJoCo)가 제공합니다.

```
vision: RealSense ─▶ pose (FAB 전신 + FAH 손) ─▶ vision_retarget ─┐
vr:     Quest(WebXR) ─▶ vr_retarget ─────────────────────────────┼─▶ control (IK·안전) ─▶ /rby1/*, /rby1/hand/* ─▶ robot | sim
        Manus 글러브 ─▶ glove_retarget ──────────────────────────┘
```

| 브랜치 (워크트리) | 내용 |
|---|---|
| `interface` (`rby1-teleop/interface`) | 이 저장소: vision·vr 입력, control 명령 변환 |
| `robot` (`rby1-teleop/robot`) | 실로봇 ROS 래핑 (rby1 gRPC, Inspire Modbus) |
| `sim` (`rby1-teleop/sim`) | MuJoCo 시뮬 (테이블·블록), 같은 하드웨어 인터페이스 |

## 폴더 구조

```
interface/
├── ros/                          # 공통 ROS 패키지
│   ├── rby1_control/             # 제어기와 하드웨어 인터페이스
│   ├── rby1_teleop_msgs/         # 메시지·서비스
│   ├── rby1_interfaces/          # 로봇 드라이버 메시지 (robot 브랜치 복사본: RobotStatus, HandStatus, Tactile)
│   └── rby1_description/         # 로봇 모델·RH56E2 URDF·시각화
├── src/
│   ├── retarget/
│   │   ├── arm_retarget/         # Vision 절대 자세 IK, VR 클러치 상대 이동
│   │   └── hand_retarget/        # 공통 손끝 거리 최적화와 접촉 보정
│   ├── vision/
│   │   ├── pose_estimation/      # 영상 추론과 시각화
│   │   └── vision_retarget/      # 포즈 수신, 머리 계산, 목표 발행
│   └── vr/
│       ├── vr_retarget/          # WebXR·WebRTC, 팔·머리 목표 발행
│       └── glove_retarget/       # Manus 수신, 워커, 손 목표 발행
├── third_party/
│   ├── FAB/, FAH/                # 포즈 추정 외부 저장소 (git 제외)
│   └── patches/                  # 외부 저장소(FAH) 패치
├── docker/                       # compose.yml, 서비스별 Dockerfile, ros_entrypoint.sh, fastdds_lan.xml
├── scripts/                      # 실행·네트워크 설정 스크립트
├── checkpoints/                  # 모델 가중치 (git 제외)
├── certs/                        # VR HTTPS 인증서 (자동 생성, git 제외)
└── logs/                         # 실행 로그 (git 제외)
```

Vision과 Manus는 각 프로세스에서 같은 손 리타게터를 호출합니다. 공통 가중치·접촉 거리는
`src/retarget/hand_retarget/config/hand_retarget.yaml`, 모델·출력 필터는 같은 폴더의
`rh56e2.yml`에 있습니다. VR 수동 패널은 직접 명령을 보냅니다.

## 설치 (새 PC)

### 1. 요구 사항

- Ubuntu + NVIDIA GPU, NVIDIA 드라이버
- Docker, Docker Compose, NVIDIA Container Toolkit
- Hugging Face CLI (`pip install -U huggingface_hub`)
- Hugging Face 계정 ([SAM 3D Body](https://huggingface.co/facebook/sam-3d-body-dinov3) 라이선스 동의 필요)
- MANO 계정 ([mano.is.tue.mpg.de](https://mano.is.tue.mpg.de))

### 2. 코드 받기

```bash
git clone -b interface https://github.com/t0mark/<저장소 이름>.git interface
cd interface
```

FAB·FAH는 외부 저장소라 이 저장소에 포함돼 있지 않습니다. `third_party/`에 따로 받고 검증한 commit으로 맞춥니다. 이미지에는 들어가지 않고 실행 시 마운트되므로, 이미지 빌드는 FAB·FAH 없이도 됩니다.

```bash
git clone https://github.com/noahcao/FAB third_party/FAB
git -C third_party/FAB checkout 181e5bdc026cafa6144737a0a3984a13dfbb688f
git clone https://github.com/noahcao/FAH third_party/FAH
git -C third_party/FAH checkout 4c0902aab99edc3d2d20f0faa95b255783dd3913
patch -d third_party/FAH -p1 < third_party/patches/fah_place_2d.patch
```

`third_party/patches/fah_place_2d.patch`는 FAH 손 피팅의 2D 정렬(`fah.mhr_fit.place_2d`)이 OpenCV 4.x에서도 동작하도록 `solvePnP` 입력 형상을 (3, 1)로 맞춥니다(pose 이미지는 cv_bridge 때문에 numpy 1.x, OpenCV 4.10 고정).

### 3. 이미지 빌드, 컨테이너 기동

```bash
docker compose -f docker/compose.yml build camera pose control vr
docker compose -f docker/compose.yml up -d camera pose control vr
```

`glove` 이미지는 Manus SDK가 필요합니다. SDK를 `third_party/manus_sdk/`에 둔 뒤 `docker compose -f docker/compose.yml build glove`로 빌드합니다(`vr` 이미지 위에 빌드).

`--dev`용 시뮬은 `sim` 브랜치 워크트리(`../sim`)의 compose로 빌드합니다. 위치가 다르면 `SIM_COMPOSE_FILE`로 지정합니다.

```bash
docker compose -f ../sim/docker/compose.yml build
```

### 4. 가중치 받기

가중치는 private 저장소 [t0mark/rby1-teleop](https://huggingface.co/t0mark/rby1-teleop)에 있습니다. 접근 권한이 있는 계정으로 로그인한 뒤 받고, FAH가 FAB의 SAM 3D Body 폴더를 쓰도록 링크를 만듭니다.

```bash
hf auth login
hf download t0mark/rby1-teleop --include "fab/*" --include "fah/*" --local-dir checkpoints
ln -s ../fab/sam-3d-body-dinov3 checkpoints/fah/sam-3d-body-dinov3
```

저장소 권한이 없으면 공식 배포처에서 직접 받습니다. pose 컨테이너 안에서 받으며, `checkpoints/`는 컨테이너의 `/workspace/checkpoints`로 마운트돼 있습니다.

```bash
docker exec -it airlab_hw_pose bash
cd /workspace/checkpoints

# FAB(전신)·FAH(손) 가중치
hf download noahcao/FAB --include "fab-l/*" --include "fab-s/*" --include "shared/*" \
    --include SHA256SUMS --include LICENSE --local-dir fab/weights
hf download noahcao/FAH --include "fah/*" --include "fah-s/*" --include "shared/*" \
    --include SHA256SUMS --include LICENSE --local-dir fah/weights

# SAM 3D Body 설정 + MHR 모델 (FAB·FAH 공용, 라이선스 동의 후 로그인)
hf auth login
python -c "import fab; fab.download_sam3d()"
ln -s ../fab/sam-3d-body-dinov3 fah/sam-3d-body-dinov3
```

MANO는 사이트에서 `mano_v1_2.zip`을 받아 `checkpoints/`에 둔 뒤 FAH 형식으로 변환합니다. 변환 후 원본은 지워도 됩니다.

```bash
# (컨테이너 안, /workspace/checkpoints)
unzip mano_v1_2.zip
python /workspace/third_party/FAH/bench/convert_mano.py mano_v1_2/models fah/mano
rm -rf mano_v1_2 mano_v1_2.zip
```

받은 뒤 구조는 아래와 같아야 합니다.

```
checkpoints/
├── fab/
│   ├── weights/              fab-l, fab-s, shared
│   └── sam-3d-body-dinov3/   model_config.yaml, assets/mhr_model.pt
├── fah/
│   ├── weights/              fah, fah-s, shared
│   ├── sam-3d-body-dinov3 -> ../fab/sam-3d-body-dinov3
│   └── mano/                 MANO_LEFT.pkl, MANO_RIGHT.pkl
└── torch_compile_cache/      첫 실행 시 자동 생성
```

> MANO·SAM 3D Body 파일은 라이선스상 재배포가 금지돼 있습니다. 공개 저장소에 올리지 마세요.

### 5. 로봇 PC 네트워크 설정 (1회)

이 PC와 로봇 PC(`rby1.local`, `192.168.0.6`)를 같은 공유기 대역(`192.168.0.0/24`)에 연결한 뒤 UDP 버퍼를 설정하고 연결을 확인합니다.

```bash
sudo scripts/setup_robot_lan.sh
```

`docker/fastdds_lan.xml`의 화이트리스트는 주소 대신 랜 포트 이름(`enp4s0`)으로 지정돼 있어 DHCP 주소가 바뀌어도 동작합니다. 다른 PC에서는 `ip -br link`로 포트 이름을 확인해 바꿔야 합니다.

## 실행

| 명령 | 동작 |
|---|---|
| `scripts/run_body_hand.sh [--dev]` | vision 휴먼+핸드: 팔·머리·손 모두 추종 |
| `scripts/run_body.sh [--dev]` | vision 휴먼 전용: 팔·머리만 추종, 손 추론·명령 끔 |
| `scripts/run_hand.sh [--dev]` | vision 핸드 전용: 팔·머리는 ready 자세 고정, 손만 추종 |
| `scripts/run_vr.sh [--dev] [--glove]` | VR: Quest 브라우저에서 `https://<이 PC 주소>:8443` 접속, `--glove`면 Manus 글러브 손 입력 |

| 옵션 | 동작 |
|---|---|
| `--dev` | 실제 로봇 대신 이 PC에서 MuJoCo 시뮬(`airlab_hw_sim`, 테이블·블록)을 실행. LAN의 실제 로봇 PC와 섞이지 않도록 `ROS_DOMAIN_ID=1`로 실행 |

`run_*.sh`는 컨테이너를 띄우고 ROS 패키지 빌드를 기다린 뒤 (`--dev`면 시뮬) → control → 입력 노드 순으로 실행합니다. vision 스크립트는 pose 노드 준비가 끝나면 `/robot/start`를 호출합니다. 실행 중 `s` 키로 `/robot/start`, `x` 키로 `/robot/stop`(제어 해제, 노드 유지), `--dev`면 `r` 키로 `/sim/reset_scene`(블록 초기화)을 호출합니다. Ctrl+C나 창 닫기로 `/robot/stop` 호출 후 노드를 종료합니다(컨테이너는 유지). 실행 로그는 `logs/<날짜_시간>/`에 노드별로 저장됩니다.

`run_vr.sh`는 `certs/server.crt`가 없으면 자체 서명 인증서를 만듭니다. 데스크톱 브라우저로 접속하면 로봇·조작자 아바타를 관찰할 수 있습니다.

컨테이너까지 내리려면:

```bash
docker compose -f docker/compose.yml down
```

## 컨테이너

| 서비스 | 컨테이너 | 이미지 | 역할 |
|---|---|---|---|
| camera | `airlab_hw_camera` | `t0mark251/camera` | RealSense 카메라, viz, RViz, 서비스 호출 |
| pose | `airlab_hw_pose` | `t0mark251/pose` | 포즈 추정(GPU), vision 리타게팅 |
| control | `airlab_hw_control` | `t0mark251/control` | control 노드 (IK, 하드웨어 인터페이스 명령) |
| vr | `airlab_hw_vr` | `t0mark251/vr` | VR 웹 서버·WebRTC |
| glove | `airlab_hw_glove` | `t0mark251/glove` | Manus 글러브 손 리타게팅 (Manus SDK 필요) |

- 모든 컨테이너가 `network_mode: host`, `ROS_DOMAIN_ID=0`, Fast DDS(`docker/fastdds_lan.xml`)를 씁니다. `--dev` 실행 노드만 `ROS_DOMAIN_ID=1`을 씁니다.
- 컨테이너는 시작할 때 마운트된 `src/`와 `ros/`에서 필요한 패키지만 `/root/ros_ws`에 빌드합니다. Compose 설정 변경 후에는 `docker compose -f docker/compose.yml up -d <서비스>`로 갱신합니다. 소스만 고친 뒤에는 컨테이너를 재시작(`docker compose ... restart <서비스>`)해야 반영됩니다.
- control·vr·glove 이미지는 RoboStack(micromamba) ROS 환경이고, `/ros_entrypoint.sh`가 환경과 워크스페이스를 활성화합니다.
- pose는 `third_party/`를 마운트하고 컨테이너 시작 시 FAB·FAH를 편집 모드(pip -e)로 설치합니다. FAB·FAH가 같은 최상위 패키지 `bench`를 갖고 있어 `PYTHONPATH`로는 함께 import할 수 없습니다.
- `torch.compile` 캐시는 `checkpoints/torch_compile_cache/`에 저장됩니다. 처음 실행하면 FAB 컴파일에 2분가량 걸리고, 이후에는 약 40초면 준비됩니다.

## ROS 인터페이스

### 포즈 추정 (camera → pose → vision_retarget, viz)

| 이름 | 타입 | 설명 |
|---|---|---|
| `/pose/camera/color/image_raw`, `.../camera_info` | `sensor_msgs/Image`, `CameraInfo` | 포즈 추정용 RealSense 컬러 영상 (640x480), 내부 파라미터 |
| `/pose/bodies` | `rby1_teleop_msgs/BodyPoseArray` | 대상 1명 전신, MHR70 관절 70점 3D·2D (카메라 좌표 [m]), `track_id` |
| `/pose/hands` | `rby1_teleop_msgs/HandPoseArray` | 좌/우 손 최대 1개씩, 21점 3D·2D (카메라 좌표 [m]) |

### control 노드 API (입력 노드 ↔ control)

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 입력 → control | `/robot/joint_target` | `sensor_msgs/JointState` | `{left,right}_arm_0~6` + `head_0`, `head_1` 관절 목표 [rad] (팔 joint 모드) |
| 입력 → control | `/robot/{left,right}/arm_target` | `geometry_msgs/PoseStamped` | 팔 끝 목표 포즈 (팔 cartesian 모드, VR) |
| 입력 → control | `/robot/hand_target` | `sensor_msgs/JointState` | `{side}_{little,ring,middle,index,thumb_bend,thumb_rotate}` Inspire 각도 0~1000 (1000 = 펼침) |
| 입력 → control | `/robot/{left,right}/set_control_mode` | `rby1_teleop_msgs/SetMode` | 팔 제어 모드 전환 (cartesian·joint) |
| 입력 → control | `/robot/start`, `/robot/stop`, `/robot/ready`, `/robot/home` | `std_srvs/Trigger` | 제어 시작·해제, ready 자세 복귀, 복귀 후 해제 |
| control → 입력 | `/robot/control_state` | `std_msgs/String` (JSON, 마지막 값 유지) | `{mode: idle·returning·following, sync_epoch, arm_modes, disarm_reason}` |
| control → 입력 | `/robot/joint_states`, `/robot/joint_commands` | `sensor_msgs/JointState` | 관절 측정값·명령값 [rad] |
| control → 입력 | `/robot/status`, `/robot/armed`, `/robot/geometry` | `std_msgs/String` 등 | 하드웨어 상태, 제어 여부, 링크 구성 |

### 하드웨어 인터페이스 (control ↔ robot | sim)

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 입력 → control | `/robot/base_follow` | `std_msgs/Header` | 비전 팔 추종 또는 VR following 샘플의 시각. 0.5초 이내일 때 전진 허용 |
| control → hw | `/rby1/cmd_vel` | `geometry_msgs/Twist` | 전후진 속도 linear.x [m/s] |
| control → hw | `/rby1/joint_command` | `sensor_msgs/JointState` | 몸 관절 목표 (position = 목표 [rad], velocity = 속도 상한) |
| hw → control | `/rby1/joint_states` | `sensor_msgs/JointState` | 몸 관절 측정값 |
| hw → control | `/rby1/status` | `rby1_interfaces/RobotStatus` (마지막 값 유지) | 연결·스트림·전원·비상정지·Control Manager 상태 |
| hw → control | `/rby1/battery_state` | `sensor_msgs/BatteryState` | 배터리 전압·잔량 |
| hw → control | `/rby1/{left,right}/ft_sensor` | `geometry_msgs/WrenchStamped` | 손목 힘·토크 센서 |
| control → hw | `/rby1/prepare_control`, `start_stream`, `stop_stream` | `std_srvs/Trigger` | 전원·서보 준비, 명령 스트림 열기·닫기 |
| control ↔ hw | `/rby1/hand/command`, `/rby1/hand/joint_states` | `sensor_msgs/JointState` | Inspire 손 구동 관절 각도 [rad]: `{side}_{little,ring,middle,index}_1_joint`, `{side}_thumb_2_joint`(엄지 굽힘), `{side}_thumb_1_joint`(엄지 회전) |
| hw → control | `/rby1/hand/status` | `rby1_interfaces/HandStatus` (마지막 값 유지) | 손별 준비·응답 정지·오류·온도·구동기 힘 [N] |

손가락 값 단위: `/robot/hand_target`은 Inspire 각도 0~1000(1000 = 펼침)이고, control 내부는 `굽힘 = 1 − 값/1000`(0~1)입니다. `/rby1/hand/*` 토픽은 `관절 각도 = 굽힘 × 상한`(손가락 1.4381, thumb_2 0.5864, thumb_1 1.1641 rad)으로 바꿔 씁니다 (robot 브랜치 `inspire_driver`와 같음).

`rby1_interfaces`(`ros/rby1_interfaces`)는 robot 브랜치의 메시지 패키지를 복사한 것입니다. robot 브랜치에서 메시지가 바뀌면 같이 맞춥니다.

### 시각화 (camera)

| 이름 | 타입 | 설명 |
|---|---|---|
| `/rby1/viz/joint_states` | `sensor_msgs/JointState` | `/robot/joint_states` + `/rby1/hand/joint_states` → URDF 관절각 (robot_state_publisher 입력) |
| `/pose/overlay` | `sensor_msgs/Image` | 2D 키포인트 오버레이 영상 |
| `/pose/markers` | `visualization_msgs/MarkerArray` | 3D 키포인트 마커 (`human` 프레임 = 사람 몸통 좌표계, 로봇 옆 배치) |

## 문제 해결

- **pose 노드 준비 실패**: `logs/<최신>/pose.log`를 확인합니다. `checkpoints/fab`, `checkpoints/fah` 구조가 위와 같은지 먼저 봅니다.
- **`MANO_RIGHT.pkl` 없음 경고**: 손 추론을 빼고 전신만 실행됩니다. `checkpoints/fah/mano/`를 확인합니다.
- **`/robot/start` 호출 실패**: 로봇 PC 드라이버(`/rby1/*`)가 떠 있는지, `ping rby1.local`이 되는지, `docker/fastdds_lan.xml`의 포트 이름이 `ip -br link`의 랜 포트와 같은지 확인합니다. `logs/<최신>/control.log`의 하드웨어 연결 로그를 보고, `--dev`라면 `sim.log`도 봅니다.
- **RViz 창이 안 뜸**: 호스트에서 `xhost +local:docker`를 실행합니다(`run_*.sh`가 자동으로 실행함).

### 베이스 자동 이동

제어 프로세스 최초 시작 전 앞바퀴 전단과 상판 가까운 끝의 수평 간격을 55 cm로 맞춘다. 최초 제어 준비 시 바퀴 각도를 원점으로 저장한다. 추종 시 25 cm 전진하고 ready·home 복귀 중에는 원점으로 후진한다. stop은 현재 위치에서 정지하고 같은 프로세스 안에서 원점을 보존한다. 제어 프로세스를 재시작하면 원점이 초기화된다. 테이블 직접 측정이나 미끄럼 보정은 없다.

`robot/base_motion.py`에서 최대 속도 0.08 m/s, 거리 허용 오차 1 mm를 설정한다. 토르소는 ready로 보간한 뒤 고정한다.

### 포즈 평가용 녹화

camera·pose 컨테이너의 빌드가 끝난 상태에서 interface 디렉터리에서 실행한다.

```bash
./scripts/record_pose.sh --list
./scripts/record_pose.sh --hand right
./scripts/record_pose.sh --hand left --cases fine_5mm pinch_index
```

기본 실행은 도메인 42에서 카메라와 추정 노드만 시작한다. 기존 노드에 연결할 때는 `ROS_DOMAIN_ID=1 ./scripts/record_pose.sh --existing`처럼 실제 도메인을 지정한다. 기존 제어기는 중지하지 않는다. --hand는 동작 안내와 기록용이며 영상과 포즈에는 양손이 모두 포함된다.

Enter 후 3초 뒤 녹화한다. 총 195초, RGB 640×480 60Hz 기준 약 11GB이므로 13GB 이상 여유를 권장한다. logs/pose/세션별 폴더에 구간마다 MCAP과 JSON을 저장한다. 세 토픽 순서는 영상, 전신, 손이다. matched_frames는 세 토픽의 동일한 원본 시각 수, matched_nonempty는 그중 전신과 손 각각 검출이 있는 프레임 수다. 수신 시각 대신 header.stamp로 비교한다.

미세 이동은 눈금자를 고정하고 같은 손목 기준점을 사용한다. 5·10mm는 지시 거리이며 실측 정답이 아니다. 손가락 접촉 및 파지 성공은 원본 영상을 기준으로 별도 판독한다. 물체 크기와 카메라 위치를 반복 실험에서 유지한다.

기본 미리보기 창은 camera 컨테이너에서 별도 프로세스로 실행한다. READY에서 터미널 Enter를 누르면 3초 뒤 REC로 바뀐다. IMG, BODY, HAND는 기록한 메시지 수이고 아래 Bodies, Hands는 검출 개수다. --는 최근 결과가 없음을 나타낸다. 창 없이 실행할 때는 --no-preview를 추가한다. 미리보기 영상은 저장하지 않는다.
