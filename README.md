# vision_teleop

RealSense 카메라 영상으로 사람의 전신·손 자세를 추정해 RB-Y1 로봇(팔·머리·Inspire 손)을 원격 조종하는 ROS 2 (Jazzy) 파이프라인.

```
RealSense ─▶ pose (FAB 전신 + FAH 손) ─▶ teleop_retarget ─▶ 로봇 PC (robot_control)
                         └──────▶ viz (RViz)
```

## 폴더 구조

```
vision_teleop/
├── docker/
│   ├── compose.yml          # utils, pose, robot(dev) 컨테이너 정의
│   ├── fastdds_lan.xml      # 로봇 PC 유선 통신용 DDS 프로필
│   ├── pose/Dockerfile      # GPU 추론 (FAB, FAH, 리타게팅)
│   └── utils/Dockerfile     # RealSense, RViz, 서비스 호출
├── src/                     # 소스 코드 (ROS 무관, 컨테이너에 마운트, pose 는 시작 시 pip -e 설치)
│   ├── FAB/                 # 전신 포즈 추정 (외부 저장소, git 제외)
│   ├── FAH/                 # 손 포즈 추정 (외부 저장소, git 제외)
│   └── retarget/            # 사람 포즈 → 팔(해석적 IK)·머리·Inspire 손 관절 리타게팅, MHR70 관절 인덱스(mhr70.py)
├── ros/                     # src/ 를 감싸는 ROS 노드·메시지
│   ├── pose_estimation/     # 카메라·포즈 추정·시각화 노드
│   ├── pose_msgs/           # BodyPose, HandPose 메시지
│   ├── teleop_retarget/     # 리타게팅 노드 (src/retarget 사용)
│   ├── teleop_msgs/         # robot_control 과 공유하는 인터페이스 중 SetMode 서비스
│   └── rby1_description/    # RB-Y1·Inspire 손 URDF·메시, 로봇 관절 상태 중계
├── scripts/                 # 실행·종료·네트워크 설정 스크립트
├── patches/                 # 외부 저장소(FAH) 패치
├── checkpoints/             # 모델 가중치 (git 제외)
└── logs/                    # 실행 로그 (git 제외)
```

## 설치 (새 PC)

### 1. 요구 사항

- Ubuntu + NVIDIA GPU, NVIDIA 드라이버
- Docker, Docker Compose, NVIDIA Container Toolkit
- Hugging Face CLI (`pip install -U huggingface_hub`)
- Hugging Face 계정 ([SAM 3D Body](https://huggingface.co/facebook/sam-3d-body-dinov3) 라이선스 동의 필요)
- MANO 계정 ([mano.is.tue.mpg.de](https://mano.is.tue.mpg.de))

### 2. 코드 받기

```bash
git clone -b vision https://github.com/t0mark/<저장소 이름>.git vision_teleop
cd vision_teleop
```

FAB·FAH는 외부 저장소라 이 저장소에 포함돼 있지 않습니다. `src/`에 따로 받고 검증한 commit으로 맞춥니다. 이미지에는 들어가지 않고 실행 시 마운트되므로, 이미지 빌드는 FAB·FAH 없이도 됩니다.

```bash
git clone https://github.com/noahcao/FAB src/FAB
git -C src/FAB checkout 181e5bdc026cafa6144737a0a3984a13dfbb688f
git clone https://github.com/noahcao/FAH src/FAH
git -C src/FAH checkout 4c0902aab99edc3d2d20f0faa95b255783dd3913
patch -d src/FAH -p1 < patches/fah_place_2d.patch
```

`patches/fah_place_2d.patch`는 FAH 손 피팅의 2D 정렬(`fah.mhr_fit.place_2d`)이 OpenCV 4.x에서도 동작하도록 `solvePnP` 입력 형상을 (3, 1)로 맞춥니다(pose 이미지는 cv_bridge 때문에 numpy 1.x, OpenCV 4.10 고정).

### 3. 이미지 빌드, 컨테이너 기동

```bash
docker compose -f docker/compose.yml build
docker compose -f docker/compose.yml up -d utils pose
```

`--dev`용 `robot` 이미지는 여기서 빌드하지 않습니다. robot_control 저장소에서 빌드해 올린 이미지(robot_control 코드 포함)를 받아 씁니다.

```bash
docker compose -f docker/compose.yml pull robot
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
python /workspace/src/FAH/bench/convert_mano.py mano_v1_2/models fah/mano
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
| `scripts/run_body_hand.sh [--dev]` | 휴먼+핸드: 팔·머리·손 모두 추종 |
| `scripts/run_body.sh [--dev]` | 휴먼 전용: 팔·머리만 추종, 손 추론·명령 끔 |
| `scripts/run_hand.sh [--dev]` | 핸드 전용: 팔·머리는 ready 자세 고정, 손만 추종 |

| 옵션 | 동작 |
|---|---|
| `--dev` | 실제 로봇 대신 이 PC의 `robot` 컨테이너에서 robot_control을 시뮬 로봇·손(`TELEOP_MODE=dev`)으로 실행. LAN의 실제 로봇 PC와 섞이지 않도록 `ROS_DOMAIN_ID=1`로 실행 |

`run_*.sh`는 컨테이너를 띄우고 ROS 패키지 빌드를 기다린 뒤, pose 노드 준비가 끝나면 `/robot/start`를 호출합니다. teleop 로그에 제어 상태 전이가 없으면 다시 요청하고, 이후 로그를 실시간으로 보여 줍니다. 실행 중 `s` 키로 `/robot/start`, `x` 키로 `/robot/stop`(제어 해제, 노드 유지)을 호출합니다. Ctrl+C나 창 닫기로 `/robot/stop` 호출 후 노드를 종료합니다(컨테이너는 유지). 다른 `run_*.sh`가 실행 중이면 시작하지 않습니다. 실행 로그는 `logs/<날짜_시간>/`에 노드별로 저장됩니다.

컨테이너까지 내리려면:

```bash
docker compose -f docker/compose.yml down
```

## 컨테이너

| 서비스 | 컨테이너 | 이미지 | 역할 |
|---|---|---|---|
| utils | `airlab_hw_utils` | `t0mark251/utils` | RealSense 카메라, viz, RViz, 서비스 호출 |
| pose | `airlab_hw_pose` | `t0mark251/pose` | 포즈 추정(GPU), 리타게팅 |
| robot | `airlab_hw_robot` | `t0mark251/rby1-web-teleop-robot` | `--dev` 전용, robot_control 시뮬 로봇·손 (코드는 이미지에 포함, robot_control 저장소에서 빌드) |

- 모든 컨테이너가 `network_mode: host`, `ROS_DOMAIN_ID=0`, Fast DDS(`docker/fastdds_lan.xml`)를 씁니다. `--dev` 실행 노드만 `ROS_DOMAIN_ID=1`을 씁니다.
- utils·pose는 시작할 때 마운트된 `ros/`를 컨테이너 안 `/root/ros_ws`에 빌드합니다.
- pose는 `src/`를 마운트하고 컨테이너 시작 시 FAB·FAH·retarget을 편집 모드(pip -e)로 설치하므로 `src/` 수정은 노드 재시작만으로 반영됩니다. 이미지에는 의존 라이브러리만 들어 있습니다. FAB·FAH가 같은 최상위 패키지 `bench`를 갖고 있어 `PYTHONPATH`로는 함께 import할 수 없습니다.
- utils도 viz 노드의 몸통 좌표계 계산을 위해 `src/retarget`을 마운트하고 `PYTHONPATH`로 import합니다.
- `torch.compile` 캐시는 `checkpoints/torch_compile_cache/`에 저장됩니다. 처음 실행하면 FAB 컴파일에 2분가량 걸리고, 이후에는 약 40초면 준비됩니다.

## ROS 인터페이스

### 포즈 추정 (utils → pose → teleop, viz)

| 이름 | 타입 | 설명 |
|---|---|---|
| `/pose/camera/color/image_raw`, `.../camera_info` | `sensor_msgs/Image`, `CameraInfo` | 포즈 추정용 RealSense 컬러 영상 (640x480), 내부 파라미터 |
| `/pose/bodies` | `pose_msgs/BodyPoseArray` | 대상 1명 전신, MHR70 관절 70점 3D·2D (카메라 좌표 [m]), `track_id` |
| `/pose/hands` | `pose_msgs/HandPoseArray` | 좌/우 손 최대 1개씩, 21점 3D·2D (카메라 좌표 [m]) |

### 로봇 인터페이스 (teleop ↔ robot_control)

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| teleop → 로봇 | `/robot/joint_target` | `sensor_msgs/JointState` | `{left,right}_arm_0~6` + `head_0`, `head_1` 관절 목표 [rad] (팔 joint 모드) |
| teleop → 로봇 | `/robot/hand_target` | `sensor_msgs/JointState` | `{side}_{little,ring,middle,index,thumb_bend,thumb_rotate}` Inspire 각도 0~1000 (1000 = 펼침) |
| 로봇 → teleop | `/robot/control_state` | `std_msgs/String` (JSON, 마지막 값 유지) | `{mode: idle·returning·following, sync_epoch, arm_modes: {left, right: cartesian·joint}, disarm_reason}` |
| 로봇 → teleop | `/robot/joint_states` | `sensor_msgs/JointState` | 로봇 관절 측정값 [rad] (머리 기준, 제자리 유지) |
| 로봇 → teleop | `/robot/joint_commands` | `sensor_msgs/JointState` | 로봇 관절 명령값 [rad] (제어 중 제자리 유지) |
| teleop → 로봇 | `/robot/ready` | `std_srvs/Trigger` | 대상 사람 변경·재검출·놓침 시 ready 자세 복귀 |
| teleop → 로봇 | `/robot/{left,right}/set_control_mode` | `teleop_msgs/SetMode` | 팔 제어 모드 전환 (teleop은 joint 모드로 설정) |
| run_*.sh → 로봇 | `/robot/start`, `/robot/stop` | `std_srvs/Trigger` | 로봇 제어 시작·해제 |

손가락 값 단위: `/robot/hand_target`은 Inspire 각도 0~1000(1000 = 펼침)이고, robot_control이 `굽힘 = 1 − 값/1000`으로 바꿔 `/hand/*` 토픽에서는 굽힘 0(펼침)~1(굽힘)로 씁니다.

### 시각화 (utils)

| 이름 | 타입 | 설명 |
|---|---|---|
| `/hand/joint_states` | `sensor_msgs/JointState` | robot_control 손 측정값, `{side}_{손가락}` 굽힘 0~1 |
| `/rby1/joint_states` | `sensor_msgs/JointState` | `/robot/joint_states` + `/hand/joint_states` → URDF 관절각 (robot_state_publisher 입력) |
| `/pose/overlay` | `sensor_msgs/Image` | 2D 키포인트 오버레이 영상 |
| `/pose/markers` | `visualization_msgs/MarkerArray` | 3D 키포인트 마커 (`human` 프레임 = 사람 몸통 좌표계, 로봇 옆 배치) |

## 문제 해결

- **pose 노드 준비 실패**: `logs/<최신>/pose.log`를 확인합니다. `checkpoints/fab`, `checkpoints/fah` 구조가 위와 같은지 먼저 봅니다.
- **`MANO_RIGHT.pkl` 없음 경고**: 손 추론을 빼고 전신만 실행됩니다. `checkpoints/fah/mano/`를 확인합니다.
- **`/robot/start` 호출 실패**: 로봇 PC 서비스가 떠 있는지, `ping rby1.local`이 되는지, `docker/fastdds_lan.xml`의 포트 이름이 `ip -br link`의 랜 포트와 같은지 확인합니다. `--dev`라면 `logs/<최신>/robot.log`를 봅니다.
- **RViz 창이 안 뜸**: 호스트에서 `xhost +local:docker`를 실행합니다(`run_*.sh`가 자동으로 실행함).
