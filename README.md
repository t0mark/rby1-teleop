# vision_teleop

RealSense 카메라 영상으로 사람의 전신·손 자세를 추정해 RB-Y1 로봇(팔·머리·Inspire 손)을 원격 조종하는 ROS 2 (Jazzy) 파이프라인.

```
RealSense ─▶ pose (Multi-HMR 전신 + WiLoR 손) ─▶ teleop_retarget ─▶ 로봇 PC (vr-teleop)
                                    └──────▶ viz (RViz)
```

## 폴더 구조

```
vision_teleop/
├── docker/
│   ├── compose.yml          # utils, pose 컨테이너 정의
│   ├── fastdds_lan.xml      # 로봇 PC 유선 통신용 DDS 프로필
│   ├── pose/Dockerfile      # GPU 추론 (Multi-HMR, WiLoR, 리타게팅)
│   └── utils/Dockerfile     # RealSense, RViz, 서비스 호출
├── ros/
│   ├── pose_estimation/     # 카메라·포즈 추정·시각화 노드
│   ├── pose_msgs/           # BodyPose, HandPose 메시지
│   ├── teleop_retarget/     # 팔·머리·손 리타게팅 노드
│   └── rby1_description/    # RB-Y1 URDF·메시
├── scripts/                 # 실행·종료·네트워크 설정 스크립트
├── src/                     # Multi-HMR, WiLoR, dex-urdf 소스
├── reference/               # 참고 코드 (vr-teleop 등)
├── checkpoints/             # 모델 가중치 (git 제외, Hugging Face에서 받음)
└── logs/                    # 실행 로그 (git 제외)
```

## 설치 (새 PC)

### 1. 요구 사항

- Ubuntu + NVIDIA GPU, NVIDIA 드라이버
- Docker, Docker Compose, NVIDIA Container Toolkit
- Hugging Face CLI (`pip install -U huggingface_hub`)

### 2. 코드 받기

```bash
git clone -b vision https://github.com/t0mark/<저장소 이름>.git vision_teleop
cd vision_teleop
```

### 3. 가중치 받기

가중치는 private 저장소 [t0mark/rby1-teleop](https://huggingface.co/t0mark/rby1-teleop)에 있습니다. 접근 권한이 있는 계정으로 로그인한 뒤 받습니다.

```bash
hf auth login
hf download t0mark/rby1-teleop --local-dir checkpoints
```

받은 뒤 구조는 아래와 같아야 합니다. `src/WiLoR/pretrained_models/`, `src/WiLoR/mano_data/`는 이 폴더를 가리키는 상대 경로 심볼릭 링크라서 따로 손댈 필요가 없습니다.

```
checkpoints/
├── wilor/        wilor_final.ckpt, detector.pt, MANO_RIGHT.pkl
├── multihmr/     multiHMR_672_{S,B,L}.pt, smpl_mean_params.npz, smplx/SMPLX_NEUTRAL.npz
└── torch_hub/    DINOv2 백본 코드 (오프라인 실행용)
```

> MANO·SMPL-X 파일은 라이선스상 재배포가 금지돼 있습니다. 저장소를 public으로 바꾸지 마세요.

### 4. 로봇 PC 유선 연결 (1회)

로봇 PC(`10.42.0.1`)와 유선으로 연결하고 호스트에 고정 IP `10.42.0.2`와 UDP 버퍼를 설정합니다.

```bash
ip -br link                                   # 유선 포트 이름 확인
sudo scripts/setup_robot_lan.sh <유선 포트 이름>
```

### 5. 이미지 빌드

```bash
docker compose -f docker/compose.yml build
```

## 실행

| 명령 | 동작 |
|---|---|
| `scripts/run_teleop.sh` | 전체 파이프라인 실행 + 로그 출력. Ctrl+C나 창 닫기로 종료 |
| `scripts/run_hand.sh` | 팔·머리는 ready 자세로 고정하고 손만 따라감 |
| `scripts/start_pose.sh [--hand-only]` | 노드를 백그라운드로 실행 |
| `scripts/stop_pose.sh` | 로봇 제어 해제(`/robot/stop`) 후 노드 종료 (컨테이너는 유지) |

`start_pose.sh`는 컨테이너를 띄우고 ROS 패키지 빌드를 기다린 뒤, pose 노드 준비가 끝나면 로봇 PC에 `/robot/start`를 호출합니다. 실행 로그는 `logs/<날짜_시간>/`에 노드별로 저장됩니다.

컨테이너까지 내리려면:

```bash
docker compose -f docker/compose.yml down
```

## 컨테이너

| 서비스 | 컨테이너 | 이미지 | 역할 |
|---|---|---|---|
| utils | `airlab_hw_utils` | `t0mark251/utils` | RealSense 카메라, viz, RViz, 서비스 호출 |
| pose | `airlab_hw_pose` | `t0mark251/pose` | 포즈 추정(GPU), 리타게팅 |

- 두 컨테이너 모두 `network_mode: host`, `ROS_DOMAIN_ID=0`, Fast DDS(`docker/fastdds_lan.xml`)를 씁니다.
- 시작할 때 마운트된 `ros/`를 컨테이너 안 `/root/ros_ws`에 빌드합니다.
- `torch.compile` 캐시는 `checkpoints/torch_compile_cache/`에 저장됩니다. 새 PC에서 처음 실행하면 다시 만들어지느라 준비가 오래 걸립니다.

## 문제 해결

- **pose 노드 준비 실패**: `logs/<최신>/pose.log`를 확인합니다. 가중치 경로가 비어 있지 않은지 먼저 봅니다.
- **`MANO_RIGHT.pkl` 없음 경고**: 손 추론을 빼고 전신만 실행됩니다. 3단계 가중치 다운로드를 확인합니다.
- **`/robot/start` 호출 실패**: 로봇 PC 서비스가 떠 있는지, `ping 10.42.0.1`이 되는지 확인합니다.
- **RViz 창이 안 뜸**: 호스트에서 `xhost +local:docker`를 실행합니다(`start_pose.sh`가 자동으로 실행함).
