# rby1-teleop / sim

RB-Y1 + Inspire 손 MuJoCo 시뮬레이션. 실제 로봇 드라이버(`robot` 브랜치)와 **같은 ROS 하드웨어 인터페이스**를 제공해서,
`interface` 브랜치의 제어 노드가 실제 로봇 대신 이 시뮬에 그대로 명령을 보낸다.

```
interface (vr/vision → 리타게팅 → 제어 노드)
        │  /rby1/*, /rby1/hand/*
        ├──▶ robot 브랜치: rby1 gRPC · Inspire Modbus 드라이버 (실제 로봇)
        └──▶ sim 브랜치  : MuJoCo (테이블 + 블록 픽앤플레이스)
```

## 폴더 구조

```
sim/
├── docker/
│   ├── Dockerfile          # t0mark251/sim (ROS 2 Jazzy + MuJoCo 3.17)
│   └── compose.yml         # airlab_hw_sim (시작 시 src/ 빌드 후 대기)
└── src/rby1_sim/
    ├── config/sim.yaml     # 처음 자세(ready), 발행 주기, 명령 끊김 시간, 뷰어
    ├── launch/sim.launch.py
    ├── mjcf/
    │   ├── scene.xml       # 바닥·테이블·블록 3개·서보·손가락 연동·힘 센서
    │   ├── rby1_inspire.xml  # URDF 에서 변환한 로봇 (build_mjcf 생성물)
    │   └── meshes/*.stl
    └── rby1_sim/
        ├── sim_node.py     # ROS 인터페이스 + 실시간 물리 루프 + 뷰어
        ├── mujoco_world.py # MuJoCo 모델·상태 접근 (목표 적용, 측정값, 장면 초기화)
        └── build_mjcf.py   # rby1_description URDF → MJCF 변환
```

## 실행

```bash
xhost +local:root                      # 뷰어 창 허용 (호스트, 한 번)
cd docker && docker compose up -d      # 컨테이너 시작 + colcon 빌드
docker exec -it airlab_hw_sim bash -c "source /root/ros_ws/install/setup.bash && ros2 launch rby1_sim sim.launch.py"              # 뷰어 표시
docker exec -it airlab_hw_sim bash -c "source /root/ros_ws/install/setup.bash && ros2 launch rby1_sim sim.launch.py show_viewer:=false"  # 뷰어 없이
```

평소에는 `interface` 브랜치의 실행 스크립트(`--dev`)가 이 컨테이너에서 노드를 실행한다.

## ROS 인터페이스

| 토픽/서비스 | 타입 | 방향 | 내용 |
|---|---|---|---|
| `/rby1/joint_command` | JointState | 입력 | 몸 관절 위치 목표 [rad] (스트림 열린 동안만 적용) |
| `/rby1/joint_states` | JointState | 출력 | 몸 22관절 및 바퀴 2축 위치·속도·토크 (100 Hz) |
| `/rby1/{left,right}/ft_sensor` | WrenchStamped | 출력 | 손목 힘·토크 센서 |
| `/rby1/status` | rby1_interfaces/RobotStatus | 출력 | 연결·전원·스트림·Control Manager 상태 (latched, 10 Hz) |
| `/rby1/battery_state` | BatteryState | 출력 | 배터리 48 V·100% 고정 (10 Hz) |
| `/rby1/prepare_control` | Trigger | 서비스 | 전원·서보·제어 관리자 준비 |
| `/rby1/start_stream` | Trigger | 서비스 | 현재 자세 유지 후 명령 스트림 열기 (준비 후에만) |
| `/rby1/stop_stream` | Trigger | 서비스 | 스트림 닫기 (현재 자세 유지) |
| `/rby1/hand/command` | JointState | 입력 | 손 구동 관절 목표 [rad], 이름 `{side}_{little,ring,middle,index}_1_joint`, `{side}_thumb_2_joint`(엄지 굽힘), `{side}_thumb_1_joint`(엄지 회전) |
| `/rby1/hand/joint_states` | JointState | 출력 | 손 구동 관절 측정 [rad] (position만, 30 Hz) |
| `/rby1/hand/status` | rby1_interfaces/HandStatus | 출력 | 손별 준비·오류·구동기 힘 [N] (latched, 10 Hz) |
| `/rby1/camera/color/image_raw/compressed` | CompressedImage | 출력 | 머리 D455 컬러 영상 렌더링 (JPEG, 640x480, 30 Hz, `camera_color_optical_frame`) |
| `/rby1/camera/color/camera_info` | CameraInfo | 출력 | 머리 카메라 내부 파라미터 (latched, MJCF `head_camera` 화각 기준) |
| `/sim/reset_scene` | Trigger | 서비스 | 블록 처음 위치로 되돌림 |
| `/rby1/cmd_vel` | Twist | 입력 | linear.x 전후진 속도 [m/s], 0.5초 수신 중단 시 정지 |

손 관절각은 굽힘(0 폄 ~ 1 굽힘) × 상한(손가락 1.4381, thumb_2 0.5864, thumb_1 1.1641 rad)으로 robot 브랜치 `inspire_driver`와 같다. 메시지 패키지 `src/rby1_interfaces`는 robot 브랜치 것을 복사한 것이다. 택타일(`/rby1/hand/{side}/tactile`)은 시뮬에서 발행하지 않는다.

공통 제어기가 베이스를 대기 x = -0.40 m에서 추종 x = -0.15 m로 이동시킨다. 앞바퀴 전단은 베이스 기준 0.328 m, 상판 가까운 끝은 월드 x = 0.478 m다. 직진 슬라이드 이동량을 반경 0.10 m 바퀴의 각도로 환산해 발행한다. 토르소 6축은 초기 자세로 고정한다.

- 스트림 중 `command_timeout`(0.5 s) 동안 목표가 없으면 스트림을 닫고 자세를 유지한다 (실제 로봇 감시와 동일).
- 처음 자세는 ready (0 자세에서 올라오면 손목이 테이블에 걸림).

## 로봇 모델 다시 만들기

`rby1_description`(interface 브랜치 `ros/rby1_description`)이 바뀌었을 때만 `sim/` 폴더에서 실행한다.

```bash
docker cp ../interface/ros/rby1_description airlab_hw_sim:/tmp/
docker exec -it airlab_hw_sim bash -ic "cd /workspace/src/rby1_sim && python3 -m rby1_sim.build_mjcf \
    --urdf /tmp/rby1_description/urdf/rby1_inspire.urdf --package-root /tmp/rby1_description --output-dir mjcf"
```

GLB 메시 → STL 변환, 관성 없는 손 링크에 볼록 껍질 기반 관성 추가, 몸체 중력 보상·손목 힘 센서 위치를 붙인다.
