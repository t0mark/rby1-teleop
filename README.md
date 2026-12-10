# rby1-teleop / sim

RB-Y1 + Inspire 손 MuJoCo 시뮬레이션. 실제 로봇 드라이버(`robot` 브랜치)와 **같은 ROS 하드웨어 인터페이스**를 제공해서,
`interface` 브랜치의 제어 노드가 실제 로봇 대신 이 시뮬에 그대로 명령을 보낸다.

```
interface (vr/vision → 리타게팅 → 제어 노드)
        │  /robot/hw/*, /hand/*
        ├──▶ robot 브랜치: rby1 gRPC · Inspire Modbus 드라이버 (실제 로봇)
        └──▶ sim 브랜치  : MuJoCo (테이블 + 블록 픽앤플레이스)
```

## 폴더 구조

```
sim/
├── docker/
│   ├── Dockerfile          # t0mark251/sim (ROS 2 Jazzy + MuJoCo 3.17)
│   ├── compose.yml         # airlab_hw_sim (시작 시 src/ 빌드 후 대기)
│   └── fastdds_lan.xml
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
docker exec -it airlab_hw_sim bash -ic "ros2 launch rby1_sim sim.launch.py"              # 뷰어 표시
docker exec -it airlab_hw_sim bash -ic "ros2 launch rby1_sim sim.launch.py show_viewer:=false"  # 뷰어 없이
```

평소에는 `interface` 브랜치의 실행 스크립트(`--dev`)가 이 컨테이너에서 노드를 실행한다.

## ROS 인터페이스

| 토픽/서비스 | 타입 | 방향 | 내용 |
|---|---|---|---|
| `/robot/hw/joint_command` | JointState | 입력 | 몸 관절 위치 목표 [rad] (스트림 열린 동안만 적용) |
| `/robot/hw/joint_states` | JointState | 출력 | 몸 22관절 위치·속도·토크 (100 Hz) |
| `/robot/hw/{left,right}/ft_sensor` | WrenchStamped | 출력 | 손목 힘·토크 센서 |
| `/robot/hw/status` | String(JSON) | 출력 | 하드웨어 종류(`device: sim`)·연결·전원·스트림 상태 (latched) |
| `/robot/hw/prepare_control` | Trigger | 서비스 | 전원·서보·제어 관리자 준비 |
| `/robot/hw/start_stream` | Trigger | 서비스 | 현재 자세 유지 후 명령 스트림 열기 (준비 후에만) |
| `/robot/hw/stop_stream` | Trigger | 서비스 | 스트림 닫기 (현재 자세 유지) |
| `/hand/command` | JointState | 입력 | 손가락 굽힘 0(폄)~1(굽힘), 이름 `{left,right}_{little,ring,middle,index,thumb_bend,thumb_rotate}` |
| `/hand/joint_states` | JointState | 출력 | 손가락 굽힘, effort = 손가락 힘 [g] (30 Hz) |
| `/hand/status` | String(JSON) | 출력 | `{device: sim, hands: {...}}` |
| `/sim/reset_scene` | Trigger | 서비스 | 블록 처음 위치로 되돌림 |
| `/robot/control_state` | String(JSON) | 입력 | control 노드 제어 상태: `following`이면 베이스를 테이블 앞(0 m)으로, 그 외(대기·ready 복귀)면 0.4 m 뒤로 이동 |

베이스 앞뒤 이동: 팔을 내린 자세에서 ready로 돌아올 때 관절 보간 경로의 손가락이 테이블 앞 모서리에 걸려 복귀가 멈추는 문제를 막는다. 로봇은 물러난 위치에서 시작하고, 제어 중(following)일 때만 테이블 앞으로 다가간다 (`config/sim.yaml`의 `base_follow_position`, `base_retreat_distance`).

- 스트림 중 `command_timeout`(0.5 s) 동안 목표가 없으면 스트림을 닫고 자세를 유지한다 (실제 로봇 감시와 동일).
- 처음 자세는 ready (0 자세에서 올라오면 손목이 테이블에 걸림).

## 로봇 모델 다시 만들기

`rby1_description`(interface 브랜치 `src/rby1_description`)이 바뀌었을 때만 `sim/` 폴더에서 실행한다.

```bash
docker cp ../interface/src/rby1_description airlab_hw_sim:/tmp/
docker exec -it airlab_hw_sim bash -ic "cd /workspace/src/rby1_sim && python3 -m rby1_sim.build_mjcf \
    --urdf /tmp/rby1_description/urdf/rby1_inspire.urdf --package-root /tmp/rby1_description --output-dir mjcf"
```

GLB 메시 → STL 변환, 관성 없는 손 링크에 볼록 껍질 기반 관성 추가, 몸체 중력 보상·손목 힘 센서 위치를 붙인다.
