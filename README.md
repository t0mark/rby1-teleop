# robot

RB-Y1 실로봇 하드웨어를 ROS 2 (Jazzy) 토픽·서비스로 감싸는 드라이버 모음. 로봇 PC에서 상시 실행한다.
명령 변환(IK·리타게팅·안전 검사)은 하지 않는다. 명령은 `interface` 브랜치의 control 노드가 보내고, 같은 인터페이스를 `sim` 브랜치(MuJoCo)도 제공한다.

```
interface (control) ──/rby1/*──────▶ rby1_driver ──gRPC──▶ RB-Y1
                    ──/rby1/hand/*─▶ inspire_driver ──Modbus TCP──▶ Inspire 손 (좌·우)
interface (vr)     ◀──/rby1/camera/color/*── d455_camera ◀──USB── 머리 D455
```

## 폴더 구조

```
robot/
├── src/                          # colcon 워크스페이스 (컨테이너에 마운트)
│   ├── rby1_interfaces/          # 전용 메시지 (RobotStatus, HandStatus, HandSideStatus, Tactile, TactileSection)
│   ├── rby1_driver/              # rby1-sdk gRPC → /rby1/*, launch/robot.launch.py (드라이버 일괄 실행, namespace rby1)
│   ├── inspire_driver/           # Inspire RH56E2 Modbus TCP → /rby1/hand/*
│   └── d455_camera/              # D455 컬러 영상 JPEG → /rby1/camera/color/*
├── docker/                       # compose.yml, robot.Dockerfile, ros_entrypoint.sh, fastdds_lan.xml
└── reference/                    # inspireHand/ (Inspire 손 매뉴얼·SDK), ros-sdk/ (RB-Y1 URDF·ROS 참고 패키지)
```

설정은 패키지별 `config.py`에 있다: 로봇 주소·명령 게인(`rby1_driver/config.py`), 손 URDF 관절·주소·속도·힘·택타일 주기(`inspire_driver/config.py`), 카메라 해상도·JPEG 품질(`d455_camera/config.py`).

## 호스트 준비 (최초 1회)

| 연결 | 설정 |
|---|---|
| 로봇 gRPC | 로봇 내장 PC의 mDNS 이름 `rby1.local:50051`로 접속한다. 유선 경로로 해석되는지 확인한다 |
| 랜 허브 | 손·외부 PC·VR·공유기를 랜 허브 하나에 연결하고, 허브는 로봇 PC의 `eth0`/`eth1`(둘 다 `br0`에 묶임)에 꽂는다. `br0`에 서브넷별 호스트 IP를 함께 붙인다 (아래 netplan 참고) |
| Inspire 손 | 호스트 IP `192.168.11.222/24`(br0). 손 주소는 오른손 `192.168.11.211:6000`, 왼손 `192.168.11.210:6000` |
| D455 | 로봇 PC USB에 연결한다. 컨테이너는 USB(189)·V4L(81) 문자 장치만 허용하므로 udev 설정은 필요 없다 |
| interface PC·VR | 같은 `ROS_DOMAIN_ID=0`. 유선은 `10.42.0.x/24` 고정 IP(게이트웨이 없음, br0에 DHCP 없음), 로봇 PC는 `10.42.0.1`. `docker/fastdds_lan.xml`의 UDP 화이트리스트에 그 경로가 있어야 한다 |

`br0` 서브넷 (`/etc/netplan/01-network-manager-all.yaml`, 적용: `sudo netplan generate && sudo networkctl reload && sudo networkctl reconfigure br0`):

```yaml
  bridges:
    br0:
      interfaces: [eth0, eth1]
      addresses: [192.168.30.1/24, 192.168.11.222/24, 10.42.0.1/24]
```

| 서브넷 | 로봇 PC | 상대 장치 |
|---|---|---|
| `192.168.30.0/24` | `192.168.30.1` | 로봇 내장 LiDAR `.10`, `.11` (로봇 기본 구성, 변경 금지) |
| `192.168.11.0/24` | `192.168.11.222` | Inspire 손 `.210`(왼손), `.211`(오른손) |
| `10.42.0.0/24` | `10.42.0.1` | 외부 PC·VR·공유기 (고정 IP) |

공유기를 허브에 붙일 때는 AP(브리지) 모드로 쓰거나 LAN 대역을 `10.42.0.x`로 맞춘다. `192.168.0.x`는 로봇 PC Wi-Fi 대역과 겹치므로 피하고, DHCP 서버는 한 곳에서만 켠다.

## 실행

```bash
docker compose -f docker/compose.yml build
docker compose -f docker/compose.yml up -d          # 빌드 후 세 드라이버 실행
docker compose -f docker/compose.yml logs -f robot  # 로그
```

- 컨테이너는 시작할 때 마운트된 `src/`를 빌드하고 `ros2 launch rby1_driver robot.launch.py`를 실행한다. 코드를 고친 뒤에는 `docker compose -f docker/compose.yml restart robot`.
- 손·카메라 없이 실행: `DRIVER_ARGS="hand:=false camera:=false" docker compose -f docker/compose.yml up -d`
- `restart: unless-stopped`라 재부팅·비정상 종료 뒤 자동으로 다시 뜬다 (`stop`으로 직접 멈춘 경우는 제외).
- **주의**: rby1 드라이버는 연결하면서 로봇 전원이 꺼져 있으면 켠다. 서보·Control Manager는 `/rby1/prepare_control` 호출 때만 켠다.

## ROS 인터페이스

노드는 상대 이름을 쓰고 `robot.launch.py`가 namespace `rby1`을 준다 (`namespace:=` 인자로 변경 가능). 아래는 최종 이름이다.

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 구독 | `/rby1/joint_command` | `sensor_msgs/JointState` | 몸 관절 22개(torso 6, 양팔 7, head 2) 목표 [rad] (position만 사용). 스트림이 열려 있을 때만 로봇에 보낸다 |
| 구독 | `/rby1/cmd_vel` | `geometry_msgs/Twist` | 이동부 속도 linear.x·y [m/s], angular.z [rad/s]. Control Manager가 활성이면 이동부 스트림을 자동으로 열어 30 Hz로 보낸다 |
| 발행 | `/rby1/joint_states` | `sensor_msgs/JointState` | 관절 측정 위치·속도·토크 (30 Hz) |
| 발행 | `/rby1/status` | `rby1_interfaces/RobotStatus` (마지막 값 유지) | connected, streaming, mobility_streaming, power, emo_pressed, ready, control_manager (10 Hz) |
| 발행 | `/rby1/battery_state` | `sensor_msgs/BatteryState` | 배터리 전압 [V]·잔량 percentage [0~1] (10 Hz) |
| 발행 | `/rby1/{left,right}/ft_sensor` | `geometry_msgs/WrenchStamped` | 손목 힘·토크 |
| 서비스 | `/rby1/prepare_control` | `std_srvs/Trigger` | 전원 → 서보 → Control Manager 폴트 리셋 → 머리 PID 게인 → Control Manager 활성화 |
| 서비스 | `/rby1/start_stream`, `stop_stream` | `std_srvs/Trigger` | 명령 스트림 열기·닫기 (닫으면 서보가 잡은 채 현재 자세 유지). Control Manager가 비활성이면 `start_stream`은 바로 실패한다 (`prepare_control` 먼저) |
| 파라미터 | `/rby1/rby1_driver` `velocity_limit.<관절>` | double [rad/s] | 관절 속도 상한 (0 = 없음, 기본). 토르소·팔·머리 구성요소의 관절이 모두 0보다 클 때 그 구성요소 명령에 싣는다. 실행 중 `ros2 param set`으로 변경 |
| 구독 | `/rby1/hand/command` | `sensor_msgs/JointState` | 손 구동 관절 목표 [rad] (position). 한 손의 관절 6개가 모두 있는 손만 반영 |
| 발행 | `/rby1/hand/joint_states` | `sensor_msgs/JointState` | 손 구동 관절 측정 [rad] (position만, 30 Hz) |
| 발행 | `/rby1/hand/status` | `rby1_interfaces/HandStatus` (마지막 값 유지) | 손별 side, ready, frozen, joint_names, error, temperature [°C], actuator_force [N] (10 Hz) |
| 발행 | `/rby1/hand/{left,right}/tactile` | `rby1_interfaces/Tactile` | 택타일 구역 17개(손가락 tip·nail·pad, 엄지 middle, palm)별 name·rows·cols·values(행 우선 원시값 0~4095). frame `{side}_base_link`, 손마다 20 Hz (`HAND_TACTILE_RATE_HZ`, 0이면 끔) |
| 발행 | `/rby1/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 머리 D455 컬러 영상 JPEG (최대 30 Hz) |
| 발행 | `/rby1/camera/color/camera_info` | `sensor_msgs/CameraInfo` (마지막 값 유지) | 컬러 카메라 내부 파라미터 |

손 구동 관절은 URDF(`reference/ros-sdk/urdf/inspire_hand_ros.urdf.xacro`)의 이름을 쓴다: `{side}_{little,ring,middle,index}_1_joint`, `{side}_thumb_2_joint`(엄지 굽힘), `{side}_thumb_1_joint`(엄지 회전).
범위는 0(펼침) ~ 상한 [rad](손가락 1.4381, thumb_2 0.5864, thumb_1 1.1641)이고, 손 레지스터(1000 펼침 ~ 0 굽힘)와 선형으로 대응한다. mimic 관절은 robot_state_publisher가 URDF로 계산한다.

명령 감시: 스트림이 열린 채 0.5초 동안 목표가 없으면 드라이버가 스트림을 닫는다. 로봇도 마지막 명령을 0.5초(`CONTROL_HOLD_TIME_S`)만 유지한다.
cmd_vel이 0.5초 동안 없으면 정지 명령을 3주기 보낸 뒤 이동부 스트림을 닫는다. 몸 스트림(우선순위 3)과 이동부 스트림(우선순위 1)은 따로 열린다.

## 문제 해결

| 증상 | 확인 |
|---|---|
| `로봇 연결 실패`가 반복된다 | `ping rby1.local`, 로봇 전원·네트워크. 드라이버는 5초마다 재연결한다 |
| 로봇이 무선 경로로 연결된다 | `rby1.local`은 로봇 PC의 모든 인터페이스 주소로 해석된다. 필요하면 mDNS가 유선 인터페이스에서만 응답하도록 설정한다 |
| `prepare_control` 실패 | 로그의 `Control Manager` 관련 줄(로봇 로그를 옮겨 적는다)과 비상정지 상태를 본다 |
| 손이 연결되지 않는다 | 24V 전원, 허브 링크(`ip -br link show dev eth0`·`eth1`), `br0`의 호스트 IP(`192.168.11.222`), `ip neigh show dev br0`에서 손 MAC이 보이는지 확인한다. 손 스레드는 재접속을 계속 시도한다 |
| `inspire_hand` 로그에 `응답 정지` | 손 내부 컨트롤러가 멈춘 상태다. 그 손의 24V 전원을 껐다 켠다. 측정값이 다시 변하면 자동으로 준비 상태로 돌아온다 |
| 팔이 명령보다 처진다 | 임피던스 제어의 정상 특성이다(손·어댑터 무게). `IMPEDANCE_GAINS`의 팔 강성으로 줄인다 |
| 카메라 영상이 없다 | 로그의 `D455 열기 실패`·`영상 발행` 주기를 본다. 카메라는 연결될 때까지 2초마다 다시 연다 |
| 택타일 값이 오지 않는다 | `inspire_hand` 로그의 `택타일 접속`·`택타일: N Hz` 줄을 본다. 택타일은 손마다 구동과 별도의 Modbus 접속을 쓴다 |
| 컨테이너 셸에서 `ros2`를 못 찾는다 | `docker exec ... bash`는 엔트리포인트를 거치지 않는다. `docker exec -it airlab_hw_robot /ros_entrypoint.sh bash`로 들어간다 |

### 텔레오퍼레이션 연동

자동 이동은 interface의 control이 담당한다. 최초 제어 전에 앞바퀴 전단과 상판 끝 간격을 55 cm로 맞춘다. 양쪽 바퀴 위치(rad)를 /rby1/joint_states에 포함해야 한다. 토르소와 머리는 JointPositionCommand, 양팔은 JointImpedanceControlCommand로 구동한다. 추종 중 토르소 목표는 ready 자세다.
