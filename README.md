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
│   ├── rby1_driver/              # rby1-sdk gRPC → /rby1/*, launch/robot.launch.py (드라이버 일괄 실행)
│   ├── inspire_driver/           # Inspire RH56E2 Modbus TCP → /rby1/hand/*
│   └── d455_camera/              # D455 컬러 영상 JPEG → /rby1/camera/color/*
├── docker/                       # compose.yml, robot.Dockerfile, ros_entrypoint.sh, fastdds_lan.xml
└── reference/inspireHand/        # Inspire 손 매뉴얼
```

설정은 패키지별 `config.py`에 있다: 로봇 주소·명령 게인(`rby1_driver/config.py`), 손 주소·속도·힘(`inspire_driver/config.py`), 카메라 해상도·JPEG 품질(`d455_camera/config.py`).

## 호스트 준비 (최초 1회)

| 연결 | 설정 |
|---|---|
| 로봇 gRPC | 로봇 내장 PC의 mDNS 이름 `rby1.local:50051`로 접속한다. 유선 경로로 해석되는지 확인한다 |
| Inspire 손 | 손이 연결된 LAN 포트에 호스트 IP `192.168.11.222/24`를 붙인다. 손 주소는 오른손 `192.168.11.211:6000`, 왼손 `192.168.11.210:6000` |
| D455 | 로봇 PC USB에 연결한다. 컨테이너는 USB(189)·V4L(81) 문자 장치만 허용하므로 udev 설정은 필요 없다 |
| interface PC | 같은 `ROS_DOMAIN_ID=0`. `docker/fastdds_lan.xml`의 UDP 화이트리스트에 interface PC와 통신하는 인터페이스가 있어야 한다 (`ip -br link`로 확인) |

Inspire 손 포트에 IP를 자동으로 붙이는 NetworkManager dispatcher 예시 (인터페이스 이름은 호스트마다 다르다):

```bash
# /etc/NetworkManager/dispatcher.d/90-inspire-hand-ip  (root 소유, chmod 755)
HAND_IFACE="enx..."              # 손이 연결된 인터페이스 이름
HAND_HOST_ADDR="192.168.11.222/24"

if [ "$1" = "$HAND_IFACE" ] && [ "$2" = "up" ]; then
    ip addr replace "$HAND_HOST_ADDR" dev "$HAND_IFACE"
    logger -t inspire-hand-ip "$HAND_IFACE 에 $HAND_HOST_ADDR 추가"
fi
```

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

| 방향 | 이름 | 타입 | 설명 |
|---|---|---|---|
| 구독 | `/rby1/joint_command` | `sensor_msgs/JointState` | 몸 관절 22개(torso 6, 양팔 7, head 2) 목표 [rad] (position), 관절 속도 상한 [rad/s] (velocity, 선택). 스트림이 열려 있을 때만 로봇에 보낸다 |
| 구독 | `/rby1/cmd_vel` | `geometry_msgs/Twist` | 이동부 속도 linear.x·y [m/s], angular.z [rad/s]. Control Manager가 활성이면 이동부 스트림을 자동으로 열어 30 Hz로 보낸다 |
| 발행 | `/rby1/joint_states` | `sensor_msgs/JointState` | 관절 측정 위치·속도·토크 (30 Hz) |
| 발행 | `/rby1/status` | `std_msgs/String` (JSON, 마지막 값 유지) | `{device: rby1, connected, streaming, mobility_streaming, power, emo_pressed, ready, control_manager, battery}` |
| 발행 | `/rby1/{left,right}/ft_sensor` | `geometry_msgs/WrenchStamped` | 손목 힘·토크 |
| 서비스 | `/rby1/prepare_control` | `std_srvs/Trigger` | 전원 → 서보 → Control Manager 폴트 리셋 → 머리 PID 게인 → Control Manager 활성화 |
| 서비스 | `/rby1/start_stream`, `stop_stream` | `std_srvs/Trigger` | 명령 스트림 열기·닫기 (닫으면 서보가 잡은 채 현재 자세 유지) |
| 구독 | `/rby1/hand/command` | `sensor_msgs/JointState` | `{side}_{little,ring,middle,index,thumb_bend,thumb_rotate}` 굽힘 0(펼침)~1(굽힘) |
| 발행 | `/rby1/hand/joint_states` | `sensor_msgs/JointState` | 측정 굽힘 0~1, effort = 손가락 힘 [g] |
| 발행 | `/rby1/hand/status` | `std_msgs/String` (JSON, 마지막 값 유지) | `{device: inspire, hands: {left, right: {ready, frozen, errors, temperature}}}` |
| 발행 | `/rby1/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 머리 D455 컬러 영상 JPEG (최대 30 Hz) |
| 발행 | `/rby1/camera/color/camera_info` | `sensor_msgs/CameraInfo` (마지막 값 유지) | 컬러 카메라 내부 파라미터 |

명령 감시: 스트림이 열린 채 0.5초 동안 목표가 없으면 드라이버가 스트림을 닫는다. 로봇도 마지막 명령을 0.5초(`CONTROL_HOLD_TIME_S`)만 유지한다.
cmd_vel이 0.5초 동안 없으면 정지 명령을 3주기 보낸 뒤 이동부 스트림을 닫는다. 몸 스트림(우선순위 3)과 이동부 스트림(우선순위 1)은 따로 열린다.

## 문제 해결

| 증상 | 확인 |
|---|---|
| `로봇 연결 실패`가 반복된다 | `ping rby1.local`, 로봇 전원·네트워크. 드라이버는 5초마다 재연결한다 |
| 로봇이 무선 경로로 연결된다 | `rby1.local`은 로봇 PC의 모든 인터페이스 주소로 해석된다. 필요하면 mDNS가 유선 인터페이스에서만 응답하도록 설정한다 |
| `prepare_control` 실패 | 로그의 `Control Manager` 관련 줄(로봇 로그를 옮겨 적는다)과 비상정지 상태를 본다 |
| 손이 연결되지 않는다 | 24V 전원과 호스트 IP(`192.168.11.222`)를 확인한다. 손 스레드는 재접속을 계속 시도한다 |
| `inspire_hand` 로그에 `응답 정지` | 손 내부 컨트롤러가 멈춘 상태다. 그 손의 24V 전원을 껐다 켠다. 측정값이 다시 변하면 자동으로 준비 상태로 돌아온다 |
| 팔이 명령보다 처진다 | 임피던스 제어의 정상 특성이다(손·어댑터 무게). `IMPEDANCE_GAINS`의 팔 강성으로 줄인다 |
| 카메라 영상이 없다 | 로그의 `D455 열기 실패`·`영상 발행` 주기를 본다. 카메라는 연결될 때까지 2초마다 다시 연다 |
| 컨테이너 셸에서 `ros2`를 못 찾는다 | `docker exec ... bash`는 엔트리포인트를 거치지 않는다. `docker exec -it airlab_hw_robot /ros_entrypoint.sh bash`로 들어간다 |

### 텔레오퍼레이션 연동

자동 이동은 interface의 control이 담당한다. 최초 제어 전에 앞바퀴 전단과 상판 끝 간격을 55 cm로 맞춘다. 양쪽 바퀴 위치(rad)를 /rby1/joint_states에 포함해야 한다. 토르소와 머리는 JointPositionCommand, 양팔은 JointImpedanceControlCommand로 구동한다. 추종 중 토르소 목표는 ready 자세다.
