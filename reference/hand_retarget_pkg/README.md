# RB-Y1 Inspire 양손 비전 텔레옵 (MCP 기준 리타게팅)

카메라 한 대로 사람 양손을 추정(WiLoR)하고, MCP 관절 기준 벡터 리타게팅(dex-retargeting)으로
Inspire Hand(RH56, 6자유도) 양손 관절각을 계산해 RB-Y1 UPC로 보낸다. 팔은 다루지 않는다.

## 파일
| 파일 | 실행 위치 | 역할 |
|---|---|---|
| `wilor_teleop_mcp_bimanual.py` | GPU PC (conda `wilor`) | 손 추정 + 리타게팅 + UDP 전송 (핵심) |
| `inspire_hand_right_mcp.yml` | GPU PC | 리타게팅 설정 (MCP 기준 벡터) |
| `hand_server.py` | RB-Y1 UPC | UDP로 받은 명령을 핸드(Modbus TCP)에 쓰기 |
| `cam_server.py` | RB-Y1 UPC | UPC에 꽂은 RealSense 영상을 GPU PC로 전송 (선택) |

## 리타게팅 핵심 (inspire_hand_right_mcp.yml)
- dex-retargeting `vector` 방식. 사람 21점(MANO 순서) 벡터와 로봇 링크 벡터의 차이를 최소화.
- 네 손가락: **MCP(proximal 링크) → 손끝** 벡터 (사람 5/9/13/17 → 8/12/16/20)
- 엄지: 손목(base) → 엄지끝 (사람 0 → 4) 유지
- scaling_factor 1.15, low_pass_alpha 0.2
- 기본 설정(손목 → 손끝)은 Inspire의 긴 손바닥(손목–MCP 약 13.6 cm) 때문에 편 손에서도 손가락이 굽음 → MCP 기준으로 해결
- 왼손도 같은 설정(오른손 URDF)으로 리타게팅하고, 명령만 왼손 핸드로 보낸다

## 출력 (다른 코드에서 받아 쓸 때)
- 손마다 6개 값, 순서: `[새끼, 약지, 중지, 검지, 엄지굽힘, 엄지회전]`
- 값: 0~1000 정수 (1000 = 완전히 폄, 0 = 최대 굽힘). 리타게팅 관절각 q(rad)를 관절 최대값으로 나눠 변환
  (`qpos_to_cmd`: 네 손가락 1.47 rad, 엄지굽힘 0.6, 엄지회전 1.308)
- UDP 패킷 `struct '<I12h'` = (프레임 번호, 오른손 6개, 왼손 6개), 해당 손 미검출 시 -1
- 기본 포트 5005 (`--robot-port`)

## 실행 (RB-Y1 기준)
```bash
# UPC: 카메라 (VR 컨테이너가 카메라/핸드를 잡고 있으면 먼저 docker stop airlab_hw_teleop)
~/heesu/venv/bin/python ~/heesu/cam_server.py --width 640 --height 480 --quality 60
# UPC: 핸드 서버 (--dry-run 이면 출력만)
~/nurilab/rby1-env/bin/python ~/heesu/hand_server.py --sides both --timeout 1.0
# GPU PC: 텔레옵
python wilor_teleop_mcp_bimanual.py --sim none --no-view --hand none \
    --robot-ip 192.168.0.7 --cam-url 192.168.0.7:5006 --web-port 8080
```
핸드 IP: 오른손 192.168.11.211, 왼손 192.168.11.210 (포트 6000). 끝나면 `docker start airlab_hw_teleop`.

## 의존성 / 수정할 경로
- WiLoR (`WILOR_DIR`), dex-retargeting, dex-urdf (`HAND_DIR`, `set_default_urdf_dir`) 경로가 코드 상단에 하드코딩
  (`/home/abc/...`) → 환경에 맞게 수정
- 카메라를 GPU PC에 직접 꽂으면 `--cam-url` 없이 실행 (pyrealsense2)
- 팔 제어와 합칠 때: 손 리타게팅 결과만 필요하면 `camera_loop()` 안의 `q6`(rad) 또는 `cmd`(0~1000)를 가져다 쓰면 된다
