[English](README.md) · 한국어

# OpenCR 펌웨어 (turtlebot_opencr)

OpenCR 1.0 보드용 Arduino 스케치다. 목표는 **SBC (라즈베리파이) 의 srf 엔진이 한 줄짜리 글 명령으로 바퀴 · 팔 · IMU · 부저를 직접 다루게 하는 것** 이다.
srf 엔진은 ROS 없이 돌기 때문에 ROBOTIS 의 원래 펌웨어 (ROS 2 전용 프로토콜) 를 대신한다. 프로토콜이 사람이 읽을 수 있는 ASCII 줄이라 시리얼 모니터에서 바로 시험할 수 있다.

- 소스: `turtlebot_opencr/turtlebot_opencr.ino` (Arduino 는 폴더 이름 = 파일 이름이어야 빌드한다) · 팔 설정 `turtlebot_opencr/arm_config.h`
- 컴퓨터 쪽에서 이 펌웨어를 쓰는 코드: [`libs/opencr-srf/src/hardware/opencr_hardware.cpp`](https://github.com/dooboostore-robotics/opencr-srf/blob/main/src/opencr_hardware.cpp) (`opencr_srf::OpenCrHardware`)
- 필요한 것: OpenCR 보드 패키지 1.5.3 (DynamixelSDK 가 들어 있다) — `setup.sh` 가 설치한다

## 하드웨어

| 장치 | 연결 | 설정 |
|---|---|---|
| 바퀴 XM430-W210 × 2 | DYNAMIXEL 버스 (OpenCR Serial3), 1 Mbps, Protocol 2.0 | **ID 1 = 왼쪽 · ID 2 = 오른쪽** (이 로봇은 바뀌어 있다), 스케치에서 두 바퀴 모두의 부호를 뒤집는다, 속도 모드 |
| OpenMANIPULATOR-X | 같은 버스 | joint1~4 = ID 11~14 (위치 모드, joint1 만 Extended Position), 그리퍼 = ID 15 (전류 기반 위치 모드) |
| IMU | OpenCR 에 들어 있음 | 부팅할 때 자이로의 치우침을 잰다 → **전원을 켠 뒤 ~2 초는 움직이지 않는다** |
| 부저 | OpenCR 에 들어 있음 | 부팅이 끝나면 낮게 올라가는 소리 한 번 |

바퀴는 팔이 없어도 (뽑힘 · 12 V 꺼짐) 계속 동작하고, 펌웨어는 5 초마다 팔을 찾는다 (찾는 동안 어느 ID 가 답하는지 `D,11:<model>,12:x,…` 줄로 알린다).

## 프로토콜 (USB CDC, `/dev/opencr`, 115200, 줄 끝은 `\n`, SI 단위)

### SBC → OpenCR

| 줄 | 뜻 |
|---|---|
| `C,<left rad/s>,<right rad/s>` | 바퀴 속도 (왼쪽, 오른쪽). 비우면 그 바퀴는 그대로. ±8.0 rad/s 로 제한한다 (Waffle Pi 0.26 m/s ÷ 0.033 m ≈ 7.9) |
| `T,0` · `T,1` | 바퀴 토크 끄기 · 켜기 |
| `R` · `R,<left 0/1>,<right 0/1>` | 바퀴 DYNAMIXEL 재부팅 (Hardware Error 를 지운다). 바퀴마다 최대 ~1 초 멈춰 있는다. 재부팅한 바퀴의 쌓인 위치는 한 바퀴 안으로 돌아가므로 `S` 의 위치가 튄다 |
| `B` · `B,<Hz>,<ms>` | 부저 (기본 2000 Hz 150 ms, 100~8000 Hz · 10~2000 ms, 기다리지 않는다) |
| `A,<j1>,<j2>,<j3>,<j4 rad>,<gripper m>[,<gripper current A>]` | 팔 목표. 비우면 그대로. 패킷 하나로 한꺼번에 적용한다 (SyncWrite). 그리퍼 값은 손가락 하나의 거리 [m] (0 = 닫힘), 전류는 쥐는 힘의 한계다 (기본 600 mA) |
| `AT,0` · `AT,1` · `AT,<5 fields>` | 팔 토크 (모두 · 관절마다 joint1~4 · 그리퍼, 비우면 그대로). 켤 때 **지금 자세가 목표** 가 되므로 손으로 옮긴 팔이 튀지 않는다 |
| `AR,1` · `AR,<5 fields>` | 팔 DYNAMIXEL 재부팅 (Hardware Error 를 지운다) |

### OpenCR → SBC

| 줄 | 뜻 | 속도 |
|---|---|---|
| `S,<left pos rad>,<left vel>,<right pos>,<right vel>,<uptime ms>,<left current A>,<right current A>,<left temp ℃>,<right temp ℃>,<battery V>` | 바퀴 상태 (위치는 여러 바퀴를 계속 더한 값) | 20 Hz |
| `I,<gx>,<gy>,<gz rad/s>,<ax>,<ay>,<az m/s²>,<qw>,<qx>,<qy>,<qz>` | 보드의 IMU (보드 프레임 = `imu_link`) | `S` 바로 뒤 |
| `M,<5 × (pos, vel, current A)>,<5 temps ℃>` | 팔 상태. 그리퍼 위치는 m. 못 읽은 값은 `nan` · 온도는 `-1` | `I` 바로 뒤 |
| `E,<left error>,<right error>` | 바퀴의 Hardware Error Status | 바뀔 때 + 오류 중에는 1 초마다 |
| `F,<5 errors>` | 팔의 Hardware Error Status | 바뀔 때 + 오류 중에는 1 초마다 + 정상이어도 5 초마다 |

오류 값: `0` 정상 · `-1` 답 없음 · 비트의 합 `1` 입력 전압 · `4` 과열 · `8` 엔코더 · `16` 전기 충격 · `32` 과부하 (예: `36` = 과열 + 과부하). 오류가 나면 DYNAMIXEL 이 스스로 토크를 끄므로, `R` / `AR` 로 재부팅해야 돌아온다.

### 안전

| 무엇 | 값 | 까닭 |
|---|---|---|
| 바퀴 watchdog | 500 ms 동안 `C` 가 없으면 바퀴를 0 으로 (`CMD_TIMEOUT_MS`) | SBC 프로그램이 죽거나 케이블이 빠지면 로봇이 선다 |
| 팔 watchdog | 1.5 초 동안 `A` 가 없으면 지금 자세 유지 (`ARM_CMD_TIMEOUT_MS`) | 0.5 초가 넘는 Wi-Fi 지연에도 움직임이 중간에 멈추지 않는다. srf 엔진은 같은 목표를 300 ms 마다 다시 보낸다 |
| 토크 되살리기 | 12 V 가 꺼졌다 켜져 토크를 잃은 팔 모터는 0.5 초마다 하는 확인 때 다시 켜고, 명령한 자세로 천천히 돌아간다 | 전원이 잠깐 끊긴 뒤 팔이 늘어져 있지 않는다 |
| 목표 떨림 막기 | 2 틱 (≈0.17°) 보다 작게 바뀐 목표는 무시 | 같은 목표가 계속 와도 서보가 떨지 않는다 |

## 팔 설정 (`arm_config.h`)

| 값 | 뜻 |
|---|---|
| `ARM_IDS` | `{11, 12, 13, 14, 15}` |
| `ARM_DIR` | 관절의 부호 `{1, 1, 1, 1}` (0 rad = 서보 가운데 2048) |
| `ARM_WRAP` · `ARM_WRAP_LIMIT_RAD` | joint1 만 Extended Position 모드를 쓰고 펌웨어가 바퀴 수를 따라간다. 읽은 값은 한 바퀴 안에 두고, 목표는 ±π 로 제한해 지금 바퀴 위에 놓는다. 엔코더의 이음매가 앞쪽 가까이에 있기 때문이다 (모터의 Homing Offset 이 앞을 2048 에 둔다) |
| `GRIPPER_FINGER_M` · `GRIPPER_SERVO_RAD` | 그리퍼 손가락 m ↔ 서보 각도를 잰 표 (링크 때문에 곧은 비례가 아니다 → 구간마다 직선) |
| `GRIPPER_GOAL_CURRENT_MA` | 쥐는 힘의 기본 한계 600 mA (2.69 ~ 1200 mA) |
| `ARM_PROFILE_VELOCITY` · `_ACCELERATION` | 60 (≈1.44 rad/s) · 20 (≈7.5 rad/s²) |
| 위치 PID | P 500 · I 0 (joint2 · 3 은 중력 때문에 30) · D 0. 기본값 P 800 은 팔 무게에 조금 떨릴 수 있어 낮췄다 |

## 스크립트 (이 폴더에서 돌린다. Pi 와 PC 에서 같다)

```text
firmware/
├── turtlebot_opencr/        스케치 (폴더 이름 = 파일 이름)
├── common.sh                함께 쓰는 변수 (source 만)
├── setup.sh                 arduino-cli + OpenCR 보드 코어 + 올리는 도구 — 한 번 (sudo)
├── compile.sh               → build/turtlebot_opencr/turtlebot_opencr.ino.bin
├── upload.sh                .bin → .opencr 로 바꿔 올린다
├── setup_compile_upload.sh  위의 셋을 한 번에
└── test-firmware            엔진 없이 시리얼로 바퀴 줄 (S · E) 을 읽고 C · T · R 을 보낸다
```

```bash
./setup.sh                 # 한 번 (apt · arduino-cli · 보드 코어 · opencr_ld_shell)
./compile.sh
./upload.sh                # 기본 포트 /dev/opencr → 없으면 /dev/ttyACM0
./test-firmware            # S 줄 5 개만 읽는다 (아무것도 안 보낸다)
./test-firmware --wheel 0.5 --yes     # 먼저 바퀴를 띄운다! 2 초 돌고 멈춘다
./test-firmware --reboot --yes        # 바퀴 오류 (E) 뒤 재부팅
```

- `setup.sh` 는 Ubuntu 26.04 의 gcc-arm-none-eabi 14 와 OpenCR 코어의 `min`/`max` 매크로가 부딪히는 것을 풀려고 코어 헤더를 고친다. Pi (aarch64) 에서는 올리는 도구가 32 비트라 `libc6:armhf` 도 설치한다.
- 올릴 때 답이 없으면: OpenCR 에서 **SW2 를 누른 채 RESET 을 누른다** → 부트로더 모드에서 `./upload.sh` 를 다시 돌린다.
- 다른 프로그램이 포트를 잡고 있으면 `upload.sh` 가 거절한다 → 먼저 srf 엔진을 끈다.
- 늘 같은 `/dev/opencr` 이름과 권한은 udev 규칙 [`libs/opencr-srf/udev/99-opencr.rules`](https://github.com/dooboostore-robotics/opencr-srf/blob/main/udev/99-opencr.rules) 에서 온다 (한 번만. `deploy-pi.sh` 는 보내지 않으니 먼저 로봇에 복사한다): `sudo cp 99-opencr.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger`. 이것이 없으면 `sudo usermod -aG dialout $USER` 를 돌리고 다시 로그인한 뒤 `/dev/ttyACM0` 포트를 쓴다.
