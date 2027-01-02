English · [한국어](README_KO.md)

# OpenCR firmware (turtlebot_opencr)

An Arduino sketch for the OpenCR 1.0 board. The goal is to **let the srf engine on the SBC (Raspberry Pi) drive the wheels, arm, IMU and buzzer directly with one-line text commands**.
It replaces the stock ROBOTIS firmware (a ROS 2-only protocol) because the srf engine runs without ROS — the protocol is human-readable ASCII lines, so it can be tested straight from a serial monitor.

- Source: `turtlebot_opencr/turtlebot_opencr.ino` (Arduino only builds it if folder name = file name) · arm config `turtlebot_opencr/arm_config.h`
- Host-side user of this firmware: [`libs/opencr-srf/src/hardware/opencr_hardware.cpp`](https://github.com/dooboostore-robotics/opencr-srf/blob/main/src/opencr_hardware.cpp) (`opencr_srf::OpenCrHardware`)
- Depends on: OpenCR board package 1.5.3 (includes DynamixelSDK) — installed by `setup.sh`

## Hardware

| Device | Connection | Settings |
|---|---|---|
| Wheels XM430-W210 × 2 | DYNAMIXEL bus (OpenCR Serial3), 1 Mbps, Protocol 2.0 | **ID 1 = left · ID 2 = right** (swapped on this robot), both wheel signs reversed in the sketch, velocity mode |
| OpenMANIPULATOR-X | same bus | joint1~4 = ID 11~14 (position mode, joint1 only Extended Position), gripper = ID 15 (current-based position mode) |
| IMU | built into OpenCR | measures gyro bias at boot → **keep still for ~2 s after power-on** |
| Buzzer | built into OpenCR | one low rising sweep when boot finishes |

The wheels keep working without the arm (unplugged · 12 V off), and the firmware searches for the arm every 5 s (while searching it reports which IDs respond with a `D,11:<model>,12:x,…` line).

## Protocol (USB CDC, `/dev/opencr`, 115200, lines end with `\n`, SI units)

### SBC → OpenCR

| Line | Meaning |
|---|---|
| `C,<left rad/s>,<right rad/s>` | Wheel velocity. Empty = hold that wheel. Clamped to ±8.0 rad/s (Waffle Pi 0.26 m/s ÷ 0.033 m ≈ 7.9) |
| `T,0` · `T,1` | Wheel torque off · on |
| `R` · `R,<left 0/1>,<right 0/1>` | Reboot wheel DYNAMIXELs (clears Hardware Error). Blocks up to ~1 s per wheel. A rebooted wheel's accumulated position resets to within one turn, so the `S` position jumps |
| `B` · `B,<Hz>,<ms>` | Buzzer (default 2000 Hz 150 ms, 100~8000 Hz · 10~2000 ms, non-blocking) |
| `A,<j1>,<j2>,<j3>,<j4 rad>,<gripper m>[,<gripper current A>]` | Arm goal. Empty = hold. Applied together in one packet (SyncWrite). Gripper value is one finger [m] (0 = closed); current is the grip force limit (default 600 mA) |
| `AT,0` · `AT,1` · `AT,<5 fields>` | Arm torque (all · per joint joint1~4 · gripper, empty = unchanged). On enable **the current pose is the goal** — so a hand-moved arm doesn't jump |
| `AR,1` · `AR,<5 fields>` | Reboot arm DYNAMIXELs (clears Hardware Error) |

### OpenCR → SBC

| Line | Meaning | Rate |
|---|---|---|
| `S,<left pos rad>,<left vel>,<right pos>,<right vel>,<uptime ms>,<left current A>,<right current A>,<left temp ℃>,<right temp ℃>,<battery V>` | Wheel state (position is accumulated multi-turn) | 20 Hz |
| `I,<gx>,<gy>,<gz rad/s>,<ax>,<ay>,<az m/s²>,<qw>,<qx>,<qy>,<qz>` | Built-in IMU (board frame = `imu_link`) | right after `S` |
| `M,<5 × (pos, vel, current A)>,<5 temps ℃>` | Arm state. Gripper position in m. Unread values `nan` · temperature `-1` | right after `I` |
| `E,<left error>,<right error>` | Wheel Hardware Error Status | on change + every 1 s while in error |
| `F,<5 errors>` | Arm Hardware Error Status | on change + every 1 s while in error + every 5 s even when OK |

Error values: `0` OK · `-1` no response · bit sum `1` input voltage · `4` overheating · `8` encoder · `16` electrical shock · `32` overload (e.g. `36` = overheating + overload). On error the DYNAMIXEL turns its own torque off, so it must be rebooted with `R` / `AR` to recover.

### Safety

| What | Value | Why |
|---|---|---|
| Wheel watchdog | wheels to 0 if no `C` for 500 ms (`CMD_TIMEOUT_MS`) | the robot stops if the SBC program dies or the cable comes out |
| Arm watchdog | hold the current pose if no `A` for 1.5 s (`ARM_CMD_TIMEOUT_MS`) | Wi-Fi delays over 0.5 s don't stop a move midway. The srf engine resends the same goal every 300 ms |
| Torque recovery | arm motors that lost torque from a 12 V power cycle are re-enabled at the 0.5 s check and return slowly to the commanded pose | the arm doesn't stay limp after a power glitch |
| Goal jitter guard | goal changes under 2 ticks (≈0.17°) are ignored | the servo doesn't jitter when the same goal keeps arriving |

## Arm config (`arm_config.h`)

| Value | Meaning |
|---|---|
| `ARM_IDS` | `{11, 12, 13, 14, 15}` |
| `ARM_DIR` | joint signs `{1, 1, 1, 1}` (0 rad = servo center 2048) |
| `ARM_WRAP` · `ARM_WRAP_LIMIT_RAD` | Only joint1 uses Extended Position mode and the firmware tracks turns — reads stay within one turn, goals are clamped to ±π and placed on the current turn. Because the encoder seam is near the front (the motor's Homing Offset puts front at 2048) |
| `GRIPPER_FINGER_M` · `GRIPPER_SERVO_RAD` | Gripper finger m ↔ servo angle measured table (linkage is nonlinear → piecewise linear) |
| `GRIPPER_GOAL_CURRENT_MA` | Default grip force limit 600 mA (2.69 ~ 1200 mA) |
| `ARM_PROFILE_VELOCITY` · `_ACCELERATION` | 60 (≈1.44 rad/s) · 20 (≈7.5 rad/s²) |
| Position PID | P 500 · I 0 (30 for joint2 · 3 because of gravity) · D 0 — the default P 800 can oscillate slightly under the arm's weight, so it is lowered |

## Scripts (run from this folder, same on Pi and PC)

```text
firmware/
├── turtlebot_opencr/        sketch (folder name = file name)
├── common.sh                shared variables (source only)
├── setup.sh                 arduino-cli + OpenCR board core + uploader — once (sudo)
├── compile.sh               → build/turtlebot_opencr/turtlebot_opencr.ino.bin
├── upload.sh                .bin → .opencr conversion, then upload
├── setup_compile_upload.sh  the three above in one go
└── test-firmware            read wheel lines (S · E) and send C · T · R over serial, without the engine
```

```bash
./setup.sh                 # once (apt · arduino-cli · board core · opencr_ld_shell)
./compile.sh
./upload.sh                # default port /dev/opencr → else /dev/ttyACM0
./test-firmware            # read 5 S lines only (sends nothing)
./test-firmware --wheel 0.5 --yes     # lift the wheels first! spins 2 s, then stops
./test-firmware --reboot --yes        # reboot after a wheel error (E)
```

- `setup.sh` patches the core header to resolve the clash between Ubuntu 26.04's gcc-arm-none-eabi 14 and the OpenCR core's `min`/`max` macros. On the Pi (aarch64) it also installs `libc6:armhf` because the uploader is 32-bit.
- If the upload gets no response: on the OpenCR **hold SW2 and press RESET** → rerun `./upload.sh` in bootloader mode.
- `upload.sh` refuses if another program holds the port → stop the srf engine first.
- Stable `/dev/opencr` name and permissions come from the udev rule [`libs/opencr-srf/udev/99-opencr.rules`](https://github.com/dooboostore-robotics/opencr-srf/blob/main/udev/99-opencr.rules) (once; `deploy-pi.sh` does not send it, so copy it to the robot first): `sudo cp 99-opencr.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules && sudo udevadm trigger`. Without it, run `sudo usermod -aG dialout $USER`, log in again, and use the port `/dev/ttyACM0`.
