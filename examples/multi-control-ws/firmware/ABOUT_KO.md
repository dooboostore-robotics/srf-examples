[English](ABOUT.md) · 한국어

# firmware (이 ws 의 것, 로봇마다 한 벌)

`libs/opencr-srf/firmware` 를 **의도적으로 복사**해 둔 것이다. 로봇마다 설계가 달라 로봇 이름 (`$HOSTNAME`) 폴더를 따로 둔다:

- `pak/` — 원본 그대로 (바퀴 ID 1 = 오른쪽, 2 = 왼쪽)
- `pa23/` — 모터 1 · 2 번이 바뀌고 왼쪽 바퀴가 거꾸로 도는 로봇 (`turtlebot_opencr.ino` 의 `WHEEL_LEFT_ID` · `WHEEL_RIGHT_ID` · `WHEEL_LEFT_SIGN`)
- `sikpi/` · `turtle11/` — 모터 1 · 2 번이 바뀌고 두 바퀴 모두 거꾸로 도는 로봇 (위에 더해 `WHEEL_RIGHT_SIGN`)

`../deploy-pi.sh` 는 로봇마다 자기 폴더만 그 로봇의 `~/multi-control-ws/firmware/` 로 보낸다 (이름에 맞는 폴더가 없으면 `pak/`). 컴파일 · 업로드는 로봇 안에서 한다 (`./compile.sh` → `./upload.sh`, 사용법은 README.md).
새 로봇이 생기면 `pak/` 을 `<이름>/` 으로 복사해 고친다.
