[English](ABOUT.md) · 한국어

# firmware (이 ws 의 것, 로봇마다 폴더 하나)

`libs/opencr-srf/firmware` 를 **일부러 복사**해 둔 것이다. 다른 ws 를 건드리지 않고 여기서 고친다. 로봇마다 설계가 달라 로봇마다 폴더를 따로 둔다:

- `pak/`: 원본 그대로 (바퀴 ID 1 = 오른쪽, 2 = 왼쪽)

컴파일과 업로드는 로봇 안에서 한다: `./compile.sh`, 그다음 `./upload.sh` (사용법은 `pak/README_KO.md`).
배선이 다른 로봇은 `pak/` 을 `<이름>/` 으로 복사하고 `turtlebot_opencr/turtlebot_opencr.ino` 의 `WHEEL_LEFT_ID` · `WHEEL_RIGHT_ID` · `WHEEL_LEFT_SIGN` · `WHEEL_RIGHT_SIGN` 을 고친다.
