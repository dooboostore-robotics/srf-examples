[English](simulator.md) · 한국어

# Simulator: 퍽 옮기기, 높이, D435 카메라

> Qt "truth" 창 (`srf default sim (truth)`) 은 시뮬레이터의 실제 상태를 보여준다.
> 여기서 퍽을 직접 옮겨 pick/place 를 시험할 수 있다.

시뮬레이터 진입점은 [simulator/main.cpp](../simulator/main.cpp) 다. 물리 · 센서 · 월드 자체는 [srf-simulator](../../../libs/srf-simulator/README.md) 에 있다.

## 1. 실행

이 폴더 (`examples/default-ws`) 에서 실행한다.

```bash
./run-simulator.sh                 # 시뮬레이터 창
./run-simulator-vizweb.sh          # 시뮬레이터 창 + 웹 Viz (http://localhost:8080/)
./stop-simulator.sh
```

- 두 스크립트는 `build.sh simulator` 를 먼저 부른다. 인자는 시뮬레이터에 그대로 넘어간다.
- 실행 파일은 macOS 에서 `build-mac/srf_default_ws_simulator`, Linux 에서 `build/srf_default_ws_simulator` 다 (`paths.sh`).

```text
srf_default_ws_simulator [--port 9000] [--duration SEC] [--world FILE.yaml] [--pucks 0-10]
                         [--seed N] [--no-noise] [--slam] [--arm] [--config APP_YAML]
```

- `--world FILE`: 월드 파일. 기본은 `configs/simulator/worlds/maze.yaml`.
- `--pucks N`: 월드의 `puck_1` … `puck_N` 만 남긴다. 주지 않으면 파일대로 둔다 (`maze.yaml` 은 `puck_1` … `puck_10`).
  `yellow_puck` 은 `--pucks` 와 상관없이 남는다. `--pucks 0` 이면 노란 퍽만 남는다.
- `--seed N`: 난수 시드. 기본 42.
- `--no-noise`: 센서 잡음 끔.
- `--slam`: SLAM mapping 시작.
- `--arm`: 팔을 켠다. 기본이 이미 켜져 있어서 안 줘도 된다 (`simulator/main.cpp` 의 `arm` 기본값 `true`).

## 2. Ctrl+드래그 — 바닥 x/y 이동

창은 `srf_simulator::SceneWindow` 다. 드래그 처리는 [scene_edit.hpp](../../../libs/srf-simulator/include/srf_simulator/scene/scene_edit.hpp) 의 `SceneEditor` 가 맡고, 이 앱은 move · lift · rotate 콜백을 넣는다 (`simulator/main.cpp`).

1. 물체 위에 마우스를 올린다.
2. **Ctrl** 을 누른 채 왼쪽 버튼으로 드래그한다. macOS 에서는 Command 도 같다.
3. 물체가 잡은 높이의 평면에서 커서를 따라간다.

```text
Ctrl + drag  →  SceneEditor 가 edits.move(id, x, y) 호출
             →  simulator/main.cpp 의 move_object()
             →  SimulationRunner::post(...)
             →  시뮬레이션 스레드가 물체 pose 변경
```

- 월드는 **시뮬레이션 스레드만** 만진다. UI 스레드가 `pose` 를 직접 바꾸면 경쟁한다. 그래서 `runner().post()` 큐를 거친다.
- 든 퍽 (`held`) 과 고정 물체 (`is_static`) 는 옮기지 않는다.

## 3. Ctrl+Shift / Ctrl+Alt — 높이와 돌리기

| 조합 | 동작 |
|---|---|
| Ctrl+Shift+드래그 | 높이 z 를 바꾼다. 위로 끌면 올라가고 아래로 끌면 내려간다 |
| Ctrl+Alt+드래그 | yaw 를 돌린다 |

- z 는 0 ~ 1.0 m 로 자른다 (`std::clamp(z, 0.0, 1.0)`).
- Ctrl+Shift 로 올려도 x/y 는 그대로 유지된다.

용도:

- D435 시야에서 퍽을 들어 올리기
- pick 전에 퍽 높이 맞추기
- 상판이나 선반 위 물체 흉내

## 4. "다른 퍽이 없어졌어?"

테스트 중 `--pucks 0` 으로 띄우면 노란 퍽 하나만 보인다. 옮긴 퍽이 안 보이면 먼저 이 옵션부터 본다.

```bash
./run-simulator-vizweb.sh                 # 기본 (파일의 퍽 10개)
./run-simulator-vizweb.sh --pucks 0       # 노란 퍽만
```

## 5. D435 카메라

- 카메라는 [realsense-srf 의 시뮬레이터 구현](../../../libs/realsense-srf/simulator/) (`SimulatedRealSenseHardware`) 이다. 크기는 160×120, 주기는 5 Hz 다.
- 보는 곳: Qt 창 오른쪽 탭, 웹의 Camera 탭 (`viz/web/www/plugins/camera.js`).

### 팔이 안 보일 때

- 팔이 카메라 **뒤나 위**에 접혀 있으면 안 보이는 게 맞다.
- 웹의 Manipulator 탭에서 joint2 를 움직여 팔을 앞으로 뻗어 본다.
- Camera 탭에서 color 와 depth 를 같이 본다. depth 에서 가까운 물체 (노랑) 가 color 에서 어두운 회색으로 보일 수 있다.

## 6. pick/place 테스트 순서

```text
1. Ctrl+드래그로 노란 퍽을 로봇 앞 0.3m에 둔다.
2. 웹 AI 패널 "앞에 있는 노란색 퍽을 집어 올려"
3. pick/status: approach → descend → close → lift → done
4. "내려놔" → place floor
5. 다시 pick → "내 몸에 올려놔" → body place
```

- body place 는 `sim/deck_free` 서비스가 상판의 빈 자리를 준다 ([pick_place_node.cpp](../engine/nodes/pick_place/pick_place_node.cpp), `simulator/main.cpp` 의 `find_deck_free`).
- 퍽이 그리퍼보다 크면 (12 cm 대형) 집히지 않는다. 지름 4 cm 인 `yellow_puck` 을 쓴다 (`maze.yaml`).
- 시뮬 grasp 는 kinematic attach 다. 마찰이나 미끄러짐 모델이 아니다.

## 7. 문제 해결

| 증상 | 확인 |
|---|---|
| Ctrl+드래그가 안 됨 | Ctrl (macOS 는 Command) 을 누른 채 왼쪽 드래그. 물체 위에서 시작 |
| 높이가 안 바뀜 | **Ctrl+Shift**+드래그 (Ctrl 만은 x/y) |
| 퍽이 사라짐 | `--pucks 0` 인지, 든 퍽 (`held`) 인지 |
| D435 가 까맣다 | Camera 탭에서 카메라 실행 여부, `camera/color/image_raw` Hz |
| 팔이 안 보임 | 팔이 카메라 FOV 밖 (뒤/위) 인지 |
