[English](README.md) · 한국어

# object-detector-server — 물체 검출기 HTTP 서버

사진 한 장을 받아 물체의 종류 · 상자 · 긴 축을 돌려준다. 모델 폴더 (`detector.onnx` + `classes.json`) 만 읽고, 학습 코드는 필요 없다.
묻고 답하는 꼴이 recycling-ws 의 서버와 같아 object-detector 를 고치지 않고 쓴다.

```bash
export PYTHON=<onnxruntime · pillow · numpy · pupil_apriltags 가 있는 파이썬>
./run.sh                              # models/ 아래의 모델들, 127.0.0.1:8768
./run.sh --models DIR --port 8770     # 다른 폴더 (여러 번 줘도 된다) · 다른 포트
./stop.sh 8770                        # run.sh 로 켠 것만 끈다

curl localhost:8768/health            # 돌고 있는 장치 (CUDA · CPU) 도 나온다
curl localhost:8768/models
curl -F 'info={"encoding":"jpeg"}' -F image=@photo.jpg localhost:8768/detect/centernet_v1
```

- `run.sh` 는 서버를 뒤에 띄우고 바로 끝난다. 부른 스크립트가 끝날 때 `stop.sh <포트>` 를 따로 불러야 꺼진다.
- 받은 사진은 메모리에서만 다룬다. 디스크에 쓰는 것은 `run/<포트>.log` 한 장에 한 줄이고, 못 써도 답은 나간다.
- **기본은 이 컴퓨터에서만** 들린다. 암호가 없으니 `--host 0.0.0.0` 은 믿는 망에서만.
- 답: `objects` (`category` · `label` (`can/cola` 를 / 에서 나눈 것. / 가 없는 종류는 `label` 이 빈칸) · `score` · `bbox` 0~1000 · `angle` 도 · `angle_confidence`), `tags` (수거함 안쪽 AprilTag), 보낸 `meta` 그대로.
- 모델은 **경로의 이름**으로 고른다. object-detector 는 `configs/ml/model.json` 의 `detector.model` 을 주소의 이름보다 먼저 쓰니 모델을 바꿀 때 그것도 바꾼다.
- 우리 망 (`centernet`) 과 견줄 상대 (`yolo-obb`) 두 형식을 읽는다. `ml/object-detect/evaluate.py` 도 이 폴더의 `detector.py` 로 채점한다: 잰 것이 서비스되는 것이다.
- GPU: venv 옆에 `.ort-cuda12` (CUDA 12 용 onnxruntime-gpu) 가 있으면 그것을 쓰고, 못 쓰면 CPU 로 내려간다.

시험: `$PYTHON -m unittest test_server`
