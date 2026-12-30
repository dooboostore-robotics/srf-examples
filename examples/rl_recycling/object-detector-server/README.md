English · [한국어](README_KO.md)

# object-detector-server — HTTP server of the object detector

Takes one photo and returns the class · box · long axis of the objects. It reads only a model folder (`detector.onnx` + `classes.json`) and needs no training code.
Requests and answers have the same form as the server of recycling-ws, so object-detector is used unchanged.

```bash
export PYTHON=<a python with onnxruntime · pillow · numpy · pupil_apriltags>
./run.sh                              # the models under models/, 127.0.0.1:8768
./run.sh --models DIR --port 8770     # another folder (can be given several times) · another port
./stop.sh 8770                        # stops only what run.sh started

curl localhost:8768/health            # also shows the device it runs on (CUDA · CPU)
curl localhost:8768/models
curl -F 'info={"encoding":"jpeg"}' -F image=@photo.jpg localhost:8768/detect/centernet_v1
```

- `run.sh` starts the server in the background and ends at once. A script that calls it must call `stop.sh <port>` itself at the end, or the server stays on.
- Received photos are handled in memory only. What goes to disk is one line per photo in `run/<port>.log`, and the answer goes out even when that cannot be written.
- **By default it listens on this computer only.** There is no password, so use `--host 0.0.0.0` only on a network you trust.
- Answer: `objects` (`category` · `label` (a class `can/cola` is split at the slash; without a slash `label` is empty) · `score` · `bbox` 0~1000 · `angle` in degrees · `angle_confidence`), `tags` (AprilTags inside the bins), and the `meta` you sent, unchanged.
- The model is chosen by the **name in the path**. object-detector uses `detector.model` in `configs/ml/model.json` before the name in the address, so change that too when you change the model.
- It reads two formats, our own network (`centernet`) and the one to compare with (`yolo-obb`). `ml/object-detect/evaluate.py` also scores with this folder's `detector.py`: what is measured is what is served.
- GPU: when `.ort-cuda12` (onnxruntime-gpu for CUDA 12) sits next to the venv it is used; when it cannot be used, it falls back to the CPU.

Test: `$PYTHON -m unittest test_server`
