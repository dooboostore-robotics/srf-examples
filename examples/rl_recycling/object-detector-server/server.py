#!/usr/bin/env python3
"""물체 검출기 HTTP 서버. 모델 폴더 (detector.onnx + classes.json) 만 읽는다. recycling-ws/tools/detect_server.py 와 묻고 답하는 꼴이 같아 object-detector 를 고치지 않고 쓴다.

  server.py --models models [--models <다른 폴더>]   한 --models 폴더 아래의 모델 폴더 하나가 /detect/<폴더 이름>

  GET  /health          {"ok","models","loaded":{이름: 돌고 있는 제공자}}
  GET  /models          {"ok","models":[{"name","description","classes","loaded"}]}
  POST /detect/<모델>    multipart (info = {"encoding","width","height","meta","hfov_deg","tag_size"} JSON · image = 영상 바이트) 또는 JSON (image_b64)
                        → {"ok","model","objects":[{"category","label","score","bbox"(0~1000),"angle"(도),"angle_confidence"}],"tags":[{"id","center","bbox","pose"}],"answer","meta"}
기본은 이 컴퓨터에서만 들린다 (127.0.0.1). 암호가 없으니 밖에 열 때 (--host 0.0.0.0) 는 믿는 망에서만.
"""
import argparse
import base64
import io
import json
import math
import sys
import threading
import time
from email.parser import BytesParser
from email.policy import default
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote

import numpy as np
from PIL import Image
from pupil_apriltags import Detector as TagDetector

from detector import Detector, devices

MAX_BYTES = 20_000_000  # 640x360 원본 0.7 MB. 이보다 크면 받지 않는다


class Models:
    """부르는 쪽이 고른 모델을 처음 부를 때 올리고 계속 들고 있다."""

    def __init__(self, roots, device):
        self.roots, self.device, self.lock, self.loaded = roots, device, threading.Lock(), {}

    def folders(self):
        return {f.parent.name: f.parent for root in reversed(self.roots) for f in sorted(root.glob("*/detector.onnx"))}  # 이름이 같으면 먼저 적은 --models

    def get(self, name):
        with self.lock:
            if name not in self.loaded:
                folders = self.folders()  # 이름은 밖에서 온다: 경로로 쓰지 않고 목록에서만 찾는다
                if name not in folders:
                    raise ValueError(f"모델 없음: {name} (있는 것: {', '.join(folders) or '없음'})")
                self.loaded[name] = Detector(folders[name], self.device)
            return self.loaded[name]

    def describe(self):
        return [{"name": n, "description": m.get("description", ""), "classes": m["classes"], "loaded": n in self.loaded}
                for n, f in self.folders().items() for m in [json.loads((f / "classes.json").read_text(encoding="utf-8"))]]


TAGS, TAGS_LOCK = TagDetector(families="tag36h11"), threading.Lock()  # 여러 스레드에서 한꺼번에 부를 수 없다


def read_tags(image, hfov_deg=None, tag_size=None):
    """수거함 안쪽의 AprilTag (30 can · 31 pet · 32 paper) → [{"id","center","bbox" (0~1000),"pose"?}].
    hfov_deg · tag_size (검은 테두리 한 변, m) 를 받으면 pose: t = 카메라에서 본 태그 가운데 (m, +z 앞), n = 태그 면의 법선 (카메라 쪽)."""
    gray, params = np.asarray(image.convert("L")), None
    h, w = gray.shape
    if hfov_deg and tag_size:
        fx = w / 2 / math.tan(math.radians(float(hfov_deg)) / 2)
        params = (fx, fx, w / 2, h / 2)
    with TAGS_LOCK:
        found = TAGS.detect(gray, estimate_tag_pose=params is not None, camera_params=params, tag_size=float(tag_size) if params else None)
    out, scale = [], np.array([1000 / w, 1000 / h])
    for tag in found:
        item = {"id": int(tag.tag_id), "center": [round(float(v)) for v in tag.center * scale],
                "bbox": [round(float(v)) for v in (*(tag.corners.min(0) * scale), *(tag.corners.max(0) * scale))]}
        if params and tag.pose_t is not None:
            t, n = np.asarray(tag.pose_t, float).reshape(3), np.asarray(tag.pose_R, float)[:, 2]
            n = -n if n @ t > 0 else n
            item["pose"] = {"t": [round(float(v), 4) for v in t], "n": [round(float(v), 4) for v in n]}
        out.append(item)
    return out


def say(text):
    """한 줄 기록. 디스크가 차서 로그를 못 써도 답은 나가야 한다."""
    try:
        print(time.strftime("%H:%M:%S"), text, file=sys.stderr, flush=True)
    except OSError:
        pass


def read_image(info, raw):
    """info: encoding (jpeg · png · rgb8 · bgr8) · width · height"""
    encoding = str(info.get("encoding", "jpeg")).lower()
    if encoding in ("jpeg", "jpg", "png"):
        return Image.open(io.BytesIO(raw)).convert("RGB")
    array = np.frombuffer(raw, np.uint8).reshape(int(info["height"]), int(info["width"]), 3)
    return Image.fromarray(array[:, :, ::-1] if encoding == "bgr8" else array, "RGB")


def read_request(content_type, body):
    """→ info, 영상 바이트"""
    if content_type.startswith("multipart/form-data"):
        message = BytesParser(policy=default).parsebytes(b"Content-Type: " + content_type.encode() + b"\r\n\r\n" + body)
        parts = {p.get_param("name", header="content-disposition"): p.get_payload(decode=True) for p in message.iter_parts()}
        return json.loads(parts["info"].decode("utf-8")), parts["image"]
    info = json.loads(body.decode("utf-8"))
    return info, base64.b64decode(info["image_b64"])


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"  # 연결을 이어 쓴다: 장마다 새로 맺으면 WiFi 에서 0.5 s 씩 든다. 그래서 답마다 Content-Length 가 있다
    timeout = 60
    disable_nagle_algorithm = True  # 머리와 몸통을 따로 보낸다: 켜 두면 몸통이 상대의 ACK 을 40 ms 기다린다
    models = None

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "models": list(self.models.folders()), "loaded": {n: d.provider for n, d in sorted(self.models.loaded.items())}})
        elif self.path == "/models":
            self.reply(200, {"ok": True, "models": self.models.describe()})
        else:
            self.reply(404, {"ok": False, "error": "GET /health · /models, POST /detect/<모델>"})

    def do_POST(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length > MAX_BYTES:
            self.close_connection = True  # 몸통을 안 읽었으니 이 연결은 더 못 쓴다
            return self.reply(413, {"ok": False, "error": f"{MAX_BYTES} 바이트까지"})
        body = self.rfile.read(length)
        path = self.path.split("?", 1)[0]  # ? 뒤에는 열쇠가 있을 수 있다: 이름으로도, 답 · 로그로도 쓰지 않는다
        if not path.startswith("/detect/"):
            return self.reply(404, {"ok": False, "error": "모델을 경로로 고른다: POST /detect/<모델> (목록: GET /models)"})
        try:
            detector = self.models.get(unquote(path[len("/detect/"):]))
            info, raw = read_request(self.headers.get("Content-Type", ""), body)
            image, start = read_image(info, raw), time.perf_counter()
            objects = detector.answer(image)
            tags = read_tags(image, info.get("hfov_deg"), info.get("tag_size"))
            say(f"{detector.name} {image.size[0]}x{image.size[1]} 물체 {len(objects)} 태그 {[t['id'] for t in tags]} {(time.perf_counter() - start) * 1000:.0f} ms")
            self.reply(200, {"ok": True, "model": detector.name, "objects": objects, "tags": tags, "answer": json.dumps(objects, ensure_ascii=False), "meta": info.get("meta")})
        except Exception as error:  # 부른 쪽에 까닭을 알린다. 서버는 계속 돈다
            say(f"{path}: {type(error).__name__} {error}")
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, *_):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--models", type=Path, action="append", required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--device", default="auto", choices=devices.CHOICES)
    args = parser.parse_args()
    Handler.models = Models(args.models, args.device)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[object-detector-server] http://{args.host}:{args.port}/detect/<모델> — {', '.join(Handler.models.folders()) or '모델 없음'}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
