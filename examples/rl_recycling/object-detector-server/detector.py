"""모델 폴더 하나를 읽어 영상에서 물체를 찾는다 (numpy + onnxruntime). 채점 (ml/object-detect/evaluate.py) 도 이 파일을 불러 쓴다: 잰 것이 서비스되는 것이다.

모델 폴더 = detector.onnx + classes.json {"classes", "width", "height", "format"}. format:
  centernet  우리 망. 출력 heat (클래스 x h x w) · size (w, h 0~1) · offset (칸 안 0~1) · angle (cos 2θ, sin 2θ)
             (recycling-ws/tools/detector.py 가 읽는 꼴과 같다)
  yolo-obb   견줄 상대 (obb_40k). 출력 (4 + 클래스 + 1) x N: cx · cy · w · h 픽셀, 점수, 회전 rad
"""
import json
import math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image

import devices  # CUDA 12 용 onnxruntime 을 고르므로 onnxruntime 보다 먼저

THRESHOLD, TOP = 0.4, 20  # 답에 넣는 점수 문턱 · 물체 수 (recycling-ws 의 서버와 같다)


def rectangle(cx, cy, w, h, r):
    """→ 네 꼭짓점 (4, 2)"""
    u, v = np.array([math.cos(r), math.sin(r)]) * w / 2, np.array([-math.sin(r), math.cos(r)]) * h / 2
    return np.array([cx, cy] + np.stack([-u - v, u - v, u + v, v - u]), np.float32)


def box_iou(a, b):
    """(n, 4) · (m, 4) → (n, m)"""
    lo, hi = np.maximum(a[:, None, :2], b[None, :, :2]), np.minimum(a[:, None, 2:], b[None, :, 2:])
    inter = np.clip(hi - lo, 0, None).prod(-1)
    area = lambda x: (x[:, 2:] - x[:, :2]).prod(-1)
    return inter / np.maximum(area(a)[:, None] + area(b)[None] - inter, 1e-9)


def apart(box, clash, top):
    """점수 순에서, 앞에 남긴 것과 부딪히지 않는 것의 번호 (top 개까지)."""
    keep = []
    for i in range(len(box)):
        if len(keep) < top and not clash[i, keep].any():
            keep.append(i)
    return np.array(keep, int)


def decode_centernet(heat, size, offset, angle, width, height, threshold, top, every_class=False):
    """→ 점수 순 클래스 · 점수 · 상자 (px) · 긴 축 (rad) · 각도 신뢰도. width · height = 원본 영상.
    종류마다 봉우리를 따로 찾으니 헷갈린 물체 하나가 두 종류로 나온다: 거의 같은 자리 (IoU 0.7) 면 점수 높은 것만 남긴다 (every_class = mAP 를 잴 때는 다 둔다)."""
    _, gh, gw = heat.shape
    pad = np.pad(heat, ((0, 0), (1, 1), (1, 1)))
    near = np.max([pad[:, y:y + gh, x:x + gw] for y in range(3) for x in range(3)], axis=0)
    at = np.flatnonzero((heat >= near) & (heat >= threshold))
    score = heat.ravel()[at]
    order = np.argsort(-score)[:top]
    cls, iy, ix = np.unravel_index(at[order], heat.shape)
    half = size[:, iy, ix] / 2
    center = (np.stack([ix, iy]) + offset[:, iy, ix]) / [[gw], [gh]]
    box = np.concatenate([center - half, center + half]).clip(0, 1).T * [width, height, width, height]
    # 망의 입력에서 잰 각 → 원본 영상 비율로 (비율이 같으면 그대로다)
    c, s = angle[:, iy, ix]
    a = np.arctan2(s, c) / 2
    found = dict(cls=cls, score=score[order], box=box, angle=np.arctan2(np.sin(a) * height / gh, np.cos(a) * width / gw), confidence=np.hypot(c, s).clip(0, 1))
    if every_class:
        return found
    keep = apart(box, box_iou(box, box) > 0.7, top)
    return {k: v[keep] for k, v in found.items()}


class Detector:
    def __init__(self, folder, device="auto", threads=2):
        import onnxruntime as ort
        self.folder, self.name = Path(folder), Path(folder).name
        self.meta = json.loads((self.folder / "classes.json").read_text(encoding="utf-8"))
        self.classes, self.size = self.meta["classes"], (int(self.meta["width"]), int(self.meta["height"]))
        self.format = self.meta.get("format", "centernet")
        if self.format not in ("centernet", "yolo-obb"):
            raise ValueError(f"{self.name}: 모르는 형식 {self.format}")
        self.session = ort.InferenceSession(str(self.folder / "detector.onnx"), sess_options=devices.session_options(threads), providers=devices.ort_providers(device))
        self.provider = self.session.get_providers()[0]
        self.input = self.session.get_inputs()[0].name
        self.worker = ThreadPoolExecutor(max_workers=1)  # 늘 같은 스레드에서: 요청 스레드마다 돌리면 CUDA 가 핸들을 새로 만들어 ~100 ms 늦다

    def detect(self, image, threshold=THRESHOLD, top=TOP, every_class=False):
        """RGB PIL 영상 → 점수 순 {"cls", "score", "box" (px), "angle" (rad), "confidence"} (yolo-obb 는 "corners" (n, 4, 2) 도)
        every_class: 한 자리에 종류마다 하나씩 (mAP 를 잴 때). 아니면 가장 그럴듯한 종류만 (서비스)."""
        return (self._yolo if self.format == "yolo-obb" else self._centernet)(image, threshold, top, every_class)

    def _run(self, image):
        x = np.asarray(image, np.float32).transpose(2, 0, 1)[None] / 255.0
        return [t[0] for t in self.worker.submit(self.session.run, None, {self.input: x}).result()]

    def _centernet(self, image, threshold, top, every_class):
        out = self._run(image if image.size == self.size else image.resize(self.size, Image.BILINEAR))
        return decode_centernet(*out, *image.size, threshold, top, every_class)

    def _yolo(self, image, threshold, top, every_class):
        (width, height), (w, h) = self.size, image.size
        scale = min(width / w, height / h)
        nw, nh = round(w * scale), round(h * scale)
        left, up = (width - nw) // 2, (height - nh) // 2
        canvas = Image.new("RGB", self.size, (114, 114, 114))
        canvas.paste(image if (nw, nh) == image.size else image.resize((nw, nh), Image.BILINEAR), (left, up))
        out = self._run(canvas)[0].T
        points = out[:, 4:4 + len(self.classes)]
        at, cls = np.nonzero(points >= threshold) if every_class else (np.arange(len(points)), points.argmax(1))
        score = points[at, cls]
        order = np.flatnonzero(score >= threshold)
        order = order[np.argsort(-score[order])][:1000]
        out, score, cls = out[at[order]], score[order], cls[order]
        corners = np.array([(rectangle(*o[:4], o[-1]) - [left, up]) / scale for o in out], np.float32).reshape(-1, 4, 2)
        box = np.concatenate([corners.min(1), corners.max(1)], 1).clip(0, [w, h, w, h])
        # 같은 종류끼리 바깥 상자 IoU 0.5 로 겹친 것을 지운다 (recycling-ws 의 서버와 같다)
        keep = apart(box, (box_iou(box, box) > 0.5) & (cls[:, None] == cls[None]), top)
        long, short = out[keep, 2:4].max(1), out[keep, 2:4].min(1)
        return dict(cls=cls[keep], score=score[keep], box=box[keep], angle=out[keep, -1] + np.where(out[keep, 2] >= out[keep, 3], 0.0, math.pi / 2),
                    confidence=(long / np.maximum(short, 1e-6) - 1).clip(0, 1), corners=corners[keep])

    def answer(self, image):
        """object-detector 가 읽는 물체 목록: category · label · bbox (0~1000) · angle (도, 화면 x 축에서 아래로 +, -90~90) · angle_confidence."""
        found, (w, h) = self.detect(image), image.size
        out = []
        for cls, score, box, angle, confidence in zip(*(found[k] for k in ("cls", "score", "box", "angle", "confidence"))):
            category, _, label = self.classes[cls].partition("/")  # "can" 처럼 / 가 없으면 label 은 빈칸
            out.append({"category": category, "label": label, "score": round(float(score), 3),
                        "bbox": [math.floor(float(v) * 1000 + 0.5) for v in box / [w, h, w, h]],
                        "angle": round((math.degrees(float(angle)) + 90.0) % 180.0 - 90.0, 1), "angle_confidence": round(float(confidence), 2)})
        return sorted(out, key=lambda o: o["bbox"][0])
