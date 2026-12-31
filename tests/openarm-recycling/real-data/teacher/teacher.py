"""선생: 미리 진짜 사진에서 배운 RF-DETR (Apache-2.0) 을 우리 자료로 이어 가르친 것 (onnx). 학습의 정답을 채우는 데만 쓰고 로봇에는 싣지 않는다"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ml/object-detect"))
import cfg  # noqa: E402,F401  (서버의 코드의 자리를 알려 준다)
import devices  # noqa: E402
import numpy as np  # noqa: E402
import onnxruntime  # noqa: E402
from detector import apart, box_iou  # noqa: E402
from PIL import Image  # noqa: E402

MEAN, SPREAD = [0.485, 0.456, 0.406], [0.229, 0.224, 0.225]


class Teacher:
    def __init__(self, onnx, kinds):
        self.session, self.kinds = onnxruntime.InferenceSession(str(onnx), sess_options=devices.session_options(2), providers=devices.ort_providers("auto")), kinds
        self.side = self.session.get_inputs()[0].shape[2]

    def see(self, image, least=0.05):
        """→ (상자 (n, 4) 화소, 종류마다의 점수 (n, kinds)), 점수의 차례로"""
        x = np.asarray(image.resize((self.side, self.side), Image.BILINEAR), np.float32) / 255
        box, score = (o[0] for o in self.session.run(["dets", "labels"], {"input": ((x - MEAN) / SPREAD).astype(np.float32).transpose(2, 0, 1)[None]}))
        p = 1 / (1 + np.exp(-score[:, : self.kinds]))
        order = np.argsort(-p.max(1))
        order = order[p.max(1)[order] >= least]
        box, p = box[order], p[order]
        box = np.concatenate([box[:, :2] - box[:, 2:] / 2, box[:, :2] + box[:, 2:] / 2], 1).clip(0, 1) * np.tile(image.size, 2)
        keep = apart(box, box_iou(box, box) > 0.7, 100) if len(box) else []
        return box[keep], p[keep]
