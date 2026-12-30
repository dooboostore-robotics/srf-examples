import numpy as np
from crop import crop


class TwoStage:
    """detector 가 찾은 상자의 종류를 sorter (onnx 세션) 가 다시 붙인다. 상자와 점수는 그대로"""

    def __init__(self, detector, sorter, cfg):
        self.detector, self.sorter, self.cfg = detector, sorter, cfg

    def detect(self, image, threshold=0.4, top=20):
        found = self.detector.detect(image, threshold=threshold, top=top)
        if not len(found["box"]):
            return found
        picture = np.asarray(image)
        cls = []
        for box in found["box"]:  # 한 장씩: 내보낸 망의 묶음은 하나다
            x = crop(picture, box, self.cfg.side, self.cfg.wide).transpose(2, 0, 1)[None].astype(np.float32) / 255
            cls.append(int(self.sorter.run(None, {"image": x})[0].argmax()))
        return found | {"cls": np.array(cls)}
