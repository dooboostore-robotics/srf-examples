"""$PYTHON -m unittest test_server   (이 폴더에서). 망을 배우지 않은 작은 onnx 를 만들어 서버를 켜고 묻는다."""
import io
import json
import tempfile
import threading
import unittest
import unittest.mock
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper
from PIL import Image

import server
from detector import box_iou, decode_centernet


def fake_model(folder):
    """무엇을 넣어도 물체 하나 (둘째 종류, 가운데 (20.5, 10.5) 칸, 화면의 1/4 크기, 45°) 를 내는 centernet. 헷갈린 첫째 종류도 점수 낮게 같이 낸다."""
    heat, size, offset, angle = (np.zeros((1, n, 90, 160), np.float32) for n in (2, 2, 2, 2))
    heat[0, 1, 10, 20], heat[0, 0, 10, 20], size[:], offset[:], angle[0, 1] = 0.9, 0.5, 0.25, 0.5, 1.0
    zero = helper.make_node("ReduceSum", ["image"], ["sum"], keepdims=0)
    nodes, values = [zero, helper.make_node("Mul", ["sum", "nothing"], ["zero"])], [numpy_helper.from_array(np.float32(0), "nothing")]
    for name, value in (("heat", heat), ("size", size), ("offset", offset), ("angle", angle)):
        values.append(numpy_helper.from_array(value, name + "_value"))
        nodes.append(helper.make_node("Add", [name + "_value", "zero"], [name]))
    graph = helper.make_graph(nodes, "fake", [helper.make_tensor_value_info("image", TensorProto.FLOAT, [1, 3, 360, 640])],
                              [helper.make_tensor_value_info(n, TensorProto.FLOAT, v.shape) for n, v in (("heat", heat), ("size", size), ("offset", offset), ("angle", angle))], values)
    folder.mkdir(parents=True)
    onnx.save(helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)], ir_version=9), folder / "detector.onnx")
    (folder / "classes.json").write_text(json.dumps({"classes": ["can/a", "pet/b"], "width": 640, "height": 360, "format": "centernet"}))


class ServerTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = tempfile.TemporaryDirectory()
        fake_model(Path(cls.folder.name) / "models/fake")
        server.Handler.models = server.Models([Path(cls.folder.name) / "models"], "cpu")
        cls.http = ThreadingHTTPServer(("127.0.0.1", 0), server.Handler)
        threading.Thread(target=cls.http.serve_forever, daemon=True).start()
        cls.url = f"http://127.0.0.1:{cls.http.server_address[1]}"

    @classmethod
    def tearDownClass(cls):
        cls.http.shutdown()
        cls.http.server_close()
        cls.folder.cleanup()

    def ask(self, path, body=None, kind="application/json"):
        try:
            with urllib.request.urlopen(urllib.request.Request(self.url + path, body, {"Content-Type": kind} if body else {}), timeout=20) as r:
                return r.status, json.load(r)
        except urllib.error.HTTPError as error:
            return error.code, json.load(error)

    def multipart(self, info, image):
        return b"".join(b'--x\r\nContent-Disposition: form-data; name="%s"\r\n\r\n%s\r\n' % (n, v) for n, v in ((b"info", json.dumps(info).encode()), (b"image", image))) + b"--x--\r\n"

    def test_detect(self):
        data = io.BytesIO()
        Image.new("RGB", (640, 360)).save(data, "JPEG")
        info = {"encoding": "jpeg", "width": 640, "height": 360, "meta": {"seq": 7}, "hfov_deg": 69.4, "tag_size": 0.05}
        status, got = self.ask("/detect/fake", self.multipart(info, data.getvalue()), "multipart/form-data; boundary=x")
        self.assertEqual((status, got["ok"], got["model"], got["meta"], got["tags"]), (200, True, "fake", {"seq": 7}, []))
        self.assertEqual(got["objects"], [{"category": "pet", "label": "b", "score": 0.9, "bbox": [3, 0, 253, 242], "angle": 45.0, "angle_confidence": 1.0}])  # 같은 자리의 첫째 종류는 빠진다
        raw = np.zeros((360, 640, 3), np.uint8).tobytes()
        self.assertEqual(self.ask("/detect/fake", self.multipart(info | {"encoding": "bgr8"}, raw), "multipart/form-data; boundary=x")[1]["objects"], got["objects"])
        self.assertEqual(self.ask("/health")[1], {"ok": True, "models": ["fake"], "loaded": {"fake": "CPUExecutionProvider"}})

    def test_class_without_a_slash(self):
        detector = server.Detector(Path(self.folder.name) / "models/fake", "cpu")
        detector.classes = ["can", "other"]
        self.assertEqual([(o["category"], o["label"]) for o in detector.answer(Image.new("RGB", (640, 360)))], [("other", "")])

    def test_full_disk_does_not_stop_answers(self):
        data = io.BytesIO()
        Image.new("RGB", (640, 360)).save(data, "JPEG")
        with unittest.mock.patch("sys.stderr", unittest.mock.Mock(write=unittest.mock.Mock(side_effect=OSError(28, "No space left on device")))):
            got = [self.ask("/detect/fake", self.multipart({}, image), "multipart/form-data; boundary=x")[0] for image in (data.getvalue(), b"not an image", data.getvalue())]
        self.assertEqual(got, [200, 400, 200])

    def test_wrong_requests(self):
        for path in ("/detect/none", "/detect/..%2Fmodels%2Ffake", "/detect/"):
            status, got = self.ask(path, b"{}")
            self.assertEqual((status, got["ok"]), (400, False))
            self.assertIn("모델 없음", got["error"])
        self.assertEqual(self.ask("/detect", b"{}")[0], 404)
        self.assertEqual(self.ask("/detect/fake", self.multipart({"encoding": "jpeg"}, b"not an image"), "multipart/form-data; boundary=x")[0], 400)
        self.assertEqual(self.ask("/models")[1]["models"][0]["name"], "fake")  # 그 뒤에도 돈다

    def test_box_iou(self):
        self.assertAlmostEqual(float(box_iou(np.array([[0, 0, 2, 2.0]]), np.array([[1, 0, 3, 2.0]]))[0, 0]), 1 / 3)
        nothing = decode_centernet(*(np.zeros((2, 90, 160), np.float32) for _ in range(4)), 640, 360, 0.4, 20)
        self.assertEqual(nothing["box"].shape, (0, 4))


if __name__ == "__main__":
    unittest.main()
