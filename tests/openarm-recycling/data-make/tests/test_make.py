"""python -m unittest discover -s tests   (data-make 에서)"""
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

import yaml
from PIL import Image

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))
from belt_pictures import BeltPictures  # noqa: E402
from label_check import CLASSES, faults  # noqa: E402
from srf_gym.synthetic.picture_set import seeds  # noqa: E402


class MakeTest(unittest.TestCase):
    def test_config(self):
        config = yaml.safe_load((HERE / "config/data.yaml").read_text(encoding="utf-8"))
        seeds(config)  # 겹치면 던진다
        self.assertEqual(config["chunk"] % config["views"], 0)  # 한 장면이 두 조각에 걸치지 않는다
        items = yaml.safe_load((HERE / "config" / config["items"]).read_text(encoding="utf-8"))
        self.assertEqual(tuple(items["kinds"]), CLASSES)

    def test_new_items_are_not_taught(self):
        configs = HERE.parent / "configs"
        text, items = (HERE / "config/data.yaml").read_text(encoding="utf-8"), (configs / "items.yaml").read_text(encoding="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            BeltPictures(HERE / "config/data.yaml", None, folder / "good")
            shutil.copytree(configs / "objects/new", folder / "objects/new")
            for one in ("line", "world"):
                text = text.replace(f"{one}: ./", f"{one}: {HERE}/config/").replace(f"{one}: ../", f"{one}: {HERE}/config/../")
            wrong = folder / "data.yaml"
            wrong.write_text(text.replace("items: ../../configs/items.yaml", "items: ./items.yaml"), encoding="utf-8")
            for i, (old, new) in enumerate((("./objects/new/tray.yaml", "./objects/paper_cup.yaml"), ("[0.066, 0.122], ", ""))):  # 학습의 물건 · 피하지 않는 크기
                self.assertIn(old, items)
                (folder / "items.yaml").write_text(items.replace(old, new), encoding="utf-8")
                with self.assertRaises(SystemExit) as stopped:
                    BeltPictures(wrong, None, folder / f"wrong{i}")
                self.assertIn("also used in train", str(stopped.exception))
            with self.assertRaises(SystemExit):
                BeltPictures(wrong, None, folder / "good")  # 다른 물건으로 만든 폴더에는 이어 만들지 않는다

    def test_broken_labels_are_found(self):
        with tempfile.TemporaryDirectory() as folder:
            Image.new("RGB", (640, 360)).save(Path(folder) / "a.jpg")
            good = {"variant": "metal", "bbox": [0, 0, 640, 360], "visible_ratio": 1, "axis_deg": 30.0, "lying": True}
            label = {"image": "a.jpg", "width": 640, "height": 360}
            self.assertEqual(faults(label | {"objects": [good]}, Path(folder)), [])
            for wrong in ({"bbox": [10, 10, 10, 20]}, {"bbox": [0, 0, 641, 10]}, {"variant": "can"}, {"visible_ratio": 1.2}, {"lying": False}):
                self.assertEqual(len(faults(label | {"objects": [good | wrong]}, Path(folder))), 1, wrong)
            self.assertEqual(len(faults(label | {"image": "b.jpg", "objects": []}, Path(folder))), 1)
            mask = Image.new("L", (640, 360))
            mask.paste(1, (0, 0, 10, 10))
            mask.save(Path(folder) / "m.png")
            for pixels, wrong in ((100, 0), (99, 1)):
                self.assertEqual(len(faults(label | {"mask": "m.png", "objects": [good | {"pixels": pixels}]}, Path(folder))), wrong)


if __name__ == "__main__":
    unittest.main()
