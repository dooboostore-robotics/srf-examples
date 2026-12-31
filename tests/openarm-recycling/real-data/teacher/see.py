"""선생이 학습 사진에서 본 것: see.py <labels.jsonl 이 있는 폴더> <선생.onnx> <낼 파일.jsonl>    한 장에 한 줄. 다시 부르면 이어서"""
import json
import sys
from pathlib import Path

from teacher import Teacher
from cfg import BeltDetectorCfg
from PIL import Image


def main():
    folder, onnx, out = Path(sys.argv[1]), sys.argv[2], Path(sys.argv[3])
    teacher = Teacher(onnx, len(BeltDetectorCfg().classes))
    print("runs on", teacher.session.get_providers()[0], flush=True)
    lines = (folder / "labels.jsonl").read_text().splitlines()
    done = out.read_text().splitlines() if out.exists() else []
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("w") as to:
        for i, line in enumerate(lines):
            if i < len(done) - 1:  # 마지막 줄은 끊겼을 수 있다
                to.write(done[i] + "\n")
                continue
            image = json.loads(line)["image"]
            with Image.open(folder / image) as picture:
                box, p = teacher.see(picture.convert("RGB"))
            to.write(json.dumps({"image": image, "box": box.round(1).tolist(), "p": p.round(3).tolist()}) + "\n")
            to.flush()
    print("SEE-DONE", len(lines), flush=True)


if __name__ == "__main__":
    main()
