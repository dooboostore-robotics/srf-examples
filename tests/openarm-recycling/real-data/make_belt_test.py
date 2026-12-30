"""진짜 벨트의 시험 (RECLAIM): make_belt_test.py <받은 폴더> <낼 폴더> [묶음 ...]    묶음 하나 = 재질 하나라서 종류는 묶음이 말하고, 상자는 빈 벨트와 견줘 찾는다
  <낼 폴더>/{look,kept}/<묶음>/ 에 images/ · labels.jsonl, <낼 폴더>/check/<묶음>/ 에 check_<n>.jpg (사람이 본다). 틀린 장은 belt_test.yaml 의 drop 에 적고 다시 부른다"""
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402

from photos.belt_boxes import BeltBoxes  # noqa: E402
from photos.photo_set import WIDTH, PhotoSet  # noqa: E402

KIND = {"reclaim_pet": "plastic", "reclaim_hdpe": "plastic", "reclaim_pp_ps": "plastic", "reclaim_aluminum": "metal", "reclaim_tetrapak": "carton"}
EACH, ACROSS = 48, 4


def main(photos: Path, out: Path, names):
    drop = yaml.safe_load((Path(__file__).parent / "belt_test.yaml").read_text())["drop"]
    for name in names or KIND:
        files = sorted((photos / name).rglob("*.jpg"), key=lambda p: (len(p.stem), p.stem))
        boxes = BeltBoxes([cv2.imread(str(f)) for f in files[:: max(1, len(files) // 60)]])
        shutil.rmtree(out / "check" / name, ignore_errors=True)
        (out / "check" / name).mkdir(parents=True)
        for half in ("look", "kept"):
            shutil.rmtree(out / half / name, ignore_errors=True)
        there, seen = [PhotoSet(out / half / name) for half in ("look", "kept")], []  # 앞의 반은 고르는 데, 뒤의 반은 끝까지 보지 않는다
        for file in files[5 :: len(files) // EACH][:EACH]:
            picture = cv2.imread(str(file))
            found = boxes.find(picture)
            look = np.clip(picture * 1.6, 0, 255).astype(np.uint8)
            for x0, y0, x1, y1, _ in found:
                cv2.rectangle(look, (x0, y0), (x1, y1), (0, 255, 0), 5)
            cv2.putText(look, file.stem, (150, 990), 0, 2, (0, 255, 255), 4)
            seen.append(cv2.resize(look, (480, 256), interpolation=cv2.INTER_AREA))
            if found and file.stem.split()[-1] not in map(str, drop.get(name, [])):
                scale = WIDTH / picture.shape[1]
                small = cv2.resize(picture, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                there[len(seen) > EACH / 2].add(file.stem, name, small, [(KIND[name], [v * scale for v in box[:4]], None, 1.0) for box in found])
        for n in range(0, len(seen), 24):
            cv2.imwrite(str(out / "check" / name / f"check_{n // 24}.jpg"), np.vstack([np.hstack(seen[i : i + ACROSS]) for i in range(n, n + 24, ACROSS)]))
        print(name, [side.count for side in there], "pictures", flush=True)


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:])
