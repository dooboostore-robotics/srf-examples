import subprocess
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[2] / "libs/srf-gym/src"))
from srf_gym.synthetic.picture_set import PictureSet  # noqa: E402

from label_check import faults, summary  # noqa: E402
from sheet import draw_sheet  # noqa: E402


class BeltPictures(PictureSet):
    """벨트의 그림 묶음. app: 로봇의 몸이 있는 자리 (../make-config.sh 가 만든 artifacts/app.yaml)"""

    def __init__(self, config_path, app, out=None, count=None, jobs=None):
        super().__init__(config_path, out, count, jobs)
        self.items_path = config_path.parent / self.config["items"]
        self.items = items = yaml.safe_load(self.items_path.read_text(encoding="utf-8"))
        for name in ("items", "line", "world"):  # 이 파일들이 바뀌어도 앞서 만든 것과 섞지 않는다
            text, used = (config_path.parent / self.config[name]).read_text(encoding="utf-8"), self.out / f"{name}.yaml"
            if used.exists() and used.read_text(encoding="utf-8") != text:
                sys.exit(f"{self.out} was made with another {self.config[name]}: use a new folder (--out, or out in the config)")
            used.write_text(text, encoding="utf-8")
        for split in self.apart():
            theirs = {one for files in items[split]["files"].values() for one in files}
            seen = {one for kind in items["kinds"].values() for one in kind["files"]} & theirs
            if isinstance(items["prints"], list):
                seen |= set(items["prints"]) & set(items[split]["prints"])
            seen |= self.not_avoided(theirs)
            if seen:
                sys.exit(f"items/{split}: also used in train: {', '.join(sorted(seen))}")
        self.app = app

    def not_avoided(self, files):
        """지어낸 모양이 똑같이 나올 수 있는 물건 파일: 멀쩡한 캔 · 병 · 네모 팩인데 그 크기가 shapes 의 avoid 에 없다"""
        shapes, kinds, out = self.items.get("shapes", {}), self.items["kinds"], set()
        for one in files:
            form = next((f for f, start in (("can", "can_"), ("bottle", "bottle_"), ("pack", "brick_"), ("pack", "milk_"), ("tube", "paper_tube")) if Path(one).name.startswith(start)), None)
            if form is None or "crushed" in one:
                continue
            solid = yaml.safe_load((self.items_path.parent / one).read_text(encoding="utf-8"))["parts"]["solid"]
            size = [2 * solid["radius"], solid["height"]] if solid["shape"] == "cylinder" else [solid["size"][0], solid["size"][2]]
            kind = next(name for split in self.apart() for name, theirs in self.items[split]["files"].items() if one in theirs)
            for shape in (shapes[name] for name in kinds[kind].get("made", {})):  # 같은 종류의 같은 모양끼리만
                if shape["form"] == form and bool(shape.get("gable")) == Path(one).name.startswith("milk_") and self.within(size, shape) and not any(max(abs(a - b) for a, b in zip(size, known)) < 1e-6 for known in shape.get("avoid", [])):
                    out.add(one)
        return out

    @staticmethod
    def within(size, shape):
        """이 [굵기, 높이] 가 그 모양에서 나올 수 있나"""
        across = shape.get("diameter") or shape["width"]
        high = shape.get("height") or [size[0] * k for k in shape["tall"]]
        return all(low <= one <= top for one, (low, top) in zip(size, (across, high)))

    def apart(self):
        """제 물건을 따로 가진 묶음들 (items.yaml 에 그 이름의 칸이 있다)"""
        return [split for split in self.count if split in self.items]

    def draw(self, split, raw, count, seed):
        items = ["--items", split] if split in self.apart() else []
        done = subprocess.run([HERE / "build/data_make", self.path, "--config", self.app, *items, "--out", raw, "--count", str(count), "--seed", str(seed)], capture_output=True, text=True)
        if done.returncode:
            raise RuntimeError(f"data_make (seed {seed}): {done.stderr[-2000:]}")

    def grain(self, label):
        return [label["scene"]["seed"], int(Path(label["image"]).stem)]  # 한 장면의 여러 장이 같은 잡음을 갖지 않게

    def finished(self, folder, labels):
        broken = [f"{x['image']}: {why}" for x in labels for why in faults(x, folder)]
        if broken:
            raise RuntimeError(f"{folder}: {len(broken)} broken labels: {broken[:5]}")
        print(f"[data-make] {folder.name}: {summary(labels)}", flush=True)
        draw_sheet(folder, labels[:24], self.out / f"sample_{folder.name}.jpg")
