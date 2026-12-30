"""받은 스캔 → 볼록 조각으로 부딪치는 물건: make_scans.py <받은 스캔의 폴더> <낼 폴더>    → <이름>/ … 와 items.yaml"""
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import yaml  # noqa: E402

from scan.gltf_reader import GltfReader  # noqa: E402
from scan.obj_reader import ObjReader  # noqa: E402
from scan.scan_item import ScanItem  # noqa: E402

SOURCES = {"gso": ("Google Scanned Objects, https://fuel.gazebosim.org/1.0/GoogleResearch/models/{}", "CC-BY-4.0", "Google Research"),
           "ycb": ("YCB Object and Model Set, http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com/data/google/{}_google_16k.tgz", "CC-BY-4.0", "Calli, Singh, Walsman, Srinivasa, Abbeel, Dollar"),
           "ph": ("Poly Haven, https://polyhaven.com/a/{}", "CC0-1.0", "Poly Haven")}
THIN = (0.006, 0.084)  # 쥘 수 있는 가장 얇은 변 (m)


def main(scans: Path, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    listed, made = yaml.safe_load((Path(__file__).parent / "scans.yaml").read_text()), {}
    for split, items in listed.items():
        for name, one in items.items():
            place, _, part = one["from"].partition(":")
            shop, _, folder = place.partition("/")
            item = ScanItem(name, one["kind"], (GltfReader() if shop == "ph" else ObjReader()).read(scans / place, part or None), one.get("up", "z"))
            assert THIN[0] <= item.mesh.size().min() <= THIN[1], (name, item.mesh.size())
            shutil.rmtree(out / name, ignore_errors=True)
            source, license, author = SOURCES[shop]
            made[name] = {"split": split} | item.write(out / name) | {"source": source.format(folder), "license": license, "author": author}
            print(name, made[name]["size"], made[name]["mass"], made[name]["pieces"], made[name]["fit"], flush=True)
    (out / "items.yaml").write_text(yaml.safe_dump(made, sort_keys=False, allow_unicode=True, width=1000))


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
