"""사진에서 오린 물건 (photo_items.yaml): make_photo_items.py <받은 폴더> <낼 폴더>    → <이름>.yaml (시뮬레이터의 물건) 과 <이름>/{photo.obj, clear.obj, piece.obj, skin.jpg}"""
import random
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import yaml  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402

from photos.coco_photos import CocoPhotos  # noqa: E402
from photos.cutout import Cutout  # noqa: E402
from photos.kinds import ENHANCED, TACO  # noqa: E402
from photos.outlined import Outlined  # noqa: E402
from photos.relief import Relief  # noqa: E402

BRIGHT = 205  # 햇빛에 찍은 사진은 하얗게 넘친다: 밝은 데를 여기에 맞춘다


def write(folder: Path, relief: Relief, one: dict):
    shutil.rmtree(folder, ignore_errors=True)
    folder.mkdir(parents=True)
    cv2.imwrite(str(folder / "skin.jpg"), relief.picture, [cv2.IMWRITE_JPEG_QUALITY, 95])
    size = np.ptp(relief.points, axis=0).tolist()
    clear, parts = relief.clear & ("opacity" in one), {}
    for name, faces in (("photo", relief.faces[~clear]), ("clear", relief.faces[clear])):
        if len(faces):
            (folder / f"{name}.obj").write_text("".join("v %.6f %.6f %.6f\n" % tuple(p) for p in relief.points) + "".join("vt %.6f %.6f\n" % tuple(t) for t in relief.uv) + "".join("f {0}/{0} {1}/{1} {2}/{2}\n".format(*(f + 1)) for f in faces))
            parts[name] = {"shape": "mesh", "mesh": f"./{folder.name}/{name}.obj", "texture": f"./{folder.name}/skin.jpg", "gloss": one["gloss"], "roughness": one["roughness"], "pose": {"z": round(size[2] / 2, 5)}}
    if "clear" in parts:
        parts["clear"]["opacity"] = one["opacity"]
    hull = ConvexHull(relief.points)
    at = {int(v): i for i, v in enumerate(hull.vertices, 1)}
    outward = [f if np.dot(np.cross(relief.points[f[1]] - relief.points[f[0]], relief.points[f[2]] - relief.points[f[0]]), e[:3]) > 0 else f[::-1] for f, e in zip(hull.simplices, hull.equations)]
    (folder / "piece.obj").write_text("".join("v %.6f %.6f %.6f\n" % tuple(relief.points[v]) for v in hull.vertices) + "".join("f %d %d %d\n" % tuple(at[int(v)] for v in f) for f in outward))
    parts["piece"] = {"shape": "mesh", "mesh": f"./{folder.name}/piece.obj", "collides": True, "visible": False, "pose": {"z": round(size[2] / 2, 5)}}
    folder.with_suffix(".yaml").write_text(yaml.safe_dump({"body_type": "dynamic", "mass": one["mass"] if "mass" in one else round(one["area_mass"] * relief.area, 4), "parts": parts}, sort_keys=False))
    return size


def outlined(picture, box, rings):
    """큰 사진에서 그 물건만, 700 화소까지"""
    scale = min(1.0, 700 / max(box[2] - box[0], box[3] - box[1]))
    x0, y0 = max(0, int(box[0]) - 40), max(0, int(box[1]) - 40)
    part = cv2.resize(picture[y0 : int(box[3]) + 40, x0 : int(box[2]) + 40], None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    inside = np.zeros(part.shape[:2], np.uint8)
    cv2.fillPoly(inside, [((r - [x0, y0]) * scale).astype(np.int32) for r in rings], 1)
    part = (part * min(1.0, BRIGHT / np.percentile(part.max(2)[inside > 0], 90))).astype(np.uint8)
    return Outlined(part, [(v - m) * scale for v, m in zip(box, (x0, y0, x0, y0))], [((r - [x0, y0]) * scale).astype(np.float32) for r in rings])


def from_outlines(photos, out, listed):
    """위에서 크기를 재며 찍은 사진: 눈으로 고른 물건마다 <사진>_<윤곽의 차례>"""
    shapes, listed = listed["shapes"], listed["enhanced"]
    data, made = CocoPhotos(next((photos / "enhanced_photos").glob("**/instances_default.json")), ENHANCED), {}
    picks = {photo: (thing, one["shape"]) for thing, one in listed["things"].items() for photo in one["photos"]}
    data.data["images"] = [i for i in data.data["images"] if any(f"{Path(i['file_name']).stem.lower()}_{k}" in picks for k in range(len(data.things.get(i["id"], []))))]
    for photo, picture, things in data:
        for k, (_, box, rings) in enumerate(things):
            pick = f"{Path(photo).stem.lower()}_{k}"
            if pick not in picks:
                continue
            thing, shape = picks[pick]
            one, name, cutout = shapes[shape], f"{shape}_{pick}", outlined(picture, box, rings)
            long = max(cv2.minAreaRect(rings[0])[1]) * listed["mm_per_pixel"] / 1000
            size = write(out / name, Relief(cutout, long, random.Random(name).uniform(*one["thick"]), one["relief"], one.get("edge", 1.0)), one)
            made[name] = {"kind": one["kind"], "size": [round(v, 4) for v in size], "thing": f"enhanced {thing}", "photo": f"enhanced {photo} #{k}"}
    assert len(made) == len(picks), picks.keys() - {n.split("_", n.count("_") - 2)[-1] for n in made}
    return made


def from_taco(photos, out, listed):
    """눈으로 고른 납작한 것 (주석의 번호). 사진에 자가 없어 크기는 그 모양의 범위에서 고른다"""
    labels, made = next((photos / "taco").glob("**/annotations.json")), {}
    data = CocoPhotos(labels, TACO)
    picks = {number: shape for shape, numbers in listed["taco"].items() for number in numbers}
    marks = {}
    for one in data.data["annotations"]:
        marks.setdefault(one["image_id"], []).append(one["id"])  # things 와 같은 차례
    data.data["images"] = [i for i in data.data["images"] if picks.keys() & set(marks.get(i["id"], []))]
    numbers = [marks[i["id"]] for i in data.data["images"]]
    for (photo, picture, things), ids in zip(data, numbers, strict=True):
        for number, (_, box, rings) in zip(ids, things, strict=True):
            if number not in picks:
                continue
            shape, name, dice = picks[number], f"{picks[number]}_taco{number}", random.Random(number)
            one, cutout = listed["shapes"][shape], outlined(picture, box, rings)
            long = dice.uniform(*one["long"])
            size = write(out / name, Relief(cutout, long, dice.uniform(*one["thick"]), one["relief"], one.get("edge", 1.0)), one)
            made[name] = {"kind": one["kind"], "size": [round(v, 4) for v in size], "thing": f"taco {number}", "photo": f"taco {photo} #{number}"}
    assert len(made) == len(picks), sorted(picks.keys() - {int(n.split("taco")[-1]) for n in made})
    return made


def main(photos: Path, out: Path):
    shutil.rmtree(out, ignore_errors=True)
    out.mkdir(parents=True)
    listed, made = yaml.safe_load((Path(__file__).parent / "photo_items.yaml").read_text()), {}
    for shape, folders in listed["trashnet"].items():
        one = listed["shapes"][shape]
        for folder, numbers in folders.items():
            for number in numbers:
                name = f"{shape}_{folder}{number}"
                dice = random.Random(name)
                cutout = Cutout(cv2.imread(str(photos / "trashnet/dataset-resized" / folder / f"{folder}{number}.jpg")))
                long = dice.uniform(*one["long"])
                size = write(out / name, Relief(cutout, long, dice.uniform(*one["thick"]), one["relief"], one.get("edge", 1.0)), one)
                made[name] = {"kind": one["kind"], "size": [round(v, 4) for v in size], "thing": f"trashnet {folder}{number}", "photo": f"trashnet {folder}{number}.jpg"}
    made |= from_outlines(photos, out, listed) | from_taco(photos, out, listed)
    for shape in listed["shapes"]:
        names = [n for n in made if n.startswith(shape + "_")]
        print(shape, len(names), "items of", len({made[n]["thing"] for n in names}), "things", flush=True)
    (out / "items.yaml").write_text(yaml.safe_dump(made, sort_keys=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
