"""arm_planning_trial --self 가 적은 자세마다 막힌 쌍의 진짜 틈 (mm) 을 URDF 의 메시에서 잰다.

C++ 의 몸 (4 mm 칸) 과 따로 센다: 겉면을 0.7 mm 간격으로 뿌려 가장 가까운 두 점의 거리 (참보다 0.5 mm 까지 크게 나올 수 있다).
  python measure/self_gap.py 결과.txt FILE.urdf 이름=폴더,이름=폴더
"""
import collections
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import cKDTree

GRIP = 0.01  # trial.cpp 의 kGrip
SPACING = 0.0007


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def pose(node):
    t = np.eye(4)
    if node is not None:
        t[:3, :3] = rpy(*map(float, node.get("rpy", "0 0 0").split()))
        t[:3, 3] = list(map(float, node.get("xyz", "0 0 0").split()))
    return t


def triangles(geometry, packages):
    shape = geometry[0]
    if shape.tag == "mesh":
        name, rest = shape.get("filename")[len("package://"):].split("/", 1)
        data = open(packages[name] + "/" + rest, "rb").read()
        n = int.from_bytes(data[80:84], "little")
        assert len(data) == 84 + 50 * n, "binary STL 만 읽는다"
        raw = np.frombuffer(data[84:], np.uint8).reshape(n, 50)[:, 12:48].copy()
        return raw.view("<f4").reshape(n, 3, 3).astype(float) * np.array(list(map(float, shape.get("scale", "1 1 1").split())))
    if shape.tag == "box":
        x, y, z = (float(v) / 2 for v in shape.get("size").split())
        c = np.array([[a, b, d] for a in (-x, x) for b in (-y, y) for d in (-z, z)])
        faces = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    else:
        assert shape.tag == "cylinder", shape.tag
        r, h, k = float(shape.get("radius")), float(shape.get("length")) / 2, 48
        a = np.arange(k) * 2 * np.pi / k
        c = np.vstack([np.c_[r * np.cos(a), r * np.sin(a), 0 * a + z] for z in (-h, h)] + [[[0, 0, -h], [0, 0, h]]])
        faces = [(i, (i + 1) % k, (i + 1) % k + k, i + k) for i in range(k)] + [(2 * k + s, i + s * k, (i + 1) % k + s * k, (i + 1) % k + s * k) for i in range(k) for s in (0, 1)]
    return np.array([[c[f[0]], c[f[1]], c[f[2]]] for f in faces] + [[c[f[0]], c[f[2]], c[f[3]]] for f in faces])


def sprinkle(tris):
    out = []
    for t in tris:
        n = 1 + int(max(np.linalg.norm(t[1] - t[0]), np.linalg.norm(t[2] - t[1]), np.linalg.norm(t[0] - t[2])) / SPACING)
        u, v = np.meshgrid(np.arange(n + 1), np.arange(n + 1))
        keep = u + v <= n
        u, v = u[keep] / n, v[keep] / n
        out.append(t[0] + np.outer(u, t[1] - t[0]) + np.outer(v, t[2] - t[0]))
    points = np.vstack(out)
    return points[np.unique(np.floor(points / (SPACING / 2)).astype(np.int64), axis=0, return_index=True)[1]]


def main():
    rows, urdf, packages = sys.argv[1], ET.parse(sys.argv[2]).getroot(), dict(p.split("=") for p in sys.argv[3].split(","))
    joints = {j.find("child").get("link"): j for j in urdf.findall("joint")}
    links = {link.get("name"): link for link in urdf.findall("link")}
    cloud = {}

    def points(name):
        if name not in cloud:
            parts = [(pose(c.find("origin")), sprinkle(triangles(c.find("geometry"), packages))) for c in links[name].findall("collision")]
            cloud[name] = np.vstack([p @ t[:3, :3].T + t[:3, 3] for t, p in parts])
        return cloud[name]

    def place(name, q):
        if name not in joints:
            return np.eye(4)
        j = joints[name]
        t = place(j.find("parent").get("link"), q) @ pose(j.find("origin"))
        value = q.get(j.get("name"), 0.0)
        if j.get("type") in ("revolute", "continuous", "prismatic"):
            axis = np.array(list(map(float, j.find("axis").get("xyz").split())))
            m = np.eye(4)
            if j.get("type") == "prismatic":
                m[:3, 3] = axis * value
            else:
                k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                m[:3, :3] = np.eye(3) + np.sin(value) * k + (1 - np.cos(value)) * k @ k
            t = t @ m
        return t

    trees = {}

    def gap(a, b, q):
        if len(points(a)) > len(points(b)):
            a, b = b, a
        if b not in trees:
            trees[b] = cKDTree(points(b))
        t = np.linalg.inv(place(b, q)) @ place(a, q)
        return 1000 * trees[b].query(points(a) @ t[:3, :3].T + t[:3, 3])[0].min()

    print("종류\t씨\t번호\t쌍\t진짜 틈 mm\t4mm 로 막나\t지금 막나\t0 으로 막나")
    for line in open(rows):
        c = line.rstrip("\n").split("\t")
        if c[0] not in ("goal", "touch"):
            continue
        q = {f"joint{i + 1}": float(v) for i, v in enumerate(c[3:7])}
        q["gripper_left_joint"] = q["gripper_right_joint"] = GRIP
        blocked = [set(p for p in v.split(";") if p and p != "-") for v in c[7:10]]
        for pair in sorted(set().union(*blocked)):
            print(c[0], c[1], c[2], pair, f"{gap(*pair.split('/'), q):.2f}", *(int(pair in b) for b in blocked), sep="\t", flush=True)
        if c[0] == "touch" and not blocked[1]:
            print("missed", c[1], c[2], "-", "-", 0, 0, 0, sep="\t", flush=True)


if __name__ == "__main__":
    main()
