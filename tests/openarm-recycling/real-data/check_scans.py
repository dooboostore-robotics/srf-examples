"""스캔 물건을 MuJoCo 에서 확인: check_scans.py <items.yaml 의 폴더>    서나 (세워 놓고 3 s) · 구르나 (눕혀 놓고 밀기) · 쥐어지나 (손끝 둘로 10 N, 5 cm 들어 1 s)"""
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

FORCE, LIFT = 10.0, 0.05


def model(folder, item, quat, height, fingers=False):
    spec = mujoco.MjSpec()
    spec.option.timestep = 0.001
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    ground = spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, 0.1])
    ground.friction[0] = item["friction"]
    body = spec.worldbody.add_body(name="item", pos=[0, 0, height + 0.001], quat=quat)
    body.add_freejoint()
    pieces = sorted(folder.glob("piece_*.obj")) if folder else []
    if not pieces:  # 견줄 것: 같은 굵기의 매끈한 원기둥
        g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[item["size"][0] / 2, item["size"][2] / 2, 0], mass=item["mass"])
        g.friction[0] = item["friction"]
    for i, piece in enumerate(pieces):
        spec.add_mesh(name=f"p{i}", file=str(piece))
        g = body.add_geom(type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"p{i}", mass=item["mass"] / len(pieces))
        g.friction[0] = item["friction"]
    if fingers:
        hand = spec.worldbody.add_body(name="hand", pos=[0, 0, max(height, 0.0135)])  # 손끝이 바닥에 닿지 않게
        hand.add_joint(name="up", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 0, 1])
        spec.add_actuator(name="up", target="up", trntype=mujoco.mjtTrn.mjTRN_JOINT).set_to_position(kp=4000, dampratio=1)
        hand.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.001, 0, 0], pos=[0, 0, 1], mass=1, contype=0, conaffinity=0)
        for side in (-1, 1):
            tip = hand.add_body(name=f"tip{side}", pos=[side * (item["size"][0] / 2 + 0.012), 0, 0])
            tip.add_joint(name=f"tip{side}", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[-side, 0, 0], damping=[20, 0, 0])
            pad = tip.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.006, 0.01, 0.0125], mass=0.05, condim=4)
            pad.friction[:2] = [item["friction"], 0.01]
            spec.add_actuator(name=f"tip{side}", target=f"tip{side}", trntype=mujoco.mjtTrn.mjTRN_JOINT)
    m = spec.compile()
    return m, mujoco.MjData(m)


def run(m, d, seconds):
    for _ in range(round(seconds / m.opt.timestep)):
        mujoco.mj_step(m, d)
    assert not d.warning.number.any()


def tilt(d):
    return np.degrees(np.arccos(np.clip(d.body("item").xmat[8], -1, 1)))


def push(folder, item):
    """긴 축을 y 로 눕혀 놓고 x 로 0.3 m/s 민다 → 1 s 동안 간 거리"""
    m, d = model(folder, item, [np.sqrt(0.5), np.sqrt(0.5), 0, 0], item["size"][1] / 2)
    run(m, d, 0.5)
    d.qvel[0] = 0.3
    run(m, d, 1)
    return abs(d.qpos[0])


def main(root: Path):
    items, count = yaml.safe_load((root / "items.yaml").read_text()), np.zeros(3, int)
    for name, item in items.items():
        x, _, z = item["size"]
        m, d = model(root / name, item, [1, 0, 0, 0], z / 2)
        run(m, d, 3)
        stands = tilt(d) < 5
        far, smooth = push(root / name, item), push(None, item)
        m, d = model(root / name, item, [1, 0, 0, 0], z / 2, fingers=True)
        d.ctrl[1:] = FORCE
        run(m, d, 0.5)
        for t in np.linspace(0, LIFT, 50):
            d.ctrl[0] = t
            run(m, d, 0.01)
        run(m, d, 1)
        up = d.qpos[2] - z / 2
        held = up > LIFT * 0.8
        count += [stands, far > smooth / 2, held]
        print(f"{name:34s} {item['split']:5s} {item['kind']:8s} stands {stands!s:5s} · pushed 0.3 m/s went {far * 100:5.1f} cm (cylinder {smooth * 100:4.1f}) · lifted {up * 100:4.1f} cm {'held' if held else 'LOST'}")
    print(f"{len(items)}: stand {count[0]}, roll {count[1]}, held {count[2]}")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
