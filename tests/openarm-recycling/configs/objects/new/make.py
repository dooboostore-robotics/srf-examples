#!/usr/bin/env python3
"""test_new 와 val 의 물건: 학습에 없는 모양과 그림, 둘은 서로도 다르다. 이 폴더의 meshes/ · prints/ · *.yaml 을 만든다 (상표 없음, 손으로 고치지 않는다).
  make.py      (numpy · opencv)"""
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
AROUND = 32


def lathe(profile, square=2.0):
    """(반지름, 높이) 의 줄을 돌린 겉면 → 점 (n, 3) · 그림 자리 (n, 2) · 삼각형. square: 2 = 둥근 몸, 클수록 네모"""
    r, z = np.array(profile, float).T
    a = np.linspace(0, 2 * np.pi, AROUND + 1)
    c, s = np.cos(a), np.sin(a)
    k = (np.abs(c) ** square + np.abs(s) ** square) ** (-1 / square)
    points = np.stack([np.outer(r, c * k), np.outer(r, s * k), np.repeat(z[:, None], AROUND + 1, 1)], -1).reshape(-1, 3)
    uv = np.stack(np.broadcast_arrays(a / (2 * np.pi), ((z - z[0]) / max(np.ptp(z), 1e-9))[:, None]), -1).reshape(-1, 2)
    faces = [t for i in range(len(r) - 1) for j in range(AROUND) for p in [i * (AROUND + 1) + j] for t in ((p, p + 1, p + AROUND + 2), (p, p + AROUND + 2, p + AROUND + 1))]
    return points, uv, np.array(faces)


def box(x, y, z):
    """네모 팩: 옆면 넷은 그림을 한 바퀴, 위아래는 그림의 한쪽"""
    points, uv, faces = [], [], []
    for a, half, wide in ((0, x, y), (1, y, x), (2, x, y), (3, y, x)):
        c, s = np.cos(a * np.pi / 2), np.sin(a * np.pi / 2)
        for i in np.linspace(0, 1, 7):
            for t in np.linspace(-1, 1, 5):
                p = [half / 2, t * wide / 2]
                points.append([c * p[0] - s * p[1], s * p[0] + c * p[1], i * z])
                uv.append([(a + (t + 1) / 2) / 4, i])
        base = a * 35
        faces += [f for i in range(6) for j in range(4) for p in [base + i * 5 + j] for f in ((p, p + 1, p + 6), (p, p + 6, p + 5))]
    for at, turn in ((0.0, -1), (z, 1)):
        base = len(points)
        points += [[-x / 2, -y / 2, at], [x / 2, -y / 2, at], [x / 2, y / 2, at], [-x / 2, y / 2, at]]
        uv += [[0, 0], [0.2, 0], [0.2, 0.2], [0, 0.2]]
        faces += [(base, base + 1, base + 2)[::turn], (base, base + 2, base + 3)[::turn]]
    return np.array(points), np.array(uv), np.array(faces)


def lump(x, y, z, seed, depth=0.35, folds=(4, 11)):
    """구겨 뭉친 것: 접힌 금을 겹쳐 흔든 공. 삼각형마다 제 점을 가져 금이 날카롭다"""
    rng, t = np.random.default_rng(seed), np.linspace(-np.pi / 2, np.pi / 2, 19)
    points, uv, faces = lathe(np.stack([np.cos(t), np.sin(t)], -1))
    high = np.zeros(len(points))
    for _ in range(8):
        way = rng.normal(size=3)
        high += np.arcsin(np.sin(points @ (way / np.linalg.norm(way) * rng.uniform(*folds)) + rng.uniform(0, 6))) / np.pi
    points = points * (1 + depth * high / 2)[:, None] * [x, y, z]
    points[:, 2] = np.maximum(points[:, 2], -0.7 * z) + 0.7 * z
    return points[faces.ravel()], uv[faces.ravel()], np.arange(faces.size).reshape(-1, 3)


def sheet(x, y, puff, wrinkle, seed, folds=(3, 9)):
    """얇은 것: 앞뒤 두 겹, 가운데가 puff 만큼 부풀고 wrinkle 만큼 구겨졌다"""
    rng, n = np.random.default_rng(seed), 25
    u, v = (a.ravel() for a in np.meshgrid(np.linspace(-1, 1, n), np.linspace(-1, 1, n), indexing="ij"))
    high = sum(np.arcsin(np.sin(rng.uniform(*folds) * (np.cos(a) * u + np.sin(a) * v) + rng.uniform(0, 6))) / np.pi for a in rng.uniform(0, np.pi, 7)) * wrinkle
    thick = 0.0006 + puff / 2 * np.sqrt(np.maximum((1 - u ** 4) * (1 - v ** 4), 0))
    cell = np.array([t for i in range(n - 1) for j in range(n - 1) for p in [i * n + j] for t in ((p, p + n, p + n + 1), (p, p + n + 1, p + 1))])
    points = np.concatenate([np.stack([u * x / 2, v * y / 2, high + side * thick], -1) for side in (1, -1)])
    return points - [0, 0, points[:, 2].min()], np.tile(np.stack([(u + 1) / 2, (v + 1) / 2], -1), (2, 1)), np.concatenate([cell, cell[:, ::-1] + n * n])


def moved(part, x, y, z):
    return part[0] + [x, y, z], part[1], part[2]


def cup(low, high, h, wall=0.001, rim=0.003):
    return {"skin": lathe([(0, 0), (low, 0), *[(low + (high - low) * t, h * t) for t in np.linspace(0, 1, 9)], (high + rim, h), (high + rim, h + 0.0015)]),
            "inside": lathe([(high + rim, h + 0.0015), (high - wall, h + 0.001), *[(high - wall + (low - high) * t, h * (1 - t) + 0.002 * t) for t in np.linspace(0, 1, 9)], (0, 0.002)])}


def gable(x, y, z):
    points, uv, faces = box(x, y, z)
    return points * np.stack([np.ones(len(points)), 1 - 0.95 * np.clip((points[:, 2] / z - 0.75) / 0.17, 0, 1), np.ones(len(points))], -1), uv, faces


def joined(*parts):
    at = np.cumsum([0] + [len(p[0]) for p in parts])
    return np.concatenate([p[0] for p in parts]), np.concatenate([p[1] for p in parts]), np.concatenate([p[2] + n for p, n in zip(parts, at)])


def crush(points, height, seed):
    """밟힌 모양: 허리가 눌리고, 휘고, 겉이 구겨진다. 물건의 모든 부품에 같은 식을 써서 서로 맞는다"""
    rng = np.random.default_rng(seed)
    x, y, z = points.T.copy()
    t = z / height
    waist, deep, bend = rng.uniform(0.35, 0.65), rng.uniform(0.35, 0.6), rng.uniform(-0.12, 0.12)
    pressed = deep * np.exp(-((t - waist) / 0.28) ** 2)
    wrinkle = sum(rng.uniform(0.02, 0.05) * np.sin(rng.integers(2, 6) * np.arctan2(y, x) + rng.uniform(8, 20) * t + rng.uniform(0, 6)) for _ in range(3))
    x, y = x * (1 - pressed) * (1 + wrinkle), y * (1 + 0.3 * pressed) * (1 + wrinkle)
    return np.stack([x + bend * height * (2 * t - 1) ** 2, y, z * rng.uniform(0.75, 0.95)], -1)


def save(name, mesh):
    points, uv, faces = mesh
    normals = np.zeros_like(points)
    flat = np.cross(points[faces[:, 1]] - points[faces[:, 0]], points[faces[:, 2]] - points[faces[:, 0]])
    for k in range(3):
        np.add.at(normals, faces[:, k], flat)
    if not any(flat in name for flat in ("box", "milk", "lump")):
        _, same = np.unique(points.round(6), axis=0, return_inverse=True)  # 돌린 겉면의 이음매: 같은 자리의 법선을 더한다
        whole = np.zeros((same.max() + 1, 3))
        np.add.at(whole, same.ravel(), normals)
        normals = whole[same.ravel()]
    normals /= np.maximum(np.linalg.norm(normals, axis=1, keepdims=True), 1e-12)
    lines = [f"v {a:.5f} {b:.5f} {c:.5f}" for a, b, c in points] + [f"vt {a:.4f} {b:.4f}" for a, b in uv] + [f"vn {a:.3f} {b:.3f} {c:.3f}" for a, b, c in normals]
    lines += ["f " + " ".join(f"{i}/{i}/{i}" for i in face + 1) for face in faces]
    (HERE / "meshes" / f"{name}.obj").write_text("\n".join(lines) + "\n", encoding="utf-8")


def rings(r, z0, z1, n=12):
    return [(r, z) for z in np.linspace(z0, z1, n)]


def can(r, h):
    neck = r * 0.82
    return {"body": lathe(rings(r, 0.006, h - 0.014)),
            "top": lathe([(r, h - 0.014), (neck, h - 0.003), (neck, h), (neck - 0.002, h), (neck - 0.003, h - 0.004), (0, h - 0.004)]),
            "tab": lathe([(0.009, h - 0.003), (0.009, h - 0.001), (0.004, h - 0.001), (0.004, h - 0.003)]),
            "bottom": lathe([(0, 0.006), (r * 0.6, 0.003), (r * 0.72, 0), (r * 0.8, 0), (r, 0.006)])}


def bottle(r, h, neck, label, square=2.0, shoulder=0.72):
    """h 는 뚜껑까지. label: 라벨의 (아래, 위) 를 h 의 몫으로"""
    low, high = label[0] * h, label[1] * h
    top = [(r * np.cos(t) ** 0.7 + neck * (1 - np.cos(t) ** 0.7), shoulder * h + t / (np.pi / 2) * (0.9 - shoulder) * h) for t in np.linspace(0, np.pi / 2 - 1e-6, 8)]
    return {"mesh_1": joined(lathe([(0, 0.004), (r * 0.7, 0), (r * 0.93, 0.002), *rings(r, 0.008, low, 5)], square), lathe([*rings(r, high, shoulder * h, 3), *top[1:], (neck, 0.93 * h)], square)),
            "mesh_2": lathe(rings(r + 0.0003, low, high), square),
            "mesh_4": lathe([(neck + 0.002, 0.91 * h), (neck + 0.002, h - 0.001), (neck, h), (0, h)])}


def opaque(parts):
    return {"mesh_9": parts["mesh_1"], "mesh_2": parts["mesh_2"], "mesh_4": parts["mesh_4"]}  # mesh_1 이면 생성기가 맑은 페트로 칠한다


def print_look(name):
    return f"color: [1, 1, 1], texture: ./prints/{name}.png, gloss: 1, roughness: 0.35"


ALU = "color: [0.6, 0.61, 0.63], texture: package://srf_simulator/textures/brushed_metal.jpg, texture_size: 0.05, gloss: 0.75, metallic: 1, roughness: 0.2"
CLEAR = "color: [0.75, 0.85, 0.9], texture: package://srf_simulator/textures/plastic_1.jpg, texture_size: 0.05, gloss: 1.3, opacity: 0.26, roughness: 0.05"
CAP = "color: [0.1, 0.3, 0.6], gloss: 0.5"
GREEN = "color: [0.12, 0.45, 0.22], gloss: 1.6, opacity: 0.85, roughness: 0.05"
BROWN = "color: [0.32, 0.15, 0.05], gloss: 1.6, opacity: 0.88, roughness: 0.05"
PALE = "color: [0.78, 0.86, 0.84], gloss: 1.8, opacity: 0.45, roughness: 0.04"
FOAM = "color: [0.85, 0.85, 0.85], texture: package://srf_simulator/textures/plaster_ceiling.jpg, texture_size: 0.06, gloss: 0.05, roughness: 0.9"
SOLID = "color: [0.75, 0.75, 0.73], gloss: 1.3, roughness: 0.1"  # 매끈한 플라스틱
BOARD = "color: [0.6, 0.58, 0.54], gloss: 0, roughness: 0.9"
FILM = "color: [0.85, 0.87, 0.9], gloss: 1.6, opacity: 0.35, roughness: 0.08"
CAN_LOOK = {"top": ALU, "tab": ALU, "bottom": ALU}
ITEMS = {  # 이름: (부품의 메시, 부품의 겉, 몸의 반 (x, y), 높이)
    "can_500ml": (can(0.033, 0.168), CAN_LOOK | {"body": print_look("waves")}, (0.033, 0.033), 0.168),
    "can_355ml": (can(0.033, 0.122), CAN_LOOK | {"body": print_look("dots")}, (0.033, 0.033), 0.122),
    "can_slim": (can(0.029, 0.157), CAN_LOOK | {"body": print_look("letters")}, (0.029, 0.029), 0.157),
    "bottle_square": (bottle(0.031, 0.2, 0.0125, (0.2, 0.55), square=6.0), {"mesh_1": CLEAR, "mesh_2": print_look("leaf"), "mesh_4": CAP}, (0.031, 0.031), 0.2),
    "bottle_wide": (bottle(0.037, 0.165, 0.021, (0.25, 0.62), shoulder=0.75), {"mesh_1": CLEAR, "mesh_2": print_look("checks"), "mesh_4": CAP}, (0.037, 0.037), 0.165),
    "bottle_small": (bottle(0.025, 0.115, 0.013, (0.15, 0.5), shoulder=0.6), {"mesh_1": CLEAR, "mesh_2": print_look("sun"), "mesh_4": CAP}, (0.025, 0.025), 0.115),
    "brick_box": ({"skin": box(0.06, 0.04, 0.12), "spout": lathe([(0.01, 0.12), (0.01, 0.131), (0, 0.131)])}, {"skin": print_look("leaf"), "spout": SOLID}, (0.03, 0.02), 0.12),
    "tray": ({"skin": lathe([(0, 0), (0.045, 0), (0.06, 0.03), (0.066, 0.03), (0.066, 0.032), (0.058, 0.032), (0.043, 0.003), (0, 0.003)], square=5.0)}, {"skin": SOLID}, (0.062, 0.062), 0.032),
    "paper_tube": ({"skin": lathe([*rings(0.021, 0, 0.1), *rings(0.019, 0.1, 0), (0.021, 0)])}, {"skin": "color: [0.62, 0.48, 0.34], gloss: 0.05"}, (0.021, 0.021), 0.1),
    # val: 에폭을 고르는 묶음. 씨는 차례에서 나오니 새 물건은 끝에 붙인다
    "can_335ml": (can(0.0265, 0.146), CAN_LOOK | {"body": print_look("rings")}, (0.0265, 0.0265), 0.146),
    "can_250ml": (can(0.0265, 0.095), CAN_LOOK | {"body": print_look("tiles")}, (0.0265, 0.0265), 0.095),
    "bottle_tall": (bottle(0.0335, 0.245, 0.0135, (0.35, 0.6), shoulder=0.64), {"mesh_1": CLEAR, "mesh_2": print_look("rings"), "mesh_4": CAP}, (0.0335, 0.0335), 0.245),
    "bottle_box": (bottle(0.04, 0.18, 0.017, (0.15, 0.45), square=3.5, shoulder=0.68), {"mesh_1": CLEAR, "mesh_2": print_look("mountain"), "mesh_4": CAP}, (0.04, 0.04), 0.18),
    "brick_cube": ({"skin": box(0.07, 0.07, 0.085), "straw": moved(lathe([(0.0025, 0), (0.0025, 0.05), (0, 0.05)]), 0.02, 0, 0.085)}, {"skin": print_look("tiles"), "straw": SOLID}, (0.035, 0.035), 0.085),
    "tub": ({"skin": lathe([(0, 0), (0.042, 0), (0.05, 0.055), (0.053, 0.055), (0.053, 0.057), (0.048, 0.057), (0.04, 0.002), (0, 0.002)])}, {"skin": SOLID}, (0.053, 0.053), 0.057),
    # test_new
    "tin_tuna": ({"body": lathe(rings(0.043, 0, 0.036)), "inside": lathe([(0.043, 0.036), (0.044, 0.037), (0.0415, 0.037), (0.0415, 0.002), (0, 0.002)]), "bottom": lathe([(0, 0), (0.043, 0)])}, {"body": print_look("waves"), "inside": ALU, "bottom": ALU}, (0.044, 0.044), 0.037),
    "pipe_short": ({"body_tube": lathe([*rings(0.0135, 0, 0.115), *rings(0.0115, 0.115, 0), (0.0135, 0)])}, {"body_tube": ALU}, (0.0135, 0.0135), 0.115),
    "lump_foil": ({"foil": lump(0.036, 0.028, 0.026, 21)}, {"foil": "color: [0.9, 0.9, 0.92], gloss: 0.8, metallic: 1, roughness: 0.18"}, (0.036, 0.028), 0.044),
    "box_tea": ({"skin": box(0.12, 0.065, 0.08), "hollow": moved(box(0.114, 0.059, 0.0004), 0, 0, 0.08), "flap_1": moved(box(0.118, 0.0008, 0.05), 0, -0.032, 0.08), "flap_2": moved(box(0.0008, 0.06, 0.03), 0.059, 0, 0.08)}, {"skin": print_look("letters"), "hollow": "color: [0.15, 0.14, 0.13]", "flap_1": BOARD, "flap_2": BOARD}, (0.06, 0.0325), 0.08),
    "lump_paper": ({"wad": lump(0.042, 0.036, 0.03, 22)}, {"wad": "color: [0.74, 0.73, 0.69], gloss: 0.05, roughness: 0.9"}, (0.042, 0.036), 0.051),
    "letter": ({"page": sheet(0.15, 0.21, 0.0, 0.008, 23)}, {"page": "color: [0.9, 0.9, 0.86], texture: ./prints/lines.png, gloss: 0.05, roughness: 0.85"}, (0.075, 0.105), 0.016),
    "milk_small": ({"skin": gable(0.057, 0.057, 0.115)}, {"skin": print_look("dots")}, (0.0285, 0.0285), 0.115),
    "cup_small": (cup(0.024, 0.034, 0.068), {"skin": print_look("sun"), "inside": "color: [0.86, 0.86, 0.84], gloss: 0.3"}, (0.0355, 0.0355), 0.07),
    "cup_clear": (dict(zip(("skin_clear", "inside"), cup(0.029, 0.044, 0.112).values())), {"skin_clear": CLEAR, "inside": CLEAR}, (0.0455, 0.0455), 0.114),
    "jug": (opaque(bottle(0.047, 0.225, 0.017, (0.18, 0.55), square=3.2, shoulder=0.66)), {"mesh_9": "color: [0.75, 0.8, 0.2], gloss: 0.6, roughness: 0.3", "mesh_2": print_look("waves"), "mesh_4": CAP}, (0.047, 0.047), 0.225),
    "lump_bag": ({"bag": lump(0.085, 0.066, 0.045, 24, 0.4)}, {"bag": "color: [0.72, 0.72, 0.73], gloss: 1.5, opacity: 0.85, roughness: 0.12"}, (0.085, 0.066), 0.076),
    "pouch": ({"skin": sheet(0.125, 0.17, 0.03, 0.003, 25)}, {"skin": print_look("checks")}, (0.0625, 0.085), 0.035),
    "film_sheet": ({"film": sheet(0.17, 0.2, 0.004, 0.016, 26)}, {"film": FILM}, (0.085, 0.1), 0.03),
    "glass_soju": (opaque(bottle(0.0325, 0.213, 0.0135, (0.2, 0.45), shoulder=0.6)), {"mesh_9": GREEN, "mesh_2": print_look("dots"), "mesh_4": ALU}, (0.0325, 0.0325), 0.213),
    "glass_beer": (opaque(bottle(0.0305, 0.235, 0.0125, (0.22, 0.48), shoulder=0.58)), {"mesh_9": BROWN, "mesh_2": print_look("leaf"), "mesh_4": ALU}, (0.0305, 0.0305), 0.235),
    "glass_jar": (opaque(bottle(0.036, 0.095, 0.031, (0.25, 0.62), shoulder=0.76)), {"mesh_9": PALE, "mesh_2": print_look("sun"), "mesh_4": "color: [0.75, 0.6, 0.25], gloss: 0.8, metallic: 0.8"}, (0.036, 0.036), 0.095),
    "foam_plate": ({"foam": lathe([(0, 0), (0.062, 0), (0.084, 0.02), (0.09, 0.02), (0.09, 0.023), (0.082, 0.023), (0.06, 0.004), (0, 0.004)])}, {"foam": FOAM}, (0.09, 0.09), 0.023),
    "foam_box": ({"foam": box(0.13, 0.07, 0.045)}, {"foam": FOAM}, (0.065, 0.035), 0.045),
    "foam_bowl": (dict(zip(("foam_skin", "inside"), cup(0.038, 0.056, 0.075, 0.003, 0.004).values())), {"foam_skin": FOAM, "inside": FOAM}, (0.06, 0.06), 0.077),
    "mitt": ({"rubber": joined(lump(0.05, 0.085, 0.018, 27, 0.1), *[(p * [0.011, 0.04, 0.011] + [x, y, 0.01], u, f) for x, y in ((-0.034, 0.095), (-0.012, 0.11), (0.012, 0.11), (0.034, 0.095)) for p, u, f in [lathe(np.stack([np.cos(np.linspace(-1.57, 1.57, 9)), np.sin(np.linspace(-1.57, 1.57, 9))], -1))] for p in [p[:, [0, 2, 1]]]])}, {"rubber": "color: [0.85, 0.45, 0.5], gloss: 0.5, roughness: 0.45"}, (0.05, 0.12), 0.03),
    "cloth": ({"cloth": sheet(0.16, 0.19, 0.006, 0.02, 28, (2, 5))}, {"cloth": "color: [0.45, 0.6, 0.75], texture: package://srf_simulator/textures/fabric_3.jpg, texture_size: 0.35, gloss: 0, roughness: 0.95"}, (0.08, 0.095), 0.035),
    "cell": ({"skin_cell": lathe(rings(0.013, 0, 0.048)), "ends": lathe([(0.013, 0.048), (0.005, 0.048), (0.005, 0.05), (0, 0.05)]), "foot": lathe([(0, 0), (0.013, 0)])}, {"skin_cell": print_look("letters"), "ends": ALU, "foot": ALU}, (0.013, 0.013), 0.05),
    # val
    "tin_tall": ({"body": lathe(rings(0.037, 0, 0.108)), "inside": lathe([(0.037, 0.108), (0.038, 0.109), (0.0355, 0.109), (0.0355, 0.002), (0, 0.002)]), "bottom": lathe([(0, 0), (0.037, 0)])}, {"body": print_look("mountain"), "inside": ALU, "bottom": ALU}, (0.038, 0.038), 0.109),
    "box_flat": ({"skin": box(0.16, 0.1, 0.03)}, {"skin": print_look("rings")}, (0.08, 0.05), 0.03),
    "lump_note": ({"wad": lump(0.034, 0.03, 0.028, 31)}, {"wad": "color: [0.8, 0.72, 0.6], gloss: 0.05, roughness: 0.9"}, (0.034, 0.03), 0.048),
    "cup_tall": (cup(0.029, 0.043, 0.13), {"skin": print_look("tiles"), "inside": "color: [0.86, 0.86, 0.84], gloss: 0.3"}, (0.0445, 0.0445), 0.132),
    "lump_black": ({"bag": lump(0.075, 0.07, 0.04, 32, 0.4)}, {"bag": "color: [0.06, 0.06, 0.07], gloss: 1.5, roughness: 0.12"}, (0.075, 0.07), 0.068),
    "pouch_long": ({"skin": sheet(0.09, 0.19, 0.022, 0.003, 33)}, {"skin": print_look("rings")}, (0.045, 0.095), 0.027),
    "glass_drink": (opaque(bottle(0.0255, 0.14, 0.0125, (0.15, 0.55), shoulder=0.68)), {"mesh_9": BROWN, "mesh_2": print_look("tiles"), "mesh_4": ALU}, (0.0255, 0.0255), 0.14),
    "glass_wide": (opaque(bottle(0.041, 0.12, 0.036, (0.2, 0.55), square=3.0, shoulder=0.8)), {"mesh_9": PALE, "mesh_2": print_look("mountain"), "mesh_4": "color: [0.7, 0.12, 0.12], gloss: 0.8, metallic: 0.5"}, (0.041, 0.041), 0.12),
    "foam_dish": ({"foam": lathe([(0, 0), (0.05, 0), (0.066, 0.022), (0.072, 0.022), (0.072, 0.025), (0.064, 0.025), (0.048, 0.004), (0, 0.004)], square=5.0)}, {"foam": FOAM}, (0.066, 0.066), 0.025),
    "foam_slab_box": ({"foam": box(0.1, 0.09, 0.028)}, {"foam": FOAM}, (0.05, 0.045), 0.028),
    "cloth_dark": ({"cloth": sheet(0.2, 0.14, 0.006, 0.02, 34, (2, 5))}, {"cloth": "color: [0.35, 0.3, 0.28], texture: package://srf_simulator/textures/woven.jpg, texture_size: 0.35, gloss: 0, roughness: 0.95"}, (0.1, 0.07), 0.035),
    "stick": ({"wood": lathe([(0, 0), *rings(0.0035, 0, 0.19), (0, 0.19)])}, {"wood": "color: [0.75, 0.6, 0.4], gloss: 0.1, roughness: 0.8"}, (0.0035, 0.0035), 0.19),
}
ROLLS = ("can_", "bottle_", "paper_tube", "pipe_short", "cell", "stick", "glass_soju", "glass_beer", "glass_jar", "glass_drink")  # 나머지는 상자로 부딪힌다
WHOLE = ("pipe", "lump", "letter", "pouch", "film", "glass", "foam", "mitt", "cloth", "cell", "stick", "jug")               # 찌그러진 것을 따로 만들지 않는다
MASS = {"pipe": 0.09, "tin": 0.05, "box": 0.03, "jug": 0.07, "glass_drink": 0.12, "glass": 0.3, "mitt": 0.03, "cloth": 0.04, "cell": 0.05, "foam": 0.006, "lump": 0.008, "pouch": 0.01}   # kg. 없으면 0.015


def items():
    for seed, (name, (meshes, looks, (x, y), height)) in enumerate(ITEMS.items()):
        for crushed in (False, True)[:1 if name.startswith(WHOLE) else 2]:
            file, top, made = name + "_crushed" * crushed, height, meshes
            solid = f"shape: cylinder, radius: {x}, height: {top}"
            if crushed:
                made = {part: (crush(points, height, seed), uv, faces) for part, (points, uv, faces) in meshes.items()}
                every = np.concatenate([points for points, *_ in made.values()])
                low, x, y, top = every.min(0), np.ptp(every[:, 0]) / 2, np.ptp(every[:, 1]) / 2, np.ptp(every[:, 2])
                made = {part: (points - [low[0] + x, low[1] + y, low[2]], uv, faces) for part, (points, uv, faces) in made.items()}
            if crushed or not name.startswith(ROLLS):
                solid = f"shape: box, size: [{2 * x:.4f}, {2 * y:.4f}, {top:.4f}]"
            lines = ["# make.py 가 만든다", "body_type: dynamic", f"mass: {next((kg for start, kg in MASS.items() if name.startswith(start)), 0.015)}", "parts:"]
            for part, mesh in made.items():
                save(f"{file}_{part}", mesh)
                lines.append(f"  {part}: {{shape: mesh, mesh: ./meshes/{file}_{part}.obj, {looks[part]}}}")
            lines.append(f"  solid: {{{solid}, visible: false}}")
            (HERE / f"{file}.yaml").write_text("\n".join(lines) + "\n", encoding="utf-8")


def prints():
    h, w = 256, 512
    y, x = np.mgrid[0:h, 0:w]

    def two(mask, a, b):
        return np.where(mask[..., None], np.array(b, np.uint8), np.array(a, np.uint8))

    def words(image, text, color):  # 앞뒤로 두 번
        for left in (20, 276):
            cv2.putText(image, text, (left, 145), cv2.FONT_HERSHEY_DUPLEX, 1.6, color, 4, cv2.LINE_AA)
        return image

    pictures = {"waves": words(two(np.sin(x * 2 * np.pi / 128 + y / 18) > 0.2, (120, 40, 20), (190, 120, 60)), "COLD", (255, 255, 255)),
                "dots": words(two((x % 64 - 32) ** 2 + (y % 64 - 32) ** 2 < 260, (60, 200, 250), (40, 90, 230)), "FIZZ", (40, 20, 20)),
                "letters": words(np.full((h, w, 3), (45, 45, 45), np.uint8), "TONIC", (120, 230, 160)),
                "leaf": words(two(((x + y) % 128 < 40) & (y > 170), (235, 245, 240), (70, 150, 60)), "GREEN", (50, 110, 40)),
                "checks": two((x // 64 + y // 64) % 2 == 0, (240, 235, 250), (150, 60, 200)),
                "sun": words(two((x % 256 - 128) ** 2 + (y - 60) ** 2 < 2200, (60, 140, 250), (150, 240, 255)), "SUNNY", (30, 40, 120)),
                "rings": words(two(np.abs(y % 64 - 32) < 7, (90, 60, 200), (235, 235, 235)), "MELO", (255, 255, 255)),
                "tiles": two(((x % 64 < 5) | (y % 64 < 5)), (170, 190, 60), (250, 250, 250)),
                "mountain": words(two(y > 130 + np.abs(x % 256 - 128) * 0.7, (250, 225, 190), (130, 90, 40)), "PEAK", (40, 60, 200))}
    rng = np.random.default_rng(5)
    pictures["lines"] = np.full((h, w, 3), 245, np.uint8)
    for line in range(24, h - 12, 9):
        pictures["lines"][line:line + 3, 24:int(w - 24 - rng.choice([0, 0, 0, 150]))] = 70
    for name, picture in pictures.items():
        cv2.imwrite(str(HERE / "prints" / f"{name}.png"), picture)


if __name__ == "__main__":
    for folder in ("meshes", "prints"):
        (HERE / folder).mkdir(exist_ok=True)
    items()
    prints()
