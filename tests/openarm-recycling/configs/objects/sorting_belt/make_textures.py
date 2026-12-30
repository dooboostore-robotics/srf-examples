#!/usr/bin/env python3
"""The worn look of the sorting belt, drawn from random numbers only (no photo inside): python3 make_textures.py
--random N DIR draws N more belts, each with its own colour, dirt, light and joints: for the training pictures, not for this repository.
A belt picture covers 2.014 m by 2.014 m, 5 times the width of the belt: only the strip of the belt is drawn, the rest is plain."""
import argparse
import colorsys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
SIZE, STRIP = 2048, 410   # pixels of 2.014 m, of the 0.403 m the belt is wide (about 1 mm each)


def noise(dice, shape, across, along):
    """Random numbers that repeat at the edges, 0 to 1 in even shares; across and along: how many pixels a spot is wide and long."""
    fy, fx = np.fft.fftfreq(shape[0])[:, None], np.fft.fftfreq(shape[1])[None]
    out = np.fft.ifft2(np.fft.fft2(dice.normal(size=shape)) * np.exp(-2 * ((fx * across) ** 2 + (fy * along) ** 2))).real
    ranks = np.empty(out.size)
    ranks[np.argsort(out, axis=None)] = np.linspace(0, 1, out.size)
    return ranks.reshape(shape)


def over(picture, color, share):
    return picture + (np.asarray(color, float) - picture) * np.clip(share, 0, 1)[..., None]


def lines(dice, shape, count, long, turn):
    """Thin scratches, most of them the way the belt runs. They go on at the other end."""
    out = np.zeros(shape, np.uint8)
    for _ in range(count):
        x, y, length, angle = dice.uniform(0, shape[1]), dice.uniform(0, shape[0]), dice.exponential(long), dice.normal(0, turn)
        for up in (0, -shape[0]):
            a, b = (x, y + up), (x + length * np.sin(angle), y + up + length * np.cos(angle))
            cv2.line(out, tuple(map(int, a)), tuple(map(int, b)), int(dice.integers(60, 255)), 1, cv2.LINE_AA)
    return out / 255.0


def crumbs(dice, picture, count, colors, sizes):
    """Paper bits, label pieces, glass dust: too small to be an item."""
    for _ in range(count):
        size = dice.uniform(*sizes)
        middle = np.array([dice.uniform(0, picture.shape[1]), dice.uniform(size, picture.shape[0] - size)])
        turns = np.sort(dice.uniform(0, 2 * np.pi, dice.integers(3, 7)))
        corners = middle + size * dice.uniform(0.4, 1, (len(turns), 1)) * np.stack([np.cos(turns), np.sin(turns)], 1)
        cv2.fillPoly(picture, [np.round(corners * 8).astype(np.int32)], (np.array(colors[dice.integers(len(colors))]) * dice.uniform(0.6, 1)).tolist(), cv2.LINE_AA, 3)


def belt(seed, base, dirt, worn=1.0, joints=(300, 1370)):
    """Colour (RGB) and roughness of one belt. worn: how dirty and scratched, 1 as usual"""
    dice, shape = np.random.default_rng(seed), (SIZE, STRIP)
    side = np.abs(np.linspace(-1, 1, STRIP))[None]
    picture = np.ones(shape + (3,)) * np.asarray(base, float)
    picture *= (0.92 + 0.16 * noise(dice, shape, 30, 60))[..., None]                       # uneven, without a grain like wood
    picture *= (0.82 + 0.36 * noise(dice, shape, 1.2, 1.2))[..., None]                     # grain
    picture = over(picture, np.asarray(base) * 1.5 + 18, 0.55 * np.clip(1.5 - 2.6 * side, 0, 1) * (0.7 + 0.3 * noise(dice, shape, 60, 60)))   # a wide band in the middle, rubbed bright
    picture = over(picture, dirt, 0.6 * worn * np.clip(noise(dice, shape, 38, 60) * 1.7 - 0.8 + 0.5 * side ** 6, 0, 1) * noise(dice, shape, 2, 3))
    picture = over(picture, np.asarray(dirt) * 0.35, 0.8 * (side > 0.93) * noise(dice, shape, 4, 60))             # soil against the skirts
    picture = over(picture, np.asarray(base) * 1.6 + 45, 0.5 * lines(dice, shape, int(260 * worn), 90, 0.25))
    picture = over(picture, np.asarray(base) * 0.4, 0.7 * lines(dice, shape, 60, 60, 0.6))
    wet = np.clip((0.7 * noise(dice, shape, 40, 60) + 0.3 * noise(dice, shape, 6, 9) - 0.78 - 0.08 * (1 - worn)) * 9, 0, 1)
    picture *= (1 - 0.3 * wet)[..., None]
    for at in joints:                                                                                         # where two pieces of rubber are joined
        picture[at : at + 34] *= 0.8
        picture[[at, at + 34]] *= 0.35
        picture[at + 35 : at + 37] = picture[at + 35 : at + 37] * 1.3 + 14
    for count, sizes in ((420, (0.4, 0.9)), (240, (0.8, 1.6)), (60, (1.4, 2.6))):                                  # dust
        crumbs(dice, picture, int(count * worn), [(165, 158, 144), (140, 130, 112), (110, 88, 62)], sizes)
    crumbs(dice, picture, int(32 * worn), [(225, 222, 212), (225, 222, 212), (190, 160, 115), (60, 110, 175), (185, 50, 45), (70, 140, 80)], (2, 5))
    crumbs(dice, picture, int(10 * worn), [(215, 210, 196), (175, 148, 108)], (5, 11))
    return picture, 235 - 60 * (1 - side ** 2) * noise(dice, shape, 30, 200) - 150 * wet


def paint(seed, base):
    """Painted steel: scratches, chips down to rust, soil that ran down. 1 m by 1 m."""
    dice, shape = np.random.default_rng(seed), (1024, 1024)
    picture = np.ones(shape + (3,)) * np.asarray(base, float) * (0.85 + 0.25 * noise(dice, shape, 60, 60))[..., None]
    picture = over(picture, (95, 85, 70), 0.55 * np.clip(noise(dice, shape, 5, 50) * 2 - 1.1, 0, 1))
    picture = over(picture, np.asarray(base) * 0.5 + 95, 0.6 * lines(dice, shape, 160, 60, 1.6))
    chip = noise(dice, shape, 5, 5) * 0.55 + noise(dice, shape, 45, 45) * 0.45
    picture = over(picture, (150, 88, 48), 0.6 * np.clip((chip - 0.88) * 22, 0, 1))
    picture = over(picture, (88, 48, 28), np.clip((chip - 0.905) * 40, 0, 1) * (0.6 + 0.4 * noise(dice, shape, 2, 2)))
    return picture, 120 + 110 * np.clip((chip - 0.78) * 15, 0, 1) + 25 * noise(dice, shape, 20, 20)


def rust(seed):
    dice, shape = np.random.default_rng(seed), (512, 512)
    picture = over(np.ones(shape + (3,)) * (118, 104, 94), (112, 62, 34), 0.9 * noise(dice, shape, 14, 14))
    picture = over(picture, (52, 34, 26), 0.8 * np.clip(noise(dice, shape, 4, 4) * 2 - 1.1, 0, 1))
    return picture, 180 + 60 * noise(dice, shape, 5, 5)


def any_belt(seed):
    dice = np.random.default_rng([seed, 9])
    dull, light = dice.random() < 0.6, dice.uniform(0.09, 0.42) if dice.random() < 0.8 else dice.uniform(0.42, 0.78)
    base = 255 * np.array(colorsys.hsv_to_rgb(dice.random(), dice.uniform(0, 0.12) if dull else dice.uniform(0.12, 0.6), light))
    dirt = 255 * np.array(colorsys.hsv_to_rgb(dice.uniform(0.05, 0.14), dice.uniform(0.1, 0.45), dice.uniform(0.15, 0.6)))
    return belt(seed, base, dirt, dice.uniform(0.1, 1.7), dice.integers(0, SIZE - 40, dice.integers(0, 4)))


def save(name, picture, rough, side=None, folder=HERE):
    for end, one in (("", picture[..., ::-1]), ("_rough", np.repeat(rough[..., None], 3, 2))):
        whole = one
        if side:
            whole = np.ones((side, side, 3)) * one.mean((0, 1))
            for at in (0, one.shape[1]):   # the upper side, then the one that runs back
                whole[:, at:at + one.shape[1]] = one
        if not cv2.imwrite(str(folder / f"{name}{end}.jpg"), np.clip(whole, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 88]):
            raise OSError(f"cannot write {name}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--random", nargs=2, metavar=("N", "DIR"))
    args = parser.parse_args()
    if args.random:
        folder = Path(args.random[1])
        folder.mkdir(parents=True, exist_ok=True)
        for k in range(int(args.random[0])):
            save(f"belt_{k:03d}", *any_belt(1000 + k), SIZE, folder)
        return
    save("belt_brown", *belt(1, (45, 44, 43), (84, 76, 64)), SIZE)
    save("belt_black", *belt(2, (38, 38, 40), (98, 88, 74)), SIZE)
    save("belt_grey", *belt(3, (104, 106, 106), (82, 70, 54)), SIZE)
    save("belt_green", *belt(4, (40, 92, 66), (96, 88, 62)), SIZE)
    save("belt_white", *belt(5, (182, 182, 174), (120, 104, 80)), SIZE)
    save("paint_blue", *paint(6, (30, 62, 116)))
    save("paint_yellow", *paint(7, (188, 150, 44)))
    save("rust", *rust(8))


if __name__ == "__main__":
    main()
