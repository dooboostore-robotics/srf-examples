English · [한국어](README_KO.md)

# Simulator texture photos

## Goal

Make items, floor, walls and boxes seen by the simulator camera (wrist RealSense) look like the real photos.
That way, training data built from simulator images (detector · VLM · VLA) also works on real camera images.
So every visible surface is textured with an image cropped from a photo we took ourselves.

## How they are loaded

- The items, the maze wall and the carpet are srf-simulator built-in objects and textures (`coca_cola_can.yaml`,
  `PokemonSodaBottle`, `EmongCarton`, `AcrylicWall`, `carpet_floor` — `libs/srf-simulator/data/textures/`, see its
  `LICENSE.md`). `make_textures.py` writes those textures there, downscaled. Only the source photos stay here.
- Every simulator texture now lives in srf-simulator; this folder keeps only the source photos.
- If a file is missing, a pink 8×8 image is used. The simulator still runs, but the surface shows pink so it is noticed right away.
- The photos are committed to the repo.

## Folders and where they are used

| Folder | Output | Used for | Source |
|---|---|---|---|
| `coca-cola-250ml` | srf-simulator `coca_cola_250ml_wrap.jpg` (full wrap), `_lid.jpg`, `_bottom.jpg` | `coca_cola_can.yaml` — cans in `simulator/world/items.cpp` | `orig_front.jpg` `orig_back.jpg` `orig_top.jpg` `orig_bottom.jpg` |
| `pokemon-monsterball-soda-220ml` | srf-simulator `pokemon_soda_220ml_wrap.png`, `pokemon_soda_220ml_bare_wrap.png` | `PokemonSodaBottle` — PET bottles in `items.cpp` | `orig_front.jpg` `orig_back.jpg` `orig_bare.jpg` |
| `namyang-chocoemong-190ml` | srf-simulator `choco_emong_190ml_front.jpg`, `_side.jpg`, `_top.jpg` | `EmongCarton` (choco) — cartons in `items.cpp` | `orig_front.jpg` `orig_side.jpg` `orig_top.jpg` |
| `namyang-malchaemong-190ml` | srf-simulator `matcha_emong_190ml_front.jpg`, `_side.jpg`, `_top.jpg` | `EmongCarton` (matcha) | `orig_front.jpg` `orig_side.jpg` (the top is the choco one with its hue changed) |
| `milk-carton-bottom` | srf-simulator `emong_190ml_bottom.jpg` | `EmongCarton` — bottom of both cartons (only the brightness of the photo is used) | `orig.jpg` |
| `carpet-floor` | srf-simulator `carpet_floor.jpg` | Carpet floor (repeats every 0.6 m, darkened to match the real one) — srf-simulator `RecyclingFacilityWorld`, multi-control-ws arena | `orig.jpg` |
| `acrylic-wall` | srf-simulator `acrylic_wall.jpg` | `AcrylicWall` — maze wall panels of `RecyclingFacilityWorld`, multi-control-ws arena walls | `orig.jpg` (`orig_with_floor.jpg` is reference only) |
| `cardboard-obstacle` | srf-simulator `cardboard_big.jpg` `cardboard_side.jpg` `cardboard_plain.jpg` | `CardboardBox` — box obstacles in `simulator/world/recycling_world.cpp` | `orig_big.jpg` `orig_side.jpg` |
| (moved) | srf-simulator `apriltag_36h11_30.png` … `_32.png` | AprilTags on the inner back wall of `RecyclingBin` (5.7 cm per side) | tag36h11 images used as-is |
| `bin` | None | Reference photos of the real bin (`RecyclingBin` is modelled from it, plain white) | `orig.jpg` `orig_tag.jpg` |

AprilTag IDs: 30 = can, 31 = PET, 32 = paper bin (`RecyclingFacilityLayout::tags` of srf-simulator, `srf_simulator/worlds/recycling_facility_world.hpp`).

## Building the textures

```
tools/.venv/bin/python simulator/assets/make_textures.py
```

`simulator/assets/make_textures.py` crops the source photos (`orig*.jpg`) into the files in the table above.

- Crop regions are written as fractions of the photo size `(x0, y0, x1, y1)`. When photos are retaken, only those fractions change.
- Cans · PET bottles: a front photo of a round (pentagonal) body looks compressed at the edges. So the horizontal axis is unrolled by angle (asin) and the front and back photos are joined into one full wrap.
- PET bottles: the bottle body must be transparent so the label and drink behind show through. So bright, colorless areas (where the white paper behind shows through) get partial alpha, and the colored, printed label stays opaque (`clear_alpha`).
- Milk cartons: there is no back photo, so the back face reuses the front photo and the left face reuses the side photo.
- This script does not generate the AprilTag images.

## Adding a new item or surface

1. Put photos in `photos/<new folder>/orig*.jpg`.
2. In `main()` of `make_textures.py`, add a line that crops the photo and ends in `save_lib(…, "<name>", (width, height))`. It writes `<name>.jpg` (`.png` when the image is transparent) to `libs/srf-simulator/data/textures/`. Add the file to the `LICENSE.md` there.
3. Put it on an object of srf-simulator (`src/objects/<object>/` and `include/srf_simulator/objects/<object>/`; CMake finds new folders by itself): `box(…).with({"<name>", 0.12, 0.05})` = texture, metres that one image covers, gloss. Write a `.png` with its extension: `"<name>.png"`. Existing examples: `cardboard_box.cpp`, and `coca_cola_can.cpp` for a wrap.
4. Use the object here: an item in `simulator/world/items.cpp` (`take_parts(item, <object>)`), an obstacle in `simulator/world/recycling_world.cpp`.
