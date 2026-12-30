English · [한국어](README_KO.md)

# data-make — synthetic data for the object detector

Makes images and their ground truth with the simulator's wrist camera (D435, 640 x 360). Training is in [../ml/object-detect](../ml/object-detect).

```bash
R=<srf-examples folder>
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_FULLY_DISCONNECTED=ON -Dmujoco_DIR=<cmake folder of MuJoCo>
cmake --build build --target data_make -j4
python make.py config/data.yaml                             # all of it. If it stopped, call it again and it goes on from there
python make.py config/data.yaml --out /tmp/d --count 24     # 24 images each only (to see samples)
python make.py config/data_v2.yaml                          # v2 → out/v2
```

What comes out: `out/v1/{train,val,test}/{images/*.jpg, labels.jsonl}` and `sample.jpg` with the ground truth drawn in. It is not put in git.

| File | What it does |
|---|---|
| `config/data.yaml` | All numbers are here (image counts · seeds · backgrounds · clutter · lens · compression) |
| `config/data_v2.yaml` | The v1 values plus mission viewpoints · scenes holding an object · light dents · ground truth of cut-off bins |
| `dataset.cpp` | Decides scene · viewpoint · ground truth and draws a PNG (moved from recycling-ws). When the v2 shares are 0, the images are the same as v1 down to the byte |
| `shake.cpp` · `shaken/` | Adds floor · wall materials and clutter to that scene (bins · tape · pillars stay), and puts an object in the hand |
| `make.py` | Calls the generator for each piece. Splitting the work, blur · noise · JPEG and joining the sets are in `srf_gym.synthetic` |

- **train · val · test have different seed ranges.** If they overlap, it stops before making anything.
- **JPEG quality 50~95.** This includes the default of the real camera node (70) and keeps the detector from learning compression marks as objects.
- For clear PET the outline (`polygon`) is sometimes torn inwards. Training does not use the outline: the box is `bbox`, and the long axis is the projected position and direction of the object.
- v1 draws objects as rigid (faster). So the light dents (within 15 % of the width) that 30 % of normal objects get are not in v1 but in v2 (`soft`). A dented one keeps its class name. The shapes of the `crushed_` classes appear in both.

## What v2 adds (scene in data_v2.yaml)

It was matched to what the wrist camera really saw in the records of 29 missions (8.3 hours, once per second). Those values include time standing still and change when the mission rules change, so only half is matched and half keeps the wide viewpoints of v1.

| | Mission | v1 |
|---|---|---|
| Head at 45~60 deg · 60~75 deg | 9 % · 54 % | 16 % · 17 % |
| 0.15~0.25 m · 0.35~0.75 m to the object | 3 % · 70 % | 19 % · 36 % |
| Time holding an object | 34 % | 0 % |

- `mission` 0.5: viewpoints where only joint1 · joint4 moved from the driving pose (`cruise`).
- `held` 0.35: of those, scenes holding an object. An object on the floor is attached to the hand where it was at the moment of grasping, after descending at 50~66 deg. The median height in the image · distance agree with the mission records (lying 285 against 282 px · 10.4 against 11.3 cm, standing 303 against 303 px · 12.8 against 13.5 cm). The ground truth also has `held` · `center` · `axis`.
- `soft`: light dents. 40 % slower per image.
- `cut_bins`: the bin boxes of v1 and older data enclosed only the corners inside the image, so for a cut-off bin they broke off before the image edge. In v2 they fit exactly as far as the bin is visible. The `visible_ratio` of bins is also a share of area, not a count of corners.

Cost (six generators · nice 15, beside other work): 2 hours for 45,000 images, 1.3 GB, 6 GB of memory. Of the 39,554 training images, 40 % have no object · bin · tag at all, and 2.0 % are almost black (mean brightness below 20).

Not there yet: people · other rooms.

Test: `python -m unittest test_make`
