English · [한국어](README_KO.md)

# object-detect — finds the waste on the belt and says what it is

Our own network, taught from nothing by us with the pictures of [../../data-make](../../data-make). The network, the training loop and the scores are in `srf_gym.detect` (libs/srf-gym); this folder holds what belongs to the belt: classes, labels, settings, report. It says one of eight classes (`metal` `paper` `carton` `plastic` `film` `glass` `styrofoam` `other`), a box, a score and the long axis for the hand. Cans are `metal`, PET bottles are `plastic`.

```bash
python train.py --run runs/v5 data=../../data-make/out/v5                  # again with the same --run goes on after a stop
python evaluate.py runs/v5/models/belt_v5 data=../../data-make/out/v5 --sets test test_new
python report.py runs/v5                                                   # one HTML page
python -m unittest test_detect
```

A model is a folder with `detector.onnx` and `classes.json`. The object-detector-server reads it as it is.

## Scores

`v5/test_new`: 1000 drawn pictures of 250 scenes with items never seen. Precision and recall at threshold 0.4.

| Class | AP50 | Precision | Recall | Mostly taken for |
|---|---|---|---|---|
| metal | 0.87 | 0.81 | 0.80 | carton |
| paper | 0.62 | 0.75 | 0.45 | carton, metal |
| carton | 0.75 | 0.70 | 0.68 | metal |
| plastic | 0.80 | 0.85 | 0.66 | styrofoam |
| film | 0.66 | 0.71 | 0.65 | paper |
| glass | 0.83 | 0.77 | 0.72 | plastic, metal |
| styrofoam | 0.78 | 0.68 | 0.77 | – |
| other | 0.79 | 0.86 | 0.58 | film |

The five the arms pick (metal, paper, carton, plastic, film): mAP50 0.739, chest 0.751, wrists 0.710.

Beside the earlier networks, cans and PET bottles only, on the same pictures. v3 knew three classes (can, pet, other). v4 had the eight classes, but a fifth of the cans and bottles and items that did not show their material. Trays, tins and glass are left out, because v3 never learned them. In brackets the 90 % range.

| Pictures | v3 | v4 | v5 |
|---|---|---|---|
| `v3/test_new` (1000) | 0.904 (0.890–0.917) | 0.734 (0.716–0.752) | 0.899 (0.886–0.909) |
| `v4/test_new` (1000) | 0.741 (0.704–0.779) | 0.575 (0.528–0.623) | 0.805 (0.778–0.834) |
| `v5/test_new` (1000) | 0.853 (0.833–0.867) | 0.669 (0.641–0.695) | 0.904 (0.885–0.918) |
| Real photos from the wrist of another robot (64: 32 cans, 23 bottles) | 0.46 (0.35–0.58) | 0.46 (0.39–0.57) | 0.51 (0.41–0.62) |

- **Good in the simulator, not good enough for the real belt.** On the photos the three cannot be told apart, and v5 finds only 14 of 32 cans and 6 of 23 bottles as what they are. There are no photos of the belt itself. The photos helped to choose the ranges in `cfg.py`, so they are not an independent check.
- **What is missing is most likely real pictures.** As a yardstick RF-DETR Small, which starts from weights others learned on real photos, was taught with the pictures of v2: 0.95 on these photos. It is another kind of network too; the two reasons were not tested apart. It is not used in the product.
- **It leans a little to metal and plastic**, which it saw three times as often as the others: of the things of the other six classes that it found, it calls 11.1 % metal or plastic (v4: 9.8 %; on `v4/test_new` 12.6 % against 9.5 %). Most of the rise is glass taken for plastic.
- **Epoch**: the best on `val`, whose items are in no other set; never on the photos.
- **Threshold**: 0.4 to look, 0.55 to grip (the five picked classes: precision 0.90, recall 0.54 on `v5/test_new`; picked on that same set, so a little flattering).
- **Weak**: paper; white plastic dishes and cups against foam ones; things more than half hidden (recall 0.52).

## What made the difference

- **The pictures, not the number of classes.** Taught with the pictures of v4 but only three classes, the network scored 0.708 on `v3/test_new`, no better than with eight (0.734).
- About as many cans and bottles as v3 saw, and items that show their material ([../../data-make](../../data-make)), came together in v5. How much each of them gave was not measured.
- Things that are hidden or cut to less than 0.3 are neither taught nor called background.
- Every picture gets another zoom, brightness, colour, blur and noise, and patches that cover parts of it (`cfg.py`). The hue moves only a little, because colour helps to tell a material.
