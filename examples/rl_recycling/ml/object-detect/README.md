English · [한국어](README_KO.md)

# object-detect — the object detector (our own network)

**mAP50 on the three classes the mission uses (can · pet · paper): real photos 0.962 (obb_40k 0.893) · new simulator 0.933 (0.747) · old simulator 0.963 (0.972).** It is weaker than obb_40k on objects held in the gripper and on bins cut off by the image edge ([Measured](#measured-runsv1-2026-12-24)).

One wrist photo → class · box · angle of the long axis of the objects. Trained from scratch in plain PyTorch (no pretrained weights · no YOLO code).
Images come from [../../data-make](../../data-make), and [../../object-detector-server](../../object-detector-server) serves what was learned.

```bash
cd examples/rl_recycling/ml
./run-training.sh object-detect                             # values are in object-detect/detector_cfg.py
./run-training.sh object-detect epochs=1 batch=8 limit=200  # changing values: name=value
./run-training.sh object-detect --run object-detect/runs/v1 # with a fixed name. If it exists, training continues
PYTHON=<a python with onnxruntime-gpu> ./run-evaluate.sh object-detect <model folder>… --speed   # side by side, with the same ruler
./run-make-onnx.sh object-detect object-detect/runs/v1      # checkpoint → model folder (done by itself at the end of training)

PYTHON_SERVER=<the server's python> object-detect/run-all.sh v1 <model folder to compare with>   # data → training → scoring → server in one go
```

Each run leaves in `runs/<time>/`: `params/detector.yaml` (the merged values) · `checkpoints/` · `log.jsonl` · `report.html` · `models/<name>/` (`detector.onnx` + `classes.json`).

| File | What it does |
|---|---|
| `detector_cfg.py` | The values of this task. Network and training values, with the reasons, are in [`srf_gym/detect/cfg.py`](../../../../libs/srf-gym/src/srf_gym/detect/cfg.py) |
| `model.py` | Takes the network and the loss from `srf_gym.detect` |
| `data.py` | Reading the ground truth (17 classes, projection of the long axis) |
| `train.py` · `export.py` · `report.py` | What the shared detector trainer (`srf_gym.detect`) needs from this task: labels, decoding, score · exporting · report |
| `evaluate.py` | Scoring. Runs with the same `detector.py` as the server |
| `real/labels_bins.jsonl` | Ground truth of 64 real wrist photos (the photos are not in git) |

## How it learns

[`srf_gym.supervised`](../../../../libs/srf-gym/README.md#learning-from-pictures) runs the training: epochs, moving average, checkpoints, going on after a stop, the log. `srf_gym.detect.trainer.DetectorTrainer` fills in what is special to finding objects, and `RecyclingTrainer` in `train.py` what is special to this task (`evaluate`, `saved`):

| Function | Here |
|---|---|
| `make_net` | A network that finds the middle point of each object (`srf_gym/detect/net.py`) |
| `batches` | Every picture with labels, 40 % of the empty ones, shuffled; some are mirrored |
| `loss` | Changes brightness and color a little, then adds up how far off the middle, size, place and angle are |
| `evaluate` | Finds objects in the validation pictures and scores them. mAP50-95 over all 17 classes picks `best.pt` |
| `saved` | Writes `report.html` after every epoch |

At the end `export.py` turns `best.pt` into `detector.onnx` and `classes.json`, and stops if the ONNX file answers differently from the network.

## Network

CenterNet style: it finds the center of an object as a point. What changed from our old network (recycling-ws/ml/detector):

- **Input stays 640 x 360** (was 384 x 288): far objects are blurred less, and with the same aspect ratio angles are not distorted.
- **Three blocks in the deepest layer** (was one): it saw 400 px and could not measure objects that fill the image; now it sees 655 px.
- **GIoU loss added**: with L1 the misfit of small objects hardly shows.
- **Objects without a direction (a standing can) learn the angle as (0, 0)**: the length of the vector then says "can the angle be trusted". The server returns it as `angle_confidence`, and object-detector trusts it from 0.5 up.
- **Size · angle are learned in the cells around the center, the angle with squared error**: with the single center cell · L1 it was pulled to the (0, 0) of more than half of them and stayed at 14 degrees even after 13 epochs of 10,000 images.
- **Moving average of the weights** (EMA), and only one of two classes at the same place is returned.

## Measured (runs/v1, 2026-12-24)

The headline number is for the **three objects (can · pet · paper)**. The mission and the detection app do not use dents (`crushed`) · flavors, so those are merged, and bins · boxes · tags are left out. mAP50 / mAP50-95 of upright boxes, and precision · recall of the server's answers (threshold 0.4, IoU 0.5):

| Set | Ours (centernet_v1) | Precision · recall | obb_40k | Precision · recall |
|---|---|---|---|---|
| `new` 2,968 images | **0.933 / 0.765** | 0.958 · 0.873 | 0.747 / 0.558 | 0.750 · 0.757 |
| `v2` 2,986 images (mission viewpoints · held objects. The set from before the dents were fixed) | **0.909 / 0.744** | 0.942 · 0.830 | 0.761 / 0.567 | 0.776 · 0.746 |
| `old` 2,967 images | 0.963 / 0.810 | 0.974 · 0.909 | **0.972 / 0.853** | 0.983 · 0.933 |
| `real` 64 images, 80 objects | **0.962** (mAP50) | 1.000 · 0.900 | 0.893 (mAP50) | 0.885 · 0.863 |

- `new` · `v2` favor ours, `old` favors obb_40k (each the kind of image it learned from). Training images and network differ together, so this table cannot say which of them made the difference.
- Objects in `real`: ours 72 right · 0 false, obb_40k 69 right · 9 false. The 95 % interval of the mAP50 difference is +0.01 ~ +0.14 by photo and −0.02 ~ +0.16 by drive (only four drives, so it is rough).
- **Weak on objects held by the gripper**: recall 0.57 on the 513 in `v2`, obb_40k 0.78. The v1 images had no scenes holding an object. Its share in the mission should be small: whether the robot still holds something is decided from the gripper current, not from detection. Of five objects at the fingertips in real photos, ours gets four (with the class) and obb_40k three.
- **Weak on bins cut off by the image edge** (64 real photos, 61 bins, 0.4): both get all 25 that are not cut off; of the 36 cut off, ours gets 20 · obb_40k 28. mAP50 for bins alone is 0.742 against 0.929 (95 % interval of the difference −0.32 ~ −0.08), and with only those more than half visible it is 0.846 against 0.937, the same order. In v1 and the old images the ground-truth boxes of cut-off bins are broken off (`cut_bins` in [data-make](../../data-make)). Whether that is the whole reason is not known: obb_40k learned from the same kind of ground truth and is less weak.
- The error of the long axis (same objects, median) is larger for ours: `new` 1.9 against 1.2 degrees, `old` 1.9 against 0.8 degrees. Ours makes fewer mistakes of saying the angle of a standing object can be trusted (simulator 2 % against 60 %, real photos 27 % against 77 %).

### Split into 17 classes (mAP50 / mAP50-95)

| Set | Ours | obb_40k |
|---|---|---|
| `new` | 0.765 / 0.629 | 0.665 / 0.465 |
| `v2` (bins have a different ground-truth formula: both networks learned with the old one) | 0.722 / 0.575 | 0.639 / 0.442 |
| `old` | 0.763 / 0.604 | 0.921 / 0.777 |

- **It cannot tell crushed PET** (`new` AP50 0.24, even 0.28 on the training images): it gives nearly the same scores as for normal PET (PET 0.55 · crushed PET 0.33). The kind (pet) is right. The ground truth is not to blame (the waist width of the outline alone gives AUC 0.90). Whether it is the network · the loss · the lack of pretrained weights · weak clues in the new images could not be separated: on the new images obb_40k is at 0.28 too.
- Crushed cans · cartons fall from 0.93 ~ 0.98 on training images to 0.45 ~ 0.60 on test images. Unlike the old ones, cans in the new simulator hardly have a narrow waist (AUC of the waist width: old 0.98, new 0.63).

## Sets used for scoring

| Name | What |
|---|---|
| `new` | The test set of data-make v1 |
| `v2` | The test set of data-make v2: mission viewpoints · scenes holding an object · light dents |
| `old` | The set obb_40k was measured on (sim_obb40k / 10_sim of recycling-ws, read only) |
| `real` | 64 real wrist photos (2026-12-13, 80 objects · 61 bins). **Not used for training** |

The ground truth of `real` was labeled by Claude by eye: boxes can be a few px off, so trust only the values at IoU 0.5. Whether something is crushed is ambiguous, so it is measured by kind only, and tags and 3 ambiguous places are left out. There are two files.

- `real/labels.jsonl`: the first one. Objects were labeled before seeing the models' answers. It has only 25 bins, so it is not used.
- `real/labels_bins.jsonl`: the one used for scoring. Objects are unchanged; only the bins were labeled again from the start by another agent that did not see the answers. Rules and limits are in [real/BINS.md](real/BINS.md).

The record of our old network is precision 88 % · recall 85 % (threshold 0.4, IoU 0.5). The set is different, so it cannot be compared directly.

## Cost (measured, beside other work)

| Step | Time | Memory | Disk |
|---|---|---|---|
| Data, 44,490 images | 2 hours | 6 GB | 1.3 GB |
| Training, 30 epochs (epoch 24 was the best) | 1 hour 40 min | 5.5 GB · GPU 3.5 GB | 0.1 GB |
| Scoring | 15 min | 2 GB · GPU 1 GB | – |

Test: `python -m unittest test_detect`
