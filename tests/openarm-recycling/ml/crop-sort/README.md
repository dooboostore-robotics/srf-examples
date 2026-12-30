# crop-sort

A second step after the detector ([../object-detect](../object-detect)): each box it found is cut out and a small network, taught from scratch, says what kind it is. **It did not help and is used nowhere.** It is kept as a measurement.

```bash
python3 make_crops.py DATA/train CROPS/train && python3 make_crops.py DATA/val CROPS/val   # one crop per thing, from the detector's training folder
python3 train.py --run runs/sorter data=CROPS                                               # 30 epochs, 16 minutes on an RTX 5060 Laptop; the last epoch is exported
python3 test_crop_sort.py
```

Right / things at threshold 0.4, on the half of RECLAIM kept for looking (2026-12-31; in brackets the 95 % range). Nothing was chosen on RECLAIM.

| | v7 | v7 + crop-sort | v5 + crop-sort |
|---|---|---|---|
| PET | 42/78 (40–67 %) | 37/78 (37–58 %) | 36/78 (36–57 %) |
| Cans | 21/33 (44–83 %) | 13/33 (24–57 %) | 12/33 (19–58 %) |
| Cartons | 5/19 (10–44 %) | 6/19 (17–47 %) | 9/19 (35–67 %) |
| Simulator, new belt | 1470/2606 | 1473/2606 | 1129/2606 |
| GPU, one picture with two things | 5.9 ms | 8.4 ms | 7.8 ms |

It moves the mistakes instead of removing them: v7 calls 26 of the PET bottles film, the second step calls 24 of them other. On the simulator crops of `val` it is right 64.5 % of the time (mean over the kinds).
