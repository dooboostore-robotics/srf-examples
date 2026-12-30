# crop-sort

검출기 ([../object-detect](../object-detect)) 뒤의 둘째 단계: 찾은 상자를 오려, 처음부터 배운 작은 망이 종류를 다시 붙인다. **도움이 되지 않았고 어디에도 쓰지 않는다.** 잰 기록으로 남긴다.

```bash
python3 make_crops.py DATA/train CROPS/train && python3 make_crops.py DATA/val CROPS/val   # 검출기의 학습 폴더에서 물건마다 한 장
python3 train.py --run runs/sorter data=CROPS                                               # 30 에폭, RTX 5060 Laptop 에서 16 분. 마지막 에폭을 낸다
python3 test_crop_sort.py
```

문턱 0.4 의 맞힘 / 물건 수, RECLAIM 의 보아도 되는 절반 (2026-12-31, 괄호는 95 % 범위). RECLAIM 으로 고른 것은 없다.

| | v7 | v7 + crop-sort | v5 + crop-sort |
|---|---|---|---|
| PET | 42/78 (40–67 %) | 37/78 (37–58 %) | 36/78 (36–57 %) |
| 캔 | 21/33 (44–83 %) | 13/33 (24–57 %) | 12/33 (19–58 %) |
| 종이팩 | 5/19 (10–44 %) | 6/19 (17–47 %) | 9/19 (35–67 %) |
| 시뮬, 새 벨트 | 1470/2606 | 1473/2606 | 1129/2606 |
| GPU, 물건 둘인 한 장 | 5.9 ms | 8.4 ms | 7.8 ms |

틀림을 없애지 않고 옮긴다: v7 은 PET 26 개를 비닐로, 둘째 단계는 24 개를 그 밖으로 부른다. val 의 오린 시뮬 그림에서는 64.5 % 를 맞힌다 (종류마다의 평균).
