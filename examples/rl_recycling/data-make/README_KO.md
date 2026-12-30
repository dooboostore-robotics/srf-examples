[English](README.md) · 한국어

# data-make — 물체 검출기의 합성 데이터

시뮬레이터의 손목 카메라 (D435, 640 x 360) 로 그림과 정답을 만든다. 배우는 곳은 [../ml/object-detect](../ml/object-detect).

```bash
R=<srf-examples 폴더>
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_FULLY_DISCONNECTED=ON -Dmujoco_DIR=<MuJoCo 의 cmake 폴더>
cmake --build build --target data_make -j4
python make.py config/data.yaml                             # 끝까지. 멈췄다 다시 불러도 이어 만든다
python make.py config/data.yaml --out /tmp/d --count 24     # 24 장씩만 (견본 보기)
python make.py config/data_v2.yaml                          # v2 → out/v2
```

나오는 것: `out/v1/{train,val,test}/{images/*.jpg, labels.jsonl}` 와 정답을 그린 `sample.jpg`. git 에는 넣지 않는다.

| 파일 | 하는 일 |
|---|---|
| `config/data.yaml` | 숫자는 모두 여기 (장수 · 씨 · 배경 · 잡동사니 · 렌즈 · 압축) |
| `config/data_v2.yaml` | v1 의 값에 미션 시점 · 쥔 장면 · 가벼운 눌림 · 잘린 수거함의 정답을 더한 것 |
| `dataset.cpp` | 장면 · 시점 · 정답을 정해 PNG 로 그린다 (recycling-ws 에서 옮김). v2 의 몫이 0 이면 v1 과 바이트까지 같은 그림이 나온다 |
| `shake.cpp` · `shaken/` | 그 장면에 바닥 · 벽의 재질과 잡동사니를 더하고 (수거함 · 테이프 · 기둥은 그대로), 물품을 손에 쥐인다 |
| `make.py` | 조각마다 생성기를 부른다. 나눠 돌리기 · 흐림 · 잡음 · JPEG · 합치기는 `srf_gym.synthetic` 에 |

- **train · val · test 는 씨의 범위가 다르다.** 겹치면 만들기 전에 멈춘다.
- **JPEG 품질 50~95.** 실물 카메라 노드의 기본 (70) 을 품고, 압축 자국을 물체로 배우지 않게.
- 투명한 페트는 윤곽 (`polygon`) 이 안쪽으로 찢어질 때가 있다. 학습은 윤곽을 안 쓴다: 상자는 `bbox`, 긴 축은 놓인 자리와 방향을 투영한 것.
- v1 은 물품을 단단한 것으로 그린다 (빠르다). 그래서 보통 물품의 30 % 에 드는 가벼운 눌림 (폭의 15 % 안) 은 v1 에 없고 v2 (`soft`) 에 있다. 눌려도 종류의 이름은 그대로다. `crushed_` 종류의 모양은 둘 다 나온다.

## v2 가 더한 것 (data_v2.yaml 의 scene)

미션 기록 29 판 (8.3 시간, 1 초마다) 에서 손목 카메라가 실제로 본 것을 재서 맞췄다. 멈춰 있던 시간도 든 값이고 미션 규칙이 바뀌면 달라지니, 반만 맞추고 반은 v1 의 넓은 시점 그대로 둔다.

| | 미션 | v1 |
|---|---|---|
| 고개 45~60 도 · 60~75 도 | 9 % · 54 % | 16 % · 17 % |
| 물품까지 0.15~0.25 m · 0.35~0.75 m | 3 % · 70 % | 19 % · 36 % |
| 물품을 쥐고 있는 때 | 34 % | 0 % |

- `mission` 0.5: 주행 자세 (`cruise`) 에서 joint1 · joint4 만 움직인 시점.
- `held` 0.35: 그중 물품을 쥔 장면. 바닥의 것을 50~66 도로 내려가 쥔 순간의 자리로 손에 붙인다. 화면 세로 자리 · 거리의 가운데 값이 미션 기록과 맞는다 (누운 것 285 대 282 px · 10.4 대 11.3 cm, 선 것 303 대 303 px · 12.8 대 13.5 cm). 정답에 `held` · `center` · `axis` 가 더 있다.
- `soft`: 가벼운 눌림. 장마다 40 % 느리다.
- `cut_bins`: v1 과 옛 데이터의 수거함 상자는 화면 안에 든 꼭짓점만 두른 것이라, 잘린 수거함에서 화면 끝까지 안 가고 토막 났다. v2 는 보이는 데까지 꼭 맞다. 수거함의 `visible_ratio` 도 꼭짓점 수가 아니라 넓이의 몫이다.

드는 것 (생성기 여섯 · nice 15, 다른 일과 나란히): 45,000 장에 2 시간, 1.3 GB, 메모리 6 GB. 배우는 39,554 장 중 물건 · 수거함 · 태그가 하나도 없는 장 40 %, 거의 새까만 장 (평균 밝기 20 아래) 2.0 %.

아직 없는 것: 사람 · 다른 방.

시험: `python -m unittest test_make`
