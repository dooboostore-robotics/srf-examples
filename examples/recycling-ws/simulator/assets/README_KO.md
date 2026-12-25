[English](README.md) · 한국어

# 시뮬레이터 텍스처 사진

## 목표

시뮬레이터 카메라 (손목 RealSense) 에 보이는 물품, 바닥, 벽, 상자를 진짜 사진처럼 보이게 한다.
그래야 시뮬레이터 그림으로 만든 학습 데이터 (검출기 · VLM · VLA) 가 진짜 카메라 그림에도 통한다.
그래서 보이는 면마다 우리가 직접 찍은 사진에서 잘라 낸 그림을 입힌다.

## 어떻게 불러오나

- 물품, 미로 벽, 카펫은 srf-simulator 에 들어 있는 물체와 텍스처다 (`coca_cola_can.yaml`,
  `PokemonSodaBottle`, `EmongCarton`, `AcrylicWall`, `carpet_floor` — `libs/srf-simulator/data/textures/`, 그 폴더의
  `LICENSE.md` 참고). `make_textures.py` 가 줄인 텍스처를 거기에 쓴다. 여기에는 원본 사진만 남는다.
- 시뮬레이터 텍스처는 이제 모두 srf-simulator 에 있고, 이 폴더에는 원본 사진만 있다.
- 파일이 없으면 분홍색 8×8 그림을 쓴다. 시뮬레이터는 그대로 돌지만 면이 분홍으로 보여 바로 알 수 있다.
- 사진은 저장소에 커밋되어 있다.

## 폴더와 쓰는 곳

| 폴더 | 나온 것 | 쓰는 곳 | 원본 |
|---|---|---|---|
| `coca-cola-250ml` | srf-simulator `coca_cola_250ml_wrap.jpg` (한 바퀴 전체), `_lid.jpg`, `_bottom.jpg` | `coca_cola_can.yaml` — `simulator/world/items.cpp` 의 캔 | `orig_front.jpg` `orig_back.jpg` `orig_top.jpg` `orig_bottom.jpg` |
| `pokemon-monsterball-soda-220ml` | srf-simulator `pokemon_soda_220ml_wrap.png`, `pokemon_soda_220ml_bare_wrap.png` | `PokemonSodaBottle` — `items.cpp` 의 페트병 | `orig_front.jpg` `orig_back.jpg` `orig_bare.jpg` |
| `namyang-chocoemong-190ml` | srf-simulator `choco_emong_190ml_front.jpg`, `_side.jpg`, `_top.jpg` | `EmongCarton` (초코) — `items.cpp` 의 종이팩 | `orig_front.jpg` `orig_side.jpg` `orig_top.jpg` |
| `namyang-malchaemong-190ml` | srf-simulator `matcha_emong_190ml_front.jpg`, `_side.jpg`, `_top.jpg` | `EmongCarton` (말차) | `orig_front.jpg` `orig_side.jpg` (윗면은 초코 것의 색조만 바꾼 것) |
| `milk-carton-bottom` | srf-simulator `emong_190ml_bottom.jpg` | `EmongCarton` — 두 종이팩의 밑면 (사진의 밝기만 쓴다) | `orig.jpg` |
| `carpet-floor` | srf-simulator `carpet_floor.jpg` | 카펫 바닥 (0.6 m 마다 되풀이, 진짜에 맞춰 어둡게) — srf-simulator `RecyclingFacilityWorld`, multi-control-ws 의 arena | `orig.jpg` |
| `acrylic-wall` | srf-simulator `acrylic_wall.jpg` | `AcrylicWall` — `RecyclingFacilityWorld` 의 미로 벽 판, multi-control-ws arena 의 벽 | `orig.jpg` (`orig_with_floor.jpg` 는 참고용) |
| `cardboard-obstacle` | srf-simulator `cardboard_big.jpg` `cardboard_side.jpg` `cardboard_plain.jpg` | `CardboardBox` — `simulator/world/recycling_world.cpp` 의 상자 장애물 | `orig_big.jpg` `orig_side.jpg` |
| (옮김) | srf-simulator `apriltag_36h11_30.png` … `_32.png` | `RecyclingBin` 안쪽 뒷벽의 AprilTag (한 변 5.7 cm) | tag36h11 그림 그대로 |
| `bin` | 없음 | 진짜 수거함의 참고 사진 (`RecyclingBin` 은 이것을 보고 만들었다, 흰색) | `orig.jpg` `orig_tag.jpg` |

AprilTag 번호: 30 = 캔, 31 = 페트, 32 = 종이 수거함 (srf-simulator `srf_simulator/worlds/recycling_facility_world.hpp` 의 `RecyclingFacilityLayout::tags`).

## 텍스처 만들기

```
tools/.venv/bin/python simulator/assets/make_textures.py
```

`simulator/assets/make_textures.py` 가 원본 사진 (`orig*.jpg`) 을 잘라 위 표의 파일로 만든다.

- 자를 자리는 사진 크기에 대한 몫 `(x0, y0, x1, y1)` 으로 적는다. 사진을 다시 찍으면 이 몫만 고친다.
- 캔 · 페트병: 둥근 (오각) 몸을 앞에서 찍으면 가장자리가 눌려 보인다. 그래서 가로축을 각도로 펴고 (asin), 앞 사진과 뒤 사진을 이어 한 바퀴로 만든다.
- 페트병: 라벨과 음료가 비쳐 보이도록 병 몸이 투명해야 한다. 그래서 밝고 색이 없는 곳 (뒤의 흰 종이가 비친 곳) 은 반투명하게 하고, 색이 인쇄된 라벨은 불투명하게 둔다 (`clear_alpha`).
- 우유팩: 뒤 사진이 없어서 뒷면은 앞 사진을, 왼쪽 면은 옆 사진을 다시 쓴다.
- 이 스크립트는 AprilTag 그림을 만들지 않는다.

## 새 물품이나 면 더하기

1. 사진을 `photos/<새 폴더>/orig*.jpg` 에 넣는다.
2. `make_textures.py` 의 `main()` 에 사진을 잘라 `save_lib(…, "<이름>", (가로, 세로))` 로 끝나는 줄을 더한다. `libs/srf-simulator/data/textures/` 에 `<이름>.jpg` (투명한 그림이면 `.png`) 가 생긴다. 그 폴더의 `LICENSE.md` 에도 적는다.
3. srf-simulator 의 물건에 입힌다 (`src/objects/<물건>/` 와 `include/srf_simulator/objects/<물건>/`, 새 폴더는 CMake 가 알아서 찾는다): `box(…).with({"<이름>", 0.12, 0.05})` = 텍스처, 그림 한 장이 덮는 크기 (m), 광택. `.png` 는 확장자까지 적는다: `"<이름>.png"`. 본보기는 `cardboard_box.cpp`, 한 바퀴 두르는 그림은 `coca_cola_can.cpp`.
4. 여기서 그 물건을 쓴다: 물품은 `simulator/world/items.cpp` (`take_parts(item, <물건>)`), 장애물은 `simulator/world/recycling_world.cpp`.
