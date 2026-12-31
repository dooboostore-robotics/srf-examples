[English](README.md) · 한국어

# data-make — 벨트 검출기의 학습 그림

재활용 공장의 벨트를 OpenArm 로봇의 카메라가 본 그대로 그리고 정답을 같이 낸다: 무엇인지 (metal 캔 · 고철, paper 종이, carton 종이팩 · 종이컵, plastic, film 비닐, glass 유리, styrofoam, other), 어디 있는지, 어느 쪽으로 누웠는지. 학습은 [../ml/object-detect](../ml/object-detect).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
python make.py config/data.yaml --config ../artifacts/app.yaml                          # 끝까지. 멈췄다 다시 불러도 이어 만든다
python make.py config/data.yaml --config ../artifacts/app.yaml --out /tmp/d --count 24   # 묶음마다 24 장만 (견본 보기)
ctest --test-dir build && python -m unittest discover -s tests
```

팔의 URDF 와 메시는 이 저장소에 없다. 벨트 줄 시뮬레이터처럼 `../make-config.sh` 가 `artifacts/app.yaml` 에 그 자리를 적는다. 파이썬에는 numpy · opencv · pillow · PyYAML 이 있어야 한다.

나오는 것: `out/v4/<묶음>/{images/*.jpg, masks/*.png, labels.jsonl}` 와 정답을 그려 넣은 `sample_<묶음>.jpg`. git 에는 넣지 않는다. 마스크는 제 그림과 같은 크기다: 값 n 은 `objects` 의 n 번째 (1 부터) 물건, 0 은 나머지.

| 묶음 | 장수 | 무엇을 묻나 |
|---|---|---|
| `train` | 40 000 | 배우기 |
| `val` | 1 000 | 가장 좋은 에폭 고르기: 다른 묶음에 없는 물건 |
| `test` | 2 000 | 새 장면, 물건은 같은 규칙으로 |
| `test_new` | 1 000 | 본 적 없는 물건, 종류마다 셋 넘게 ([../configs/objects/new](../configs/objects/new)). 다른 프로그램 (거기의 `make.py`) 이 다른 겉그림으로 만든다 |

묶음마다 씨가 다르다. 씨가 겹치거나 `val` · `test_new` 의 물건 파일이 `train` 에도 있으면 `make.py` 가 멈춘다. `train` 은 캔 · 병 · 종이팩의 크기를 범위 안에서 아무렇게나 고르므로, 그것들은 `test_new` 에서 모르는 모양이 아니라 크기 · 그림 · 뚜껑 · 찌그러짐이 다른 것이다. 구긴 종이 · 봉지 · 장갑 같은 것은 거기서 다른 식으로 만든다. `val` · `test_new` 의 물건과 3 mm 안으로 같은 크기는 다시 뽑는다 (items.yaml 의 `avoid`, 빠진 것이 있으면 `make.py` 가 멈춘다). 이 생성기와 아무 상관 없는 시험은 진짜 사진뿐이다.

`val` 이 제 물건을 가진 까닭: `train` 처럼 만든 `val` 은 망이 `train` 을 외우기만 할 때 알아채지 못한다. 첫 학습에서 진짜 사진의 점수가 떨어지는 동안에도 그것은 올랐다.

| 파일 | 하는 일 |
|---|---|
| `config/data.yaml` | 이 폴더의 숫자: 장수 · 떨어뜨리기 · 재질 · 빛 · 로봇의 자세 · 카메라를 흔드는 폭 · 센서 · JPEG |
| [`../configs`](../configs) `items.yaml` · `line.yaml` | 물건 · 벨트의 높이 · 카메라의 렌즈와 링크: 시뮬레이터와 같은 파일 |
| [`../simulator`](../simulator) | 물건 · 겉그림 · 월드를 읽기 · 물건을 놓는 자세 · 로봇의 그림 · 링크에 단 카메라. 벨트 줄 시뮬레이터가 쓰는 바로 그 클래스 (`belt_world`) 를 링크한다 |
| `src/scene` | `SceneMaker` 가 장면을 고른다: 벨트 줄의 월드 (`../configs/worlds/line.yaml`) 에서 벨트의 폭 · 로봇의 자리 (`Stance`) · 재질을 흔들고, 건너편에 벽과 물건을 세우고, 물리로 물건을 벨트에 떨어뜨린다. `BeltScene` 은 카메라가 보는 그 한 순간 |
| `src/robot` · `src/camera` | 두 팔의 자세를 고른다 · 카메라 셋 가운데 하나를 겨눠 그린다 |
| `src/output` | 그림과 `labels.jsonl` 의 한 줄을 쓴다 |
| `belt_pictures.py` · `label_check.py` · `sheet.py` | 조각마다 생성기를 부른다 · 정답을 모두 검사한다 · 견본을 그린다. 나눠 돌리기와 카메라 느낌은 `srf_gym.synthetic` 에 |

- **카메라**: 가슴 (D455) 60 %, 손목 (D405) 둘이 20 % 씩. 벨트 양쪽의 두 로봇 가운데 하나가 본다. 셋 다 URDF 의 각 그대로다.
- **로봇의 자리가 아직 정해지지 않아** 장면마다 고른다: 받침 높이 0.42 – 0.82 m, 벨트까지의 거리는 지금에서 ±0.15 m, 벨트의 폭 0.3 – 0.6 m. 정답에 적힌다 (`scene.raised` 0.42 에서 위로 m, `scene.distance` 벨트의 가운데에서 m, `scene.belt_width`). 낮고 가깝고 벨트가 좁으면 가슴 카메라에는 벨트보다 틀이 더 많이 보인다: 그런 그림도 그대로 둔다.
- **몸을 돌려 세우고 팔이 기다리는 자세** (`config/data.yaml` 의 `robot.turn`, `robot.waiting`, 둘 다 기본은 꺼짐): 로봇이 물건이 오는 쪽으로 돌아서고, 팔마다 정해 준 기다리는 자세에서 관절마다 조금씩 어긋나게 선다. 팔의 자세를 못 찾은 그림은 그만두고 다음 장면으로 간다. 잇달아 20 번이면 오류다.
- **종류 여덟, 수는 서로 비슷하게.** 거의 다 숫자로 지어낸 모양 (`../configs/items.yaml` 의 `shapes`) 이고 물건마다 새로 만든다. 조금은 시뮬레이터의 물건 파일이다. 종류마다 한 줄로 모아 보기: `./build/item_lineup ../configs/items.yaml --config ../artifacts/app.yaml --out items.png` (`--items test_new` 는 처음 보는 것들).
- **헷갈리기 쉬운 짝을 나란히 놓는다** (장면의 35 %, `drop.pairs`): 초록 소주병과 초록 페트병, 흰 봉지와 구긴 종이, 스티로폼 받침과 흰 플라스틱 용기.
- **새 그림보다 새 모양이 더 중요하다.** 첫 망은 캔 · 병 파일 9 개와 그림 13 장으로 배워서, 다 보이는 캔 가운데 아는 것은 99 % 를 찾았지만 새것은 64 % 만 찾았고 나머지는 거의 페트라 했다.
- **모든 종류가 같은 데서 겉그림을 받는다**: 그림으로는 종류를 알 수 없다. 상표는 없다.
- **찌그러짐은 종류가 아니라** 정답의 칸이다. 얼마나 자주 찌그러지나는 모양마다 적혀 있고, 유리와 스티로폼은 찌그러지지 않는다. 병은 많아야 35 % 짧아진다: 더 납작하면 캔처럼 보인다.
- **나머지의 종류 (`other`)**: 장갑 · 걸레 · 나무젓가락 · 건전지. 이것이 없으면 망은 그것들을 아닌 것으로 부를 수밖에 없다.
- **`visible_ratio` 는 물건 전체에서 보이는 몫이다**: 다른 것이 가린 것도, 화면 끝이 자른 것도 친다. 0.3 밑이면 가르치지 않고, 배경이라고도 하지 않는다.
- **벨트의 틀 · 벽 · 바닥의 색이** 장면마다 바뀐다.
- **씨가 같으면 같은 그림이 나온다** (같은 컴퓨터 · 같은 프로그램).
- **벨트 줄의 카메라와 같다**: `../build/same_view` 는 시뮬레이터의 한 순간을 시뮬레이터의 카메라와 이 폴더의 카메라로 그려 다른 화소를 센다. 흔들기 전에는 0 이다.

다른 일로 바쁜 노트북 (RTX 5060 Laptop, 24 스레드) 에서 생성기 6 개로 1 초에 9.5 장 (44 000 장에 77 분). 생성기 하나가 GPU 메모리를 0.5 GB 쯤 쓴다: 학습하는 옆에서는 줄인다 (`--jobs 2`).

없는 것: 사람 손 · 병 속의 물 · 젖거나 더러운 벨트 · 깨진 유리 · 다른 것 위로 늘어지는 부드러운 것 (모든 물건이 딱딱하다) · 25 cm 쯤보다 큰 것.
