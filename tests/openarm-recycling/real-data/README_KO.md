# 진짜 재활용품 사진과 스캔

[English](README.md)

openarm-recycling 의 벨트에 쓰는 공개 사진과 스캔된 물건: 검출기를 진짜 그림으로 채점하고, 학습에 진짜 그림을 섞고, 시뮬레이터의 물건에 겉과 모양을 입힌다. **사진 · 메시 · 학습된 가중치는 이 저장소에 없다**: 목록과 받는 코드만 있다.

| 파일 | 무엇 |
|---|---|
| `sources.yaml` | 받는 것: 페이지, 파일, 그 페이지에서 읽은 조건, 만든 이. `sha256.yaml`: 그때의 파일 |
| `photo_split.yaml` | 채점에만 두고 가르치지 않는 사진, 사람이나 주소가 읽혀서 뺀 사진 |
| `photo_items.yaml`, `scans.yaml` | 물건이 되는 것과 그 진짜 크기 · 무게 |
| `photos/`, `scan/` | 묶음 읽기 · 오리기 · 붙이기, 메시와 볼록한 조각 |
| `teacher/` | 학습 사진을 보는 더 큰 망 (RF-DETR Small). 두 가지로 써 봤고 도움이 안 됐다 (아래) |

```sh
python3 -I fetch.py DIR                                       # 모두, 또는 DIR 뒤에 적은 이름만. 남는 디스크가 60 GB 아래면 멈춘다
python3 -I make_photo_items.py DIR ITEMS                      # 윤곽이 있는 사진에서 납작한 것 (눌린 캔 · 봉지 · 종이 · 종이팩)
python3 -I make_items.py ../configs/items.yaml OUT.yaml ITEMS --share 0.5   # 그 파일들이 든 items.yaml
python3 -I make_train_photos.py DIR MORE SIM_TRAIN OUT        # 학습 그림: 사진 그대로, 그리고 오린 것을 시뮬 그림에 평평하게 붙인 것
python3 -I mix.py OUT SIM_TRAIN:8000 OUT/whole OUT/pasted --val SIM_VAL
python3 -I make_photo_test.py DIR TEST; python3 -I score.py MODEL_DIR OUT TEST/...   # 종류마다, 95 % 범위와 함께
python3 -I test_real_data.py                                  # 시험, 사진 없이
```

- **RECLAIM 은 채점에만 쓴다** (진짜 공장의 진짜 벨트). 반은 고르는 데, 반은 끝에 한 번만 본다.
- AI4Waste 와 RealDirt 는 30 % 를 채점에 남긴다: 영상째, 또는 거의 같은 사진의 묶음째. AI4Waste 는 벨트가 안 보이는 더미이고, 둘 다 (enhanced 도) 정답이 없는 물건이 많다. 그래서 상자 밖은 배경이라고 가르치지 않고 (`photos/sources.py` 의 `PARTLY`), 채점은 찾은 몫만 센다.
- 진짜 사진을 섞은 뒤에는 시뮬 그림만으로 에폭을 고르지 않는다: 첫 에폭이 골라진다.
- 위에서 본 사진은 옆면을 모른다: 납작한 것만 이렇게 물건이 된다. 크기는 1 화소 0.449 mm 라는 어림에서 나오고, TACO 의 것은 그 물건의 흔한 범위에서 고른다. 무게는 어림이다. enhanced 사진에는 스물다섯쯤 되는 물건이 되풀이해 나온다: 물건을 눈으로 고르고 하나에 사진 셋까지만 쓴다.
- 사진에는 상표가 보인다. 그림과 그것으로 만든 물건을 공개하지 않는다.

## 선생: 해 봤고 쓰지 않는다

같은 그림으로 배운 RF-DETR Small 은 우리 망보다 잘 보지만 한 장에 5 ms 대신 13 ms 가 걸린다. 선생으로만 써 봤다:

- **정답이 빠진 곳에 선생의 상자** (`see.py`, `trust.py`, `fill.py`): 30 개 넘게 보고 90 % 넘게 맞힌 종류만 넣으니 사진 5818 장에 69 개뿐이었고, 24 개는 눈으로 보아 미덥지 않았다. 학습하지 않았다. `trust.py` 는 사람의 상자와 겹친 것만 센다: 헛것은 모른다.
- **사람의 상자 자리에서 선생의 종류별 점수** (`agree.py`, 배울 때 `w_teacher=1.0`): v8 = v7 에서 이것 하나만 바꾼 것. 선생이 다른 종류라 하면 사람의 답만 쓴다.

문턱 0.4 에서 맞힌 수, 씨 0 과 1:

| 맞힌 수 | v7 | v8 | 선생 |
|---|---|---|---|
| RECLAIM PET (78) | 42, 45 | 45, 41 | 62 |
| PET 를 비닐로 | 26, 19 | 23, 28 | 11 |
| RECLAIM 캔 (33) | 21, 23 | 22, 23 | 26 |
| RECLAIM 종이팩 (19) | 5, 4 | 5, 4 | 10 |
| AI4Waste (2117) | 89, 90 | 87, 97 | 160 |
| RealDirt (406) | 53, 43 | 45, 44 | 45 |

v8 의 차이는 씨만 바꿔도 생기는 만큼이다. 더 큰 `w_teacher` 는 해 보지 않았다.

## 그림을 더, 에폭을 더: 해 봤고 쓰지 않는다

- **v9** = v7 + 지금 벨트에 선 자세의 로봇 (몸 20 도, 두 손이 오는 쪽을 본다) 이 본 시뮬 그림 5000 장: 손목에서 가까이 본 것 3000 장 (종류를 고르게), 기다리는 자세 2000 장.
- v7 의 그림을 12 대신 **36 에폭**.

같은 그림에서 헛것의 수가 v7 (씨 0, 문턱 0.4) 과 같아지는 문턱에서 센다 (RECLAIM 은 헛것이 너무 적어 0.4 그대로). v7 은 씨 0 과 1, 나머지는 씨 하나:

| 맞힌 수 | v7 | v9 | 36 에폭 | 선생 |
|---|---|---|---|---|
| 손목, 0.35 m 안 (2187) | 903, 947 | 985 | 1013 | 1368 |
| 거기의 종이컵을 금속으로 (211) | 27, 33 | 32 | 26 | 32 |
| 기다리는 자세 (2873) | 1053, 1038 | 1166 | 1106 | 1425 |
| RECLAIM PET (78) | 42, 45 | 44 | 35 | 62 |
| PET 를 비닐로 | 26, 19 | 23 | 36 | 11 |
| RECLAIM 캔 (33) | 21, 23 | 19 | 16 | 26 |
| RealDirt (406) | 53, 43 | 41 | 64 | 35 |

- v9 는 넣지 않는다: 새 자세에서 조금 더 보지만 종이컵을 금속이라 하는 것은 v7 그대로이고, 진짜 사진에서는 나아지지 않았다.
- 36 에폭도 쓰지 않는다: 진짜 PET 와 캔이 나빠진다.
- **그림을 더 줘도 조금만 느는 까닭:** v9 는 제가 배운 바로 그 그림에서도 0.35 m 안의 것을 53 % 만 맞힌다. 그 그림을 본 적이 없는 v7 은 48 % 다. 보여 준 것을 망이 다 담지 못한다. 그래서 다음은 더 깊은 망이다 (cfg 의 `deep`, `more`).

## 만든 이

| 묶음 | 만든 이 | 조건 | 쓰임 |
|---|---|---|---|
| [RECLAIM](https://zenodo.org/records/11065269) (그리고 [aluminum](https://zenodo.org/records/11065139), [Tetra Pak](https://zenodo.org/records/11065429), [PP and PS](https://zenodo.org/records/11065333), [HDPE](https://zenodo.org/records/11065210)) | FORTH Institute of Computer Science, EU project RECLAIM GA-101070524 | CC BY 4.0 | 채점 |
| [Enhanced waste photos](https://zenodo.org/records/10651399) | Martin Sauer, Javad Ghofrani | CC BY 4.0 | 학습 · 물건 · 채점 (그 묶음의 시험 몫) |
| [TACO](https://zenodo.org/records/3587843) | Pedro F. Proença, Pedro Simões | 기록에는 CC BY 4.0, 사진마다의 조건 칸은 비어 있다 | 학습 · 물건 |
| [AI4Waste](https://zenodo.org/records/24187950) | AI4WasteRecognition Consortium | CC BY 4.0 | 학습 · 채점 |
| [RealDirt](https://zenodo.org/records/12517610) | Egor Ershov, Maksim Lysenko, Oleg Karasev | CC BY 4.0 | 학습 · 채점 |
| [Malaysian Trash Annotation](https://huggingface.co/datasets/larmkaixian/malaysia-trash-annotation) | Kai Xian Larm 외 | CC BY 4.0 | 학습 |
| [Bower](https://huggingface.co/datasets/BowerApp/bower-waste-annotations) | Bower (Sugi Group AB) | MIT | 채점 |
| [TrashNet](https://huggingface.co/datasets/garythung/trashnet) | Gary Thung, Mindy Yang | MIT | 물건 |
| [Google Scanned Objects](https://research.google/blog/scanned-objects-by-google-research-a-dataset-of-3d-scanned-common-household-items/) | Google Research | CC BY 4.0 | 물건 |
| [YCB](http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com) | Berk Calli 외 | CC BY 4.0 | 물건 |
| [Poly Haven](https://polyhaven.com/license), [ambientCG](https://docs.ambientcg.com/license/) | | CC0 | 물건 · 재질 |

바꾼 것: 오리고, 크기를 바꾸고, 돌리고, 다른 그림에 붙이고, 메시에 입혔다. 받지 않은 것: ZeroWaste 와 WaRP (조건이 이 쓰임을 허락하지 않는다), 한국의 AI Hub (계정이 필요하다).
