# 진짜 재활용품 사진과 스캔

[English](README.md)

openarm-recycling 의 벨트에 쓰는 공개 사진과 스캔된 물건: 검출기를 진짜 그림으로 채점하고, 학습에 진짜 그림을 섞고, 시뮬레이터의 물건에 겉과 모양을 입힌다. **사진 · 메시 · 학습된 가중치는 이 저장소에 없다**: 목록과 받는 코드만 있다.

| 파일 | 무엇 |
|---|---|
| `sources.yaml` | 받는 것: 페이지, 파일, 그 페이지에서 읽은 조건, 만든 이. `sha256.yaml`: 그때의 파일 |
| `photo_split.yaml` | 채점에만 두고 가르치지 않는 사진, 사람이나 주소가 읽혀서 뺀 사진 |
| `photo_items.yaml`, `scans.yaml` | 물건이 되는 것과 그 진짜 크기 · 무게 |
| `photos/`, `scan/` | 묶음 읽기 · 오리기 · 붙이기, 메시와 볼록한 조각 |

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
