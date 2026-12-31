# Real photos and scans of recyclables

[한국어](README_KO.md)

Public photos and scanned things for the belt of openarm-recycling: to score the detector on real pictures, to mix real pictures into its training, and to dress and shape the items of the simulator. **No photo, mesh or trained weight is in this repository**: only the lists and the code that fetches them.

| File | What |
|---|---|
| `sources.yaml` | what is fetched: page, file, licence read on that page, author. `sha256.yaml`: the files as they were |
| `photo_split.yaml` | which photos are kept for scoring and never taught, and which are left out because a person or an address can be read |
| `photo_items.yaml`, `scans.yaml` | which things become items, with their real size and weight |
| `photos/`, `scan/` | reading the sets, cutting out, pasting; meshes and convex pieces |
| `teacher/` | a larger network (RF-DETR Small) that looks at the training photos; tried twice, no help (below) |

```sh
python3 -I fetch.py DIR                                       # everything, or the names after DIR. Stops below 60 GB of free disk
python3 -I make_photo_items.py DIR ITEMS                      # flat things (cans pressed flat, bags, paper, cartons) from outlined photos
python3 -I make_items.py ../configs/items.yaml OUT.yaml ITEMS --share 0.5   # items.yaml with those files in it
python3 -I make_train_photos.py DIR MORE SIM_TRAIN OUT        # training pictures: whole photos, and cut-outs pasted flat on pictures of the simulator
python3 -I mix.py OUT SIM_TRAIN:8000 OUT/whole OUT/pasted --val SIM_VAL
python3 -I make_photo_test.py DIR TEST; python3 -I score.py MODEL_DIR OUT TEST/...   # each class, with a 95 % range
python3 -I test_real_data.py                                  # the checks, without any photo
```

- **RECLAIM is only for scoring** (a real belt in a real plant). One half chooses, the other half is looked at once, at the end.
- Of AI4Waste and RealDirt 30 % is kept for scoring, whole videos or whole groups of near copies. AI4Waste shows piles without a belt; in both, and in the enhanced photos, many things have no answer. So nothing outside the boxes is taught as background (`PARTLY` in `photos/sources.py`), and only what was found counts in the scores.
- Do not pick the epoch by simulator pictures alone once real photos are in the mix: that picks the first epoch.
- A photo from above does not know the side of a thing: only flat things become items this way. Sizes come from 0.449 mm a pixel, an estimate; those from TACO are drawn from the usual range of that thing. Weights are estimates. The enhanced photos show about 25 different things again and again: the things were picked by eye, up to three photos of each.
- Trademarks can be seen on the photos. Do not publish the pictures or the items made from them.

## A teacher: tried, not used

RF-DETR Small, trained on the same pictures, sees more than our network but takes 13 ms instead of 5. It was tried as a teacher only:

- **Its boxes where answers are missing** (`see.py`, `trust.py`, `fill.py`): with a kind right 90 % of the time on at least 30 boxes, only 69 boxes were left for 5818 photos, and 24 of them were doubtful by eye. Not trained. `trust.py` counts only boxes that lie on a human one: it does not see ghosts.
- **Its scores of the kinds at the human boxes** (`agree.py`, then `w_teacher=1.0`): v8 = v7 with this one change. Where the teacher names another kind, the human answer stands alone.

Right answers at 0.4, seeds 0 and 1:

| right | v7 | v8 | teacher |
|---|---|---|---|
| RECLAIM PET (78) | 42, 45 | 45, 41 | 62 |
| PET called film | 26, 19 | 23, 28 | 11 |
| RECLAIM cans (33) | 21, 23 | 22, 23 | 26 |
| RECLAIM cartons (19) | 5, 4 | 5, 4 | 10 |
| AI4Waste (2117) | 89, 90 | 87, 97 | 160 |
| RealDirt (406) | 53, 43 | 45, 44 | 45 |

v8 is within what the seed alone changes. A larger `w_teacher` was not tried.

## More pictures and more epochs: tried, not used

- **v9** = v7 + 5000 drawn pictures of the robots as they stand on the belt now (turned by 20 degrees, hands looking upstream): 3000 from the wrists close to things, with as many of each kind, and 2000 from the waiting pose.
- **36 epochs** instead of 12 on the pictures of v7.

Each network is counted at the score where it has as many ghosts as v7 (seed 0) has at 0.4 on the same pictures (RECLAIM: at 0.4, there are too few ghosts to match). v7 with seeds 0 and 1, the others with one seed:

| right | v7 | v9 | 36 epochs | teacher |
|---|---|---|---|---|
| wrist, nearer than 0.35 m (2187) | 903, 947 | 985 | 1013 | 1368 |
| paper cups there called metal (211) | 27, 33 | 32 | 26 | 32 |
| waiting pose (2873) | 1053, 1038 | 1166 | 1106 | 1425 |
| RECLAIM PET (78) | 42, 45 | 44 | 35 | 62 |
| PET called film | 26, 19 | 23 | 36 | 11 |
| RECLAIM cans (33) | 21, 23 | 19 | 16 | 26 |
| RealDirt (406) | 53, 43 | 41 | 64 | 35 |

- v9 is not used: it sees a little more from the new pose, but it still calls paper cups metal as often as v7, and on real photos it is no better.
- 36 epochs are not used: real PET and cans get worse.
- **Why more pictures help so little:** v9 gets only 53 % of the things nearer than 0.35 m right on the very pictures it was taught, and v7, which never saw them, 48 %. The network does not hold what it is shown, so a deeper one is tried next (`deep`, `more` in the cfg).

## Whose they are

| Set | Author | Licence | Used for |
|---|---|---|---|
| [RECLAIM](https://zenodo.org/records/11065269) (also [aluminum](https://zenodo.org/records/11065139), [Tetra Pak](https://zenodo.org/records/11065429), [PP and PS](https://zenodo.org/records/11065333), [HDPE](https://zenodo.org/records/11065210)) | FORTH Institute of Computer Science, EU project RECLAIM GA-101070524 | CC BY 4.0 | scoring |
| [Enhanced waste photos](https://zenodo.org/records/10651399) | Martin Sauer, Javad Ghofrani | CC BY 4.0 | training, items, scoring (its own test part) |
| [TACO](https://zenodo.org/records/3587843) | Pedro F. Proença, Pedro Simões | CC BY 4.0 as the record says; the field for the licence of each photo is empty | training, items |
| [AI4Waste](https://zenodo.org/records/24187950) | AI4WasteRecognition Consortium | CC BY 4.0 | training, scoring |
| [RealDirt](https://zenodo.org/records/12517610) | Egor Ershov, Maksim Lysenko, Oleg Karasev | CC BY 4.0 | training, scoring |
| [Malaysian Trash Annotation](https://huggingface.co/datasets/larmkaixian/malaysia-trash-annotation) | Kai Xian Larm and others | CC BY 4.0 | training |
| [Bower](https://huggingface.co/datasets/BowerApp/bower-waste-annotations) | Bower (Sugi Group AB) | MIT | scoring |
| [TrashNet](https://huggingface.co/datasets/garythung/trashnet) | Gary Thung, Mindy Yang | MIT | items |
| [Google Scanned Objects](https://research.google/blog/scanned-objects-by-google-research-a-dataset-of-3d-scanned-common-household-items/) | Google Research | CC BY 4.0 | items |
| [YCB](http://ycb-benchmarks.s3-website-us-east-1.amazonaws.com) | Berk Calli and others | CC BY 4.0 | items |
| [Poly Haven](https://polyhaven.com/license), [ambientCG](https://docs.ambientcg.com/license/) | | CC0 | items, materials |

Changes made to them: cut out, resized, turned, pasted into other pictures, put on meshes. Not taken: ZeroWaste and WaRP (their terms do not allow this use), AI Hub in Korea (needs an account).
