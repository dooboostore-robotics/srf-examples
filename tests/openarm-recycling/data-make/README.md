English · [한국어](README_KO.md)

# data-make — training pictures for the belt detector

Draws the belt of the recycling plant as the cameras of an OpenArm robot see it, with the answers: what each thing is (metal, paper, carton, plastic, film, glass, styrofoam or other), where it is, and which way it lies. Training is in [../ml/object-detect](../ml/object-detect).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
python make.py config/data.yaml --config ../artifacts/app.yaml                          # all of it. If it stopped, call it again and it goes on from there
python make.py config/data.yaml --config ../artifacts/app.yaml --out /tmp/d --count 24   # 24 pictures of each set, to look at
ctest --test-dir build && python -m unittest discover -s tests
```

The URDF and the meshes of the arm are not in this repository. As for the simulator of the belt line, `../make-config.sh` writes where they are into `artifacts/app.yaml`. Python needs numpy, opencv, pillow and PyYAML.

What comes out: `out/v5/<set>/{images/*.jpg, masks/*.png, labels.jsonl}` and `sample_<set>.jpg` with the answers drawn in. A mask has the size of its picture: the value n is thing number n in `objects` (counted from 1), 0 is everything else. It is not put in git.

| Set | Pictures | What it asks |
|---|---|---|
| `train` | 64 000 | to learn from |
| `val` | 1 000 | to pick the best epoch: items that are in no other set |
| `test` | 2 000 | new scenes, items drawn by the same rules |
| `test_new` | 1 000 | items never seen, at least three of every class ([../configs/objects/new](../configs/objects/new)), made by another program (`make.py` there) with other prints |

The sets have different seeds, and `make.py` stops if they overlap or if an item file of `val` or `test_new` is also used in `train`. `train` draws cans, bottles and packs of any size within a range, so for those `test_new` asks about another size, print, lid and dents, not about an unknown shape. Crumpled paper, bags, gloves and the like come from other formulas there. Sizes within 3 mm of an item of `val` or `test_new` are drawn again (`avoid` in items.yaml; `make.py` stops if one is missing there). The only check that owes nothing to this generator is real photos.

`val` has its own items because a `val` made like `train` does not notice when the network only learns `train` by heart: in the first training it still rose while the score on real photos fell.

| File | What it does |
|---|---|
| `config/data.yaml` | The numbers of this folder: how many, dropping, surfaces, light, arm poses, how far the cameras are off, sensor, JPEG |
| [`../configs`](../configs) `items.yaml` · `line.yaml` | Items, height of the belt, lenses and links of the cameras: the same files as the simulator |
| [`../simulator`](../simulator) | Items, prints, loading the world, how an item is put down, the robot as drawn, a camera on a link. The same classes (`belt_world`) the simulator of the belt line uses |
| `src/scene` | `SceneMaker` chooses a scene: takes the world of the belt line (`../configs/simulator/worlds/line.yaml`), changes how wide the belt is, where the robots stand (`Stance`) and its surfaces, puts a wall and things on the far side and drops the items on the belt with physics. `BeltScene` is the one moment a camera sees |
| `src/robot` · `src/camera` | Poses the two arms · aims one of the three cameras and draws |
| `src/output` | Writes the picture and its line in `labels.jsonl` |
| `belt_pictures.py` · `label_check.py` · `sheet.py` | Calls the generator for each piece · checks every label · draws the sample sheet. Splitting the work and the camera look are in `srf_gym.synthetic` |

- **Cameras**: 60 % chest (D455), 20 % each wrist (D405). One of the two robots on either side of the belt looks. All of them keep the angle of the URDF.
- **Where the robot will stand is not decided yet**, so every scene draws it: stand height 0.42 to 0.82 m, up to 0.15 m nearer to the belt or further away than now, belt 0.3 to 0.6 m wide. The label says it (`scene.raised` m above 0.42, `scene.distance` m from the middle of the belt, `scene.belt_width`). Low and near a narrow belt the chest camera sees more of the frame than of the belt: such pictures stay in.
- **Eight classes. Cans and bottles come most often**: metal and plastic are drawn three times as often as each other class (`share`), and most of them are cans and bottles, because those are what the arms pick most. With a fifth of the cans and bottles the detector found clearly fewer of them. Most items are shapes made up from numbers (`shapes` in `../configs/items.yaml`), new for every item; some are the object files of the simulator. See all of them, one row per class: `./build/item_lineup ../configs/items.yaml --config ../artifacts/app.yaml --out items.png` (`--items test_new` for the unseen ones).
- **Easily confused things lie side by side** in 35 % of the scenes (`drop.pairs`): a green soju bottle and a green PET bottle, a white bag and crumpled paper, a foam tray and a white plastic one.
- **New shapes matter more than new prints.** The first network learned from 9 can and bottle files and 13 prints and found 99 % of the cans it knew but only 64 % of new ones in full view; most of the others it called PET.
- **All classes get their prints from the same place**, so a print says nothing about the class. No brands.
- **The material and the shape have to say the class**, so they must be visible: the metal shows a little through the print of a can (`sheen`; much of it looks like clear plastic), foam has thick walls and beads, paper is matt, film shines and wrinkles, many boxes have open flaps and many drink packs a cap or a straw.
- **Crushed is not a class**, only a field of the label. How often a shape is crushed is written with the shape; glass and foam never are. Bottles get at most 35 % shorter: flatter ones look like a can.
- **A class for the rest (`other`)**: gloves, rags, wooden chopsticks, batteries. Without it the network would have to call them something they are not.
- **`visible_ratio` is the visible part of the whole thing**: what something else hides and what the edge of the picture cuts off both count. Below 0.3 a thing is not taught, and not called background either.
- **The belt frame, the wall and the floor change their colours** from scene to scene.
- **The same seed gives the same pictures** (on the same computer with the same program).
- **Same camera as the belt line**: `../build/same_view` draws one moment of the simulator with the camera of the simulator and with the camera of this folder and counts the pixels that differ. Before anything is randomised there are none.

Speed on a laptop (RTX 5060 Laptop, 24 threads) that was busy with other work: 9.5 pictures a second with 6 generators (44 000 in 77 minutes). Each generator takes about 0.5 GB of GPU memory: fewer beside a training (`--jobs 2`).

Not there: people's hands, liquid in bottles, wet or dirty belts, broken glass, soft things that sag over others (every item is stiff), items larger than about 25 cm.
