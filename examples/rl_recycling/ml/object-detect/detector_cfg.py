"""물체 검출기 학습의 값: 망 · 학습의 값은 srf_gym.detect.cfg, 이 과제의 것만 여기. 명령에서 이름=값 으로 바꾼다 (epochs=1 batch=8). 실행마다 합쳐진 전체가 runs/<시각>/params/detector.yaml 에 남는다."""
import sys
from dataclasses import dataclass, field
from pathlib import Path

from data import CLASSES

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[3] / "libs/srf-gym/src"))  # 채점은 srf-gym 의 venv 가 아닌 파이썬으로도 돈다
from srf_gym.detect.cfg import DetectorCfg  # noqa: E402

RECYCLING = HERE.parents[1]                                     # examples/rl_recycling
OLD = HERE.parents[3] / "examples/recycling-ws/artifacts/data-maker/engines/engine-simulator-detector/sim_obb40k"  # 읽기만


@dataclass
class ObjectDetectCfg(DetectorCfg):
    name: str = "centernet_v1"                                  # 모델 폴더 이름 = 서버의 /detect/<이름>
    # ── 데이터 ──
    data: str = str(RECYCLING / "data-make/out/v1")             # train · val 을 여기서
    classes: list = field(default_factory=lambda: list(CLASSES))
    one_way: list = field(default_factory=lambda: [name for name in CLASSES if name.startswith("tag/")])  # 거울상은 다른 번호다
    # 채점하는 묶음: 이름 → [폴더, 영상 경로의 앞머리]. old = obb_40k 를 잰 바로 그 묶음, real = 진짜 손목 사진 (학습에 안 쓴다)
    tests: dict = field(default_factory=lambda: {"new": [str(RECYCLING / "data-make/out/v1/test"), ""], "v2": [str(RECYCLING / "data-make/out/v2/test"), ""], "old": [str(OLD), "10_sim/"], "real": [str(HERE / "real/labels_bins.jsonl"), ""]})


load_cfg = ObjectDetectCfg.load
