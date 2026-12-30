"""이 과제의 값. 망 · 학습의 값과 까닭은 srf_gym.detect.cfg 에. 명령에서 이름=값 으로 바꾼다 (epochs=1 batch=8)."""
import sys
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path += [str(HERE.parents[3] / "libs/srf-gym"), str(HERE.parents[3] / "examples/rl_recycling/object-detector-server")]  # 뒤의 것: 서버와 같은 풀기 (detector.py)
from labels import MIN_RATIO  # noqa: E402
from srf_gym.detect.cfg import DetectorCfg  # noqa: E402


@dataclass
class BeltDetectorCfg(DetectorCfg):
    name: str = "belt_v5"
    data: str = str(HERE.parents[1] / "data-make/out/v5")
    classes: list = field(default_factory=lambda: ["metal", "paper", "carton", "plastic", "film", "glass", "styrofoam", "other"])  # 순서는 데이터 (configs/items.yaml 의 kinds) 와 같다. 찌그러짐은 종류가 아니다 (정답의 칸으로만 남는다)
    val: int = 2000
    start: str = ""  # 우리가 배운 체크포인트 (best.pt) 의 가중치에서 시작한다. 비면 처음부터
    # 첫 망은 진짜 사진에서 배울수록 나빠졌다: 시뮬레이터의 모습을 외웠다. 사진은 그림보다 밝고 (평균 0.44, v3 의 그림 0.36) 색이 옅고 잡음이 많다. 범위는 거기까지 닿게 잡은 어림이고 아직 배워 보지 않았다
    zoom: list = field(default_factory=lambda: [0.6, 1.6])
    patches: int = 4
    gamma: list = field(default_factory=lambda: [0.55, 1.2])
    hue: float = 0.04  # 색은 재질의 표시다 (크라프트 · 알루미늄 · 유리): 많이 돌리지 않는다
    saturation: list = field(default_factory=lambda: [0.35, 1.2])
    blur: float = 1.5
    noise: float = 0.04
    min_visible: float = MIN_RATIO
