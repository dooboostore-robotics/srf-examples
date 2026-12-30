"""이 과제의 값: 상자째 오린 그림의 종류를 가리는 망. 명령에서 이름=값 으로 바꾼다 (epochs=1 batch=8)"""
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "object-detect"))
from cfg import BeltDetectorCfg  # noqa: E402  (srf_gym 의 자리도 알려 준다)


@dataclass
class SorterCfg(BeltDetectorCfg):
    name: str = "belt_sorter"
    side: int = 112                                              # 망에 들어가는 그림의 변
    wide: float = 1.25                                           # 쓸 때 오리는 변 = 상자의 긴 변의 이만큼
    channels: list = field(default_factory=lambda: [32, 64, 128, 256, 384])
    scale: list = field(default_factory=lambda: [1.05, 1.45])    # 배울 때의 wide: 찾은 상자는 정답과 조금 다르다
    shift: float = 0.08                                          # 배울 때 가운데가 어긋나는 몫
    epochs: int = 30
    batch: int = 256
    lr: float = 2e-3
    weight_decay: float = 0.02
    workers: int = 2
