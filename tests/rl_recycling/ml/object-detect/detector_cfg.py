"""물체 검출기 학습의 값은 모두 여기. 명령에서 이름=값 으로 바꾼다 (epochs=1 batch=8). 실행마다 합쳐진 전체가 runs/<시각>/params/detector.yaml 에 남는다."""
import ast
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
RECYCLING = HERE.parents[1]                                     # tests/rl_recycling
OLD = HERE.parents[3] / "examples/recycling-ws/artifacts/data-maker/engines/engine-simulator-detector/sim_obb40k"  # 읽기만


@dataclass
class ObjectDetectCfg:
    name: str = "centernet_v1"                                  # 모델 폴더 이름 = 서버의 /detect/<이름>
    # ── 데이터 ──
    data: str = str(RECYCLING / "data-make/out/v1")             # train · val 을 여기서
    # 채점하는 묶음: 이름 → [폴더, 영상 경로의 앞머리]. old = obb_40k 를 잰 바로 그 묶음, real = 진짜 손목 사진 (학습에 안 쓴다)
    tests: dict = field(default_factory=lambda: {"new": [str(RECYCLING / "data-make/out/v1/test"), ""], "v2": [str(RECYCLING / "data-make/out/v2/test"), ""], "old": [str(OLD), "10_sim/"], "real": [str(HERE / "real/labels_bins.jsonl"), ""]})
    limit: int = 0                                              # 앞의 N 장만 (0 = 다). 끝까지 도는지 볼 때
    empty: float = 0.4                                          # 정답이 하나도 없는 장은 에폭마다 이만큼만 뽑는다 (배경은 금방 배운다)
    flip: float = 0.5                                           # 좌우 뒤집기 (태그가 보이면 안 한다: 거울상은 다른 번호다)
    jitter: float = 0.25                                        # 밝기 · 색마다의 배율을 1 ± 이만큼 (데이터에 이미 든 것 위에 조금 더)
    # ── 망 ── 입력 = 카메라 그대로 640 x 360: 줄이지 않아 먼 것이 덜 뭉개지고, 비율이 같아 각도가 안 틀어진다 (옛 것은 384 x 288)
    width: int = 640
    height: int = 360
    channels: list = field(default_factory=lambda: [32, 48, 96, 160, 224])  # /2 · /4 · /8 · /16 · /32
    deep: int = 3                                               # /32 의 블록 수. 하나면 보는 범위가 400 px 라 화면을 채운 물체의 크기를 못 잰다: 셋이면 655 px
    # ── 학습 ──
    epochs: int = 30
    batch: int = 32
    lr: float = 2e-3                                            # AdamW + OneCycle
    weight_decay: float = 1e-4
    ema: float = 0.999                                          # 가중치의 이동 평균. 채점 · 내보내기는 이것으로
    w_size: float = 5.0                                         # 크기 L1 (옛 것과 같다)
    w_giou: float = 2.0                                         # 상자 GIoU: L1 은 작은 물체의 어긋남을 거의 벌하지 않는다
    w_offset: float = 1.0
    w_angle: float = 2.0                                        # (cos 2θ, sin 2θ) 의 제곱 오차. 방향이 없는 것은 (0, 0) 으로 배워 길이가 곧 신뢰도 (L1 은 반 넘는 (0, 0) 에 끌려가 멈춘다)
    workers: int = 6
    val: int = 500                                              # 에폭마다 val 의 앞 N 장으로 채점 (가장 좋은 mAP50-95 가 best.pt)
    seed: int = 0
    device: str = "cuda"

    def save(self, run):
        (run / "params").mkdir(parents=True, exist_ok=True)
        (run / "params/detector.yaml").write_text(yaml.safe_dump(asdict(self), allow_unicode=True, sort_keys=False), encoding="utf-8")


def load_cfg(changes=(), run=None):
    """changes: 이름=값 들 · run: 지난 실행의 폴더 (그 params 에서 시작). 모르는 이름이나 다른 꼴이면 멈춘다."""
    cfg = ObjectDetectCfg(**(yaml.safe_load((Path(run) / "params/detector.yaml").read_text(encoding="utf-8")) if run else {}))
    kinds = {f.name: type(getattr(cfg, f.name)) for f in fields(cfg)}
    for change in changes:
        name, _, text = change.partition("=")
        if name not in kinds:
            raise SystemExit(f"모르는 값: {change} (있는 것: {', '.join(kinds)})")
        value = text if kinds[name] is str else ast.literal_eval(text)
        if kinds[name] is float and type(value) is int:
            value = float(value)
        if type(value) is not kinds[name]:
            raise SystemExit(f"{name} 은 {kinds[name].__name__} 이다: {text}")
        setattr(cfg, name, value)
    return cfg
