"""망과 손실은 srf_gym.detect 의 것 (다른 검출기와 같이 쓴다)."""
from srf_gym.detect.loss import giou, loss  # noqa: F401
from srf_gym.detect.net import STRIDE, Net  # noqa: F401
