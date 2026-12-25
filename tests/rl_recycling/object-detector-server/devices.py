"""onnxruntime 을 CUDA 로 돌리고, 없으면 CPU 로 내려간다. recycling-ws/ml/common/devices.py 에서 쓰는 것만 옮겼다."""
import ctypes
import sys
from pathlib import Path

CHOICES = ["auto", "cuda", "cpu"]


def use_cuda12_onnxruntime():
    """venv 옆에 .ort-cuda12 (CUDA 12 용 onnxruntime-gpu) 가 있으면 그것을 쓴다. onnxruntime 을 import 하기 전에 부른다.

    기본 onnxruntime-gpu 는 CUDA 13 을 찾는데 venv 의 torch 가 가져온 것은 12 라 CUDA 제공자가 못 만들어진다.
    그래서 12 용 빌드를 앞에 두고, 같은 venv 의 nvidia/*/lib 를 미리 올린다 (preload_dlls 는 lib 하위 폴더를 못 찾는다).
    """
    target = Path(sys.prefix).parent / ".ort-cuda12"
    if not (target / "onnxruntime").is_dir():
        return
    sys.path.insert(0, str(target))
    for site in sys.path:
        nvidia = Path(site) / "nvidia"
        if nvidia.is_dir():
            for name in ("cuda_runtime", "cuda_nvrtc", "nvjitlink", "cublas", "cufft", "curand", "cusparse", "cusolver", "cudnn"):  # 의존 순서
                for so in sorted((nvidia / name / "lib").glob("lib*.so.[0-9]*")):
                    try:
                        ctypes.CDLL(str(so), mode=ctypes.RTLD_GLOBAL)
                    except OSError:
                        pass  # 못 올리면 CUDA 제공자가 안 만들어질 뿐이다 (CPU 로 내려간다)
            break


def ort_providers(device="auto"):
    import onnxruntime as ort
    if device == "cpu" or "CUDAExecutionProvider" not in ort.get_available_providers():
        return ["CPUExecutionProvider"]
    # 기본 (크기를 2 배씩 미리 잡기 · 가장 빠른 합성곱 찾기) 은 GPU 메모리를 많이 잡는다
    return [("CUDAExecutionProvider", {"arena_extend_strategy": "kSameAsRequested", "cudnn_conv_algo_search": "HEURISTIC"}), "CPUExecutionProvider"]


def session_options(threads):
    import onnxruntime as ort
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.add_session_config_entry("session.intra_op.allow_spinning", "0")  # 일이 없을 때 CPU 를 돌리지 않는다
    return options


use_cuda12_onnxruntime()
