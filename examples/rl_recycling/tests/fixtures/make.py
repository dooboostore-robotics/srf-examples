#!/usr/bin/env python3
"""가짜 집기 정책 (15 → 5)을 만든다: 출력은 늘 0.1. nav/ 는 examples/rl_recycling/ml/rl_nav 가 내보낸 진짜 폴더 (100 iteration). onnx 가 있는 파이썬으로 (recycling-ws/tools/.venv)."""
import hashlib
from pathlib import Path

import numpy as np
import onnx
from onnx import TensorProto, helper, numpy_helper

SPECS = {
    "pick": (20.0, [("joint_position", 4, "rad"), ("gripper_position", 1, "m"), ("tip_to_grasp", 3, "m"), ("tip_pitch", 1, "rad"), ("object_age", 1, "s"), ("previous_action", 5, "")],
             [("joint_delta", 4, "rad"), ("finish", 1, "")]),
}


def fields(items):
    return "[" + ", ".join("{name: %s, size: %d%s}" % (n, s, ", unit: %s" % u if u else "") for n, s, u in items) + "]"


for task, (rate, observations, actions) in SPECS.items():
    n_in, n_out = sum(o[1] for o in observations), sum(a[1] for a in actions)
    graph = helper.make_graph(
        [helper.make_node("Gemm", ["observation", "w", "b"], ["action"])], task,
        [helper.make_tensor_value_info("observation", TensorProto.FLOAT, [1, n_in])], [helper.make_tensor_value_info("action", TensorProto.FLOAT, [1, n_out])],
        [numpy_helper.from_array(np.zeros((n_in, n_out), np.float32), "w"), numpy_helper.from_array(np.full(n_out, 0.1, np.float32), "b")])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid("", 17)])
    model.ir_version = 9
    onnx.checker.check_model(model)
    data = model.SerializeToString()
    folder = Path(__file__).parent / task
    folder.mkdir(exist_ok=True)
    (folder / "policy.onnx").write_bytes(data)
    (folder / "policy.yaml").write_text(
        "# 시험용 가짜 정책 (make.py)\nformat: 1\ntask: %s\nrate_hz: %s\nobservations: %s\nactions: %s\nnormalization: {inside_onnx: true}\nonnx_sha256: %s\n"
        % (task, rate, fields(observations), fields(actions), hashlib.sha256(data).hexdigest()))
