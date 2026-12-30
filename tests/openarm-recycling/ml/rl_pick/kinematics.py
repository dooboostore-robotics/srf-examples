"""ArmKinematics — 관절값 → 손끝의 자세 (여러 세상을 한꺼번에). MJCF 의 몸과 관절을 그대로 따라간다."""
import torch


def matrix(quat):
    """쿼터니언 (w x y z) → 회전 행렬."""
    w, x, y, z = quat.unbind(-1)
    return torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).view(*quat.shape[:-1], 3, 3)


def turn(axis, angle):
    """axis (3,) 둘레로 angle (…,) 만큼."""
    half = angle[..., None] / 2
    return matrix(torch.cat([torch.cos(half), torch.sin(half) * axis], -1))


class ArmKinematics:
    def __init__(self, model, base, tip, device):
        """base · tip: 몸의 이름. 답은 base 의 좌표다."""
        tensor = lambda value: torch.tensor(value, dtype=torch.float, device=device)
        body, last, self.links = model.body(tip).id, model.body(base).id, []
        while body != last:
            joint = int(model.body_jntadr[body])
            moving = joint >= 0
            self.links.append((tensor(model.body_pos[body]), matrix(tensor(model.body_quat[body])),
                               (int(model.jnt_qposadr[joint]), tensor(model.jnt_axis[joint]), float(model.qpos0[model.jnt_qposadr[joint]])) if moving else None))
            body = int(model.body_parentid[body])
        self.links.reverse()

    def __call__(self, qpos):
        """(자리 (세상, 3), 방향 (세상, 3, 3))"""
        at, frame = qpos.new_zeros(len(qpos), 3), torch.eye(3, device=qpos.device).expand(len(qpos), 3, 3)
        for position, rotation, joint in self.links:
            at, frame = at + frame @ position, frame @ rotation
            if joint is not None:
                place, axis, zero = joint
                frame = frame @ turn(axis, qpos[:, place] - zero)
        return at, frame
