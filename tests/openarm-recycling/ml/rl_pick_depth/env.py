"""RlPickDepthEnv — RlPickEnv 의 판을 정답 없이: 로봇이 아는 것 + 준 좌표 (벨트의 빠르기로 옮겨 간다) + 손목 카메라의 뎁스."""
import torch
from srf_gym.terms import ObservationTerm

from rl_pick.env import ROBOT, SEEN_FINGERS, RlPickEnv
from rl_pick.kinematics import ArmKinematics
from rl_pick.scan import ScanBody

from .wrist_eye import WristEye

CAMERA = f"{ROBOT}camera_link"


class RlPickDepthEnv(RlPickEnv):
    def __init__(self, cfg):
        super().__init__(cfg)
        self.eye = WristEye(self.world, CAMERA, cfg.eye, (0, SEEN_FINGERS))
        self.eye_of = ArmKinematics(self.world.model, "world", CAMERA, self.device)
        self.image, self.error, self.looked = torch.zeros(self.num_envs, *self.eye.size, device=self.device), torch.zeros(self.num_envs, 3, device=self.device), 0

    def observation_terms(self):
        term, eye = ObservationTerm, self.cfg.eye
        return {
            "policy": self.own_terms() + [
                term("place_from_tip", 3, "m", lambda e: (e.tip_frame.transpose(1, 2) @ (e.place - e.tip)[:, :, None])[:, :, 0]),
                term("place", 3, "m", lambda e: e.place),
                term("camera_side", 1, "", lambda e: e.eye.other_side[:, None].float()),
                term("time_left", 1, "s", lambda e: (e.max_steps - e.steps)[:, None] * e.dt),
            ],
            "depth": [term("wrist_depth", (1, eye.height, eye.width), "", lambda e: e.image)],
            "teacher": self.own_terms() + self.truth_terms(),
        }

    @property
    def place(self):
        """준 좌표: 처음 본 자리에서 벨트와 함께 흘러간다. 물건이 구르거나 밀린 것은 모른다"""
        given = self.first_at + self.error
        return torch.stack([given[:, 0], given[:, 1] + self.speed * self.steps * self.dt, given[:, 2]], 1)

    def place_arm(self, mask):
        super().place_arm(mask)
        error = self.uniform(-1, 1, 3) * torch.tensor(self.cfg.place_error, device=self.device)
        self.error[mask] = error[mask]
        self.eye.reset(mask, self.random)

    def update(self):
        stepped = self.passed > 0  # 되돌린 뒤에 한 번 더 불릴 때는 다시 안 본다
        super().update()
        if self.cfg.eye.blind:
            return
        self.looked += stepped
        if stepped and self.looked % self.cfg.eye.every == 0:
            self.image = self.look()
        self.image[self.steps == 0] = 0.0  # 새 판의 첫 영상은 아직 안 왔다

    def look(self):
        """지금 손목 카메라가 보는 것"""
        scans = [body for body in self.items.bodies if isinstance(body, ScanBody)]
        for body in scans:
            body.show(self.items.scan, True)
        at, frame = self.eye_of(self.world.qpos)
        image = self.eye.look(frame, at, *self.items.pose(), self.items.half, self.random)
        for body in scans:
            body.show(self.items.scan, False)
        return image
