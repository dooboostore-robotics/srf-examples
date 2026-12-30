"""RlPickEnv — 벨트 옆 왼팔 하나가 준 자리의 물건으로 가서 쥐고 든다. teacher 의 환경: 정책이 시뮬의 정답을 본다.

행동 여덟: joint_rate 일곱 (관절 목표의 빠르기, 이 판의 한계에 대한 비), grip (0 보다 크면 벌리고, 아니면 닫는다). 한계 (limit) 는 판마다 다르고 정책이 본다: 진짜 팔의 느린 한계로도 같은 정책이 돈다.
"""
from pathlib import Path

import mujoco
import numpy as np
import torch
from srf_gym.articulation import Articulation
from srf_gym.common_terms import time_out
from srf_gym.control import VelocityProfile, approach
from srf_gym.envs.base_env import BaseEnv
from srf_gym.sensors import ContactSensor
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm, TerminationTerm
from srf_gym.world import CpuWorld, WarpWorld, load_model

from .command import RlPickCommand
from .item import ItemBody
from .kinematics import ArmKinematics, matrix
from .pick_items import PickItems
from .pregrasp import PreGrasp
from .reward import reached, reward_terms
from .scan import ScanBody, ScanSet
from .touch import ContactForce

ROBOT = "robot/openarm_left_"
ARM = [f"{ROBOT}joint{i}" for i in range(1, 8)]
FINGERS = [f"{ROBOT}finger_joint{i}" for i in (1, 2)]
SOLID = [f"{ROBOT}{part}" for part in ("link5", "link6", "link7", "hand", "camera_link", "camera_mount", "camera_body")]  # 부딪히는 팔: 손목 아래. 위쪽은 벨트에 안 닿는다
FINGER_BODIES = [f"{ROBOT}{side}_finger" for side in ("left", "right")]
SEEN_FINGERS = 2  # geom 의 묶음: 손목 카메라에 로봇 가운데 손가락만 보인다 (rl_pick_depth)
BELT, SIDES = "object_geom_0", ("static_geom_0", "static_geom_1", "static_geom_24", "static_geom_25")  # 벨트의 윗면 · 난간


def make_model(path, scans=None):
    """MJCF 를 읽고 (scans: 더할 ScanSet), 이 과제에서 닿을 일이 없는 모양은 부딪히지 않게 한다 (GPU 물리가 볼 짝이 줄어든다)."""
    model = load_model(path)
    if scans is not None:
        spec = mujoco.MjSpec.from_string(path.read_text().replace("    <default/>\n", "", 1))
        scans.add_to(spec)
        model, options = spec.compile(), model.opt
        model.opt.noslip_iterations = options.noslip_iterations
    items = {model.body(i).id for i in range(model.nbody) if model.body(i).name.startswith("item_")}
    keep = {model.geom(name).id for name in (BELT, *SIDES)} | {g for g in range(model.ngeom) if model.geom_bodyid[g] in items}
    bodies = {model.body(name).id for name in SOLID + FINGER_BODIES}
    for geom in range(model.ngeom):
        if geom not in keep and model.geom_bodyid[geom] not in bodies:
            model.geom_contype[geom] = model.geom_conaffinity[geom] = 0
        if model.body(model.geom_bodyid[geom]).name in FINGER_BODIES:
            model.geom_group[geom] = SEEN_FINGERS
    return model


class RlPickEnv(BaseEnv):
    folder = Path(__file__).resolve().parent

    def __init__(self, cfg):
        path = self.folder / cfg.scene.path
        scans = ScanSet(path / cfg.item.scans, cfg.item.scan_split) if cfg.item.scan_share > 0 else None
        model, fields = make_model(path / "world.xml", scans), (*ItemBody.fields, *(ScanBody.fields if scans else ()), "actuator_gainprm", "actuator_biasprm")
        world = CpuWorld(model, cfg.scene.num_envs, fields) if torch.device(cfg.device).type == "cpu" else WarpWorld(model, cfg.scene.num_envs, cfg.scene.contacts, cfg.scene.constraints, fields, cfg.device)
        super().__init__(cfg, world)
        device, n = self.device, self.num_envs
        start = np.loadtxt(path / "qpos0.txt")
        self.qpos0 = torch.tensor(np.r_[start, model.qpos0[len(start):]], dtype=torch.float, device=device)
        arm = Articulation.__new__(Articulation)  # 뿌리가 바닥에 고정된 로봇: 이름 → 번호만 쓴다
        arm.model = model
        self.arm_q, self.arm_v, self.arm_u = arm.joint_q(*ARM), arm.joint_v(*ARM), arm.actuators(*ARM)
        self.finger_q, self.finger_u = arm.joint_q(*FINGERS), arm.actuators(*FINGERS)
        self.belt_q, self.belt_v = arm.joint_q("line/belt/joint")[0], arm.joint_v("line/belt/joint")[0]
        self.command, self.items = RlPickCommand(cfg.command), PickItems(world, cfg.item, path / cfg.item.table, scans)
        self.tip_of = ArmKinematics(model, "robot/openarm_body_link0", f"{ROBOT}hand_tcp", device)
        base = ArmKinematics(model, "world", "robot/openarm_body_link0", device)(self.qpos0[None])
        self.base_at, self.base_frame = base[0][0], base[1][0]

        limits = torch.tensor(np.array([model.joint(name).range for name in ARM]).T, dtype=torch.float, device=device)
        self.lower, self.upper = limits[0] + cfg.robot.margin, limits[1] - cfg.robot.margin
        self.upper[5] = limits[1, 5] - cfg.robot.wrist
        self.pregrasp = PreGrasp(cfg.start.near, self.tip_of, self.qpos0, self.arm_q, self.lower, self.upper, cfg.start.pose, self.random) if cfg.start.near.share > 0 else None
        geoms = lambda test: torch.tensor([test(g) for g in range(model.ngeom)], device=device)
        solid = [bool(model.geom_contype[g] or model.geom_conaffinity[g]) for g in range(model.ngeom)]
        of = lambda names: {model.body(name).id for name in names}
        finger = [geoms(lambda g, b=model.body(name).id: solid[g] and model.geom_bodyid[g] == b) for name in FINGER_BODIES]
        wrist = geoms(lambda g: solid[g] and model.geom_bodyid[g] in of(SOLID))
        around = geoms(lambda g: g in {model.geom(name).id for name in (BELT, *SIDES)})
        item = geoms(lambda g: g in self.items.geoms)
        self.on_finger = [ContactSensor(world, one, item) for one in finger]
        self.wrist_on, self.finger_on = ContactSensor(world, wrist, around | item), ContactSensor(world, finger[0] | finger[1], around)
        self.knock = ContactForce(world, wrist | finger[0] | finger[1], around)  # 팔이 벨트 · 난간을 누르는 힘

        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.target, self.opening, self.told = zeros(7), zeros(), zeros(7)  # 관절 목표 · 손가락 목표 · 앞 걸음의 관절 목표
        self.rate, self.sent, self.slope = zeros(7), zeros(7), zeros(7)  # 목표의 빠르기 · 제어기가 시키는 자리와 그 빠르기
        self.goals, self.delay = zeros(cfg.action.delay[1] // cfg.ticks + 2, 7), zeros(dtype=torch.long)  # 보낸 목표들 (새것부터) · 늦는 틱
        self.motor = VelocityProfile(zeros(7), *cfg.robot.motor)
        self.gain = world.field("actuator_gainprm")[0, self.arm_u, 0].clone()
        self.bins = torch.tensor(cfg.carry.bins, device=device)
        self.carrying, self.picked, self.dropped = (zeros(dtype=torch.bool) for _ in range(3))
        self.carried_for, self.inside, self.swing, self.bin, self.passed = zeros(), zeros(), zeros(7), zeros(7), 0.0
        self.speed, self.at, self.start_z, self.start_yaw, self.hold = zeros(), zeros(2), zeros(), zeros(), zeros()
        self.held_for, self.level, self.progress = zeros(), zeros(), zeros()
        self.held = self.bumped = self.scraped = self.lifted = self.lost = zeros(dtype=torch.bool)
        self.touch, self.hardest, self.first_at = zeros(2), zeros(), zeros(3)
        self.limit = torch.ones(n, 1, device=device)  # rad/s: 이 판의 관절 빠르기 한계
        self.set_terms(
            actions=[ActionTerm("joint_rate", "", -1.0, 1.0, 7), ActionTerm("grip", "", -1.0, 1.0)],
            observations=self.observation_terms(),
            rewards=reward_terms(cfg.rewards),
            terminations=[
                TerminationTerm("lifted", lambda e: e.lifted),
                TerminationTerm("dropped", lambda e: e.dropped),
                TerminationTerm("lost", lambda e: e.lost),
                time_out(),
            ],
            events=[EventTerm("item", RlPickEnv.place_item), EventTerm("arm", RlPickEnv.place_arm)],
        )

    @staticmethod
    def own_terms():
        """로봇이 스스로 아는 것 (차례는 engine/policy/policy_reach.cpp 와 같다)"""
        term = ObservationTerm
        return [
            term("joint_position", 7, "rad", lambda e: e.joints),
            term("joint_velocity", 7, "rad/s", lambda e: e.world.qvel[:, e.arm_v]),
            term("joint_lead", 7, "rad", lambda e: e.target - e.joints),
            term("target_rate", 7, "rad/s", lambda e: e.rate),
            term("finger", 2, "m", lambda e: torch.stack([e.world.qpos[:, e.finger_q[0]], e.opening], 1)),
            term("previous_action", 8, "", lambda e: e.action / e.actions.high),
            term("tip", 3, "m", lambda e: e.tip),
            term("tip_frame", 6, "", lambda e: e.tip_frame[:, :, 1:].reshape(-1, 6)),
            term("belt_speed", 1, "m/s", lambda e: e.speed[:, None]),
            term("speed_limit", 1, "rad/s", lambda e: e.limit),
        ]

    @staticmethod
    def truth_terms():
        """정답: 로봇에서는 모른다 (차례는 simulator/policy/item_truth.cpp 와 같다)"""
        term = ObservationTerm
        return [
            term("item_from_tip", 3, "m", lambda e: e.item_in_hand),
            term("item_axes", 6, "", lambda e: e.axes_in_hand),
            term("item_at", 3, "m", lambda e: e.item_at),
            term("item_velocity", 6, "", lambda e: e.item_velocity),
            term("item_shape", 6, "", lambda e: torch.cat([e.items.half, e.items.mass[:, None], e.items.friction[:, None], e.items.boxy[:, None].float()], 1)),
            term("item_touch", 2, "", lambda e: e.touch),
            term("carried_for", 1, "s", lambda e: e.carried_for[:, None]),
            term("time_left", 1, "s", lambda e: (e.max_steps - e.steps)[:, None] * e.dt),
        ]

    def observation_terms(self):
        return {"policy": self.own_terms() + self.truth_terms()}

    def raw(self, world):
        return {"qpos": self.world.qpos[world].tolist(), "qvel": self.world.qvel[world].tolist()}

    # ── 새 판 ─────────────────────────────────────────────────

    def place_item(self, mask):
        """집을 자리에서 벨트를 거슬러 when 초 앞에 물건을 놓는다. 누운 둥근 것은 벨트 위에서 구르고 있다."""
        n, items = self.num_envs, self.items
        want = self.command.sample(n, self.random)
        items.draw(mask, self.random)
        speed, resting = want["speed"], items.resting
        self.near = torch.zeros(n, dtype=torch.bool, device=self.device)
        if self.pregrasp is not None:  # 몇은 물건이 손가락 사이에서 시작한다
            self.near_joints, there, yaw, fits = self.pregrasp.sample(resting, self.random)
            self.near = fits & ~items.beside & (self.uniform(0, 1) < torch.where(resting.oblong(), self.cfg.start.near.oblong, self.cfg.start.near.share))
            want["at"], want["yaw"] = torch.where(self.near[:, None], there, want["at"]), torch.where(self.near, yaw, want["yaw"])
            want["when"] = torch.where(self.near, 0.0, want["when"])
        self.new_qpos = self.qpos0.repeat(n, 1)
        self.new_qvel = torch.zeros_like(self.world.qvel)
        velocity = self._drift(resting, want["yaw"], speed)
        at = want["at"] - velocity * want["when"][:, None]
        height = self._lay(resting, want["yaw"], at, speed)
        # 옆의 것: 벨트를 따라 앞이나 뒤에, 손가락이 겨우 들어가는 틈부터
        yaw, ahead = self.uniform(-torch.pi, torch.pi), torch.where(self.uniform(0, 1) < 0.5, -1.0, 1.0)
        gap = resting.extent(want["yaw"])[:, 1] + items.other.extent(yaw)[:, 1] + self.uniform(*self.cfg.item.gap)
        self._lay(items.other, yaw, torch.stack([self.uniform(0.15, 0.45), at[:, 1] + ahead * gap], 1), speed, other=True)
        for value, new in ((self.speed, speed), (self.at, want["at"]), (self.start_yaw, want["yaw"]), (self.start_z, height), (self.hold, self.uniform(*self.cfg.hold_s))):
            value[mask] = new[mask]

    @staticmethod
    def _drift(resting, yaw, speed):
        """벨트 위에서 흘러가는 빠르기 (로봇 좌표 x · y). 누운 둥근 것은 구르느라 느리다: 속이 찬 원기둥은 폭의 방향으로 2/3 를 잃는다"""
        belt, axis = torch.stack([0 * speed, speed], 1), torch.stack([torch.cos(yaw), torch.sin(yaw)], 1)
        return belt - torch.where(resting.rolls[:, None], (belt - (belt * axis).sum(1, keepdim=True) * axis) * 2 / 3, 0.0)

    def _lay(self, resting, yaw, at, speed, other=False):
        """at (로봇의 x · y) 에 놓는다. 난간에 걸리면 안으로. 돌려주는 것: 가운데의 높이"""
        height, quat, _ = resting.resting(yaw)
        velocity = self._drift(resting, yaw, speed)
        slip = torch.stack([0 * speed, speed], 1) - velocity
        room = (0.165 - resting.extent(yaw)[:, 0]).clamp(min=0)
        across = torch.minimum(torch.maximum(at[:, 0], 0.30 - room), 0.30 + room)
        height = height + 0.44 + 0.0005  # 벨트의 윗면은 몸에서 0.44 m 위
        spin = torch.stack([slip[:, 1], -slip[:, 0], 0 * speed], 1) / resting.half[:, :1]  # 로봇 좌표. 닿은 자리가 벨트와 같이 간다
        spin = (matrix(quat).transpose(1, 2) @ spin[:, :, None])[:, :, 0]  # 자유 관절의 도는 빠르기는 물건 좌표다
        place = torch.stack([across, at[:, 1], height], 1) @ self.base_frame.T + self.base_at
        self.items.put(self.new_qpos, self.new_qvel, place, self._to_world(quat), torch.cat([velocity, 0 * speed[:, None]], 1) @ self.base_frame.T, spin, other)
        return height

    def _to_world(self, quat):
        w, z = torch.sqrt((1 + self.base_frame[0, 0]) / 2), torch.sqrt((1 - self.base_frame[0, 0]) / 2)  # 로봇은 위를 축으로만 돌아 서 있다 (+)
        a, b, c, d = quat.unbind(1)
        return torch.stack([w * a - z * d, w * b - z * c, w * c + z * b, w * d + z * a], 1)

    def place_arm(self, mask):
        cfg = self.cfg.start
        joints = torch.tensor(cfg.pose, device=self.device) + self.uniform(-cfg.spread, cfg.spread, 7)
        if cfg.ready:
            move = torch.tensor(cfg.ready, device=self.device) - torch.tensor(cfg.pose, device=self.device)
            joints += ((self.uniform(0, 1) < 0.5) & (self.speed < 0))[:, None] * move[torch.randint(len(move), (self.num_envs,), generator=self.random, device=self.device)]
        joints[:, 6] = torch.where(self.uniform(0, 1) < cfg.turned, self.lower[6] + (self.upper[6] - self.lower[6]) * self.uniform(0, 1), joints[:, 6])  # 한계 안에서 고르게: 자르면 반이 한계에 붙어 시작한다
        joints = joints.clamp(self.lower, self.upper)
        if self.pregrasp is not None:
            joints = torch.where(self.near[:, None], self.near_joints, joints)
        (low, high), ends = self.cfg.action.limit, self.uniform(0, 1)
        limit = torch.where(ends < 0.25, low, torch.where(ends > 0.6, high, self.uniform(low, high)))
        self.limit[mask] = limit[mask, None]
        self.new_qpos[:, self.arm_q] = joints
        self.new_qpos[:, self.finger_q] = self.cfg.robot.finger_open
        self.world.set_state(mask, self.new_qpos, self.new_qvel)
        self.world.ctrl[mask] = 0.0
        self.motor.reset(joints, mask)
        for value in (self.target, self.told, self.sent):
            value[mask] = joints[mask]
        self.goals[mask] = joints[mask, None]
        for value in (self.rate, self.slope, self.held_for, self.carried_for):
            value[mask] = 0.0
        self.carrying[mask] = False
        self.opening[mask] = self.cfg.robot.finger_open
        low, high = self.cfg.action.delay
        self.delay[mask] = torch.randint(low, high + 1, (self.num_envs,), generator=self.random, device=self.device)[mask]
        gain = self.gain * self.uniform(*self.cfg.action.gain, 1)
        for name, column, sign in (("actuator_gainprm", 0, 1), ("actuator_biasprm", 1, -1)):
            values = self.world.field(name)
            values[:, self.arm_u, column] = torch.where(mask[:, None], sign * gain, values[:, self.arm_u, column])
        for sensor in (*self.on_finger, self.wrist_on, self.finger_on):
            sensor.reset(mask)

    # ── 한 걸음 ───────────────────────────────────────────────

    @property
    def acceleration(self):
        """rad/s²: 이 판의 한계에 맞는 가속"""
        (low, high), (slow, quick) = self.cfg.action.limit, self.cfg.action.acceleration
        return slow + (quick - slow) * (self.limit - low) / (high - low)

    def step(self, raw):
        cfg, action = self.cfg.action, self.actions(raw)
        self.told, self.passed = self.target.clone(), self.dt
        self.carrying |= self.held_for >= self.hold
        want = torch.where(self.carrying[:, None], self._carry_rate(), action[:, :7] * cfg.speed * self.limit)
        stop = lambda room: torch.sqrt(2 * self.acceleration * room.clamp(min=0))  # 이 빠르기면 한계에서 딱 선다
        want = torch.minimum(torch.maximum(want, -stop(self.target - self.lower)), stop(self.upper - self.target))
        self.rate = approach(self.rate, want, self.acceleration * self.dt)
        ahead = (self.target + self.rate * self.dt).clamp(self.lower, self.upper)
        self.target = torch.minimum(torch.maximum(ahead, self.joints - cfg.max_lead), self.joints + cfg.max_lead)
        self.goals = torch.cat([self.target[:, None], self.goals[:, :-1]], 1)
        self.gripping = (action[:, 7] <= 0) | self.carrying
        self.hardest = torch.zeros_like(self.opening)  # 이 걸음에 가장 세게 누른 힘 (N)
        return super().step(raw)

    def _carry_rate(self):
        """규칙 집기가 통으로 갈 때의 빠르기"""
        cfg = self.cfg.carry
        left = torch.where((self.carried_for < cfg.turn)[:, None], self.swing, self.bin) - self.target
        return left.sign() * torch.minimum(torch.sqrt(2 * self.acceleration * left.abs()), cfg.speed * self.limit)

    def _send(self, tick):
        """제어기가 이 틱에 시키는 자리. 새 목표는 늦게 닿고, 거기까지 곧게 간다 (ArmGoals::step · JointTrajectoryController)"""
        cfg, ticks = self.cfg.action, self.cfg.ticks
        behind = self.delay - tick
        age = (behind.clamp(min=0) + ticks - 1) // ticks
        goal, fresh = self.goals[torch.arange(self.num_envs, device=self.device), age], (behind % ticks == 0)[:, None]
        joints = self.world.qpos[:, self.arm_q]
        seconds = ((goal - joints).abs().amax(1, keepdim=True) / (cfg.goal_speed * self.limit)).clamp(min=self.dt)
        self.slope = torch.where(fresh, (goal - self.sent) / seconds, self.slope)
        step, left = self.slope * self.tick_dt, goal - self.sent
        sent = self.sent + torch.where(left.abs() < step.abs(), left, step)
        part = (tick + 1) / ticks  # 통으로 가는 길은 처짐까지 셈해 미리 보낸다: 시킨 빠르기 그대로 간다
        sent = torch.where(self.carrying[:, None], self.told + part * (self.target - self.told), sent)
        self.sent = torch.minimum(torch.maximum(sent, joints - cfg.max_lead), joints + cfg.max_lead)
        return self.sent

    def apply_action(self, tick):
        self.world.ctrl[:, self.arm_u] = self.motor.step(self._send(tick), self.tick_dt)
        move = self.cfg.robot.finger_speed * self.tick_dt
        self.opening = torch.where(self.gripping, self.opening - move, self.opening + move).clamp(0.0, self.cfg.robot.finger_open)
        self.world.ctrl[:, self.finger_u] = self.opening[:, None]
        self.world.qpos[:, self.belt_q] = -self._belt_velocity() * self.tick_dt  # 이 틱의 끝에 제자리 (벨트 줄과 같다)
        self.world.qvel[:, self.belt_v] = self._belt_velocity()

    def after_tick(self):
        self.hardest = torch.maximum(self.hardest, self.knock.read())

    def _belt_velocity(self):
        return self.speed * self.base_frame[0, 1]  # 로봇의 +y 가 월드의 x 에서 얼마인가

    def update(self):
        q, v = self.world.qpos, self.world.qvel
        fresh = self.steps == 0
        self.joints = q[:, self.arm_q]
        self.tip, self.tip_frame = self.tip_of(q)
        place, turn = self.items.pose()
        moving, spin = self.items.velocity()
        self.item_at = (place - self.base_at) @ self.base_frame
        axes = self.base_frame.T @ turn  # 물건의 축들 (로봇 좌표)
        self.item_velocity = torch.cat([moving @ self.base_frame, (turn @ spin[:, :, None])[:, :, 0] @ self.base_frame / 10], 1)
        into = lambda value: (self.tip_frame.transpose(1, 2) @ value[:, :, None])[:, :, 0]
        in_hand = self.tip_frame.transpose(1, 2) @ axes
        self.item_in_hand = into(self.item_at - self.tip)
        self.axes_in_hand = torch.cat([in_hand[:, :, 2], in_hand[:, :, 0] * self.items.boxy[:, None]], 1)  # 둥근 것의 x 축은 뜻이 없다
        # 쥐는 줄: 가장 긴 축. 닫는 방향은 손에 들어가는 폭의 축과 나란해야 한다 (둥근 것은 긴 축과 직각이면 된다)
        half, boxy = self.items.half, self.items.boxy
        longest = torch.where(boxy, half.argmax(1), 2)
        axis = axes[torch.arange(self.num_envs, device=self.device), :, longest]
        reach = half.gather(1, longest[:, None])[:, 0]
        fits = in_hand[:, 1].abs() * (half <= self.cfg.item.widest / 2)
        self.crossing = torch.where(boxy, 1 - fits.amax(1), in_hand[:, 1, 2].abs())
        # 손 안의 한 점에서 물건의 축까지: 축 위 어디를 쥐어도 된다 (양 끝 2 cm 는 빼고)
        aim = self.tip - self.cfg.deep * self.tip_frame[:, :, 2]
        along = ((aim - self.item_at) * axis).sum(1).clamp(min=-(reach - 0.02).clamp(min=0), max=(reach - 0.02).clamp(min=0))
        away = self.item_at + along[:, None] * axis - aim
        self.distance = away.norm(dim=1)
        self.inside = self.cfg.deep - (away * self.tip_frame[:, :, 2]).sum(1)  # 손끝 (tcp) 보다 이만큼 (m) 손바닥 쪽
        self.down = (-self.tip_frame[:, 2, 2]).clamp(0, 1)
        self.first_at = torch.where(fresh[:, None], self.item_at, self.first_at)
        self.rise = torch.where(fresh, 0.0, self.item_at[:, 2] - self.start_z)
        self.touch = torch.stack([sensor.read().float() for sensor in self.on_finger], 1) * ~fresh[:, None]
        self.outside = torch.maximum(self.cfg.side[0] - self.tip[:, 1], self.tip[:, 1] - self.cfg.side[1]).clamp(min=0)  # 제 자리 밖으로 나간 만큼
        # 쥔 것: 두 손가락이 닿고, 물건이 그 사이에 있다. 손끝 둘을 물건 위에 얹은 것이나 비스듬히 낀 것은 아니다
        self.held = (self.touch.sum(1) == 2) & (self.distance < 0.05) & (self.inside > self.cfg.shallowest) & (self.crossing < self.cfg.crooked)
        self.bumped, self.scraped = self.wrist_on.read() & ~fresh, self.finger_on.read() & ~fresh
        passed, self.passed = self.passed, 0.0  # 되돌린 판이 있으면 한 걸음에 두 번 불린다: 시간은 한 번만 간다
        before = self.held_for
        self.held_for = torch.where(self.carrying, before, torch.where(self.held & (self.rise > self.cfg.lift), before + passed, 0.0 * before))
        self.picked = (before < self.hold) & (self.held_for >= self.hold)
        self.swing = torch.where(self.picked[:, None], (self.target + self.uniform(-1, 1, 7) * self.cfg.carry.swing).clamp(self.lower, self.upper), self.swing)
        self.bin = torch.where(self.picked[:, None], self.bins[torch.randint(len(self.bins), (self.num_envs,), generator=self.random, device=self.device)].clamp(self.lower, self.upper), self.bin)
        self.carried_for = self.carried_for + passed * self.carrying
        self.dropped = self.carrying & (self.distance > 0.08)
        self.lifted = self.carrying & ~self.dropped & (self.touch.sum(1) == 2) & (self.carried_for >= self.cfg.carry.seconds)
        self.lost = ~fresh & ~self.carrying & ((self.rise < -0.10) | ((self.item_at[:, 0] - 0.30).abs() > 0.25) | (self.item_at[:, 1].abs() > 1.2))
        level = reached(self)
        self.progress = torch.where(fresh | self.carrying, 0.0, level - self.level)
        self.level = level
