"""RlWalkEnv: walk straight on, over what stands there.

What the policy sees (389 values, 25 times a second). The order of the legs: FL FR RL RR
  command           1    m/s, forward. 0: it shall stand
  heading           1    rad, how far it is turned away from the way it shall go (to the left: more than 0)
  gravity           3    which way is down, in base_link (IMU)
  turning           3    rad/s (IMU)
  joint_position    16   rad
  joint_velocity    16   rad/s
  previous_action   16   rad, the joint targets it told last. At the beginning: those it stands with
  load              16   N m, what each motor pushes with, and which way (Present Current)
  board             2    A, what the left and the right OpenCR give
  heights           315  m, the floor against the plate, -0.45 to 0.20: 21 squares along, 15 across, 5 cm each. Nobody has seen it: -0.1235, as on the flat
What it does
  joint targets     16   rad. The motors go there as their own profile allows
"""
import math
from pathlib import Path

import mujoco
import numpy as np
import torch
from srf_gym.articulation import Articulation
from srf_gym.control import VelocityProfile
from srf_gym.envs.base_env import BaseEnv
from srf_gym.sensors import ContactSensor
from srf_gym.terms import ActionTerm, EventTerm, ObservationTerm, TerminationTerm
from srf_gym.common_terms import time_out

from .reward import reward_terms

LEGS = ("FL", "FR", "RL", "RR")
JOINTS = [f"{leg}_joint{i}" for leg in LEGS for i in (1, 2, 3, 4)]
FINGERS = [f"{leg}_gripper_{side}_joint" for leg in LEGS for side in ("left", "right")]
CLOSED = -0.010
PLATE = 0.1235                                                  # m, base_link over base_footprint
HIPS = [[0.064, 0.1], [0.064, -0.1], [-0.064, 0.1], [-0.064, -0.1]]  # m, link1 in base_link. The left ones look to the left
OUT, UP = 0.012, 0.0765                                         # m, from link1 to joint2
UPPER, FORE, HAND = (0.024, 0.128), 0.124, 0.1467               # m, joint2 to joint3 to joint4 to the tip
LINKS = ((0.16321, 0.0103, 0.1017), (0.15642, 0.0909), (0.17119, 0.0458))  # kg and m of link3, link4 and the hand: where their weight is, from the joint before
STEPS, BLOCKS, ROUNDS = 80, 16, 32                              # the steps of a pit, four sides each; blocks; pucks and as many bumps
BOXES = STEPS + 8 + BLOCKS                                      # the 8: sills in a pit, things on the flat. kBoxes and kRounds in world/export_world.cpp
LYING = BLOCKS + ROUNDS                                         # what lies about everywhere
HALF_DEEP = 0.25                                                # m, of a box: the rest of it is under the floor
VARIED = ("body_pos", "body_quat", "geom_size", "geom_rbound", "geom_aabb", "geom_friction", "body_mass", "actuator_gainprm", "actuator_biasprm")


def feet(q):
    """Joints (…, 4 legs, 4) → tips in base_link (…, 4, 3), and how they move with each joint (…, 4, 3, 4)"""
    yaw = q[..., 0] + q.new_tensor([1.0, -1.0, 1.0, -1.0]) * math.pi / 2
    a, b, c = q[..., 1], q[..., 1] + q[..., 2], q[..., 1] + q[..., 2] + q[..., 3]
    r3, z3 = HAND * torch.cos(c), -HAND * torch.sin(c)
    r2, z2 = r3 + FORE * torch.cos(b), z3 - FORE * torch.sin(b)
    r1, z1 = r2 + UPPER[0] * torch.cos(a) + UPPER[1] * torch.sin(a), z2 - UPPER[0] * torch.sin(a) + UPPER[1] * torch.cos(a)
    cos, sin = torch.cos(yaw), torch.sin(yaw)
    hips, side = q.new_tensor(HIPS), q.new_tensor([1.0, -1.0, 1.0, -1.0])
    tip = torch.stack([hips[:, 0] + r1 * cos, hips[:, 1] + side * OUT + r1 * sin, UP + z1], -1)
    none = torch.zeros_like(r1)
    moves = torch.stack([torch.stack([-r1 * sin, r1 * cos, none], -1)] + [torch.stack([z * cos, z * sin, -r], -1) for r, z in ((r1, z1), (r2, z2), (r3, z3))], -1)
    return tip, moves


def leg_weight(q):
    """N m, what the weight of a leg itself does to its joints (…, 4, 4), the body level"""
    a, b, c = q[..., 1], q[..., 1] + q[..., 2], q[..., 1] + q[..., 2] + q[..., 3]
    (m3, x3, z3), (m4, x4), (m5, x5) = LINKS
    elbow, wrist = UPPER[0] * torch.cos(a) + UPPER[1] * torch.sin(a), FORE * torch.cos(b)
    fore, hand = m4 * x4 * torch.cos(b), m5 * x5 * torch.cos(c)
    t3 = fore + hand + m5 * wrist
    return 9.81 * torch.stack([torch.zeros_like(a), t3 + (m4 + m5) * elbow + m3 * (x3 * torch.cos(a) + z3 * torch.sin(a)), t3, hand], -1)


def matrix(quat):
    """w x y z → (…, 3, 3)"""
    w, x, y, z = quat.unbind(-1)
    return torch.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1).view(*quat.shape[:-1], 3, 3)


class RlWalkEnv(BaseEnv):
    folder = Path(__file__).resolve().parent
    varied_fields = VARIED

    def __init__(self, cfg):
        super().__init__(cfg)
        m, device, n = self.world.model, self.device, self.num_envs
        body = Articulation(m, "base_footprint")
        self.root_q, self.root_v = body.root_q, body.root_v
        self.leg_q, self.leg_v, self.leg_u = body.joint_q(*JOINTS), body.joint_v(*JOINTS), body.actuators(*JOINTS)
        self.finger_u = body.actuators(*FINGERS)
        self.lower, self.upper = torch.tensor(np.array([m.joint(name).range for name in JOINTS]).T, dtype=torch.float, device=device)
        self.stand = self.qpos0[self.leg_q]
        self.plate = m.body("base_link").id
        self.box_bodies = [m.body(f"box_{i}").id for i in range(BOXES)]
        self.box_geoms = [int(m.body_geomadr[b]) for b in self.box_bodies]
        for i, geom in enumerate(self.box_geoms):  # only for the eye: every other step darker, what lies at the bottom orange
            m.geom_matid[geom], m.geom_rgba[geom] = -1, (0.30, 0.55, 0.35, 1) if i >= STEPS + 8 else (0.75, 0.38, 0.10, 1) if i >= STEPS else (0.48, 0.50, 0.54, 1) if i // 4 % 2 else (0.30, 0.36, 0.45, 1)
        self.round_bodies = [m.body(f"round_{i}").id for i in range(ROUNDS)]
        self.round_geoms = [int(m.body_geomadr[b]) for b in self.round_bodies]
        for i, geom in enumerate(self.round_geoms):
            m.geom_matid[geom], m.geom_rgba[geom] = -1, (0.15, 0.15, 0.17, 1) if i < ROUNDS // 2 else (0.70, 0.25, 0.25, 1)
        m.vis.headlight.ambient[:] = 0.35
        self.leg_bodies = torch.tensor(self.leg_u, device=device)

        names = [m.body(b).name for b in m.geom_bodyid]
        mask = lambda wanted: torch.tensor([bool(wanted(name)) for name in names], device=device)
        ground = mask(lambda name: name == "world" or name.startswith(("box_", "round_")))
        solid = torch.from_numpy((m.geom_contype != 0) | (m.geom_conaffinity != 0)).to(device)
        hands = [mask(lambda name: name.startswith(leg) and ("gripper" in name or name.endswith("link5"))) for leg in LEGS]
        self.feet_geoms = (torch.stack(hands).any(0) & solid).nonzero().flatten().tolist()
        self.on_ground = [ContactSensor(self.world, hand & solid, ground) for hand in hands]
        mine = ~ground & solid
        self.on_itself = ContactSensor(self.world, mine, mine)
        self.trunk_down = ContactSensor(self.world, mine & mask(lambda name: name[:3] not in ("FL_", "FR_", "RL_", "RR_")), ground)

        h = cfg.heights
        xs, ys = (torch.arange(low, high + 1e-6, h.square, device=device) for low, high in (h.ahead, h.aside))
        self.grid = torch.stack(torch.meshgrid(xs, ys, indexing="ij"), -1).view(-1, 2)
        zeros = lambda *shape, **kw: torch.zeros(n, *shape, device=device, **kw)
        self.default = {name: self.world.field(name)[0].clone() for name in VARIED}
        self.level = torch.randint(0, int(round(cfg.course.start_level * cfg.course.levels)) + 1, (n,), generator=self.random, device=device) if cfg.course.start_level < 1 else zeros(dtype=torch.long) + cfg.course.levels
        self.kind = torch.arange(n, device=device) % 4  # where in a pit this world begins. 3: a field
        self.boxes = zeros(BOXES, 6)  # x, y, yaw, half long, half wide, top
        self.rounds = zeros(ROUNDS, 4)  # x, y, radius, top
        self.rise = zeros(ROUNDS)       # m, a bump: from the floor under it to its top
        self.pit = zeros(2)           # x of its middle, yaw
        self.edges = zeros(2 * cfg.course.steps) + 1e3  # m, from the middle to each step
        self.tops = zeros(2 * cfg.course.steps)         # m, how high each is over the bottom
        self.ends = zeros(2)          # m, where each of the two things ends
        self.begins, self.start = zeros(dtype=torch.long) - 1, zeros()  # where in the pit it begins (0 rim, 1 landing, 2 bottom; 3: a field, -1: things), and how high that is
        self.command, self.delay, self.stiffness, self.shift = zeros() + 0.1, zeros(dtype=torch.long), zeros() + 1.0, zeros(2)
        self.drift = zeros()
        self.told = zeros(7, 16)      # what the boards were told in the last 70 ms, the newest first
        self.sent = zeros(16)         # what the protection lets through of the targets
        self.plan = VelocityProfile(zeros(16), *cfg.robot.profile)  # where the protection thinks that the motors are on their way
        self.ctrl = zeros(16)
        self.motor = VelocityProfile(zeros(16), *cfg.robot.profile)
        self.passed, self.newly_passed = zeros(dtype=torch.long), zeros()
        self.over, self.tip_before, self.fresh = zeros(), zeros(4, 3), zeros(dtype=torch.bool)
        self.way, self.asked = zeros(), zeros()  # m, how far it came, and how far it was told to

        reach = torch.tensor(cfg.action.reach).repeat(4)
        noise, self.seen = cfg.noise, {}
        def seen(name, size, unit, value, sigma=0.0):
            def read(e):
                e.seen[name] = value(e) + e.normal(sigma, size) if sigma else value(e)
                return e.seen[name]
            return ObservationTerm(name, size, unit, read)

        self.set_terms(
            actions=[ActionTerm(name, "rad", float(at - far), float(at + far)) for name, at, far in zip(JOINTS, self.stand.cpu(), reach)],
            observations={
                "policy": [
                    seen("command", 1, "m/s", lambda e: e.command[:, None]),
                    seen("heading", 1, "rad", lambda e: e.heading[:, None], noise.heading),
                    seen("gravity", 3, "", lambda e: e.down, noise.gravity),
                    seen("turning", 3, "rad/s", lambda e: e.turning, noise.turning),
                    seen("joint_position", 16, "rad", lambda e: e.joints, noise.joint),
                    seen("joint_velocity", 16, "rad/s", lambda e: e.speeds, noise.joint_speed),
                    seen("previous_action", 16, "rad", lambda e: torch.where((e.steps > 0)[:, None], e.action, e.stand)),
                    seen("load", 16, "N m", lambda e: e.load, noise.load),
                    seen("board", 2, "A", lambda e: e.board),
                    seen("heights", len(self.grid), "m", lambda e: e.heights(noisy=True)),
                ],
                "critic": [  # only while it learns: the truth
                    ObservationTerm("velocity", 3, "m/s", lambda e: e.velocity),
                    ObservationTerm("grounded", 4, "", lambda e: e.grounded.float()),
                    ObservationTerm("foot_force", 12, "N", lambda e: e.foot_force.flatten(1)),
                    ObservationTerm("stray", 1, "m", lambda e: e.place[:, 1:2]),
                    ObservationTerm("motors", 2, "", lambda e: torch.stack([e.stiffness, e.delay.float()], 1)),
                    ObservationTerm("true_heights", len(self.grid), "m", lambda e: e.heights(noisy=False)),
                ],
            },
            rewards=reward_terms(cfg.rewards),
            terminations=[
                TerminationTerm("fallen", lambda e: e.fallen),
                TerminationTerm("board_dead", lambda e: e.board_dead),
                TerminationTerm("arrived", lambda e: e.arrived, truncated=True),
                time_out(),
            ],
            events=[EventTerm("course", RlWalkEnv.lay), EventTerm("body", RlWalkEnv.place_body)],
        )

    # ---- the course

    def between(self, limits, *shape):
        return self.uniform(limits[0], limits[1], *shape)

    def lay(self, mask):
        """Harder when it got over something, easier when it came less than half as far as it was told, or had the time for the first flight and did not get over it. At the top: anywhere again, so it does not forget. Then a new course"""
        c, n = self.cfg.course, self.num_envs
        if c.start_level < 1:
            over, short = self.passed > 0, (self.way < self.asked / 2) | (self.asked > self.ends[:, 0] + 0.5)
            self.level = (self.level + (mask & self.fresh & over).long() - (mask & self.fresh & ~over & short).long()).clamp(min=0)
            self.level = torch.where(self.level > c.levels, torch.randint(0, c.levels + 1, (n,), generator=self.random, device=self.device), self.level)
        self.fresh |= mask
        hard = self.level.float() / c.levels * self.uniform(0.7, 1.0)
        things, things_ends = self.things(hard)
        pit, edges, tops, steps, sills, blocks, rounds, rise, ends, begins, start = self.dig(hard)
        flat = self.uniform(0, 1) >= c.pit
        pick = lambda new, old: torch.where(mask.view(-1, *[1] * (old.dim() - 1)), new, old)
        either = lambda on_flat, in_pit: torch.where(flat.view(-1, *[1] * (in_pit.dim() - 1)), on_flat, in_pit)
        self.pit, self.edges, self.tops = pick(pit, self.pit), pick(edges, self.edges), pick(either(0 * tops, tops), self.tops)
        self.boxes = pick(torch.cat([either(self.nothing(n, STEPS), steps), either(things, sills), either(self.nothing(n, BLOCKS), blocks)], 1), self.boxes)
        self.rounds, self.rise = pick(either(rounds.new_tensor([0.0, 0.0, 0.1, -1.0]).expand_as(rounds), rounds), self.rounds), pick(rise, self.rise)
        self.ends, self.begins, self.start = pick(either(things_ends, ends), self.ends), pick(either(-1 + 0 * begins, begins), self.begins), pick(either(0 * start, start), self.start)
        self.write_boxes()

    def nothing(self, *shape):
        boxes = torch.zeros(*shape, 6, device=self.device)
        boxes[..., 3:5], boxes[..., 5] = 0.1, -1.0
        return boxes

    def dig(self, hard):
        """The bottom of the pit is the floor, and each step is four boxes around it that reach out to the rim. It begins on the rim, on the landing of the way down or on the bottom, and has two flights before it.
        Every fourth world is a field: no steps, and everything that lies about is on its way"""
        c, n, count, every = self.cfg.course, self.num_envs, self.cfg.course.steps, torch.arange(self.num_envs, device=self.device)
        landing, half, yaw = self.between(c.landing), self.between(c.bottom), self.uniform(-c.turned, c.turned)
        treads, tops = self.between(c.tread)[:, None] * self.between(c.uneven, 2 * count), (hard[:, None] * c.step * self.between(c.uneven, 2 * count)).cumsum(1)
        treads[:, count - 1] = landing
        edges = half[:, None] + treads.cumsum(1) - treads
        rim, room = edges[:, -1] + 1.6, 0.45                                     # m. room: from the middle of the chameleon to the edge behind it
        field = self.kind == 3
        begins = self.kind % 3
        bottom = torch.where(self.uniform(0, 1) < c.near, self.between(c.first) + 0.2 - half, half - room)
        middle = torch.stack([edges[:, -1] + room, edges[:, count] - room, bottom], 1)[every, begins] / yaw.cos()
        flats = torch.stack([-edges[:, count], -half, edges[:, count - 1], edges[:, -1]], 1)  # where it is flat again: landing, bottom, landing, rim
        ends = torch.stack([flats[every, begins], flats[every, begins + 1]], 1) / yaw.cos()[:, None] + middle[:, None] + 0.3 * yaw.abs().sin()[:, None]

        def place(x, y):
            return middle[:, None] + yaw.cos()[:, None] * x - yaw.sin()[:, None] * y, yaw.sin()[:, None] * x + yaw.cos()[:, None] * y

        steps = self.nothing(n, 2 * count, 4)
        out = (rim[:, None] + edges) / 2
        for side in range(4):
            x, y = out * round(math.cos(side * math.pi / 2)), out * round(math.sin(side * math.pi / 2))
            steps[:, :, side, 0], steps[:, :, side, 1] = place(x, y)
            steps[:, :, side, 2] = yaw[:, None] + side * math.pi / 2
        steps[..., 3], steps[..., 4], steps[..., 5] = ((rim[:, None] - edges) / 2)[..., None], rim[:, None, None], tops[..., None]

        sills = self.nothing(n, 8)
        some = sills[:, :c.sills]
        along = -half[:, None] + 1.35 + self.uniform(0, 1, c.sills) * (2 * half[:, None] - 1.85)
        some[..., 0], some[..., 1] = place(along, self.uniform(-0.6, 0.6, c.sills))
        some[..., 2], some[..., 3], some[..., 4] = yaw[:, None] + self.uniform(-0.6, 0.6, c.sills), self.uniform(0.015, 0.05, c.sills), self.uniform(0.3, 0.8, c.sills)
        some[..., 5] = torch.where((along + middle[:, None]).abs() < 0.8, -1.0, (hard * c.sill)[:, None] * self.uniform(0.3, 1.0, c.sills))  # none under it
        start = torch.stack([tops[:, -1], tops[:, count - 1], 0 * half], 1)[every, begins]

        wide = self.between(c.lying_wide, LYING, 2)                              # m. Half of it lies on the bottom, the rest on the two landings
        where, free = torch.arange(LYING, device=self.device) % 4, landing[:, None] / 2 - c.lying_wide[1] - 0.02
        x = self.uniform(-1, 1, LYING) * torch.where(where < 2, half[:, None] - c.lying_wide[1] - 0.02, free)
        x = x + (where - 2.5).sign() * (where >= 2) * (edges[:, count - 1] + landing / 2)[:, None]
        x, y = place(x, self.uniform(-0.55, 0.55, LYING))
        x = torch.where(field[:, None], 0.5 + (torch.arange(LYING, device=self.device) * 7 % LYING + self.uniform(0, 1, LYING)) / LYING * (c.field - 0.5), x)
        y = torch.where(field[:, None], self.uniform(-0.45, 0.45, LYING), y)
        rise = (hard * c.lying)[:, None] * self.uniform(0.3, 1.0, LYING)
        under = torch.where((where >= 2) & ~field[:, None], tops[:, count - 1:count], 0.0)
        top = torch.where((x.abs() < 0.5) | (rise < 0.002), -1.0, under + rise)  # none under it
        blocks = torch.stack([x, y, self.uniform(-math.pi, math.pi, LYING), wide[..., 0], wide[..., 1], top], -1)[:, :BLOCKS]
        rounds = torch.stack([x, y, wide[..., 0], top], -1)[:, BLOCKS:]

        none = lambda of: torch.where(field.view(-1, *[1] * (of.dim() - 1)), 0.0, of)
        flat_ends = torch.tensor([c.field / 2, c.field], device=self.device)
        steps, sills = (torch.where(field[:, None, None], self.nothing(1, 1), of) for of in (steps.flatten(1, 2), sills))
        return none(torch.stack([middle, yaw], 1)), edges, none(tops), steps, sills, blocks, rounds, rise[:, BLOCKS:], torch.where(field[:, None], flat_ends, ends), self.kind.clone(), none(start)

    def things(self, hard):
        c, n = self.cfg.course, self.num_envs
        boxes, ends, at = self.nothing(n, 8), torch.zeros(n, 2, device=self.device), self.between(c.first)
        for part in range(2):
            kind = torch.randint(0, 4, (n,), generator=self.random, device=self.device)
            things, long = self.nothing(4, n, 4), torch.zeros(4, n, device=self.device)
            put = lambda k, slot, *values: [things[k, :, slot, i].copy_(torch.as_tensor(value, device=self.device).expand(n)) for i, value in enumerate(values)]
            thick, slant = self.uniform(0.03, 0.12), self.uniform(-0.25, 0.25)
            long[0] = thick + 2 * slant.abs().sin()
            put(0, 0, long[0] / 2, 0.0, slant, thick / 2, 1.0, hard * c.rail)
            long[1] = 0.55
            for slot in range(4):
                put(1, slot, 0.05 + 0.15 * slot, self.uniform(-0.35, 0.35), self.uniform(-0.6, 0.6), 0.05, 0.10, hard * c.bricks)
            slant = self.uniform(-0.5, 0.5)
            long[2] = 0.06 + 0.9 * slant.abs().sin()
            put(2, 0, long[2] / 2, self.uniform(-0.15, 0.15), slant, 0.03, 0.45, hard * c.plank)
            long[3] = self.uniform(0.5, 1.0)
            put(3, 0, long[3] / 2, 0.0, 0.0, long[3] / 2, 1.0, hard * c.platform)
            every = torch.arange(n, device=self.device)
            chosen = things[kind, every]
            chosen[..., 0] += at[:, None]
            boxes[:, 4 * part:4 * part + 4] = chosen
            ends[:, part] = at + long[kind, every]
            at = ends[:, part] + self.between(c.gap)
        return boxes, ends

    def write_boxes(self):
        b, n = self.boxes, self.num_envs
        size = torch.stack([b[..., 3], b[..., 4], torch.full_like(b[..., 3], HALF_DEEP)], -1)
        sunk = torch.where(b[..., 5] > 0.001, b[..., 5], -0.01)  # as high as the floor: below it, or a picture shows both at once
        self.world.field("body_pos")[:, self.box_bodies] = torch.stack([b[..., 0], b[..., 1], sunk - HALF_DEEP], -1)
        self.world.field("body_quat")[:, self.box_bodies] = torch.stack([(b[..., 2] / 2).cos(), 0 * b[..., 2], 0 * b[..., 2], (b[..., 2] / 2).sin()], -1)
        self.world.field("geom_size")[:, self.box_geoms] = size
        self.world.field("geom_rbound")[:, self.box_geoms] = size.norm(dim=-1)
        around = self.world.field("geom_aabb").view(n, -1, 6)
        around[:, self.box_geoms] = torch.cat([torch.zeros_like(size), size], -1)
        r, half = self.rounds, ROUNDS // 2
        deep = torch.cat([torch.full_like(self.rise[:, :half], HALF_DEEP), self.rise[:, half:].clamp(min=0.001)], 1)  # a bump is the upper half of an ellipsoid
        size = torch.cat([torch.stack([r[:, :half, 2], deep[:, :half], 0 * deep[:, :half]], -1), torch.stack([r[:, half:, 2], r[:, half:, 2], deep[:, half:]], -1)], 1)
        self.world.field("body_pos")[:, self.round_bodies] = torch.stack([r[..., 0], r[..., 1], r[..., 3] - deep], -1)
        self.world.field("geom_size")[:, self.round_geoms] = size
        bounds = torch.stack([r[..., 2], r[..., 2], deep], -1)
        self.world.field("geom_rbound")[:, self.round_geoms] = bounds.norm(dim=-1)
        around[:, self.round_geoms] = torch.cat([torch.zeros_like(bounds), bounds], -1)

    def floor(self, points, more=0.0):
        """How high it is at (worlds, points, 2). more: m, each thing so much bigger to all sides"""
        b, r, half = self.boxes[:, None, STEPS:], self.rounds[:, None], ROUNDS // 2
        dx, dy = points[..., None, 0] - b[..., 0], points[..., None, 1] - b[..., 1]
        cos, sin = torch.cos(b[..., 2]), torch.sin(b[..., 2])
        inside = ((cos * dx + sin * dy).abs() <= b[..., 3] + more) & ((cos * dy - sin * dx).abs() <= b[..., 4] + more)
        things = torch.where(inside, b[..., 5], 0.0).amax(2).clamp(min=0.0)
        away = ((points[..., None, :] - r[..., :2]).norm(dim=-1) - more).clamp(min=0.0) / r[..., 2]  # 1: at its side
        high = torch.cat([r[..., :half, 3].expand_as(away[..., :half]), r[..., half:, 3] - self.rise[:, None, half:] * (1 - (1 - away[..., half:] ** 2).clamp(min=0.0).sqrt())], -1)
        things = torch.maximum(things, torch.where(away <= 1, high, 0.0).amax(2))
        x, yaw = self.pit[:, None].unbind(2)
        dx, dy = points[..., 0] - x, points[..., 1]
        out = torch.maximum((yaw.cos() * dx + yaw.sin() * dy).abs(), (yaw.cos() * dy - yaw.sin() * dx).abs())
        return torch.maximum(things, torch.nn.functional.pad(self.tops, (1, 0)).gather(1, torch.searchsorted(self.edges, out + more)))

    def squares(self):
        """Where the squares of the heights are in the world (worlds, 315, 2)"""
        cos, sin = torch.cos(self.heading)[:, None], torch.sin(self.heading)[:, None]
        x, y = self.grid.unbind(1)
        return self.place[:, None, :2] + torch.stack([cos * x - sin * y, sin * x + cos * y], -1)

    def heights(self, noisy):
        """What nobody has seen counts as flat. Higher or lower than it can go tells it nothing more"""
        at, half, (low, high) = self.squares(), self.cfg.heights.square / 2, self.cfg.heights.between
        if not noisy:
            return (self.floor(at, half) - self.place[:, 2:3]).clamp(low, high)
        late = self.drift[:, None] * (self.cfg.heights.ahead[1] - self.grid[:, 0])  # m, since the camera saw that square
        ahead = torch.stack([self.heading.cos(), self.heading.sin()], -1)
        out = (self.floor(at + self.shift[:, None] + late[..., None] * ahead[:, None], half) - self.place[:, 2:3]).clamp(low, high) + self.normal(self.cfg.noise.height, len(self.grid))
        return torch.where(self.uniform(0, 1, len(self.grid)) < self.cfg.noise.unseen, -PLATE, out)

    # ---- the chameleon

    def tell(self, mask):
        c = self.cfg.command
        self.command = torch.where(mask, torch.where(self.uniform(0, 1) < c.stand, 0.0, self.between(c.speed)), self.command)

    def place_body(self, mask):
        """It stands before the course, a little beside the line and a little turned. Its floor, weight and motors are other ones each time"""
        v, n = self.cfg.noise, self.num_envs
        qpos = self.qpos0.repeat(n, 1)
        yaw = self.uniform(-self.cfg.command.turned, self.cfg.command.turned)
        qpos[:, self.root_q] = self.uniform(-0.05, 0.05)
        qpos[:, self.root_q + 1] = self.uniform(-0.08, 0.08)
        qpos[:, self.root_q + 2] += self.start + 0.002
        qpos[:, self.root_q + 3:self.root_q + 7] = torch.stack([(yaw / 2).cos(), 0 * yaw, 0 * yaw, (yaw / 2).sin()], 1)
        pick = lambda new, old: torch.where(mask.view(-1, *[1] * (old.dim() - 1)), new, old)
        self.tell(mask)
        self.asked[mask] = 0.0
        self.stiffness = pick(self.between(v.motor), self.stiffness)
        self.delay, self.shift = pick((self.between(v.delay) / self.tick_dt).round().long(), self.delay), pick(self.uniform(-v.shift, v.shift, 2), self.shift)
        self.drift = pick(self.uniform(0.0, v.drift), self.drift)
        friction, mass = self.world.field("geom_friction"), self.world.field("body_mass")
        friction[:, self.feet_geoms, 0] = pick(self.between(v.friction), friction[:, self.feet_geoms[0], 0])[:, None]
        mass[:, self.plate] = pick(self.default["body_mass"][self.plate] + self.between(v.mass), mass[:, self.plate])
        self.world.field("actuator_gainprm").view(n, self.world.model.nu, -1)[:, self.leg_u, 0] = (self.cfg.robot.stiffness * self.stiffness)[:, None]
        self.world.field("actuator_biasprm").view(n, self.world.model.nu, -1)[:, self.leg_u, 1] = -(self.cfg.robot.stiffness * self.stiffness)[:, None]
        self.world.set_state(mask, qpos, torch.zeros_like(self.world.qvel))
        self.world.ctrl[mask] = 0.0
        self.world.ctrl[:, self.finger_u] = CLOSED
        stand = self.stand.expand(n, -1)
        self.motor.reset(stand, mask), self.plan.reset(stand, mask)
        self.told[mask], self.ctrl[mask], self.sent[mask] = self.stand, self.stand, self.stand
        self.world.ctrl[:, self.leg_u] = self.ctrl
        self.passed[mask], self.newly_passed[mask], self.over[mask] = 0, 0.0, 0.0
        for sensor in (*self.on_ground, self.on_itself, self.trunk_down):
            sensor.reset(mask)
        self.tip_before[mask] = float("nan")

    def apply_action(self, tick):
        if tick % self.cfg.protect == 0:
            self.sent = self.ease(self.action.clamp(self.lower, self.upper))
        self.told = torch.cat([self.sent[:, None], self.told[:, :-1]], 1)
        late = self.told[torch.arange(self.num_envs, device=self.device), self.delay]
        self.ctrl = self.motor.step(late, self.tick_dt).clone()
        self.world.ctrl[:, self.leg_u] = self.ctrl

    def ease(self, told):
        """Legs::ease in engine/hardware/legs.cpp, which stays behind the policy: a board that would give more than 3.6 A in the next three cycles gets only a part of the way. 1: as told, 0: it stays at the targets it has, -1: back to where the motors are
        ponytail: seven parts, there it halves the way until it is exact to 1/128; and steps of 5 ms, there 2"""
        r, step, cycle = self.cfg.robot, 0.005, round(self.cfg.protect * self.tick_dt / 0.005)
        q, v, load = self.world.qpos[:, self.leg_q], self.world.qvel[:, self.leg_v], self.loads()
        parts = told.new_tensor([1.0, 0.75, 0.5, 0.25, 0.0, -0.5, -1.0]).view(-1, 1, 1)
        ways = torch.where(parts >= 0, self.sent + parts * (told - self.sent), q + (1 + parts) * (self.sent - q))
        still = v.abs() < 0.2                                                                    # it may be blocked: then it pushes by all that is left to the target
        held = self.amperes((r.stiffness * (ways - q)).clamp(-r.torque, r.torque), 0.0)
        plan = VelocityProfile(self.plan.position.expand_as(ways), *r.profile)
        plan.rate = self.plan.rate.expand_as(ways)
        place, speed, most = q, v, 0.0
        for _ in range(3):
            for _ in range(cycle):
                push = (r.stiffness * (plan.step(ways, step) - place) - r.damping * speed).clamp(-r.torque, r.torque)
                speed = speed + (push - load) / 0.01 * step                                      # kLegInertia in amperes.hpp
                place = place + speed * step
            most = torch.maximum(self.sides(torch.where(still, held, self.amperes(push, speed))), torch.as_tensor(most))
        fits = most <= self.cfg.rewards.board_limit                                              # (parts, worlds, boards)
        fits[-1] = True
        best = fits.int().argmax(0)[:, [0, 1, 0, 1]].repeat_interleave(4, 1)                     # the first that fits. FL and RL: left
        out = ways.gather(0, best[None])[0]
        for _ in range(cycle):
            self.plan.step(out, step)
        return out

    def after_tick(self):
        over = self.boards(self.loads()).amax(1) > self.cfg.board_off[0]
        self.over = torch.where(over, self.over + self.tick_dt, 0.0)

    def loads(self, ctrl=None):
        q, v = self.world.qpos[:, self.leg_q], self.world.qvel[:, self.leg_v]
        r = self.cfg.robot
        return (r.stiffness * self.stiffness[:, None] * ((self.ctrl if ctrl is None else ctrl) - q) - r.damping * v).clamp(-r.torque, r.torque)

    def amperes(self, load, speed):
        """As in engine/hardware/amperes.hpp"""
        current = load / 1.8
        return (current * (5.2 * current + 1.8 * speed) / 12.0).clamp(min=0)

    def sides(self, each):
        """A, of the left and the right board"""
        each = each.unflatten(-1, (4, 4)).sum(-1)
        return self.cfg.robot.idle + torch.stack([each[..., 0] + each[..., 2], each[..., 1] + each[..., 3]], -1)

    def boards(self, load):
        return self.sides(self.amperes(load, self.world.qvel[:, self.leg_v]))

    def update(self):
        q, v, r = self.world.qpos, self.world.qvel, self.root_q
        turn = matrix(q[:, r + 3:r + 7])
        self.joints, self.speeds = q[:, self.leg_q], v[:, self.leg_v]
        self.place = q[:, r:r + 3] + PLATE * turn[:, :, 2]  # base_link
        self.way = self.place[:, 0]
        self.velocity, self.turning = v[:, self.root_v:self.root_v + 3], v[:, self.root_v + 3:self.root_v + 6]
        self.down, self.heading = -turn[:, 2], torch.atan2(turn[:, 1, 0], turn[:, 0, 0])
        self.load = self.loads()
        self.board = self.boards(self.load)
        legs = self.joints.view(-1, 4, 4)
        tip, moves = feet(legs)
        self.tips = self.place[:, None] + tip @ turn.transpose(1, 2)
        square = moves @ moves.transpose(-1, -2) + 1e-4 * torch.eye(3, device=self.device)
        self.foot_force = (torch.linalg.solve(square, moves @ (self.load.view(-1, 4, 4) + leg_weight(legs))[..., None])[..., 0] @ turn.transpose(1, 2)).clamp(-60, 60)  # N, on the floor
        self.foot_speed = torch.nan_to_num((self.tips - self.tip_before)[..., :2].norm(dim=2) / self.dt)
        self.tip_before = self.tips.clone()
        self.grounded = torch.stack([sensor.read() for sensor in self.on_ground], 1)
        self.self_touch = self.on_itself.read()
        self.fallen = (turn[:, 2, 2] < math.cos(self.cfg.tilt)) | self.trunk_down.read()
        self.board_dead = self.over >= self.cfg.board_off[1]
        done = (self.tips[..., 0].amin(1)[:, None] > self.ends + 0.02).sum(1)
        self.newly_passed = (done - self.passed).clamp(min=0).float()
        self.passed = torch.maximum(self.passed, done)
        self.asked += self.command * self.dt
        self.tell(self.uniform(0, 1) < self.dt / self.cfg.command.every)
        self.arrived = self.tips[..., 0].amin(1) > self.ends[:, 1] + 0.1

    def camera(self, world):
        camera = mujoco.MjvCamera()
        camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = self.place[world].tolist(), 1.7, 50, -25
        return camera

    def raw(self, world):
        """What the chameleon knows (one world), as engine/walk/learned_walk.hpp takes it"""
        out = {name: value[world].tolist() for name, value in self.seen.items() if name != "gravity"}
        x, y, z = self.seen["gravity"][world].tolist()
        return out | {"roll": math.atan2(-y, -z), "pitch": math.asin(max(-1.0, min(1.0, x / math.sqrt(x * x + y * y + z * z))))}
