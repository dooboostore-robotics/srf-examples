"""rl_nav 채점: 장면마다 한 판. 꼼수 (제자리 · 빙빙 돌기 · 질러가기) 와 진짜 모터에 못 쓸 명령 (끝 값만 오가기) 도 센다."""
import html

import torch
from srf_gym.evaluate import BaseEvaluation, random, summary, zero
from srf_gym.report import Measure

FIELDS = {  # 글은 lang/
    "arrive": Measure(1, "%"),
    "contact": Measure(-1, "%"),
    "time_out": Measure(-1, "%"),
    "progress": Measure(1, "%"),
    "still": Measure(-1, "%"),
    "turns": Measure(-1, "turns"),
    "detour": Measure(-1, "times"),
    "jump": Measure(0, "%"),
    "seconds": Measure(-1, "s"),
    "edge": Measure(-1, "%"),
    "change_v": Measure(-1, "m/s"),
    "change_w": Measure(-1, "rad/s"),
    "accel_v": Measure(-1, "m/s²"),
    "accel_w": Measure(-1, "rad/s²"),
    "replans": Measure(-1, "count"),
    "waited": Measure(-1, "s"),
}


def pursuit(env):
    """견줄 상대: 가장 단순한 길 따라가기 (pure pursuit). 상자를 모른다."""
    def act(obs):
        x, y = env.ahead[:, 0].unbind(1)
        near = env.goal_seen.norm(dim=1) < 0.12
        bearing = torch.where(near, env.yaw_seen, torch.atan2(y, x))
        v = torch.where((bearing.abs() > 0.6) | near, 0.0, 0.2)
        w = torch.where(v > 0, v * 2 * y / (x * x + y * y).clamp(min=1e-3), 1.5 * bearing)
        middle, half = (env.actions.high + env.actions.low) / 2, (env.actions.high - env.actions.low) / 2
        return (torch.stack([v, w], 1) - middle) / half
    return act


def figure(env, track, result, count=6):
    """장면을 위에서 본 그림: 벽 · 상자 · 계획기가 낸 길 · 로봇이 간 자취."""
    m, size, out = env.world.model, 150, []
    point = lambda x, y: f"{x * size:.1f},{(2.0 - y) * size:.1f}"
    def box(x, y, yaw, hx, hy, style):
        c, s = float(torch.cos(torch.tensor(yaw))), float(torch.sin(torch.tensor(yaw)))
        return f'<polygon points="{" ".join(point(x + c * a - s * b, y + s * a + c * b) for a, b in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)))}" {style}/>'
    walls = ""
    for g in range(m.ngeom):
        if m.geom_bodyid[g] == 0 and m.geom_type[g] == 6:  # 고정된 상자 모양 = 벽 · 기둥 · 통
            q = m.geom_quat[g]
            walls += box(*m.geom_pos[g][:2], 2 * float(torch.atan2(torch.tensor(q[3]), torch.tensor(q[0]))), *m.geom_size[g][:2], 'fill="var(--ink-2)"')
    for i in range(min(count, env.num_envs)):
        scene = i  # 평가 환경은 세상 i 가 장면 i
        boxes = "".join(box(*b, 0.1025, 0.035, 'fill="var(--grid)" stroke="var(--ink-2)"') for b in env.command.boxes[scene].tolist() if b[0] < 4)
        path = " ".join(point(*p) for p in env.command.path[scene, : env.command.last[scene] + 1].tolist())
        way = " ".join(point(*p) for p in track[i].tolist())
        start, goal = env.command.start[scene].tolist(), env.command.goal[scene].tolist()
        end = next((FIELDS[name].title for name in ("arrive", "contact", "time_out") if result[name][i]), "")
        sx, sy = point(*start[:2]).split(",")
        gx, gy = point(*goal[:2]).split(",")
        out.append(f'<figure><figcaption>씨 {int(env.command.seed[scene])}: {html.escape(end)}</figcaption><svg viewBox="0 0 {2.4 * size:.0f} {2 * size}" role="img" aria-label="주행 자취">{walls}{boxes}'
                   f'<polyline points="{path}" fill="none" stroke="var(--series-2)" stroke-width="2" stroke-dasharray="5 4"/><polyline points="{way}" fill="none" stroke="var(--series-1)" stroke-width="2"/>'
                   f'<circle cx="{sx}" cy="{sy}" r="4" fill="var(--series-1)"/><circle cx="{gx}" cy="{gy}" r="{0.2 * size:.0f}" fill="none" stroke="var(--series-2)"/></svg></figure>')
    key = '<p><svg viewBox="0 0 28 8" style="display:inline-block;width:28px"><line x1="0" x2="28" y1="4" y2="4" stroke="var(--series-1)" stroke-width="2"/></svg> 로봇이 간 자취 (점 = 시작) &nbsp; <svg viewBox="0 0 28 8" style="display:inline-block;width:28px"><line x1="0" x2="28" y1="4" y2="4" stroke="var(--series-2)" stroke-width="2" stroke-dasharray="5 4"/></svg> 계획기가 낸 길 (원 = 도착으로 치는 자리)</p>'
    return key + "<div class='grid'>" + "".join(out) + "</div>"


class RlNavEvaluation(BaseEvaluation):
    fields = FIELDS
    headline = ("arrive", "contact")
    main = ["Train/mean_reward", "evaluate/arrive", "evaluate/contact", "evaluate/progress", "evaluate/still", "evaluate/turns", "Train/mean_episode_length", "Policy/mean_std", "Perf/total_fps"]
    baselines = {"zero": zero, "random": random, "pursuit": pursuit}

    def begin(self):
        env, n = self.env, self.env.num_envs
        zeros = lambda *shape: torch.zeros(n, *shape, device=env.device)
        self.still, self.turned, self.moved, self.seconds, self.jumped, self.edge, self.replans, self.waited = (zeros() for _ in range(8))
        self.change, self.accel, self.velocity = zeros(2), zeros(2), env.velocity.clone()
        self.middle, self.half = (env.actions.high + env.actions.low) / 2, (env.actions.high - env.actions.low) / 2
        self.fastest = 2 * env.actions.high[0] * env.dt  # 한 걸음에 이보다 더 나아갔으면 길을 건너뛴 것이다
        self.lengths = (env.command.path[:, 1:] - env.command.path[:, :-1]).norm(dim=2).sum(1)[env.scene]
        self.start = self.progress = env.passed + env.progress
        self.track = [env.position.clone()]

    def measure(self, alive, going):
        env = self.env
        v, w = env.velocity.unbind(1)
        self.still += going & (v.abs() < 0.01)
        self.turned += going * w.abs() * env.dt / (2 * torch.pi)
        self.moved += going * v.abs() * env.dt
        self.jumped += going * (env.advance - self.fastest).clamp(min=0)
        self.seconds += alive * env.dt
        self.edge += going * ((env.action - self.middle).abs() > 0.95 * self.half).float().mean(1)
        self.change += going[:, None] * (env.action - env.previous).abs()
        self.accel += going[:, None] * (env.velocity - self.velocity).abs() / env.dt
        self.velocity = env.velocity.clone()
        self.progress = torch.where(going, env.passed + env.progress, self.progress)
        self.replans = torch.where(going, env.replans, self.replans)
        self.waited += going * env.waiting * env.dt
        self.track.append(torch.where(going[:, None], env.position, self.track[-1]))

    def finish(self):
        steps = (self.seconds / self.env.dt - 1).clamp(min=1)  # 끝난 걸음은 뺐다
        return {
            "progress": (self.progress - self.start) / self.lengths, "still": self.still * self.env.dt / self.seconds, "turns": self.turned, "detour": self.moved / self.lengths,
            "jump": self.jumped / self.lengths, "seconds": self.seconds, "edge": self.edge / steps,
            "change_v": self.change[:, 0] / steps, "change_w": self.change[:, 1] / steps, "accel_v": self.accel[:, 0] / steps, "accel_w": self.accel[:, 1] / steps,
            "replans": self.replans, "waited": self.waited,
        }

    def groups(self):
        return {**super().groups(), "blocked": self.env.command.blocked[self.env.scene].cpu()}

    def curves(self, result):
        hard = summary(result, self.groups()["blocked"])
        return super().curves(result) | {f"evaluate/blocked_{name}": hard[name] for name in ("arrive", "contact")}

    def figures(self, result):
        return [("위에서 본 주행", figure(self.env, torch.stack(self.track, 1).cpu(), result))]
