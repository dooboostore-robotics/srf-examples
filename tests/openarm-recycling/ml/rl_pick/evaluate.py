"""rl_pick 채점: 세상마다 한 판. 집을 자리 (닿는 데를 격자로) 마다 든 비율을 그림으로 낸다."""
import torch
from srf_gym.evaluate import BaseEvaluation, summary, zero


class RlPickEvaluation(BaseEvaluation):
    fields = {"lifted": "들고 버팀", "dropped": "흔들다 놓침", "lost": "벨트에서 떨어뜨림", "time_out": "시간 초과", "grasped": "쥔 적 있음", "inside": "손끝에서 안쪽 mm", "hard": "세게 (30 N 넘게) 닿음", "bumped": "부딪힘 s", "seconds": "걸린 s"}
    headline = ("lifted",)
    main = ["Train/mean_reward", "evaluate/lifted", "evaluate/standing", "evaluate/lying", "evaluate/grasped", "Train/mean_episode_length", "Perf/total_fps"]
    baselines = {"zero": ("가만히", zero)}

    across, along = (0.15, 0.45), (-0.25, 0.85)  # 그림의 넓이 (m)

    def begin(self):
        env = self.env
        self.seconds, self.bumped = torch.zeros(env.num_envs, device=env.device), torch.zeros(env.num_envs, device=env.device)
        self.grasped = torch.zeros(env.num_envs, dtype=torch.bool, device=env.device)
        self.hard, self.inside = self.grasped.clone(), torch.zeros_like(self.seconds)
        self.at, self.standing, self.speed = env.first_at.clone(), env.items.standing.clone(), env.speed.clone()  # 끝난 세상은 새 판의 값으로 바뀐다
        self.kind = env.items.kind.clone()

    def measure(self, alive, going):
        env = self.env
        self.seconds += alive * self.env.dt
        self.bumped += going * self.env.bumped * self.env.dt
        self.grasped |= going & self.env.held
        self.inside = torch.where(going & env.picked, env.inside * 1000, self.inside)
        self.hard |= alive & (self.env.hardest > 30)

    def finish(self):
        return {"grasped": self.grasped, "hard": self.hard, "inside": self.inside, "bumped": self.bumped, "seconds": self.seconds}

    def groups(self):
        standing, onward = self.standing.cpu(), self.speed.cpu() > 0
        return {"모두": torch.ones_like(standing), "선 것": standing, "누운 것": ~standing, "멀어지는 벨트": onward, "다가오는 벨트": ~onward} | {name: self.kind.cpu() == i for i, name in enumerate(self.env.items.kinds)}

    def curves(self, result):
        parts = self.groups()
        return super().curves(result) | {f"evaluate/{name}": summary(result, parts[part])["lifted"] for name, part in (("standing", "선 것"), ("lying", "누운 것"))}

    def grid(self, result, across=4, along=11):
        """좌표를 준 때의 물건 자리마다 (든 비율, 판 수). 줄 = x (벨트의 폭), 칸 = y (벨트를 따라)"""
        lifted = result["lifted"]
        place = lambda value, span, count: ((value - span[0]) / (span[1] - span[0]) * count).long().clamp(0, count - 1)
        row, column = place(self.at[:, 0].cpu(), self.across, across), place(self.at[:, 1].cpu(), self.along, along)
        return [[(lifted[hit].mean().item() if hit.any() else float("nan"), int(hit.sum())) for c in range(along) for hit in [(row == r) & (column == c)]] for r in range(across)]

    def figures(self, result):
        rows = self.grid(result)
        step = (self.along[1] - self.along[0]) / len(rows[0])
        head = "".join(f"<th>{self.along[0] + (c + 0.5) * step:.2f}</th>" for c in range(len(rows[0])))
        wide = (self.across[1] - self.across[0]) / len(rows)
        body = "".join(f"<tr><th>{self.across[0] + (r + 0.5) * wide:.2f}</th>" + "".join(f'<td style="background:color-mix(in srgb, #2a78d6 {value * 100:.0f}%, transparent)">{value:.0%}<br><small>{count}</small></td>' for value, count in row) + "</tr>" for r, row in enumerate(rows))
        return [("좌표를 준 때의 물건 자리마다 든 비율 (가로 y = 벨트를 따라 m, 세로 x = 벨트의 폭 m, 작은 수 = 판)", f"<table><tr><th></th>{head}</tr>{body}</table>")]
