"""How good it is: one course for each world, as high as it gets."""
from pathlib import Path

import mujoco
import torch
from srf_gym.evaluate import BaseEvaluation, random, summary


def stand(env):
    return lambda obs: torch.zeros(env.num_envs, env.actions.size, device=env.device)


def show(env, renderer, camera, across=4):
    """The worlds as they are now, side by side in one picture of MuJoCo"""
    model, option, scene = env.world.model, mujoco.MjvOption(), renderer.scene
    for i, data in enumerate(env.world.data):
        for name, value in env.world.used.items():
            getattr(model, name)[:] = value[i]
        mujoco.mj_kinematics(model, data), mujoco.mj_comPos(model, data), mujoco.mj_camlight(model, data)
        first = scene.ngeom if i else 0
        if i == 0:
            mujoco.mjv_updateScene(model, data, option, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
        else:
            mujoco.mjv_addGeoms(model, data, option, mujoco.MjvPerturb(), mujoco.mjtCatBit.mjCAT_DYNAMIC, scene)
            mujoco.mjv_addGeoms(model, data, option, mujoco.MjvPerturb(), mujoco.mjtCatBit.mjCAT_STATIC, scene)
        for geom in scene.geoms[first:scene.ngeom]:
            if geom.type != mujoco.mjtGeom.mjGEOM_PLANE:
                geom.pos[0] += i // across * 24.0 - float(env.pit[i, 0])  # the middles of the pits beside each other
                geom.pos[1] -= i % across * 24.0
            elif i:
                geom.pos[2] -= 50.0  # one floor is enough: in the same place their light adds up
    return renderer.render()


def picture(env):
    from PIL import Image

    env.reset()
    for _ in range(25):
        env.step(torch.zeros(env.num_envs, env.actions.size))
    env.world.model.vis.global_.offwidth, env.world.model.vis.global_.offheight = 1920, 1080
    env.world.model.vis.map.shadowclip, env.world.model.vis.quality.shadowsize = 4.0, 8192
    out = Path(__file__).parent / "runs"
    out.mkdir(exist_ok=True)
    with mujoco.Renderer(env.world.model, 1080, 1920, max_geom=50000) as renderer:
        x, _ = env.place[1, :2].tolist()
        for name, at, distance, azimuth, elevation in (("worlds", (0.0, 0.0, -1.0), 24.0, 62, -38), ("near", (x - env.pit[1, 0].item(), -24.0, env.start[1].item()), 4.5, 40, -25)):
            camera = mujoco.MjvCamera()
            camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = at, distance, azimuth, elevation
            Image.fromarray(show(env, renderer, camera)).save(out / f"{name}.png")
            print(out / f"{name}.png")


class RlWalkEvaluation(BaseEvaluation):
    fields = {"passed": "over both", "things": "things it got over", "fallen": "fell", "board_dead": "board went off", "way": "how far m", "ampere": "most A of a board", "slipped": "feet slid m", "stood": "stood still though told to walk"}
    headline = ("passed",)
    main = ["Train/mean_reward", "evaluate/passed", "evaluate/things", "evaluate/fallen", "evaluate/way", "evaluate/ampere", "evaluate/stood", "Policy/mean_std", "Perf/total_fps"]
    baselines = {"stand": ("stands still", stand), "random": ("anything", random)}
    extras = {"picture": picture}

    def begin(self):
        self.begins = self.env.begins.cpu().clone()
        self.totals = {name: torch.zeros(self.env.num_envs, device=self.env.device) for name in (*self.fields, "time")}

    def measure(self, alive, going):
        env, t = self.env, self.totals
        most = lambda name, value: t.update({name: torch.where(going, torch.maximum(t[name], value.float()), t[name])})
        most("things", env.passed), most("passed", env.passed == 2), most("way", env.place[:, 0]), most("ampere", env.board.amax(1))
        t["slipped"] += (env.foot_speed * env.grounded).sum(1) * going * env.dt
        t["stood"] += (env.velocity[:, :2].norm(dim=1) < 0.02) * going * env.dt  # s, in finish(): the share of the time
        t["time"] += going * env.dt
        last = env.terminations.last
        t["fallen"] += alive * last["fallen"]
        t["board_dead"] += alive * last["board_dead"]

    def groups(self):
        return {title: self.begins == which for which, title in {-1: "things on the flat", 0: "20 steps down", 1: "10 down, sills, 10 up", 2: "sills, 20 steps up"}.items() if (self.begins == which).any()}

    def finish(self):
        return self.totals | {"stood": self.totals["stood"] / self.totals["time"].clamp(min=self.env.dt)}

    def curves(self, result):
        return {f"evaluate/{name}": value for name, value in summary(result).items()}
