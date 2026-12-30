"""배운 정책이 집는 것을 영상으로: 팔 여섯이 나란히. 보상 꼼수 (밀어 올리기 · 비비기) 가 아닌지 눈으로 본다.
  MUJOCO_GL=egl python -m rl_pick.film <model_N.pt> <out.mp4> [--seconds 15] [env.이름=값 …]
"""
import argparse

import cv2
import mujoco
import numpy as np
import torch
from srf_gym.registry import Task
from srf_gym.train import load_policy

ACROSS, DOWN, WIDTH, HEIGHT, FPS = 3, 2, 426, 360, 25


def paint(model, items):
    """시설은 어둡게, 팔은 밝게, 물건은 빨갛게"""
    for geom in range(model.ngeom):
        name = model.body(model.geom_bodyid[geom]).name
        model.geom_rgba[geom] = [0.80, 0.82, 0.85, 1] if name.startswith("robot/") else [0.45, 0.48, 0.52, 1]
    for name in ("robot/openarm_left_left_finger", "robot/openarm_left_right_finger"):
        model.geom_rgba[model.geom_bodyid == model.body(name).id] = [0.95, 0.65, 0.15, 1]
    model.geom_rgba[model.geom("object_geom_0").id] = [0.12, 0.13, 0.15, 1]
    model.geom_rgba[items] = [0.85, 0.12, 0.10, 1]
    model.vis.headlight.ambient[:], model.vis.headlight.diffuse[:] = 0.45, 0.55


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("checkpoint")
    parser.add_argument("out")
    parser.add_argument("--seconds", type=float, default=15.0)
    parser.add_argument("overrides", nargs="*")
    args = parser.parse_args()
    task = Task("rl_pick")
    cfg, agent = task.cfgs(args.overrides, args.checkpoint, play=True)
    env = task.env(cfg)
    act, model = load_policy(env, agent, args.checkpoint), env.world.model
    items = env.items.geoms
    paint(model, items)
    renderer, camera, option, data = mujoco.Renderer(model, HEIGHT, WIDTH), mujoco.MjvCamera(), mujoco.MjvOption(), mujoco.MjData(model)
    option.geomgroup[:] = 1
    camera.lookat[:], camera.distance, camera.azimuth, camera.elevation = [-1.25, -0.02, 1.0], 1.15, 65, -22
    film = cv2.VideoWriter(args.out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (WIDTH * ACROSS, HEIGHT * DOWN))
    if not film.isOpened():
        raise SystemExit(f"cannot write {args.out}")
    obs = env.reset()
    count = np.zeros((env.num_envs, 2), int)
    with torch.inference_mode():
        for step in range(round(args.seconds * env.rate_hz)):
            if step % round(env.rate_hz / FPS) == 0:
                qpos, half, tiles = env.world.qpos[: ACROSS * DOWN].cpu().numpy(), env.items.half.cpu().numpy(), []
                for i in range(ACROSS * DOWN):
                    boxy = bool(env.items.boxy[i])
                    model.geom_size[items[boxy]] = half[i] if boxy else [half[i, 0], half[i, 2], 0]
                    model.geom_rgba[items, 3] = [not boxy, boxy]
                    data.qpos[:] = qpos[i]
                    mujoco.mj_kinematics(model, data)
                    mujoco.mj_camlight(model, data)
                    renderer.update_scene(data, camera, option)
                    tile = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)
                    cv2.putText(tile, f"arm {i + 1}   {env.items.kinds[int(env.items.kind[i])]}   lifted {count[i, 0]} / {count[i, 1]}", (10, HEIGHT - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
                    tiles.append(tile)
                film.write(np.vstack([np.hstack(tiles[r * ACROSS : (r + 1) * ACROSS]) for r in range(DOWN)]))
            obs, _, terminated, truncated, _ = env.step(act(obs))
            count[:, 0] += env.terminations.last["lifted"].cpu().numpy()
            count[:, 1] += (terminated | truncated).cpu().numpy()
    film.release()
    print(f"{args.out}: {count[:, 0].sum()} / {count[:, 1].sum()} ({env.num_envs} 세상)")


if __name__ == "__main__":
    main()
