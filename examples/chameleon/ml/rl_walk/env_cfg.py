"""rl_walk: every number of the task. m, rad, s, N m, A."""
from srf_gym.configclass import configclass
from srf_gym.envs.base_env_cfg import BaseEnvCfg, SceneCfg


@configclass
class MotorCfg:
    """XM430-W350 as in configs/simulator/robots/chameleon.yaml and engine/hardware/amperes.hpp"""
    stiffness = 19.0
    damping = 1.0
    torque = 4.1
    profile = [4.8, 74.9]       # rad/s, rad/s2
    idle = 0.4                  # A, a board with its motors doing nothing


@configclass
class ActionCfg:
    """The targets of the joints: as it stands, and up to so far from there (joint1 ... joint4)"""
    reach = [0.5, 0.6, 0.8, 0.9]


@configclass
class CommandCfg:
    speed = [0.08, 0.25]        # m/s, forward
    stand = 0.15                # the share of the time it is told to stand: a person lets go of the key, on a step too
    every = 8.0                 # s, until it is told something else
    turned = 0.35               # rad, at most, away from the way it shall go when it begins: so a person can steer it


@configclass
class CourseCfg:
    """It learns in a square pit, each world in another one: from the rim ten steps down, a landing, ten steps down, the bottom with sills lying about, and up again on the other side.
    All four sides are alike, and the pit lies turned before it, so it comes to the steps at an angle too. legged_gym calls this an inverted pyramid.
    One world in four is a field instead: flat, with blocks, pucks and bumps all over it. They lie on the bottom and the landings of the pits too. legged_gym has such a field beside its stairs (discrete obstacles), Isaac Lab one of boxes, cylinders and cones.
    Two other things in a row on the flat (rail, bricks, plank, platform) it only meets when it is scored: what it has never seen.
    `level` of each world goes from 0 (flat) to 1 (as high as written here) as it gets over them. A world always begins at the same place (rim, landing or bottom), as in legged_gym and mjlab each keeps its kind of terrain:
    going down is easy, and when both shared one level the steps up were soon too high to learn from"""
    pit = 1.0                   # the share of worlds with one, or with a field
    steps = 10                  # of each of the two flights
    step = 0.10                 # m, each so high at most
    tread = [0.25, 0.45]        # m, and so deep
    uneven = [0.8, 1.0]         # of both: no step is exactly like the one before
    landing = [1.0, 1.4]        # m
    bottom = [1.5, 2.0]         # m, from the middle to the first step
    sill = 0.10                 # m, how high at most
    sills = 3
    lying = 0.06                # m, a block, a puck or a bump, how high at most
    lying_wide = [0.03, 0.10]   # m, from its middle to its side
    field = 5.2                 # m, how long one is
    turned = 0.35               # rad, the pit against the way it walks

    first = [0.50, 0.90]        # m, from the middle of the chameleon to the first thing
    gap = [0.50, 0.90]          # m, from one to the next
    rail = 0.10                 # m, how high
    bricks = 0.06
    plank = 0.05
    platform = 0.10

    levels = 10
    start_level = 0.0           # the highest a world begins with
    near = 0.5                  # the share of games from the bottom that begin right before the steps: from the other side it takes most of the time to get there


@configclass
class HeightsCfg:
    """What it knows of the floor: squares around it, each as high as the highest thing in it"""
    ahead = [-0.4, 0.6]
    aside = [-0.35, 0.35]
    square = 0.05
    between = [-0.45, 0.20]


@configclass
class NoiseCfg:
    """So that it does not learn this simulator by heart"""
    friction = [0.5, 1.1]       # of the feet
    mass = [-0.15, 0.30]        # kg, more or less on the plate
    motor = [0.85, 1.1]         # of the stiffness
    delay = [0.02, 0.06]        # s, until a motor hears of it
    joint = 0.01                # rad
    joint_speed = 0.2           # rad/s
    load = 0.25                 # N m
    gravity = 0.02
    turning = 0.05              # rad/s
    heading = 0.03              # rad
    height = 0.006              # m
    shift = 0.05                # m, the map lies so far beside the world: in the simulator it was 3 to 8 cm
    drift = 0.3                 # m for each m, at most: it believes that it came farther than it did (its feet slip), so what the camera saw ahead seems nearer when it gets there. In the simulator 0.13 to 0.45
    unseen = 0.05               # the share of squares nobody has seen


@configclass
class RewardsCfg:
    """What a second of it counts (reward.py). passed and fell: once.
    All that is bad together has to stay below what walking gives: with five times as much it learned to fall at once, which ends it"""
    alive = 0.0                 # with 1.0 it is paid for standing before what is hard
    forward = 2.0
    passed = 5.0
    fell = -10.0
    power = -0.1                # each A
    board = -2.0                # each A over board_limit
    turned = -0.4               # each 0.2 rad away from the way it shall go: without it, it walks in a circle
    touch = -1.0                # it touches itself: the simulator stops that leg, a real motor pushes against the plate
    # 0: tried, and with them it learned to get over less in the same time
    motor = 0.0                 # each N m over motor_limit
    push = 0.0                  # each 10 N the feet push against each other
    slip = 0.0                  # each 0.1 m/s
    action_change = 0.0

    board_limit = 3.6           # A, kAtMost in engine/hardware/legs.cpp
    motor_limit = 2.05          # N m


@configclass
class RlWalkEnvCfg(BaseEnvCfg):
    policy_task = "walk"
    device = "cpu"              # with a GPU: env.device=cuda:0 --num_envs 4096
    sim_dt = 0.005              # as in world/export_world.cpp
    decimation = 8              # 25 Hz
    ticks = 4                   # 100 Hz
    protect = 2                 # ticks: Legs::write is called 50 times a second (engine/nodes/legs/legs_node.cpp)
    episode_length_s = 40.0     # told to go 5.6 m: a flight of ten steps and what is before it
    scene = SceneCfg(num_envs=64, contacts=80, constraints=320)
    eval_num_envs = 64
    sample_every = 20
    robot = MotorCfg()

    board_off = [4.5, 0.2]      # A, s: with more for so long an OpenCR switches off
    tilt = 1.05                 # rad: it has fallen
    action = ActionCfg()
    command = CommandCfg()
    course = CourseCfg()
    heights = HeightsCfg()
    noise = NoiseCfg()
    rewards = RewardsCfg()

    def play(self):
        cfg = super().play()
        cfg.course.start_level, cfg.course.pit, cfg.course.near = 1.0, 0.75, 0.0
        cfg.command.speed, cfg.command.stand, cfg.episode_length_s = [0.2, 0.2], 0.0, 90.0  # 18 m: two flights are up to 11 m
        return cfg
