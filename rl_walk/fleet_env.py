"""Plant, tracking env and policy of graspion-calibration's fleet-adaptation study (docs/fleet-adaptation-plan.md,
sections 5-6). The plant is env.PlantEnv's (dead time, jitter, lag, tick, noise held per tick, map error per node),
with these differences:

- each robot is a 9 x 9 table of (u1, u2, omega) at the grid's levels, read bilinearly between them;
- actions: continuous a in [-1, 1]^2 per motor (off below -0.8, else drive 55 + (a + 0.8) / 1.8 * 65, rounded), or the
  81 grid cells (the plan keeps them only if continuous is worse on the training robots);
- a command that differs from the previous one acts SWITCH_LAT later (the IR remote: a new line every tick queues);
- arm Z0 randomises gains (+-10 %) and turn bias (+-0.1 rad/s) around the training robots; the other arms draw
  generated robots (half of the episodes) and keep gains 1 and bias 0; the per-node map error is in every arm;
- reward per tick: 1 - error / 5 cm (at least -3), minus c * (|dL| + |dR|) / 120, -20 and the end past 25 cm or out of
  the arena (track_env's, with an action-rate cost in place of the switch cost);
- observation: [actor part | privileged part]. Actor: track_env's reference preview (10 + 4), the previous command
  (L, R) / 120, the latent slot h (2; zero outside arm L). Privileged, for the critic only: the robot's latent and
  (gain v, gain w, turn bias). PrivPolicy gives the actor only the actor part.
"""
import json

import gymnasium as gym
import numpy as np
import torch as th
from stable_baselines3.common.policies import ActorCriticPolicy

from env import ARENA, CELL_SD, NOISE_SD, NOMINAL, RANDOM, SUB
from track_env import EDGE, LOOK, LOST, Circle, Figure8

LEVELS = np.array([0, 55, 60, 70, 80, 90, 100, 110, 120], float)
LR81 = np.array([(a, b) for a in LEVELS for b in LEVELS])
SWITCH_LAT = 0.03
TIMING = {k: RANDOM[k] for k in ("delay", "jitter", "tau", "tick", "noise")}
UNIT = {"gv": RANDOM["gv"], "gw": RANDOM["gw"], "wbias": RANDOM["wbias"]}
N_ACTOR = 2 * len(LOOK) + 4 + 2 + 2
N_PRIV = 2 + 3


def load_table(path):
    d = json.load(open(path))
    assert np.allclose(d["levels"], LEVELS), path
    T = np.array(d["table"], float)
    T[0, 0] = 0.0
    return T


def bilinear(T, L, R):
    """T (9, 9, 3) at drives (L, R), bilinear between levels (graspion_calib.fewshot.bilinear)."""
    L, R = min(max(float(L), 0.0), 120.0), min(max(float(R), 0.0), 120.0)
    i = min(max(int(np.searchsorted(LEVELS, L, side="right")) - 1, 0), len(LEVELS) - 2)
    j = min(max(int(np.searchsorted(LEVELS, R, side="right")) - 1, 0), len(LEVELS) - 2)
    s = (L - LEVELS[i]) / (LEVELS[i + 1] - LEVELS[i])
    t = (R - LEVELS[j]) / (LEVELS[j + 1] - LEVELS[j])
    return (1 - s) * (1 - t) * T[i, j] + s * (1 - t) * T[i + 1, j] + (1 - s) * t * T[i, j + 1] + s * t * T[i + 1, j + 1]


def to_drive(a):
    """One motor's continuous action in [-1, 1] to an integer drive: 0 below -0.8, else 55..120."""
    a = float(np.clip(a, -1.0, 1.0))
    return 0 if a < -0.8 else int(round(55 + (a + 0.8) / 1.8 * 65))


def actor_obs(pose, ref, t, prev_LR, h):
    """The actor's input, shared by the env and deploy.py (t: the reference time of the pose)."""
    x, y, yaw = pose
    c, s = np.cos(yaw), np.sin(yaw)
    rx, ry, rth, rv, rom = ref.at(t + np.array(LOOK))
    dx, dy = rx - x, ry - y
    body = np.clip(np.stack([c * dx + s * dy, -s * dx + c * dy], 1) / 0.1, -3, 3)
    dth = rth[1] - yaw
    return np.concatenate([body.ravel(), [np.cos(dth), np.sin(dth), rv[1] / 0.06, rom[1]],
                           np.asarray(prev_LR, float) / 120.0, np.asarray(h, float)]).astype(np.float32)


class Robot:
    """A plant: its table, its latent (privileged), and for arm L the latents a calibration would give for it."""

    def __init__(self, table, h, h_cal, name=""):
        self.table, self.h, self.h_cal, self.name = np.asarray(table, float), np.asarray(h, float), \
            np.asarray(h_cal, float).reshape(-1, 2), name


def load_round(round_json, root):
    """The round's training robots and generated robots (graspion-calibration round_models.py's output)."""
    from pathlib import Path
    man = json.load(open(round_json))
    rdir = Path(round_json).parent
    lat = json.load(open(rdir / "latents.json"))
    real = [Robot(load_table(rdir / "robots" / f"{n}.json"), lat[n]["h"], lat[n]["h_cal"], n) for n in man["train"]]
    b = np.load(rdir / "bank.npz")
    gen = [Robot(b["tables"][g], b["h"][g], b["h_cal"][g], f"gen{g}") for g in range(len(b["h"]))]
    return man, real, gen


class FleetTrackEnv(gym.Env):
    def __init__(self, real, gen=(), arm="Z", actions="continuous", c=0.1, p_gen=0.5, shapes=("circle", "figure8"),
                 randomize=True, t_max=30.0, seed=None, ref=None, unit_random=None):
        """real, gen: lists of Robot; arm in Z0, Z, L, F (F: real = [the test robot's calibrated model], gen empty);
        unit_random: gains and bias randomised (default: arm Z0 only)."""
        self.real, self.gen, self.arm, self.c, self.p_gen = list(real), list(gen), arm, c, p_gen
        self.unit_random = (arm == "Z0") if unit_random is None else unit_random
        self.actions, self.shapes, self.randomize, self.t_max, self.fixed_ref = actions, tuple(shapes), randomize, \
            t_max, ref
        self.action_space = (gym.spaces.Box(-1.0, 1.0, (2,), np.float32) if actions == "continuous"
                             else gym.spaces.Discrete(len(LR81)))
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, (N_ACTOR + N_PRIV,), np.float32)
        self.rng = np.random.default_rng(seed)

    # ---------------------------------------------------------------------------------------------------- plant
    def drives(self, action):
        if self.actions == "continuous":
            a = np.asarray(action, float).ravel()
            return to_drive(a[0]), to_drive(a[1])
        L, R = LR81[int(action)]
        return int(L), int(R)

    def _new_plant(self):
        r = self.rng
        use_gen = bool(self.gen) and r.uniform() < self.p_gen
        self.robot = self.gen[int(r.integers(len(self.gen)))] if use_gen else self.real[int(r.integers(len(self.real)))]
        self.p = {k: (r.uniform(*TIMING[k]) if self.randomize else NOMINAL[k]) for k in TIMING}
        for k in UNIT:
            self.p[k] = r.uniform(*UNIT[k]) if (self.randomize and self.unit_random) else NOMINAL[k]
        err = r.normal(0, CELL_SD, self.robot.table.shape) if self.randomize else 0.0
        self.T = self.robot.table + err
        self.T[0, 0] = 0.0
        self.h_actor = (self.robot.h_cal[int(r.integers(len(self.robot.h_cal)))] if self.arm == "L"
                        else np.zeros(2))
        self.priv = np.r_[self.robot.h, self.p["gv"], self.p["gw"], self.p["wbias"]]
        self.t = 0.0
        self.queue = [(-1.0, np.zeros(3))]
        self.twist = np.zeros(3)
        self.prev = (0, 0)

    def _advance(self, L, R):
        p = self.p
        tw = bilinear(self.T, L, R) * np.array([p["gv"], p["gv"], p["gw"]])
        if (L, R) != (0, 0):
            tw = tw + [0, 0, p["wbias"]]
        changed = (L, R) != self.prev
        lat = max(0.0, p["delay"] + self.rng.uniform(-1, 1) * p["jitter"]) + (SWITCH_LAT if changed else 0.0)
        self.queue.append((max(self.t + lat, self.queue[-1][0]), tw))
        self.prev = (L, R)
        tick = p["tick"]
        noise = self.rng.normal(0, NOISE_SD * p["noise"])
        a = SUB / (p["tau"] + SUB)
        x, y, yaw = self.pose
        for _ in range(int(round(tick / SUB))):
            while len(self.queue) > 1 and self.queue[1][0] <= self.t + 1e-9:
                self.queue.pop(0)
            self.twist += a * (self.queue[0][1] - self.twist)
            u1, u2, w = self.twist + (noise if np.any(self.queue[0][1]) else 0.0)
            c, s = np.cos(yaw), np.sin(yaw)
            x += (u1 * c - u2 * s) * SUB
            y += (u1 * s + u2 * c) * SUB
            yaw += w * SUB
            self.t += SUB
        self.pose = np.array([x, y, (yaw + np.pi) % (2 * np.pi) - np.pi])

    # ---------------------------------------------------------------------------------------------- tracking
    def _random_ref(self):
        r = self.rng
        d = r.choice([-1, 1])
        (x0, x1), (y0, y1) = ARENA
        if r.choice(self.shapes) == "circle":
            R = r.uniform(0.10, 0.22)
            period = 2 * np.pi * R / r.uniform(0.03, 0.055)
            return Circle(r.uniform(x0 + R + EDGE, x1 - R - EDGE), r.uniform(y0 + R + EDGE, y1 - R - EDGE), R, period, d)
        ax, ay = r.uniform(0.15, 0.28), r.uniform(0.08, 0.17)
        period = 2 * np.pi * np.hypot(ax, 2 * ay) / r.uniform(0.045, 0.062)
        return Figure8(r.uniform(x0 + ax + EDGE, x1 - ax - EDGE), r.uniform(y0 + ay + EDGE, y1 - ay - EDGE), ax, ay,
                       period, d)

    def _obs(self):
        return np.concatenate([actor_obs(self.pose, self.ref, self.t0 + self.t, self.prev, self.h_actor),
                               self.priv]).astype(np.float32)

    def error(self):
        rx, ry = self.ref.at(self.t0 + self.t)[:2]
        return float(np.hypot(rx - self.pose[0], ry - self.pose[1]))

    def outside(self):
        x, y = self.pose[:2]
        return not (ARENA[0, 0] <= x <= ARENA[0, 1] and ARENA[1, 0] <= y <= ARENA[1, 1])

    def reset(self, seed=None, options=None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        self._new_plant()
        self.ref = self.fixed_ref or self._random_ref()
        self.t0 = self.rng.uniform(0, self.ref.T)
        rx, ry, rth = (float(v) for v in self.ref.at(self.t0)[:3])
        off, ang = self.rng.uniform(0, 0.04), self.rng.uniform(-np.pi, np.pi)
        self.pose = np.array([rx + off * np.cos(ang), ry + off * np.sin(ang), rth + self.rng.uniform(-0.5, 0.5)])
        return self._obs(), {}

    def step(self, action):
        L, R = self.drives(action)
        dL, dR = abs(L - self.prev[0]), abs(R - self.prev[1])
        self._advance(L, R)
        e = self.error()
        lost = e > LOST or self.outside()
        reward = max(1 - e / 0.05, -3.0) - self.c * (dL + dR) / 120.0 - (20.0 if lost else 0.0)
        return self._obs(), reward, lost, self.t >= self.t_max and not lost, \
            {"err": e, "lost": lost, "t": self.t, "changed": (dL + dR) > 0}


# ------------------------------------------------------------------------------------------------------- policy
class _Split(th.nn.Module):
    """Actor MLP on the actor part of the observation, critic MLP on all of it; 2 x 128, LeakyReLU 0.2."""

    def __init__(self, n_all, n_actor=N_ACTOR, hidden=128):
        super().__init__()
        act = lambda: th.nn.LeakyReLU(0.2)  # noqa: E731
        self.n_actor = n_actor
        self.policy_net = th.nn.Sequential(th.nn.Linear(n_actor, hidden), act(), th.nn.Linear(hidden, hidden), act())
        self.value_net = th.nn.Sequential(th.nn.Linear(n_all, hidden), act(), th.nn.Linear(hidden, hidden), act())
        self.latent_dim_pi = self.latent_dim_vf = hidden

    def forward(self, f):
        return self.forward_actor(f), self.forward_critic(f)

    def forward_actor(self, f):
        return self.policy_net(f[..., :self.n_actor])

    def forward_critic(self, f):
        return self.value_net(f)


class PrivPolicy(ActorCriticPolicy):
    """SB3 actor-critic whose actor sees only the first N_ACTOR inputs and whose critic sees all of them."""

    def _build_mlp_extractor(self):
        self.mlp_extractor = _Split(self.features_dim)
