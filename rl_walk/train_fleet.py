"""Train one policy of graspion-calibration's fleet-adaptation study (docs/fleet-adaptation-plan.md, section 6).

    python rl_walk/train_fleet.py --round-json <round_k/round.json> --arm Z --seed 0 --steps 12000000 --save-at 9600000
    python rl_walk/train_fleet.py --round-json <...> --arm F --seed 0 --init <Z's checkpoint at 0.8 N> --steps <0.2 N>
        --calibrated <test robot's calibrated model .json> --latent <its inferred latent .json>

From scratch (no earlier policy) except F, which continues Z's checkpoint on the test robot's calibrated model.
PPO with PrivPolicy (actor and critic 2 x 128, LeakyReLU 0.2; the critic also sees the privileged inputs), gamma 0.99,
GAE lambda 0.95, clip 0.2, learning rate 3e-4, no entropy bonus; 16 environments x 1024 steps, 4 minibatches,
10 epochs. Every --chunk steps the policy is evaluated on the round's training robots (randomised as in training,
fixed seeds): the benchmark figure-8 forward and backward, --n-eval episodes per robot and direction, each scored by
its median error after the first 3 s (25 cm if lost). Writes runs/fleet/<name>.zip, checkpoints at --save-at,
<name>.json (manifest: settings, files and sha256, code commit, whether rl_walk's code differs from it (runs/
left out), the sha256 of the code files, the evaluations).
"""
import os

for _v in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS"):   # one thread per process: the small
    os.environ.setdefault(_v, "1")                                          # networks lose to thread contention

import argparse  # noqa: E402
import hashlib  # noqa: E402
import json  # noqa: E402
import subprocess  # noqa: E402
import time  # noqa: E402

import numpy as np  # noqa: E402
import torch  # noqa: E402

torch.set_num_threads(1)

from fleet_env import FleetTrackEnv, PrivPolicy, Robot, load_round, load_table
from track_env import Figure8

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "runs", "fleet")
CODE_FILES = ("train_fleet.py", "fleet_env.py", "env.py", "track_env.py")   # hashed into the manifest


def sha(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()


def bench(d):
    from env import ARENA
    cx, cy = ARENA.mean(1)
    return Figure8(cx, cy, 0.25, 0.15, 40.0, d)


def evaluate(model, robots, arm, actions, n=10, seed=5000):
    """Mean over the robots, directions and episodes of the episode's median error after 3 s (25 cm if lost) [cm];
    the share of lost episodes; the share of ticks whose command changed."""
    scores, lost, changed, ticks = [], 0, 0, 0
    for r in robots:
        for d in (1, -1):
            env = FleetTrackEnv([r], [], arm=arm, actions=actions, c=0.0, ref=bench(d), t_max=40.0)
            for i in range(n):
                obs, _ = env.reset(seed=seed + i)
                errs, done = [], False
                while not done:
                    a, _ = model.predict(obs, deterministic=True)
                    obs, _, term, trunc, info = env.step(a)
                    done = term or trunc
                    changed += info["changed"]
                    ticks += 1
                    if env.t > 3.0:
                        errs.append(info["err"])
                lost += info["lost"]
                scores.append(25.0 if info["lost"] or not errs else 100 * float(np.median(errs)))
    return float(np.mean(scores)), lost / len(scores), changed / max(ticks, 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--round-json", required=True)
    ap.add_argument("--arm", required=True, choices=("Z0", "Z", "L", "F"))
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--steps", type=int, required=True)
    ap.add_argument("--chunk", type=int, default=1_000_000)
    ap.add_argument("--save-at", type=int, nargs="*", default=[], help="also save checkpoints at these step counts")
    ap.add_argument("--c", type=float, default=0.1, help="action-rate cost")
    ap.add_argument("--actions", default="continuous", choices=("continuous", "discrete"))
    ap.add_argument("--n-eval", type=int, default=10)
    ap.add_argument("--init", help="F: Z's checkpoint to continue")
    ap.add_argument("--calibrated", help="F: the test robot's calibrated model (grid_lookup .json)")
    ap.add_argument("--latent", help="F: json with the test robot's inferred latent h (the critic's input)")
    ap.add_argument("--name", help="default: <round>_<arm>_s<seed>")
    ap.add_argument("--envs", type=int, default=16)
    ap.add_argument("--converge", action="store_true",
                    help="stop at the first chunk where the lost share is at most 5 %% and neither of the last two "
                         "scores is 2 %% below the score two chunks earlier (the plan's rule); --steps is the cap")
    a = ap.parse_args()

    from stable_baselines3 import PPO
    from stable_baselines3.common.env_util import make_vec_env
    from stable_baselines3.common.vec_env import SubprocVecEnv

    man, real, gen = load_round(a.round_json, None)
    rnd = man["round"]
    name = a.name or f"r{rnd}_{a.arm}_s{a.seed}"
    os.makedirs(OUT, exist_ok=True)
    if a.arm == "F":
        assert a.init and a.calibrated and a.latent, "F needs --init, --calibrated and --latent"
        h = json.load(open(a.latent))["h"]
        plants, gplants = [Robot(load_table(a.calibrated), h, [h], "calibrated")], []
    else:
        plants, gplants = real, (gen if a.arm in ("Z", "L") else [])
    kw = dict(real=plants, gen=gplants, arm=a.arm, actions=a.actions, c=a.c)
    venv = make_vec_env(lambda: FleetTrackEnv(**kw), n_envs=a.envs, vec_env_cls=SubprocVecEnv, seed=a.seed)
    ppo_kw = dict(n_steps=1024, batch_size=a.envs * 1024 // 4, n_epochs=10, gamma=0.99, gae_lambda=0.95,
                  clip_range=0.2, learning_rate=3e-4, ent_coef=0.0, device="cpu", verbose=0)
    if a.arm == "F":
        model = PPO.load(a.init, env=venv, **ppo_kw)
    else:
        model = PPO(PrivPolicy, venv, seed=a.seed, **ppo_kw)
    try:
        commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=HERE, text=True).strip()
        dirty = bool(subprocess.check_output(["git", "status", "--porcelain", "--", "rl_walk",
                                              ":(exclude)rl_walk/runs"], cwd=os.path.dirname(HERE), text=True).strip())
    except Exception:
        commit, dirty = "unknown", True
    code = {f: sha(os.path.join(HERE, f)) for f in CODE_FILES}
    log, done, t0 = [], 0, time.time()
    saves = sorted(s for s in a.save_at if 0 < s < a.steps)
    while done < a.steps:
        step = min(a.chunk, a.steps - done, *(s - done for s in saves if s > done))
        model.learn(total_timesteps=step, reset_num_timesteps=False)
        done += step
        if done in saves:
            model.save(os.path.join(OUT, f"{name}_at{done}.zip"))
        if done % a.chunk == 0 or done == a.steps:
            ev = evaluate(model, real, a.arm if a.arm != "F" else "Z", a.actions, n=a.n_eval)
            log.append(dict(steps=done, score_cm=ev[0], lost=ev[1], changed=ev[2], minutes=(time.time() - t0) / 60))
            print(f"{name}: {done / 1e6:.2f} M steps, training robots {ev[0]:.2f} cm, lost {100 * ev[1]:.0f} %, "
                  f"command changes on {100 * ev[2]:.0f} % of ticks, {(time.time() - t0) / 60:.1f} min", flush=True)
            s = [e["score_cm"] for e in log]
            if (a.converge and len(s) >= 3 and log[-1]["lost"] <= 0.05
                    and min(s[-2], s[-1]) > 0.98 * s[-3]):
                print(f"{name}: converged at {done} steps", flush=True)
                break
    path = os.path.join(OUT, f"{name}.zip")
    model.save(path)
    rdir = os.path.dirname(os.path.abspath(a.round_json))
    files = {"round.json": sha(a.round_json), "policy": sha(path)}
    files.update({f"checkpoint_at{s}": sha(os.path.join(OUT, f"{name}_at{s}.zip")) for s in saves})
    if a.arm == "F":
        files.update(init=sha(a.init), calibrated=sha(a.calibrated), latent=sha(a.latent))
    manifest = dict(plan="graspion-calibration docs/fleet-adaptation-plan.md", name=name, round=rnd, arm=a.arm,
                    seed=a.seed, steps=a.steps, steps_done=done, converge=a.converge, c=a.c, actions=a.actions, envs=a.envs, ppo=ppo_kw,
                    training_robots=[r.name for r in plants], generated=len(gplants), round_dir=rdir,
                    code_commit=commit, code_dirty=dirty, code_sha256=code, files=files, evaluations=log)
    json.dump(manifest, open(os.path.join(OUT, f"{name}.json"), "w"), indent=1)
    print(f"wrote {path} and its manifest", flush=True)


if __name__ == "__main__":
    main()
