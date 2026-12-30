#!/usr/bin/env python3
"""The INITIAL policy of a run, rolled out: how often does a fresh brax PPO policy fall? (#417)

    CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu .venv/bin/python sim/mjx/policy_init_probe.py \
        --job <night job file> [--extra "--walk-ref-feedback"] --n 64 \
        --variants ref,default,default_det,zero,zero:0.3,zero:0.15

The env is the job's own (train_mjx make_parser + build_env_kw on the job's flag line; the jax
physics impl, so it runs on CPU), with the command pinned at --cmd m/s straight ahead
(cmd_fixed). Each of the n episodes has its own DR draw (train_mjx.BatchedEnv's per-env model,
env reset keys 0..n-1), the SAME draws for every variant: the comparison is paired.

The policy is the network ppo.train would initialise for the job's --seed (brax's key split:
PRNGKey(seed) -> global -> key_policy), with the observation normalizer at its init state
(mean 0, std 1: what the first rollouts and the first eval run on). Variants:
  ref           action 0 (under --walk-ref-residual: the reference alone)
  default       brax's init, actions sampled as PPO collects them: tanh(loc + scale N(0,1))
  default_det   brax's init, the deterministic action tanh(loc) (the training eval's)
  zero          --policy-zero-init, brax's scale head (sampled)
  zero:S        --policy-zero-init --policy-init-std S (sampled)
  std:S         --policy-init-std S on brax's mean head (sampled)
(zero-init deterministic is action 0 exactly, i.e. `ref`.)

Per variant: falls of n within --seconds (the env's own termination), mean forward travel
along the start heading (frozen at the fall), and the initial distribution's loc / scale
statistics over the first tick's observations.

--cpu runs the same policies on the CPU referee env of the record's grids (cpu_main; shard the
draws over processes with --seed0 / --n).
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", ".."))

import numpy as np                                    # noqa: E402
import jax                                            # noqa: E402
import jax.numpy as jp                                # noqa: E402

import train_mjx as TM                                # noqa: E402
from env_mjx import BimoMJXEnv                        # noqa: E402
from brax.training.acme import running_statistics, specs   # noqa: E402


def job_args(path):
    """The flag line of a night job file (comments and KEY= lines dropped, as night_run.sh)."""
    out = []
    for line in open(path):
        s = line.rstrip("\n")
        if not s.strip() or s.lstrip().startswith("#") or s.startswith(("BRANCH=", "CMD=", "OUT=")):
            continue
        out.extend(s.split())
    return out


def build(job, extra, cmd, open_floor):
    argv = job_args(job) + extra.split()
    argv = [a for a in argv]
    if "--mjx-impl" in argv:
        i = argv.index("--mjx-impl")
        argv[i + 1] = "jax"
    else:
        argv += ["--mjx-impl", "jax"]
    args = TM.make_parser().parse_args(argv)
    kw = TM.build_env_kw(args)
    kw.pop("warp_envs", None)
    kw["cmd_fixed"] = (float(cmd), 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    if open_floor:
        kw.pop("world", None)
        kw.update(push_kick=False, push_prob=0.0)
        if "yaw_kick_prob" in kw:
            kw["yaw_kick_prob"] = 0.0
    return args, kw


def policy_params(args, obs_size, act_size, variant):
    """(apply, params, dist) of the variant's initial policy, as ppo.train builds it."""
    import types
    a = types.SimpleNamespace(**vars(args))
    a.policy_zero_init, a.policy_init_std = False, None
    name, _, s = variant.partition(":")
    if name == "zero":
        a.policy_zero_init = True
    if s:
        a.policy_init_std = float(s)
    nets = TM.make_network_factory(a)(obs_size, act_size,
                                      preprocess_observations_fn=running_statistics.normalize)
    key = jax.random.PRNGKey(args.seed)
    global_key, _ = jax.random.split(key)
    key_policy, _ = jax.random.split(global_key)
    return nets.policy_network.apply, nets.policy_network.init(key_policy), \
        nets.parametric_action_distribution


def cpu_main(a):
    """--cpu: the same initial policies on the CPU referee env of the record's grids
    (walk_ref_analytic.rollout via_env: the b1 config with the env's own walk_ref, residual 0.15,
    feedback as the job; 1 s stand, then --cmd for --seconds; seeds 3000 + i, pad mu drawn per seed;
    `ok` = no fall and >= 0.8 m, the grid's forward rule)."""
    sys.path.insert(0, os.path.join(HERE, ".."))
    import walk_ref_analytic as WRA
    args, _ = build(a.job, a.extra, a.cmd, True)
    feedback = bool(getattr(args, "walk_ref_feedback", False))
    sched = [(1.0, (0.0, 0.0, 0.0)), (1.0 + a.seconds, (float(a.cmd), 0.0, 0.0))]
    K = WRA.load_consts(WRA.resolve_walk_ref("analytic"))
    obs_size, act_size = 165, 12
    norm = running_statistics.init_state(specs.Array((obs_size,), jp.float32))
    chain = a.chain or None
    for variant in a.variants.split(","):
        t0 = time.time()
        apply, params, dist = policy_params(args, obs_size, act_size, variant)
        logits_fn = jax.jit(lambda o: apply(norm, params, o[None])[0])
        det = variant.endswith("_det")
        rows = []
        for seed in range(a.seed0, a.seed0 + a.n):
            rng = np.random.default_rng(a.sample_seed * 100003 + seed)
            if variant == "ref":
                fn = None
            else:
                def fn(obs):
                    lg = np.asarray(logits_fn(jp.asarray(obs, jp.float32)), np.float64)
                    loc, raw = lg[:act_size], lg[act_size:]
                    if det:
                        return np.tanh(loc)
                    scale = np.asarray(dist.create_dist(jp.asarray(lg)).scale, np.float64)
                    return np.tanh(loc + scale * rng.standard_normal(act_size))
            r = WRA.rollout(K, seed, sched, feedback=feedback, via_env=True, chain=chain, act_fn=fn)
            r["ok"] = bool(WRA.ok_of(r, sched, "fwd", K))
            rows.append(r)
        falls = sum(r["fell"] for r in rows)
        rec = dict(variant=variant, env="cpu_referee", chain=chain, job=os.path.basename(a.job),
                   extra=a.extra, seed0=a.seed0, n=a.n, seconds=a.seconds, cmd=a.cmd,
                   feedback=feedback, falls=falls, ok=sum(r["ok"] for r in rows),
                   fwd_mean=float(np.mean([r["fwd"] for r in rows])),
                   fall_seeds=[r["seed"] for r in rows if r["fell"]],
                   fall_dirs="".join(r["dir"] for r in rows if r["fell"]),
                   wall_s=round(time.time() - t0, 1))
        print(json.dumps(rec), flush=True)
        if a.out:
            with open(a.out, "a") as f:
                f.write(json.dumps(rec) + "\n")


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--job", required=True)
    p.add_argument("--extra", default="", help="trainer flags appended to the job's line")
    p.add_argument("--n", type=int, default=64)
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--cmd", type=float, default=0.12)
    p.add_argument("--variants", default="ref,default,default_det,zero")
    p.add_argument("--open-floor", action="store_true",
                   help="drop the world and the kicks (pushes) from the job's env")
    p.add_argument("--sample-seed", type=int, default=7, help="the action-noise key")
    p.add_argument("--out", default=None, help="append one JSON line per variant here")
    p.add_argument("--cpu", action="store_true",
                   help="the CPU referee env of the record's 64-draw grids instead (cpu_main)")
    p.add_argument("--seed0", type=int, default=3000, help="--cpu: the first draw's seed")
    p.add_argument("--chain", default=None,
                   help="--cpu: eval_precision --servo-chain name (e.g. measured); default none")
    a = p.parse_args()
    if a.cpu:
        return cpu_main(a)

    args, kw = build(a.job, a.extra, a.cmd, a.open_floor)
    env = BimoMJXEnv(**kw)
    benv = TM.BatchedEnv(env, env.max_steps, num_envs=a.n)
    model, axes = benv._batched_model(a.n)
    T = int(round(a.seconds / env.control_dt))
    if axes is not None:
        reset = jax.jit(jax.vmap(env.reset, in_axes=(0, axes)))
        stepf = jax.vmap(env.step, in_axes=(0, 0, axes))
    else:
        reset = jax.jit(jax.vmap(env.reset))
        stepf = jax.vmap(env.step)
    keys = jax.vmap(jax.random.PRNGKey)(jp.arange(a.n))
    norm = running_statistics.init_state(specs.Array((env.obs_size,), jp.float32))

    print(f"job {os.path.basename(a.job)} {a.extra!r}: obs {env.obs_size}, act {env.action_size}, "
          f"seed {args.seed}, entropy {args.entropy}, n {a.n}, {T} ticks at cmd {a.cmd}, "
          f"{'open floor' if a.open_floor else 'world/kicks as the job'}", flush=True)
    for variant in a.variants.split(","):
        t0 = time.time()
        apply, params, dist = policy_params(args, env.obs_size, env.action_size, variant)
        det = variant.endswith("_det")
        is_ref = variant == "ref"

        def act(obs, k):
            logits = apply(norm, params, obs)
            if is_ref:
                return jp.zeros((obs.shape[0], env.action_size)), logits
            if det:
                return dist.mode(logits), logits
            return dist.postprocess(dist.sample_no_postprocessing(logits, k)), logits

        def body(carry, k):
            st, alive, x0, y0, c0, s0, fx, t_fall, asum = carry
            a_, _ = act(st.obs, k)
            st2 = stepf(st, a_, model) if axes is not None else stepf(st, a_)
            fell = (st2.done > 0) & alive
            t_fall = jp.where(fell, st2.step_i, t_fall)
            alive2 = alive & ~(st2.done > 0)
            fwd = (st2.data.qpos[:, 0] - x0) * c0 + (st2.data.qpos[:, 1] - y0) * s0
            fx = jp.where(alive, fwd, fx)
            asum = asum + jp.where(alive[:, None], jp.abs(a_), 0.0)
            return (st2, alive2, x0, y0, c0, s0, fx, t_fall, asum), None

        @jax.jit
        def run(st, key):
            q = st.data.qpos
            yaw = jp.arctan2(2 * (q[:, 3] * q[:, 6] + q[:, 4] * q[:, 5]),
                             1 - 2 * (q[:, 5] ** 2 + q[:, 6] ** 2))
            init = (st, jp.ones(a.n, bool), q[:, 0], q[:, 1], jp.cos(yaw), jp.sin(yaw),
                    jp.zeros(a.n), jp.full(a.n, -1, jp.int32), jp.zeros((a.n, env.action_size)))
            ks = jax.random.split(key, T)
            out, _ = jax.lax.scan(body, init, ks)
            return out

        st0 = reset(keys, model) if axes is not None else reset(keys)
        logits0 = apply(norm, params, st0.obs)
        loc0, raw0 = np.split(np.asarray(logits0), 2, axis=-1)
        scale0 = np.asarray(dist.create_dist(logits0).scale)
        out = run(st0, jax.random.PRNGKey(a.sample_seed))
        alive, fx, t_fall, asum = (np.asarray(x) for x in (out[1], out[6], out[7], out[8]))
        falls = int((~alive).sum())
        ticks = np.where(alive, T, t_fall).astype(float)
        mean_abs_a = float(asum.sum() / (ticks.sum() * env.action_size))
        rec = dict(variant=variant, job=os.path.basename(a.job), extra=a.extra, n=a.n,
                   seconds=a.seconds, cmd=a.cmd, open_floor=a.open_floor, falls=falls,
                   fall_rate=falls / a.n, fwd_mean=float(fx.mean()),
                   fwd_mean_upright=float(fx[alive].mean()) if alive.any() else float("nan"),
                   t_fall_med_s=(float(np.median(t_fall[~alive])) * env.control_dt
                                 if falls else float("nan")),
                   mean_abs_action=mean_abs_a,
                   loc_abs_mean=float(np.abs(loc0).mean()), loc_abs_max=float(np.abs(loc0).max()),
                   tanh_loc_abs_mean=float(np.abs(np.tanh(loc0)).mean()),
                   scale_mean=float(scale0.mean()), scale_min=float(scale0.min()),
                   scale_max=float(scale0.max()), raw_scale_mean=float(raw0.mean()),
                   raw_scale_std=float(raw0.std()), wall_s=round(time.time() - t0, 1))
        print(json.dumps(rec), flush=True)
        if a.out:
            with open(a.out, "a") as f:
                f.write(json.dumps(rec) + "\n")


if __name__ == "__main__":
    main()
