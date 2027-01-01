"""Brax-PPO training on the MJX env (stage 2b) -- runs on Mira's RTX 4070 Ti.

Wraps BimoMJXEnv for brax's PPO with a hand-rolled batch wrapper instead of
brax's stock wrappers, because stock AutoReset restores the cached first
state WITHOUT re-drawing our per-episode DR fields (latency, backlash, servo
gains, IMU error, command) -- reseed() keeps that diversity alive.

The trained policy is saved as params.pkl + config.json under
sim/runs/<out>/. Evaluate with sim/mjx/eval_ref.py, which runs the policy
in the CPU BimoWalkerEnv (the referee) -- never trust MJX numbers alone.

Run (on Mira):
  .venv/bin/python sim/mjx/train_mjx.py --out mjx_cmd_v1 --steps 150000000
"""
import argparse
import functools
import json
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import paths  # noqa: E402
# sim/ too: build_env_kw imports its jax-free kernels (supply_sag, servo_thermal,
# ...) before the env, which is what used to put sim/ on the path. Run as a
# script, only sim/mjx/ is there.
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import pickle
import subprocess
import time

import jax
import jax.numpy as jp

# brax 0.14 still calls jax.device_put_replicated, removed in jax 0.10.
# Old semantics: stack x once per device (leading axis = n_devices) and place
# one shard on each. Restore it (per the migrate_pmap drop-in) before brax
# imports resolve the attribute.
if not hasattr(jax, "device_put_replicated"):
    def _device_put_replicated(x, devices):
        from jax.sharding import Mesh, NamedSharding, PartitionSpec
        import numpy as _np
        mesh = Mesh(_np.array(devices), ("_dpr",))
        sharding = NamedSharding(mesh, PartitionSpec("_dpr"))
        return jax.tree_util.tree_map(
            lambda l: jax.device_put(
                jp.broadcast_to(l, (len(devices),) + jp.shape(l)), sharding),
            x)
    jax.device_put_replicated = _device_put_replicated

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = os.path.join(HERE, "..", "runs")

from brax.envs import base as brax_base
from brax.training.agents.ppo import networks as ppo_networks
from brax.training.agents.ppo import train as ppo

from env_mjx import BimoMJXEnv, domain_randomize


class BatchedEnv(brax_base.Env):
    """Batched, episodic, auto-resetting adapter: BimoMJXEnv -> brax Env.
    Used with ppo.train(wrap_env=False), so this owns vmapping, truncation
    at episode_length, and auto-reset (cached first state + reseed).

    Batch-level domain randomization (mass/inertia/friction/payload): when the
    wrapped env has domain_rand=True, the model is randomized PER ENV via
    env_mjx.domain_randomize() and the batched model is threaded through
    reset/step with jax.vmap -- the MJX equivalent of the CPU env's
    _randomize_dynamics() on every reset. This closes the sim-to-real gap
    where the flagship mjx_cmd_v1 policy was trained without ever seeing
    mass/friction variation (Percy finding GH#30)."""

    def __init__(self, env: BimoMJXEnv, episode_length: int, num_envs: int = 1):
        self._env = env
        self._len = episode_length
        # Batch-level DR: one randomized model per parallel env, drawn once
        # per batch size (the standard MJX pattern -- with thousands of envs
        # the per-gradient-batch diversity is far higher than the CPU env's
        # per-episode redraw). brax resets THIS SAME env with num_envs while
        # training and with num_eval_envs (default 128) in the evaluator, so
        # the batched model is built per batch size and cached -- one model
        # batch pinned to num_envs blows up the evaluator's vmap with
        # "inconsistent sizes for array axes to be mapped".
        self._dr_key = jax.random.PRNGKey(0)
        self._dr_cache = {}
        if env.domain_rand:
            self._batched_model(num_envs)      # warm the training batch

    def _batched_model(self, n: int):
        """(model, in_axes) for a batch of n envs. DR off -> (single model,
        None), i.e. vmap broadcasts the one model (unchanged path)."""
        if not self._env.domain_rand:
            return self._env.model, None
        if n not in self._dr_cache:
            e = self._env
            payload_bid = e._payload_bid
            payload_max = e.payload_max if payload_bid is not None else None
            # brax first asks for the eval batch size from inside its jitted
            # reset; the cache must hold CONCRETE arrays, not that trace's
            # tracers (they leak into later traces -- opt.gravity DR tripped
            # this). All inputs are concrete closures, so evaluate eagerly.
            with jax.ensure_compile_time_eval():
                self._dr_cache[n] = domain_randomize(
                    e.model, jax.random.split(self._dr_key, n),
                    mass_range=e.mass_range, friction_range=e.friction_range,
                    payload_max=payload_max, payload_bid=payload_bid,
                    floor_gid=e._floor_gid, nom_mass=e._nom_mass,
                    nom_inertia=e._nom_inertia, nom_friction=e._nom_friction,
                    tilt_max_deg=e.tilt_max_deg,
                    joint_frictionloss_range=e.joint_frictionloss_range,
                    nom_frictionloss=e._nom_frictionloss, jv=(e._jv0, e._jv1),
                    torso_bid=e._torso_bid, torso_mass_range=e.torso_mass_range,
                    torso_com_y=e.torso_com_y, nom_ipos=e._nom_ipos,
                    torso_com_z=e.torso_com_z, torso_com_x=e.torso_com_x,
                    floor_contact_range=e.floor_contact_range,
                    contact_gids=e._contact_gids, nom_solref=e._nom_solref,
                    contact_mu_range=e.contact_mu_range,
                    contact_torsion_range=e.contact_torsion_range,
                    room=e._room, subtree_mass=e.dr_subtree_mass)
        return self._dr_cache[n]

    @property
    def observation_size(self):
        return self._env.obs_size

    @property
    def action_size(self):
        return self._env.action_size

    @property
    def backend(self):
        return "mjx"

    def reset(self, rng: jax.Array) -> brax_base.State:
        model, model_in_axes = self._batched_model(rng.shape[0])
        if model_in_axes is not None:
            st = jax.vmap(self._env.reset, in_axes=(0, model_in_axes))(
                rng, model)
        else:
            st = jax.vmap(self._env.reset)(rng)
        n = rng.shape[0]
        zeros = jp.zeros(n)
        # info contract brax's PPO actor/evaluator expects (normally provided
        # by EpisodeWrapper): steps/truncation/episode_done/episode_metrics
        episode_metrics = {"sum_reward": zeros, "length": zeros}
        episode_metrics.update({k: zeros for k in st.metrics})
        info = {"st": st, "first_st": st, "steps": zeros,
                "truncation": zeros, "episode_done": zeros,
                "episode_metrics": episode_metrics}
        return brax_base.State(pipeline_state=st.data, obs=st.obs,
                               reward=st.reward, done=st.done,
                               metrics=dict(st.metrics), info=info)

    def step(self, state: brax_base.State, action: jax.Array) -> brax_base.State:
        model, model_in_axes = self._batched_model(action.shape[0])
        if model_in_axes is not None:
            st = jax.vmap(self._env.step, in_axes=(0, 0, model_in_axes))(
                state.info["st"], action, model)
        else:
            st = jax.vmap(self._env.step)(state.info["st"], action)
        prev_done = state.info["episode_done"]
        # steps: zeroed at the START of the step AFTER done (EvalWrapper reads
        # the full count at the done step itself -- brax wrapper timing)
        steps = jp.where(prev_done > 0, jp.zeros_like(state.info["steps"]),
                         state.info["steps"]) + 1.0
        trunc = jp.where(steps >= self._len, 1.0 - st.done, 0.0)
        done = jp.maximum(st.done, (steps >= self._len).astype(jp.float32))

        # episode metric aggregation (EpisodeWrapper semantics)
        em = dict(state.info["episode_metrics"])
        em["sum_reward"] = em["sum_reward"] * (1 - prev_done) + st.reward
        em["length"] = em["length"] * (1 - prev_done) + 1.0
        for k in st.metrics:
            em[k] = em[k] * (1 - prev_done) + st.metrics[k]

        # auto-reset (cached first physics state, re-drawn per-episode DR)
        first = state.info["first_st"]
        if model_in_axes is not None:
            reseeded = jax.vmap(self._env.reseed,
                                in_axes=(0, 0, model_in_axes))(
                first, st.rng, model)
        else:
            reseeded = jax.vmap(self._env.reseed)(first, st.rng)

        def pick(a, b):
            # Warp (mjx impl="warp") pools some Data leaves across envs (the
            # contact buffers: leading dim naconmax, or empty) -- no per-env
            # row to select; they are rebuilt every physics step, keep b's.
            if a.ndim == 0 or a.shape[0] != done.shape[0]:
                return b
            d = done.reshape(done.shape + (1,) * (a.ndim - 1))
            return jp.where(d > 0, a, b)

        nxt = jax.tree_util.tree_map(pick, reseeded, st)
        info = {"st": nxt, "first_st": first, "steps": steps,
                "truncation": trunc, "episode_done": done,
                "episode_metrics": em}
        return brax_base.State(pipeline_state=nxt.data, obs=nxt.obs,
                               reward=st.reward, done=done,
                               metrics=dict(st.metrics), info=info)


def crouch_obs_slots(env):
    """Observation indices of the crouch command (cmd[3]) in every stacked frame. The frame
    ends with the command vector (env_mjx._obs: ..., phase sin/cos, cmd)."""
    n_cmd = 7                     # ext_cmd: vx, vy, wz, crouch, lift, foot_dx, foot_dz
    if not getattr(env, "ext_cmd", False):
        raise ValueError("--init-norm-crouch needs an ext_cmd (7-channel command) env")
    off = int(env.obs_frame) - n_cmd + 3
    return [k * int(env.obs_frame) + off for k in range(int(env.obs_hist_len))]


def reseat_crouch_norm(restore, env, lo, hi):
    """restore = (normalizer RunningStatisticsState, policy, value): set the crouch slots'
    mean to the draw midpoint and std to the uniform draw's (>= 0.02), with summed_variance
    consistent with the stored count so the running update continues from there."""
    import numpy as _np
    norm = restore[0]
    idx = crouch_obs_slots(env)
    mean = _np.array(norm.mean, dtype=_np.float32).copy()
    std = _np.array(norm.std, dtype=_np.float32).copy()
    sv = _np.array(norm.summed_variance, dtype=_np.float32).copy()
    cnt = norm.count
    n = float(int(cnt.hi) * 2 ** 32 + int(cnt.lo)) if hasattr(cnt, "hi") else float(cnt)
    s_new = max((hi - lo) / _np.sqrt(12.0), 0.02)
    mean[idx] = 0.5 * (lo + hi)
    std[idx] = s_new
    sv[idx] = s_new ** 2 * n
    norm = norm.replace(mean=jp.asarray(mean), std=jp.asarray(std), summed_variance=jp.asarray(sv))
    return (norm,) + tuple(restore[1:]), idx


def march_obs_slots(env, chan):
    """Observation indices of command channel `chan` (4 = lift, 6 = foot dz) in every stacked frame."""
    if not getattr(env, "ext_cmd", False):
        raise ValueError("--init-norm-march needs an ext_cmd (7-channel command) env")
    off = int(env.obs_frame) - 7 + chan
    return [k * int(env.obs_frame) + off for k in range(int(env.obs_hist_len))]


def reseat_march_norm(restore, env):
    """restore = (normalizer RunningStatisticsState, policy, value): re-seat the lift (c4) and
    foot-dz (c6) command slots to this env's march draw, with summed_variance consistent with the
    stored count so the running update continues from there. A run that drew no march has std 1e-6
    there (the channels never moved), so c4 = +-1 reads as ~1e6 sigma. Mean and std come from the
    draw: a knee-high march (march_mix of the time) holds c4 = +-1, equally often, and
    c6 = dz |sin| with dz = env._march_dz. c6 stays frozen when dz is 0."""
    import numpy as _np
    norm = restore[0]
    if not env.march_mix > 0.0:
        raise ValueError("--init-norm-march needs --march-mix > 0")
    p = float(env.march_mix)                                  # the share of the time in a march
    dz = float(env._march_dz)
    rows = {4: (0.0, _np.sqrt(p))}
    e1 = p * dz * 2.0 / _np.pi                                # E[c6]
    e2 = p * dz * dz * 0.5                                    # E[c6^2]
    if dz > 0.0:
        rows[6] = (e1, _np.sqrt(max(e2 - e1 * e1, 0.0)))
    mean = _np.array(norm.mean, dtype=_np.float32).copy()
    std = _np.array(norm.std, dtype=_np.float32).copy()
    sv = _np.array(norm.summed_variance, dtype=_np.float32).copy()
    cnt = norm.count
    n = float(int(cnt.hi) * 2 ** 32 + int(cnt.lo)) if hasattr(cnt, "hi") else float(cnt)
    idx = []
    for chan, (mu, sd) in rows.items():
        sd = max(float(sd), 1e-3)                             # well above kFrozenStdMax (1e-5)
        for i in march_obs_slots(env, chan):
            mean[i], std[i], sv[i] = mu, sd, sd ** 2 * n
            idx.append(i)
    norm = norm.replace(mean=jp.asarray(mean), std=jp.asarray(std), summed_variance=jp.asarray(sv))
    return (norm,) + tuple(restore[1:]), idx


# -- the policy's initial distribution (#417, --policy-zero-init / --policy-init-std) -----------
# brax's tanh_normal policy is ONE MLP whose last layer (hidden_<n>, the highest index) emits
# 2 x act values: the Gaussian's loc (first half) and its raw scale (second half), squashed as
# scale = (softplus(raw) + min_std) x var_scale (distribution.NormalTanhDistribution; min_std 0.001,
# var_scale 1 in make_ppo_networks). Actions are tanh(loc + scale x N(0, 1)); the deterministic
# action is tanh(loc). brax's own init: every layer lecun-uniform, biases 0, so loc and raw are
# obs-dependent and non-zero at step 0. These options rewrite only that last layer's two halves;
# the shapes, the param tree and the exported format are unchanged.
def policy_init_check(args):
    """SystemExit on a bad --policy-zero-init / --policy-init-std combination."""
    zero = bool(getattr(args, "policy_zero_init", False))
    std = getattr(args, "policy_init_std", None)
    if std is not None and not std > 0.001:
        raise SystemExit("--policy-init-std wants a std > 0.001 (brax's min_std)")
    if (zero or std is not None) and getattr(args, "init_from", None):
        raise SystemExit("--policy-zero-init / --policy-init-std shape a FRESH policy's init; "
                         "--init-from replaces it with the checkpoint")


def softplus_inv(y):
    """raw with softplus(raw) = y (y > 0), in float64"""
    import numpy as _np
    y = float(y)
    return float(y + _np.log(-_np.expm1(-y)))


def shape_policy_init(policy_params, action_size, zero_mean=False, init_std=None,
                      min_std=0.001, var_scale=1.0):
    """The policy's init params with the output layer's loc half zeroed (zero_mean) and/or its
    raw-scale half set to the constant whose squashed scale is init_std (weights 0, bias
    softplus_inv(init_std / var_scale - min_std)). Everything else is returned as is."""
    layers = dict(policy_params["params"])
    last = max((k for k in layers if k.startswith("hidden_")), key=lambda k: int(k.split("_")[1]))
    kern, bias = layers[last]["kernel"], layers[last]["bias"]
    n = int(action_size)
    if kern.shape[-1] != 2 * n:
        raise ValueError(f"policy output is {kern.shape[-1]} wide, expected 2 x {n} (tanh_normal)")
    if zero_mean:
        kern = kern.at[:, :n].set(0.0)
        bias = bias.at[:n].set(0.0)
    if init_std is not None:
        raw = softplus_inv(float(init_std) / float(var_scale) - float(min_std))
        kern = kern.at[:, n:].set(0.0)
        bias = bias.at[n:].set(raw)
    layers[last] = dict(layers[last], kernel=kern, bias=bias)
    return dict(policy_params, params=layers)


def make_network_factory(args):
    """brax's make_ppo_networks with the run's sizes. Off (no --policy-zero-init, no
    --policy-init-std): that partial itself, so brax's init is untouched bit for bit. On: the same
    networks with the policy's init() wrapped by shape_policy_init."""
    factory = functools.partial(
        ppo_networks.make_ppo_networks,
        # plan-v2: Playground's proven biped sizes for precision runs
        policy_hidden_layer_sizes=(
            tuple(int(x) for x in args.policy_hidden.split(","))
            if args.policy_hidden else
            (512, 256, 128) if args.precision else (128, 128)),
        value_hidden_layer_sizes=((512, 256, 128) if args.precision
                                  else (256, 256)))
    zero = bool(getattr(args, "policy_zero_init", False))
    std = getattr(args, "policy_init_std", None)
    if not zero and std is None:
        return factory
    import dataclasses

    def shaped_factory(observation_size, action_size, **kw):
        nets = factory(observation_size, action_size, **kw)
        dist = nets.parametric_action_distribution
        pn = nets.policy_network
        min_std = float(getattr(dist, "_min_std", 0.001))
        var_scale = float(getattr(dist, "_var_scale", 1.0))

        def init(key):
            return shape_policy_init(pn.init(key), action_size, zero_mean=zero, init_std=std,
                                     min_std=min_std, var_scale=var_scale)
        return nets.replace(policy_network=dataclasses.replace(pn, init=init))
    return shaped_factory


def make_parser():
    """The CLI, shared with sim/mac_train.py (the CPU-physics + MPS trainer):
    one set of flags means one env config, whichever trainer runs it."""
    p = argparse.ArgumentParser()
    p.add_argument("--out", default="mjx_cmd_v1")
    p.add_argument("--steps", type=int, default=150_000_000)
    p.add_argument("--envs", type=int, default=2048)
    p.add_argument("--episode-seconds", type=float, default=10.0)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--entropy", type=float, default=1e-2)
    p.add_argument("--discounting", type=float, default=0.97)
    p.add_argument("--unroll", type=int, default=20)
    p.add_argument("--minibatches", type=int, default=32)
    p.add_argument("--updates", type=int, default=4)
    p.add_argument("--batch-size", type=int, default=1024)
    p.add_argument("--num-evals", type=int, default=20)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--cmd-dense", action="store_true")
    p.add_argument("--terrain", action="store_true",
                   help="train on the tiled terrain mosaic (2-6 mm carpet-like "
                        "ground, build/v6/sim/terrain_mosaic.npz; per-episode spawn = "
                        "per-episode roughness)")
    p.add_argument("--world", default=None,
                   help="train in a lab world (#419): sim/worlds/NAME.json (or a path), its walls, furniture "
                        "and clutter as static geoms on the plane, the same in both envs (sim/world_geoms.py). "
                        "One static model for every env; config.json records it as 'world'")
    p.add_argument("--world-groups", default=None,
                   help="the world's primitive groups, comma list (default wall,furniture,clutter; add cable for "
                        "the 7 mm cables, door for a door leaf)")
    p.add_argument("--world-spawn", action="store_true",
                   help="spawn each episode uniformly over the world's spawn cells (>= 0.25 m clear of every "
                        "primitive) with a uniform heading; without it, every episode starts on the home marker, "
                        "facing +x")
    p.add_argument("--world-floor-friction", action="store_true",
                   help="sliding friction per floor zone of the world (lab carpet, doorway, hallway): each surface "
                        "draws its own value per episode from its range in the world's JSON (assumed, not "
                        "measured), set under each sole pad from the zone it is in. Outside the zones --contact-mu "
                        "(or the plant's friction) holds, inside them the zone's value replaces it")
    p.add_argument("--world-room-variation", action="store_true",
                   help="a varied room per parallel env (with domain randomisation, as every walking recipe has): "
                        "the world's furniture, clutter and cables moved (0.15 m), turned (15 deg; cables any way), "
                        "resized (footprint 0.8-1.2, heights over each label's range, cable radius 2.5-5 mm) and "
                        "dropped (1 in 10), all ranges assumed; walls stay. With --world-spawn a start keeps "
                        "0.20 m from its env's own room. Off: the one literal room")
    p.add_argument("--mimic-knee-w", type=float, default=1.0,
                   help="knee weight in the gait-imitation kernel (the "
                        "lump-sum kernel let the knee stay jammed straight)")
    p.add_argument("--cmd-v-range", default="0.3,1.0",
                   help="forward-speed command range, m/s (loco_v6: "
                        "0.05,1.0 teaches the creep band the goal-homing "
                        "outer loop needs)")
    p.add_argument("--discovery", action="store_true",
                   help="stage-1 clean-physics discovery: no DR/payload/"
                        "latency/backlash/pushes (stage 2 re-hardens)")
    p.add_argument("--payload", type=float, default=0.154)   # GoPro on
    p.add_argument("--getup", action="store_true",
                   help="fall-recovery objective instead of command tracking")
    p.add_argument("--action-map", default="legacy", choices=["legacy", "full"])
    p.add_argument("--precision", action="store_true",
                   help="7-channel precision command curriculum (ext_cmd): "
                        "sidestep, backward, crouch, one-leg balance, air "
                        "circles; severe fall cost")
    p.add_argument("--xml", default=None,
                   help="the plant (default: bimo_biped_v6ar.xml, the env's and "
                        "--robot's). A basename resolves in build/v6/sim/ (make plant). bimo_biped_v6legs_meas.xml / "
                        "bimo_biped_v6ar_meas.xml: the v6 plants with the joint stops "
                        "measured on the robot 2026-11-02; under --ctrl-within-stops "
                        "their action map is the old plants', so --init-from a "
                        "v6legs/v6ar checkpoint is unchanged (not under --ctrl-physical). "
                        "bimo_biped_v6legs_meas_sole.xml: v6legs_meas with the sole friction "
                        "measured on the robot 2026-11-04 (mu 0.5, no torsional brake, pad "
                        "priority, flat pads; pair it with --contact-mu, never --contact-torsion "
                        "at the old 0.001,0.02)")
    p.add_argument("--robot", action="store_true",
                   help="train on the ROBOT's plant (robot_plant.py): "
                        "bimo_biped_v6ar.xml, the 12 leg joints as the "
                        "policy, neck (and arms, where the plant has them) "
                        "held at the walking pose, Plan B servo stiffness, "
                        "hip flexion -120 deg, no payload (the camera is in "
                        "the head), the sole-level imitation reference, no "
                        "recovery slots. Explicit flags below still override")
    p.add_argument("--servo-kp-scale", default=None,
                   help="per-servo position-loop stiffness multiplier on kp "
                        "and kd: a preset (stock, planb, robot, asbuilt) or "
                        "role/actuator=factor pairs, e.g. "
                        "'hip_roll=4,ankle_roll=4,knee=4'. asbuilt = the gains "
                        "the robot arms with (firmware/main/servo_gains.h: "
                        "factory P 32 / D 32, measured at 2.8x the model on "
                        "the STS3215s, neck and arms included, and 4x on the "
                        "STS3250 hip rolls) -- the only preset a deployable "
                        "policy may train on. "
                        "config.json records the resolved {actuator: factor}")
    p.add_argument("--mimic-lift", type=float, default=0.0,
                   help="imitation reference: the swing sole rises this high (m, IK "
                        "from the home pose) at any walking speed; 0 = the knee-bend "
                        "reference, which lifts the robot's foot only 0-2 cm")
    p.add_argument("--mimic-sway", type=float, default=0.0, metavar="M",
                   help="imitation reference: while walking, the torso shifts this far "
                        "(m) toward the stance foot (hip + ankle roll, sole level; "
                        "walker_env.mimic_sway_coefs). 0 = none: the reference holds the "
                        "rolls at the standing pose, which pays AGAINST weight transfer "
                        "(the 2026-11-09 robot never unloaded its R foot)")
    p.add_argument("--mimic-sway-lead", type=float, default=None, metavar="RAD",
                   help="--mimic-sway's phase lead over the swing clock (default 0.785)")
    p.add_argument("--mimic-march", type=float, default=0.0, metavar="M",
                   help="imitation reference during a gait-clock march (--march-mix): the "
                        "swing sole rises this high (m, IK, <= 0.08) on the gait clock "
                        "with --mimic-sway's lateral shift and no stride. 0 = the "
                        "reference is off during a march (a lifted command gates "
                        "w_mimic). Needs --mimic-lift, the gait clock, no --march-hz")
    p.add_argument("--mimic-dwell", type=float, default=0.0, metavar="D",
                   help="double support in the imitation reference and the --w-feet-phase "
                        "targets: each half cycle keeps the swing foot down for its first "
                        "and last D/2 and swings in the middle 1-D; with --mimic-sway the "
                        "torso crosses over in the middle of that band and holds the full "
                        "shift through the swing (the host stepper's shift-wait-lift shape; "
                        "walker_env.dwell_swing). 0 = the plain clock. Slow --gait-freq by "
                        "1-D to keep the swing duration")
    p.add_argument("--mimic-volume-ref", action="store_true",
                   help="#263: the imitation reference for the whole command volume "
                        "(--cmd-volume): a lateral stride steps the leading foot out and "
                        "closes the trailing one to the home width (track_host's sideways "
                        "step) instead of swinging both feet -/+ about home, which landed "
                        "the closing foot on or across the other at |vy| above ~0.04 m/s; "
                        "and the stride saturates along the command's own direction, so a "
                        "diagonal keeps its heading and a fast back + turn keeps its stride "
                        "difference (walker_env.mimic_lead_out). Off = the cardinal-band "
                        "reference")
    p.add_argument("--mimic-turn-ref", action="store_true",
                   help="#263, REQUIRES --mimic-volume-ref: the imitation reference turns with "
                        "the hip yaws. Per step the stance sole yaws back about its hip by "
                        "wz/(2f), so the reference yaws the body wz/f per cycle in single "
                        "support (without it the hip yaws stay at home and the reference never "
                        "turns the body). Lead foot out: the turn-side foot lands toe-out, the "
                        "other closes parallel, and the turn-side foot stands out (0.3 rad "
                        "hip roll per rad of toe-out) for heel room. Sole yaw capped at "
                        "0.35 rad (wz 1 rad/s at 0.75 Hz unsaturated), on the volume "
                        "reference's one saturation scale "
                        "(walker_env.mimic_turn_out). Do not combine with --w-hip-yaw, which "
                        "pays against the yaws. Off = hip yaws held at home")
    p.add_argument("--mimic-volume-cal", action="store_true",
                   help="#263, REQUIRES --mimic-volume-ref: calibrate the imitation reference's "
                        "travel to the command. The fixed stride gains (hip pitch 1.4 v/f, hip "
                        "roll 1.1 vy/f) over-travel 1.2-1.44x the command below saturation; "
                        "with this flag each stride amplitude is the one whose stance sweep, by "
                        "forward kinematics of the env's own plant at its default pose, travels "
                        "v/f per cycle (1.00x up to the saturation scale, which is unchanged: "
                        "the hip-pitch cap still limits a fast back stride, -0.4 m/s at 0.75 Hz "
                        "to 0.72x). Works with --mimic-turn-ref (walker_env.mimic_travel_cal). "
                        "Off = the fixed gains")
    p.add_argument("--floor-contacts", choices=["all", "feet"], default="all",
                   help="training-only collision set: 'feet' lets only the sole "
                        "pads touch the floor (MJX contact slots 182 -> 56 on the "
                        "robot plant); the referee always grades with 'all'")
    p.add_argument("--mjx-impl", choices=["jax", "warp"], default="jax",
                   help="physics backend: MJX's JAX pipeline, or MuJoCo Warp "
                        "(CUDA kernels; flat floor only)")
    p.add_argument("--mimic-sole-level", action="store_true",
                   help="imitation reference: ankle pitch solved level from "
                        "the joint axes (the robot preset sets it)")
    p.add_argument("--fall-cost", type=float, default=None)
    p.add_argument("--family", choices=["all", "loco", "skills", "getup"],
                   default="all",
                   help="specialist policy family (plan v2 / progress "
                        "review 2026-07-22): restricts the command mix so "
                        "each policy masters one skill family")
    p.add_argument("--w-mimic", type=float, default=None)
    p.add_argument("--kick-range", default=None,
                   help="velocity-kick magnitudes, e.g. 0.05,0.3 (m/s)")
    p.add_argument("--push-prob", type=float, default=None,
                   help="per-step perturbation probability")
    p.add_argument("--push-force", type=float, default=None,
                   help="torso shove force (N, held one control step), and "
                        "shoves instead of the --precision preset's velocity "
                        "kicks (--kick-range). The referee's push-stress grade "
                        "is eval_precision.py --push-force/--push-prob")
    p.add_argument("--walk-submix", default=None,
                   help="backward,sidestep fractions of walk commands, "
                        "e.g. 0.25,0.30")
    p.add_argument("--recover-mix", type=float, default=None,
                   help="override the fraction of recovery-start episodes "
                        "(1.0 = a dedicated recovery expert)")
    p.add_argument("--recover-start-mix", default=None,
                   help="ragdoll,kneel,squat,sit fractions, e.g. 0.2,0.2,0.2,0.4")
    p.add_argument("--w-pitch-rate", type=float, default=None,
                   help="override torso roll/pitch-rate penalty (smoothness)")
    p.add_argument("--w-pitch-hinge", type=float, default=None,
                   help="quadratic penalty on |torso pitch| past the deadband "
                        "(the direct lever on the forward-lean 'controlled "
                        "fall'; 0 = off, the default)")
    p.add_argument("--pitch-deadband", type=float, default=None,
                   help="free torso-pitch band in DEGREES before "
                        "--w-pitch-hinge bites (default 5)")
    p.add_argument("--w-action-rate", type=float, default=None)
    p.add_argument("--w-action-acc", type=float, default=None,
                   help="weight on the action's second difference sum (a_t - 2a_t-1 + a_t-2)^2 "
                        "(smooth starts and stops; default 0)")
    p.add_argument("--w-residual", type=float, default=None,
                   help="#417: weight on mean(action^2) over the policy joints, every tick (the "
                        "clipped policy action, before loop-gain DR). Under --walk-ref-residual "
                        "action 0 is the reference, so this prices leaving it. Default 0 = off")
    p.add_argument("--w-gyro-hinge", type=float, default=None,
                   help="weight on max(|torso angular velocity| - --gyro-hinge, 0)^2: the "
                        "firmware flail guard's quantity (EMA(|gyro|) > 1.5 rad/s trips it); "
                        "default 0 = off")
    p.add_argument("--gyro-hinge", type=float, default=None,
                   help="free |gyro| band in rad/s before --w-gyro-hinge bites (default 1.2)")
    p.add_argument("--w-qacc", type=float, default=None,
                   help="weight on sum qdd^2 of the servo DOFs, qdd = the tick's mean joint "
                        "acceleration in rad/s^2 (default 0)")
    p.add_argument("--w-overload", type=float, default=None,
                   help="price servo load above --overload-soft (env_mjx w_overload): the duty the "
                        "STS3215's overload protection compares, |tau / stall + qd / w0| (#365)")
    p.add_argument("--overload-soft", type=float, default=None, metavar="FRAC",
                   help="the load above which --w-overload charges (default 0.7; the servo trips at 0.8)")
    p.add_argument("--w-joint-speed", type=float, default=None,
                   help="weight on sum max(|qd| - soft, 0)^2 over the servo DOFs, rad/s (default 0): "
                        "a soft speed cost, trading against the gait; see env_mjx")
    p.add_argument("--joint-speed-soft", type=float, default=None, metavar="DEG_S",
                   help="the speed above which --w-joint-speed charges, deg/s (default 120)")
    p.add_argument("--w-symmetry", type=float, default=None,
                   help="gait-symmetry penalty: on touchdown, the swing-duration\nmismatch vs the other foot. Was pinned at 1.0 and untunable until 2026-08-06.")
    p.add_argument("--w-power", type=float, default=None)
    p.add_argument("--w-foot-under", type=float, default=None,
                   help="raised-foot-under-hip kernel (knee-flexion lifts)")
    p.add_argument("--w-up-vel", type=float, default=None,
                   help="momentum-friendly rise incentive while down")
    p.add_argument("--joint-frictionloss", type=float, default=None,
                   help="Coulomb friction per actuated DOF (N*m; default keeps "
                        "the loco default 0.05). The powered STS3215/3250 "
                        "gearbox backdrive stiction measures ~0.35 N*m "
                        "(off_frictionloss) -- pass that for a plant whose "
                        "static pose-hold matches hardware")
    p.add_argument("--act-delay-extra", default=None,
                   help="per-servo EXTRA dead time in control ticks on top of the --act-delay-max "
                        "(or per-servo --act-delay-types) per-episode draw: "
                        "a preset (sts2026: the STS3215s +3 ticks behind the STS3250 hip rolls, "
                        "2026-11-01 loaded step responses) or role/actuator=ticks pairs")
    p.add_argument("--act-lag-scale", default=None,
                   help="per-servo multiplier on the --act-lag pole: a preset (sts2026: hip_roll "
                        "x4, the STS3250 rises ~4x faster) or role/actuator=x pairs")
    p.add_argument("--servo-kd", type=float, default=None,
                   help="servo position-loop damping reference, N*m*s/rad (default 0.25; "
                        "--servo-kp-scale multiplies it with kp). The 2026-11-01 roll sweep "
                        "fits the robot's servos far less damped than the model "
                        "(experiments/one-leg-stand/2026-11-01-floors-fit.md)")
    p.add_argument("--servo-joint-damping", type=float, default=None,
                   help="viscous damping on every servo DOF, N*m*s/rad (default 0.1)")
    p.add_argument("--floor-contact", default=None,
                   help="k_lo,k_hi,b_lo,b_hi: per-env foot/floor contact DR, stiffness k "
                        "(1/s^2) and damping b (1/s) drawn log-uniformly, solref=(-k,-b) on "
                        "the floor and the sole pads; needs DR on (--precision). The carpet.."
                        "hard range of experiments/one-leg-stand/2026-11-01-floors-fit.md")
    p.add_argument("--contact-mu", default=None,
                   help="lo,hi: per-env EFFECTIVE foot/floor sliding friction, one draw set on "
                        "the floor AND the sole pads (MuJoCo takes the max of the pair, so the "
                        "floor-only friction DR never goes below the pads' 1.0); replaces the "
                        "floor friction draw; needs DR on (--precision). experiments/policy/friction-dr")
    p.add_argument("--contact-torsion", default=None,
                   help="lo,hi m: per-env torsional friction on the floor and the sole pads "
                        "(plant: 0.02); needs DR on (--precision)")
    p.add_argument("--joint-frictionloss-range", default=None,
                   help="lo,hi N*m: per-env joint friction DR (one draw for "
                        "every servo DOF), e.g. 0.05,0.5; needs DR on "
                        "(--precision). The referee grades at "
                        "--joint-frictionloss")
    p.add_argument("--servo-3250", default=None,
                   help="comma roles/actuators given the STS3250 stall/speed "
                        "envelope on top of the robot's (e.g. knee): a servo-set study")
    p.add_argument("--servo-envelope", default=None,
                   help="role_or_actuator=STALL:W0[,...]: a measured torque-speed envelope, stall "
                        "torque and no-load speed as ratios to the STS3215 model (2.94 N*m, "
                        "4.04 rad/s per 12 V), e.g. hip_pitch=1.3:1.5,knee=1.0:1.1 (the fit of "
                        "experiments/policy/actuator-refit/refit.py); applied after --servo-3250. "
                        "The referee inherits it from config.json (servo_types)")
    p.add_argument("--supply-sag-ohm", default=None,
                   help="supply SAG under load (#6): V = V0 - R x I_bus per physics substep, V0 = "
                        "the supply voltage, I_bus the summed servo current (the bridge model, "
                        "each servo by its own type, capped at its real stall current); stall "
                        "torque and no-load speed scale with V/V0. R ohms "
                        "fixed ('0.44', the 2026-11-03 bench supply) or 'LO:HI' drawn per "
                        "episode. Off by default (sim/supply_sag.py; both envs). config.json "
                        "records it; the CPU referee inherits it")
    p.add_argument("--servo-thermal", default=None,
                   help="servo TEMPERATURE and the 70 degC over-temperature cutoff (#6): per servo a "
                        "first-order thermal node heated by K_CU tau^2 (tau_th 8 / 14 min, Rth 16 / 30 "
                        "K/W for the STS3215 / STS3250, fitted on the flight records' register 63); a "
                        "servo at 70 degC goes limp for the rest of the episode. The value is the start "
                        "temperature, degC: fixed ('29', a robot at its idle equilibrium) or 'LO:HI' "
                        "drawn per episode per servo (e.g. '29:69', a robot that has been working). Off "
                        "by default (sim/servo_thermal.py; both envs). config.json records it; the CPU "
                        "referee inherits it")
    p.add_argument("--supply-voltage", type=float, default=None,
                   help="servo bus volts the envelope scales with (default 11.1; the robot's "
                        "servos read ~12.0 V on the board, flight 2026-11-03)")
    p.add_argument("--robot-arms", action="store_true",
                   help="with --robot: the policy drives the shoulders and "
                        "elbows (the neck stays held); for the get-up")
    p.add_argument("--rise-ref", default=None,
                   help="recorded get-up reference .npz (sim/record_getup_ref.py): "
                        "replaces the staged rise; recovery starts are RSI along it")
    p.add_argument("--rise-ref-et", type=float, default=None,
                   help="m: end a not-yet-recovered recovery episode when the pelvis strays "
                        "this far from the reference's (DeepMimic early termination)")
    p.add_argument("--rise-ref-residual", type=float, default=None,
                   help="rad: residual get-up -- while down, target = the recorded reference + "
                        "this x action (needs --rise-ref)")
    p.add_argument("--rise-ref-hold", action="store_true",
                   help="no handover at recovered: the residual reference map and the rise-ref/"
                        "root tracking keep running after the held stand (get-up campaign 2026-10-23)")
    p.add_argument("--rise-ref-et-hold", action="store_true",
                   help="with --rise-ref-hold and --rise-ref-et: keep the early termination after "
                        "the held stand, so sinking out of the stand ends the episode (get-up "
                        "campaign 2026-10-28)")
    p.add_argument("--w-rise-root", type=float, default=None,
                   help="DeepMimic root tracking while down: kernel on pelvis height + torso up-z vs "
                        "the recorded reference (needs --rise-ref)")
    p.add_argument("--walk-ref", default=None,
                   help="#417: the analytic walking reference (sim/walk_ref_analytic.py): "
                        "'analytic' = sim/walk_ref_v6ar.npz, 'analytic2' = version 2 "
                        "sim/walk_ref_v6ar_v2.npz, 'analytic3' = version 3 (the arm servos "
                        "as the wall signal) sim/walk_ref_v6ar_v3.npz, 'analytic4' = version 4 (v3 + "
                        "a forward lean at the wall) sim/walk_ref_v6ar_v4.npz, 'analytic5' = version 5 "
                        "(v4 + a 0.08 s wall ramp-in and walk-onset terms) sim/walk_ref_v6ar_v5.npz, 'analytic6' = "
                        "version 6 (v5 + the stand's per-leg calibration estimate from the leg servos' error, "
                        "#417 section 24) sim/walk_ref_v6ar_v6.npz, 'analytic7' = version 7 (v6 + section 26's "
                        "changes) sim/walk_ref_v6ar_v7.npz, 'analytic8' = version 8 (v7 + the forward range "
                        "sensor as a second wall trigger; needs --range-sensor; section 28) sim/walk_ref_v6ar_v8.npz, "
                        "'analytic9' = version 9 (v8 with the range trigger's own reaction: a turn without the "
                        "back-off; needs --range-sensor; section 29) sim/walk_ref_v6ar_v9.npz, 'analytic10' = "
                        "version 10 (v7, no range sensor, with the weight shift of a sidestep; "
                        "2026-12-31-walk-v10-reach.md) sim/walk_ref_v6ar_v10.npz, 'analytic11' = version 11 (v10 with "
                        "the wide reach and version 9's range reaction; needs --range-sensor; "
                        "2027-01-01-walk-v10r-range.md) sim/walk_ref_v6ar_v11.npz, or an "
                        "npz path (absolute or under "
                        "sim/). Evaluated every tick at the command and the gait clock; the "
                        "imitation reference (--w-mimic) tracks it instead of the joint "
                        "sinusoid. Loco family, needs the gait clock (--gait-freq)")
    p.add_argument("--walk-ref-residual", type=float, default=None,
                   help="rad, needs --walk-ref: residual walk -- the leg targets are "
                        "clip(reference + this x action); action 0 walks the reference open "
                        "loop. Train a FRESH policy (no --init-from: a free policy's actions "
                        "mean something else here)")
    p.add_argument("--walk-ref-residual-pitch", type=float, default=None,
                   help="rad, needs --walk-ref-residual (#417 R7): the residual scale for the sagittal "
                        "chain (both legs' hip pitch, knee and ankle pitch) instead of "
                        "--walk-ref-residual; every other joint keeps --walk-ref-residual. 0 = those "
                        "channels do nothing. The policy still has 12 actions. Default off "
                        "(bit-identical); config.json records walk_ref_residual_pitch, the referee "
                        "and the distil inherit it")
    p.add_argument("--walk-ref-residual-pitch-react", type=float, default=None,
                   help="rad, needs --walk-ref-residual-pitch, --walk-ref analytic3/analytic4/analytic5 and "
                        "--walk-ref-feedback (#417 R8): the sagittal chain's residual scale while "
                        "v3's wall reaction is engaged, blended with --walk-ref-residual-pitch by the "
                        "reaction's own level h (0.2 s ramp in at a shoulder trigger, held through "
                        "the 2.5 s back-off and turn, 0.5 s out): pitch + (this - pitch) h. The "
                        "policy still has 12 actions and the same 165 observations. Default off "
                        "(bit-identical); config.json records walk_ref_residual_pitch_react, the "
                        "referee and the distil inherit it")
    p.add_argument("--range-sensor", action="store_true",
                   help="#417 section 28: a simulated forward range sensor on the torso front (sim/range_sensor.py: "
                        "a VL53-class time-of-flight ray, by default from (0.10, 0, 0.07) m in the torso frame "
                        "tilted 15 deg down, 2 m max, 50 Hz, one tick late, noise 5 mm + 1 %%, 1 mm steps; mount "
                        "tilt +-2 deg and bias +-10 mm per episode under DR) -- it sees the floor and the lab "
                        "world's static geoms, never the robot. --walk-ref analytic8 / 9 / 11 trigger "
                        "their wall reaction "
                        "from it; --obs-range puts it in the observation. Default off (bit-identical); config.json "
                        "records range_sensor (the resolved parameters), the referee and the distil inherit it")
    p.add_argument("--range-sensor-set", default=None, metavar="K=V[,K=V]",
                   help="needs --range-sensor: override its parameters (range_sensor.DEFAULTS: mount_x/y/z, "
                        "tilt_deg, fan_deg, max_range, noise_mm, noise_frac, quant_mm, dropout, tilt_dr_deg, "
                        "bias_dr_mm, tilt_off_deg, bias_mm)")
    p.add_argument("--obs-range", action="store_true",
                   help="needs --range-sensor (#417 section 28): the observation frame gains the nearest delivered "
                        "range reading (m) after the command (165 -> 168 with the 3-frame history; the mirror "
                        "loss keeps it). Default off; config.json records obs_range, the distil inherits it")
    p.add_argument("--walk-ref-feedback", action="store_true",
                   help="needs --walk-ref: the reference runs its IMU feedback (stance ankles and "
                        "torso pitch from the tilt and the gyro; walk_ref_analytic.fb_step)")
    p.add_argument("--ctrl-physical", action="store_true",
                   help="the policy commands the joints' whole mechanical stops (the CAD "
                        "envelope) instead of the plant's ctrlrange training range (get-up)")
    p.add_argument("--ctrl-within-stops", action="store_true",
                   help="clip the policy range (the plant's ctrlrange) to the joints' "
                        "mechanical stops: the v6 ankle's ctrlrange is +-45 deg, its "
                        "stop +-40, so a full-map +-1 would drive it 5 deg into the "
                        "stop on hardware (2026-10-30). config.json records it")
    p.add_argument("--gravity-scale", type=float, default=None,
                   help="scale gravity in the TRAINING env (curriculum: learn a get-up under "
                        "reduced gravity, then anneal to 1.0); the referee always grades at 1.0")
    p.add_argument("--rise-ref-rsi-window", default=None,
                   help="lo,hi fractions of the reference where RSI starts are drawn "
                        "(default 0,0.85); e.g. 0.5,0.85 practises the crouch -> stand")
    p.add_argument("--rise-ref-s2", type=float, default=None,
                   help="rise-reference tracking kernel denominator (rad^2 summed over the "
                        "policy joints; default 2.0 -- smaller = stricter tracking)")
    p.add_argument("--rise-ref-rsi", type=float, default=None,
                   help="P(recovery start at a random reference phase) (default 0.7)")
    p.add_argument("--w-rise-ref", type=float, default=None,
                   help="override the staged-rise reference weight")
    p.add_argument("--turn-emph", action="store_true",
                   # NOTE the %%: argparse %-formats help strings, and python
                   # 3.14 VALIDATES them inside add_argument -- the bare "85%"
                   # made every train_mjx.py invocation die with "badly formed
                   # help string" on 3.14 (found while adding --quantize)
                   help="sustained-turn command emphasis (loco_v5t): 85%% of "
                        "forward walks turn, |wz| floored at 0.25 rad/s")
    p.add_argument("--track-w-sigma", type=float, default=None, metavar="RAD_S",
                   help="width of the yaw-rate tracking kernel exp(-((wz - cmd_w)/sigma)^2), "
                        "rad/s (default 0.5). At 0.5 a half-rate turn at 0.4 rad/s still earns "
                        "85%% of the kernel, so nothing pushes a walking turn to the full rate "
                        "(12-09 compass analysis); 0.25 pays it 53%%")
    p.add_argument("--w-heading", type=float, default=None,
                   help="integrated-heading kernel weight (turn-to-face "
                        "authority; loco family experiment 2026-07-23)")
    p.add_argument("--w-com-stance", type=float, default=None,
                   help="CoM-over-stance-foot kernel while lifted "
                        "(knee-flexion balance lifts)")
    p.add_argument("--march-mix", type=float, default=None,
                   help="fraction of ext_cmd episodes drawn as a KNEE-HIGH "
                        "march: marching in place with alternating "
                        "exaggerated knee lifts (swing sole raised to the "
                        "opposite knee's standing height, ~2x normal swing "
                        "clearance) at zero net translation. Expressed "
                        "through the existing 7 command channels; pair with "
                        "--w-knee-high to pay for the clearance")
    p.add_argument("--march-lift", type=float, default=None, metavar="M",
                   help="the march's peak commanded swing-sole height (m, lift_height + c6): "
                        "default = the opposite knee's standing height, 18 cm on the legs "
                        "plant, which the link cannot send (c6 <= 5 cm). A value such as "
                        "0.06 (c6 stays 0) or 0.08 (c6 up to 2 cm) is a march the robot can "
                        "be commanded at a slow clock")
    p.add_argument("--w-mirror-loss", type=float, default=None,
                   help="mirror-symmetry auxiliary loss weight: penalize "
                        "|policy(mirror(obs)) - mirror(policy(obs))| on the "
                        "pre-tanh action mean, using the physics-verified "
                        "signed permutations in mirror.py (tests/"
                        "test_mirror.py). The structural answer to the "
                        "20-35%% gait asymmetry that w-symmetry reward "
                        "pressure provably does not fix (2026-08-14)")
    p.add_argument("--mimic-crouch-gate-knee", action="store_true",
                   help="knee-only crouch gate: during cmd[3]<0.97 zero the "
                        "knee+ankle mimic components, keep hip swing/phase "
                        "paying (alternative to --mimic-crouch-gate)")
    p.add_argument("--mimic-crouch-gate", action="store_true",
                   help="mimic term off while a crouch is commanded "
                        "(cmd[3] < 0.97): the zero-velocity reference has "
                        "straight knees and fought every crouch (2026-09-08)")
    p.add_argument("--clock-freeze-stand", action="store_true",
                   help="hold the gait-clock phase at a plain stand: the "
                        "sin/cos obs stop oscillating, removing the rhythmic "
                        "drive the policy otherwise must ignore to stand "
                        "still (2026-08-12)")
    p.add_argument("--clock-coast-stand", type=float, default=None, metavar="PHASE",
                   help="at a plain stand the gait clock keeps its rate until the "
                        "phase reaches PHASE (rad), then holds: the firmware's "
                        "`standclock coast` (default target pi/2 = 1.5708, measured "
                        "on the robot 2026-11-02). Exclusive with --clock-freeze-stand")
    p.add_argument("--gait-freq", default=None, metavar="LO,HI",
                   help="per-episode gait-clock draw, lo,hi Hz (default 1.25,1.75; "
                        "at least walker_env.GAIT_FREQ_MIN, 0.4). config.json records it as "
                        "gait_freq_range: the referee and grader run the policy at the "
                        "midpoint and gen_obs_spec.py emits that as obs::kGaitFreqHz")
    p.add_argument("--w-squeeze", type=float, default=None,
                   help="stand-gated L1 penalty on the servo position error "
                        "|served target - q| (rad, less the backlash band): the "
                        "robot's armed stand drew ~1 W on targets the legs cannot "
                        "reach vs 0.05-0.19 W for a static hold (2026-11-02)")
    p.add_argument("--squeeze-lash-band", action="store_true",
                   help="--w-squeeze ignores errors inside half the backlash (the sim PD's "
                        "dead zone); default: the full error the servo's encoder sees")
    p.add_argument("--stop-grace-s", type=float, default=None,
                   help="keep the gait shaping on this many seconds after a "
                        "walk -> stand stop, so the closing step is shaped "
                        "like a walking step (the referee's walk_steps counts "
                        "steps that begin within 0.4 s of the stop; "
                        "2026-10-29). Reward only: obs and clock unchanged")
    p.add_argument("--w-still", type=float, default=None,
                   help="stand-gated joint-velocity penalty (-w*sum(dq^2) "
                        "while commanded to plain-stand): pays for stillness "
                        "itself, not just small corrections (2026-08-12)")
    p.add_argument("--w-stand-zero", type=float, default=None,
                   help="stand-gated action-magnitude penalty: zero command "
                        "-> zero action -> home pose (Tom 2026-09-04)")
    p.add_argument("--w-stand-home", type=float, default=None,
                   help="stand-gated L1 pull of the served target onto home, "
                        "radians (rest = home; replaces --w-stand-zero)")
    p.add_argument("--crouch-pose-ref", action="store_true",
                   help="mimic reference = the bench level-foot squat under a "
                        "crouch command; height targets use the feasible depth")
    p.add_argument("--crouch-theta-max-deg", type=float, default=None)
    p.add_argument("--crouch-deep-ref", default=None,
                   help="hip,knee,ankle deg at crouch 0.7 (2026-09-13 robot "
                        "target: -65,-95,-40); replaces the level-foot family")
    p.add_argument("--crouch-rsi-mix", type=float, default=None,
                   help="fraction of env slots starting IN the squat reference "
                        "(reference-state initialization; needs --crouch-pose-ref)")
    p.add_argument("--w-crouch-pull", type=float, default=None,
                   help="dense L1 pull onto the squat reference (stationary crouch only)")
    p.add_argument("--w-hip-yaw", type=float, default=None,
                   help="sum(hip_yaw^2) penalty, ungated (2026-09-11)")
    p.add_argument("--w-crouch-track", type=float, default=None,
                   help="tight crouch-depth kernel, active under a crouch command")
    p.add_argument("--crouch-track-sigma", type=float, default=None)
    p.add_argument("--crouch-release", action="store_true",
                   help="release w_still/w_stand_com gates while a crouch is commanded")
    p.add_argument("--w-stand-com", type=float, default=None,
                   help="stand-gated CoM-over-midfoot kernel: a torque-off "
                        "stand only survives if the CoM stays within ~16 mm "
                        "of the support center (backdrive friction 0.35 Nm); "
                        "the v21 line stands 28 mm aft and topples "
                        "(stand_off 0/8, 2026-08-19)")
    p.add_argument("--speed-clock", action="store_true", default=None,
                   help="scale the gait clock with commanded planar speed "
                        "(sqrt law, x1.0 at 0.35 m/s, clip [0.7, 1.7]): the "
                        "schedule-pinned cadence capped speed at ~0.37 m/s "
                        "and made the 1.0 Hz metronome unreachable "
                        "(2026-08-25)")
    p.add_argument("--speed-clock-hi", type=float, default=None,
                   help="upper clip of the speed-clock multiplier. 1.7 "
                        "(2.55 Hz) exceeds the measured STS3215 swing-speed "
                        "envelope and cost the top end (v24clockv); 1.25 "
                        "(~1.9 Hz) stays inside it (2026-08-26)")
    p.add_argument("--w-stand-knee", type=float, default=None,
                   help="stand-gated knee-angle kernel toward +0.10 rad: a "
                        "dead-straight knee sag-collapses under torque-off "
                        "(knee+ankle fold together); the physics sweep says "
                        "a slight bias holds at ~5 cm (2026-08-24)")
    p.add_argument("--w-contact-sched", type=float, default=None,
                   help="clock cadence enforcement: each foot earns +-w for "
                        "matching the schedule's stance/swing flag (left "
                        "swings on sin>0, duty band 0.4). w_feet_phase only "
                        "shapes swing height; this pays for the TIMING -- "
                        "the 2026-08-17 'limp' is surge-stall cadence, not "
                        "left/right bias")
    p.add_argument("--sched-duty", type=float, default=None,
                   help="stance window edge in sin units for "
                        "--w-contact-sched (default 0.4 ~= 63%% stance)")
    p.add_argument("--ext-mix", default=None,
                   help="override the ext_cmd command mix as 7 comma floats "
                        "(stand,crouch,balance,air-circle,pivot,march,sway; "
                        "remainder = walk). Applied AFTER the family preset, "
                        "so a loco run can buy back the drill commands the "
                        "preset zeroes (weight_shift/metronome scenarios, "
                        "2026-08-06). Obs contract untouched")
    p.add_argument("--march-hz", type=float, default=None,
                   help="commanded march cadence in full L/R cycles per "
                        "second (1.0 = 0.5 s per lift). Omitted/0 alternates "
                        "on the gait clock instead, inheriting its 1.25-1.75 "
                        "Hz draw -- only ~165 ms of upswing to reach knee "
                        "height. A pinned cadence decouples march swing "
                        "timing from the gait-clock obs channel by design")
    p.add_argument("--w-foot-cross", type=float, default=None,
                   help="feet-crossing penalty weight (preset 0.5)")
    p.add_argument("--foot-cross-sep", type=float, default=None,
                   help="lateral sole separation (m) below which the "
                        "feet-crossing penalty pays (default 0.051)")
    p.add_argument("--w-low-swing", type=float, default=0.0,
                   help="per-step clearance penalty (Tom 2026-10-24: every foot "
                        ">= 3 cm on every step): on touchdown of a >= 3-tick "
                        "swing, w x (3 cm - sole peak) / 3 cm, under ANY command "
                        "(the start and stop steps included); 0 = off")
    p.add_argument("--low-swing-clear", type=float, default=None, metavar="M",
                   help="the clearance target of --w-low-swing, and the clearance gate of "
                        "--w-walk-shift, in m (default 0.03, the referee's walk_steps rule; "
                        "lower it with a low --mimic-lift, which the fixed 3 cm fought)")
    p.add_argument("--w-walk-shift", type=float, default=None,
                   help="walking weight-transfer reward (default 0 = off; needs the gait "
                        "clock): under a moving command, per leg, its _mimic_ref swing "
                        "activity x exp(-(d/--walk-shift-sigma)^2) x clip(clearance / "
                        "--low-swing-clear, 0, 1), d = horizontal CoM to the stance sole; "
                        "see env_mjx")
    p.add_argument("--walk-shift-sigma", type=float, default=None, metavar="M",
                   help="--w-walk-shift's CoM kernel width, m (default 0.015)")
    p.add_argument("--swing-height", type=float, default=None,
                   help="swing-foot peak height target for w_feet_phase (m; preset 0.06)")
    p.add_argument("--w-feet-phase", type=float, default=None,
                   help="swing-height tracking kernel weight (preset 1.0)")
    p.add_argument("--feet-phase-s2", type=float, default=None,
                   help="swing-height kernel denominator (m^2; default 0.004 = "
                        "sigma 6.3 cm -- a 1 cm shuffle still earns 0.5 of a "
                        "6 cm target; 0.002 halves that)")
    p.add_argument("--w-march-unload", type=float, default=None,
                   help="UNGATED march lift term weight (default off): during a gait-clock "
                        "march, 0.5 (u + h) for the COMMANDED swing foot whether or not it "
                        "is up: u = its static unloading (the CoM's progress from the swing "
                        "sole to the stance sole, 0..1), h = its sole height / (lift_height "
                        "+ c6), clipped to 1 (walker_env.march_unload_term)")
    p.add_argument("--w-march-both", type=float, default=None,
                   help="TWO-FOOT (AND) march term weight (default off): during a gait-clock "
                        "march, min over the two feet of each foot's best 0.5 (u + h) (the "
                        "--w-march-unload score) over its last completed commanded swing, so a "
                        "one-legged march earns only the planted foot's unloading "
                        "(walker_env.march_both_update; #137, 2026-11-13)")
    p.add_argument("--w-knee-high", type=float, default=None,
                   help="knee-high clearance kernel weight: fraction of the "
                        "commanded swing height (lift_height + c6) the swing "
                        "sole reaches, on the correct one-foot contact "
                        "pattern (skill kernel for --march-mix)")
    p.add_argument("--init-from", default=None,
                   help="warm-start from sim/runs/<name>/params.pkl (same "
                        "objective only -- objective changes need from-"
                        "scratch, a lesson learned three times over)")
    p.add_argument("--policy-hidden", default=None,
                   help="policy MLP hidden widths, comma list (default "
                        "512,256,128 with --precision, else 128,128); "
                        "128,128 trains the firmware-sized net directly, no "
                        "distill (the value net keeps its size)")
    p.add_argument("--policy-zero-init", action="store_true",
                   help="#417: zero the policy's output layer for the action MEAN (weights and "
                        "bias), so the initial policy's mean action is exactly 0 for every "
                        "observation (under --walk-ref-residual: the reference). The value net "
                        "and the hidden layers keep brax's init. Fresh policies only")
    p.add_argument("--policy-init-std", type=float, default=None,
                   help="#417: the initial exploration std S of the action distribution, the "
                        "same for every observation and action: the Gaussian's scale BEFORE "
                        "brax's tanh squash (scale = softplus(raw) + min_std 0.001; set through "
                        "the output bias of the scale half, its weights zeroed). Still learned. "
                        "brax's default init leaves the raw scale a lecun-uniform function of "
                        "the obs (scale ~0.7 at a zero raw). Fresh policies only")
    p.add_argument("--hip-flex", type=float, default=None,
                   help="widen hip flexion to this many degrees (study: >=95)")
    p.add_argument("--getup-mix", default="1,0,0",
                   help="getup reset mix: ragdoll,kneel,squat fractions")
    p.add_argument("--quantize", action="store_true",
                   help="STS3215 encoder realism: joint pos/vel observations "
                        "and commanded targets quantized to the servo tick "
                        "grid (4096/rev) and reg-58 integer steps/s -- the "
                        "SIL boundary, inside training")
    p.add_argument("--cmd-resample-s", default="2.5,4.5",
                   help="command hold before resample, lo,hi seconds "
                        "(2026-09-13: the referee's squat_reps cycles 1.5 s "
                        "holds, faster than the 2.5-4.5 s default ever "
                        "trains; 1.0,4.5 puts that cadence in-distribution)")
    p.add_argument("--init-norm-crouch", action="store_true",
                   help="with --init-from: re-seat the restored observation normalizer's crouch "
                        "command slots (cmd[3] in every stacked frame) to this run's "
                        "--cmd-crouch-range (mean = midpoint, std = the uniform draw's). A run "
                        "trained with the channel frozen at 1.0 has std 1e-6 there, so any other "
                        "crouch reads as ~1e5 sigma (2026-11-05, knee-bend walking)")
    p.add_argument("--init-norm-march", action="store_true",
                   help="with --init-from and --march-mix: re-seat the restored observation "
                        "normalizer's lift (c4) and foot-dz (c6) command slots (every stacked "
                        "frame) to this run's march draw. A run that drew no march has std 1e-6 "
                        "there, so a march reads as ~1e6 sigma and wrecks the warm start (the "
                        "crouch problem, --init-norm-crouch). c6 stays frozen when the march "
                        "asks no c6 (--march-lift 0.06)")
    p.add_argument("--cmd-crouch-range", default="1,1",
                   help="per-episode crouch-command draw, lo,hi (SIL finding "
                        "#2: cmd[3] frozen at 1.0 collapsed its normalizer "
                        "std, while firmware battguard ramps it below 1.0 on "
                        "a sagging pack). 1,1 = the legacy frozen channel")
    p.add_argument("--cmd-slew", default=None,
                   help="slew the planar command ahead of the observation (#266; "
                        "sim/cmd_kernel.py): per-channel rate limits vx,vy,wz in m/s^2, m/s^2, "
                        "rad/s^2, e.g. 0.5,0.5,1.5. A drawn command becomes the target and the "
                        "policy sees the ramp; episodes start from the stand. config.json records "
                        "cmd_slew; the referee inherits it and `make deploy` puts the rates into "
                        "the firmware's command path (tools/gen_envelope.py). Needs --precision "
                        "(ext_cmd). Default off")
    p.add_argument("--cmd-volume", type=float, default=None,
                   help="fraction of walk draws taken from the full vx/vy/wz volume inside the "
                        "envelope (#263; cmd_kernel.volume_cmd): any compass direction, speed "
                        "uniform from zero to the envelope's edge, turning or not, so diagonals, "
                        "back + turn and side + turn are drawn and there are no dead bands. "
                        "config.json records cmd_volume; `make deploy` then opens the envelope's "
                        "bands down to zero. Needs --precision (ext_cmd). Default off (0)")
    p.add_argument("--cmd-stand-band", type=float, default=None,
                   help="|vx|, |vy|, |wz| at or below which the command counts as the plain stand "
                        "in the reward, the gait clock and the trim (#263; sim/cmd_kernel.py, "
                        "\"The STAND BAND\"). Default: 0.05 (not recorded), also with --cmd-volume, so "
                        "a volume arm changes one thing at a time; a volume run that should count "
                        "its slow walks as walks sets cmd_kernel.STAND_BAND_VOLUME, 0.0005 (half the "
                        "link's resolution). config.json records cmd_stand_band and "
                        "`make deploy` puts a band other than 0.05 into the firmware's stand gates "
                        "(obs_spec.h kStandBand). Needs --precision (ext_cmd)")
    p.add_argument("--tilt-max", type=float, default=None,
                   help="batch-level gravity-tilt DR in degrees: each env's "
                        "gravity is tilted by U(0,max) about a random "
                        "azimuth -- an un-level floor (the bench desk "
                        "measures ~3.5 deg; user asked +-3, 2026-09-01)")
    p.add_argument("--backlash-deg", default=None,
                   help="per-episode gear backlash draw 'lo,hi' deg, applied "
                        "AFTER the --precision block (which zeroes it)")
    p.add_argument("--eval-scenarios", default="",
                   help="comma list of referee scenarios graded on this run's "
                        "default scorecard IN ADDITION to its family's "
                        "(recorded in config.json['train']; eval_precision "
                        "reads it), e.g. walk_steps_L,walk_steps_R")
    p.add_argument("--roll-lash-deg", default=None,
                   help="per-episode EXTRA deadzone draw 'lo,hi' deg on the four "
                        "roll joints (hip_roll, ankle_roll) only: the play "
                        "downstream of the encoders (hw 2026-10-24; "
                        "docs/design-v6/roll-compliance-2026-10-24.md)")
    p.add_argument("--roll-series-k", default=None,
                   help="a spring in series with the hip / ankle roll servos BEYOND the "
                        "encoder, N m/rad: 'hip=LO:HI,ankle=LO:HI', k drawn per episode "
                        "per role (one value = fixed; a role left out is rigid); per side "
                        "with L_hip=, R_hip=, L_ankle=, R_ankle= keys (each side its own "
                        "draw; the flight records' fit: 'L_hip=10.3,R_hip=19.5,L_ankle=11.3,"
                        "R_ankle=16.5', docs/design-v6/2026-11-28-gear-compliance.md). The "
                        "encoders (q, dq obs) read the servo shaft, the link yields tau/k "
                        "more (hw 2026-11-10 clamp: 9.4 deg tilt, encoders 1.5 / 0.5 deg; "
                        "experiments/policy/weight-transfer-gate Round 3). config.json "
                        "records it; the referee and grade.py inherit it")
    p.add_argument("--stance-trim", action="store_true",
                   help="the FIRMWARE stance trim on the gait clock in the loop (#297; ctrl_task "
                        "`trim policy on`, sim/trim_kernel.py): the stance hip roll gets the trim's "
                        "correction after the shaper, before the limiter, while a walk / lift is "
                        "commanded. config.json records it; the referee and the robot must run it too")
    p.add_argument("--stance-trim-T", default="2:9,1:6",
                   help="--stance-trim's learned trims, drawn per episode: 'Llo:Lhi,Rlo:Rhi' deg "
                        "(hike convention; the robot learned L 5.2, R 3.4 on 2026-11-12)")
    p.add_argument("--sole-in-mm", default=None,
                   help="the sole's INNER support edge at this many mm inboard of the ankle-roll "
                        "axis, per foot: 'X' (both), 'L,R' or 'L=X,R=Y' (negative = outboard of the "
                        "axis); the pads inboard of the line move onto it (walker_env.apply_sole_inset, "
                        "both envs, before the MJX upload). The plant's pads reach ~22 mm; the robot's "
                        "inward edge sits near the axis (2026-11-12 dwell runs, #297; SIL fit L=8,R=-12). "
                        "config.json records it; the referee, grade.py and the distil inherit it")
    p.add_argument("--roll-play-deg", default=None,
                   help="free play (deg peak to peak) inside the hip / ankle roll servos "
                        "BEYOND the encoder: the shaft is position-controlled and is what the "
                        "encoders (q, dq obs) read, the link floats inside +/-play/2 of it and "
                        "is driven only at the band edges. 'LO:HI' (all four rolls) or "
                        "'hip=LO:HI,ankle=LO:HI', drawn per episode per joint (one value = "
                        "fixed); per side, L_hip= R_hip= L_ankle= R_ankle= override the role "
                        "on that side ('hip=2:3,L_hip=8:10,ankle=4:6'). Exclusive with --roll-series-k (hw 2026-11-11 clamp; "
                        "experiments/policy/weight-transfer-gate). config.json records it; the "
                        "referee and grade.py inherit it")
    p.add_argument("--footoff-sag", default=None,
                   help="the FOOT-OFF SAG, deg per STANCE side: 'L=6.4,R=2.9' (the 2026-11-16 "
                        "fit), or 'L=LO:HI,R=LO:HI' drawn per episode per side. Preloaded springs "
                        "in series with the hip / ankle roll servos beyond the encoder (the encoders "
                        "read the shaft); each preload scales with its foot's share of the floor "
                        "load, so when a foot unloads the body sags toward it about the stance leg "
                        "(walker_env.footoff_sag_*, both envs; experiments/roll-balance/footoff_sag.py "
                        "validates it against the robot's walks). Exclusive with --roll-play-deg / "
                        "--roll-series-k; use it without --sole-in-mm (the inset sole stands in for "
                        "the same inner edge, and the two together tip clean replayed steps). "
                        "config.json records it; the referee, grade.py and the distil inherit it")
    p.add_argument("--torso-mass-range", type=float, default=None,
                   help="torso mass/inertia DR +-fraction (replaces the generic "
                        "--mass-range draw for the torso body)")
    p.add_argument("--torso-com-y", type=float, default=None,
                   help="lateral torso CoM offset DR +-m (the same weight shift "
                        "balanced ~3 deg better on one stance, hw 2026-10-24)")
    p.add_argument("--torso-com-z", type=float, default=None,
                   help="vertical torso CoM offset DR +-m (additive on the torso body_ipos z, per "
                        "env/episode; #417: the v9 upper body is unweighed and the pack / Pi placement "
                        "moves its CoM). Default off (bit-identical); config.json records torso_com_z")
    p.add_argument("--torso-com-x", type=float, default=None,
                   help="sagittal (fore-aft) torso CoM offset DR +-m (additive on the torso body_ipos "
                        "x; #417). Default off (bit-identical); config.json records torso_com_x")
    p.add_argument("--stale-subtree-mass", action="store_true",
                   help="repeat a Warp run from before 2026-12-22: the CoM (data.subtree_com) keeps the "
                        "compiled masses under mass DR, scaled about the world origin. It moves w_feet_slip, "
                        "the CoM terms and walk_shift_err, not the dynamics (docs/design-v6/2026-12-22-subtree-com.md)")
    p.add_argument("--slip-at-sole", action="store_true",
                   help="the slip penalty (w_feet_slip) reads the sole where it stands (the foot's mean speed at "
                        "its lowest pads) instead of the foot body at the robot's CoM, which charges a foot that "
                        "only rocks (#434, docs/design-v6/2026-12-23-slip-at-sole.md). Off = bit-identical; "
                        "config.json records slip_at_sole")
    p.add_argument("--imu-mount-deg", type=float, default=None,
                   help="1-sigma IMU mounting misalignment DR, deg (default 2)")
    p.add_argument("--zero-offset-deg", type=float, default=None,
                   help="per-episode per-joint zero-offset DR, +-deg (the "
                        "hardware zero is set by eye; moved 1-4.7 deg 2026-09-03)")
    p.add_argument("--zero-offset-rock-deg", type=float, default=None,
                   help="deg, needs --zero-offset-deg (<= 3) and --zero-offset-rock-prob (#417 R11): on that "
                        "share of the episodes add a per-leg calibration tilt r ~ U(-this, this) to the "
                        "zero-offset draw -- the left leg's sole-flat torso tilt +r, the right's -r (the "
                        "lean kept), split in thirds over hip pitch, knee and ankle pitch, each joint's "
                        "total clipped to +-3 deg (walker_env.rock_layout). Default off (bit-identical); "
                        "config.json records zero_offset_rock_deg/_prob; the distil inherits it, the "
                        "referee drops it (its draws stay the plain ones)")
    p.add_argument("--zero-offset-rock-prob", type=float, default=None,
                   help="the share of episodes for --zero-offset-rock-deg, in (0, 1]")
    p.add_argument("--gyro-gain-range", default=None,
                   help="per-episode gyro OBS gain DR 'lo,hi' (2026-09-03: the "
                        "robot stands with the gyro obs at 0.5x, falls at 1x)")
    p.add_argument("--gyro-delay-max", type=int, default=None,
                   help="per-episode gyro OBS delay DR, 0..N ticks (max 2)")
    p.add_argument("--yaw-kick-range", default=None,
                   help="'lo,hi' rad/s: body yaw rate kicks, either way, while a move is commanded "
                        "(experiments/policy/yaw-gap: the robot's step onset yaws harder than the sim's); "
                        "with --yaw-kick-prob")
    p.add_argument("--yaw-kick-prob", type=float, default=None,
                   help="per control tick; 0.03 = about one kick per 0.67 s gait cycle")
    p.add_argument("--dq-obs-window", default=None,
                   help="robot-like joint-velocity OBS: the mean joint velocity over the "
                        "last N control ticks, (q_t - q_t-N)/(N dt), as the STS3215 reg 58 "
                        "reports it (2026-11-05 kick analysis: ~40 ms = N 2). 'N' fixed, "
                        "or 'lo,hi' drawn per episode; 0 = off")
    p.add_argument("--dq-obs-quantum", type=float, default=None,
                   help="round the joint-velocity OBS to this many reg-58 steps/s (the "
                        "robot's reg 58 moves in 50 steps/s = 4.4 deg/s); replaces "
                        "--quantize's 1-step dq rounding")
    p.add_argument("--act-delay-max", type=int, default=None,
                   help="per-episode servo dead time DR, 0..N control ticks "
                        "(20 ms each); 2026-09-05 bench measured ~85 ms")
    p.add_argument("--act-delay-types", default=None,
                   help="per-servo dead time DR by servo type, ticks: "
                        "'sts3215=lo:hi,sts3250=lo:hi' (2026-11-01 robot stepresp: "
                        "STS3215 63-84 ms dead, STS3250 12-18 ms), e.g. 'sts3215=2:4,sts3250=0:1'")
    p.add_argument("--servo-kd-range", default=None,
                   help="per-episode servo damping multiplier DR 'lo,hi' (2026-11-01 fit: "
                        "~0.17x the modelled kd at stand amplitudes), e.g. 0.1,1.0")
    p.add_argument("--servo-kp-range", default=None,
                   help="per-episode servo stiffness multiplier DR 'lo,hi', e.g. 0.6,1.2")
    p.add_argument("--seed-chain-at-q", action="store_true",
                   help="seed the servo chain (dead-time ring, act-lag cascade, firmware "
                        "shaper, last target) at the episode's start pose, not the stand "
                        "pose, as the firmware seeds its shaper at measured q: a get-up "
                        "from lying no longer starts with a yank toward standing "
                        "(2026-11-04). config.json records it; the referee inherits it")
    p.add_argument("--init-pose-deg", type=float, default=None,
                   help="episode start-pose jitter half-width per joint, deg "
                        "(unset = the historical 1.7 deg); served target starts "
                        "at the jittered pose when set")
    p.add_argument("--fw-shaper", default=None, metavar="HZ[,HZ_MAX]",
                   help="the firmware's C2 command shaper (obs::CommandShaper: 3 "
                        "cascaded first-order lags) on the policy's targets, before "
                        "the goal ticks and the servo; one pole per episode drawn "
                        "uniform(HZ, HZ_MAX), or fixed at HZ. Deploy with `shape` = "
                        "the trained pole (firmware default obs::kShaperPoleHz = 10)")
    p.add_argument("--fw-goal-speed", action="store_true",
                   help="with --fw-shaper (or --fw-limit): the firmware's per-joint goal speed "
                        "(1.25 x |goal - present| per tick, 50..3400 steps/s): the "
                        "servo set point slews to each new goal within the tick")
    p.add_argument("--fw-limit", default=None, metavar="VMAX,AMAX[,JMAX]",
                   help="the firmware's per-joint motion limiter (obs::MotionLimiter, CLI "
                        "`limit`) after --fw-shaper, before the goal ticks: |v| <= VMAX deg/s, "
                        "|a| <= AMAX deg/s^2, braking look-ahead (a still target is reached at "
                        "rest, never passed), optional jerk limit JMAX deg/s^3 (S-curve "
                        "boxcar). With --fw-goal-speed the goal speed is the limited velocity. "
                        "Deploy with `limit VMAX AMAX [JMAX]` = the trained values")
    p.add_argument("--loop-gain-range", default=None, metavar="LO,HI",
                   help="loop-gain DR: per episode the served targets follow the action's "
                        "0.5 s mean + g x its deviation, g ~ U(LO, HI); the policy sees its "
                        "raw action. The stand-still loop-gain probe (the robot runs ~1.5x "
                        "the sim's loop gain, 2026-11-02) as training DR, e.g. 1.0,1.6")
    p.add_argument("--act-lag-order", type=int, default=None, choices=(1, 3),
                   help="stages in the --act-lag cascade: 3 (default; the historical "
                        "stand-in for shaper + servo) or 1 (the servo's own "
                        "first-order rise, pole = 1/(2 pi tau), with --fw-shaper)")
    p.add_argument("--act-lag", default=None,
                   help="per-episode action-chain lag pole draw, lo,hz "
                        "(3 cascaded stages, the deployed C2 shaper's "
                        "structure). Stand-in for shaper + servo dynamic "
                        "response: the 2026-08-31 bench walk measured joint "
                        "motion at ~0.5x sim, reproduced only by ~2 Hz of "
                        "3-stage filtering. e.g. '2,12'")
    return p


def build_env_kw(args):
    """The env kwargs a run trains with (both trainers; config.json records
    them). Mutates args.entropy for the --precision preset, as before."""
    if args.precision and args.entropy == 1e-2:
        args.entropy = 0.005          # Playground's biped setting (plan v2)
    policy_init_check(args)

    # env config: the exp_walk reward shape (the day-5 tuned set), full-length
    # episodes, hardened from step 0 (imu_obs + latency/backlash/push DR)
    env_kw = dict(
        episode_seconds=args.episode_seconds,
        w_upright=0.8, alive_bonus=0.3, w_height=0.3, w_energy=0.002,
        w_action_rate=0.15, fall_cost=6.0,
        w_feet_air=20.0, air_time_target=0.3, w_single_support=0.3,
        w_lateral=0.5, w_pitch_rate=0.25, w_power=0.008,
        supply_voltage=11.1,
        payload_mass=args.payload,
        domain_rand=True,
        latency_ms=0.0, latency_ms_max=8.0, latency_jitter_ms=1.0,
        backlash_deg=0.5, backlash_deg_max=1.0,
        cmd_v_range=tuple(float(x) for x in args.cmd_v_range.split(",")),
        cmd_w_range=1.0, cmd_stand_prob=0.3,
        cmd_resample_s=tuple(float(x) for x in args.cmd_resample_s.split(",")),
        cmd_dense=args.cmd_dense,
        w_track_v=2.0, w_track_w=2.0,
        imu_obs=True, imu_noise=1.0,
        action_map=args.action_map, hip_flex_deg=args.hip_flex,
    )
    if args.precision:
        # precision round (2026-07-17): the 7 user skills as one command-
        # conditioned policy, trained on the AS-BUILT plant (100 mm printed
        # feet) with the true camera CG. Falls are severely penalized
        # (fall_cost 10 on top of episode termination).
        env_kw.update(
            ext_cmd=True,
            w_track_h=1.0, w_lift=1.0, w_track_foot=1.0,
            fall_cost=10.0,
            # Camera CG above the TORSO CENTRE. 2026-08-06: pelvis v6 deleted
            # the tower, so the 0.1260 that put the GoPro on a tower top is
            # 67.9 mm too high -- it floats the 154 g camera (12 % of the
            # robot) well clear of the body, visibly so in the render.
            # v6 bolts gopro_base flat to the deck: CAD cam_z is 54.0 mm over
            # the deck, and the deck is 4.11 mm over the torso centre.
            # z from common/mocks.camera_mock()'s body bottom
            # (hole_z + GP_PRONG_OD/2 + 0.5): CG = 56.0 over the deck, deck =
            # 4.11 over torso centre.
            payload_cg_z=0.0601,   # was 0.1260 (tower top), 0.0945 before that
            # And the camera is NOT on the centreline: it bolts to gopro_base
            # at GP_MOUNT_X. x was hard-coded 0 in both envs until 2026-08-06,
            # which floated it 24 mm forward of its own mount.
            payload_cg_x=-0.0240,  # GP_MOUNT_X
            # dense directional progress: without it precision_v1 converged
            # to a 0-falls/0-motion standing optimum (kernels pay standers)
            cmd_dense=True,
            # user feedback 2026-07-18: lifted foot must clear 3 cm (env
            # default lift_clear=0.03 applies); 15% of env slots practice
            # recovery-from-fallen; single-leg crouch removed from the mix
            recover_mix=0.15,
            # user feedback 2026-07-19: gait-symmetry pressure + reverse
            # curriculum for the recovery slots (ragdoll/kneel/squat starts;
            # the referee still grades pure ragdoll)
            w_symmetry=1.0,   # overridable via --w-symmetry below
            # sit-first reverse curriculum (user 2026-07-19): the sit is
            # where fallen robots naturally end up AND the start of the
            # study's rise path -- make it the dominant training start
            recover_start_mix=(0.2, 0.2, 0.2, 0.4),
            # articulation exercises + feet-crossing guard (user 2026-07-20)
            ext_mix=(0.15, 0.08, 0.12, 0.10, 0.08, 0.10, 0.07),
            w_foot_cross=0.5,
            # plan-v2 Phase A (docs/archive/2026-07-20-training-prior-art.md): Playground-recipe
            # terms + Open Duck BAM servo constants + obs history
            gait_clock=True, w_feet_phase=1.0, swing_height=0.06,
            w_feet_slip=0.25, w_orientation=1.0, w_ang_vel_xy=0.15,
            w_pose=0.3, w_dof_limits=1.0,
            push_kick=True, obs_hist_len=3,
            joint_frictionloss=0.05, joint_armature=0.028,
            w_feet_air=5.0, w_pitch_rate=0.1,
        )
    if args.joint_frictionloss is not None:
        # Tom 2026-10-12: the powered gearbox's static friction holds the
        # pose on hardware; 0.05 (BAM base) under-reports it ~7x and the
        # sim wobbles where the robot does not. Applied AFTER the family
        # block so any family recipe can be run with the measured level.
        env_kw["joint_frictionloss"] = args.joint_frictionloss
    if getattr(args, "floor_contact", None) is not None:
        v = [float(x) for x in args.floor_contact.split(",")]
        if len(v) != 4 or not (0 < v[0] <= v[1] and 0 < v[2] <= v[3]):
            raise SystemExit("--floor-contact wants k_lo,k_hi,b_lo,b_hi (all > 0, lo <= hi)")
        env_kw["floor_contact_range"] = ((v[0], v[1]), (v[2], v[3]))
    if getattr(args, "supply_voltage", None) is not None:
        env_kw["supply_voltage"] = float(args.supply_voltage)
    if getattr(args, "supply_sag_ohm", None):
        import supply_sag as _sag   # jax-free, shared with both envs
        sg = _sag.parse_sag(args.supply_sag_ohm)
        if sg is not None:
            env_kw["supply_sag_ohm"] = list(sg)
    if getattr(args, "servo_thermal", None):
        import servo_thermal as _th   # jax-free, shared with both envs
        th = _th.parse_thermal(args.servo_thermal)
        if th is not None:
            env_kw["servo_thermal"] = list(th)
    for flag, key in (("contact_mu", "contact_mu_range"), ("contact_torsion", "contact_torsion_range")):
        if getattr(args, flag, None) is not None:
            v = [float(x) for x in getattr(args, flag).split(",")]
            if len(v) != 2 or not (0 <= v[0] <= v[1]):
                raise SystemExit(f"--{flag.replace('_', '-')} wants lo,hi (0 <= lo <= hi)")
            env_kw[key] = (v[0], v[1])
    if args.joint_frictionloss_range is not None:
        # get-up campaign 2026-10-22: friction DR (training only; the referee
        # grades at joint_frictionloss, or eval_precision --joint-frictionloss)
        env_kw["joint_frictionloss_range"] = tuple(
            float(x) for x in args.joint_frictionloss_range.split(","))
    if args.xml:
        # accept a bare basename (resolved against build/v6/sim/, where the plants
        # are built) or an explicit path -- night-queue args use basenames
        env_kw["xml_path"] = paths.resolve_plant(args.xml)
    else:
        # the env's default plant, written down so config.json names it
        env_kw["xml_path"] = paths.v6_plant("bimo_biped_v6ar.xml")
    if args.robot:
        # the robot's plant, resolved against its own actuators -- held_joints
        # and the stiffness map land in config.json explicitly per actuator
        import robot_plant
        env_kw.update(robot_plant.robot_env_kwargs(args.xml))
        if args.servo_3250:
            env_kw["servo_types"] = dict(env_kw.get("servo_types") or {},
                                         **{r.strip(): "sts3250" for r in args.servo_3250.split(",") if r.strip()})
        if getattr(args, "servo_envelope", None):
            env = {}
            for kv in args.servo_envelope.split(","):
                k, _, v = kv.strip().partition("=")
                a, _, b = v.partition(":")
                try:
                    env[k] = [float(a), float(b)]
                except ValueError:
                    raise SystemExit(f"--servo-envelope {kv!r}: want role=STALL:W0")
            env_kw["servo_types"] = dict(env_kw.get("servo_types") or {}, **env)
        if args.robot_arms:
            env_kw["held_joints"] = {k: v for k, v in env_kw["held_joints"].items()
                                     if robot_plant._role(k) not in ("shoulder", "elbow")}
        # the legs cannot get the robot up (DESIGN.md, "Get-up"): its get-up
        # is the scripted arm sequence, so no recovery slots by default
        env_kw["recover_mix"] = 0.0
        if args.hip_flex is not None:
            env_kw["hip_flex_deg"] = args.hip_flex
    for flag, key, cast in (("act_delay_extra", "act_delay_extra", int), ("act_lag_scale", "act_lag_scale", float)):
        spec = getattr(args, flag, None)
        if spec is not None:
            env_kw[key] = (spec if "=" not in spec else
                           {k.strip(): cast(float(v)) for k, v in (kv.split("=") for kv in spec.split(",") if kv.strip())})
    if getattr(args, "servo_kd", None) is not None:
        env_kw["servo_kd"] = float(args.servo_kd)
    if getattr(args, "servo_joint_damping", None) is not None:
        env_kw["servo_joint_damping"] = float(args.servo_joint_damping)
    if args.servo_kp_scale is not None:
        spec = args.servo_kp_scale
        if "=" in spec:
            spec = {k.strip(): float(v) for k, v in
                    (kv.split("=") for kv in spec.split(",") if kv.strip())}
        env_kw["servo_kp_scale"] = spec
    if args.mimic_sole_level:
        env_kw["mimic_sole_level"] = True
    if args.floor_contacts != "all":
        env_kw["floor_contacts"] = args.floor_contacts
    if getattr(args, "mjx_impl", "jax") != "jax":
        env_kw["mjx_impl"] = args.mjx_impl
        env_kw["warp_envs"] = int(args.envs)
    if args.mimic_lift > 0.0:
        env_kw["mimic_lift"] = args.mimic_lift
    if getattr(args, "mimic_sway", 0.0):
        env_kw["mimic_sway"] = args.mimic_sway
    if getattr(args, "mimic_sway_lead", None) is not None:
        env_kw["mimic_sway_lead"] = args.mimic_sway_lead
    if getattr(args, "mimic_march", 0.0):
        env_kw["mimic_march"] = args.mimic_march
    if getattr(args, "mimic_dwell", 0.0):
        env_kw["mimic_dwell"] = args.mimic_dwell
    if getattr(args, "mimic_volume_ref", False):
        env_kw["mimic_volume_ref"] = True
    if getattr(args, "mimic_turn_ref", False):
        if not getattr(args, "mimic_volume_ref", False):
            raise SystemExit("--mimic-turn-ref needs --mimic-volume-ref")
        env_kw["mimic_turn_ref"] = True
    if getattr(args, "mimic_volume_cal", False):
        if not getattr(args, "mimic_volume_ref", False):
            raise SystemExit("--mimic-volume-cal needs --mimic-volume-ref")
        env_kw["mimic_volume_cal"] = True
    if args.fall_cost is not None:
        env_kw["fall_cost"] = args.fall_cost
    if args.family == "loco":
        # locomotion specialist: walk/backward/sidestep/turn/pivot/stand,
        # with the Phase B procedural-gait imitation prior
        env_kw.update(ext_mix=(0.20, 0.0, 0.0, 0.0, 0.15, 0.0, 0.0),
                      walk_submix=(0.25, 0.30), recover_mix=0.0,
                      w_mimic=1.5)
    elif args.family == "skills":
        # balance-family specialist: stand/crouch/one-leg/circles/march/sway
        # (mix sums to 1.0 -> walk commands never drawn)
        env_kw.update(ext_mix=(0.15, 0.15, 0.25, 0.20, 0.0, 0.15, 0.10),
                      recover_mix=0.0,
                      # knee-flexion balance lifts (user 2026-07-23): pay
                      # for CoM planted over the support foot while lifted
                      w_com_stance=0.75)
    elif args.family == "getup":
        # w_rise_ref (getup_v3): the ratchet fixed the economics but PPO
        # never FOUND the rise -- dense staged-reference guidance added
        env_kw.update(recover_mix=1.0, w_rise_dofvel=0.002, w_rise_ref=2.0)
    if args.w_mimic is not None:
        env_kw["w_mimic"] = args.w_mimic
    if args.kick_range is not None:
        env_kw["kick_range"] = tuple(
            float(x) for x in args.kick_range.split(","))
    if args.push_prob is not None:
        env_kw["push_prob"] = args.push_prob
    if args.push_force is not None:
        # force shoves, as the referee grades them: --precision trains with
        # velocity kicks (push_kick, --kick-range), which ignore push_force
        env_kw.update(push_force=args.push_force, push_kick=False)
    if args.terrain:
        env_kw["terrain"] = True
    if args.world:
        import world_geoms   # jax-free, shared with both envs
        env_kw["world"] = world_geoms.spec_from(args.world, args.world_groups, args.world_spawn,
                                                floor_friction=args.world_floor_friction,
                                                room_variation=args.world_room_variation)
    elif args.world_groups or args.world_spawn or args.world_floor_friction or args.world_room_variation:
        raise SystemExit("--world-groups / --world-spawn / --world-floor-friction / --world-room-variation "
                         "need --world")
    if args.mimic_knee_w != 1.0:
        env_kw["mimic_knee_w"] = args.mimic_knee_w
    if args.discovery:
        # getup_v11: stage-1 DISCOVERY physics (unified-humanoid-getup
        # recipe): strip DR, payload, latency, backlash and pushes so the
        # skill can be FOUND at all; stage 2 warm-starts from the result
        # and layers the hardware-claim conditions back on. 11 rounds of
        # discovery-under-full-hardening produced parked local optima.
        env_kw.update(domain_rand=False, payload_mass=0.0,
                      latency_ms=0.0, latency_ms_max=None,
                      latency_jitter_ms=0.0,
                      backlash_deg=0.0, backlash_deg_max=None,
                      push_kick=False, push_prob=0.0)
    if args.tilt_max is not None:
        env_kw["tilt_max_deg"] = args.tilt_max
    if args.act_lag is not None:
        lo, hi = (float(x) for x in args.act_lag.split(","))
        env_kw.update(act_lag_hz=lo, act_lag_hz_max=hi)
    if args.act_lag_order is not None:
        env_kw["act_lag_order"] = int(args.act_lag_order)
    if args.fw_shaper is not None:
        hz = [float(x) for x in args.fw_shaper.split(",")]
        env_kw["fw_shaper_hz"] = hz[0]
        if len(hz) > 1:
            env_kw["fw_shaper_hz_max"] = hz[1]
    if args.fw_goal_speed:
        env_kw["fw_goal_speed"] = True
    if args.fw_limit is not None:
        import fw_limit as _fwl
        cfg = _fwl.parse(args.fw_limit)
        env_kw["fw_limit"] = None if cfg is None else list(cfg)
    if args.seed_chain_at_q:
        env_kw["seed_chain_at_q"] = True
    if args.loop_gain_range is not None:
        env_kw["loop_gain_range"] = tuple(float(x) for x in args.loop_gain_range.split(","))
    if args.roll_lash_deg is not None:
        lo, hi = (float(x) for x in args.roll_lash_deg.split(","))
        env_kw.update(roll_lash_deg=lo, roll_lash_deg_max=hi)
    if getattr(args, "roll_series_k", None):
        from walker_env import parse_roll_series_k   # jax-free, shared with both envs
        rs = parse_roll_series_k(args.roll_series_k)
        if rs is not None:
            env_kw["roll_series_k"] = {k: list(v) for k, v in rs.items()}
    if getattr(args, "stance_trim", False):
        env_kw.update(stance_trim=True, stance_trim_T=args.stance_trim_T)
    if getattr(args, "sole_in_mm", None):
        from walker_env import parse_sole_in   # jax-free, shared with both envs
        si = parse_sole_in(args.sole_in_mm)
        if si is not None:
            env_kw["sole_in_mm"] = si
    if getattr(args, "roll_play_deg", None):
        from walker_env import parse_roll_play_deg   # jax-free, shared with both envs
        rp = parse_roll_play_deg(args.roll_play_deg)
        if rp is not None:
            env_kw["roll_play_deg"] = {k: list(v) for k, v in rp.items()}
    if getattr(args, "footoff_sag", None):
        from walker_env import parse_footoff_sag   # jax-free, shared with both envs
        fs = parse_footoff_sag(args.footoff_sag)
        if fs is not None:
            env_kw["footoff_sag"] = {k: list(v) for k, v in fs.items()}
    if args.torso_mass_range is not None:
        env_kw["torso_mass_range"] = args.torso_mass_range
    if args.torso_com_y is not None:
        env_kw["torso_com_y"] = args.torso_com_y
    for key in ("torso_com_z", "torso_com_x"):
        if getattr(args, key, None) is not None:
            env_kw[key] = getattr(args, key)
    if args.stale_subtree_mass:
        env_kw["dr_subtree_mass"] = False
    if args.slip_at_sole:
        env_kw["slip_at_sole"] = True
    if args.imu_mount_deg is not None:
        env_kw["imu_mount_deg"] = args.imu_mount_deg
    if args.backlash_deg is not None:
        lo, hi = (float(x) for x in args.backlash_deg.split(","))
        env_kw.update(backlash_deg=lo, backlash_deg_max=hi)
    if args.zero_offset_deg is not None:
        env_kw["zero_offset_deg"] = float(args.zero_offset_deg)
    if getattr(args, "zero_offset_rock_deg", None) is not None:
        # #417 R11: the per-leg calibration tilt on a share of the episodes
        from walker_env import ROCK_CLIP_DEG
        if args.zero_offset_rock_prob is None:
            raise SystemExit("--zero-offset-rock-deg needs --zero-offset-rock-prob")
        if not args.zero_offset_rock_deg > 0.0 or not 0.0 < args.zero_offset_rock_prob <= 1.0:
            raise SystemExit("--zero-offset-rock-deg must be > 0 and --zero-offset-rock-prob in (0, 1]")
        if not 0.0 < (args.zero_offset_deg or 0.0) <= ROCK_CLIP_DEG:
            raise SystemExit(f"--zero-offset-rock-deg adds to the zero-offset draw: needs --zero-offset-deg "
                             f"in (0, {ROCK_CLIP_DEG:g}] (the per-joint clip)")
        env_kw["zero_offset_rock_deg"] = float(args.zero_offset_rock_deg)
        env_kw["zero_offset_rock_prob"] = float(args.zero_offset_rock_prob)
    elif getattr(args, "zero_offset_rock_prob", None) is not None:
        raise SystemExit("--zero-offset-rock-prob needs --zero-offset-rock-deg")
    if args.gyro_gain_range is not None:
        env_kw["gyro_gain_range"] = tuple(
            float(x) for x in args.gyro_gain_range.split(","))
    if args.gyro_delay_max is not None:
        env_kw["gyro_delay_max"] = int(args.gyro_delay_max)
    if getattr(args, "yaw_kick_range", None):
        env_kw["yaw_kick_range"] = tuple(float(x) for x in str(args.yaw_kick_range).split(","))
        env_kw["yaw_kick_prob"] = float(args.yaw_kick_prob or 0.03)
    if getattr(args, "dq_obs_window", None) is not None:
        # 'N' or 'lo,hi' control ticks; the envs validate (walker_env.parse_dq_obs_window)
        w = tuple(int(x) for x in str(args.dq_obs_window).split(","))
        w = (w[0], w[0]) if len(w) == 1 else w
        if w != (0, 0):
            env_kw["dq_obs_window"] = w
    if getattr(args, "dq_obs_quantum", None):
        env_kw["dq_obs_quantum"] = float(args.dq_obs_quantum)
    if args.act_delay_max is not None:
        env_kw["act_delay_max"] = int(args.act_delay_max)
    if getattr(args, "act_delay_types", None):
        env_kw["act_delay_types"] = {k: tuple(int(x) for x in v.split(":"))
                                     for k, v in (kv.split("=") for kv in args.act_delay_types.split(","))}
    if getattr(args, "servo_kd_range", None):
        env_kw["servo_kd_range"] = tuple(float(x) for x in args.servo_kd_range.split(","))
    if getattr(args, "servo_kp_range", None):
        env_kw["servo_kp_range"] = tuple(float(x) for x in args.servo_kp_range.split(","))
    if args.init_pose_deg is not None:
        env_kw["init_pose_deg"] = float(args.init_pose_deg)
    if args.walk_submix is not None:
        env_kw["walk_submix"] = tuple(
            float(x) for x in args.walk_submix.split(","))
    if args.recover_mix is not None:
        env_kw["recover_mix"] = args.recover_mix
    if args.recover_start_mix is not None:
        env_kw["recover_start_mix"] = tuple(
            float(x) for x in args.recover_start_mix.split(","))
    if args.w_pitch_rate is not None:
        env_kw["w_pitch_rate"] = args.w_pitch_rate
    if args.w_pitch_hinge is not None:
        env_kw["w_pitch_hinge"] = args.w_pitch_hinge
    if args.pitch_deadband is not None:
        env_kw["pitch_deadband_deg"] = args.pitch_deadband
    if args.w_action_rate is not None:
        env_kw["w_action_rate"] = args.w_action_rate
    if getattr(args, "w_action_acc", None) is not None:
        env_kw["w_action_acc"] = args.w_action_acc
    if getattr(args, "w_residual", None) is not None:
        if args.w_residual < 0:
            raise SystemExit("--w-residual wants a weight >= 0")
        env_kw["w_residual"] = args.w_residual
    if getattr(args, "w_qacc", None) is not None:
        env_kw["w_qacc"] = args.w_qacc
    if getattr(args, "w_overload", None) is not None:
        env_kw["w_overload"] = args.w_overload
    if getattr(args, "overload_soft", None) is not None:
        env_kw["overload_soft"] = args.overload_soft
    if getattr(args, "w_joint_speed", None) is not None:
        env_kw["w_joint_speed"] = args.w_joint_speed
    if getattr(args, "joint_speed_soft", None) is not None:
        env_kw["joint_speed_soft_dps"] = args.joint_speed_soft
    if getattr(args, "w_gyro_hinge", None) is not None:
        env_kw["w_gyro_hinge"] = args.w_gyro_hinge
    if getattr(args, "gyro_hinge", None) is not None:
        env_kw["gyro_hinge"] = args.gyro_hinge
    if args.w_symmetry is not None:
        env_kw["w_symmetry"] = args.w_symmetry
    if args.w_low_swing:
        env_kw["w_low_swing"] = args.w_low_swing
    if getattr(args, "low_swing_clear", None) is not None:
        env_kw["low_swing_clear"] = args.low_swing_clear
    if getattr(args, "w_walk_shift", None) is not None:
        env_kw["w_walk_shift"] = args.w_walk_shift
    if getattr(args, "walk_shift_sigma", None) is not None:
        env_kw["walk_shift_sigma"] = args.walk_shift_sigma
    if args.w_power is not None:
        env_kw["w_power"] = args.w_power
    if args.w_heading is not None:
        env_kw["w_heading"] = args.w_heading
    if args.track_w_sigma is not None:
        env_kw["track_w_sigma"] = args.track_w_sigma
    if args.turn_emph:
        env_kw["turn_emph"] = True
    if args.w_foot_under is not None:
        env_kw["w_foot_under"] = args.w_foot_under
    if args.w_up_vel is not None:
        env_kw["w_up_vel"] = args.w_up_vel
    if args.w_rise_ref is not None:
        env_kw["w_rise_ref"] = args.w_rise_ref
    if args.rise_ref:
        env_kw["rise_ref_npz"] = args.rise_ref
    if args.rise_ref_rsi is not None:
        env_kw["rise_ref_rsi"] = args.rise_ref_rsi
    if args.rise_ref_et is not None:
        env_kw["rise_ref_et"] = args.rise_ref_et
    if args.rise_ref_s2 is not None:
        env_kw["rise_ref_s2"] = args.rise_ref_s2
    if args.rise_ref_residual is not None:
        env_kw["rise_ref_residual"] = args.rise_ref_residual
    if args.w_rise_root is not None:
        env_kw["w_rise_root"] = args.w_rise_root
    if args.rise_ref_hold:
        env_kw["rise_ref_hold"] = True
    if args.rise_ref_et_hold:
        env_kw["rise_ref_et_hold"] = True
    if getattr(args, "walk_ref", None):
        if args.family != "loco":
            raise SystemExit("--walk-ref is for the loco family")
        env_kw["walk_ref"] = args.walk_ref
    if getattr(args, "walk_ref_residual", None) is not None:
        if not getattr(args, "walk_ref", None):
            raise SystemExit("--walk-ref-residual needs --walk-ref")
        env_kw["walk_ref_residual"] = args.walk_ref_residual
    if getattr(args, "walk_ref_residual_pitch", None) is not None:
        if not (getattr(args, "walk_ref_residual", None) or 0.0) > 0.0:
            raise SystemExit("--walk-ref-residual-pitch needs --walk-ref-residual > 0")
        if args.walk_ref_residual_pitch < 0.0:
            raise SystemExit("--walk-ref-residual-pitch must be >= 0")
        env_kw["walk_ref_residual_pitch"] = args.walk_ref_residual_pitch
    if getattr(args, "walk_ref_residual_pitch_react", None) is not None:
        if getattr(args, "walk_ref_residual_pitch", None) is None:
            raise SystemExit("--walk-ref-residual-pitch-react needs --walk-ref-residual-pitch")
        if not getattr(args, "walk_ref_feedback", False):
            raise SystemExit("--walk-ref-residual-pitch-react needs --walk-ref-feedback (the wall "
                             "reaction runs in the analytic3/4/5 feedback controller)")
        if args.walk_ref_residual_pitch_react < 0.0:
            raise SystemExit("--walk-ref-residual-pitch-react must be >= 0")
        env_kw["walk_ref_residual_pitch_react"] = args.walk_ref_residual_pitch_react
    if getattr(args, "walk_ref_feedback", False):
        if not getattr(args, "walk_ref", None):
            raise SystemExit("--walk-ref-feedback needs --walk-ref")
        env_kw["walk_ref_feedback"] = True
    if getattr(args, "range_sensor_set", None) and not getattr(args, "range_sensor", False):
        raise SystemExit("--range-sensor-set needs --range-sensor")
    if getattr(args, "obs_range", False) and not getattr(args, "range_sensor", False):
        raise SystemExit("--obs-range needs --range-sensor")
    if getattr(args, "walk_ref", None) in ("analytic8", "analytic9", "analytic11") and not getattr(args, "range_sensor", False):
        raise SystemExit(f"--walk-ref {args.walk_ref} needs --range-sensor (its wall reaction's second trigger)")
    if getattr(args, "range_sensor", False):
        _sim = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        if _sim not in sys.path:
            sys.path.insert(0, _sim)
        import range_sensor as _rs
        try:
            env_kw["range_sensor"] = _rs.parse(args.range_sensor_set or True)
        except ValueError as e:
            raise SystemExit(f"--range-sensor-set: {e}")
    if getattr(args, "obs_range", False):
        env_kw["obs_range"] = True
    if args.ctrl_physical:
        env_kw["ctrl_physical"] = True
    if args.ctrl_within_stops:
        env_kw["ctrl_within_stops"] = True
    if args.gravity_scale is not None:
        env_kw["gravity_scale"] = args.gravity_scale
    if args.rise_ref_rsi_window is not None:
        env_kw["rise_ref_rsi_window"] = tuple(float(x) for x in args.rise_ref_rsi_window.split(","))
    if args.w_com_stance is not None:
        env_kw["w_com_stance"] = args.w_com_stance
    # knee-high marching (2026-08-01). Applied AFTER the family blocks so a
    # skills/loco recipe can be given the march slice without editing the
    # family mix; both land in config.json, which the CPU referee rebuilds
    # its env from.
    if args.march_mix is not None:
        env_kw["march_mix"] = args.march_mix
    if getattr(args, "march_lift", None) is not None:
        env_kw["march_lift"] = args.march_lift
    if args.w_still is not None:
        env_kw["w_still"] = args.w_still
    if args.w_stand_com is not None:
        env_kw["w_stand_com"] = args.w_stand_com
    if args.w_hip_yaw is not None:
        env_kw["w_hip_yaw"] = args.w_hip_yaw
    if args.w_crouch_pull is not None:
        env_kw["w_crouch_pull"] = args.w_crouch_pull
    if args.crouch_rsi_mix is not None:
        env_kw["crouch_rsi_mix"] = args.crouch_rsi_mix
    if args.crouch_pose_ref:
        env_kw["crouch_pose_ref"] = True
    if args.crouch_theta_max_deg is not None:
        env_kw["crouch_theta_max_deg"] = args.crouch_theta_max_deg
    if args.crouch_deep_ref is not None:
        env_kw["crouch_deep_ref"] = tuple(float(x) for x in args.crouch_deep_ref.split(","))
    if args.w_crouch_track is not None:
        env_kw["w_crouch_track"] = args.w_crouch_track
    if args.crouch_track_sigma is not None:
        env_kw["crouch_track_sigma"] = args.crouch_track_sigma
    if args.crouch_release:
        env_kw["crouch_release"] = True
    if args.w_stand_zero is not None:
        env_kw["w_stand_zero"] = args.w_stand_zero
    if args.w_stand_home is not None:
        env_kw["w_stand_home"] = float(args.w_stand_home)
    if args.w_stand_knee is not None:
        env_kw["w_stand_knee"] = args.w_stand_knee
    if args.speed_clock:
        env_kw["speed_clock"] = True
    if args.speed_clock_hi is not None:
        env_kw["speed_clock_hi"] = args.speed_clock_hi
    if args.w_contact_sched is not None:
        env_kw["w_contact_sched"] = args.w_contact_sched
    if args.sched_duty is not None:
        env_kw["sched_duty"] = args.sched_duty
    if args.clock_freeze_stand:
        env_kw["clock_stand_freeze"] = True
    if args.clock_coast_stand is not None:
        if args.clock_freeze_stand:
            raise SystemExit("--clock-coast-stand and --clock-freeze-stand are exclusive")
        env_kw["clock_stand_coast"] = float(args.clock_coast_stand)
    if getattr(args, "gait_freq", None) is not None:
        if not env_kw.get("gait_clock"):
            raise SystemExit("--gait-freq needs the gait clock (--precision)")
        try:
            lo, hi = (float(x) for x in str(args.gait_freq).split(","))
        except ValueError:
            raise SystemExit(f"--gait-freq {args.gait_freq!r}: expected lo,hi in Hz")
        from walker_env import GAIT_FREQ_MIN
        if not GAIT_FREQ_MIN <= lo <= hi:
            raise SystemExit(f"--gait-freq {args.gait_freq!r}: need {GAIT_FREQ_MIN} <= lo <= hi")
        env_kw["gait_freq_range"] = (lo, hi)
    if args.w_squeeze is not None:
        env_kw["w_squeeze"] = args.w_squeeze
    if args.squeeze_lash_band:
        env_kw["squeeze_lash_band"] = True
    if args.stop_grace_s is not None:
        env_kw["stop_grace_s"] = args.stop_grace_s
    if args.mimic_crouch_gate:
        env_kw["mimic_crouch_gate"] = True
    if args.mimic_crouch_gate_knee:
        env_kw["mimic_crouch_gate_knee"] = True
    if args.ext_mix is not None:
        mix = tuple(float(x) for x in args.ext_mix.split(","))
        if len(mix) != 7 or sum(mix) > 1.0 + 1e-9:
            raise SystemExit(f"--ext-mix needs 7 floats summing <= 1, got {mix}")
        env_kw["ext_mix"] = mix
    if args.march_hz is not None:
        env_kw["march_hz"] = args.march_hz
    if args.w_knee_high is not None:
        env_kw["w_knee_high"] = args.w_knee_high
    if args.w_march_unload is not None:
        env_kw["w_march_unload"] = args.w_march_unload
    if args.w_march_both is not None:
        env_kw["w_march_both"] = args.w_march_both
    for _k in ("w_foot_cross", "foot_cross_sep", "swing_height", "w_feet_phase",
               "feet_phase_s2"):
        if getattr(args, _k) is not None:
            env_kw[_k] = float(getattr(args, _k))
    # SIL-boundary realism (2026-07-31). Recorded unconditionally so
    # config.json says which side of the quantizer a run trained on -- the
    # CPU referee (eval_precision) reconstructs its env from these keys.
    env_kw["quantize_ticks"] = bool(args.quantize)
    env_kw["cmd_crouch_range"] = tuple(
        float(x) for x in args.cmd_crouch_range.split(","))
    if getattr(args, "cmd_slew", None):
        if os.path.dirname(HERE) not in sys.path:
            sys.path.insert(0, os.path.dirname(HERE))
        import cmd_kernel
        env_kw["cmd_slew"] = cmd_kernel.parse_slew(args.cmd_slew)
    if getattr(args, "cmd_volume", None):
        env_kw["cmd_volume"] = float(args.cmd_volume)
    band = getattr(args, "cmd_stand_band", None)
    if band is not None:
        env_kw["cmd_stand_band"] = float(band)
    if args.getup:
        # recovery objective: gait shaping off (crawling/rolling is fine),
        # recovery terms carry the gradient; shorter episodes; same hardening
        env_kw.update(
            getup=True, episode_seconds=8.0,
            w_upright=0.0, alive_bonus=0.0, w_height=0.0,
            w_feet_air=0.0, w_single_support=0.0, w_lateral=0.0,
            w_pitch_rate=0.1, w_action_rate=0.15, w_power=0.008,
            w_recover_h=1.0, w_recover_up=0.8, stand_bonus=1.0,
            getup_start_mix=tuple(float(x) for x in args.getup_mix.split(",")),
        )
    if (env_kw.get("world") or {}).get("room_variation") and not env_kw.get("domain_rand"):
        # the varied rooms are drawn with the batch's domain randomisation; without it there is one room
        raise SystemExit("--world-room-variation needs domain randomisation (--discovery turns it off)")
    return env_kw


def main():
    args = make_parser().parse_args()
    env_kw = build_env_kw(args)
    env = BimoMJXEnv(**env_kw)
    if env_kw.get("servo_kp_scale") is not None:
        # pin the stiffness the env RESOLVED, per actuator: a preset name in
        # config.json would re-mean the run if the preset is ever re-tuned
        env_kw["servo_kp_scale"] = {
            n: float(f) for n, f in zip(env._servo_names, env.servo_kp_scale)
            if f != 1.0}
    episode_length = env.max_steps
    wrapped = BatchedEnv(env, episode_length, num_envs=args.envs)

    out = os.path.join(RUNS, args.out)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "config.json"), "w") as f:
        cfg = {k: (list(v) if isinstance(v, tuple) else v)
               for k, v in env_kw.items()}
        if "xml_path" in cfg:
            # store the basename: the run may train on a remote host whose
            # absolute path means nothing locally -- eval harnesses resolve
            # the basename against the local sim/ directory
            cfg["xml_path"] = os.path.basename(cfg["xml_path"])
        cfg.update(train=vars(args))
        # provenance: which committed tree trained this run (the 07-31
        # stale-plant incident took an md5 bisect to answer exactly this)
        try:
            here = os.path.dirname(os.path.abspath(__file__))
            sha = subprocess.run(
                ["git", "rev-parse", "HEAD"], cwd=here, text=True,
                capture_output=True, timeout=10).stdout.strip() or None
            dirty = bool(subprocess.run(
                ["git", "status", "--porcelain", "--untracked-files=no"],
                cwd=here, text=True, capture_output=True,
                timeout=10).stdout.strip())
        except Exception:
            sha, dirty = None, None
        cfg.update(git_sha=sha, git_dirty=dirty)
        json.dump(cfg, f, indent=2)
    log_path = os.path.join(out, "progress.jsonl")
    t0 = time.time()

    def progress(num_steps, metrics):
        rec = {"t": round(time.time() - t0, 1), "steps": int(num_steps)}
        rec.update({k: float(v) for k, v in metrics.items()
                    if isinstance(v, (int, float)) or hasattr(v, "item")})
        with open(log_path, "a") as f:
            f.write(json.dumps(rec) + "\n")
        ep = metrics.get("eval/avg_episode_length", float("nan"))
        rew = metrics.get("eval/episode_reward", float("nan"))
        print(f"[{rec['t']:8.1f}s] {num_steps:>12,d} steps  "
              f"ep_len {float(ep):6.1f}/{episode_length}  "
              f"reward {float(rew):9.1f}", flush=True)

    def save_ckpt(step, make_policy, params):
        with open(os.path.join(out, "params.pkl"), "wb") as f:
            pickle.dump(params, f)   # (normalizer, policy, value)

    if args.w_mirror_loss:
        # Symmetry regularization by monkeypatch: brax's train() resolves
        # ppo_losses.compute_ppo_loss at call time, so wrapping the module
        # attribute is a no-fork hook. The aux term pushes the POLICY
        # FUNCTION toward left/right equivariance -- unlike the per-
        # touchdown w_symmetry reward, it supplies gradient on every
        # minibatch sample whether or not a foot lands. Mirrored obs are
        # normalized with the unmirrored normalizer stats; those stats are
        # near-symmetric and converge symmetric as the policy does, so the
        # approximation self-corrects. loc is PRE-tanh: tanh is odd and
        # elementwise, so mirroring commutes with the squash.
        import mirror as mirror_mod
        from brax.training.agents.ppo import losses as ppo_losses
        # over the POLICY joints (held ones are neither observed nor acted)
        operm, osign = mirror_mod.obs_perm_signs(
            env.mj_model, ncmd=(7 if env.ext_cmd else 2),
            hist_len=env.obs_hist_len, joints=env._act_names,
            extra=(1 if getattr(env, "obs_range", False) else 0))
        aperm, asign = mirror_mod.action_perm_signs(env.mj_model,
                                                    joints=env._act_names)
        operm_j = jp.asarray(operm); osign_j = jp.asarray(osign)
        aperm_j = jp.asarray(aperm); asign_j = jp.asarray(asign)
        w_mirror = float(args.w_mirror_loss)
        _orig_ppo_loss = ppo_losses.compute_ppo_loss

        def _mirror_ppo_loss(params, normalizer_params, data, rng,
                             ppo_network, **kw):
            loss, metrics = _orig_ppo_loss(params, normalizer_params, data,
                                           rng, ppo_network=ppo_network, **kw)
            obs = data.observation
            apply = ppo_network.policy_network.apply
            logits = apply(normalizer_params, params.policy, obs)
            logits_m = apply(normalizer_params, params.policy,
                             obs[..., operm_j] * osign_j)
            na = logits.shape[-1] // 2          # (loc, raw_scale)
            loc, loc_m = logits[..., :na], logits_m[..., :na]
            sym = jp.mean((loc_m - loc[..., aperm_j] * asign_j) ** 2)
            metrics = dict(metrics)
            metrics["sym_loss"] = sym
            return loss + w_mirror * sym, metrics

        ppo_losses.compute_ppo_loss = _mirror_ppo_loss
        print(f"mirror-symmetry loss armed (w={w_mirror})")

    restore = None
    if args.init_from:
        with open(os.path.join(RUNS, args.init_from, "params.pkl"), "rb") as f:
            restore = pickle.load(f)
        print(f"warm-starting from {args.init_from}/params.pkl")
        if getattr(args, "init_norm_crouch", False):
            lo, hi = (float(x) for x in str(args.cmd_crouch_range).split(","))
            restore, idx = reseat_crouch_norm(restore, env, lo, hi)
            print(f"re-seated the crouch normalizer slots {idx} to mean {(lo + hi) / 2:.3f}")
        if getattr(args, "init_norm_march", False):
            restore, idx = reseat_march_norm(restore, env)
            print(f"re-seated the march (lift, foot-dz) normalizer slots {idx}")

    train_fn = functools.partial(
        ppo.train,
        restore_params=restore,
        num_timesteps=args.steps,
        num_evals=args.num_evals,
        episode_length=episode_length,
        num_envs=args.envs,
        batch_size=args.batch_size,
        unroll_length=args.unroll,
        num_minibatches=args.minibatches,
        num_updates_per_batch=args.updates,
        learning_rate=args.lr,
        entropy_cost=args.entropy,
        discounting=args.discounting,
        normalize_observations=True,
        reward_scaling=1.0,
        network_factory=make_network_factory(args),
        seed=args.seed,
        wrap_env=False,
        policy_params_fn=save_ckpt,
    )
    make_inference_fn, params, metrics = train_fn(
        environment=wrapped, progress_fn=progress)

    with open(os.path.join(out, "params.pkl"), "wb") as f:
        pickle.dump(params, f)
    print(f"saved -> {out}  ({time.time() - t0:.0f}s total)")


if __name__ == "__main__":
    main()
