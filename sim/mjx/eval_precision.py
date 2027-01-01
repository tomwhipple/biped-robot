"""CPU-referee evaluation of PRECISION locomotion skills (ext_cmd policies).

Sibling of eval_ref.py. Where eval_ref referees plain command-tracking (walk /
stand / pivot), this suite grades the 7-channel precision skills the ext_cmd
policy family is trained on: one-leg balance, air-drawn foot circles, straight
1 m walks that stop on a line, backward walks, sidesteps, crouch holds, and
closed-loop waypoint navigation.

Same rule as eval_ref: MJX training numbers are never trusted; every policy is
re-run here in the CPU BimoWalkerEnv (the engine every prior result was
validated in) under conditions that MATCH the hardware claim -- GoPro payload
(0.154 kg), latency (4 ms), gear backlash (0.7 deg), full domain randomization,
IMU-realizable observations. `--nominal` strips DR/latency/backlash for a
clean-plant reference.

Each scenario is a per-step command SCRIPT driven by GROUND-TRUTH state and
graded against explicit success criteria (see SCENARIOS below). Every scenario
opens with 1.0 s of stand command (0,0,0,1,0) to settle; a fall in that first
second (or ever) is a failure.

CAVEAT -- sim-only odometry: the closed-loop scenarios (square_return,
circle_return) steer on the simulator's ground-truth torso pose. The real robot
has no such pose estimate; closing that odometry gap on hardware is a known open
item, so these two scenarios grade the GAIT/turning controller, not a shippable
navigation stack.

`--sil` swaps the python policy for the REAL firmware control stack
(sim/sil/harness.py -> libctrl_sil): the same scenarios, seeds and plant, but
every tick goes sim -> calibrated servo ticks -> firmware obs assembler / gait
clock / MLP -> goal ticks -> sim.  Results land in scorecard_sil.{md,json} and
NEVER overwrite the python-path scorecard (see docs/sil-harness.md).

Run:
  JAX_PLATFORMS=cpu .venv/bin/python sim/mjx/eval_precision.py \
      --run-name mjx_prec_v1 [--episodes 8] [--nominal] [--render] \
      [--sil] [--scenarios balance_L,line_1m,...]
"""
import argparse
import functools
import inspect
import json
import math
import os
import sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
import paths  # noqa: E402
import pickle
import re
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
RUNS = os.path.join(HERE, "..", "runs")
DEFAULT_XML = paths.v6_plant("bimo_biped_v6ar.xml")   # the trainer's default plant
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
SIL_DIR = os.path.join(ROOT, "sim", "sil")

MESA_EGL_VENDOR = "/usr/share/glvnd/egl_vendor.d/50_mesa.json"


def prefer_mesa_egl(environ=os.environ, vendor_file=MESA_EGL_VENDOR):
    """Point an EGL referee at Mesa (mira's Ryzen iGPU), off the shared NVIDIA GPU.

    The referee is a CPU referee: only its --render touches a GPU. On NVIDIA EGL it
    competes with training and with whatever ollama loads (11-27 09:00: a
    qwen2.5vl load took 11.6 of 12.3 GB while six referees rendered in parallel,
    and one died with SIGSEGV inside libnvidia-eglcore; the collector called that a
    referee failure). Mesa renders on the iGPU at ~18 ms per 640x480 frame, and
    llvmpipe takes over if there is no iGPU. Applies only under MUJOCO_GL=egl when
    the caller has not chosen a vendor; BIMO_REFEREE_EGL=nvidia keeps the old
    path. Must run before mujoco (libEGL) is imported. Returns True if it set it.
    """
    if environ.get("MUJOCO_GL") != "egl":
        return False
    if environ.get("BIMO_REFEREE_EGL", "mesa") != "mesa":
        return False
    if environ.get("__EGL_VENDOR_LIBRARY_FILENAMES"):
        return False
    if not os.path.exists(vendor_file):
        return False
    environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = vendor_file
    return True


if __name__ == "__main__":
    prefer_mesa_egl()
    import referee_tree
    referee_tree.delegate(ROOT, sys.argv[1:])   # a branch run: re-exec on the code it trained on

import jax
from brax.training.acme import running_statistics
from video_annot import caption
from brax.training.agents.ppo import networks as ppo_networks

from walker_env import BimoWalkerEnv, cmd_obs_slice, deploy_gait_hz

G = 9.81
MOV_FPS = 20          # referee reel playback rate (see reel_index.json)
_ENV_PARAMS = set(inspect.signature(BimoWalkerEnv.__init__).parameters)
CROUCH_H_TARGET = None   # set in main() from the run's env (crouch_pose_ref)

# referee trace capture: set by --trace in main(); a dict so
# run_one reads the active (dir, scenario name) without new plumbing args.
# None/absent "dir" = capture off (default; the rollout is untouched).
_trace_dir = {"dir": None, "scenario": ""}
# --overload-column (#6): a MEASURING sts_servo_model.STSProtection on every servo in the get-up
# scenarios (the recover_* family); set in main(). The rollout is untouched.
_overload = {"on": False, "scenario": ""}
OVERLOAD_SCENARIO_PREFIX = "recover_"


class _AllServos:
    """The view sts_servo_model.STSProtection reads, widened to EVERY servo on the bus (the held
    arms and neck too: the get-up loads the shoulders), and with its own copy of env._servo so a
    measuring meter never writes the env's. STSProtection.tick reads _servo_tau, data.qvel at
    _jqvel and data.ctrl; its load is a fraction of each servo's effective maximum (the episode's
    DR-drawn stall x the static per-servo profile). Under --supply-sag-ohm the envelope shrinks
    with the supply scale s, and the PWM duty is |tau / (s stall) + w / (s w0)|: the view hands
    the meter tau / s and w / s (s = the scale the tick's last substep RAN on, env._sag_s_run, not
    the relaxed one the next substep will), so a servo at its sagged cap reads 100 %. Without sag
    it passes the env's own arrays."""

    def __init__(self, env):
        self.env = env
        self.data = self
        self._nq_act = env._n_servo
        self._jqvel = env._sqvel
        self._stall_prof = env._stall_prof
        self._w0_prof = env._w0_prof
        self._servo = np.array(list(env._servo), dtype=object)

    def _scale(self):
        return self.env._sag_s_run if self.env._sag_r is not None else None

    def volts(self):
        """The supply the servos ran on: the sagged one under --supply-sag-ohm."""
        s = self._scale()
        return float(self.env.supply_voltage) * (1.0 if s is None else float(s))

    @property
    def _servo_tau(self):
        s = self._scale()
        return self.env._servo_tau if s is None else np.asarray(self.env._servo_tau) / s

    @property
    def qvel(self):
        s = self._scale()
        return self.env.data.qvel if s is None else self.env.data.qvel / s

    @property
    def ctrl(self):
        return self.env.data.ctrl


def overload_meter(env):
    """A measuring-only (enforce=False) STSProtection over every servo of `env`, on the env's
    supply voltage -- the sagged one under --supply-sag-ohm, re-read every tick by
    `overload_tick`: (meter, the view to tick it with)."""
    import sts_servo_model as SM
    view = _AllServos(env)
    return SM.STSProtection(view, env._servo_names, enforce=False, load="duty",
                            volts=view.volts()), view


def overload_tick(meter, view, dt):
    """Tick the meter on the supply this tick's last substep ran on (sagged, or the fixed one)."""
    meter.volts = view.volts()
    meter.tick(view, dt)


def overload_summary(reports):
    """Per joint across a scenario's seeds: the peak load (% of that servo's stall, the duty
    reading the protection compares, and the torque reading), the longest continuous and the
    total time above the 80 % threshold, and in how many seeds it would trip (>= 2 s continuous)."""
    out = {}
    for j in reports[0]:
        rs = [r[j] for r in reports]
        out[j] = dict(peak_pct=round(100 * max(r["peak_duty"] for r in rs), 1),
                      peak_torque_pct=round(100 * max(r["peak_torque"] for r in rs), 1),
                      over80_cont_s=round(max(r["cont_max_duty"] for r in rs), 2),
                      over80_total_s=round(max(r["cum_duty"] for r in rs), 2),
                      would_trip=f"{sum(r['trip_t'] is not None for r in rs)}/{len(rs)}",
                      first_trip_s=min((r["trip_t"] for r in rs if r["trip_t"] is not None),
                                       default=None))
    return out
def thermal_summary(reports):
    """Per joint across a scenario's seeds, under servo_thermal (#6): the largest mean heat (W),
    the largest temperature rise over the episode and the peak (degC), in how many seeds it cut off
    over temperature, and the fewest minutes to the cutoff a servo held at its episode's mean heat
    would take from the idle equilibrium (None = never: its steady temperature stays below)."""
    out = {}
    for j in reports[0]:
        rs = [r[j] for r in reports]
        mins = [r["min_to_cutoff"] for r in rs if r["min_to_cutoff"] is not None]
        out[j] = dict(heat_w=round(max(r["heat_w"] for r in rs), 3),
                      rise_c=round(max(r["t_end"] - r["t_start"] for r in rs), 2),
                      t_peak=round(max(r["t_peak"] for r in rs), 1),
                      cut_off=f"{sum(r['cutoff_s'] is not None for r in rs)}/{len(rs)}",
                      min_to_cutoff=(round(min(mins), 1) if mins else None))
    return out


TRACE_RUN_ROOT = None   # run_dir; makes res["trace"] a run-relative path


# =====================================================================
#  policy + env loading (mirrors eval_ref.py)
# =====================================================================
def _hidden_sizes(net_params, fallback):
    """Derive MLP hidden sizes from checkpoint param shapes (brax names all
    layers hidden_i; the last one is the output layer). Robust across runs
    with different --precision network configurations."""
    try:
        layers = net_params["params"]
        ks = sorted((k for k in layers if k.startswith("hidden_")),
                    key=lambda k: int(k.split("_")[1]))
        return tuple(int(layers[k]["kernel"].shape[1]) for k in ks[:-1])
    except Exception:
        return fallback


def load_policy(run_dir, obs_size, act_size=8):
    with open(os.path.join(run_dir, "params.pkl"), "rb") as f:
        params = pickle.load(f)
    net = ppo_networks.make_ppo_networks(
        observation_size=obs_size, action_size=act_size,
        preprocess_observations_fn=running_statistics.normalize,
        policy_hidden_layer_sizes=_hidden_sizes(params[1], (128, 128)),
        value_hidden_layer_sizes=(_hidden_sizes(params[2], (256, 256))
                                  if len(params) > 2 else (256, 256)))
    make_policy = ppo_networks.make_inference_fn(net)
    policy = jax.jit(make_policy((params[0], params[1]), deterministic=True))
    rng = jax.random.PRNGKey(0)

    def act(obs):
        a, _ = policy(obs[None].astype(np.float32), rng)
        return np.asarray(a[0])
    return act


PROTOTYPE_PAYLOAD_KG = 0.154    # the prototype's GoPro, which its plant lacks

# Scenarios that do not apply on the ROBOT's plant: scored n/a with the
# reason, and left out of the totals (a /N total is over the scenarios run).
_NO_RL_GETUP = ("the robot gets up with the scripted arm sequence (DESIGN.md, "
                "Get-up); the policy drives the legs only, and legs alone "
                "cannot get this body up")
ROBOT_NOT_APPLICABLE = {
    "recover_sit": _NO_RL_GETUP,
    "recover_fallen": _NO_RL_GETUP,
    "handover_stand": ("the prototype's bench-hold handover probe (#29); the "
                       "robot's bench hold is not built yet"),
}


@functools.lru_cache(maxsize=None)
def is_robot_plant(xml):
    """Robot plant (6-DOF legs + head camera) vs a prototype plant; decides
    the pinned payload and which scenarios apply."""
    import mujoco
    import robot_plant
    return robot_plant.is_robot_model(mujoco.MjModel.from_xml_path(xml))


@functools.lru_cache(maxsize=None)
def plant_has_arms(xml):
    """True when the plant has shoulder joints (the legs-only as-built plant has
    none, so a run on it has no get-up scenarios whatever held_joints says)."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(xml)
    return any("shoulder" in m.joint(j).name for j in range(m.njnt))


def referee_payload(xml):
    """The payload the referee pins: the prototype's 154 g GoPro, which its
    plant does not model; none on the robot, whose plant models the camera
    in the head."""
    return 0.0 if is_robot_plant(xml) else PROTOTYPE_PAYLOAD_KG


def _rise_ref_path(p):
    return p if os.path.isabs(p) else os.path.join(HERE, "..", p)


def _rise_ref_secs(p):
    z = np.load(_rise_ref_path(p))
    return float(len(z["t"]) * float(z["control_dt"]))


# -- --servo-chain: the servo response the referee leaves out by default (#417, 2026-12-22) -------
# The default referee (make_env) serves each target with no servo dead time and no act-lag (the
# pole is pinned to 0), and without the firmware's goal speed: a run's act_delay_types,
# act_lag_hz[_max] / act_lag_order and fw_goal_speed are training keys the CPU env does not take.
# The firmware shaper and the tick quantisation ARE inherited (they are the robot's firmware). A
# servo chain adds, through walker_env's act_delay_type_ticks / act_lag_hz / act_lag_stages /
# act_lag_scale / goal_speed_slew (env_mjx's law for each, parity: tests/test_servo_chain.py):
#   measured    the robot as it runs now: the fast servo setting the firmware applies at every
#               arm (`servocfg fast`, reg 85 = 0 / reg 81 = 1; firmware/main/cli.cpp, #195).
#               Loaded +30-tick steps 2026-11-02 (experiments/policy/stand-still/
#               stepresp_fast_fit.json): STS3215 dead 18-27 ms, tau 30-60 ms (median 37.5);
#               STS3250 hip rolls dead 12 ms, tau 18-21 ms. As the env takes it: STS3215 1 tick
#               (20 ms, plus the referee's 4 ms latency) and a first-order pole 4.24 Hz
#               (tau 37.5 ms); STS3250 0 ticks and 8 Hz (tau 20 ms); goal speed on.
#   factory     the STS3215 factory setting (`servocfg factory`, reg 85 = 50 / reg 81 = 20),
#               2026-11-01 loaded steps (experiments/one-leg-stand/2026-11-01-floors-fit.md):
#               STS3215 dead 66-87 ms, t63 117-159 ms -> 4 ticks (80 ms + 4) and 2.9 Hz
#               (tau ~55 ms); the STS3250s as in `measured` (servocfg does not touch them).
#   train-fast  the run's own training chain (config.json) at its fast end: each servo type's
#               lowest dead time, the highest act-lag pole, its order, scale and goal speed
#   train-slow  ... at its slow end: the highest dead time, the lowest pole
#   train       ... as trained: dead time and pole drawn per episode over the run's ranges
# Taus are the step response's t63 less its dead time, as the training recipe took them (--act-lag
# 2.65,8 = tau 20-60 ms "around the measured 30-60 ms"): they include the loaded joint's own rise,
# which the plant's PD adds again, so the measured lag is on the slow side.
SERVO_CHAINS = ("off", "measured", "factory", "train-fast", "train-slow", "train")
_MEASURED_CHAIN = {
    "measured": dict(act_delay_type_ticks={"sts3215": (1, 1), "sts3250": (0, 0)},
                     act_lag_hz=4.24, act_lag_stages=1, act_lag_scale={"hip_roll": 8.0 / 4.24}),
    "factory": dict(act_delay_type_ticks={"sts3215": (4, 4), "sts3250": (0, 0)},
                    act_lag_hz=2.9, act_lag_stages=1, act_lag_scale={"hip_roll": 8.0 / 2.9}),
}


def servo_chain_kwargs(name, cfg):
    """walker_env kwargs for --servo-chain NAME on a run's config.json ({} for off; see
    SERVO_CHAINS). The goal speed needs the firmware shaper (or limiter) in the run's config: a run
    without one gets the chain without it."""
    if name in (None, "", "off"):
        return {}
    if name not in SERVO_CHAINS:
        raise ValueError(f"--servo-chain {name!r}: one of {SERVO_CHAINS}")
    shaped = bool(cfg.get("fw_shaper_hz") or cfg.get("fw_shaper_hz_max") or cfg.get("fw_limit"))
    if name in _MEASURED_CHAIN:
        kw = {k: (dict(v) if isinstance(v, dict) else v) for k, v in _MEASURED_CHAIN[name].items()}
        kw["goal_speed_slew"] = shaped
        return kw
    types = cfg.get("act_delay_types")
    lo_hz = float(cfg.get("act_lag_hz") or 0.0)
    hi_hz = cfg.get("act_lag_hz_max")
    hi_hz = lo_hz if hi_hz is None else float(hi_hz)
    if not types and not int(cfg.get("act_delay_max") or 0) and hi_hz <= 0.0:
        raise ValueError(f"--servo-chain {name}: the run's config.json has no servo chain "
                         "(act_delay_types / act_delay_max / act_lag_hz)")
    kw = dict(act_lag_stages=int(cfg.get("act_lag_order") or 3),
              act_lag_scale=cfg.get("act_lag_scale"),
              goal_speed_slew=bool(cfg.get("fw_goal_speed")) and shaped)
    if types:
        rng = {k: (int(v[0]), int(v[1])) for k, v in types.items()}
        kw["act_delay_type_ticks"] = {
            "train-fast": {k: (a, a) for k, (a, b) in rng.items()},
            "train-slow": {k: (b, b) for k, (a, b) in rng.items()},
            "train": rng}[name]
    elif int(cfg.get("act_delay_max") or 0):
        # the scalar per-episode draw 0..act_delay_max: its ends as a fixed dead time (the CPU env
        # has no scalar draw; 'train' takes the slow end)
        kw["act_delay_ticks"] = 0 if name == "train-fast" else int(cfg["act_delay_max"])
    if name == "train":
        kw.update(act_lag_hz=lo_hz, act_lag_dr_max=(hi_hz if hi_hz > lo_hz else None))
    else:
        kw["act_lag_hz"] = hi_hz if name == "train-fast" else lo_hz
    return kw


def servo_chain_note(name, cfg):
    """the scorecard's conditions clause for --servo-chain NAME"""
    kw = servo_chain_kwargs(name, cfg)
    if not kw:
        return ""
    d = kw.get("act_delay_type_ticks")
    dead = (", ".join(f"{k} {20 * a}" + (f"-{20 * b}" if b != a else "") + " ms"
                      for k, (a, b) in sorted(d.items())) if d
            else f"{20 * kw.get('act_delay_ticks', 0)} ms")
    hz = (f"{kw['act_lag_hz']:g}-{kw['act_lag_dr_max']:g} Hz" if kw.get("act_lag_dr_max")
          else f"{kw.get('act_lag_hz', 0.0):g} Hz")
    sc = kw.get("act_lag_scale")
    sc = (f" x {sc}" if isinstance(sc, str) else
          " x " + ", ".join(f"{k} {v:.2f}" for k, v in sc.items()) if sc else "")
    return (f"; SERVO CHAIN {name}: dead time {dead}, act-lag {hz} order {kw['act_lag_stages']}{sc}, "
            f"goal speed {'on' if kw['goal_speed_slew'] else 'off'}")


def apply_walk_ref_replay(cfg, ref="analytic", feedback=False):
    """--walk-ref-replay: cfg (a run's config.json) set up to grade the analytic walking reference
    at a zero action -- walk_ref -> ref, the residual map on (the run's own scale, else 0.15; at a
    zero action the scale does not matter), the reference's feedback as asked. In place; returns
    cfg"""
    cfg["walk_ref"] = ref
    cfg["walk_ref_residual"] = float(cfg.get("walk_ref_residual") or 0.15)
    cfg["walk_ref_feedback"] = bool(feedback)
    with_range_sensor(cfg)
    return cfg


def with_range_sensor(cfg):
    """#417 sections 28-29: v8 / v9 (walk_ref 'analytic8', 'analytic9' or their npz) need the forward range sensor:
    a config without one gets the sensor's defaults (range_sensor.DEFAULTS). In place; returns cfg"""
    ref = cfg.get("walk_ref")
    if ref and not cfg.get("range_sensor"):
        import walk_ref_analytic as WRA
        try:
            v8 = bool(WRA.load_consts(WRA.resolve_walk_ref(ref)).get("v8"))
        except (OSError, ValueError, KeyError):
            v8 = False
        if v8:
            import range_sensor
            cfg["range_sensor"] = dict(range_sensor.DEFAULTS)
    return cfg


def make_env(cfg, episode_seconds, nominal, xml, extra=None, act_lag_hz=0.0,
             act_delay_ticks=0, servo_chain=None):
    """Eval env: ext_cmd precision plant mirroring config.json construction,
    but pinned to the hardware-claim conditions (or --nominal clean plant).
    extra: per-scenario env overrides (e.g. recover_mix=1.0).
    act_lag_hz: PINNED referee-side servo lag pole (never inherited from the
    run's own training DR -- the referee models the measured servo, not the
    training distribution). The plant's own settings in config.json (held
    joints, per-servo stiffness, hip range) ARE inherited: they are the
    robot, not training conditions.
    servo_chain: one of SERVO_CHAINS (None / 'off' = the default referee, unchanged):
    the servo dead time, act-lag and goal speed of servo_chain_kwargs, over act_lag_hz."""
    kw = {k: v for k, v in cfg.items() if k in _ENV_PARAMS}
    # #417 R11: the rock oversampling is a training distribution, not the robot: the referee grades every
    # run on the plain zero-offset draw (its seeds' draws do not change). Grading under a forced rock is
    # sim/walk_v9_onset.py's rock probe.
    kw.pop("zero_offset_rock_deg", None)
    kw.pop("zero_offset_rock_prob", None)
    kw.update(
        floor_contacts="all",       # a training-only setting: grade the plant as drawn
        xml_path=xml, command_mode=True, ext_cmd=True,
        actuator_model="sts3215", imu_obs=True, getup=False, cmd_fixed=None,
        payload_mass=referee_payload(xml), payload_max=None,
        episode_seconds=episode_seconds, render_mode="rgb_array",
        act_lag_hz=act_lag_hz, act_delay_ticks=act_delay_ticks,
    )
    # --servo-chain (off: nothing changes; the inherited act_lag_scale stays inert at pole 0)
    kw.update(servo_chain_kwargs(servo_chain, cfg))
    # eval-time default: recovery machinery off unless a scenario asks;
    # training-time recover_mix in the config must not leak into e.g.
    # the balance scenarios (fallen resets would break every script)
    kw["recover_mix"] = 0.0
    if cfg.get("rise_ref_npz"):
        # the policy's phase channel (c5) ramps over the RECORDED get-up
        # (env_mjx rise_ref_npz sets rise_secs to its length); the CPU env
        # does not load the reference, so pass its length here
        kw["rise_secs"] = _rise_ref_secs(cfg["rise_ref_npz"])
    if nominal:
        kw.update(domain_rand=False, latency_ms=0.0, latency_ms_max=None,
                  latency_jitter_ms=0.0, backlash_deg=0.0, backlash_deg_max=None)
    else:
        kw.update(domain_rand=True, latency_ms=4.0, latency_ms_max=None,
                  latency_jitter_ms=0.0, backlash_deg=0.7, backlash_deg_max=None)
    # extra LAST so a caller can pin a plant knob (e.g. sil_twin --backlash-deg
    # on the otherwise nominal plant) -- the nominal/claim blocks are defaults
    # a run's lab world (#419) is not inherited: the comparable scenarios grade on the open plane; the lab
    # scenarios put a world in through extra (the run's own, else LAB_WORLD); the literal room, also for a run
    # trained with room_variation, so lab cards stay comparable
    run_world = kw.pop("world", None)
    if extra:
        kw.update(extra)
    if kw.get("world"):
        w = dict(kw["world"])
        if not w.get("world"):
            w["world"] = (run_world or {}).get("world") or LAB_WORLD
        if cfg.get("_referee_zone_friction"):      # --zone-friction; never inherited from the run's training
            w["floor_friction"] = True
        kw["world"] = w
    # hardware-claim pushes are pinned to the HISTORICAL standard (gentle 5 N
    # force shoves @1%) regardless of what the run trained with -- v7/v7b
    # trained with strong velocity kicks and inheriting those into the eval
    # made their scorecards incomparably harsher than v1-v6 (falls 88% under
    # inherited 1 m/s kicks vs 0% nominal, found 2026-07-22)
    # (--push-force/--push-prob replace it on purpose: a push-stress grade,
    # written to its own scorecard_push<N>x<p>)
    # This runs AFTER extra, so a scenario's own push_prob / push_force do not
    # reach the env (push_gauntlet's never have: see ENV_EXTRA). The one way
    # past it is an extra that sets push_kick: that scenario IS its kicks
    # (kick_gauntlet), on the nominal plant too, and --push-force does not add
    # shoves to them.
    kw.update(push_kick=False,
              push_force=cfg.get("_referee_push_force", 5.0) if not nominal else 0.0,
              push_prob=cfg.get("_referee_push_prob", 0.01) if not nominal else 0.0)
    if extra and extra.get("push_kick"):
        kw.update(push_kick=True, push_force=0.0, push_prob=extra["push_prob"],
                  kick_range=extra["kick_range"])
    env = BimoWalkerEnv(**kw)
    env.rise_ref_npz = cfg.get("rise_ref_npz")   # recover_supine_ph picks its phase from it
    set_contact_friction(env, cfg.get("_referee_contact_mu"), cfg.get("_referee_contact_torsion"))
    return env


def set_contact_friction(env, mu=None, torsion=None):
    """--contact-mu / --contact-torsion: grade on this EFFECTIVE foot/floor friction.
    MuJoCo takes the max of a contact pair's friction, so the floor alone cannot go below
    the pads' 1.0: set the floor, every sole pad and the reference soles together (as
    experiments/policy/shaper-train/grade.py set_contact and env_mjx contact_mu_range).
    The nominals are set too, so the per-reset floor DR (x(1 +- friction_range)) draws
    around mu, and the effective sole friction stays >= mu. Other body geoms keep their
    own friction (only the sole was measured, 2026-11-04: mu ~0.45, yaw grip ~0.1 N m)."""
    if mu is None and torsion is None:
        return
    gids = [env._floor_gid] + [g for pads in env._pad_gids for g in pads] + list(env._sole_gids)
    for g in gids:
        for col, val in ((0, mu), (1, torsion)):
            if val is not None:
                env.model.geom_friction[g, col] = float(val)
                env._nom_friction[g, col] = float(val)


# =====================================================================
#  SIL referee column (--sil): the real firmware stack in the act() slot
# =====================================================================
def _run(cmd, what, cwd=None, env=None):
    """Run a prerequisite build/export step; die loudly rather than half-run."""
    print(f"[sil] {what}: {' '.join(cmd)}")
    e = dict(os.environ)
    e.setdefault("JAX_PLATFORMS", "cpu")
    if env:
        e.update(env)
    p = subprocess.run(cmd, cwd=cwd, env=e, text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if p.returncode != 0:
        tail = "\n".join((p.stdout or "").strip().splitlines()[-25:])
        raise SystemExit(
            f"[sil] {what} FAILED (exit {p.returncode}).  The SIL referee "
            f"cannot run; no scorecard_sil written.\n--- last output ---\n"
            f"{tail}")
    return p.stdout or ""


def sil_rise_ref(spec_h):
    """(recording, residual) of the get-up reference a set's headers carry (gen_obs_spec.write_rise_ref):
    the .npz's name and rad per unit action; (None, 0.0) for a set without one."""
    if "#define OBS_RISE_REF" not in open(spec_h).read():
        return None, 0.0
    text = open(os.path.join(os.path.dirname(spec_h), "rise_ref.h")).read()
    return (re.search(r"\(sim/([^)]+)\)", text).group(1),
            float(re.search(r"kRiseResidual = ([^;f]+)f;", text).group(1)))


def sil_profile_for(xml, cfg=None):
    """The policy profile whose compiled spec is this plant's
    (tools/policy_profile.py): None for the deployed set, else a profile of
    firmware/deployed/policies.txt. Chosen by the spec's kPlantXml, and
    exported as $BIMO_POLICY so sim/sil/harness.py sizes its ABI from that
    spec -- which is why this runs BEFORE the harness is first imported.
    cfg (the run's config.json): of several profiles on the plant, the one that
    plays the recorded get-up this run corrects; the first one if none does
    (sil_check_spec then refuses the run)."""
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    import policy_profile
    # The specs are generated into build/policy/ from the committed inputs
    # (firmware/deployed/): build them here when this checkout has not, or
    # they are stale -- the referee builds what it needs, as it does the SIL
    # library (sil_setup).
    _run(["make", "-C", ROOT, "policy", f"PY={sys.executable}"],
         "generating the policy sets")
    plant = os.path.basename(xml)
    found = []
    for prof in [None] + policy_profile.list_profiles():
        try:
            txt = open(policy_profile.files(prof)["spec_h"]).read()
        except OSError:
            continue
        m = re.search(r'kPlantXml\s*=\s*"([^"]+)"', txt)
        if m and m.group(1) == plant:
            found.append(prof)
    if not found:
        # an older plant scored against the deployed spec, as always; a layout
        # it does not share is refused by sil_check_spec
        print(f"[sil] WARNING: no compiled policy spec is for plant {plant}; "
              "using the deployed one (a new plant gets its own: "
              "`make deploy RUN=<a run on it> POLICY=<name>`)",
              file=sys.stderr)
        found = [None]
    # Several profiles can share a plant (v6legs: the float (128,128) net and
    # v6legs256, the int8 (256,256) one). The first is the default; $SIL_PROFILE
    # names another -- e.g. to score a run through its int8 build.
    want = os.environ.get("SIL_PROFILE")
    if want:
        if want not in [f or "" for f in found]:
            raise SystemExit(f"[sil] SIL_PROFILE={want} is not a profile for "
                             f"plant {plant} (those are {found})")
        found = [want]
    if cfg and float(cfg.get("rise_ref_residual") or 0.0) > 0.0:
        npz = os.path.basename(cfg.get("rise_ref_npz") or "")
        found.sort(key=lambda p: sil_rise_ref(policy_profile.files(p)["spec_h"])[0] != npz)   # stable
    prof = found[0]
    loaded = sys.modules.get("harness")
    if loaded is not None and getattr(loaded, "POLICY_PROFILE", None) != prof:
        raise SystemExit(
            f"[sil] the SIL harness is already loaded for profile "
            f"{loaded.POLICY_PROFILE!r}; this plant needs {prof!r} -- one "
            "profile per process")
    if prof:
        os.environ["BIMO_POLICY"] = prof
    else:
        os.environ.pop("BIMO_POLICY", None)
    return prof


def sil_check_spec(H, env, lib=None):
    """The compiled spec must be the scored run's observation and action
    layout: one library serves every run on its plant, so a run trained with
    another joint table or obs layout would be graded through the wrong
    firmware. Dims and joints are fatal; ranges and clock settings warn.
    lib (sil_setup's): what is checked is what the loaded library plays, and
    it must have been built from the headers read here."""
    sp = H.SPEC
    nj = int(env._nq_act)
    hard = []
    ref, residual = sil_rise_ref(H.SPEC_H)
    if lib is not None:
        built = json.loads(lib.spec_string())
        header = re.search(r'kRunName\s*=\s*"([^"]+)"', open(H.SPEC_H).read()).group(1)
        if built["run"] != header or bool(built.get("getup")) != (ref is not None):
            raise SystemExit(f"[sil] {lib.path} was built for {built['run']}, but the profile now holds {header}: "
                             "`make -C firmware/host sil POLICY=<profile>`")
        if lib.getup:
            residual = float(lib.getup["residual"])      # sil_setup gave it the run's
    if list(sp.joint_names) != list(env._act_names):
        hard.append(f"joints {list(sp.joint_names)} vs run {env._act_names}")
    for what, got, want in (("frame", sp.frame_dim, env.obs_frame),
                            ("hist", sp.hist_len, env.obs_hist_len),
                            ("num_cmd", sp.num_cmd, env._ncmd),
                            ("num_joints", sp.num_joints, nj)):
        if int(got) != int(want):
            hard.append(f"{what} {got} vs run {want}")
    if hard:
        raise SystemExit("[sil] the compiled spec (%s) is not this run's "
                         "layout: %s -- regenerate it from a run of this "
                         "recipe (tools/gen_obs_spec.py)"
                         % (os.path.relpath(H.SPEC_H, ROOT), "; ".join(hard)))
    soft = []
    for what, got, want in (("kJointLo", H.JOINT_LO, env._lo),
                            ("kJointHi", H.JOINT_HI, env._hi),
                            ("kJointDefault", H.JOINT_DEFAULT, env._default)):
        if np.max(np.abs(np.asarray(got) - np.asarray(want))) > 1e-5:
            soft.append(what)
    txt = open(H.SPEC_H).read()
    for key, attr in (("kClockStandFreeze", "clock_stand_freeze"),
                      ("kSpeedClock", "speed_clock")):
        m = re.search(key + r"\s*=\s*(true|false)", txt)
        if m and (m.group(1) == "true") != bool(getattr(env, attr, False)):
            soft.append(key)
    # a run that corrects a recorded get-up is graded only on firmware that plays that recording, with the
    # run's residual, under the hold contract
    want = float(getattr(env, "rise_ref_residual", 0.0) or 0.0)
    npz = os.path.basename(env.rise_ref_npz) if want else None
    if abs(residual - want) > 1e-6 or ref != npz or (want and not env.rise_ref_hold):
        raise SystemExit(f"[sil] the compiled policy plays the get-up reference {ref} with residual {residual:g} rad, "
                         f"this run {npz} with {want:g} rad{'' if not want or env.rise_ref_hold else ', not held'}: "
                         "deploy the run to a profile first")
    # so is a residual on the walking reference (walkref/deployed.h has checked its numbers)
    if ("#define OBS_WALK_REF" in txt) != (float(getattr(env, "walk_ref_residual", 0.0) or 0.0) > 0.0):
        raise SystemExit("[sil] one of the compiled policy and this run corrects the walking reference and "
                         "the other does not: deploy the run to a profile first")
    if soft:
        print(f"[sil] WARNING: {', '.join(soft)} in "
              f"{os.path.relpath(H.SPEC_H, ROOT)} differ from this run's: "
              "the SIL column runs the compiled spec's", file=sys.stderr)


def sil_shaper_hz(cfg):
    """The shaper pole a run's config.json was trained at, Hz (the middle of a drawn band, as
    walker_env takes it); 0 for a run trained without the shaper."""
    lo, hi = float(cfg.get("fw_shaper_hz") or 0.0), cfg.get("fw_shaper_hz_max")
    return lo if hi is None else 0.5 * (lo + float(hi))


def sil_setup(run_name, run_dir, verbose=True, profile=None):
    """Import the SIL harness with its prerequisites satisfied.

    profile: the policy profile (sil_profile_for), whose library is built
    with `make -C firmware/host sil POLICY=<profile>`.

    (a) libctrl_sil missing        -> `make -C firmware/host sil`
    (b) <run>.silw missing/stale   -> tools/export_policy_weights.py --run <run>
    (c) cal/cal_nominal.json missing -> harness.write_cal_files()

    Returns (harness_module, SilLib, info_dict).  Any failure is a SystemExit
    with the build/export output attached -- never a partially-run referee."""
    if SIL_DIR not in sys.path:
        sys.path.insert(0, SIL_DIR)
    try:
        import harness as H                                   # noqa: E402
    except Exception as e:                                    # pragma: no cover
        raise SystemExit(f"[sil] cannot import sim/sil/harness.py: {e}")

    # (a) the shared library -------------------------------------------
    if (H.POLICY_PROFILE or None) != (profile or None):
        raise SystemExit(f"[sil] harness profile {H.POLICY_PROFILE!r} but "
                         f"the run needs {profile!r}")
    lib_path = H.find_lib()
    # older than the profile's headers: built for the run this profile held before the last `make deploy`
    if lib_path is None or ("SIL_LIB" not in os.environ
                            and os.path.getmtime(lib_path) < os.path.getmtime(H.SPEC_H)):
        _run(["make", "-C", os.path.join(ROOT, "firmware", "host"), "sil"]
             + ([f"POLICY={profile}"] if profile else []),
             "building libctrl_sil")
        lib_path = H.find_lib()
        if lib_path is None:
            raise SystemExit(
                "[sil] `make -C firmware/host sil` reported success but no "
                f"libctrl_sil landed in {', '.join(H.LIB_DIRS)} "
                "(set $SIL_LIB to point at it)")

    # (b) the exported weights ------------------------------------------
    weights = H.default_weights(run_name)
    params = os.path.join(run_dir, "params.pkl")
    if not os.path.exists(params):
        raise SystemExit(f"[sil] {params} missing -- nothing to export")
    stale = (not os.path.exists(weights)
             or os.path.getmtime(weights) < os.path.getmtime(params))
    if stale:
        why = "missing" if not os.path.exists(weights) else "older than params.pkl"
        if verbose:
            print(f"[sil] {os.path.basename(weights)} {why} -- exporting")
        # --no-golden on purpose: the golden vectors (build/policy/<set>/
        # golden/, `make policy`) are the deployed run's, and the firmware
        # ctests consume them.  A referee pass must not silently re-point
        # them at whatever run it is scoring.
        # --profile: the widths are checked against the spec this library
        # was built from (a run driving the arms is 16 joints, not 12).
        _run([sys.executable,
              os.path.join(ROOT, "tools", "export_policy_weights.py"),
              "--run", run_name, "--no-golden"]
             + (["--profile", profile] if profile else []),
             f"exporting {run_name} weights", cwd=ROOT)
        if not os.path.exists(weights):
            raise SystemExit(f"[sil] export produced no {weights}")

    # (c) the nominal calibration ---------------------------------------
    cal_path = os.path.join(H.CAL_DIR, "cal_nominal.json")
    if not os.path.exists(cal_path):
        H.write_cal_files()

    # the run's own clock, whichever header the library was compiled from
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    gait_hz = deploy_gait_hz(cfg)
    lib = H.SilLib(lib_path, weights, cal_path, gait_hz=gait_hz)
    # a run trained through the shaper deploys with `shape` at its trained pole (docs/training.md): the
    # one walker_env grades at. Any other run keeps the firmware's boot value.
    pole = sil_shaper_hz(cfg)
    if pole:
        lib.set_shaper(pole)
    # likewise the residual of a get-up around the recording this library plays: students of one recording
    # share a profile and differ in weights and residual. sil_check_spec refuses another recording.
    residual = float(cfg.get("rise_ref_residual") or 0.0)
    compiled = sil_rise_ref(H.SPEC_H)
    if (lib.getup and residual > 0.0 and compiled[0] == os.path.basename(cfg.get("rise_ref_npz") or "")
            and abs(lib.getup["residual"] - residual) > 1e-6):
        lib.set_getup_residual(residual)
        if verbose:
            print(f"[sil] residual {residual:g} rad, the run's; the image of profile {profile} has {compiled[1]:g}")
    info = dict(lib=os.path.relpath(lib_path, ROOT),
                weights=os.path.relpath(weights, ROOT),
                cal=os.path.relpath(cal_path, ROOT),
                gait_hz=lib.gait_hz, spec=lib.spec_string(),
                in_order=lib.in_order, out_order=lib.out_order,
                vel_sign_magnitude=bool(lib.vel_sign_magnitude))
    if lib.getup:
        info["getup"] = dict(reference=compiled[0], residual=lib.getup["residual"], residual_compiled=compiled[1])
    if verbose:
        print(f"[sil] lib {info['lib']}  weights {info['weights']}  "
              f"cal {info['cal']}")
        print(f"[sil] spec {info['spec']}")
        print(f"[sil] probe: in={info['in_order']} out={info['out_order']} "
              f"vel_sign_magnitude={info['vel_sign_magnitude']}")
    return H, lib, info


# =====================================================================
#  rollout driver + shared metrics
# =====================================================================
def _yaw(qpos):
    qw, qx, qy, qz = qpos[3:7]
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Driver:
    """Runs one episode, applying a per-step command from a controller and
    recording ground-truth state + smoothness metrics."""

    def __init__(self, env, act, seed, record):
        self.env = env
        self.act = act
        self.seed = seed
        self.record = record
        self.dt = env.control_dt
        obs, _ = env.reset(seed=seed)
        self.obs = obs
        # Green floor marker at the episode's start position (harmless in every
        # scenario; the visible "did it return?" cue for square_return /
        # circle_return / turn_180 / stand). Purely a render decoration.
        env.mark_xy = (float(env.data.qpos[0]), float(env.data.qpos[1]))
        self.fell = False
        self.frames = []
        self.rows = []
        self.cmds = []               # the command tuple applied per tick
        # shared-metric accumulators
        self.slip = []                 # per-contact sole planar speed samples
        self.air_l = self.air_r = 0
        self._prev_sole = [env.data.geom_xpos[g][:2].copy()
                           for g in env._sole_gids]
        self.swings = SwingTracker()

    def initial_gt(self):
        d = self.env.data
        cl, cr = self.env._foot_contacts()
        return dict(x=float(d.qpos[0]), y=float(d.qpos[1]), yaw=_yaw(d.qpos),
                    planar=float(np.hypot(d.qvel[0], d.qvel[1])),
                    con_l=cl, con_r=cr, height=float(d.qpos[2]), up_z=1.0,
                    info=None)

    def step(self, cmd):
        env = self.env
        env.set_command(*cmd)
        self.cmds.append(tuple(float(c) for c in cmd))
        # Feed the TRAINING-correct stacking (SIL harness finding,
        # 2026-07-30): env.step() already returned [f_t, f_{t-1}, f_{t-2}]
        # and pushed f_t, so re-reading env._obs() here prepends a fresh
        # duplicate of f_t onto a ring that already holds it -- the policy
        # got [f_t, f_t, f_{t-1}] (plus a REDRAWN IMU-noise realization).
        # Firmware action divergence vs brax: 0.48 through the old path,
        # 4.9e-3 (tick quantization only) through the training stacking.
        # The new command for this tick belongs in the head frame only, so
        # patch the cmd channels in place instead of rebuilding the frame.
        obs = self.obs.copy()
        nc = getattr(env, "_ncmd", 0)
        if nc:
            # the command channels, before the range term of an obs_range run (#417 section 30)
            obs[cmd_obs_slice(env)] = env._cmd
        self.obs_fed = obs             # exposed for the SIL parity tests
        a = self.act(obs)
        self.obs, _, term, _, info = env.step(a)
        d = env.data
        cl, cr = env._foot_contacts()
        # sole slip: planar geom speed while that foot is in stance
        for i, con in enumerate((cl, cr)):
            p = d.geom_xpos[env._sole_gids[i]][:2].copy()
            v = float(np.linalg.norm(p - self._prev_sole[i]) / self.dt)
            if con:
                self.slip.append(v)
            self._prev_sole[i] = p
        if not cl:
            self.air_l += 1
        if not cr:
            self.air_r += 1
        z0 = getattr(env, "_sole_z0", 0.0)
        self.swings.update((cl, cr), [float(d.geom_xpos[g][2]) - z0 for g in env._sole_gids])
        t_post = len(self.rows) * self.dt + self.dt
        self.rows.append(dict(
            t=t_post, x=float(d.qpos[0]), y=float(d.qpos[1]), yaw=_yaw(d.qpos),
            planar=float(np.hypot(d.qvel[0], d.qvel[1])),
            wob2=float(d.qvel[3] ** 2 + d.qvel[4] ** 2),
            watts=float(info["power_w"]), height=float(info["height"]),
            up_z=float(info["up_z"]), con_l=cl, con_r=cr,
            foot_err=float(info["foot_err"]),
            foot_clear=float(info.get("foot_clear", 0.0)),
            foot_dx=float(info.get("foot_dx", float("nan"))),
            foot_dz=float(info.get("foot_dz", float("nan"))),
            cmd_lift=float(info.get("cmd_lift", 0.0)),
            com_stance=float(info.get("com_stance", float("nan"))),
            recovered=float(info.get("recovered", 1.0))))
        if self.record and len(self.rows) % 3 == 0:
            self.frames.append(env.render())
        if term:
            self.fell = True
        gt = dict(x=float(d.qpos[0]), y=float(d.qpos[1]), yaw=_yaw(d.qpos),
                  planar=float(np.hypot(d.qvel[0], d.qvel[1])),
                  con_l=cl, con_r=cr, height=float(info["height"]),
                  up_z=float(info["up_z"]), info=info)
        return gt, term

    def shared_metrics(self, mass):
        r = self.rows
        n = max(len(r), 1)
        wob = float(np.sqrt(np.mean([x["wob2"] for x in r]))) if r else float("nan")
        watts = float(np.mean([x["watts"] for x in r])) if r else float("nan")
        vbar = float(np.mean([x["planar"] for x in r])) if r else 0.0
        cot = (watts / (mass * G * vbar)) if vbar > 0.05 else None
        slip = float(np.mean(self.slip)) if self.slip else 0.0
        al, ar = self.air_l / n, self.air_r / n
        mean_air = 0.5 * (al + ar)
        sym = abs(al - ar) / max(mean_air, 1e-6)
        return dict(wobble_rms=wob, mean_watts=watts, mean_speed=vbar,
                    cot=cot, foot_slip=slip, air_l=al, air_r=ar, symmetry=sym,
                    **self.swings.summary())



SWING_CLEAR = 0.03      # m: a swing counts as a real lift when its sole peaks this high
SWING_MIN_TICKS = 3     # a swing shorter than this is contact chatter, not a step


class SwingTracker:
    """Per-foot swings (the sole out of contact) and each swing's peak sole
    height above its standing height. A swing ends at touchdown; one shorter
    than SWING_MIN_TICKS is chatter and is not counted. lift_ticks counts the
    ticks with a foot airborne at least SWING_CLEAR high. Tom (2026-10-06):
    make sure one foot actually lifts off the ground -- the scorecard had no
    clearance number for walking."""

    def __init__(self):
        self.peaks = []
        self._peak = [0.0, 0.0]
        self._ticks = [0, 0]
        self.lift_ticks = 0
        self.ticks = 0

    def update(self, contacts, heights):
        self.ticks += 1
        lifted = False
        for i in (0, 1):
            if not contacts[i]:
                self._ticks[i] += 1
                self._peak[i] = max(self._peak[i], heights[i])
                lifted |= heights[i] >= SWING_CLEAR
            else:
                if self._ticks[i] >= SWING_MIN_TICKS:
                    self.peaks.append(self._peak[i])
                self._ticks[i] = 0
                self._peak[i] = 0.0
        self.lift_ticks += int(lifted)

    def summary(self):
        p = np.array(self.peaks, float)
        return dict(swing_n=int(p.size),
                    swing_clear_frac=(float(np.mean(p >= SWING_CLEAR)) if p.size else None),
                    swing_peak_med=(float(np.median(p)) if p.size else None),
                    lift_frac=self.lift_ticks / max(self.ticks, 1))


# --- window helpers ---------------------------------------------------
def _win(rows, t0, t1):
    return [r for r in rows if t0 - 1e-9 <= r["t"] <= t1 + 1e-9]


def _frac(rows, key):
    return sum(1 for r in rows if r[key]) / len(rows) if rows else float("nan")


def _mean(rows, key):
    return float(np.mean([r[key] for r in rows])) if rows else float("nan")


def _drift_rms(rows):
    if not rows:
        return float("nan")
    xs = np.array([r["x"] for r in rows])
    ys = np.array([r["y"] for r in rows])
    return float(np.sqrt(np.mean((xs - xs.mean()) ** 2 + (ys - ys.mean()) ** 2)))


def _wob(rows):
    return float(np.sqrt(np.mean([r["wob2"] for r in rows]))) if rows else float("nan")


def _settles(rows, t0, t1, hold=1.0, thresh=0.15):
    """True if planar speed stays < thresh continuously for `hold` s, with the
    hold COMPLETING within [t0, t1]."""
    run = None
    for r in rows:
        if r["t"] < t0:
            continue
        if r["t"] > t1:
            break
        if r["planar"] < thresh:
            if run is None:
                run = r["t"]
            if r["t"] - run >= hold - 1e-9:
                return True
        else:
            run = None
    return False


# =====================================================================
#  scenarios: each returns (build, evaluate, meta)
#    build()   -> (ctrl(t, gt, ev) -> cmd_tuple, ev_dict)
#    evaluate(rows, ev, fell, N, shared) -> dict(success, metrics, headline)
# =====================================================================
def _lift_of(side):   # -1 = left foot lifted, +1 = right foot lifted
    return -1 if side == "L" else 1


def _swing_key(side):
    return "con_l" if side == "L" else "con_r"


def scen_balance(side):
    lift = _lift_of(side)

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            return (0, 0, 0, 1, lift)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        lift_win = _win(rows, 1.0, 11.0)
        judge_win = _win(rows, 2.0, 11.0)           # skip first 1 s of lift
        contact = _frac(judge_win, _swing_key(side))
        # user criterion (2026-07-18): the lifted foot must be >= 3 cm off
        # the ground -- grade the fraction of the window with real clearance
        clear = (np.mean([r["foot_clear"] >= 0.03 for r in judge_win])
                 if judge_win else float("nan"))
        drift = _drift_rms(lift_win)
        wob = _wob(lift_win)
        watts = _mean(lift_win, "watts")
        # knee-articulation quality (user 2026-07-23): planar CoM offset
        # from the stance sole -- a knee-flexion lift keeps this small, a
        # stuck-out leg lurches the CG forward. Continuous metric only for
        # now (the training kernel targets it; threshold once we see the
        # achievable range).
        com_off = _mean(judge_win, "com_stance")
        # time on ONE foot with the lifted sole >= 3 cm (informational: the
        # pass rule above is unchanged): total, and the longest unbroken run
        one_foot = [bool(r["foot_clear"] >= 0.03 and not r[_swing_key(side)]
                         and r[_swing_key("R" if side == "L" else "L")]) for r in lift_win]
        run = best = 0
        for ok in one_foot:
            run = run + 1 if ok else 0
            best = max(best, run)
        dt_row = rows[1]["t"] - rows[0]["t"] if len(rows) > 1 else 0.02
        one_foot_s, one_foot_run_s = sum(one_foot) * dt_row, best * dt_row
        # sensible minimums (user 2026-07-19): balancing also means STAYING
        # put -- a hop-around that keeps the foot up is not a balance
        success = ((not fell) and contact < 0.05
                   and not math.isnan(clear) and clear >= 0.90
                   and not math.isnan(drift) and drift < 0.10)
        return dict(success=success,
                    metrics=dict(lifted_contact=contact, clear_frac=clear,
                                 drift_rms=drift, wobble=wob, watts=watts,
                                 com_off=com_off, one_foot_s=one_foot_s,
                                 one_foot_run_s=one_foot_run_s),
                    headline=f"clear {clear*100:.0f}%")
    return build, evaluate


def scen_circle_air(side):
    lift = _lift_of(side)

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if t < 2.5:                              # lift 1.5 s
                return (0, 0, 0, 1, lift)
            if t < 7.5:                              # 2 periods of 2.5 s
                tc = t - 2.5
                fx = 0.04 * math.cos(2 * math.pi * tc / 2.5)
                fz = 0.04 * math.sin(2 * math.pi * tc / 2.5)
                return (0, 0, 0, 1, lift, fx, fz)
            return (0, 0, 0, 1, lift)                # hold 1 s
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        circ = _win(rows, 2.5, 7.5)
        touchdown = _frac(circ, _swing_key(side))
        foot_err = _mean(circ, "foot_err")
        clear = (np.mean([r["foot_clear"] >= 0.03 for r in circ])
                 if circ else float("nan"))
        # sensible minimums (user 2026-07-19): the foot must actually TRACE
        # a circle -- >= 3 cm mean radius around its own centroid AND at
        # least one full sweep. (precision_v4 'passed' with 12-19 cm
        # tracking error: lifted and hovering, barely circling.)
        r_traced = float("nan")
        sweep = 0.0
        pts = [(r["foot_dx"], r["foot_dz"]) for r in circ
               if not math.isnan(r["foot_dx"])]
        if len(pts) >= 10:
            p = np.asarray(pts)
            c = p.mean(axis=0)
            d = p - c
            r_traced = float(np.hypot(d[:, 0], d[:, 1]).mean())
            ang = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
            sweep = float(abs(ang[-1] - ang[0]))
        success = ((not fell) and touchdown < 0.10
                   and not math.isnan(clear) and clear >= 0.80
                   and not math.isnan(r_traced) and r_traced >= 0.03
                   and sweep >= 2 * math.pi)
        return dict(success=success,
                    metrics=dict(foot_err=foot_err, touchdown_frac=touchdown,
                                 lifted_contact=touchdown, clear_frac=clear,
                                 traced_radius=r_traced,
                                 sweep_turns=sweep / (2 * math.pi)),
                    headline=f"r={r_traced*100:.1f}cm" if not math.isnan(
                        r_traced) else "n/a")
    return build, evaluate


def scen_line_1m():
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            # spawn-relative (line_rough, 2026-07-30): the mosaic spawns
            # anywhere, so the finish line is start+1 m and lateral drift is
            # measured from the start lane. Identical numbers on the flat
            # plane, where the spawn IS the origin.
            if "x0" not in ev:
                ev.update(x0=gt["x"], y0=gt["y"])
            if ev.get("cross_t") is None:
                if gt["x"] - ev["x0"] >= 1.0:
                    ev.update(cross_t=t, cross_x=gt["x"], cross_y=gt["y"],
                              cross_yaw=gt["yaw"])
                    return (0, 0, 0, 1, 0)
                return (0.4, 0, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        crossed = "cross_t" in ev
        t2m = (ev["cross_t"] - 1.0) if crossed else float("nan")
        y_at = (abs(ev["cross_y"] - ev.get("y0", 0.0))
                if crossed else float("nan"))
        head = abs(ev["cross_yaw"]) if crossed else float("nan")
        if crossed:
            after = [r for r in rows if r["t"] >= ev["cross_t"]]
            overshoot = (max(r["x"] for r in after) - ev["cross_x"]) if after else 0.0
            settled = _settles(rows, ev["cross_t"], ev["cross_t"] + 2.5)
        else:
            overshoot = float("nan")
            settled = False
        success = (not fell) and crossed and t2m <= 8.0 and settled \
            and y_at < 0.15 and overshoot < 0.30
        return dict(success=success,
                    metrics=dict(time_to_1m=t2m, y_at_cross=y_at,
                                 overshoot=overshoot, heading_dev=head),
                    headline=(f"t={t2m:.1f}s" if crossed else "no-cross"))
    return build, evaluate


def scen_backward_1m():
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if ev.get("cross_t") is None and t < 11.0:
                if gt["x"] <= -1.0:
                    ev.update(cross_t=t, cross_y=gt["y"])
                    return (0, 0, 0, 1, 0)
                return (-0.3, 0, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        crossed = "cross_t" in ev
        t = (ev["cross_t"] - 1.0) if crossed else float("nan")
        y_at = abs(ev["cross_y"]) if crossed else float("nan")
        settled = _settles(rows, ev["cross_t"], ev["cross_t"] + 2.5) if crossed else False
        success = (not fell) and crossed and y_at < 0.20 and settled
        return dict(success=success,
                    metrics=dict(time=t, y_drift=y_at),
                    headline=(f"t={t:.1f}s" if crossed else "no-cross"))
    return build, evaluate


def scen_sidestep(side):
    vy = 0.2 if side == "L" else -0.2

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if ev.get("cross_t") is None and t < 7.0:
                if abs(gt["y"]) >= 0.5:
                    ev.update(cross_t=t, cross_x=gt["x"])
                    return (0, 0, 0, 1, 0)
                return (0, vy, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        crossed = "cross_t" in ev
        t = (ev["cross_t"] - 1.0) if crossed else float("nan")
        reached = crossed and t <= 6.0
        x_drift = abs(ev["cross_x"]) if crossed else float("nan")
        settled = _settles(rows, ev["cross_t"], ev["cross_t"] + 2.5) if crossed else False
        success = (not fell) and reached and x_drift < 0.20 and settled
        return dict(success=success,
                    metrics=dict(time=t, x_drift=x_drift),
                    headline=(f"t={t:.1f}s" if crossed else "no-reach"))
    return build, evaluate


def scen_square_return():
    wps = [(1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (0.0, 0.0)]

    def build():
        ev = {"wp": 0, "reached": []}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            i = ev["wp"]
            if i >= len(wps):
                return (0, 0, 0, 1, 0)
            tx, ty = wps[i]
            dx, dy = tx - gt["x"], ty - gt["y"]
            if math.hypot(dx, dy) < 0.15:
                ev["reached"].append(t)
                ev["wp"] = i + 1
                if ev["wp"] >= len(wps):
                    ev["done_t"] = t
                return (0, 0, 0, 1, 0)
            herr = _wrap(math.atan2(dy, dx) - gt["yaw"])
            if abs(herr) > 0.5:
                return (0, 0, float(np.clip(1.2 * herr, -0.8, 0.8)), 1, 0)
            return (0.35, 0, float(np.clip(1.5 * herr, -0.7, 0.7)), 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        reached = len(ev["reached"])
        final = rows[-1] if rows else None
        ret_err = math.hypot(final["x"], final["y"]) if final else float("nan")
        total_t = (ev["done_t"] - 1.0) if "done_t" in ev else float("nan")
        success = (not fell) and reached == len(wps) and ret_err < 0.25
        return dict(success=success,
                    metrics=dict(return_err=ret_err, total_time=total_t,
                                 waypoints=float(reached)),
                    headline=f"ret {ret_err*100:.0f}cm {reached}/4wp")
    return build, evaluate


def scen_circle_return():
    period = 2 * math.pi / 0.7                       # ~8.98 s

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if "start" not in ev:
                ev["start"] = (gt["x"], gt["y"])
            if t - 1.0 < period:
                return (0.35, 0, 0.7, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        final = rows[-1] if rows else None
        sx, sy = ev.get("start", (0.0, 0.0))
        ret_err = math.hypot(final["x"] - sx, final["y"] - sy) if final else float("nan")
        circ = _win(rows, 1.0, 1.0 + period)
        if circ:
            cx = np.mean([r["x"] for r in circ])
            cy = np.mean([r["y"] for r in circ])
            radius = float(np.mean([math.hypot(r["x"] - cx, r["y"] - cy)
                                    for r in circ]))
        else:
            radius = float("nan")
        # radius gate: standing still trivially "returns to start" -- the
        # precision_v1 scorecard's only locomotion "pass" was exactly that.
        # Require the trajectory to actually sweep a circle (commanded
        # radius = v/w = 0.5 m; accept >= 0.3 m mean excursion).
        success = ((not fell) and ret_err < 0.35
                   and not math.isnan(radius) and radius >= 0.3)
        return dict(success=success,
                    metrics=dict(return_err=ret_err, radius=radius),
                    headline=f"ret {ret_err*100:.0f}cm r={radius:.2f}m")
    return build, evaluate


def scen_goal_home():
    """Goal layer (task #15, 2026-07-29): drive the circle_return arc, then
    HOME closed-loop -- an outer P-controller reads ground truth each step
    and steers the velocity commands back to the start point, switching to
    an omnidirectional body-frame creep inside 0.3 m (bearing-chasing at
    close range orbits the goal) and latching stand under 5 cm. The policy
    must track the creep band (0.05-0.25 m/s -- trained since loco_v6creep;
    loco_v5t had never seen commands below 0.3 and generalization alone
    plateaued at 6/8 with 1-3 cm misses). Gate: return < 10 cm, no fall.
    Deploy caveat recorded in docs: this uses ground-truth position; the
    hardware needs an odometry source."""
    period = 2 * math.pi / 0.7

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if "start" not in ev:
                ev["start"] = (gt["x"], gt["y"])
            if t - 1.0 < period:
                return (0.35, 0, 0.7, 1, 0)
            dx = ev["start"][0] - gt["x"]
            dy = ev["start"][1] - gt["y"]
            dist = math.hypot(dx, dy)
            if dist < 0.05:
                ev["homed"] = True
            if ev.get("homed"):
                return (0, 0, 0, 1, 0)
            if dist < 0.30:
                c, s = math.cos(gt["yaw"]), math.sin(gt["yaw"])
                bx = c * dx + s * dy
                by = -s * dx + c * dy
                k = min(max(0.8 * dist, 0.08), 0.25) / max(dist, 1e-6)
                return (k * bx, k * by, 0, 1, 0)
            bearing = math.atan2(dy, dx)
            herr = _wrap(bearing - gt["yaw"])
            wz = max(-0.6, min(0.6, 1.2 * herr))
            vx = (min(max(0.9 * dist, 0.12), 0.4)
                  * max(0.0, math.cos(herr)))
            return (vx, 0, wz, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        final = rows[-1] if rows else None
        sx, sy = ev.get("start", (0.0, 0.0))
        ret_err = (math.hypot(final["x"] - sx, final["y"] - sy)
                   if final else float("nan"))
        circ = _win(rows, 1.0, 1.0 + period)
        radius = (float(np.mean([math.hypot(r["x"] - np.mean([q["x"] for q in circ]),
                                            r["y"] - np.mean([q["y"] for q in circ]))
                                 for r in circ])) if circ else float("nan"))
        success = ((not fell) and ret_err < 0.10
                   and not math.isnan(radius) and radius >= 0.3)
        return dict(success=success,
                    metrics=dict(return_err=ret_err, radius=radius),
                    headline=f"home {ret_err*100:.0f}cm")
    return build, evaluate


def scen_crouch_hold():
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if t < 4.0:
                return (0, 0, 0, 0.7, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        crouch_h = _mean(_win(rows, 2.0, 4.0), "height")   # last 2 s of crouch
        target = 0.7 * N
        herr = abs(crouch_h - target)
        recov = _mean(_win(rows, 6.0, 7.0), "height")      # last 1 s recovery
        success = (not fell) and herr <= 0.035 and recov >= 0.9 * N
        return dict(success=success,
                    metrics=dict(height_err=herr, recovery=recov,
                                 crouch_height=crouch_h),
                    headline=f"hErr {herr*1000:.0f}mm")
    return build, evaluate


def scen_crouch_leg(side):
    lift = _lift_of(side)

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if t < 4.0:
                return (0, 0, 0, 0.85, lift)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        hold = _win(rows, 1.0, 4.0)
        contact = _frac(hold, _swing_key(side))
        herr = abs(_mean(hold, "height") - 0.85 * N)
        success = (not fell) and contact < 0.15
        return dict(success=success,
                    metrics=dict(lifted_contact=contact, height_err=herr),
                    headline=f"contact {contact*100:.1f}%")
    return build, evaluate


def scen_recover_fallen(deadline=6.0):
    """Start fallen (env recover_mix=1.0; start pose set per-scenario via
    ENV_EXTRA -- ragdoll for the full claim, sit for the curriculum stage);
    command is stand. Success = first stand within the deadline AND still
    tall at the end."""
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        t_up = next((r["t"] for r in rows if r["recovered"] > 0.5), None)
        hold = _win(rows, 9.0, 12.0)
        held = _mean(hold, "height") if hold else float("nan")
        success = bool((not fell) and t_up is not None and t_up <= deadline
                       and hold and held >= 0.85 * N)
        return dict(success=success,
                    metrics=dict(
                        time_to_stand=(t_up if t_up is not None
                                       else float("nan")),
                        end_height=held),
                    headline=(f"up in {t_up:.1f}s" if t_up is not None
                              else "no-stand"))
    return build, evaluate


def _ref_start_setup(npz):
    """A scenario setup that starts from a recorded get-up's FIRST frame."""
    def setup(env, drv):
        _ref_setup(env, drv, npz)
    return setup


def _supine_setup(env, drv):
    """recover_supine start: the recorded get-up's first frame (lying on the
    back, arms folded up along the torso) -- the seat-push start state the
    plan of record solves (docs/design-v6/getup-decision-2026-09-17.md)."""
    _ref_setup(env, drv, "getup_ref_v6ar.npz")


SUPINE_NPZ = "getup_ref_v6ar.npz"


def ref_back_phase(npz):
    """Seconds into reference `npz` at which it lies on its back the way the
    supine start does: the time of its first "sit up" keyframe minus that
    of getup_ref_v6ar.npz (whose first frame IS the supine start). 0 for a
    supine reference, ~11.3 s for getup_ref_v6ar_prone_ik.npz (the roll ends
    on the back and the same seat push follows), 0 when there is no
    reference or no "sit up" keyframe."""
    def situp(p):
        z = np.load(_rise_ref_path(p))
        lab = [str(x) for x in z["label"]]
        return float(z["t"][lab.index("sit up")]) if "sit up" in lab else None
    if not npz:
        return 0.0
    t_run, t_sup = situp(npz), situp(SUPINE_NPZ)
    if t_run is None or t_sup is None:
        return 0.0
    return max(0.0, t_run - t_sup)


FWD_SUPINE_NPZ = "getup_ref_v6ar_fwd_supine.npz"
FWD_PRONE_NPZ = "getup_ref_v6ar_fwd_prone.npz"


def _ref_labels(npz):
    z = np.load(_rise_ref_path(npz))
    return [str(x) for x in z["label"]] if "label" in z.files else []


def ref_is_forward(npz):
    """True for a FORWARD get-up reference (issue #417, getup_ref_analytic.py
    fwd_getup: pike onto head and feet, hands planted ahead): it has a
    "headpike 1" keyframe. The seat-push references have "sit up" instead."""
    return bool(npz) and "headpike 1" in _ref_labels(npz)


def _torso_x_up(qpos):
    """World z of the torso's x axis per frame (root quaternion w, x, y, z):
    +1 lying on the back, -1 lying face down (the forward references)."""
    q = np.asarray(qpos)[:, 3:7]
    w, x, y, z = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    return 2.0 * (x * z - w * y)


def ref_prone_phase(npz):
    """Seconds into reference `npz` at which it lies face down the way the
    recover_prone_fwd start does (getup_ref_v6ar_fwd_prone.npz frame 0): 0 for
    a reference that starts prone (the prone-only forward reference, the old
    prone_ik ones) or for none; for one that rolls there first
    (getup_ref_v6ar_fwd_supine.npz) the end of its roll -- the end of its
    "flatten" keyframe, else the start of its "arms up", ~10.9 s. Without
    those labels, the start of the first 1 s the torso lies face down (torso
    x axis world z < -0.9), low (pelvis < 8 cm) and still (root speed < 0.05,
    every joint < 0.1 rad/s); 0 if it never does. The forward references'
    later stages stay face down too (the down-dog), so a bare orientation
    test would not do. At the phase the supine-first reference has its
    shoulders at 90 deg (its roll raised them over the head) where the prone
    start has them at the idle 15 deg: the first ~1 s commands that swing."""
    if not npz:
        return 0.0
    z = np.load(_rise_ref_path(npz))
    xz = _torso_x_up(z["qpos"])
    if xz[0] < -0.9:
        return 0.0
    t = np.asarray(z["t"], dtype=float)
    lab = [str(x) for x in z["label"]] if "label" in z.files else []
    if "flatten" in lab:
        k = len(lab) - 1 - lab[::-1].index("flatten")
        return float(t[min(k + 1, len(t) - 1)])
    if "arms up" in lab:
        return float(t[lab.index("arms up")])
    dt = float(z["control_dt"])
    n = max(1, int(round(1.0 / dt)))
    qv = np.asarray(z["qvel"])
    ok = ((xz < -0.9) & (np.asarray(z["qpos"])[:, 2] < 0.08)
          & (np.linalg.norm(qv[:, :6], axis=1) < 0.05)
          & (np.abs(qv[:, 6:]).max(axis=1) < 0.1))
    run = 0
    for k, good in enumerate(ok):
        run = run + 1 if good else 0
        if run >= n:
            return float(t[k - n + 1])
    return 0.0


def ref_track_break(npz, res, tol=0.1):
    """--ref-replay diagnostic for one episode (run_one's result): the first
    tick the pelvis height is more than `tol` m off the reference's at the
    same phase (rise_t0 + t), with the reference keyframe label there."""
    z = np.load(_rise_ref_path(npz))
    lab = [str(x) for x in z["label"]] if "label" in z.files else None
    dt, T = float(z["control_dt"]), len(z["t"])
    t0 = float(res.get("rise_t0", 0.0))
    for t, h in res.get("heights", []):
        k = int(np.clip(round((t0 + t) / dt), 0, T - 1))
        err = h - float(z["qpos"][k][2])
        if abs(err) > tol:
            where = f'"{lab[k]}"' if lab else f"ref t {k * dt:.2f} s"
            return (f"pelvis {err * 100:+.0f} cm off the reference at t {t:.2f} s "
                    f"(reference t {t0 + t:.2f} s, {where})")
    return f"pelvis within {tol * 100:.0f} cm of the reference throughout"


def _prone_fwd_setup(env, drv):
    """recover_prone_fwd start: the prone forward reference's first frame
    (face down, arms at the walk's idle pose), the policy's reference phase
    set to where ITS reference lies face down (ref_prone_phase): 0 for the
    prone-only reference, the end of the roll for the supine-first one."""
    _ref_setup(env, drv, FWD_PRONE_NPZ,
               t0=ref_prone_phase(getattr(env, "rise_ref_npz", None)))


def _supine_phase_setup(env, drv):
    """recover_supine_ph start: the supine start, with the policy's reference
    phase set to where ITS reference lies on its back (ref_back_phase). A
    reference is indexed by time from the episode start, so a policy trained
    on the prone reference replays the roll from a supine start and fails
    recover_supine; the robot knows which way up it lies (the IMU), so the
    phase it starts the get-up at is a choice it can make. Get-up campaign
    2026-10-22: robot_getup_t3k does recover_supine 0/8, this 8/8."""
    _ref_setup(env, drv, SUPINE_NPZ,
               t0=ref_back_phase(getattr(env, "rise_ref_npz", None)))


def _ref_setup(env, drv, npz, t0=0.0):
    import mujoco
    z = np.load(_rise_ref_path(npz))
    d = env.data
    if z["qpos"].shape[1] != env.model.nq:
        raise ValueError(f"{npz} does not match this plant")
    d.qpos[:] = z["qpos"][0]
    d.qvel[:] = z["qvel"][0]
    names = [str(n) for n in z["joint_names"]]
    tgt = np.array([z["q"][0][names.index(n)] for n in env._servo_names])
    d.ctrl[:] = tgt
    mujoco.mj_forward(env.model, d)
    env._best_h = float(d.qpos[2])
    env._recovered = False
    env._recover_ep = True
    env._rise_t0 = float(t0)
    env._last_target = tgt.copy()
    env._ctrl_buf = [tgt.copy() for _ in range(env.action_latency + 1)]
    env._prev_action[:] = 0.0
    if env.obs_hist_len > 1:
        env._obs_hist = []
        first = env._obs()
        env._obs_hist = [first.copy() for _ in range(env.obs_hist_len - 1)]
        drv.obs = np.concatenate([first] + list(env._obs_hist))
    else:
        drv.obs = env._obs()
    env.mark_xy = (float(d.qpos[0]), float(d.qpos[1]))
    drv._prev_sole = [d.geom_xpos[g][:2].copy() for g in env._sole_gids]


def scen_recover_supine(deadline=28.0, phase=False):
    """Get up from lying on the back (the elbow-arm seat push's start): stand
    command; success = first stand within the deadline AND still tall over the
    last 3 s of the 32 s episode. phase=True: recover_supine_ph, the same
    start at the policy's own on-the-back reference phase (_supine_phase_setup)."""
    def build():
        ev = {"_setup": _supine_phase_setup if phase else _supine_setup}

        def ctrl(t, gt, ev):
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        t_up = next((r["t"] for r in rows if r["recovered"] > 0.5), None)
        hold = _win(rows, 29.0, 32.0)
        held = _mean(hold, "height") if hold else float("nan")
        success = bool(t_up is not None and t_up <= deadline
                       and hold and held >= 0.85 * N)
        return dict(success=success,
                    metrics=dict(time_to_stand=(t_up if t_up is not None
                                                else float("nan")),
                                 end_height=held),
                    headline=(f"up in {t_up:.1f}s" if t_up is not None
                              else "no-stand"))
    return build, evaluate


def scen_recover_prone(deadline=41.0, secs=45.0, npz="getup_ref_v6ar_prone.npz",
                       setup=None):
    """Get up from lying FACE DOWN: a recorded prone get-up's first frame.
    recover_prone: getup_ref_v6ar_prone.npz (arms folded up before the fall;
    legs roll the body onto its back, then the elbow-arm seat push; the
    reference stands at ~33 s). recover_prone_fall: getup_ref_v6ar_prone_ik.npz
    (arms at the walk's idle pose, where a forward fall leaves them;
    getup_ref_analytic.py's searched roll + analytic seat push; get-up
    campaign 2026-10-21). Stand command; success = first stand within the
    deadline AND still tall over the last 3 s of the `secs` episode.
    The forward get-up (issue #417) uses the same grade with its own start:
    recover_supine_fwd (getup_ref_v6ar_fwd_supine.npz frame 0, on the back,
    phase 0; 62 s, deadline 56 s) and recover_prone_fwd (setup
    _prone_fwd_setup; 52 s, deadline 46 s). setup: a start-state hook that
    replaces the plain first-frame start of `npz`."""
    def build():
        ev = {"_setup": setup or _ref_start_setup(npz)}

        def ctrl(t, gt, ev):
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        t_up = next((r["t"] for r in rows if r["recovered"] > 0.5), None)
        hold = _win(rows, secs - 3.0, secs)
        held = _mean(hold, "height") if hold else float("nan")
        success = bool(t_up is not None and t_up <= deadline
                       and hold and held >= 0.85 * N)
        return dict(success=success,
                    metrics=dict(time_to_stand=(t_up if t_up is not None
                                                else float("nan")),
                                 end_height=held),
                    headline=(f"up in {t_up:.1f}s" if t_up is not None
                              else "no-stand"))
    return build, evaluate


def scen_march():
    """March in place: alternating leg lifts every 0.7 s with a height bob
    (knee-articulation exercise, user 2026-07-20). Success: >= 3 clean
    lifted intervals PER LEG (clearance >= 3 cm), no fall, stays put."""
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            phase = (t - 1.0) % 1.4
            lift = -1 if phase < 0.7 else 1
            bob = 0.03 * abs(math.sin(math.pi * (phase % 0.7) / 0.7))
            return (0, 0, 0, 1, lift, 0, bob)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        win = _win(rows, 1.0, 9.4)                 # 6 full L/R cycles
        drift = _drift_rms(win)
        # count clean lifted intervals per side: consecutive stretches of
        # >= 0.3 s with the commanded swing foot clear >= 3 cm
        clean = {"L": 0, "R": 0}
        run_len = 0
        prev_side = None
        for r in win:
            side = "L" if r["cmd_lift"] < -0.5 else (
                "R" if r["cmd_lift"] > 0.5 else None)
            good = side is not None and r["foot_clear"] >= 0.03
            if good and side == prev_side:
                run_len += 1
            else:
                if prev_side and run_len >= 5:      # 5 rows ~ 0.3 s
                    clean[prev_side] += 1
                run_len = 1 if good else 0
            prev_side = side if good else None
        if prev_side and run_len >= 5:
            clean[prev_side] += 1
        success = ((not fell) and clean["L"] >= 3 and clean["R"] >= 3
                   and not math.isnan(drift) and drift < 0.15)
        return dict(success=success,
                    metrics=dict(clean_lifts_l=clean["L"],
                                 clean_lifts_r=clean["R"], drift_rms=drift),
                    headline=f"lifts {clean['L']}L/{clean['R']}R")
    return build, evaluate


def scen_march_knee(settle=1.0):
    """KNEE-HIGH march in place (user 2026-08-01): alternating exaggerated
    knee lifts, the swing sole raised toward the height of the OPPOSITE KNEE
    (env.march_clear -- measured on the plant: 10.4 cm on bimo_biped_v3yaw,
    1.7x the 6 cm nominal lift_height), zero net translation.

    The command script is the training command pattern, replayed: vx/vy/wz
    pinned to 0, the lift channel alternating on the env's own march clock
    (the pinned march_hz cadence when the run trained with one -- it arrives
    through config.json -- else the gait clock, same left-swings-first
    convention as w_feet_phase and the training-time march_mix draw), and c6
    raising the swing-foot target from lift_height up to knee height over
    each swing. No new command channel -- the obs contract is untouched,
    which is the whole point of the encoding.

    Success (user criteria): >= 6 alternating lifts whose peak swing-sole
    clearance exceeds 60% of the knee-high target, total XY drift < 15 cm,
    no fall. Headline: MEDIAN peak clearance across the counted swings."""
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            env = ev["_env"]
            if t < settle:
                return (0, 0, 0, 1, 0)
            # Replay the env's OWN march evolution, whichever clock the run
            # trained on -- march_hz comes through config.json into the eval
            # env, so a run trained at a pinned cadence is graded at that
            # cadence rather than at the referee's guess.
            if getattr(env, "march_hz", 0.0) > 0.0:
                # integer-exact, exactly as the env computes it (the flip
                # must not straddle a float zero crossing -- see env)
                n = env._step_i % env._march_period
                left = n < env._march_half
                ph = 2 * math.pi * n / env._march_period
            else:
                ph = (env._gait_phase if env.gait_clock
                      else 2 * math.pi * 0.7 * (t - settle))
                left = math.sin(ph) >= 0
            lift = -1 if left else 1
            dz = env._march_dz * abs(math.sin(ph))
            return (0, 0, 0, 1, lift, 0, dz)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        env = ev["_env"]
        tgt = float(getattr(env, "march_clear", 0.0))
        win = _win(rows, settle, 1e9)
        # segment into maximal runs of a constant COMMANDED lift side; each
        # run is one swing, scored by its peak achieved sole clearance
        swings = []          # (side, peak_clear)
        side = None
        peak = 0.0
        for r in win:
            s = "L" if r["cmd_lift"] < -0.5 else (
                "R" if r["cmd_lift"] > 0.5 else None)
            if s != side:
                if side is not None:
                    swings.append((side, peak))
                side, peak = s, 0.0
            if s is not None:
                peak = max(peak, r["foot_clear"])
        if side is not None:
            swings.append((side, peak))
        swings = [(s, p) for s, p in swings if s is not None]
        # the window always ends mid-swing -- drop that partial one; and if
        # the episode ended in a FALL, drop the swing it fell during too:
        # a toppling robot's swing sole sails past knee height on the way
        # over (2x the target, measured), which would otherwise turn the
        # headline into a fall artifact. Neither trim can rescue a pass:
        # 10 s is ~20 swings at a pinned 1 Hz cadence (~30 on the gait
        # clock) against a bar of 6.
        if swings:
            swings = swings[:-1]
        if fell and swings:
            swings = swings[:-1]
        # count only swings that ALTERNATE (a run of same-side swings would
        # be a segmentation artifact, not a march) and clear 60% of target
        thresh = 0.60 * tgt
        good = []
        prev = None
        for s, p in swings:
            if p >= thresh and s != prev:
                good.append(p)
            prev = s
        n_good = len(good)
        peaks = [p for _, p in swings]
        med_peak = float(np.median(good)) if good else (
            float(np.median(peaks)) if peaks else float("nan"))
        # total XY drift: max excursion from where the march started
        ref = next(((r["x"], r["y"]) for r in rows if r["t"] >= settle),
                   (rows[0]["x"], rows[0]["y"]) if rows else (0.0, 0.0))
        drift = (max(math.hypot(r["x"] - ref[0], r["y"] - ref[1])
                     for r in win) if win else float("nan"))
        success = bool((not fell) and n_good >= 6
                       and not math.isnan(drift) and drift < 0.15)
        return dict(success=success,
                    metrics=dict(knee_lifts=n_good, swings=len(swings),
                                 peak_clear_med=med_peak,
                                 peak_clear_max=(max(peaks) if peaks
                                                 else float("nan")),
                                 knee_target=tgt,
                                 clear_frac_of_knee=(med_peak / tgt
                                                     if tgt > 0
                                                     else float("nan")),
                                 drift=drift,
                                 com_off=_mean(win, "com_stance")),
                    headline=(f"peak {med_peak*100:.1f}cm"
                              if not math.isnan(med_peak) else "n/a"))
    return build, evaluate


def scen_sway():
    """Lateral sway: track vy = 0.12 sin(2 pi t / 1.6) for 6 s with both
    feet planted-ish (hip-roll exercise). Success: lateral pelvis
    oscillation amplitude >= 2 cm, net drift < 0.15 m, no fall."""
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if t < 7.0:
                vy = 0.12 * math.sin(2 * math.pi * (t - 1.0) / 1.6)
                return (0, vy, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        win = _win(rows, 1.0, 7.0)
        ys = [r["y"] for r in win]
        amp = (max(ys) - min(ys)) / 2 if ys else float("nan")
        drift = abs(ys[-1] - ys[0]) if ys else float("nan")
        success = ((not fell) and not math.isnan(amp) and amp >= 0.02
                   and drift < 0.15)
        return dict(success=success,
                    metrics=dict(sway_amp=amp, net_drift=drift),
                    headline=f"amp {amp*100:.1f}cm")
    return build, evaluate


def _handover_setup(env, drv, settle_s=1.5):
    """Recreate the BENCH state, then hand the plant to the policy (#29).

    The armed ground sessions start from a rigid bench hold: every joint at
    its kJointDefault zero (the `bench` CLI's servo hold), fully settled, and
    the policy takes the bus at t=0 with NO history of its own actions -- the
    firmware fills the history ring with the very first frame it assembles
    (obs::History::fill, ctrl_task.cpp / sil_lib.cpp). The standard referee
    episodes never visit this regime: reset() adds joint noise and the first
    second runs UNDER the policy. Two on-robot falls within seconds of the
    handover (2026-08-31) are the reason this exists.

    Runs after Driver's env.reset() (so the per-episode DR draws are the
    normal ones) and before the first policy tick:
      1. pin the exact bench pose (joints = kJointDefault zeros, zero vel),
      2. settle under the bench's rigid servo hold -- the same per-substep
         PD-with-torque-envelope that step() applies, target pinned at the
         default pose (mirrors the reset() settle for staged getup poses),
      3. prime the referee bookkeeping and the obs history from the SETTLED
         frame, exactly the way g_hist.fill primes the firmware's.
    Draws no RNG in the settle, so the per-seed DR draws stay untouched.
    """
    import mujoco
    # every SERVO holds its home (held ones at their hold): the servo-level
    # slices and home pose, which equal the policy's on every prototype plant
    home = env._sdefault
    sq, sv = env._sqpos, env._sqvel
    d = env.data
    d.qpos[:] = env.model.qpos0
    d.qpos[sq] = home                          # kJointDefault zeros
    d.qvel[:] = 0.0
    d.ctrl[:] = home
    mujoco.mj_forward(env.model, d)
    n = int(round(settle_s / env.sim_dt))
    if env._servo is not None:
        kp, kd, stall, w0 = env._servo         # this episode's DR-scaled servo
        kp = kp * env._kp_prof                 # per-servo stiffness profile
        kd = kd * env._kd_prof
        for _ in range(n):
            q = d.qpos[sq]
            qd = d.qvel[sv]
            cap = stall * np.clip(1.0 - np.abs(qd) / w0, 0.0, 1.0)
            err = home - q
            if env._lash_rad > 0.0:
                err = np.sign(err) * np.maximum(
                    np.abs(err) - 0.5 * env._lash_rad, 0.0)
            d.qfrc_applied[sv] = np.clip(kp * err - kd * qd, -cap, cap)
            mujoco.mj_step(env.model, d)
        d.qfrc_applied[sv] = 0.0
    else:
        for _ in range(n):                     # ideal actuators read data.ctrl
            mujoco.mj_step(env.model, d)
    mujoco.mj_forward(env.model, d)
    # the handover tick: stand command in the frame the ring is filled with
    # (the benched link commands nothing -- the watchdog's defaults are stand)
    env.set_command(0, 0, 0, 1, 0)
    env._prev_action[:] = 0.0
    env._best_h = float(d.qpos[2])
    env._last_target = home.copy()
    env._ctrl_buf = [home.copy() for _ in range(env.action_latency + 1)]
    if env.obs_hist_len > 1:
        # firmware priming, mirrored: ONE frame, copied into every slot
        # (g_hist.fill + build feeds the policy [f0, f0, f0])
        env._obs_hist = []
        first = env._obs()
        env._obs_hist = [first.copy() for _ in range(env.obs_hist_len - 1)]
        drv.obs = np.concatenate([first] + list(env._obs_hist))
    else:
        drv.obs = env._obs()
    # referee bookkeeping restarts at the settled pose
    env.mark_xy = (float(d.qpos[0]), float(d.qpos[1]))
    drv._prev_sole = [d.geom_xpos[g][:2].copy() for g in env._sole_gids]


def scen_handover_stand():
    """Bench->policy handover, judged like stand_10s (issue #29): 10 s of
    stand command from a cold takeover -- rigid bench pose, freshly-filled
    history, no settle under the policy. Success: no fall, drift < 0.15 m.
    --scenarios-only; never part of the default suite (see EXTRA_SCENARIOS)."""
    def build():
        ev = {"_setup": _handover_setup}

        def ctrl(t, gt, ev):
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        if rows:
            x0, y0 = rows[0]["x"], rows[0]["y"]
            drift = max(math.hypot(r["x"] - x0, r["y"] - y0) for r in rows)
        else:
            drift = float("nan")
        success = (not fell) and drift < 0.15
        return dict(success=success,
                    metrics=dict(drift=drift, watts=shared["mean_watts"],
                                 wobble=shared["wobble_rms"]),
                    headline=f"drift {drift*100:.1f}cm")
    return build, evaluate


def scen_stand_10s():
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        if rows:
            x0, y0 = rows[0]["x"], rows[0]["y"]
            drift = max(math.hypot(r["x"] - x0, r["y"] - y0) for r in rows)
        else:
            drift = float("nan")
        success = (not fell) and drift < 0.15
        return dict(success=success,
                    metrics=dict(drift=drift, watts=shared["mean_watts"],
                                 wobble=shared["wobble_rms"]),
                    headline=f"drift {drift*100:.1f}cm")
    return build, evaluate


def scen_stand_off():
    """Torque-off standing (user 2026-07-23: 'stand still with the servos
    powered off to conserve power'). Settle 1.5 s powered, then RELEASE servo
    torque (set_torque_enabled(False)) for the rest of the episode. Grade:
    still standing at the end (height/up_z) AND drift < 0.10 m from where the
    torque was cut. Continuous metrics contrast powered vs off wobble and
    confirm the power story (watts_off ~ 0). The passive resistance while off
    is env.off_frictionloss -- an ESTIMATE of unpowered STS3215 backdrive
    friction (see the sensitivity sweep in the report)."""
    cut_t = 1.5

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            env = ev["_env"]
            if t >= cut_t and env._torque_on:
                env.set_torque_enabled(False)      # release: limp servos
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        powered = _win(rows, 0.0, cut_t)
        off = [r for r in rows if r["t"] >= cut_t]
        # reference = torso planar position at the instant torque was cut
        ref = next(((r["x"], r["y"]) for r in rows if r["t"] >= cut_t),
                   (rows[0]["x"], rows[0]["y"]) if rows else (0.0, 0.0))
        drift = (max(math.hypot(r["x"] - ref[0], r["y"] - ref[1]) for r in off)
                 if off else float("nan"))
        t_end = rows[-1]["t"] if rows else 0.0
        end_win = _win(rows, t_end - 1.0, 1e9)          # last 1 s
        end_h = _mean(end_win, "height")
        end_up = _mean(end_win, "up_z")
        standing = (not fell) and not math.isnan(end_h) and end_h >= 0.85 * N \
            and not math.isnan(end_up) and end_up >= 0.9
        success = bool(standing and not math.isnan(drift) and drift < 0.10)
        return dict(success=success,
                    metrics=dict(drift=drift, end_height=end_h, end_up=end_up,
                                 wob_powered=_wob(powered), wob_off=_wob(off),
                                 watts_off=_mean(off, "watts")),
                    headline=f"drift {drift*100:.1f}cm" if not math.isnan(drift)
                    else "n/a")
    return build, evaluate


def scen_turn_180():
    """Turn in place to face backward, then hold (user 2026-07-23: 'work on
    turning to face a different direction'). No hip-yaw joint exists, so
    this grades friction-pivot stepping: commanded wz=0.7 for pi/0.7 s
    (exactly 180 deg), then stand. Minimums: final facing within 15 deg of
    reversed AND stays in place (max 0.3 m excursion) AND no fall."""
    w_cmd = 0.7
    turn_t = math.pi / w_cmd                        # ~4.49 s

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if "yaw0" not in ev:
                ev["yaw0"] = gt["yaw"]
                ev["x0"], ev["y0"] = gt["x"], gt["y"]
            if t - 1.0 < turn_t:
                return (0, 0, w_cmd, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        final = rows[-1] if rows else None
        yaw0 = ev.get("yaw0", 0.0)
        x0, y0 = ev.get("x0", 0.0), ev.get("y0", 0.0)
        turned = _wrap(final["yaw"] - yaw0) if final else float("nan")
        head_err = abs(_wrap(turned - math.pi)) if final else float("nan")
        after = _win(rows, 1.0, 1e9)
        exc = (max(math.hypot(r["x"] - x0, r["y"] - y0) for r in after)
               if after else float("nan"))
        success = ((not fell) and not math.isnan(head_err)
                   and head_err <= math.radians(15.0) and exc <= 0.3)
        return dict(success=success,
                    metrics=dict(head_err_deg=math.degrees(head_err)
                                 if not math.isnan(head_err) else None,
                                 turned_deg=math.degrees(turned)
                                 if not math.isnan(turned) else None,
                                 excursion=exc),
                    headline=(f"hErr {math.degrees(head_err):.0f}deg "
                              f"exc {exc*100:.0f}cm"
                              if not math.isnan(head_err) else "n/a"))
    return build, evaluate



# --- dynamic scenarios (2026-08-06) -----------------------------------------
# The eleven original scenarios are quasi-static: a command is set and held,
# and nothing argues back. These three ask the policy to REACT -- to a shove,
# to a changing speed command, and to a target that keeps moving. They are the
# cheap third of the dynamic-scenario plan (user 2026-08-06); the ball and the
# 1v1 need real env work, these need none.

def scen_push_gauntlet():
    """Walk a straight line while being shoved at random gait phase.

    push_gauntlet and kick_gauntlet share this script; the env gives them
    different shoves. push_gauntlet gets the referee's standard ones, 5 N for
    one tick at 1 % per tick, like every other scenario: it has NEVER applied
    the kicks its ENV_EXTRA entry names (make_env pins the pushes after the
    extras), so its scores, all of them, are a 13 s line walk at 0.4 m/s under
    gentle shoves and say nothing about hard pushes. It stays that way so that
    old and new cards compare. kick_gauntlet gets the kicks.
    """
    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            if "x0" not in ev:
                ev.update(x0=gt["x"], y0=gt["y"], yaw0=gt["yaw"])
            return (0.4, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        after = _win(rows, 1.0, 1e9)
        if not after or "x0" not in ev:
            return dict(success=False, metrics={}, headline="n/a")
        dist = math.hypot(after[-1]["x"] - ev["x0"], after[-1]["y"] - ev["y0"])
        lateral = max(abs(r["y"] - ev["y0"]) for r in after)
        head_err = abs(_wrap(after[-1]["yaw"] - ev["yaw0"]))
        # survived, kept going, and did not get knocked off the lane
        success = ((not fell) and dist >= 2.0 and lateral <= 0.5
                   and head_err <= math.radians(35.0))
        return dict(success=success,
                    metrics=dict(distance=dist, lateral=lateral,
                                 head_err_deg=math.degrees(head_err)),
                    headline=f"d={dist:.1f}m lat {lateral*100:.0f}cm")
    return build, evaluate


def scen_speed_ladder():
    """Commanded speed climbs 0.1 -> 1.2 m/s in rungs; grade the tracking.

    A single held speed never shows whether the gait can RE-ORGANISE -- the
    transitions are where a two-beat gait either restructures or falls apart
    (cf. periodic reward composition, Siekmann et al. 2021). Error is measured
    only in the back half of each rung, after the transient.
    """
    RUNGS = (0.1, 0.3, 0.6, 0.9, 1.2)
    HOLD = 4.0
    SETTLE = 1.0

    def build():
        ev = {"rungs": RUNGS, "hold": HOLD, "settle": SETTLE}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            i = int((t - SETTLE) // HOLD)
            if i >= len(RUNGS):
                return (0, 0, 0, 1, 0)
            return (RUNGS[i], 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        errs, per_rung = [], []
        for i, v in enumerate(RUNGS):
            t0 = SETTLE + i * HOLD
            win = _win(rows, t0 + HOLD * 0.5, t0 + HOLD)   # back half only
            if not win:
                continue
            got = sum(r["planar"] for r in win) / len(win)
            per_rung.append(got)
            errs.append(abs(got - v))
        if not errs:
            return dict(success=False, metrics={}, headline="n/a")
        mae = sum(errs) / len(errs)
        top = per_rung[-1] if per_rung else float("nan")
        success = (not fell) and mae <= 0.20
        return dict(success=success,
                    metrics=dict(speed_mae=mae, top_speed=top),
                    headline=f"mae {mae:.2f}m/s top {top:.2f}")
    return build, evaluate


def scen_pursuit():
    """Chase a target that keeps moving -- continuous heading re-planning.

    goal_home is a fixed point; this one runs away. The outer loop here is
    deliberately dumb (proportional heading + distance) so the score reflects
    the POLICY's turn-while-walking authority, not a clever planner.
    """
    SETTLE = 1.0
    SPEED = 0.18          # target's own speed, m/s -- catchable, not trivial

    def _target(t):
        # a lazy arc away from the spawn: forward, then curving left
        tt = max(0.0, t - SETTLE)
        r = 1.2
        th = SPEED * tt / r
        return (r * math.sin(th), r * (1.0 - math.cos(th)))

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            if "x0" not in ev:
                ev.update(x0=gt["x"], y0=gt["y"], yaw0=gt["yaw"])
            tx, ty = _target(t)
            # target in the spawn frame -> world
            gx = ev["x0"] + tx * math.cos(ev["yaw0"]) - ty * math.sin(ev["yaw0"])
            gy = ev["y0"] + tx * math.sin(ev["yaw0"]) + ty * math.cos(ev["yaw0"])
            dx, dy = gx - gt["x"], gy - gt["y"]
            dist = math.hypot(dx, dy)
            bearing = _wrap(math.atan2(dy, dx) - gt["yaw"])
            ev.setdefault("d", []).append(dist)
            wz = max(-1.0, min(1.0, 1.5 * bearing))
            # slow down when badly mis-aimed, so it turns instead of arcing wide
            vx = 0.0 if abs(bearing) > 1.2 else max(0.0, min(0.9, 1.2 * dist))
            return (vx, 0, wz, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        d = ev.get("d") or []
        if not d:
            return dict(success=False, metrics={}, headline="n/a")
        tail = d[-max(1, len(d) // 4):]          # last quarter of the chase
        final = sum(tail) / len(tail)
        best = min(d)
        success = (not fell) and final <= 0.40
        return dict(success=success,
                    metrics=dict(final_gap=final, best_gap=best),
                    headline=f"gap {final*100:.0f}cm best {best*100:.0f}cm")
    return build, evaluate


def scen_reversal():
    """Command latency, the responsiveness headline (user 2026-08-06: the
    demo sentence is 'responds to a reversal in X s without a stumble').
    Walk forward 0.5, snap the command to backward -0.3, then to stop; each
    latency is the time from the flip until the heading-frame velocity stays
    inside the tracking band for 0.5 s continuous."""
    V_FWD, V_BACK = 0.5, -0.3
    SETTLE, T_FWD, T_BACK, T_STOP = 1.0, 4.0, 4.0, 3.0

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            ev.setdefault("yaw0", gt["yaw"])
            if t < SETTLE + T_FWD:
                return (V_FWD, 0, 0, 1, 0)
            if t < SETTLE + T_FWD + T_BACK:
                return (V_BACK, 0, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        if not rows:
            return dict(success=False, metrics={}, headline="n/a")
        yaw0 = ev.get("yaw0", rows[0]["yaw"])
        c, s = math.cos(yaw0), math.sin(yaw0)
        ts = [r["t"] for r in rows]
        px = [r["x"] * c + r["y"] * s for r in rows]
        # smoothed forward velocity along the initial heading (~0.3 s + 0.3 s
        # central window; stride-to-stride speed pulses would false-trip a
        # narrow band otherwise)
        k = 5
        v = []
        for i in range(len(rows)):
            j0, j1 = max(0, i - k), min(len(rows) - 1, i + k)
            dt = ts[j1] - ts[j0]
            v.append((px[j1] - px[j0]) / dt if dt > 1e-9 else 0.0)

        def lock(t_flip, t_end, target, tol):
            run = None
            for i, r in enumerate(rows):
                if r["t"] < t_flip:
                    continue
                if r["t"] > t_end:
                    break
                if abs(v[i] - target) <= tol:
                    if run is None:
                        run = r["t"]
                    if r["t"] - run >= 0.5 - 1e-9:
                        return run - t_flip
                else:
                    run = None
            return float("nan")

        t_go = lock(SETTLE, SETTLE + T_FWD, V_FWD, 0.12)
        t_rev = lock(SETTLE + T_FWD, SETTLE + T_FWD + T_BACK, V_BACK, 0.12)
        t_stop = lock(SETTLE + T_FWD + T_BACK,
                      SETTLE + T_FWD + T_BACK + T_STOP, 0.0, 0.15)
        success = bool((not fell)
                       and not math.isnan(t_go)
                       and not math.isnan(t_rev) and t_rev <= 2.0
                       and not math.isnan(t_stop) and t_stop <= 2.0)
        return dict(success=success,
                    metrics=dict(t_go=t_go, t_reverse=t_rev, t_stop=t_stop),
                    headline=(f"rev {t_rev:.1f}s stop {t_stop:.1f}s"
                              if not math.isnan(t_rev) else "no-lock"))
    return build, evaluate


def scen_metronome():
    """March to a metronome whose tempo CHANGES: 1.4 -> 1.0 -> 1.7 Hz full
    L/R cycles, 6 cycles each (user 2026-08-06: cadence/dance as the
    natural-responsiveness demo). The command encoding is the training march
    (c4 alternating, c6 = march_dz*|sin ph|) but the clock is the REFEREE's,
    with continuous phase across the tempo changes -- so the score is tempo
    tracking, not replay. 1.4 and 1.7 Hz sit inside the gait-clock training
    draw (1.25-1.75 Hz); 1.0 Hz is outside it and reported as a stretch
    metric (cadence_err_slow), not required for the pass."""
    SEGS = ((1.4, 6), (1.0, 6), (1.7, 6))     # (full-cycle Hz, cycles)
    SETTLE = 1.0

    def build():
        ev = {"ph": 0.0, "tp": SETTLE}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            env = ev["_env"]
            hz, t0 = 0.0, SETTLE
            for f, cyc in SEGS:
                t1 = t0 + cyc / f
                if t < t1:
                    hz = f
                    break
                t0 = t1
            if hz == 0.0:
                return (0, 0, 0, 1, 0)
            ev["ph"] += 2 * math.pi * hz * (t - ev["tp"])
            ev["tp"] = t
            lift = -1 if math.sin(ev["ph"]) >= 0 else 1   # left swings first
            dz = getattr(env, "_march_dz", 0.0) * abs(math.sin(ev["ph"]))
            return (0, 0, 0, 1, lift, 0, dz)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        bounds, t0 = [], SETTLE
        for f, cyc in SEGS:
            t1 = t0 + cyc / f
            bounds.append((f, t0, t1))
            t0 = t1
        errs = []
        for f, a, b in bounds:
            P = 1.0 / f
            per = []
            for key in ("con_l", "con_r"):
                # liftoff = contact falling edge; first cycle of the segment
                # is the transient and is skipped
                edges, prev = [], None
                for r in rows:
                    if (prev is not None and prev and not r[key]
                            and a <= r["t"] <= b):
                        edges.append(r["t"])
                    prev = r[key]
                evs = [t for t in edges if t >= a + P]
                if len(evs) >= 3:
                    per.append(float(np.median(np.diff(evs))))
            errs.append(float(np.mean([abs(p - P) / P for p in per]))
                        if per else float("nan"))
        in_band = [errs[0], errs[2]]
        cadence_err = (float(np.mean(in_band))
                       if not any(math.isnan(e) for e in in_band)
                       else float("nan"))
        ref = next(((r["x"], r["y"]) for r in rows if r["t"] >= SETTLE),
                   (0.0, 0.0))
        # a seed that falls before SETTLE has rows but none of them settled
        settled = [r for r in rows if r["t"] >= SETTLE]
        drift = (max(math.hypot(r["x"] - ref[0], r["y"] - ref[1]) for r in settled)
                 if settled else float("nan"))
        success = bool((not fell) and not math.isnan(cadence_err)
                       and errs[0] <= 0.15 and errs[2] <= 0.15
                       and not math.isnan(drift) and drift < 0.15)
        return dict(success=success,
                    metrics=dict(cadence_err=cadence_err,
                                 cadence_err_slow=errs[1], drift=drift),
                    headline=(f"cadErr {cadence_err*100:.0f}%"
                              if not math.isnan(cadence_err) else "no-lock"))
    return build, evaluate


def scen_squat_reps():
    """Three squat reps: crouch to 0.70 height for 1.5 s, back to full for
    1.5 s, repeated (user 2026-08-06: leg-workout moves as scenarios). 0.70
    is the lower edge of the cmd-crouch DR the marathon loco runs train with,
    so the depth is in-distribution; the REPS are the new content --
    crouch_hold tests one descent, this tests cyclic knee flexion and
    recovery."""
    DEPTH, HOLD, REPS, SETTLE = 0.70, 1.5, 3, 1.0
    # 2026-09-11: the expected depth is the ENV's crouch target, not
    # DEPTH x nominal -- with crouch_pose_ref the 0.7 command means the
    # feasible level-foot squat, while DEPTH x nominal
    # asked 9.7 cm the legs cannot give. Old configs map identically.

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            if (t - SETTLE) >= REPS * 2 * HOLD:
                return (0, 0, 0, 1, 0)
            ph = (t - SETTLE) % (2 * HOLD)
            return (0, 0, 0, DEPTH if ph < HOLD else 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        herrs, recs = [], []
        for i in range(REPS):
            t0 = SETTLE + i * 2 * HOLD
            down = _win(rows, t0 + HOLD - 0.8, t0 + HOLD)
            up = _win(rows, t0 + 2 * HOLD - 0.8, t0 + 2 * HOLD)
            target = (CROUCH_H_TARGET(DEPTH) if CROUCH_H_TARGET is not None
                      else DEPTH * N)
            herrs.append(abs(_mean(down, "height") - target))
            recs.append(_mean(up, "height"))
        reps_ok = sum(1 for h, rc in zip(herrs, recs)
                      if not math.isnan(h) and h <= 0.035
                      and not math.isnan(rc) and rc >= 0.92 * N)
        drift = _drift_rms(_win(rows, SETTLE, 1e9))
        success = bool((not fell) and reps_ok == REPS
                       and not math.isnan(drift) and drift < 0.10)
        hv = [h for h in herrs if not math.isnan(h)]
        rv = [r for r in recs if not math.isnan(r)]
        return dict(success=success,
                    metrics=dict(reps_ok=reps_ok,
                                 depth_err=(float(np.mean(hv)) if hv
                                            else float("nan")),
                                 recovery=(float(np.mean(rv)) if rv
                                           else float("nan")),
                                 drift_rms=drift),
                    headline=f"{reps_ok}/{REPS} reps")
    return build, evaluate


def scen_weight_shift():
    """Weight-shift drill: alternate 1.5 s single-leg holds, L then R, two
    full rounds with 0.75 s both-feet transitions (user 2026-08-06: workout
    drills; hip-roll + lateral CoM authority over the abduction range opened
    2026-08-02). Command is the balance-lift encoding at 0.85 crouch, same
    as crouch_leg; a hold is clean when the lifted foot stays off the floor
    through the middle of the hold. The transitions are the point -- the
    single-leg HOLD was already graded by balance_L/R."""
    HOLD, GAP, ROUNDS, SETTLE = 1.5, 0.75, 2, 1.0
    CYCLE = 2 * (HOLD + GAP)

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            if t < SETTLE:
                return (0, 0, 0, 1, 0)
            tt = t - SETTLE
            if tt >= ROUNDS * CYCLE:
                return (0, 0, 0, 1, 0)
            ph = tt % CYCLE
            if ph < HOLD:
                return (0, 0, 0, 0.85, -1)
            if ph < HOLD + GAP:
                return (0, 0, 0, 1, 0)
            if ph < 2 * HOLD + GAP:
                return (0, 0, 0, 0.85, 1)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        holds_ok, cons = 0, []
        for i in range(ROUNDS):
            for side, off in (("L", 0.0), ("R", HOLD + GAP)):
                t0 = SETTLE + i * CYCLE + off
                mid = _win(rows, t0 + 0.4, t0 + HOLD)
                c = _frac(mid, _swing_key(side))
                cons.append(c)
                if not math.isnan(c) and c < 0.20:
                    holds_ok += 1
        drift = _drift_rms(_win(rows, SETTLE, 1e9))
        success = bool((not fell) and holds_ok >= 3
                       and not math.isnan(drift) and drift < 0.10)
        cv = [c for c in cons if not math.isnan(c)]
        return dict(success=success,
                    metrics=dict(holds_ok=holds_ok,
                                 lifted_contact=(float(np.mean(cv)) if cv
                                                 else float("nan")),
                                 drift_rms=drift),
                    headline=f"{holds_ok}/{2 * ROUNDS} holds")
    return build, evaluate


# Short walk, every step graded (Tom 2026-10-24: single-leg stands and short
# walks, "EVERY foot lifts off the ground by a few cm (>= 3 cm) on every
# step"). The sole heights are read per tick from the env (they are not in the
# shared rows), so this is the one place a swing is attributed to a FOOT and
# checked against the clearance rule individually.
WALK_STEPS_V = 0.30       # commanded vx, m/s
WALK_STEPS_S = 1.8        # seconds of walk command at the 1.5 Hz clock (2.7 cycles, ~5 steps); follows the policy's clock
WALK_STEPS_T0 = 1.0       # stand first, then the walk command starts
WALK_STEPS_TAIL = 0.4     # a step that BEGINS within this long after the stop command is part of the walk (at 1.5 Hz, likewise)
WALK_MIN_STEPS = 4        # total, and at least 2 per foot
WALK_MIN_PROGRESS = 0.25  # m forward by the end


def walk_steps_swings(samples, t_lo, t_hi, min_ticks=SWING_MIN_TICKS):
    """Per-foot swings from the per-tick samples (t, con_l, con_r, z_l, z_r),
    sole heights above the standing sole height. A swing is a run of >= min_ticks
    ticks with that foot out of contact; its peak is the highest sole point in the
    run. Only swings that BEGIN in [t_lo, t_hi] count. Returns [(foot, t_on, peak)]
    in onset order; a swing still open at the end of the data is closed there."""
    out = []
    for foot, (ic, iz) in (("L", (1, 3)), ("R", (2, 4))):
        run = None
        for smp in samples + [(float("inf"), True, True, 0.0, 0.0)]:
            if not smp[ic]:
                run = (smp[0], smp[iz], 1) if run is None else (run[0], max(run[1], smp[iz]), run[2] + 1)
            elif run is not None:
                if run[2] >= min_ticks and t_lo <= run[0] <= t_hi:
                    out.append((foot, run[0], run[1]))
                run = None
    out.sort(key=lambda r: r[1])
    return out


def scen_walk_steps(lead, gait_hz=1.5):
    """Walk a few steps from standing, starting with the `lead` foot, then
    stop. The gait clock is set at the start of the command so the lead foot
    is the one the clock swings first (sin(phase) > 0 swings L; the policy is
    free to ignore it -- `lead_ok` reports whether it did).

    Pass: no fall; at least WALK_MIN_STEPS steps and at least two per foot,
    where a step is a swing (>= 3 control ticks off the ground) that begins
    between the walk command and WALK_STEPS_TAIL after the stop command; EVERY
    such step lifts ITS foot's sole at least SWING_CLEAR (3 cm) above the
    standing sole height (the per-step, per-foot minimum, not a fraction);
    forward progress >= WALK_MIN_PROGRESS; standing upright (>= 85 % height,
    up_z >= 0.9) at the end; lateral drift < 0.25 m. The command and the tail
    last as many gait cycles at the policy's clock (gait_hz) as at 1.5 Hz: the
    step count is a count of clock cycles."""
    t_stop = WALK_STEPS_T0 + WALK_STEPS_S * 1.5 / gait_hz
    t_tail = WALK_STEPS_TAIL * 1.5 / gait_hz

    def build():
        ev = {"_h": []}

        def ctrl(t, gt, ev):
            env = ev["_env"]
            d = env.data
            z0 = getattr(env, "_sole_z0", 0.0)
            ev["_h"].append((t, bool(gt["con_l"]), bool(gt["con_r"]),
                             float(d.geom_xpos[env._sole_gids[0]][2]) - z0,
                             float(d.geom_xpos[env._sole_gids[1]][2]) - z0))
            if "x0" not in ev and t >= WALK_STEPS_T0:
                ev["x0"], ev["y0"] = gt["x"], gt["y"]
                if getattr(env, "gait_clock", False):
                    env._gait_phase = 0.0 if lead == "L" else -math.pi
            if t < WALK_STEPS_T0:
                return (0, 0, 0, 1, 0)
            if t < t_stop:
                return (WALK_STEPS_V, 0, 0, 1, 0)
            return (0, 0, 0, 1, 0)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        swings = walk_steps_swings(ev["_h"], WALK_STEPS_T0, t_stop + t_tail)
        per = {f: [p for ft, _, p in swings if ft == f] for f in ("L", "R")}
        peaks = [p for _, _, p in swings]
        min_peak = min(peaks) if peaks else 0.0
        short = [max(SWING_CLEAR - p, 0.0) for p in peaks]
        end = rows[-1] if rows else None
        x0 = ev.get("x0")
        progress = (end["x"] - x0) if (end and x0 is not None) else float("nan")
        lateral = abs(end["y"] - ev["y0"]) if (end and "y0" in ev) else float("nan")
        upright = bool(end and end["height"] >= 0.85 * N and end["up_z"] >= 0.9)
        steps_ok = (len(peaks) >= WALK_MIN_STEPS and len(per["L"]) >= 2
                    and len(per["R"]) >= 2)
        clear_ok = bool(peaks) and all(p >= SWING_CLEAR for p in peaks)
        success = ((not fell) and steps_ok and clear_ok and upright
                   and not math.isnan(progress) and progress >= WALK_MIN_PROGRESS
                   and not math.isnan(lateral) and lateral < 0.25)
        return dict(success=success,
                    metrics=dict(steps=len(peaks), steps_l=len(per["L"]), steps_r=len(per["R"]),
                                 min_peak_clear=min_peak,
                                 max_shortfall=max(short) if short else SWING_CLEAR,
                                 steps_short=sum(1 for p in peaks if p < SWING_CLEAR),
                                 lead_ok=float(bool(swings) and swings[0][0] == lead),
                                 progress=progress, lateral=lateral),
                    headline=f"{len(peaks)} steps, min {min_peak*100:.1f}cm")
    return build, evaluate


# =====================================================================
#  the lab world (#419): wander, a route, cable crossings
# =====================================================================
# The three run in the world's static geoms (sim/world_geoms.py; ENV_EXTRA below puts the run's own world, or
# LAB_WORLD, into their env). They are graded only for a run with a world in its config.json or when asked by
# name (--scenarios): never part of a family's card, so the comparable totals do not move.
LAB_WORLD = "lab_2026_12"
LAB_V = 0.18           # m/s: inside the walking recipe's trained command range (0.05-0.24)


def _world_ids(env):
    """{geom id: primitive id} of the world's geoms in the env's model."""
    m = env.model
    if not hasattr(env, "_lab_world_ids"):
        env._lab_world_ids = {g: m.geom(g).name[len("world_"):] for g in range(m.ngeom)
                              if (m.geom(g).name or "").startswith("world_")}
    return env._lab_world_ids


def _world_touch(env, ev):
    """Count this tick's robot-to-world contacts into ev: ticks touching anything, primitives touched."""
    ids = _world_ids(env)
    d = env.data
    hit = set()
    for i in range(d.ncon):
        c = d.contact[i]
        for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
            if a in ids and b not in ids and b != 0:
                hit.add(ids[a])
    if hit:
        ev["touch_ticks"] = ev.get("touch_ticks", 0) + 1
        ev.setdefault("touched", set()).update(hit)
    return hit


def _place(env, drv, x, y, yaw):
    """Move the episode's start (after reset, before the first tick) to (x, y) facing yaw: the free joint's
    position and heading, the heading integrator and the render marker follow."""
    d = env.data
    d.qpos[0], d.qpos[1] = x, y
    q = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
    import mujoco
    q0 = env.model.qpos0[3:7].copy()
    mujoco.mju_mulQuat(d.qpos[3:7], q, q0)
    mujoco.mj_forward(env.model, d)
    if hasattr(env, "_head_ref"):
        env._head_ref = float(yaw)
    env.mark_xy = (float(x), float(y))
    drv._prev_sole = [d.geom_xpos[g][:2].copy() for g in env._sole_gids]


def _lab_world(env):
    import world_geoms
    if not hasattr(env, "_lab_world"):
        env._lab_world = world_geoms.load(env.world["world"])
    return env._lab_world


def _steer(gt, tx, ty, v=LAB_V):
    """The referee's ground-truth P steering (square_return's): turn in place past 0.5 rad, else walk and turn."""
    herr = _wrap(math.atan2(ty - gt["y"], tx - gt["x"]) - gt["yaw"])
    if abs(herr) > 0.5:
        return (0, 0, float(np.clip(1.2 * herr, -0.6, 0.6)), 1, 0)
    return (v, 0, float(np.clip(1.5 * herr, -0.5, 0.5)), 1, 0)


def scen_lab_wander(secs=30.0, hold=3.0):
    """30 s in the room from the seed's spawn point (the env's world spawn: a spawn cell and heading per seed),
    with a new random walking command every `hold` s (vx 0.05-0.24 m/s, vy +-0.05, wz +-0.5 rad/s; the seed's own
    draw). No steering: the policy cannot see the room. Scored: time upright, falls, ticks touching a primitive,
    primitives touched. Pass: no fall."""

    def build():
        ev = {}

        def ctrl(t, gt, ev):
            env = ev["_env"]
            _world_touch(env, ev)
            if "_rng" not in ev:
                ev["_rng"] = np.random.default_rng(int(env.np_random.integers(1 << 30)))
            if t < 1.0:
                return (0, 0, 0, 1, 0)
            k = int((t - 1.0) // hold)
            if ev.get("_k") != k:
                r = ev["_rng"]
                ev["_k"], ev["_cmd"] = k, (float(r.uniform(0.05, 0.24)), float(r.uniform(-0.05, 0.05)),
                                           float(r.uniform(-0.5, 0.5)), 1, 0)
            return ev["_cmd"]
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        t_up = rows[-1]["t"] if rows else 0.0
        touched = sorted(ev.get("touched", ()))
        return dict(success=not fell,
                    metrics=dict(time_upright=t_up, falls=float(fell),
                                 touch_ticks=float(ev.get("touch_ticks", 0)), touched=float(len(touched))),
                    headline=f"up {t_up:.0f}s, {len(touched)} touched")
    return build, evaluate


def scen_lab_route(deadline=75.0):
    """The world's route (world_geoms.lab_route: home -> across the room -> the doorway -> 1 m into the hallway,
    kept >= 0.3 m from the shapes where the floor allows, never under 0.18 m), driven with the referee's
    ground-truth P steering at LAB_V. Scored: the fraction of the route's length completed (the furthest point
    reached, projected on the route), falls, time, primitives touched. Pass: the end reached (within 0.2 m), no
    fall."""

    def build():
        ev = {}

        def setup(env, drv):
            import world_geoms
            route = world_geoms.lab_route(_lab_world(env))
            ev["route"] = route
            d0 = route[1] - route[0]
            _place(env, drv, float(route[0][0]), float(route[0][1]), math.atan2(d0[1], d0[0]))
            seg = np.hypot(*np.diff(route, axis=0).T)
            ev["_cum"] = np.r_[0.0, np.cumsum(seg)]
            ev["wp"], ev["best"] = 1, 0.0
        ev["_setup"] = setup

        def ctrl(t, gt, ev):
            env = ev["_env"]
            _world_touch(env, ev)
            route, cum = ev["route"], ev["_cum"]
            # progress: the furthest arc length whose route point lies within 0.25 m of the robot
            p = np.array([gt["x"], gt["y"]])
            for i in range(len(route) - 1):
                a, b = route[i], route[i + 1]
                L = max(cum[i + 1] - cum[i], 1e-9)
                s = float(np.clip(np.dot(p - a, b - a) / L ** 2, 0, 1))
                if np.hypot(*(a + s * (b - a) - p)) < 0.25:
                    ev["best"] = max(ev["best"], cum[i] + s * L)
            if t < 1.0 or ev.get("done_t") is not None:
                return (0, 0, 0, 1, 0)
            i = ev["wp"]
            tx, ty = route[i]
            if math.hypot(tx - gt["x"], ty - gt["y"]) < (0.20 if i == len(route) - 1 else 0.15):
                ev["wp"] = i + 1
                if ev["wp"] >= len(route):
                    ev["done_t"] = t
                    ev["best"] = float(cum[-1])
                    return (0, 0, 0, 1, 0)
                tx, ty = route[ev["wp"]]
            return _steer(gt, tx, ty)
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        total = float(ev["_cum"][-1]) if "_cum" in ev else float("nan")
        frac = ev.get("best", 0.0) / total if total == total and total > 0 else 0.0
        done = ev.get("done_t") is not None
        t = (ev["done_t"] - 1.0) if done else float("nan")
        return dict(success=(not fell) and done,
                    metrics=dict(route_frac=frac, route_m=total, time=t, falls=float(fell),
                                 touched=float(len(ev.get("touched", ())))),
                    headline=f"route {frac*100:.0f}% of {total:.1f}m")
    return build, evaluate


LAB_APPROACH = 0.5     # m: a cable crossing starts this far before the cable


def lab_crossings(world, groups=None, approach=LAB_APPROACH, beyond=0.35, clear=0.10):
    """[(cable id, angle deg, (x0, y0), yaw)] -- for every cable, a straight walk across its middle at 90 and at
    45 deg, starting `approach` m before it on whichever side has the clearance (the start and the line to
    `beyond` m past the cable stay `clear` m from every other shape: the pelvis' half-width); crossings with no
    clear side are left out (lab_2026_12: k1 and k5 at both angles; k2, k3 and k4 lie against furniture)."""
    import world_geoms
    groups = groups or ("wall", "furniture", "clutter")
    grid = world_geoms.clearance_grid(world, groups)
    out = []
    for p in world["primitives"]:
        if p["group"] != "cable":
            continue
        cx, cy = p["pos"][:2]
        for ang in (90, 45):
            for side in (1, -1):
                yaw = p["yaw"] + side * math.radians(ang)
                ux, uy = math.cos(yaw), math.sin(yaw)
                pts = [(cx + s * ux, cy + s * uy) for s in np.linspace(-approach, beyond, 21)]
                if min(world_geoms.clearance_at(grid, *q) for q in pts) >= clear:
                    out.append((p["id"], ang, pts[0], yaw))
                    break
    return out


def lab_crossings_45(world, approach=LAB_APPROACH, beyond=0.35, clear=0.10):
    """Every straight walk across a cable's middle at 45 deg, in lab_crossings' form, on a floor with the world's
    cables and nothing else (among the furniture only 3 of them are clear in lab_2026_12). A cable has four: from
    either side, and with either foot nearer to it (angle +45: the cable runs ahead to the robot's left, so the
    right foot meets it first; -45: the mirror image). Walks within `clear` m of another cable are left out. One
    per cable in turn, +45 and -45 alternating: lab_2026_12's first 8 episodes are 4 of each, over 5 cables."""
    import world_geoms
    turns = ((-45, 45), (45, -45), (135, 45), (-135, -45))
    cables = [p for p in world["primitives"] if p["group"] == "cable"]
    out = []
    for i in range(4):
        for j, p in enumerate(cables):
            turn, ang = turns[(i + j) % 4]
            cx, cy = p["pos"][:2]
            yaw = p["yaw"] + math.radians(turn)
            pts = [(cx + s * math.cos(yaw), cy + s * math.sin(yaw)) for s in np.linspace(-approach, beyond, 21)]
            rest = [q for q in cables if q is not p]
            if rest:
                grid = world_geoms.clearance_grid(dict(world, primitives=rest), ("cable",), margin=2.0)
                if min(world_geoms.clearance_at(grid, *q) for q in pts) < clear:
                    continue
            out.append((p["id"], ang, pts[0], yaw))
    return out


def scen_lab_cables(crossings=lab_crossings):
    """Walk straight across a cable (seed -> one crossing of lab_crossings: cable k at 90 or 45 deg), at LAB_V
    with the heading held by the ground-truth steering toward a point 0.5 m past it. Scored: crossed (the torso
    0.3 m past the cable line) without a fall; a sole touching the cable is recorded. Pass: crossed, no fall.
    lab_cables_45 is the same walk over lab_crossings_45: 45 deg only, from every side, cables and no furniture."""

    def build():
        ev = {}

        def setup(env, drv):
            w = _lab_world(env)
            xs = crossings(w)
            if not xs:
                raise RuntimeError("lab_cables: no cable crossing has a clear approach in this world")
            # the referee's seeds are 100 i + 7: episode i takes crossing i (mod their count)
            seed = getattr(drv, "seed", 0)
            cid, ang, (x0, y0), yaw = xs[(seed // 100) % len(xs)]
            ev.update(cable=cid, angle=ang, yaw=yaw, start=(x0, y0),
                      goal=(x0 + 1.0 * math.cos(yaw), y0 + 1.0 * math.sin(yaw)))
            _place(env, drv, x0, y0, yaw)
        ev["_setup"] = setup

        def ctrl(t, gt, ev):
            env = ev["_env"]
            hit = _world_touch(env, ev)
            if ev["cable"] in hit:
                ev["cable_touch"] = ev.get("cable_touch", 0) + 1
            along = ((gt["x"] - ev["start"][0]) * math.cos(ev["yaw"])
                     + (gt["y"] - ev["start"][1]) * math.sin(ev["yaw"]))
            ev["along"] = along
            if t < 1.0 or along >= LAB_APPROACH + 0.3 or ev.get("crossed_t"):
                if along >= LAB_APPROACH + 0.3 and not ev.get("crossed_t"):
                    ev["crossed_t"] = t
                return (0, 0, 0, 1, 0)
            return _steer(gt, *ev["goal"])
        return ctrl, ev

    def evaluate(rows, ev, fell, N, shared):
        crossed = ev.get("crossed_t") is not None
        return dict(success=(not fell) and crossed,
                    metrics=dict(crossed=float(crossed), falls=float(fell), angle=float(ev.get("angle", 0)),
                                 cable_touch_ticks=float(ev.get("cable_touch", 0)),
                                 progress=float(ev.get("along", 0.0))),
                    headline=f"{ev.get('cable')}@{ev.get('angle')}: {'crossed' if crossed else 'no'}")
    return build, evaluate


# name -> (episode_seconds, factory, is_locomotion)
def _registry(gait_hz=1.5):
    # gait_hz: the graded policy's clock (walker_env.deploy_gait_hz)
    # (single-leg crouch scenarios removed 2026-07-18, user call;
    # scen_crouch_leg kept in source for reference only)
    reg = {}
    for s in ("L", "R"):
        reg[f"balance_{s}"] = (12.0, scen_balance(s), False)
        reg[f"circle_air_{s}"] = (12.0, scen_circle_air(s), False)
        reg[f"sidestep_{s}"] = (12.0, scen_sidestep(s), True)
    reg["line_1m"] = (14.0, scen_line_1m(), True)
    reg["backward_1m"] = (14.0, scen_backward_1m(), True)
    reg["square_return"] = (45.0, scen_square_return(), True)
    reg["circle_return"] = (16.0, scen_circle_return(), True)
    reg["goal_home"] = (24.0, scen_goal_home(), True)
    reg["line_rough"] = (14.0, scen_line_1m(), True)
    reg["turn_180"] = (10.0, scen_turn_180(), True)
    reg["crouch_hold"] = (10.0, scen_crouch_hold(), False)
    reg["march_in_place"] = (11.0, scen_march(), False)
    # knee-high march: 1 s settle + 10 s of marching (user 2026-08-01)
    reg["march_10s"] = (11.0, scen_march_knee(), False)
    reg["hip_sway"] = (9.0, scen_sway(), False)
    # sit -> stand: the curriculum stage (user 2026-07-19); shorter deadline
    # since the hard part (getting onto the feet) starts closer to done
    reg["recover_sit"] = (12.0, scen_recover_fallen(deadline=5.0), False)
    reg["recover_fallen"] = (12.0, scen_recover_fallen(), False)
    reg["recover_supine"] = (32.0, scen_recover_supine(), False)
    reg["recover_supine_ph"] = (32.0, scen_recover_supine(phase=True), False)
    reg["recover_prone"] = (45.0, scen_recover_prone(), False)
    reg["recover_prone_fall"] = (45.0, scen_recover_prone(npz="getup_ref_v6ar_prone_ik.npz"), False)
    # the forward get-up (issue #417): its references are 48.5 s (supine
    # first) and 42.6 s (prone, the reworked rock end; was 39.1 s), so the
    # episodes and deadlines are longer. The prone replay stands at 39.8 s;
    # a supine reference re-recorded with the same keys grows by ~3.5 s
    # (stands ~49 s, still inside 56 s)
    reg["recover_supine_fwd"] = (62.0, scen_recover_prone(deadline=56.0, secs=62.0,
                                                          npz=FWD_SUPINE_NPZ), False)
    reg["recover_prone_fwd"] = (52.0, scen_recover_prone(deadline=46.0, secs=52.0,
                                                         setup=_prone_fwd_setup), False)
    reg["stand_10s"] = (11.0, scen_stand_10s(), False)
    # torque-off idle: 1.5 s powered settle + 8 s released (user 2026-07-23)
    reg["stand_off"] = (9.5, scen_stand_off(), False)
    # dynamic trio (2026-08-06)
    reg["push_gauntlet"] = (14.0, scen_push_gauntlet(), True)
    # the same walk under real kicks: behind --scenarios only (EXTRA_SCENARIOS)
    reg["kick_gauntlet"] = (14.0, scen_push_gauntlet(), True)
    reg["speed_ladder"] = (22.0, scen_speed_ladder(), True)
    reg["pursuit"] = (24.0, scen_pursuit(), True)
    # responsiveness + workout drills (2026-08-06, natural/responsive plan)
    reg["reversal"] = (12.5, scen_reversal(), True)
    reg["metronome"] = (15.5, scen_metronome(), False)
    reg["squat_reps"] = (10.5, scen_squat_reps(), False)
    reg["weight_shift"] = (10.5, scen_weight_shift(), False)
    # bench->policy handover probe (issue #29). Registered so --scenarios can
    # reach it, but EXCLUDED from the default suite (not in ORDER / any
    # FAMILY_SCENARIOS list; see EXTRA_SCENARIOS): the 144-seed totals of
    # every existing scorecard must stay comparable, and a subset run writes
    # a _partial card anyway.
    reg["handover_stand"] = (10.0, scen_handover_stand(), False)
    # short walk, every step's clearance graded per foot (2026-10-24): behind
    # --scenarios / the run's `eval_scenarios`, so the family totals stay put
    for s in ("L", "R"):
        reg[f"walk_steps_{s}"] = (WALK_STEPS_T0 + WALK_STEPS_S * 1.5 / gait_hz + 3.2,
                                  scen_walk_steps(s, gait_hz), True)
    # the lab world (#419): behind --scenarios, or a run with a world in its config.json
    reg["lab_wander"] = (31.0, scen_lab_wander(), True)
    reg["lab_route"] = (75.0, scen_lab_route(), True)
    reg["lab_cables"] = (16.0, scen_lab_cables(), True)
    reg["lab_cables_45"] = (16.0, scen_lab_cables(lab_crossings_45), True)     # only when asked by name
    return reg


# per-scenario env overrides (env_cache keys on this too)
ENV_EXTRA = {
    "recover_fallen": dict(recover_mix=1.0,
                           recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_sit": dict(recover_mix=1.0,
                        recover_start_mix=(0.0, 0.0, 0.0, 1.0)),
    "recover_supine": dict(recover_mix=1.0,
                           recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_supine_ph": dict(recover_mix=1.0,
                              recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_prone": dict(recover_mix=1.0,
                          recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_prone_fall": dict(recover_mix=1.0,
                               recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_supine_fwd": dict(recover_mix=1.0,
                               recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    "recover_prone_fwd": dict(recover_mix=1.0,
                              recover_start_mix=(1.0, 0.0, 0.0, 0.0)),
    # rough-ground claim (loco_v7knee): the line walk on the 0-20 mm tiled
    # mosaic; the spawn draw puts each seed on a different tile
    "line_rough": dict(terrain_mosaic=True),
    # NOT what push_gauntlet applies: make_env's pin overrides push_prob and leaves push_kick off,
    # so it runs the standard 5 N shoves at 1 % (kick_range reaches the env and is never read).
    # Kept as it is: every card was made this way, and the entry gives the scenario its own env
    "push_gauntlet": dict(push_prob=0.08, kick_range=(0.6, 1.4)),
    # those kicks, really applied: the torso's velocity jumps 0.6-1.4 m/s in a random direction at
    # 8 % per tick, about four times a second. Too hard to rank today's walkers: the two graded on
    # 2026-12-20 (a legs-only student, the torso-v9 candidate) fell 8 of 8, all within 1.7 s
    "kick_gauntlet": dict(push_kick=True, push_prob=0.08, kick_range=(0.6, 1.4)),
    # the lab world (#419): make_env fills in the run's own world name (else LAB_WORLD)
    "lab_wander": dict(world=dict(world=None, groups=["wall", "furniture", "clutter"], spawn=True)),
    "lab_route": dict(world=dict(world=None, groups=["wall", "furniture", "clutter"], spawn=False)),
    "lab_cables": dict(world=dict(world=None, groups=["wall", "furniture", "clutter", "cable"], spawn=False)),
}
ENV_EXTRA["lab_cables_45"] = dict(world=dict(world=None, groups=["cable"], spawn=False))
LAB_SCENARIOS = ["lab_wander", "lab_route", "lab_cables"]      # what a world run's card adds by itself
LAB_OPTIONAL = ["lab_cables_45"]                               # graded by --scenarios / eval_scenarios only

# specialist-family scenario filters (progress review 2026-07-22): a run
# whose config records train.family gets scored only on its own scenarios
FAMILY_SCENARIOS = {
    "loco": ["line_1m", "line_rough", "backward_1m", "sidestep_L",
             "sidestep_R", "turn_180", "square_return", "circle_return",
             "goal_home", "stand_10s", "stand_off",
             "push_gauntlet", "speed_ladder", "pursuit",
             "reversal", "metronome", "squat_reps", "weight_shift"],
    "skills": ["balance_L", "balance_R", "circle_air_L", "circle_air_R",
               "march_in_place", "march_10s", "hip_sway", "crouch_hold",
               "stand_10s", "metronome", "squat_reps", "weight_shift"],
    "getup": ["recover_sit", "recover_fallen", "recover_supine", "recover_supine_ph",
              "recover_prone", "recover_prone_fall"],
}

# the get-up family of a run whose reference is a FORWARD one (issue #417;
# ref_is_forward): its two start states replace the four seat-push ones,
# which start from the old references' poses and phases. A run with an old
# reference, or none, keeps FAMILY_SCENARIOS["getup"] (its cards reproduce).
GETUP_FWD_SCENARIOS = ["recover_sit", "recover_fallen", "recover_supine_fwd",
                       "recover_prone_fwd"]


def family_scenarios(fam, rise_ref_npz=None):
    """The scenario list a run of family `fam` is scored on by default
    (None: not a specialist family). The get-up family depends on the run's
    reference (config.json rise_ref_npz, or --ref-replay's)."""
    if fam == "getup" and ref_is_forward(rise_ref_npz):
        return list(GETUP_FWD_SCENARIOS)
    return list(FAMILY_SCENARIOS[fam]) if fam in FAMILY_SCENARIOS else None


def distill_gate(cfg):
    """The short scenario list infra/night_distill.sh referees a fresh student
    on, from its teacher's config.json: the get-up run's own two starts, else
    the walk gate."""
    if (cfg.get("train") or {}).get("family") != "getup":
        return ["walk_steps_L", "walk_steps_R", "stand_10s"]
    if ref_is_forward(cfg.get("rise_ref_npz")):
        return ["recover_supine_fwd", "recover_prone_fwd"]
    return ["recover_supine_ph", "recover_prone_fall"]

ORDER = ["balance_L", "balance_R", "circle_air_L", "circle_air_R",
         "march_in_place", "march_10s", "hip_sway",
         "line_1m", "backward_1m", "sidestep_L", "sidestep_R",
         "turn_180", "square_return", "circle_return", "goal_home",
         "line_rough", "push_gauntlet", "speed_ladder", "pursuit",
         "reversal", "metronome", "squat_reps", "weight_shift",
         "crouch_hold",
         "recover_sit", "recover_fallen", "stand_10s", "stand_off"]

# scenarios that exist ONLY behind the --scenarios filter (issue #29): never
# part of the default suite, so the comparable 144-card totals never move.
# recover_supine: the get-up family scores it (FAMILY_SCENARIOS), nothing else
# runs it -- it needs the robot plant (it starts from getup_ref_v6ar.npz)
EXTRA_SCENARIOS = ["handover_stand", "recover_supine", "recover_supine_ph", "recover_prone",
                  "recover_prone_fall", "recover_supine_fwd", "recover_prone_fwd",
                  "walk_steps_L", "walk_steps_R", "kick_gauntlet"] + LAB_SCENARIOS

# base-name -> (metric key, formatter) for the md headline column, formatted
# from the across-seed MEAN of that metric
HEADLINE = {
    "goal_home": ("return_err", lambda v: f"home {v*100:.0f}cm"),
    "push_gauntlet": ("distance", lambda v: f"d={v:.1f}m"),
    "kick_gauntlet": ("distance", lambda v: f"d={v:.1f}m"),
    "speed_ladder": ("speed_mae", lambda v: f"mae {v:.2f}m/s"),
    "pursuit": ("final_gap", lambda v: f"gap {v*100:.0f}cm"),
    "reversal": ("t_reverse", lambda v: f"rev {v:.1f}s"),
    "metronome": ("cadence_err", lambda v: f"cadErr {v*100:.0f}%"),
    "squat_reps": ("reps_ok", lambda v: f"{v:.0f}/3 reps"),
    "weight_shift": ("holds_ok", lambda v: f"{v:.0f}/4 holds"),
    "balance": ("clear_frac", lambda v: f"clear {v*100:.0f}%"),
    "walk_steps": ("min_peak_clear", lambda v: f"min peak {v*100:.1f}cm"),
    "circle_air": ("traced_radius", lambda v: f"r={v*100:.1f}cm"),
    "recover_fallen": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_sit": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_supine": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_supine_ph": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_prone": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_prone_fall": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_supine_fwd": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "recover_prone_fwd": ("time_to_stand", lambda v: f"up in {v:.1f}s"),
    "line_1m": ("time_to_1m", lambda v: f"t={v:.1f}s"),
    "line_rough": ("time_to_1m", lambda v: f"t={v:.1f}s"),
    "backward_1m": ("time", lambda v: f"t={v:.1f}s"),
    "sidestep": ("time", lambda v: f"t={v:.1f}s"),
    "turn_180": ("head_err_deg", lambda v: f"hErr {v:.0f}deg"),
    "square_return": ("return_err", lambda v: f"ret {v*100:.0f}cm"),
    "circle_return": ("return_err", lambda v: f"ret {v*100:.0f}cm"),
    "crouch_hold": ("height_err", lambda v: f"hErr {v*1000:.0f}mm"),
    "march_in_place": ("clean_lifts_l", lambda v: f"{v:.0f} clean lifts/leg"),
    "march_10s": ("peak_clear_med", lambda v: f"peak {v*100:.1f}cm"),
    "hip_sway": ("sway_amp", lambda v: f"amp {v*100:.1f}cm"),
    "stand_10s": ("drift", lambda v: f"drift {v*100:.1f}cm"),
    "stand_off": ("drift", lambda v: f"drift {v*100:.1f}cm"),
    "handover_stand": ("drift", lambda v: f"drift {v*100:.1f}cm"),
    "lab_wander": ("time_upright", lambda v: f"up {v:.0f}s"),
    "lab_route": ("route_frac", lambda v: f"route {v*100:.0f}%"),
    "lab_cables": ("crossed", lambda v: f"crossed {v*100:.0f}%"),
    "lab_cables_45": ("crossed", lambda v: f"crossed {v*100:.0f}%"),
}


EXTRA_SCENARIOS += LAB_OPTIONAL


def _headline(name, metrics):
    base = name.rsplit("_", 1)[0] if name.rsplit("_", 1)[-1] in ("L", "R") else name
    key, fmt = HEADLINE[base]
    v = metrics.get(key, {}).get("mean")
    return fmt(v) if v is not None else "n/a"


# =====================================================================
#  aggregation + output
# =====================================================================
def _agg(vals):
    a = np.array([v for v in vals if v is not None and not (isinstance(v, float)
                  and math.isnan(v))], dtype=float)
    if a.size == 0:
        return dict(mean=None, worst=None)
    return dict(mean=float(a.mean()), worst=float(a.max()))


def run_one(env, act, factory, seed, record, N, mass):
    build, evaluate = factory
    ctrl, ev = build()
    ev["_env"] = env          # scenarios that drive the env directly (torque-off)
    drv = Driver(env, act, seed, record)
    if ev.get("_setup"):
        # scenario-owned start-state hook, after reset() and before the first
        # policy tick (handover_stand's bench hold + history prime, #29)
        ev["_setup"](env, drv)
    meter = None
    if _overload["on"] and _overload["scenario"].startswith(OVERLOAD_SCENARIO_PREFIX):
        # measuring only, attached after the start state is set (the env's _servo is the
        # episode's draw by now); ticked after every env step
        meter, view = overload_meter(env)
    gt = drv.initial_gt()
    for step in range(env.max_steps):
        t = step * drv.dt
        gt, term = drv.step(ctrl(t, gt, ev))
        if meter is not None:
            overload_tick(meter, view, drv.dt)
        if term:
            break
    shared = drv.shared_metrics(mass)
    res = evaluate(drv.rows, ev, drv.fell, N, shared)
    res.update(fell=drv.fell, shared=shared, frames=drv.frames)
    # the reference phase the episode started at, and its pelvis heights
    # (--ref-replay's failure diagnostic, ref_track_break)
    res.update(rise_t0=float(getattr(env, "_rise_t0", 0.0)),
               heights=[(row["t"], row["height"]) for row in drv.rows])
    if meter is not None:
        res["overload"] = meter.report()
    if getattr(env, "_th_t", None) is not None:
        # servo_thermal on (the run's config, or a grade term): the episode's heat and temperatures
        res["thermal"] = env.thermal_report()
    # ---- trace capture ----------------------------------------------------
    # Additive & read-only: the rollout, evaluate() inputs, and the
    # scorecard pipeline are untouched. Enabled per `--trace <dir>` in main.
    traces_dir = _trace_dir.get("dir")
    if traces_dir:
        import referee_trace
        name = _trace_dir.get("scenario", "")
        events = {k: v for k, v in ev.items() if not k.startswith("_")}
        path = os.path.join(traces_dir, f"{name}_s{seed}.npz")
        referee_trace.save(path, scenario=name, seed=seed, dt=drv.dt,
                      # BimoWalkerEnv does not retain the `episode_seconds`
                      # ctor arg; the runtime episode length is
                      # max_steps * control_dt (walker_env.py:1134).
                      episode_seconds=env.max_steps * env.control_dt,
                      rows=drv.rows, cmds=drv.cmds, fell=res["fell"],
                      success=res["success"], events=events,
                      swing_summary=drv.swings.summary(), shared=shared,
                      headline=res.get("headline", ""),
                      metrics=res.get("metrics"))
        res["trace"] = os.path.relpath(path, TRACE_RUN_ROOT)
    return res


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--run-name", required=True)
    p.add_argument("--xml", default=None)
    p.add_argument("--episodes", type=int, default=8)
    p.add_argument("--nominal", action="store_true")
    p.add_argument("--render", action="store_true")
    p.add_argument("--scenarios", default=None,
                   help="comma list filter (e.g. balance_L,line_1m)")
    p.add_argument("--sil", action="store_true",
                   help="route every tick through the REAL firmware stack "
                        "(libctrl_sil); writes scorecard_sil.{md,json}")
    p.add_argument("--act-delay-ticks", type=int, default=0,
                   help="apply the measured servo dead time to the plant "
                        "(control ticks of 20 ms; 4 = the 2026-09-05 bench's "
                        "~85 ms). Folds into the _lag column's conditions "
                        "line; only counts as a distinct column via cond")
    p.add_argument("--act-lag-hz", type=float, default=0.0,
                   help="apply the measured servo action-chain lag to the "
                        "plant (3-stage cascade pole, Hz; 2.0 = the "
                        "2026-08-31 bench measurement). Writes "
                        "scorecard_lag.{md,json} -- the lag-less columns "
                        "stay untouched for historical comparability")
    p.add_argument("--servo-chain", choices=SERVO_CHAINS, default="off",
                   help="grade with the servo response the default referee leaves out (#417): "
                        "per-servo-type dead time, the act-lag (its order and per-servo scale) "
                        "and the firmware goal speed, as env_mjx trains them. 'measured' = the "
                        "robot's fast servo setting as stepped on 2026-11-02, 'factory' = the "
                        "factory setting (2026-11-01), 'train-fast' / 'train-slow' / 'train' = "
                        "the run's own training chain at its fast end, its slow end, or drawn "
                        "per episode. Default off = the referee unchanged. Writes "
                        "scorecard_chain-<name>.{md,json}")
    p.add_argument("--trace", metavar="DIR", default=None,
                   help="trace capture: write one "
                        "traces/<scenario>_s<seed>.npz per episode under DIR "
                        "(run-relative or absolute). ADDITIVE — the rollout "
                        "and scorecard numbers are unchanged; parity is the "
                        "gate (tests/test_referee_trace.py).")
    p.add_argument("--joint-frictionloss", type=float, default=None,
                   help="grade on this joint Coulomb friction (N*m) instead "
                        "of the run's own (config.json joint_frictionloss): "
                        "the friction-robustness sweep of the get-up "
                        "campaign. Writes scorecard_fl<value>.{md,json}")
    p.add_argument("--push-force", type=float, default=None,
                   help="push-stress grade: torso shoves of this force (N, held one "
                        "control step) instead of the hardware-claim 5 N. Writes "
                        "scorecard_push<N>x<p>.{md,json}")
    p.add_argument("--push-prob", type=float, default=None,
                   help="push-stress grade: per-control-step shove probability "
                        "instead of the hardware-claim 0.01 (see --push-force)")
    p.add_argument("--contact-mu", type=float, default=None,
                   help="grade on this effective foot/floor sliding friction (floor, sole "
                        "pads and soles together; the plant's pads are 1.0). The measured "
                        "sole (2026-11-04 clamp test) is ~0.45. Writes scorecard_mu<value>")
    p.add_argument("--contact-torsion", type=float, default=None,
                   help="with --contact-mu: torsional friction (m) on the same geoms "
                        "(plant 0.02; the measured yaw grip is ~0.1 N m)")
    p.add_argument("--zone-friction", action="store_true",
                   help="grade the lab scenarios with sliding friction per floor zone (#419): "
                        "each surface drawn per seed from the range the world's JSON assumes "
                        "(its middle with --nominal). Off unless asked, also for a run that "
                        "trained with --world-floor-friction, so lab cards stay comparable. "
                        "Not with --contact-mu, which sets one value everywhere. Writes "
                        "scorecard_zf")
    p.add_argument("--overload-column", action="store_true",
                   help="MEASURE the STS3215 overload protection (sim/sts_servo_model.py "
                        "STSProtection: > 80 %% of stall for 2 s drops a servo to 20 %%) on every "
                        "servo in the get-up scenarios (recover_*), without enforcing it: per joint "
                        "the peak load, the time above 80 %% and whether it would trip (#6). The "
                        "rollout is unchanged. Writes scorecard<...>_ovl.{md,json}")
    p.add_argument("--rise-ref-hold", action="store_true",
                   help="grade with rise_ref_hold on (no handover from the residual "
                        "reference map at recovered) whatever the run trained with: "
                        "the handover counterfactual. Writes scorecard_hold.{md,json}")
    p.add_argument("--ref-replay", metavar="NPZ", default=None,
                   help="grade a get-up REFERENCE, not the policy: the run's plant and "
                        "obs, rise_ref_npz -> NPZ, rise_ref_hold on, every action 0 "
                        "(the reference replayed through the residual map, no RL). "
                        "The baseline a fine-tune must beat. The get-up family's "
                        "scenarios follow NPZ (a forward reference: recover_supine_fwd, "
                        "recover_prone_fwd), and each failed seed's departure from the "
                        "reference is listed. Writes "
                        "scorecard_replay-<npz stem>.{md,json}")
    p.add_argument("--walk-ref-replay", metavar="REF", nargs="?", const="analytic", default=None,
                   help="grade a WALKING reference, not the policy (#417): the run's plant and obs, "
                        "walk_ref -> REF ('analytic' = sim/walk_ref_v6ar.npz, the default; "
                        "'analytic2' = the controller v2, sim/walk_ref_v6ar_v2.npz; 'analytic3' = "
                        "v3, sim/walk_ref_v6ar_v3.npz; 'analytic4' = v4, sim/walk_ref_v6ar_v4.npz; 'analytic5' = v5, "
                        "sim/walk_ref_v6ar_v5.npz; 'analytic6' = v6, sim/walk_ref_v6ar_v6.npz; 'analytic7' = v7, "
                        "sim/walk_ref_v6ar_v7.npz; 'analytic8' = v8, sim/walk_ref_v6ar_v8.npz, and 'analytic9' = v9, "
                        "sim/walk_ref_v6ar_v9.npz, with the range sensor at "
                        "its defaults when the run has none; 'analytic10' = v10, sim/walk_ref_v6ar_v10.npz; 'analytic11' = v11 "
                        "(the range sensor as for v9), sim/walk_ref_v6ar_v11.npz; or an "
                        "npz), the residual map on (the run's walk_ref_residual, else 0.15), every "
                        "action 0 -- the analytic gait open loop through the deploy chain. The "
                        "baseline a --walk-ref residual run must beat. Writes "
                        "scorecard_wref-<REF stem>[_fb].{md,json}")
    p.add_argument("--walk-ref-feedback", action="store_true",
                   help="with --walk-ref-replay: the reference's IMU feedback on "
                        "(walk_ref_analytic.fb_step)")
    args = p.parse_args()
    if args.walk_ref_feedback and not args.walk_ref_replay:
        raise SystemExit("--walk-ref-feedback needs --walk-ref-replay")
    if args.walk_ref_replay and args.ref_replay:
        raise SystemExit("--walk-ref-replay and --ref-replay grade different references")
    if args.servo_chain != "off" and (args.act_lag_hz > 0.0 or args.act_delay_ticks > 0):
        raise SystemExit("--servo-chain sets the dead time and the act-lag: drop --act-lag-hz / "
                         "--act-delay-ticks")
    suffix = "_sil" if args.sil else ""
    if args.act_lag_hz > 0.0 or args.act_delay_ticks > 0:
        suffix = f"{suffix}_lag"
    if args.servo_chain != "off":
        suffix = f"{suffix}_chain-{args.servo_chain}"
    if args.joint_frictionloss is not None:
        suffix = f"{suffix}_fl{args.joint_frictionloss:g}"
    if args.push_force is not None or args.push_prob is not None:
        suffix = (f"{suffix}_push{5.0 if args.push_force is None else args.push_force:g}"
                  f"x{0.01 if args.push_prob is None else args.push_prob:g}")
    if args.contact_mu is not None or args.contact_torsion is not None:
        suffix = (f"{suffix}_mu{'' if args.contact_mu is None else f'{args.contact_mu:g}'}"
                  f"{'' if args.contact_torsion is None else f't{args.contact_torsion:g}'}")
    if args.zone_friction:
        if args.contact_mu is not None:
            raise SystemExit("--zone-friction and --contact-mu: one value everywhere or one per zone, not both")
        suffix = f"{suffix}_zf"
    if args.rise_ref_hold:
        suffix = f"{suffix}_hold"
    if args.overload_column:
        suffix = f"{suffix}_ovl"
        _overload["on"] = True
    if args.ref_replay:
        suffix = f"{suffix}_replay-{os.path.splitext(os.path.basename(args.ref_replay))[0]}"
    if args.walk_ref_replay:
        suffix = (f"{suffix}_wref-{os.path.splitext(os.path.basename(args.walk_ref_replay))[0]}"
                  f"{'_fb' if args.walk_ref_feedback else ''}")
    # a --scenarios subset must not clobber the run's full reel either --
    # the scorecard learned this 2026-08-03 (guard below), but the movie
    # path didn't and a stand-only render overwrote two full reels
    # (2026-08-12). One suffix, decided before ANY artifact path is built.
    if args.scenarios:
        suffix = f"{suffix}_partial"
    stack = ("SIL (firmware stack)" if args.sil else
             "reference replay" if (args.ref_replay or args.walk_ref_replay) else "python policy")

    run_dir = os.path.join(RUNS, args.run_name)
    if args.trace:
        tdir = (args.trace if os.path.isabs(args.trace)
                else os.path.join(run_dir, args.trace))
        _trace_dir["dir"] = tdir
        _trace_dir["scenario"] = ""
        os.makedirs(tdir, exist_ok=True)
        print(f"trace capture -> {tdir}")
    global TRACE_RUN_ROOT
    TRACE_RUN_ROOT = run_dir if args.trace else None
    with open(os.path.join(run_dir, "config.json")) as f:
        cfg = json.load(f)
    if args.joint_frictionloss is not None:
        cfg["joint_frictionloss"] = args.joint_frictionloss
    if args.push_force is not None:
        cfg["_referee_push_force"] = args.push_force
    if args.push_prob is not None:
        cfg["_referee_push_prob"] = args.push_prob
    if args.contact_mu is not None:
        cfg["_referee_contact_mu"] = args.contact_mu
    if args.contact_torsion is not None:
        cfg["_referee_contact_torsion"] = args.contact_torsion
    if args.zone_friction:
        cfg["_referee_zone_friction"] = True
    if args.rise_ref_hold:
        cfg["rise_ref_hold"] = True
    if args.ref_replay:
        if args.sil:
            raise SystemExit("--ref-replay grades a reference, not a firmware stack")
        cfg["rise_ref_npz"] = args.ref_replay
        cfg["rise_ref_hold"] = True
    if args.walk_ref_replay:
        apply_walk_ref_replay(cfg, args.walk_ref_replay, args.walk_ref_feedback)
    if args.sil and cfg.get("walk_ref"):
        # the firmware plays one walking reference, on fixed settings (tools/policy_profile.py WALK_REF);
        # sil_check_spec then asks for a library built around it
        sys.path.insert(0, os.path.join(ROOT, "tools"))
        import policy_profile
        bad = policy_profile.walk_ref_mismatch(cfg)
        if args.walk_ref_replay or bad:
            raise SystemExit("--sil: the firmware does not play this run's walking reference: "
                             + ("--walk-ref-replay grades the Python's" if args.walk_ref_replay
                                else "; ".join(bad)))
    xml = args.xml or cfg.get("xml_path") or DEFAULT_XML
    xml = paths.resolve_plant(xml)

    reg = _registry(deploy_gait_hz(cfg))
    names = ORDER
    fam = (cfg.get("train", {}) or {}).get("family", "all")
    fam_list = family_scenarios(fam, cfg.get("rise_ref_npz"))
    if not args.scenarios and fam_list is not None:
        # the get-up family follows the run's reference (forward: issue #417)
        names = [n for n in ORDER + EXTRA_SCENARIOS if n in fam_list]
        print(f"[family={fam}] scoring {len(names)} scenarios")
    extra_eval = [w.strip() for w in ((cfg.get("train", {}) or {}).get("eval_scenarios") or "").split(",")
                  if w.strip()]
    if extra_eval and not args.scenarios:
        # the run asked for scenarios beyond its family's list (train_mjx
        # --eval-scenarios): graded on the same card, after the family's
        unknown = [w for w in extra_eval if w not in reg]
        if unknown:
            print(f"warning: unknown eval_scenarios ignored: {unknown}", file=sys.stderr)
        names = names + [n for n in ORDER + EXTRA_SCENARIOS
                         if n in extra_eval and n not in names]
        print(f"[eval_scenarios] + {[n for n in names if n in extra_eval]}")
    if cfg.get("world") and not args.scenarios:
        # a run trained in a lab world (#419) is also graded in it, after its card's scenarios
        names = names + [n for n in LAB_SCENARIOS if n not in names]
        print(f"[world={cfg['world'].get('world')}] + {LAB_SCENARIOS}")
    if args.scenarios:
        want = [s.strip() for s in args.scenarios.split(",") if s.strip()]
        names = [n for n in ORDER + EXTRA_SCENARIOS if n in want]
        unknown = [w for w in want if w not in reg]
        if unknown:
            print(f"warning: unknown scenarios ignored: {unknown}", file=sys.stderr)
    robot = is_robot_plant(xml)
    # a --robot-arms run (shoulders/elbows NOT in held_joints) drives the arms:
    # the get-up scenarios apply to it
    arms_policy = robot and plant_has_arms(xml) and not any(
        robot_role in k for k in (cfg.get("held_joints") or {})
        for robot_role in ("shoulder", "elbow"))
    not_applicable = {n: ROBOT_NOT_APPLICABLE[n] for n in names
                      if robot and n in ROBOT_NOT_APPLICABLE
                      and not (arms_policy and n.startswith("recover_"))}
    names = [n for n in names if n not in not_applicable]
    for n, why in not_applicable.items():
        print(f"[n/a on the robot plant] {n}: {why}")
    sil_prof = sil_profile_for(xml, cfg) if args.sil else None

    # one env per distinct (episode length, scenario override) pair
    env_cache = {}

    def get_env(secs, name=""):
        key = (secs, name if name in ENV_EXTRA else "")
        if key not in env_cache:
            env_cache[key] = make_env(cfg, secs, args.nominal, xml,
                                      extra=ENV_EXTRA.get(key[1]),
                                      act_lag_hz=args.act_lag_hz,
                                      act_delay_ticks=args.act_delay_ticks,
                                      servo_chain=args.servo_chain)
        return env_cache[key]

    global CROUCH_H_TARGET
    CROUCH_H_TARGET = getattr(get_env(12.0), "_crouch_h_target", None)
    obs_size = get_env(12.0).observation_space.shape[0]
    act_size = get_env(12.0).action_space.shape[0]
    mass = float(get_env(12.0).model.body_mass.sum())
    N = float(get_env(12.0)._nominal_h)

    # act(obs) -> action.  Either brax's policy, or -- with --sil -- the
    # firmware's own obs assembler + gait clock + MLP + calibration, driven
    # through the C ABI.  Everything downstream (scenarios, seeds, scoring)
    # is identical, which is what makes the two columns comparable.
    sil_info = None
    if args.sil:
        H, sil_lib, sil_info = sil_setup(args.run_name, run_dir,
                                         profile=sil_prof)
        sil_check_spec(H, get_env(12.0), sil_lib)
        act = None

        def act_for(env):
            # one adapter per episode: it owns the library's history ring and
            # gait clock, and resets both in begin_episode()
            return H.SilActAdapter(sil_lib, env, log=False)
    elif args.ref_replay or args.walk_ref_replay:
        def act(obs):
            return np.zeros(act_size, dtype=np.float32)

        def act_for(env):
            return act
    else:
        act = load_policy(run_dir, obs_size, act_size)

        def act_for(env):
            return act

    load = ("no payload (camera in the modelled head)" if robot
            else f"GoPro {PROTOTYPE_PAYLOAD_KG * 1000:.0f} g")
    cond = "nominal (no DR)" if args.nominal else \
        f"hardware-claim ({load}, 4 ms latency, 0.7 deg backlash, DR, IMU obs)"
    if args.act_lag_hz > 0.0:
        cond += (f"; MEASURED servo lag {args.act_lag_hz:g} Hz "
                 "(3-stage act-lag cascade)")
    if args.joint_frictionloss is not None:
        cond += f"; joint frictionloss {args.joint_frictionloss:g} N*m (not the run's own)"
    if args.push_force is not None or args.push_prob is not None:
        cond += (f"; push stress {cfg.get('_referee_push_force', 5.0):g} N "
                 f"@ {cfg.get('_referee_push_prob', 0.01):g}/tick (not the hardware claim)")
    if args.zone_friction:
        cond += "; lab scenarios: sliding friction per floor zone (ranges assumed, not measured)"
    if args.ref_replay:
        cond += f"; REFERENCE REPLAY {os.path.basename(args.ref_replay)} (zero action, hold)"
    if args.walk_ref_replay:
        cond += (f"; WALK REFERENCE REPLAY {os.path.basename(cfg['walk_ref'])} (zero action, "
                 f"residual {cfg['walk_ref_residual']:g}, feedback "
                 f"{'on' if cfg.get('walk_ref_feedback') else 'off'})")
    if args.act_delay_ticks > 0:
        cond += (f"; servo dead time {20 * args.act_delay_ticks} ms "
                 f"({args.act_delay_ticks} ticks)")
    cond += servo_chain_note(args.servo_chain, cfg)
    print(f"CPU precision referee: {args.run_name}  [{stack}]  [{cond}]  "
          f"{args.episodes} seeds/scenario, plant {os.path.basename(xml)}\n")

    scorecard = {}
    all_shared = {k: [] for k in
                  ("wobble_rms", "mean_watts", "foot_slip")}
    loco_shared = {k: [] for k in ("cot", "symmetry", "swing_clear_frac",
                                   "swing_peak_med", "lift_frac")}
    tot_succ = tot_runs = tot_fall = 0
    scen_all_pass = 0
    md_rows = []
    mov_writer, mov_path = None, None
    # reel chapter index: the .mov is takes back to back, so build_report
    # (and anyone slicing a clip out of it) needs to know where each
    # scenario starts. Written next to the movie as reel_index<suffix>.json.
    reel_index, reel_frames = [], 0
    replay_breaks = []          # --ref-replay: where each failed seed left the reference

    for name in names:
        secs, factory, is_loco = reg[name]
        env = get_env(secs, name)
        if _trace_dir["dir"]:
            _trace_dir["scenario"] = name
        _overload["scenario"] = name
        results = [run_one(env, act_for(env), factory, seed=100 * i + 7,
                           record=(args.render and i == 0), N=N, mass=mass)
                   for i in range(args.episodes)]
        succ = sum(r["success"] for r in results)
        falls = sum(r["fell"] for r in results)
        tot_succ += succ
        tot_runs += args.episodes
        tot_fall += falls
        if succ == args.episodes:
            scen_all_pass += 1
        if args.ref_replay:
            # where a replayed reference fails: per failed seed, the reference
            # keyframe at the first tick the pelvis is > 0.1 m off the
            # reference's (the training early-termination distance)
            for i, r in enumerate(results):
                if not r["success"]:
                    tm = r["metrics"].get("time_to_stand", float("nan"))
                    note = (f"{name} seed {100 * i + 7} "
                            f"({'up at %.1f s, ' % tm if tm == tm else 'no stand, '}"
                            f"end height {r['metrics'].get('end_height', float('nan')):.3f} m): "
                            f"{ref_track_break(args.ref_replay, r)}")
                    replay_breaks.append(note)
                    print(f"  [replay] {note}")

        # per-metric mean/worst across seeds. A seed that falls before a
        # metric exists (e.g. speed_mae with zero completed rungs) simply
        # lacks the key -- aggregate over the seeds that have it instead of
        # KeyError-ing the whole card (bit fall-heavy infants, 2026-09-03)
        mkeys = {k for r in results for k in r["metrics"]}
        metrics = {k: _agg([r["metrics"][k] for r in results
                            if k in r["metrics"]]) for k in mkeys}
        shared_keys = ("wobble_rms", "mean_watts", "mean_speed", "foot_slip",
                       "symmetry", "swing_clear_frac", "swing_peak_med", "lift_frac")
        sh = {k: _agg([r["shared"][k] for r in results]) for k in shared_keys}
        cot = _agg([r["shared"]["cot"] for r in results])
        sh["cot"] = cot

        for k in all_shared:
            all_shared[k].extend(r["shared"][k] for r in results)
        if is_loco:
            loco_shared["symmetry"].extend(r["shared"]["symmetry"] for r in results)
            loco_shared["cot"].extend(r["shared"]["cot"] for r in results
                                      if r["shared"]["cot"] is not None)
            for k in ("swing_clear_frac", "swing_peak_med", "lift_frac"):
                loco_shared[k].extend(r["shared"][k] for r in results
                                      if r["shared"][k] is not None)

        scorecard[name] = dict(
            n=args.episodes, successes=int(succ), fall_count=int(falls),
            episode_seconds=secs, locomotion=is_loco,
            metrics=metrics, shared=sh)
        if "overload" in results[0]:
            scorecard[name]["overload"] = overload_summary([r["overload"] for r in results])
        if "thermal" in results[0]:
            scorecard[name]["thermal"] = thermal_summary([r["thermal"] for r in results])

        head = _headline(name, metrics)          # across-seed mean
        wob = sh["wobble_rms"]["mean"]
        wts = sh["mean_watts"]["mean"]
        scf = sh["swing_clear_frac"]["mean"] if is_loco else None
        spm = sh["swing_peak_med"]["mean"] if is_loco else None
        md_rows.append((name, f"{succ}/{args.episodes}", head,
                        f"{wob:.2f}" if wob is not None else "-",
                        f"{wts:.1f}" if wts is not None else "-",
                        (f"{scf*100:.0f}% / {spm*100:.1f}" if scf is not None and spm is not None else "-")))

        if args.render:
            frames = results[0]["frames"]
            if frames:
                # one .mov per referee run, scenarios back to back, in
                # scorecard order (user 2026-08-03: no per-scenario gifs).
                # Captioned with the laptop-reel style (video_annot, user
                # 2026-08-05 and again 2026-08-12): scenario + seed verdict
                # + headline + timecode on every frame, honesty rules and
                # all -- a FAIL take is labeled FAIL, never left implicit.
                r0 = results[0]
                verdict = "PASS" if r0["success"] else "FAIL"
                seed_note = f"seed 1/{args.episodes}"
                head0 = r0.get("headline") or ""
                title = f"{name} · {seed_note}"
                frame_dt = 3 * env.control_dt        # every 3rd control step
                if mov_writer is None:
                    import imageio
                    mov_path = os.path.join(
                        run_dir, f"{args.run_name}{suffix}.mov")
                    mov_writer = imageio.get_writer(
                        mov_path, fps=MOV_FPS, codec="libx264", quality=8,
                        macro_block_size=2)
                for j, f in enumerate(frames):
                    mov_writer.append_data(caption(
                        f, title, verdict, head0, t=j * frame_dt))
                reel_index.append(dict(
                    scenario=name, verdict=verdict, headline=head0,
                    frames=len(frames),
                    start=round(reel_frames / MOV_FPS, 3),
                    end=round((reel_frames + len(frames)) / MOV_FPS, 3)))
                reel_frames += len(frames)

    for name, why in not_applicable.items():
        scorecard[name] = dict(not_applicable=why)
        md_rows.append((name, "n/a", "not applicable", "-", "-", "-"))

    if mov_writer is not None:
        mov_writer.close()
        print(f"  render -> {mov_path}")
        idx_path = os.path.join(run_dir, f"reel_index{suffix}.json")
        with open(idx_path, "w") as f:
            json.dump(dict(movie=os.path.basename(mov_path), fps=MOV_FPS,
                           chapters=reel_index), f, indent=1)
        print(f"  reel index -> {idx_path}")

    # summary shared aggregates
    def _m(vals):
        a = np.array([v for v in vals if v is not None
                      and not (isinstance(v, float) and math.isnan(v))], float)
        return float(a.mean()) if a.size else None

    summary = dict(
        conditions=cond, claim=stack, stack=("sil" if args.sil else "python"),
        episodes=args.episodes, plant=os.path.basename(xml),
        scenarios_run=len(names),
        scenarios_not_applicable=sorted(not_applicable),
        scenarios_all_pass=scen_all_pass,
        seed_pass=f"{tot_succ}/{tot_runs}",
        seed_pass_rate=round(tot_succ / max(tot_runs, 1), 3),
        fall_rate=round(tot_fall / max(tot_runs, 1), 3),
        wobble_rms_mean=_m(all_shared["wobble_rms"]),
        mean_watts=_m(all_shared["mean_watts"]),
        foot_slip_mean=_m(all_shared["foot_slip"]),
        cot_locomotion=_m(loco_shared["cot"]),
        symmetry_locomotion=_m(loco_shared["symmetry"]),
        swing_clear_frac_locomotion=_m(loco_shared["swing_clear_frac"]),
        swing_peak_med_locomotion=_m(loco_shared["swing_peak_med"]),
        lift_frac_locomotion=_m(loco_shared["lift_frac"]),
    )
    if sil_info:
        summary["sil"] = sil_info
    if args.ref_replay:
        summary["replay_breaks"] = replay_breaks
    scorecard["summary"] = summary

    json_path = os.path.join(run_dir, f"scorecard{suffix}.json")
    with open(json_path, "w") as f:
        json.dump(scorecard, f, indent=2)

    # --- human table ---
    lines = []
    lines.append(f"# Precision scorecard - {args.run_name} [{stack}]")
    lines.append(f"_claim: **{stack}**; {cond}; {args.episodes} "
                 f"seeds/scenario; plant {os.path.basename(xml)}_")
    if sil_info:
        lines.append("")
        lines.append(f"_every tick assembled, normalized and inferred by the "
                     f"firmware's own code: `{sil_info['lib']}`, weights "
                     f"`{sil_info['weights']}`, calibration "
                     f"`{sil_info['cal']}`, gait clock "
                     f"{sil_info['gait_hz']:.2f} Hz. See docs/sil-harness.md._")
        g = sil_info.get("getup")
        if g:
            lines.append(f"_The firmware plays `{g['reference']}` with residual {g['residual']:g} rad"
                         + ("" if abs(g["residual"] - g["residual_compiled"]) < 1e-6 else
                            f" (this run's; the profile's image has {g['residual_compiled']:g})") + "._")
    lines.append("")
    lines.append(f"| {'scenario':14s} | pass | {'headline':18s} | wobble | watts | swings >= 3 cm / median peak cm |")
    lines.append(f"|{'-'*16}|------|{'-'*20}|--------|-------|---------------------------------|")
    for nm, pv, hd, wb, wt, sw in md_rows:
        lines.append(f"| {nm:14s} | {pv:4s} | {hd:18s} | {wb:>6s} | {wt:>5s} | {sw:>31s} |")
    lines.append("")
    cot = summary["cot_locomotion"]
    overall = (f"**overall {tot_succ}/{tot_runs} seed-pass** "
               f"({scen_all_pass}/{len(names)} scenarios clean); "
               f"falls {summary['fall_rate']*100:.0f}%; "
               f"wobble {summary['wobble_rms_mean']:.2f} rad/s; "
               f"watts {summary['mean_watts']:.1f} W; "
               f"slip {summary['foot_slip_mean']*100:.1f} cm/s")
    if cot is not None:
        overall += f"; CoT {cot:.1f}"
    sym = summary["symmetry_locomotion"]
    if sym is not None:
        overall += f"; gait asym {sym*100:.0f}%"
    scf, spm = summary["swing_clear_frac_locomotion"], summary["swing_peak_med_locomotion"]
    if scf is not None and spm is not None:
        overall += (f"; swings >= 3 cm {scf*100:.0f}% (median peak {spm*100:.1f} cm, "
                    f"a foot >= 3 cm up {summary['lift_frac_locomotion']*100:.0f}% of the time)")
    lines.append(overall)
    ovl = {nm: sc["overload"] for nm, sc in scorecard.items()
           if isinstance(sc, dict) and "overload" in sc}
    if ovl:
        lines += ["", "## Overload protection, measured (not enforced)", "",
                  "_STS3215 defaults (registers 34-36): load > 80 % of stall for 2 s continuous "
                  "drops the servo to 20 %. Load = PWM duty (|tau / stall + w / w0|), a fraction "
                  "of each servo's episode stall; worst over the seeds, longest stretch first. "
                  "Joints that never pass 60 % are left out._", "",
                  "| scenario | joint | peak % | torque % | > 80 % longest s | > 80 % total s | would trip |",
                  "|---|---|---|---|---|---|---|"]
        for nm, per in ovl.items():
            shown = [(j, r) for j, r in per.items() if r["peak_pct"] >= 60.0]
            for j, r in sorted(shown, key=lambda x: (-x[1]["over80_cont_s"], -x[1]["peak_pct"])):
                lines.append(f"| {nm} | {j} | {r['peak_pct']:.0f} | {r['peak_torque_pct']:.0f} | "
                             f"{r['over80_cont_s']:.2f} | {r['over80_total_s']:.2f} | "
                             f"{r['would_trip']} |")
            if not shown:
                lines.append(f"| {nm} | (every joint < 60 %) | | | | | 0/{scorecard[nm]['n']} |")
    if replay_breaks:
        lines += ["", "## Reference replay: where the failed seeds left the reference", "",
                  "_first tick the pelvis is > 10 cm off the reference's height at the same "
                  "phase, and the reference keyframe there_", ""]
        lines += [f"- {b}" for b in replay_breaks]
    md = "\n".join(lines) + "\n"
    md_path = os.path.join(run_dir, f"scorecard{suffix}.md")
    with open(md_path, "w") as f:
        f.write(md)
    print(md)
    print(f"wrote {os.path.relpath(md_path, ROOT)} and "
          f"{os.path.relpath(json_path, ROOT)}")


if __name__ == "__main__":
    main()
