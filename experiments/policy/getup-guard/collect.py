"""Torso attitude of simulated get-ups, good and deliberately failed: the data the get-up guard's rule
(firmware/components/getup) was chosen on (#454).

The Python student (the referee's plant, the trained phase channel) runs recover_supine_fwd and
recover_prone_fwd under each condition below. Every tick keeps the reference frame, the observed up and gyro,
the pelvis height, the torso quaternion (the guard judges gravity in the body frame, which does not depend
on the heading; the up channel does) and whether the env counts it as standing.

    JAX_PLATFORMS=cpu .venv/bin/python experiments/policy/getup-guard/collect.py --out build/getup-guard \
        [--run robot_getup_x4k_s128r24an3] [--seeds 8] [--conds nominal,push30]

--run: any student under sim/runs trained around a recorded get-up; its config.json names the recording, which each
file keeps for the replay. One --out directory per run.

Also per tick, for the joint-tracking rule: the policy joints' positions as the servos report them (encoder ticks,
the calibration offset in them) and the goals written on the tick before, the pair the firmware's armed loop holds
when it has just read the bus.

One .npz per episode in --out. No guard acts here; analyse.py replays the rule over the files.
"""
import argparse
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path[:0] = [ROOT, os.path.join(ROOT, "sim"), os.path.join(ROOT, "sim", "mjx")]
import paths                             # noqa: E402
import eval_precision as ep              # noqa: E402
from walker_env import cmd_obs_slice     # noqa: E402

RUN = "robot_getup_x4k_s128r24an3"
SCENES = ("recover_supine_fwd", "recover_prone_fwd")

LEGS = tuple(f"{s}_{j}" for s in "LR" for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle", "ankle_roll"))
ARMS = tuple(f"{s}_{j}" for s in "LR" for j in ("shoulder", "elbow"))

# cfg: referee terms; chain: servo chain; dead: {servo: seconds from the start it goes limp};
# release: all torque off at this second; phase: start the reference at the other variant's phase;
# load: kg added to the torso; kp: every servo's stiffness times this; stall: every servo's torque limit times this
CONDS = {
    # get-ups that should work
    "nominal": {},
    "chain_measured": dict(chain="measured"),
    "chain_factory": dict(chain="factory"),
    "push15": dict(cfg=dict(_referee_push_force=15.0, _referee_push_prob=0.02)),
    "mu45": dict(cfg=dict(_referee_contact_mu=0.45)),
    "mu30": dict(cfg=dict(_referee_contact_mu=0.3)),
    "fl05": dict(cfg=dict(joint_frictionloss=0.5)),
    "fl005": dict(cfg=dict(joint_frictionloss=0.05)),
    # some of these fail
    "push30": dict(cfg=dict(_referee_push_force=30.0, _referee_push_prob=0.02)),
    "push45": dict(cfg=dict(_referee_push_force=45.0, _referee_push_prob=0.02)),
    "load1": dict(load=1.0),
    # the up vector as the firmware's fusion reports it to every other policy: its heading removed
    "up_stripped": dict(stripped=True),
    # deliberately failed
    "wrong_phase": dict(phase=True),
    "release_early": dict(release=5.0),
    "release_mid": dict(release=25.0),
    "release_rise": dict(release=40.0),
    "dead_L_shoulder": dict(dead={"L_shoulder": 0.0}),
    "dead_elbows": dict(dead={"L_elbow": 0.0, "R_elbow": 0.0}),
    "dead_R_knee": dict(dead={"R_knee": 0.0}),
    "dead_L_hip_pitch": dict(dead={"L_hip_pitch": 0.0}),
    "knee_dies_rising": dict(dead={"R_knee": 34.0}),
    "ankles_die_standing": dict(dead={"L_ankle": 45.0, "R_ankle": 45.0}),
    # what makes the tracking error larger on the bench than here: supply sag, stiction, soft or weak servos,
    # a wrong calibration, and several of them together
    "sag011": dict(cfg=dict(supply_sag_ohm=0.11)),
    "sag023": dict(cfg=dict(supply_sag_ohm=0.23)),
    "sag044": dict(cfg=dict(supply_sag_ohm=0.44)),
    "fl08": dict(cfg=dict(joint_frictionloss=0.8)),
    "kp60": dict(kp=0.6),
    "kp40": dict(kp=0.4),
    "stall70": dict(stall=0.7),
    "zero2": dict(cfg=dict(zero_offset_deg=2.0)),
    "zero4": dict(cfg=dict(zero_offset_deg=4.0)),
    "bench_like": dict(chain="factory", kp=0.6, cfg=dict(supply_sag_ohm=0.23, joint_frictionloss=0.5,
                                                         zero_offset_deg=2.0)),
    "bench_worse": dict(chain="factory", kp=0.5, cfg=dict(supply_sag_ohm=0.23, joint_frictionloss=0.6,
                                                          zero_offset_deg=4.0)),
    # torque lost, whole or in part, along the get-up
    **{f"release_{t}": dict(release=float(t)) for t in (1, 3, 8, 12, 16, 20, 30, 35)},
    "legs_die_early": dict(dead=dict.fromkeys(LEGS, 5.0)),
    "arms_die_early": dict(dead=dict.fromkeys(ARMS, 5.0)),
    "stall20_early": dict(stall=0.2, stall_at=5.0),       # the servos' overload protection, on all of them
}


def up_stripped(q):
    """imu.cpp upYawStrippedFromQuaternion"""
    w, x, y, z = q
    psi = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    c, s = np.cos(psi), np.sin(psi)
    u = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
    return np.array([c * u[0] + s * u[1], -s * u[0] + c * u[1], u[2]])


def episode(env, pol, factory, seed, cond):
    sl, rows, joints, goals = cmd_obs_slice(env), [], [], []
    n = env._nq_act
    names = list(env._servo_names)
    nom = env._servo
    bid = env.model.site_bodyid[env.model.site("imu").id]
    mass0 = float(env.model.body_mass[bid])

    def act(obs):
        t = env._step_i * env.control_dt
        if env._step_i == 0:
            if cond.get("phase"):
                sup = ep.ref_prone_phase(env.rise_ref_npz)
                env._rise_t0 = sup if env._rise_t0 == 0.0 else 0.0
            if cond.get("load"):
                env.model.body_mass[bid] = mass0 + cond["load"]
        for name, at in cond.get("dead", {}).items():
            if abs(t - at) < 0.5 * env.control_dt:
                env._servo = tuple(np.array(a, dtype=float) * np.ones(len(names)) for a in env._servo)
                for a in env._servo[:3]:
                    a[names.index(name)] = 1e-6
        if (cond.get("kp") or cond.get("stall")) and abs(t - cond.get("stall_at", 0.0)) < 0.5 * env.control_dt:
            kp, kd, stall, w0 = env._servo
            env._servo = (kp * cond.get("kp", 1.0), kd, stall * cond.get("stall", 1.0), w0)
        # the goals of the last tick (the env's shaper, before the tick rounding), None on the first
        joints.append(obs[:n].copy())
        goals.append(obs[:n].copy() if env._shp_y is None else env._shp_y[2][env._pi].copy())
        if cond.get("release") is not None:
            env.set_torque_enabled(t < cond["release"])
        k = min(int(round((env._rise_t0 + t) / env.control_dt)), env._rr["T"] - 1)
        obs = obs.copy()
        ph = min((env._rise_t0 + t) / env.rise_secs, 1.0)
        obs[sl.start + 5] = max(ph, 1.0 if env._recovered else 0.0)
        if cond.get("stripped"):
            obs[2 * n:2 * n + 3] = up_stripped(env.data.qpos[3:7])
        a = pol(obs)
        rows.append(np.concatenate([[k], obs[2 * n:2 * n + 3], obs[2 * n + 6:2 * n + 9],
                                    env.data.qpos[2:7], [float(env._recovered)]]))
        return a

    r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
    env.set_torque_enabled(True)
    env._servo = nom
    env.model.body_mass[bid] = mass0
    return (np.array(rows, dtype=np.float32), np.array(joints, dtype=np.float32),
            np.array(goals, dtype=np.float32), bool(r["success"]))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--run", default=RUN)
    ap.add_argument("--seeds", type=int, default=8)
    ap.add_argument("--conds", default=",".join(CONDS))
    a = ap.parse_args()
    run_dir = os.path.join(ROOT, "sim", "runs", a.run)
    with open(os.path.join(run_dir, "config.json")) as f:
        base = json.load(f)
    xml = paths.resolve_plant(base["xml_path"])
    os.makedirs(a.out, exist_ok=True)
    pol = None
    for name in a.conds.split(","):
        cond = CONDS[name]
        for scene in SCENES:
            secs, factory, _ = ep._registry()[scene]
            env = ep.make_env(dict(base, **cond.get("cfg", {})), secs, False, xml,
                              extra=ep.ENV_EXTRA[scene], servo_chain=cond.get("chain"))
            if pol is None:
                pol = ep.load_policy(run_dir, env.observation_space.shape[0], env.action_space.shape[0])
            ok = 0
            for i in range(a.seeds):
                rows, q, goal, good = episode(env, pol, factory, 100 * i + 7, cond)
                ok += good
                np.savez_compressed(os.path.join(a.out, f"{name}__{scene}__{100 * i + 7}.npz"),
                                    rows=rows, q=q, goal=goal, success=good, names=np.array(env._act_names),
                                    ref=base["rise_ref_npz"], run=a.run)
            print(f"{name:20s} {scene:20s} {ok}/{a.seeds}", flush=True)


if __name__ == "__main__":
    main()
