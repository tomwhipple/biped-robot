"""tools/getup_flight.py on the flight record of a get-up flown by the real control code (#370).

The SIL library has no recorder (firmware/main/flight_rec.cpp needs the board), so this file writes the record the
armed loop would: one TICK per control tick, in the firmware's wire format (tools/flightrec.py, pinned to the C++
encoder), filled from what crossed the library's boundary: the attitude and the positions it was given, the goals it
wrote, the phase its policy saw. After a stop comes the one limp tick the robot records, then nothing. The library's
own angle to the recording is kept beside it, per tick, and the tool must arrive at the same numbers.

Made up, because the SIL has no such thing: registers 60, 62 and 69 (duty, voltage and current), priced on the
plant's torques with one of sim/current_budget.py's two models on a 12.6 V, 0.11 ohm supply; and the tick times.

By hand, a record to look at:
    .venv/bin/python sim/sil/test_getup_flight_sil.py --profile v6arkneel --scene recover_prone_fwd --out /tmp/front.frec
        [--seed 7] [--release 5] [--load 1.0] [--amps bridge|motor|none]
"""
import argparse
import json
import math
import os
import subprocess
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import test_sil_getup as G  # noqa: E402  (puts the repo, sim/, sim/mjx and tools/ on the path)

import flight_reader as R  # noqa: E402
import getup_flight as GF  # noqa: E402

F = R.F
TOL_DEG = 0.01              # the tool's angle against the firmware's, on every judged tick
BOOT, T0_UTC, T0_BOOT = 0x370, 1798800000_000000, 60_000000
WORK_US, WORST_US = 15600, 15900
V0, OHM = 12.6, 0.11


class Record:
    """The packets of one armed run, in the collector's file format."""

    def __init__(self):
        self.packets, self.seq = [], 0

    def head(self, k):
        self.seq += 1
        t = int(k * 20_000)
        return dict(boot_id=BOOT, seq=self.seq, t_utc_us=T0_UTC + t, t_boot_us=T0_BOOT + t)

    def hello(self, k):
        n = F.MAX_JOINTS
        self.packets.append(F.encode_hello(self.head(k), dict(
            fw="sil", enabled=1, cal_ok=1, ctrl_ticks=1000 + max(int(k), 0), ctrl_late=0,
            ctrl_worst_us=WORST_US if k > 0 else 0, fitted=[1] * n, dir=[1] * n, zero=[2048] * n)))

    def event(self, k, code, text, a=0, b=0):
        self.packets.append(F.encode_event(self.head(k), dict(code=code, text=text, a=a, b=b)))

    def write(self, path):
        with open(path, "wb") as f:
            f.write(R.FILE_MAGIC + json.dumps(dict(host="sil", port=0)).encode() + b"\n")
            for p in self.packets:
                f.write(R.REC.pack(len(p), T0_UTC + F.decode_header(p)["t_boot_us"] - T0_BOOT + 3000) + p)


def registers(env, names, model):
    """(duty 0.1 %, current 6.5 mA, voltage 0.1 V) per servo of `names` from the plant's last substep"""
    import current_budget as CB
    import sts_servo_model as SM
    import walker_env as W
    idx = [env._servo_names.index(n) for n in names]
    tau, qd = np.array(env._servo_tau)[idx], np.array(env.data.qvel[env._sqvel])[idx]
    typ = [W.SERVO_TYPES[CB.servo_type(n)] for n in names]

    def amps(v):
        return CB.servo_amps(names, tau, qd, W._STS_NOLOAD_12V * np.array([t[1] for t in typ]) * v / 12, v, model)[0]
    v = V0 - OHM * amps(V0).sum()
    stall, w0 = (c * np.array([t[i] for t in typ]) * v / 12 for i, c in enumerate((SM.STALL_NM_12V, W._STS_NOLOAD_12V)))
    duty = np.clip(tau / stall + qd / w0, -1, 1)
    return np.rint(-1000 * duty), np.rint((amps(v) - SM.I_IDLE) / GF.REG69_A), np.full(len(names), round(10 * v))


def fly(opened, scene, seed, out, release=None, load=0.0, amps="bridge"):
    """One get-up with the robot's takeover ramp, its record to `out`. {stood, state, limp (tick), off (the firmware's
    angle per tick)}"""
    H, lib, ep, cfg, _ = opened
    factory, env = G.make_env(ep, cfg, scene)
    ep.sil_check_spec(H, env, lib)
    lib.set_ramp(True)
    seen = {}

    def attitude(quat):
        seen["quat"] = [float(v) for v in quat]
        lib.set_attitude(quat)

    def tick_raw(s):
        seen["in"], seen["out"] = s, lib.tick_raw(s)
        return seen["out"]
    ad = H.SilActAdapter(G._With(lib, set_attitude=attitude, tick_raw=tick_raw), env, log=False, heading=2.0)
    rec, off, end = Record(), [], dict(limp=None, state="idle")
    names = [n for n in F.BUS_JOINT_NAMES if n in env._servo_names]
    policy = set(H.SPEC.joint_names)
    bid = env.model.site_bodyid[env.model.site("imu").id]
    mass = float(env.model.body_mass[bid])
    phase_at = H.SPEC.off["cmd"] + GF.PHASE_CMD

    def act(obs):
        k = env._step_i
        if k == 0:
            env.model.body_mass[bid] = mass + load
            rec.hello(-10)
        regs = registers(env, names, amps if amps != "none" else "bridge")
        a = ad(obs)
        if release is not None and k * env.control_dt >= release:
            env.set_torque_enabled(False)
        state, deg, _, _ = lib.getup_state()
        if end["limp"] is not None:
            return a
        limp = state in H.GETUP_LIMP
        driven, s, o = not limp, seen["in"], seen["out"]
        joints = []
        for i, n in enumerate(names):
            b = F.BUS_JOINT_NAMES.index(n)
            raw = int(s.pos_ticks[b])
            fl = F.JF_FB_OK | (F.JF_DRIVEN if n in policy else 0)
            fl |= (F.JF_GOAL_VALID | F.JF_WRITTEN) if driven else 0
            joints.append(dict(bus=b, flags=fl, pos=-(raw & 0x7FFF) if raw & 0x8000 else raw,
                               goal=int(o.goal_ticks[b]) if driven else 0, speed=int(round(
                                   float(env.data.qvel[env._sqvel][env._servo_names.index(n)]) / H.RAD_PER_STEP)),
                               load=int(regs[0][i]), current=0 if amps == "none" else int(regs[1][i]),
                               voltage_dv=0 if amps == "none" else int(regs[2][i])))
        cmd = [0.0] * F.NUM_CMD
        if driven:
            cmd[GF.PHASE_CMD] = float(o.obs[phase_at])
        rec.packets.append(F.encode_tick(rec.head(k), dict(
            source=F.SRC_CTRL, tick=5000 + k, work_us=WORK_US, fb_off_us=2500, fb_read_us=4800,
            flags=F.TF_IMU_VALID | F.TF_FB_READ | (F.TF_TORQUE | F.TF_WROTE if driven else F.TF_FALLEN),
            link_state=GF.LINK_FALLEN if limp else 0, quat=seen["quat"], joints=joints, ctrl=dict(cmd=cmd))))
        off.append(deg)
        # cli.cpp getupTick's line, on the next pass of the housekeeping loop
        if state != end["state"] and state in ("stood", *GF.RULES):
            name = "standing" if state == "stood" else GF.RULES[state]
            rec.event(k + 0.4, F.EV_FALL, f"GET-UP: {name} ({deg:.0f} deg from the reference)", a=1)
        if k % 50 == 49:
            rec.hello(k + 0.5)
        end["state"] = state
        if limp:
            end["limp"] = k
        end["last"] = k
        return a
    r = ep.run_one(env, act, factory, seed, False, float(env._nominal_h), 1.0)
    env.model.body_mass[bid] = mass
    rec.event(end["last"] + 2, F.EV_MODE, "bench", a=2, b=3 if end["limp"] is not None else GF.ACCEPTED)
    rec.hello(end["last"] + 40)
    rec.write(out)
    return dict(stood=bool(r["success"]), state=end["state"], limp=end["limp"], off=off)


# -- the tests ------------------------------------------------------------------------------------------------------
def record(tmp_path, profile, scene, *args):
    """(the tool's report, its replay, what the firmware said) of one get-up, flown in a process of its own"""
    if not os.path.exists(G.policy_profile.files(profile)["spec_h"]):
        pytest.skip(f"build/policy/{profile} absent: `make policy`")
    out = str(tmp_path / "g.frec")
    p = subprocess.run([sys.executable, os.path.abspath(__file__), "--profile", profile, "--scene", scene, "--out", out,
                        *args], capture_output=True, text=True, timeout=900, env=dict(os.environ, JAX_PLATFORMS="cpu"))
    assert p.returncode == 0, p.stdout[-2000:] + p.stderr[-4000:]
    with open(out + ".truth.json") as f:
        truth = json.load(f)
    s = R.load(out)
    limits = GF.guard_limits()
    runs = GF.find_getups(s, GF.references())
    assert len(runs) == 1 and runs[0]["ref"].profile == profile
    rep, rp = GF.analyse(s, runs[0], limits)
    return out, rep, rp, truth


def same_angles(rp, truth):
    """every judged tick's angle against the firmware's own"""
    off, fw = rp["off"], np.array(truth["off"])[:len(rp["off"])]
    judged = np.isfinite(off)
    assert judged.sum() > 100
    assert np.abs(off[judged] - fw[judged]).max() < TOL_DEG
    return float(fw[judged].max())


@pytest.mark.parametrize("profile,amps,place", [("v6arkneel", "bridge", 0.0), ("v6ar", "motor", 1.0)])
def test_a_clean_getup_from_the_front(tmp_path, profile, amps, place):
    """Either motion, and registers priced with either model: the tool finds which."""
    out, rep, rp, truth = record(tmp_path, profile, "recover_prone_fwd", "--amps", amps)
    assert truth["stood"] and truth["state"] == "stood"
    assert rep["torso"]["max_deg"] == pytest.approx(same_angles(rp, truth), abs=TOL_DEG)
    assert rep["start"] == "front" and rep["disagree"] == [] and not rep["starts_late"]
    assert rp["stood"] == rp["phase_stood"] and rep["end"]["how"] == "bench"
    assert rep["torso"]["over_s"] == 0 and rep["joints"]["over_s"] == 0 and rep["joints"]["level_deg"] < 13
    assert rep["time"]["late"] == 0 and rep["time"]["worst_us"] == WORST_US
    c = rep["power"]["current"]
    assert c["simulated"]["mean"] == pytest.approx(place, abs=0.35)
    assert c["same_ticks"]["place"] == pytest.approx(place, abs=0.1)
    assert rep["power"]["voltage"]["margin"] > 0.5
    assert rep["not_clean"] == [] and GF.main([out]) == 0


def test_stopped_by_attitude(tmp_path):
    """The known weak spot: 1 kg more on the torso, from the back. It stops in the roll."""
    out, rep, rp, truth = record(tmp_path, "v6arkneel", "recover_supine_fwd", "--load", "1", "--seed", "7")
    assert truth["state"] == "off_reference"
    same_angles(rp, truth)
    assert rp["rule"] == "off_reference" and rp["trip"] == truth["limp"] and rep["disagree"] == []
    assert rep["torso"]["over_s"] == 1.0 and rep["torso"]["margin_s"] == 0.0 and rep["torso"]["level_deg"] > 45
    assert rep["stood_s"] is None and rep["end"]["label"].startswith("roll")
    assert rep["power"]["current"]["simulated"] is None
    assert GF.main([out]) == 1


def test_stopped_by_the_joint_rule_without_registers(tmp_path, capsys):
    """Every servo loses its torque 5 s in, face down. And registers that read 0 are missing, not 0 A and 0 V."""
    out, rep, rp, truth = record(tmp_path, "v6arkneel", "recover_prone_fwd", "--release", "5", "--amps", "none")
    assert truth["state"] == "not_following"
    same_angles(rp, truth)
    assert rp["rule"] == "not_following" and rp["trip"] == truth["limp"] and rep["disagree"] == []
    assert rep["joints"]["over_s"] == 1.0 and rep["joints"]["margin_s"] == 0.0 and rep["joints"]["level_deg"] > 30
    assert rep["power"]["current"] is None and rep["power"]["voltage"] is None
    assert GF.main([out]) == 1
    text = capsys.readouterr().out
    assert "CURRENT  missing" in text and "VOLTAGE  missing" in text and "joints not following" in text


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--profile", default="v6arkneel", choices=G.PROFILES)
    ap.add_argument("--scene", default="recover_prone_fwd", choices=G.SCENES)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--release", type=float, default=None, help="all servos lose their torque at this second")
    ap.add_argument("--load", type=float, default=0.0, help="kg added to the torso")
    ap.add_argument("--amps", default="bridge", choices=("bridge", "motor", "none"), help="the model behind the registers")
    ap.add_argument("--out", required=True, help="the .frec; the firmware's own figures go beside it (.truth.json)")
    a = ap.parse_args()
    os.environ["BIMO_POLICY"] = os.environ["SIL_PROFILE"] = a.profile      # before the harness is imported
    r = fly(G.open_all(), a.scene, a.seed, a.out, a.release, a.load, a.amps)
    with open(a.out + ".truth.json", "w") as f:
        json.dump(r, f)
    print({k: v for k, v in r.items() if k != "off"}, f"largest angle {max(r['off']):.2f}",
          f"ticks {len(r['off'])}", "finite" if all(map(math.isfinite, r["off"])) else "NOT FINITE")


if __name__ == "__main__":
    main()
