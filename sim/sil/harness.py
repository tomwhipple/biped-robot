"""Software-in-the-loop harness: walker_env <-> libctrl_sil.

See docs/sil-harness.md.  One 20 ms tick:

    walker_env obs frame
      -> SERVO-SIDE VIEW (calibrated uint16 ticks, signed steps/s, IMU floats)
      -> struct SilSensors -> sil_tick() -- the REAL firmware code --
      -> struct SilTargets (goal ticks, bus order)
      -> stepsToAngle -> anglesToAction -> env.step(action)

Nothing here knows anything about the policy: the network, the obs assembler,
the gait clock, the history ring and the calibration maths all live inside the
shared library, which is the firmware's own source compiled for the host.

The module is import-safe without the library (Agent A builds it in parallel):
`find_lib()` returns None and every lib-dependent entry point raises
`LibMissing`, which the pytest suite turns into a skip.

ABI conventions that docs/sil-harness.md left ambiguous are AUTO-PROBED at
`SilLib.open()` rather than guessed -- see `SilLib.probe()`.  The probe uses
`SilTargets.obs`, which the ABI already exposes "for diagnostics/golden", so
it costs one throwaway tick and removes the whole class of "the two agents
disagreed about array order" failures.
"""
from __future__ import annotations

import ctypes
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
ROOT = os.path.dirname(SIM)
FIRMWARE = os.path.join(ROOT, "firmware")

# The policy profile this harness drives (tools/policy_profile.py): the
# DEPLOYED policy's spec by default, or $BIMO_POLICY's (build/policy/
# <name>/, `make policy`; a second plant -- eval_precision --sil sets it from the run's
# plant). Read once at import: the ctypes structs below are sized from it, so
# a process drives one profile's library.
if os.path.join(ROOT, "tools") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "tools"))
import policy_profile                                       # noqa: E402

POLICY_PROFILE = policy_profile.from_env()
SPEC_H = policy_profile.files(POLICY_PROFILE)["spec_h"]
if not os.path.exists(SPEC_H):
    # generated, not committed: never fall back to a default layout
    raise ImportError(f"{SPEC_H} is missing: the policy headers are generated "
                      "from firmware/deployed/ -- run `make policy` at the "
                      "repo root")
BUS_MAP_H = os.path.join(FIRMWARE, "components", "obs", "include", "obs",
                         "bus_map.h")

WEIGHTS_DIR = os.path.join(HERE, "weights")
GOLDEN_DIR = policy_profile.files(POLICY_PROFILE)["golden_dir"]
# calibration files carry one row per POLICY joint, so a profile keeps its own
CAL_DIR = os.path.join(HERE, "cal", *([POLICY_PROFILE] if POLICY_PROFILE
                                      else []))
RUNS_DIR = os.path.join(SIM, "runs")


def _parse_run_name(path=SPEC_H):
    """obs::kRunName: the run the compiled-in headers were generated from."""
    try:
        txt = open(path).read()
    except OSError:
        return None
    m = re.search(r'kRunName\s*=\s*"([^"]+)"', txt)
    return m.group(1) if m else None


# The suite's run is the DEPLOYED run -- the one obs_spec.h and weights.h were
# generated from -- read out of the header rather than written down a second
# time. A hand-kept default drifted once (issue #89); reading it here means a
# `make deploy RUN=...` re-points the suite in the same step.
DEPLOYED_RUN = _parse_run_name()
DEFAULT_RUN = DEPLOYED_RUN or "unknown-run"


def run_dir(run=DEFAULT_RUN):
    return os.path.join(RUNS_DIR, run)


def missing_run_artifacts(run=DEFAULT_RUN, need=("config.json",)):
    """The gitignored run files this machine lacks, as a skip reason, or None.

    sim/runs/ is a local-artifact directory (AGENTS.md): a clean clone has
    none of it, so a test that needs the run's plant config, params or
    exported blob must SKIP and say what to fetch, never fail."""
    gone = [f for f in need if not os.path.exists(os.path.join(run_dir(run), f))]
    if not gone:
        return None
    return (f"run artifacts absent on this machine: sim/runs/{run}/"
            f"{{{','.join(gone)}}} (sim/runs/ is gitignored). Copy the run "
            f"directory here, then `tools/export_policy_weights.py --run {run} "
            f"--no-golden` for the .silw, to run these tests")

# Servo units.  4096 ticks / revolution (scsbus::kStepsPerRev), encoder full
# scale 0..4095, "middle" 2048.
STEPS_PER_REV = 4096
RAD_PER_STEP = 2.0 * math.pi / STEPS_PER_REV
MAX_STEPS = 4095
CENTER_STEPS = 2048

class LibMissing(RuntimeError):
    """libctrl_sil is not built yet."""


class ProbeFailed(RuntimeError):
    """The library is there but its ABI does not behave as documented."""


# =====================================================================
#  obs_spec.h  (single source of truth for widths / offsets / bus ids)
# =====================================================================
@dataclass
class ObsSpec:
    num_joints: int = 10
    act_dim: int = 10
    num_cmd: int = 7
    hist_len: int = 3
    frame_dim: int = 49
    obs_dim: int = 147
    control_dt: float = 0.02
    servo_id: tuple = (9, 1, 2, 3, 4, 10, 5, 6, 7, 8)
    joint_names: tuple = ()
    off: dict = field(default_factory=dict)
    plant_xml: str = ""
    gait_freq_hz: float = 1.5

    def __post_init__(self):
        if not self.off:
            nj = self.num_joints
            self.off = dict(q=0, dq=nj, up=2 * nj, linvel=2 * nj + 3,
                            gyro=2 * nj + 6, prev_action=2 * nj + 9,
                            height=3 * nj + 9, phase=3 * nj + 10,
                            cmd=3 * nj + 12)

    def slice(self, name, width):
        o = self.off[name]
        return slice(o, o + width)


def _parse_obs_spec(path=SPEC_H) -> ObsSpec:
    try:
        txt = open(path).read()
    except OSError:
        return ObsSpec()
    ints, floats = {}, {}
    for line in txt.splitlines():
        m = re.match(r"inline constexpr int (k\w+)\s*=\s*(-?\d+);", line.strip())
        if m:
            ints[m.group(1)] = int(m.group(2))
        m = re.match(r"inline constexpr float (k\w+)\s*=\s*([-\d.eEf+]+);",
                     line.strip())
        if m:
            floats[m.group(1)] = float(m.group(2).rstrip("f"))
    ids = ()
    m = re.search(r"kServoId\[kNumJoints\]\s*=\s*\{([^}]*)\}", txt)
    if m:
        ids = tuple(int(x) for x in m.group(1).split(",") if x.strip())
    names = ()
    m = re.search(r"kJointNames\[kNumJoints\]\s*=\s*\{([^}]*)\}", txt)
    if m:
        names = tuple(x.strip().strip('"') for x in m.group(1).split(",")
                      if x.strip())
    m = re.search(r'kPlantXml\s*=\s*"([^"]+)"', txt)
    plant = m.group(1) if m else ""
    spec = ObsSpec(
        num_joints=ints.get("kNumJoints", 10),
        act_dim=ints.get("kActDim", 10),
        num_cmd=ints.get("kNumCmd", 7),
        hist_len=ints.get("kHistLen", 3),
        frame_dim=ints.get("kFrameDim", 49),
        obs_dim=ints.get("kObsDim", 147),
        control_dt=floats.get("kControlDt", 0.02),
        gait_freq_hz=floats.get("kGaitFreqHz", 1.5),
        servo_id=ids or (9, 1, 2, 3, 4, 10, 5, 6, 7, 8),
        joint_names=names,
        plant_xml=plant,
        off=dict(q=ints["kOffQ"], dq=ints["kOffDq"], up=ints["kOffUp"],
                 linvel=ints["kOffLinVel"], gyro=ints["kOffGyro"],
                 prev_action=ints["kOffPrevAction"],
                 height=ints["kOffHeight"], phase=ints["kOffPhase"],
                 cmd=ints["kOffCmd"]) if "kOffQ" in ints else {},
    )
    return spec


SPEC = _parse_obs_spec()

# The compiled policy's gait-clock frequency (obs::kGaitFreqHz, ctrl_task.cpp).
DEFAULT_GAIT_HZ = SPEC.gait_freq_hz



def _parse_bus_map(path=BUS_MAP_H):
    """obs/bus_map.h: every servo on the robot's bus, bus order. The SIL
    arrays (SilSensors.pos_ticks, SilTargets.goal_ticks ...) are this wide."""
    txt = open(path).read()
    n = int(re.search(r"kNumBusJoints\s*=\s*(\d+);", txt).group(1))
    m = re.search(r"kBusJointNames\[kNumBusJoints\]\s*=\s*\{(.*?)\};", txt,
                  re.S)
    names = tuple(re.findall(r'"([^"]+)"', m.group(1)))
    m = re.search(r"kBusServoId\[kNumBusJoints\]\s*=\s*\{([^}]*)\}", txt)
    ids = tuple(int(x) for x in m.group(1).replace("\n", " ").split(",")
                if x.strip())
    assert len(names) == len(ids) == n, (len(names), len(ids), n)
    return n, names, ids


NUM_BUS, BUS_NAMES, BUS_IDS = _parse_bus_map()

# Joint limits, read from the same generated header, so the harness's inverse
# action map is the firmware's forward map run backwards -- not a second copy
# of walker_env's numbers.
def _parse_limits(path=SPEC_H):
    try:
        txt = open(path).read()
    except OSError:
        return None, None, None
    def arr(name):
        m = re.search(name + r"\[kNumJoints\]\s*=\s*\{([^}]*)\}", txt)
        if not m:
            return None
        return np.array([float(x.strip().rstrip("f"))
                         for x in m.group(1).split(",") if x.strip()])
    return arr("kJointLo"), arr("kJointHi"), arr("kJointDefault")


JOINT_LO, JOINT_HI, JOINT_DEFAULT = _parse_limits()


if JOINT_LO is None or JOINT_HI is None or JOINT_DEFAULT is None:
    raise ImportError(f"could not read joint limits from {SPEC_H}")


# =====================================================================
#  the exported weight blob (tools/export_policy_weights.py)
# =====================================================================
def read_silw(path=None, run=DEFAULT_RUN):
    """Parse a .silw blob back into {mean, std, layers, layer_sizes, ...}.

    Reference reader for the format the firmware must implement; also what
    the pytest suite uses to check the export against the brax goldens
    without needing jax."""
    import struct
    path = path or default_weights(run)
    with open(path, "rb") as f:
        blob = f.read()
    if blob[:4] != b"SILW":
        raise ValueError(f"{path}: not a SILW blob (use the sidecar's "
                         "layer_sizes for a --raw export)")
    (version, header_bytes, obs_dim, act_dim, n_layers,
     n_sizes) = struct.unpack_from("<6I", blob, 4)
    act = blob[28:28 + 16].split(b"\0")[0].decode()
    sizes = list(struct.unpack_from("<%dI" % n_sizes, blob, 28 + 16))
    if header_bytes != 28 + 16 + 4 * n_sizes:
        raise ValueError(f"{path}: header_bytes {header_bytes} inconsistent")
    f32 = np.frombuffer(blob, dtype="<f4", offset=header_bytes)
    at = 0

    def take(n):
        nonlocal at
        v = f32[at:at + n]
        at += n
        return np.asarray(v, dtype=np.float32)

    mean, std = take(obs_dim), take(obs_dim)
    layers = []
    for i in range(n_layers):
        w = take(sizes[i] * sizes[i + 1]).reshape(sizes[i], sizes[i + 1])
        layers.append((w, take(sizes[i + 1])))
    if at != f32.size:
        raise ValueError(f"{path}: {f32.size - at} trailing floats")
    return dict(version=version, activation=act, obs_dim=obs_dim,
                act_dim=act_dim, layer_sizes=sizes, mean=mean, std=std,
                layers=layers, header_bytes=header_bytes, path=path)


def silw_forward(w, obs):
    """float32 forward pass: normalize -> swish MLP -> tanh(logits[:act])."""
    x = ((np.asarray(obs, dtype=np.float32) - w["mean"])
         / w["std"]).astype(np.float32)
    n = len(w["layers"])
    for i, (kern, bias) in enumerate(w["layers"]):
        x = (x @ kern + bias).astype(np.float32)
        if i + 1 < n:
            x = (x / (1.0 + np.exp(-x, dtype=np.float32))).astype(np.float32)
    return np.tanh(x[:w["act_dim"]]).astype(np.float32)


def load_golden(name, golden_dir=GOLDEN_DIR):
    with open(os.path.join(golden_dir, name)) as f:
        return json.load(f)


# =====================================================================
#  calibration
# =====================================================================
def nominal_zero_steps(n, lo=None, hi=None):
    """The nominal zero of each of n policy joints: 2048, unless the joint's
    policy range [lo, hi] does not fit the encoder's 1..4094 around it -- the
    shoulders span 290 deg -- when the range is centred. Float32 and C's
    rounding, as test_sil.cpp's nominalZero computes it."""
    lo = JOINT_LO if lo is None else lo
    hi = JOINT_HI if hi is None else hi
    zero = np.full(n, CENTER_STEPS, dtype=np.int64)
    if lo is None or hi is None or len(lo) != n:
        return zero
    q = np.float32(2.0 * math.pi) / np.float32(STEPS_PER_REV)
    lo_t = np.rint(np.asarray(lo, np.float32) / q).astype(np.int64)
    hi_t = np.rint(np.asarray(hi, np.float32) / q).astype(np.int64)
    wide = (CENTER_STEPS + lo_t < 1) | (CENTER_STEPS + hi_t > MAX_STEPS - 1)
    mid = np.trunc((lo_t + hi_t) / 2).astype(np.int64)   # C's int division
    zero[wide] = CENTER_STEPS - mid[wide]
    return zero


@dataclass
class Calibration:
    """Per-joint {bus_id, zero_steps, dir}, indexed by JOINT index."""
    zero_steps: np.ndarray
    dir: np.ndarray
    bus_id: np.ndarray

    @staticmethod
    def nominal(spec: ObsSpec = SPEC) -> "Calibration":
        """What a freshly 'Set Middle Position'-ed, correctly oriented robot
        gives you -- obs::Calibration's C++ default (2048), except for a joint
        whose policy range does not fit the encoder around 2048 (the
        shoulders' -20 ... +270 deg): its range is centred instead
        (nominal_zero_steps; test_sil.cpp nominalZero)."""
        n = spec.num_joints
        return Calibration(zero_steps=nominal_zero_steps(n),
                           dir=np.ones(n, dtype=np.int64),
                           bus_id=np.asarray(spec.servo_id, dtype=np.int64))

    @staticmethod
    def perturbed(seed=0, spec: ObsSpec = SPEC, flip_dirs=False
                  ) -> "Calibration":
        """Random zeros (docs/sil-harness.md), optionally flipped directions.
        Zeros stay far enough from the rails that the full joint range is
        still reachable inside 0..4095."""
        rng = np.random.default_rng(seed)
        n = spec.num_joints
        zero = nominal_zero_steps(n) + rng.integers(-350, 350, size=n)
        d = np.ones(n, dtype=np.int64)
        if flip_dirs:
            d[rng.random(n) < 0.4] = -1
        return Calibration(zero_steps=zero.astype(np.int64), dir=d,
                           bus_id=np.asarray(spec.servo_id, dtype=np.int64))

    def to_dict(self, spec: ObsSpec = SPEC):
        joints = []
        for i in range(len(self.zero_steps)):
            joints.append(dict(
                index=i,
                name=(spec.joint_names[i] if i < len(spec.joint_names)
                      else f"joint_{i}"),
                bus_id=int(self.bus_id[i]),
                zero_steps=int(self.zero_steps[i]),
                dir=int(self.dir[i])))
        # flat mirrors so a reader without a full JSON object model still
        # gets the arrays in joint order
        return dict(num_joints=len(joints), joints=joints,
                    bus_id=[int(v) for v in self.bus_id],
                    zero_steps=[int(v) for v in self.zero_steps],
                    dir=[int(v) for v in self.dir])

    def write(self, path, spec: ObsSpec = SPEC):
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w") as f:
            json.dump(self.to_dict(spec), f, indent=1)
        return path

    @staticmethod
    def read(path) -> "Calibration":
        with open(path) as f:
            d = json.load(f)
        return Calibration(zero_steps=np.asarray(d["zero_steps"], np.int64),
                           dir=np.asarray(d["dir"], np.int64),
                           bus_id=np.asarray(d["bus_id"], np.int64))


def write_cal_files(out_dir=CAL_DIR, spec: ObsSpec = SPEC):
    """Generate the nominal + perturbed calibration files sil_init() takes."""
    os.makedirs(out_dir, exist_ok=True)
    a = Calibration.nominal(spec).write(os.path.join(out_dir,
                                                     "cal_nominal.json"), spec)
    b = Calibration.perturbed(1, spec).write(
        os.path.join(out_dir, "cal_perturbed.json"), spec)
    return a, b


# =====================================================================
#  boundary conversion  (the sim-to-real translation layer under test)
# =====================================================================
def angle_to_steps(rad, cal: Calibration, clamp_joint_range=True):
    """obs::angleToSteps, vectorised.  Round-half-to-even matches lrintf()."""
    rad = np.asarray(rad, dtype=np.float64)
    if clamp_joint_range and JOINT_LO is not None:
        rad = np.clip(rad, JOINT_LO, JOINT_HI)
    ticks = np.rint(rad / RAD_PER_STEP * cal.dir).astype(np.int64)
    return np.clip(cal.zero_steps + ticks, 0, MAX_STEPS)


def steps_to_angle(steps, cal: Calibration):
    """obs::stepsToAngle, vectorised."""
    d = np.asarray(steps, dtype=np.int64) - cal.zero_steps
    return (d * RAD_PER_STEP * cal.dir).astype(np.float64)


def rad_s_to_steps_s(rad_s, cal: Calibration):
    """Inverse of obs::stepsPerSecToRadPerSec, clipped to the int16 field."""
    v = np.rint(np.asarray(rad_s, dtype=np.float64) / RAD_PER_STEP * cal.dir)
    return np.clip(v, -32768, 32767).astype(np.int64)


def steps_s_to_rad_s(steps_s, cal: Calibration):
    return (np.asarray(steps_s, dtype=np.float64) * RAD_PER_STEP
            * cal.dir).astype(np.float64)


def action_to_angles(action):
    """walker_env._action_to_ctrl for action_map='full' == obs::actionToAngles."""
    a = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
    span = np.where(a >= 0.0, JOINT_HI - JOINT_DEFAULT,
                    JOINT_DEFAULT - JOINT_LO)
    return JOINT_DEFAULT + span * a


def angles_to_action(angle_rad):
    """obs::anglesToAction -- the inverse map the harness needs so that
    env.step(action) reproduces the target the firmware actually commanded."""
    d = np.asarray(angle_rad, dtype=np.float64) - JOINT_DEFAULT
    span = np.where(d >= 0.0, JOINT_HI - JOINT_DEFAULT,
                    JOINT_DEFAULT - JOINT_LO)
    with np.errstate(divide="ignore", invalid="ignore"):
        a = np.where(span > 1e-9, d / np.where(span > 1e-9, span, 1.0), 0.0)
    return np.clip(a, -1.0, 1.0)


# --- bus-id permutation ----------------------------------------------
def joint_to_slot_perm(spec: ObsSpec = SPEC):
    """P[i] = index of joint i inside a BUS-INDEX-ordered array (the order of
    bus_map.h's kBusServoId; the "ascending_id" order name predates the v6
    servo IDs, which are no longer 1..17 in bus order)."""
    return np.asarray([BUS_IDS.index(int(s)) for s in spec.servo_id],
                      dtype=np.int64)


def to_bus(values, order, spec: ObsSpec = SPEC, fill=0):
    """Policy-joint-indexed -> the NUM_BUS-wide wire array the library
    expects. Slots no policy joint maps to get `fill`."""
    v = np.asarray(values)
    out = np.full(NUM_BUS, fill, dtype=v.dtype)
    if order == "joint":
        out[:len(v)] = v
    else:
        out[joint_to_slot_perm(spec)] = v
    return out


def from_bus(values, order, spec: ObsSpec = SPEC):
    """The library's NUM_BUS-wide wire array -> policy-joint-indexed."""
    v = np.asarray(values)
    if order == "joint":
        return v[:spec.num_joints]
    return v[joint_to_slot_perm(spec)]


# =====================================================================
#  the C ABI
# =====================================================================
NJ = SPEC.num_joints
NB = NUM_BUS             # the SIL arrays are bus-wide (sil_abi 3)
NCMD = SPEC.num_cmd
NOBS = SPEC.obs_dim
NACT = SPEC.act_dim


class SilSensors(ctypes.Structure):
    """docs/sil-harness.md: what the bus + IMU actually deliver."""
    _fields_ = [
        ("pos_ticks", ctypes.c_uint16 * NB),
        ("vel_ticks", ctypes.c_int16 * NB),
        ("up", ctypes.c_float * 3),
        ("gyro", ctypes.c_float * 3),
        ("cmd", ctypes.c_float * NCMD),
    ]


class SilTargets(ctypes.Structure):
    _fields_ = [
        ("goal_ticks", ctypes.c_uint16 * NB),
        ("action", ctypes.c_float * NACT),
        ("obs", ctypes.c_float * NOBS),
        # sil_abi 2: the per-servo goal speed (reg 46, steps/s) the SYNC WRITE
        # carries with the C2-shaped targets; 0 when shaping is off.
        ("goal_speed", ctypes.c_uint16 * NB),
    ]


LIB_NAMES = ("libctrl_sil.dylib", "libctrl_sil.so", "ctrl_sil.dylib",
             "ctrl_sil.so")
# a profile's library is built into build/policy-<name>/ (firmware/host/
# Makefile POLICY=<name>); the deployed one into build/
LIB_DIRS = ((os.path.join(FIRMWARE, "host", "build",
                          "policy-" + POLICY_PROFILE),)
            if POLICY_PROFILE else
            (os.path.join(FIRMWARE, "host", "build"),
             os.path.join(FIRMWARE, "host")))


def find_lib():
    """Path to libctrl_sil, or None.  $SIL_LIB overrides the search."""
    env = os.environ.get("SIL_LIB")
    if env:
        return env if os.path.exists(env) else None
    for d in LIB_DIRS:
        for n in LIB_NAMES:
            p = os.path.join(d, n)
            if os.path.exists(p):
                return p
    return None


def default_weights(run=DEFAULT_RUN):
    return os.path.join(WEIGHTS_DIR, f"{run}.silw")


# sil.h SilGetup, in order; the ones after "stood" are limp
GETUP_STATES = ("idle", "running", "stood", "refused", "off_reference", "not_up", "fell", "flail",
                "not_following", "imu_lost")
GETUP_LIMP = GETUP_STATES[3:]
# sil.h SilWalkref, in order
WALK_STATES = ("running", "fell", "flail", "imu_lost")


class SilLib:
    """ctypes binding + the ABI probe."""

    def __init__(self, path, weights, cal_path, gait_hz=DEFAULT_GAIT_HZ,
                 cal: Calibration | None = None, spec: ObsSpec = SPEC,
                 probe=True):
        self.spec = spec
        self.path = path
        self.cal = cal if cal is not None else Calibration.read(cal_path)
        self.lib = ctypes.CDLL(path)
        self.lib.sil_init.argtypes = [ctypes.c_char_p, ctypes.c_char_p,
                                      ctypes.c_float]
        self.lib.sil_init.restype = ctypes.c_int
        self.lib.sil_reset.argtypes = []
        self.lib.sil_reset.restype = None
        self.lib.sil_tick.argtypes = [ctypes.POINTER(SilSensors),
                                      ctypes.POINTER(SilTargets)]
        self.lib.sil_tick.restype = ctypes.c_int
        self.lib.sil_spec.argtypes = []
        self.lib.sil_spec.restype = ctypes.c_char_p
        self.check_widths()
        # sil_abi 2 (optional on older libraries): the C2 command shaper.
        try:
            self.lib.sil_set_shaper.argtypes = [ctypes.c_float]
            self.lib.sil_set_shaper.restype = None
            self.has_shaper = True
        except AttributeError:
            self.has_shaper = False
        # sil_abi 4 (optional on older libraries): the motion limiter.
        try:
            self.lib.sil_set_limiter.argtypes = [ctypes.c_float] * 3
            self.lib.sil_set_limiter.restype = None
            self.has_limiter = True
        except AttributeError:
            self.has_limiter = False
        # A build whose policy corrects a recorded get-up (sil_spec "getup"; components/getup).
        self.getup = json.loads(self.spec_string()).get("getup")
        self.lib.sil_set_attitude.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib.sil_set_attitude.restype = ctypes.c_int
        self.lib.sil_set_getup.argtypes = [ctypes.c_int]
        self.lib.sil_set_getup.restype = None
        self.lib.sil_set_getup_residual.argtypes = [ctypes.c_float]
        self.lib.sil_set_getup_residual.restype = ctypes.c_int
        self.lib.sil_last_error.argtypes = []
        self.lib.sil_last_error.restype = ctypes.c_char_p
        self.lib.sil_set_ramp.argtypes = [ctypes.c_int]
        self.lib.sil_set_ramp.restype = None
        self.lib.sil_getup_state.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib.sil_getup_state.restype = None
        self.lib.sil_set_imu_age.argtypes = [ctypes.c_uint32]
        self.lib.sil_set_imu_age.restype = None
        self.lib.sil_set_imu_frozen.argtypes = [ctypes.c_uint32]
        self.lib.sil_set_imu_frozen.restype = None
        # A build whose policy corrects the walking reference (sil_spec "walkref"; components/walkref).
        self.walkref = json.loads(self.spec_string()).get("walkref")
        for name, arg in (("sil_set_walkref", ctypes.c_int), ("sil_set_start_hold", ctypes.c_float),
                          ("sil_set_heading", ctypes.c_int),
                          ("sil_walkref_state", ctypes.POINTER(ctypes.c_float))):
            getattr(self.lib, name).argtypes = [arg]
            getattr(self.lib, name).restype = None
        rc =self.lib.sil_init(weights.encode(), cal_path.encode(),
                               ctypes.c_float(gait_hz))
        if rc != 0:
            raise RuntimeError(f"sil_init({weights}, {cal_path}) -> {rc}")
        self.getup = json.loads(self.spec_string()).get("getup")   # sil_init restored the compiled residual
        self.gait_hz = float(gait_hz)
        # ABI conventions, resolved by measurement (see probe()).
        self.in_order = "joint"
        self.out_order = "joint"
        self.vel_sign_magnitude = False
        if probe:
            self.probe()
        self.reset()

    def check_widths(self):
        """The struct widths are the compiled spec's (sil.h): refuse a library
        built for another policy profile than the one SilSensors/SilTargets
        were sized from, before a single byte crosses the boundary."""
        try:
            got = json.loads(self.spec_string())
        except ValueError as e:
            raise ProbeFailed(f"sil_spec() is not JSON: {e}")
        want = dict(num_bus_joints=NB, num_cmd=NCMD, act_dim=NACT,
                    obs_dim=NOBS)
        bad = {k: (got.get(k), v) for k, v in want.items() if got.get(k) != v}
        if bad:
            raise ProbeFailed(
                f"{self.path} was built for another policy (profile "
                f"{got.get('policy_profile')!r}, run {got.get('run')!r}): "
                f"widths {bad} (library, harness). This harness is profile "
                f"{POLICY_PROFILE or '(deployed)'} -- set BIMO_POLICY and "
                "build with `make -C firmware/host sil POLICY=<profile>`")

    # -- raw calls -----------------------------------------------------
    def spec_string(self):
        s = self.lib.sil_spec()
        return s.decode(errors="replace") if s else ""

    def set_shaper(self, pole_hz):
        """sil_abi 2: the C2 command shaper's pole in Hz; 0 = raw targets
        (the pre-shaper wire image). No-op on an abi-1 library."""
        if self.has_shaper:
            self.lib.sil_set_shaper(ctypes.c_float(pole_hz))

    def shaper_spec(self):
        """The library's CURRENT shaper config from sil_spec(), or None on an
        abi-1 library (which shipped raw targets unconditionally)."""
        try:
            return json.loads(self.spec_string()).get("shaper")
        except (ValueError, AttributeError):
            return None

    def set_limiter(self, vmax_deg_s, amax_deg_s2=2000.0, jmax_deg_s3=0.0):
        """sil_abi 4: the motion limiter (CLI `limit`, deg units); vmax 0 = off (the
        boot state sil_init restores). No-op on an older library."""
        if self.has_limiter:
            self.lib.sil_set_limiter(ctypes.c_float(vmax_deg_s), ctypes.c_float(amax_deg_s2),
                                     ctypes.c_float(jmax_deg_s3))

    def limiter_spec(self):
        """The library's CURRENT limiter config from sil_spec(), or None before abi 4."""
        try:
            return json.loads(self.spec_string()).get("limiter")
        except (ValueError, AttributeError):
            return None

    def reset(self):
        self.lib.sil_reset()

    # -- a get-up build (sil.h SilGetup) --------------------------------
    def set_getup(self, on):
        """Off: the plain action map, for checks of the layers under the get-up player."""
        self.lib.sil_set_getup(int(bool(on)))

    def set_getup_residual(self, rad):
        """The residual (rad per unit action) of the run whose weights are loaded, when it is another run
        around the compiled recording. A new SilLib starts at the compiled one, the robot's."""
        if self.lib.sil_set_getup_residual(ctypes.c_float(rad)) != 0:
            raise ValueError(self.lib.sil_last_error().decode(errors="replace"))
        self.getup = json.loads(self.spec_string())["getup"]

    def set_ramp(self, on):
        """ctrl_task's 1 s takeover ramp from the measured pose (off at sil_init)."""
        self.lib.sil_set_ramp(int(bool(on)))

    def set_attitude(self, quat):
        """The fused attitude (wxyz, torso -> world) for the next tick."""
        self.lib.sil_set_attitude((ctypes.c_float * 4)(*[float(v) for v in quat]))

    def getup_state(self):
        """(state name, angle to the reference in deg, reference frame, flail trip)"""
        out = (ctypes.c_float * 4)()
        self.lib.sil_getup_state(out)
        return GETUP_STATES[int(out[0])], float(out[1]), int(out[2]), int(out[3])

    # -- a build around the walking reference (sil.h SilWalkref) ---------
    def set_walkref(self, on):
        """Off: the plain action map, for checks of the layers under the reference."""
        self.lib.sil_set_walkref(int(bool(on)))

    def set_start_hold(self, seconds):
        """The stand before a walking command gets through (the robot's 1.2 s at sil_init)."""
        self.lib.sil_set_start_hold(ctypes.c_float(seconds))

    def set_heading(self, on):
        """ctrl_task's heading hold (off at sil_init; on at the robot's boot)."""
        self.heading = bool(on)
        self.lib.sil_set_heading(int(self.heading))

    def walk_state(self):
        out = (ctypes.c_float * 20)()
        self.lib.sil_walkref_state(out)
        v = [float(x) for x in out]
        return dict(state=WALK_STATES[int(v[0])], trip=int(v[1]), recovers=int(v[2]), flags=int(v[3]),
                    h=v[4], rock_hat=v[5], holding=v[6] > 0.5, peak_pose_deg=v[7], q_ref=np.array(v[8:]))

    def tick_raw(self, sensors: SilSensors) -> SilTargets:
        out = SilTargets()
        rc = self.lib.sil_tick(ctypes.byref(sensors), ctypes.byref(out))
        if rc != 0:
            raise RuntimeError(f"sil_tick -> {rc}")
        return out

    # -- the ABI probe -------------------------------------------------
    def probe(self):
        """Resolve the three conventions docs/sil-harness.md leaves open:

        1. are the sensor arrays indexed by JOINT (slot k carries bus id
           kServoId[k], which is how ctrl_task.cpp lays out g_fb) or sorted by
           ASCENDING BUS ID?
        2. same question for goal_ticks;
        3. is vel_ticks two's complement (the int16_t in the struct) or the
           servo's raw sign-magnitude-bit-15 encoding (the comment)?

        Answered by ticking once with a distinguishable pose and reading the
        assembled obs back out of SilTargets.obs.  One throwaway tick; the
        clock/history are cleaned up by the reset that follows.
        """
        n = self.spec.num_joints
        perm = joint_to_slot_perm(self.spec)
        forced = os.environ.get("SIL_ASSUME_ORDER")
        # Probe against RAW targets: this is about resolving array-order
        # conventions, and the raw action->angle->steps map is the invertible
        # reference. The shaper (sil_abi 2, on by default as deployed) is
        # restored afterwards; its own math is pinned by the C-side tests.
        shaper = self.shaper_spec() if self.has_shaper else None
        self.set_shaper(0.0)
        if self.getup:
            self.set_getup(False)       # the array order again needs the plain map
        if self.walkref:
            self.set_walkref(False)
        # A distinct tick per BUS slot, well inside 0..4095 and
        # distinguishable under any calibration.  Everything below is
        # compared in the TICK domain so a non-uniform calibration cannot
        # masquerade as a permutation (and vice versa).  Bus-wide, because a
        # policy joint can sit at any slot: a run that drives the arms skips
        # the neck's slot, so its joints reach slot NB - 1.
        ticks = np.array([1200 + 150 * i for i in range(NB)], dtype=np.int64)
        vsteps = np.full(NB, -137, dtype=np.int64)    # constant: order-blind

        s = SilSensors()
        for i in range(NB):
            s.pos_ticks[i] = int(ticks[i])
            s.vel_ticks[i] = int(vsteps[i])
        s.up[2] = 1.0
        if self.spec.num_cmd > 3:
            s.cmd[3] = 1.0
        out = self.tick_raw(s)

        obs = np.asarray(out.obs, dtype=np.float64)
        q_lib = obs[self.spec.slice("q", n)]
        dq_lib = obs[self.spec.slice("dq", n)]
        # invert stepsToAngle to recover which SLOT each joint read
        seen = np.rint(q_lib / RAD_PER_STEP * self.cal.dir).astype(np.int64) \
            + self.cal.zero_steps
        e_joint = int(np.max(np.abs(seen - ticks[:n])))
        e_bus = int(np.max(np.abs(seen - ticks[perm])))
        if forced in ("joint", "ascending_id"):
            self.in_order = self.out_order = forced
        elif e_joint == 0 and e_bus != 0:
            self.in_order = "joint"
        elif e_bus == 0 and e_joint != 0:
            self.in_order = "ascending_id"
        elif e_joint == 0 and e_bus == 0:
            self.in_order = "joint"          # permutation is unobservable
        else:
            raise ProbeFailed(
                "sil_tick did not echo the sensed positions through obs "
                f"(joint-order err {e_joint} ticks, bus-order err {e_bus} "
                "ticks); SilSensors.pos_ticks does not mean what this "
                "harness thinks.  Override with $SIL_ASSUME_ORDER.")

        # velocity encoding: constant fill, so array order cannot confuse it
        expect_dq = steps_s_to_rad_s(vsteps[:n], self.cal)
        self.vel_sign_magnitude = bool(
            np.max(np.abs(dq_lib - expect_dq)) > 1e-3)

        # goal_ticks order: rebuild what the firmware must have written
        act = np.asarray(out.action, dtype=np.float64)
        want = angle_to_steps(action_to_angles(act), self.cal)
        got = np.asarray(out.goal_ticks, dtype=np.int64)
        d_joint = int(np.max(np.abs(from_bus(got, "joint", self.spec) - want)))
        d_bus = int(np.max(np.abs(from_bus(got, "ascending_id", self.spec)
                                  - want)))
        if forced not in ("joint", "ascending_id"):
            self.out_order = "joint" if d_joint <= d_bus else "ascending_id"
        if min(d_joint, d_bus) > 1:
            raise ProbeFailed(
                "goal_ticks do not match angleToSteps(actionToAngles(action)) "
                f"under either array order (joint {d_joint}, bus {d_bus} "
                "ticks); probe runs with sil_set_shaper(0), so shaping cannot "
                "explain this")
        if shaper and shaper.get("pole_hz"):
            self.set_shaper(float(shaper["pole_hz"]))   # back to as-deployed
        if self.getup:
            self.set_getup(True)
        if self.walkref:
            self.set_walkref(True)
        self.reset()
        return dict(in_order=self.in_order, out_order=self.out_order,
                    vel_sign_magnitude=self.vel_sign_magnitude,
                    probe_pos_err_ticks=min(e_joint, e_bus),
                    probe_goal_err_ticks=min(d_joint, d_bus))

    # -- the boundary --------------------------------------------------
    def make_sensors(self, q, dq, up, gyro, cmd) -> SilSensors:
        """Joint-space state -> the servo-side view the bus would deliver.

        NO joint-range clamp on the way in.  obs::angleToSteps clamps because
        it writes GOAL positions ("a target outside the mechanical range is how
        you stall a horn against a printed part"), but this is the SENSOR
        direction: a real encoder reports where the joint actually is, and
        MuJoCo's joint limits are soft constraints, so a joint driven hard into
        its stop sits a degree or two past it.  Clamping here made the firmware
        see an angle walker_env never had -- a divergence that looked like a
        boundary bug and was really the harness lying about the encoder.  Found
        2026-08-02 when the corrected knee sign let a stale policy lean on the
        +5 deg hyperextension stop (1.5 deg over, 17 ticks)."""
        ticks = to_bus(angle_to_steps(q, self.cal, clamp_joint_range=False),
                       self.in_order, self.spec, fill=CENTER_STEPS)
        vel = to_bus(rad_s_to_steps_s(dq, self.cal), self.in_order, self.spec)
        s = SilSensors()
        for i in range(NB):
            s.pos_ticks[i] = int(ticks[i])
            v = int(vel[i])
            if self.vel_sign_magnitude:
                mag = min(abs(v), 0x7FFF)
                raw = mag | (0x8000 if v < 0 else 0)
                v = raw - 0x10000 if raw >= 0x8000 else raw   # into int16
            s.vel_ticks[i] = int(v)
        for i in range(3):
            s.up[i] = float(up[i])
            s.gyro[i] = float(gyro[i])
        for i in range(min(self.spec.num_cmd, len(cmd))):
            s.cmd[i] = float(cmd[i])
        return s

    def sense_servo(self, s: SilSensors, name, angle):
        """Put a servo the policy does not drive into the sensors at `angle` rad (the library's default
        calibration for such a servo: zero 2048, dir +1)."""
        s.pos_ticks[BUS_NAMES.index(name)] = int(np.clip(round(CENTER_STEPS + angle / RAD_PER_STEP), 0, MAX_STEPS))

    def targets_to_action(self, out: SilTargets):
        """goal_ticks (wire order) -> the env action that reproduces exactly
        the angle the firmware commanded."""
        got = from_bus(np.asarray(out.goal_ticks, dtype=np.int64),
                       self.out_order, self.spec)
        angles = steps_to_angle(got, self.cal)
        return angles_to_action(angles).astype(np.float32), angles

    def servo_goals(self, out: SilTargets, names):
        """The SYNC WRITE for the servos `names`: (goal rad, goal speed rad/s). A servo the policy
        does not drive has no calibration row and the library's default one (zero 2048, dir +1)."""
        goal, speed = [], []
        for n in names:
            b = BUS_NAMES.index(n)
            j = self.spec.joint_names.index(n) if n in self.spec.joint_names else None
            zero, d = (CENTER_STEPS, 1) if j is None else (self.cal.zero_steps[j], self.cal.dir[j])
            goal.append((int(out.goal_ticks[b]) - int(zero)) * RAD_PER_STEP * int(d))
            speed.append(int(out.goal_speed[b]) * RAD_PER_STEP)
        return np.array(goal), np.array(speed)


# =====================================================================
#  obs frame <-> obs::Inputs
# =====================================================================
def split_obs(obs, spec: ObsSpec = SPEC):
    """walker_env's obs frame -> the firmware's obs::Inputs fields.

    Taking the IMU channels from the OBS (rather than from env.data) is what
    puts the mounting error, the gyro bias and the sensor noise inside the SIL
    loop: the firmware sees exactly the vector the python policy would have
    seen, and the only remaining difference is the tick quantiser.
    """
    n = spec.num_joints
    o = np.asarray(obs, dtype=np.float64)
    return dict(q=o[spec.slice("q", n)], dq=o[spec.slice("dq", n)],
                up=o[spec.slice("up", 3)], gyro=o[spec.slice("gyro", 3)],
                prev_action=o[spec.slice("prev_action", n)],
                cmd=o[spec.slice("cmd", spec.num_cmd)])


def obs_block_errors(a, b, spec: ObsSpec = SPEC):
    """Per-block max|a - b| over one frame, keyed by obs_spec block name."""
    a = np.asarray(a, dtype=np.float64)[:spec.frame_dim]
    b = np.asarray(b, dtype=np.float64)[:spec.frame_dim]
    n = spec.num_joints
    widths = dict(q=n, dq=n, up=3, linvel=3, gyro=3, prev_action=n, height=1,
                  phase=2, cmd=spec.num_cmd)
    return {k: float(np.max(np.abs(a[spec.slice(k, w)] - b[spec.slice(k, w)])))
            for k, w in widths.items()}


# =====================================================================
#  gait-clock alignment
# =====================================================================
def gait_step(freq_hz, dt=None):
    return 2.0 * math.pi * (dt if dt is not None else SPEC.control_dt) * freq_hz


def _env_clock_hz(env, freq_hz=None):
    """freq_hz, else the clock env's run trained at, else the compiled one."""
    return float(freq_hz if freq_hz is not None
                 else getattr(env, "deploy_gait_freq", DEFAULT_GAIT_HZ))


def first_clock_step(env, freq_hz=None):
    """The phase the firmware's clock gains on a tick under env's CURRENT
    command: 0 at a plain stand when the spec freezes the clock there,
    otherwise 2*pi*dt*f, with f speed-scaled when the spec has the speed
    clock -- ctrl_task.cpp's rule, which walker_env mirrors at the end of
    step(). freq_hz None: the clock env's run trained at."""
    c = np.asarray(env._cmd, dtype=np.float64)
    ext = len(c) > 2
    b = getattr(env, "cmd_stand_band", 0.05)      # obs::kStandBand
    moving = bool(abs(c[0]) > b or abs(c[1]) > b
                  or (ext and abs(c[2]) > b))
    lifted = bool(ext and len(c) > 4 and abs(c[4]) > 0.5)
    if getattr(env, "clock_stand_freeze", False) and not moving \
            and not lifted:
        return 0.0
    f = _env_clock_hz(env, freq_hz)
    if getattr(env, "speed_clock", False):
        v = float(np.hypot(c[0], c[1])) if ext else abs(float(c[0]))
        f *= float(np.clip(np.sqrt(max(v, 0.0) / 0.35),
                           env.speed_clock_lo, env.speed_clock_hi))
    return gait_step(f, env.control_dt)


def pin_gait_clock(env, freq_hz=None):
    """Align walker_env's gait clock with the firmware's, AFTER env.reset()
    AND env.set_command() -- the first step depends on the command.

    The two advance the clock at opposite ends of the tick: ctrl_task.cpp
    calls GaitClock::advance() BEFORE assembling the frame, walker_env.step()
    advances at the END of the step.  So the firmware's phase at tick k is
    (k+1)*w and walker_env's is p0 + k*w; setting p0 = w makes them equal,
    where w is this command's per-tick step (speed-scaled, or 0 at a frozen
    stand -- first_clock_step).  The history ring is refilled so tick 0 is
    not fed a stale phase. freq_hz None: the clock env's run trained at.
    """
    freq_hz = _env_clock_hz(env, freq_hz)
    w = first_clock_step(env, freq_hz)
    env._gait_freq = freq_hz
    env._gait_phase = float(w)
    if getattr(env, "obs_hist_len", 1) > 1:
        env._obs_hist = []
        first = env._obs()
        env._obs_hist = [first.copy() for _ in range(env.obs_hist_len - 1)]
    return w


# =====================================================================
#  the act-adapter (drop-in for eval_precision.Driver's `act`)
# =====================================================================
class SilActAdapter:
    """`act(obs) -> action`, but the action comes from the real firmware.

    The obs handed in is walker_env's own frame (Driver recomputes it every
    tick), so the IMU channels the firmware sees are EXACTLY the ones the
    python policy would have seen -- mounting error, bias and noise included.
    The joint channels go through the tick quantiser first, which is the point
    of the exercise.

    Divergence bookkeeping (docs/sil-harness.md pyramid item 3) is collected
    per tick in `self.rows`; pass `py_act` to also log the python policy's
    action on the same obs.

    direct: the firmware's goal ticks and goal speeds go to the plant's servos as written
    (walker_env.set_firmware_goal), and the action returned is only the observation's prev_action.
    Without it they are inverted into an action that the env maps back to angles -- and an env that
    adds something of its own there (a recorded reference, a second shaper) hides that the firmware
    does not. Always on for a get-up build, where the firmware also gets the attitude, runs the whole
    get-up and cuts the torque when its guards trip; and for a build around the walking reference, where
    it also reads the shoulders, gets the up vector as the robot's IMU gives it (heading removed), and
    runs the walk with its guards. There the env goes on computing the reference for itself, for
    comparison only: nothing of it reaches the servos.
    Off, an env that models the firmware's shaper itself (fw_shaper_hz) is told each tick that these
    goals are shaped already, so they pass one shaper, as on the robot. With the library's shaper off
    (set_shaper(0)) the env's own acts.
    heading: rad added to the attitude the firmware is given (a get-up build only): the robot's
    fused heading is arbitrary, the sim's is 0.
    imu_dead: the IMU last answers at this second of the episode (a get-up or walking-reference build
    only). From then on the firmware gets the sample of that tick and its growing age, as from the robot's
    sampler; negative, it died that long before the arm. None: it always answers.
    imu_frozen: at imu_dead it does not fall silent but goes on answering with the same numbers.
    """

    def __init__(self, lib: SilLib, env, py_act=None, skip_ticks=(),
                 spec: ObsSpec = SPEC, log=True, direct=False, heading=0.0, imu_dead=None, imu_frozen=False):
        self.imu_dead = imu_dead
        self.imu_frozen = imu_frozen
        self._imu = None           # the last sample of a live IMU: up, gyro, attitude
        self.direct = bool(direct or lib.getup or lib.walkref)
        self.heading = float(heading)
        self.lib = lib
        self.env = env
        self.py_act = py_act
        self.skip_ticks = set(int(t) for t in skip_ticks)
        self.spec = spec
        self.log = log
        self.rows = []
        self.tick = 0
        self.episodes = 0
        self._last_action = np.zeros(spec.act_dim, dtype=np.float32)
        self._last_targets = None
        self._frames = []          # newest first, for the training-semantics
                                   # obs reconstruction (see below)

    # -- episode lifecycle --------------------------------------------
    def begin_episode(self):
        self.lib.reset()
        self.tick = 0
        self.episodes += 1
        self._last_action = np.zeros(self.spec.act_dim, dtype=np.float32)
        self._last_targets = None
        self._frames = []
        self._imu = None
        self._shaped = bool((self.lib.shaper_spec() or {}).get("pole_hz"))
        if self.lib.getup or self.lib.walkref:
            self.env.set_torque_enabled(True)       # a tripped episode left it off

    def attitude(self, up):
        """The torso's quaternion as the fusion would report it: the plant's own, tilted (the smallest
        rotation) so that its z axis is the observation's up vector -- the mounting error, bias and
        noise the IMU channel carries -- and turned by `heading`."""
        q = np.asarray(self.env.data.qpos[3:7], dtype=np.float64)
        z = np.array([2 * (q[1] * q[3] + q[0] * q[2]), 2 * (q[2] * q[3] - q[0] * q[1]),
                      1 - 2 * (q[1] ** 2 + q[2] ** 2)])
        u = np.asarray(up, dtype=np.float64) / np.linalg.norm(up)
        tilt = np.concatenate([[1.0 + z @ u], np.cross(z, u)])
        turn = np.array([math.cos(self.heading / 2), 0.0, 0.0, math.sin(self.heading / 2)])

        def mul(a, b):
            return np.concatenate([[a[0] * b[0] - a[1:] @ b[1:]],
                                   a[0] * b[1:] + b[0] * a[1:] + np.cross(a[1:], b[1:])])
        return mul(turn, mul(tilt / np.linalg.norm(tilt), q))

    def sense_imu(self, fields):
        """This tick's attitude; with the IMU dead (imu_dead) the last one, and the last up and gyro."""
        age = 0.0 if self.imu_dead is None else self.tick * self.spec.control_dt - self.imu_dead
        if self._imu is None or age <= 0:
            self._imu = (np.array(fields["up"]), np.array(fields["gyro"]), self.attitude(fields["up"]))
        if age > 0:
            raw = self.lib.lib
            (raw.sil_set_imu_frozen if self.imu_frozen else raw.sil_set_imu_age)(round(age * 1000))
        fields["up"], fields["gyro"], quat = self._imu
        return quat

    def sense_walk(self, s, quat):
        """What a build around the walking reference reads besides the policy's joints: the shoulders, as
        the encoders give them (walker_env._wref_arm), and the up vector with the heading removed, as the
        robot's IMU gives it. The observation's own up turns with the heading; mounting error, bias and
        noise stay in it."""
        import trim_kernel
        env = self.env
        names = ("L_shoulder", "R_shoulder")
        for n, a in zip(names, env._wref_arm(np.array([env._sname2i[n] for n in names]))):
            self.lib.sense_servo(s, n, float(a))
        s.up[:] = [float(v) for v in trim_kernel.up_from_quat(quat)]
        self.lib.set_attitude(quat)

    def training_obs(self, frame):
        """[f_t, f_{t-1}, ..., f_{t-H+1}] -- the stacking walker_env.step()
        and env_mjx both hand the policy during TRAINING, and the one
        obs::History implements.

        eval_precision.Driver re-reads env._obs() at the top of each tick
        (it has to: set_command must land in the current frame), and that
        read prepends a freshly recomputed current frame to a ring which
        walker_env.step() has ALREADY pushed the same frame into.  So the
        referee's live obs is [f_t, f_t, f_{t-1}] -- one frame of real
        history short.  The firmware is not wrong here; the referee's
        live-read path is, and this reconstruction is what the SIL stack
        must be compared against."""
        f = np.asarray(frame, dtype=np.float64)[:self.spec.frame_dim]
        prev = list(self._frames) or [f]
        while len(prev) < self.spec.hist_len - 1:
            prev.append(prev[-1])
        return np.concatenate([f] + prev[:self.spec.hist_len - 1])

    def split_obs(self, obs):
        return split_obs(obs, self.spec)

    # -- the callable --------------------------------------------------
    def __call__(self, obs):
        if getattr(self.env, "_step_i", None) == 0 and self.tick != 0:
            self.begin_episode()
        elif self.tick == 0 and self.episodes == 0:
            self.begin_episode()

        if self._shaped and not self.direct:
            self.env.set_firmware_shaped()
        if self.tick in self.skip_ticks:
            # Simulated tick overrun: the firmware watchdog holds the last
            # commanded target (pyramid item 4).  No sil_tick, no state
            # advance -- exactly what a missed 20 ms slot looks like.
            if self.log:
                self.rows.append(dict(tick=self.tick, skipped=True,
                                      action=self._last_action.copy()))
            self.tick += 1
            return self._last_action.copy()

        fields = self.split_obs(obs)
        quat = self.sense_imu(fields) if self.lib.getup or self.lib.walkref else None
        s = self.lib.make_sensors(fields["q"], fields["dq"], fields["up"],
                                  fields["gyro"], fields["cmd"])
        if self.lib.getup:
            self.lib.set_attitude(quat)
        if self.lib.walkref:
            self.sense_walk(s, quat)
        out = self.lib.tick_raw(s)
        action, angles = self.lib.targets_to_action(out)
        if self.direct:
            action = np.array(out.action, dtype=np.float32)
            self.env.set_firmware_goal(*self.lib.servo_goals(out, self.env._servo_names))
        if self.lib.getup and self.lib.getup_state()[0] in GETUP_LIMP:
            self.env.set_torque_enabled(False)
        if self.lib.walkref and self.lib.walk_state()["state"] in ("fell", "imu_lost"):
            self.env.set_torque_enabled(False)

        if self.log:
            lib_obs = np.asarray(out.obs, dtype=np.float64)
            fd, hl = self.spec.frame_dim, self.spec.hist_len
            train_obs = self.training_obs(obs)
            row = dict(tick=self.tick, skipped=False,
                       action=action.copy(),
                       raw_action=np.asarray(out.action, dtype=np.float64),
                       target_rad=angles,
                       obs_block_err=obs_block_errors(lib_obs, obs, self.spec))
            row["obs_frame_err"] = max(row["obs_block_err"].values())
            # the library's history ring vs the frames actually produced
            row["hist_err"] = float(np.max(np.abs(
                lib_obs[fd:hl * fd] - train_obs[fd:hl * fd]))) if hl > 1 else 0.0
            if self.py_act is not None:
                # (a) same-input parity: the firmware's net vs brax's on the
                #     library's OWN obs -- pure numerical divergence.
                a_lib = np.asarray(self.py_act(lib_obs), dtype=np.float64)
                row["net_err"] = float(np.max(np.abs(a_lib - row["raw_action"])))
                # (b) end-to-end against the TRAINING obs stacking
                a_tr = np.asarray(self.py_act(train_obs.astype(np.float32)),
                                  dtype=np.float64)
                row["train_action_err"] = float(
                    np.max(np.abs(a_tr - row["raw_action"])))
                # (c) end-to-end against the referee's live-read obs
                a_py = np.asarray(self.py_act(obs), dtype=np.float64)
                row["py_action"] = a_py
                row["action_err"] = float(np.max(np.abs(a_py - action)))
                row["raw_action_err"] = float(
                    np.max(np.abs(a_py - row["raw_action"])))
            self.rows.append(row)

        self._frames.insert(0, np.asarray(obs, dtype=np.float64)
                            [:self.spec.frame_dim].copy())
        del self._frames[max(self.spec.hist_len - 1, 1):]
        self._last_action = action
        self._last_targets = out
        self.tick += 1
        return action

    # -- summary -------------------------------------------------------
    def divergence(self):
        rows = [r for r in self.rows if not r["skipped"]]
        if not rows:
            return {}
        out = dict(ticks=len(rows),
                   obs_frame_err_max=max(r.get("obs_frame_err", 0.0)
                                         for r in rows))
        if "obs_block_err" in rows[0]:
            out["obs_block_err_max"] = {
                k: max(r["obs_block_err"][k] for r in rows)
                for k in rows[0]["obs_block_err"]}
        if "hist_err" in rows[0]:
            out["hist_err_max"] = max(r["hist_err"] for r in rows)
        if "action_err" in rows[0]:
            for key in ("action_err", "raw_action_err", "net_err",
                        "train_action_err"):
                v = np.array([r[key] for r in rows])
                out[key + "_max"] = float(v.max())
                out[key + "_mean"] = float(v.mean())
        return out


# =====================================================================
#  convenience: open everything
# =====================================================================
def open_lib(run=DEFAULT_RUN, cal="nominal", gait_hz=None,
             probe=True) -> SilLib:
    """Load libctrl_sil with this run's exported weights, at gait_hz (None: the
    run's own clock, config.json's midpoint, else the compiled one).  Raises
    LibMissing if the library (or the export) is not there yet."""
    path = find_lib()
    if path is None:
        raise LibMissing(
            "libctrl_sil not found -- build it with `make -C firmware/host "
            "sil` (searched %s, or set $SIL_LIB)"
            % ", ".join(LIB_DIRS))
    weights = default_weights(run)
    if not os.path.exists(weights):
        raise LibMissing(
            f"{os.path.relpath(weights, ROOT)} missing (gitignored) -- "
            f"`tools/export_policy_weights.py --run {run} --no-golden` "
            f"regenerates it from sim/runs/{run}/params.pkl")
    cal_path = cal if os.path.sep in str(cal) else os.path.join(
        CAL_DIR, f"cal_{cal}.json")
    if not os.path.exists(cal_path):
        write_cal_files()
    if gait_hz is None:
        gait_hz = DEFAULT_GAIT_HZ
        cfg_path = os.path.join(RUNS_DIR, run, "config.json")
        if os.path.exists(cfg_path):
            if SIM not in sys.path:
                sys.path.insert(0, SIM)
            from walker_env import deploy_gait_hz
            with open(cfg_path) as f:
                gait_hz = deploy_gait_hz(json.load(f))
    return SilLib(path, weights, cal_path, gait_hz=gait_hz, probe=probe)
