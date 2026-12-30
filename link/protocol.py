"""Wire protocol for the wireless command link (laptop -> robot).

The radio carries INTENT, not the control loop. The 50 Hz policy runs on the
ESP32 next to the 1 Mbaud servo bus (docs/wiring.md), and this link only
supplies the (vx, yaw-rate) command that walker_env.set_command() already
takes. That is what makes untethered operation cheap: a late or lost packet
costs staleness, never a bad joint angle, and the watchdog below decays a
dead link to the zero command -- which is a *trained* behavior (walker_env
draws a stand command 30 % of the time, cmd_stand_prob) rather than a
bolted-on emergency pose.

The frame is identical over UDP (wireless) and UART0 (tethered debug), so
one encoder feeds both paths. Little-endian throughout: the ESP32 and every
host we target are LE, so the firmware can memcpy these structs.

This module is pure -- no sockets, no clock. The robot-side half of it
(decode + Watchdog) is the reference for what the ESP32 firmware must do;
link/link_twin.py runs that exact code on a laptop, so the protocol is
exercised end to end before any hardware is involved.
"""
import importlib.util
import math
import os
import re
import struct
from enum import Enum
from typing import NamedTuple, Optional

# -- framing ---------------------------------------------------------------
MAGIC_CMD = b"BM"          # laptop -> robot ("BiMo")
MAGIC_TLM = b"BT"          # robot -> laptop
MAGIC_LEG_POSE = b"BO"     # robot -> laptop: the leg odometry's pose, a frame of its own
# Protocol version 2 (issue #81): the telemetry frame carries the robot's
# 17-servo bus -- servo_err widens from one byte to a u32 (bit b = bus joint
# b, obs/bus_map.h order) and the joint block is 17 angles in bus order. The BASE block
# changed, which a length cannot say, so the version byte is 2 in BOTH
# directions: a version-1 console and a version-2 robot refuse each other's
# frames outright instead of one of them driving blind. Consoles and firmware
# from one tree always agree.
VERSION = 2
CMD_LEN = 14
# Extended command frame (2026-08-31): same 12-byte prefix, then FIVE more
# int16 milli-channels -- vy, crouch, lift, foot_dx, foot_dz -- completing
# walker_env.set_command()'s 7-wide ext_cmd vector over the wire. LENGTH
# selects the layout (no version bump): a 14 B frame is the classic pair
# with the extras at their trained defaults (0, 1.0, 0, 0, 0), so every
# pre-extension sender keeps working against new firmware. Senders emit the
# short frame whenever the extras ARE at defaults; old firmware drops long
# frames by length, which the arming handshake surfaces immediately.
CMD_LEN_EXT = 24
# Telemetry frame lengths. The 21-byte body (magic, version, state, seq_echo,
# vbat, up_z, vx_est, wz_est, the u32 servo_err, loop_late_pct), then a u64
# `t_us` -- microseconds since the Unix epoch, UTC, from the robot's
# SNTP-disciplined clock, 0 until the first sync -- then the optional blocks,
# then the CRC. The stamp is on EVERY beacon; see "Time on the wire" in
# docs/control-channel.md for why this one is volunteered rather than
# requested.
_TLM_BODY = "<2sBBIHhhhIB"
_TLM_TIME_OFF = struct.calcsize(_TLM_BODY)          # 21: the u64 t_us
TLM_LEN = _TLM_TIME_OFF + 8 + 2                     # 31
# The JOINT block (mirror mode): one int16 milli-radian per bus joint, in
# bus order (JOINT_NAMES), for driving the real robot while a sim
# follows its observed pose. The robot is the SENDER here and every client is
# a decoder that rejects a length it does not know, so the long frame is
# REQUESTED (FLAG_POSE), never volunteered: a client that asks is by
# construction one that can read the answer.
#
# The joint set is the BUS joint set -- every servo the robot carries
# (firmware/components/obs/include/obs/bus_map.h, docs/servo-map.md section
# 2.1) -- not the policy's: the legs-only robot reports 0.0 for the five
# servos it does not have. A consumer maps angles to its plant BY NAME.
JOINT_NAMES = (
    "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle",
    "L_hip_roll", "L_hip_pitch", "L_knee", "L_ankle",
    "R_hip_yaw", "L_hip_yaw", "R_ankle_roll", "L_ankle_roll",
    "neck_yaw", "R_shoulder", "R_elbow", "L_shoulder", "L_elbow",
)
NUM_JOINTS = len(JOINT_NAMES)                       # 17, bus order (servo IDs: bus_map.h kBusServoId)
TLM_LEN_EXT = TLM_LEN + 2 * NUM_JOINTS              # 65

# ATTITUDE: up_x and up_y appended after the joint block. up_z is in the base
# frame, but alone it is only the tilt MAGNITUDE -- how far from upright,
# never which way. Requested with FLAG_ATT, for the same reason FLAG_POSE
# exists. Four lengths, unambiguous because every block is fixed size:
# 31 base, 35 +att, 65 +joints, 69 +joints+att (and each of them +6 with the
# power block below).
# Firmware reference: linkproto::kTlmLenAtt / kTlmLenExtAtt.
TLM_ATT_BYTES = 4
TLM_LEN_ATT = TLM_LEN + TLM_ATT_BYTES
TLM_LEN_EXT_ATT = TLM_LEN_EXT + TLM_ATT_BYTES
# POWER (issue #109): the battery's state, appended LAST, after the attitude
# pair. Requested with FLAG_PWR, for the reason FLAG_POSE exists. Six bytes:
#   u16 pack_mv  the pack voltage from the board's INA219 (0x42, across R11 on
#                DC_IN -> VIN), mV; read off the I2C bus, so it does not depend
#                on the servo bus. 0 = no reading (no chip, stale, or off).
#   u8  batt     battguard's level: 0 ok, 1 warn, 2 landing, 3 safe (latched)
#   u8  flags    PWR_* below
#   u16 rail_mv  power lite's RAIL_V (SERVO+), mV; 0 unless PWR_LITE and
#                PWR_RAIL_VALID
# Six, so every length stays unambiguous: 37, 41, 71, 75 with the block.
# Firmware reference: linkproto::kTlmPwrBytes / kTlmLenPwr*.
TLM_PWR_BYTES = 6
_TLM_LENS_NO_PWR = (TLM_LEN, TLM_LEN_ATT, TLM_LEN_EXT, TLM_LEN_EXT_ATT)
# Every length a decoder accepts.
TLM_LENS = _TLM_LENS_NO_PWR + tuple(n + TLM_PWR_BYTES for n in _TLM_LENS_NO_PWR)
# recvfrom() size for every telemetry receiver. UDP truncates silently, so +1:
# an oversize datagram then arrives oversize and is refused, never cut back to
# a valid length. The C++ consoles' twin: link/client.cpp Link::poll.
TLM_RECV_BYTES = max(TLM_LENS) + 1

CMD_PORT = 4210            # robot listens here
TLM_PORT = 4211            # laptop listens here

# -- command flags ---------------------------------------------------------
FLAG_ENABLE = 1 << 0       # 0 = stand still regardless of vx/wz
FLAG_ESTOP = 1 << 1        # latching torque release; see Watchdog.accept
FLAG_ARM = 1 << 2          # operator wants the control loop armed; ArmLatch
FLAG_POSE = 1 << 3         # "beacon joint angles too" -- see TLM_LEN_EXT
# "Put every joint back at its calibrated zero -- the standing pose -- now."
# (2026-09-02) A RECOVERY action rather than a command, and the difference is
# the whole point: it is honoured while the loop is BENCHED, while the FALL
# latch is tripped and while the E-stop is latched -- exactly the states in
# which every other channel on this wire correctly refuses to move anything,
# and exactly the states an operator is in when the robot is a heap on the
# floor and has to be stood back up before it can be armed again.
#
# It does not arm and cannot be used to walk: the robot BENCHES first (the
# CLI half of the firmware owns the bus for the move) and the joints slew at
# the bench's gentle speed. Acted on by its RISING EDGE (HomeLatch), like
# FLAG_ARM: a level would re-issue the move at 20 Hz, and a client that
# reboots with the bit set must not move a robot nobody is watching.
FLAG_HOME = 1 << 4
# "Beacon the torso up vector too" -- a LEVEL, like FLAG_POSE. Requests
# telemetry, commands nothing.
FLAG_ATT = 1 << 5
# OPERATOR STOP, out of band (2026-11-01): a frame from a stop button
# (tools/estop.py), not from a commander. The robot acts on it on receipt in
# every mode and NEVER feeds it to the ArmLatch, HomeLatch or Watchdog, so a
# second sender cannot make arm/bench edges against a running commander's ARM
# level, be dropped as a stale seq, or be undone by the commander's next
# ENABLE-off frame. With FLAG_ESTOP: HARD stop (torque released, run ended).
# Without: SOFT stop (policy stopped, joints held where they are with torque
# on, run ended, the bench homes it). A level: repeats are harmless. Firmware
# reference: linkproto::kFlagStop (protocol.h has the long form).
FLAG_STOP = 1 << 6
# "Beacon the power block too" (issue #109) -- a LEVEL, like FLAG_POSE and
# FLAG_ATT. Requests telemetry, commands nothing. The last free bit: a new
# request after this one needs a block of its own design, not a flag.
FLAG_PWR = 1 << 7

# The power block's flag bits (Power.flags).
PWR_LITE = 1 << 0          # a power-lite image: the bits below and rail_mv mean something
PWR_SERVO_EN = 1 << 1      # SERVO_EN (IO16) is high: the rail is asked for
PWR_ESTOP = 1 << 2         # ESTOP_N (IO4) reads stop (pressed, or never seen low)
PWR_ESTOP_LATCHED = 1 << 3  # the E-stop latch stands (railguard)
PWR_RAIL_VALID = 1 << 4    # rail_mv is a reading
PWR_GUARD_PACK = 1 << 5    # battguard is taking pack_mv this tick (else servos only)

# -- timing ----------------------------------------------------------------
# 20 Hz is ~2 orders of magnitude more command bandwidth than intent actually
# changes at, and it makes STALE_MS a 5-packet outage rather than a 1-packet
# hiccup -- WiFi routinely drops one.
SEND_HZ = 20.0
STALE_MS = 250.0           # no valid packet for this long -> decay to stand
RELAX_MS = 5000.0          # ... and for THIS long -> torque off entirely

# A restarted sender begins at seq 0, which would otherwise look like an
# ancient reordered packet forever. A backwards jump bigger than this is read
# as "sender restarted", not "stale duplicate".
SEQ_RESYNC_GAP = 1000

# -- trained command envelope ----------------------------------------------
# The envelope is the deployed policy's, GENERATED from its run's config.json
# by tools/gen_envelope.py (`make policy`, or `make envelope` for just this)
# into build/policy/deployed/linkproto/cmd_envelope.py beside the firmware's
# cmd_envelope.h; never edited here. $BIMO_POLICY=<profile> selects that
# profile's twin (build/policy/<profile>/linkproto/), as for
# sim/sil/harness.py. The policy has only ever seen a stand (0,0), a walk
# with vx in [V_FWD_MIN, V_FWD_MAX] or [-V_BACK_MAX, -V_BACK_MIN], a sidestep
# with |vy| in [VY_MIN, VY_MAX], and turns |wz| <= W_MAX; a speed in the hole
# under a band's minimum is an out-of-distribution query, not a slow walk.
# clamp_to_envelope() closes that hole by snapping; see also sources.py.
#
# Loaded on first use, not at import: a tool that never clamps a command
# (tools/estop.py, the arm script) must import this module on a checkout
# that has not run `make` yet.
class Envelope(NamedTuple):
    """Magnitudes, >= 0. A band that was never trained is (0, 0)."""
    v_fwd_min: float
    v_fwd_max: float
    v_back_min: float
    v_back_max: float
    vy_min: float
    vy_max: float
    w_max: float
    crouch_min: float
    # A volume-trained run's planar ellipse (fwd, back, lat), m/s: clamp_to_volume. () = none.
    volume: tuple = ()


def load_envelope(mod) -> "Envelope":
    """An Envelope from a generated cmd_envelope module (VOLUME only for a volume-trained run)."""
    return Envelope(*(getattr(mod, f.upper()) for f in Envelope._fields if f != "volume"),
                    volume=tuple(getattr(mod, "VOLUME", ())))


def envelope_path(profile=None) -> str:
    """build/policy/<set>/linkproto/cmd_envelope.py (tools/policy_profile.py
    files()["envelope_py"]; this module stays stdlib-only, so it is spelled
    out here)."""
    if profile is not None and not re.fullmatch(r"[a-z0-9_]+", profile):
        raise ValueError("BIMO_POLICY %r: lower-case letters, digits, _" % profile)
    return os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(
        __file__))), "build", "policy", profile or "deployed", "linkproto",
        "cmd_envelope.py")


def _import_envelope():
    path = envelope_path(os.environ.get("BIMO_POLICY") or None)
    if not os.path.exists(path):
        raise ImportError(
            "%s is missing: the command envelope is generated from the "
            "deployed run (firmware/deployed/). Run `make envelope` (or "
            "`make policy`) at the repo root." % path)
    spec = importlib.util.spec_from_file_location("cmd_envelope", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_ENVELOPE = None
_ENVELOPE_NAMES = {"ENVELOPE": None,
                   "V_FWD_MIN": "v_fwd_min", "V_FWD_MAX": "v_fwd_max",
                   "V_BACK_MIN": "v_back_min", "V_BACK_MAX": "v_back_max",
                   "VY_MIN": "vy_min", "VY_MAX": "vy_max",
                   "W_MAX": "w_max", "CROUCH_MIN": "crouch_min"}


def envelope() -> "Envelope":
    """The selected policy's envelope, loaded once."""
    global _ENVELOPE
    if _ENVELOPE is None:
        _ENVELOPE = load_envelope(_import_envelope())
    return _ENVELOPE


def __getattr__(name):
    # ENVELOPE, V_FWD_MIN ... CROUCH_MIN: module attributes resolved on first
    # use (PEP 562), so `from protocol import V_FWD_MAX` still works.
    if name in _ENVELOPE_NAMES:
        f = _ENVELOPE_NAMES[name]
        return envelope() if f is None else getattr(envelope(), f)
    raise AttributeError("module %r has no attribute %r" % (__name__, name))


# not from a run's config: the swing-foot offsets are scripted, not drawn
FOOT_D_MAX = 0.05          # traj_radius hi: air-circle/march foot offsets, m


class ProtocolError(ValueError):
    """Malformed, foreign, or corrupt frame. Callers drop the packet."""


class LinkState(Enum):
    # The wire encoding is this declaration order (see _TLM_STATES), so new
    # members go on the END and existing ones never move. Values stay <= 5
    # characters: commander.py's status line formats them "{:5s}".
    LIVE = "live"          # fresh command, tracking it
    STAND = "stand"        # link stale -> zero command, policy holds a stand
    RELAX = "relax"        # link long dead -> torque off, robot settles
    ESTOP = "estop"        # operator-latched torque release
    # Pack under-voltage, robot-latched (firmware battguard::Guard). Nothing
    # the operator sends clears these -- only a pack swap and a reboot.
    VLAND = "vland"        # confirmed flat pack: crouching down under control
    VSAFE = "vsafe"        # crouch finished, torque off, and it stays off
    # Torso down (tilt past 45 deg for 200 ms, firmware components/fallguard;
    # tighter than the sim's own fall_up_z = 0.4, which stays the episode end),
    # robot-latched: torque off so a downed robot does not grind its servos
    # against the floor. A fall DISARMS the robot (firmware ctrl_task): this
    # state is reported for the fall tick, then the robot benches. Re-arming
    # is deliberate -- a fresh ARM edge or a tethered `run` -- never
    # automatic; the old righted-2s auto-clear is gone (2026-08-31).
    FALLEN = "fall"        # torso down, torque off; the run is over
    # Control loop benched: the CLI owns the servo bus, the link commands
    # nothing, torque is off. This is the boot state. Leaves it via an ARM
    # edge (ArmLatch) or the tethered `run`.
    BENCH = "bench"


# -- bench diagnostics ------------------------------------------------------
# Why the loop is NOT armed, carried to the operator over the radio.
#
# Until 2026-08-30 the refusal existed only as a line of UART text: a robot
# that declined a wireless ARM sat in BENCH saying nothing, and finding out
# why meant plugging the tether. This byte is that answer on the wire. It
# rides in `seq_echo` and ONLY while the state is BENCH -- seq_echo is "the
# last command seq the robot APPLIED", and a benched loop applies nothing, so
# in exactly that state the field carries no information to destroy. No
# version bump, no length change: every commander written before this still
# decodes every frame. See docs/control-channel.md for the alternatives that
# were rejected and why.
#
# Bit layout is APPEND-ONLY, like LinkState: reserved bits are sent zero and
# a reader ignores what it does not know.
DIAG_RUN = 1 << 0          # mode is run (0 = benched)
DIAG_CAL_OK = 1 << 1       # as-built calibration was loaded from NVS
# bits 2-3 reserved, sent zero
DIAG_ARM_SHIFT = 4         # bits 4-7: ArmResult
DIAG_ARM_MASK = 0xF0


class ArmResult(Enum):
    """What became of the last mode request (an ARM edge or a typed `run`).

    APPEND ONLY: a future refusal reason takes the next value. A client that
    meets a value it does not know must say so rather than report an older
    reason -- an unknown value means the ROBOT is newer than the client.
    """
    NONE = 0             # nothing has asked for a mode change yet
    ACCEPTED = 1         # the last request was honoured (arm or disarm)
    REFUSED_NO_CAL = 2   # arm refused: no as-built calibration in NVS, or it does not fit
    DISARMED_FALL = 3    # the FALL latch tripped: run over, robot disarmed
    DISARMED_HOME = 4    # a FLAG_HOME request benched the loop and homed it
    # ... and the three ways that request can fail. A reset that silently
    # does nothing sends an operator looking for a broken button, a dead
    # radio or a seized servo, when the robot knew the answer all along.
    HOME_NO_CAL = 5      # reset REFUSED: no as-built calibration in NVS, or it does not fit
    HOME_LOW_BATT = 6    # reset REFUSED: pack guard has torque latched off
    HOME_BUS_FAILED = 7  # reset FAILED: the servo bus did not accept it
    # (2026-09-03) the goal write is a broadcast with no reply, and one reset
    # that reported DISARMED_HOME moved nothing. The write now reports
    # HOME_PENDING; the robot reads every joint back after the slew and only
    # then says DISARMED_HOME -- or HOME_NOT_REACHED.
    HOME_PENDING = 8     # reset WRITTEN: joints slewing, readback not yet done
    HOME_NOT_REACHED = 9  # reset FAILED: readback found joints off their zeros
    # Plan B (issue #81): the position-loop gains live in each servo's EEPROM,
    # and a factory reset or a swapped spare silently comes back at P = 32.
    # The robot reads registers 21/22 back before every arm and refuses on
    # any difference from its compiled expected table.
    REFUSED_GAINS = 10   # arm refused: a servo's P/D (reg 21/22) is not the expected value
    # A policy profile (tools/policy_profile.py) can compile in an UNTRAINED test
    # net while its plant has no deployable policy; the robot will not drive
    # servos with it.
    REFUSED_POLICY = 11  # arm refused: the compiled-in net is not a policy
    # (2026-11-01) The armed loop's flail guard (firmware components/
    # flailguard) found the policy clearly misbehaving for its command,
    # stopped it, froze the joints where they were with torque ON and ended
    # the run; the bench homes it once upright and still.
    DISARMED_FLAIL = 12
    # An operator stop (FLAG_STOP) ended the run: torque released (hard) or
    # held where it was (soft).
    DISARMED_STOP = 13
    # Power lite: the servo rail is off and that is the answer. An arm or a reset
    # refused (E-stop pressed or latched, a rail fault), or a run ended by the rail
    # going (E-stop, rail fault, link loss, pack guard). Only a power-lite image sends it.
    RAIL_DOWN = 14


def pack_diag(run: bool, cal_ok: bool, result: ArmResult) -> int:
    d = (DIAG_RUN if run else 0) | (DIAG_CAL_OK if cal_ok else 0)
    return d | ((result.value << DIAG_ARM_SHIFT) & DIAG_ARM_MASK)


HOME_RESULTS = (ArmResult.DISARMED_HOME, ArmResult.HOME_NO_CAL,
                ArmResult.HOME_LOW_BATT, ArmResult.HOME_BUS_FAILED,
                ArmResult.HOME_PENDING, ArmResult.HOME_NOT_REACHED,
                ArmResult.RAIL_DOWN)


def is_home_result(r) -> bool:
    """True for every verdict a FLAG_HOME request can produce.

    A console that asked for a reset uses this to tell "the robot answered
    me" from "the robot is talking about something else" -- an old firmware
    that never heard of the request still reports ACCEPTED for the disarm
    that rode in with it.
    """
    return r in HOME_RESULTS


def diag_arm_result(diag: int):
    """The ArmResult in a diag byte, or None if this client is too old."""
    try:
        return ArmResult((diag & DIAG_ARM_MASK) >> DIAG_ARM_SHIFT)
    except ValueError:
        return None


def diag_reason(diag: int) -> str:
    """One line an operator can act on."""
    r = diag_arm_result(diag)
    if r is ArmResult.REFUSED_NO_CAL:
        return ("arm REFUSED -- no as-built calibration in NVS, or it does "
                "not fit the body (the tether names the joint; run `cal`)")
    if r is ArmResult.DISARMED_FALL:
        return ("disarmed -- FALL latch tripped; re-arm deliberately (ARM "
                "edge or run)")
    if r is ArmResult.DISARMED_HOME:
        return ("disarmed -- servos reset to the standing pose (hips rolled "
                "out/back for play) and torque RELEASED; arm to walk")
    if r is ArmResult.HOME_NO_CAL:
        return ("servo reset REFUSED -- no as-built calibration in NVS, or "
                "it does not fit the body (the tether names the joint; run "
                "`cal`)")
    if r is ArmResult.HOME_LOW_BATT:
        return ("servo reset REFUSED -- pack under-voltage latch; swap the "
                "pack, then `batt reset`")
    if r is ArmResult.HOME_BUS_FAILED:
        return ("servo reset FAILED -- the servo bus did not accept it "
                "(check pack, wiring, `scan`)")
    if r is ArmResult.HOME_PENDING:
        return ("servo reset written -- joints slewing to the stand, "
                "readback pending")
    if r is ArmResult.HOME_NOT_REACHED:
        return ("servo reset FAILED -- readback found joints OFF their zeros "
                "(see the tether for which; `scan`)")
    if r is ArmResult.REFUSED_GAINS:
        return ("arm REFUSED -- a servo's position-loop gains (reg 21/22) "
                "are not the expected values, or did not read back (run "
                "`gains`)")
    if r is ArmResult.REFUSED_POLICY:
        return ("arm REFUSED -- this firmware's compiled-in net is a "
                "placeholder/untrained test net, not a policy (flash a build "
                "with real weights)")
    if r is ArmResult.DISARMED_FLAIL:
        return ("disarmed -- FLAIL guard: the policy misbehaved, so it was "
                "stopped and the joints HELD stiff; it homes once upright "
                "and still (`flail` on the tether says why)")
    if r is ArmResult.DISARMED_STOP:
        return ("disarmed -- operator STOP (tools/estop.py): run ended; "
                "re-arm deliberately (ARM edge or run)")
    if r is ArmResult.RAIL_DOWN:
        return ("servo rail OFF, so no arm or reset -- E-stop, rail fault, "
                "link loss or pack guard (`stat` says which); RUN, then "
                "disarm, then arm")
    if r is ArmResult.ACCEPTED:
        return ("armed -- the control loop is running" if diag & DIAG_RUN
                else "disarmed on request -- press arm to run")
    if r is ArmResult.NONE:
        return ("no arm requested yet -- calibrated, ready to arm"
                if diag & DIAG_CAL_OK else
                "no arm requested yet -- and there is NO calibration in NVS, "
                "so arming will be REFUSED")
    return "arm REFUSED -- reason unknown to this client (newer firmware)"


class Command(NamedTuple):
    seq: int
    vx: float              # body-frame forward velocity, m/s
    wz: float              # yaw rate, rad/s
    flags: int
    # extended channels (walker_env ext_cmd layout beyond vx/wz); a classic
    # 14 B frame decodes to exactly these defaults
    vy: float = 0.0        # lateral velocity, m/s
    crouch: float = 1.0    # stance-height fraction command (cmd[3])
    lift: float = 0.0      # swing-foot selector: -1 left, +1 right, 0 none
    foot_dx: float = 0.0   # swing-foot target x offset, m
    foot_dz: float = 0.0   # swing-foot target extra height, m

    @property
    def enabled(self) -> bool:
        return bool(self.flags & FLAG_ENABLE)

    @property
    def estop(self) -> bool:
        return bool(self.flags & FLAG_ESTOP)

    @property
    def arm(self) -> bool:
        return bool(self.flags & FLAG_ARM)

    @property
    def pose(self) -> bool:
        """This sender wants joint angles in the beacon (mirror mode)."""
        return bool(self.flags & FLAG_POSE)

    @property
    def home(self) -> bool:
        """This sender is asking for the servos to be reset to zero."""
        return bool(self.flags & FLAG_HOME)

    @property
    def att(self) -> bool:
        """"Beacon the up vector too" -- a level, like `pose`."""
        return bool(self.flags & FLAG_ATT)

    @property
    def stop(self) -> bool:
        """An operator stop (FLAG_STOP): out of band, see the flag."""
        return bool(self.flags & FLAG_STOP)

    @property
    def pwr(self) -> bool:
        """"Beacon the power block too" -- a level, like `pose`."""
        return bool(self.flags & FLAG_PWR)


class BattLevel(Enum):
    """battguard::Level, on the wire as its value."""
    OK = 0
    WARN = 1               # at or below 10.5 V: land it yourself
    LANDING = 2            # confirmed flat: crouching under control, then limp
    SAFE = 3               # latched, torque off


class Power(NamedTuple):
    """The power block (FLAG_PWR; issue #109). Integers, as on the wire."""
    pack_mv: int           # INA219 pack voltage, mV; 0 = no reading
    batt: int              # battguard level (BattLevel value)
    flags: int             # PWR_* bits
    rail_mv: int = 0       # power lite's RAIL_V, mV

    @property
    def pack_v(self):
        """Pack volts, or None without a reading."""
        return self.pack_mv / 1000.0 if self.pack_mv else None

    @property
    def level(self):
        """The BattLevel, or None for a value from a newer firmware."""
        try:
            return BattLevel(self.batt)
        except ValueError:
            return None

    @property
    def lite(self) -> bool:
        return bool(self.flags & PWR_LITE)

    @property
    def rail_v(self):
        """RAIL_V in volts, or None (not power lite, or no reading)."""
        ok = self.flags & PWR_LITE and self.flags & PWR_RAIL_VALID
        return self.rail_mv / 1000.0 if ok else None


class Telemetry(NamedTuple):
    seq_echo: int          # last command seq the robot applied
    state: LinkState
    vbat_v: float
    up_z: float            # torso up-vector z; 1.0 = perfectly upright
    vx_est: float          # m/s, body-frame forward
    wz_est: float          # rad/s
    servo_err: int         # u32 bitmask, bit b = BUS joint b faulted, i.e.
                           # bus joint b (JOINT_NAMES order); only fitted
                           # servos ever set a bit
    loop_late_pct: int     # % of control ticks that overran 20 ms
    # Measured joint angles, radians, bus order (JOINT_NAMES: servo ID =
    # index + 1). Empty on a classic frame -- which is every frame, unless a
    # commander asked with FLAG_POSE.
    joints: tuple = ()
    # Microseconds since the Unix epoch (UTC) on the robot's clock, which is
    # SNTP-disciplined over the same WiFi link. 0 = the robot has not synced
    # yet (or the frame predates the field). When joints are present this is
    # the instant they were read off the bus; otherwise the instant the
    # beacon was assembled -- either way within one 20 ms tick of the values.
    t_us: int = 0

    @property
    def t_utc(self):
        """Robot time as float seconds since the epoch, or None if unsynced."""
        return None if self.t_us == 0 else self.t_us / 1e6
    # Torso up vector x and y (z is up_z above): the robot's own z axis in the
    # WORLD frame, obs_spec kOffUp / imu::Sample::up. None unless a commander
    # asked with FLAG_ATT. up_z is drift-immune; these two are yaw-dependent
    # and this robot's heading is dead-reckoned, so they give a lean direction
    # in a slowly rotating frame -- an attitude to draw, not a heading.
    up_xy: tuple = ()
    # The power block (Power), or None unless a commander asked with FLAG_PWR.
    pwr: "Power" = None

    @property
    def diag(self) -> int:
        """The bench diagnostic byte, or 0 when this frame carries none.

        Reading seq_echo directly would be a bug waiting to happen: the byte
        is only meaningful while the state is BENCH (see pack_diag above).
        """
        return (self.seq_echo & 0xFF) if self.state is LinkState.BENCH else 0

    @property
    def reason(self) -> str:
        return diag_reason(self.diag)


# -- CRC -------------------------------------------------------------------
def crc16_ccitt(data: bytes, crc: int = 0xFFFF) -> int:
    """CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF).

    UDP already carries a checksum, so this is not about bit rot on the air.
    It earns its 2 bytes by (a) rejecting stray traffic from anything else
    that happens to hit our port -- in AP mode the robot's network is open by
    default -- and (b) letting the identical frame ride UART0 for tethered
    debug, where there is no transport checksum at all.
    """
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 \
                else (crc << 1) & 0xFFFF
    return crc


def _milli(x: float) -> int:
    """Scale to milli-units and saturate into int16.

    Fixed-point rather than float32 so the frame stays byte-identical across
    the Python sender and a C firmware that may lack an FPU-friendly layout.
    +-32.767 m/s and +-32.767 rad/s are far outside anything this plant does.
    """
    return max(-32768, min(32767, int(round(x * 1000.0))))


def _milli_u16(x: float) -> int:
    """Scale to milli-units and saturate into uint16 (the vbat field).

    ROUND, not truncate.  The robot holds the pack voltage as integer mV and
    hands encodeTelemetry a float32 of it, and float32(11400/1000) is
    11.399999619 V -- truncating that costs a millivolt on the wire, and
    made the firmware and this reference disagree byte-for-byte on 11.4 V
    (issue #54).  Rounding makes mV -> V -> mV the identity for every value
    the field can hold, so both encoders land on the same integer.
    """
    return max(0, min(65535, int(round(x * 1000.0))))


def _clamp_band(x: float, lo: float, hi: float) -> float:
    """x in [lo, hi] (a magnitude band), below lo snapped to 0."""
    return 0.0 if x < lo else min(x, hi)


def clamp_to_envelope(vx: float, wz: float, env: "Envelope" = None) -> tuple:
    """Snap a raw command into the region the policy was actually trained on.

    Enforced robot-side (not just at the source) because the robot is the one
    that eats a bad command, and we do not control every future sender.
    """
    env = envelope() if env is None else env
    wz = max(-env.w_max, min(env.w_max, wz))
    # The untrained band under a minimum: snap to a stand rather than
    # interpolate into it; a turn-in-place (vx=0, wz!=0) IS trained, so wz
    # survives. Backward walks have a band of their own.
    if vx >= 0.0:
        return _clamp_band(vx, env.v_fwd_min, env.v_fwd_max), wz
    back = _clamp_band(-vx, env.v_back_min, env.v_back_max)
    return (-back if back else 0.0), wz


def clamp_to_volume(vx: float, vy: float, env: "Envelope" = None) -> tuple:
    """A volume-trained run's (vx, vy), held inside its ellipse (env.volume = fwd, back, lat): off
    both axes and past it, scaled back along its own direction onto it; otherwise unchanged. The
    law is sim/cmd_kernel.py volume_clamp (tests/test_cmd_kernel.py pins this twin to it); the
    firmware's is linkproto::clampToVolume. Applied after the per-axis clamps."""
    env = envelope() if env is None else env
    if not env.volume or vx == 0.0 or vy == 0.0:
        return vx, vy
    fwd, back, lat = env.volume
    nx = vx / (fwd if vx >= 0.0 else back)
    ny = vy / lat
    r2 = nx * nx + ny * ny
    if not r2 > 1.0:
        return vx, vy
    s = 1.0 / math.sqrt(r2)
    return vx * s, vy * s


def clamp_ext_to_envelope(pkt: "Command", env: "Envelope" = None) -> tuple:
    """The extended channels, snapped into their trained draws.

    Returns (vy, crouch, lift, foot_dx, foot_dz)."""
    env = envelope() if env is None else env
    vy = _clamp_band(abs(pkt.vy), env.vy_min, env.vy_max)
    return (-vy if pkt.vy < 0.0 and vy else vy,
            max(env.crouch_min, min(1.0, pkt.crouch)),
            max(-1.0, min(1.0, pkt.lift)),
            max(-FOOT_D_MAX, min(FOOT_D_MAX, pkt.foot_dx)),
            max(-FOOT_D_MAX, min(FOOT_D_MAX, pkt.foot_dz)))


# -- command frame ---------------------------------------------------------
_EXT_DEFAULTS = (0.0, 1.0, 0.0, 0.0, 0.0)   # vy, crouch, lift, fdx, fdz


def encode_command(seq: int, vx: float, wz: float, flags: int,
                   vy: float = 0.0, crouch: float = 1.0, lift: float = 0.0,
                   foot_dx: float = 0.0, foot_dz: float = 0.0) -> bytes:
    body = struct.pack(
        "<2sBBIhh", MAGIC_CMD, VERSION, flags & 0xFF, seq & 0xFFFFFFFF,
        _milli(vx), _milli(wz),
    )
    ext = (vy, crouch, lift, foot_dx, foot_dz)
    if any(_milli(a) != _milli(b) for a, b in zip(ext, _EXT_DEFAULTS)):
        body += struct.pack("<5h", *(_milli(v) for v in ext))
    return body + struct.pack("<H", crc16_ccitt(body))


def decode_command(buf: bytes) -> Command:
    if len(buf) not in (CMD_LEN, CMD_LEN_EXT):
        raise ProtocolError(f"command frame is {len(buf)} B, want {CMD_LEN} "
                            f"or {CMD_LEN_EXT}")
    magic, ver, flags, seq, vx_mm, wz_mr = struct.unpack("<2sBBIhh", buf[:12])
    if magic != MAGIC_CMD:
        raise ProtocolError(f"bad magic {magic!r}")
    if ver != VERSION:
        raise ProtocolError(f"protocol version {ver}, want {VERSION}")
    (crc,) = struct.unpack("<H", buf[-2:])
    if crc != crc16_ccitt(buf[:-2]):
        raise ProtocolError("CRC mismatch")
    ext = _EXT_DEFAULTS
    if len(buf) == CMD_LEN_EXT:
        ext = tuple(v / 1000.0 for v in struct.unpack("<5h", buf[12:22]))
    return Command(seq=seq, vx=vx_mm / 1000.0, wz=wz_mr / 1000.0, flags=flags,
                   vy=ext[0], crouch=ext[1], lift=ext[2],
                   foot_dx=ext[3], foot_dz=ext[4])


# -- telemetry frame -------------------------------------------------------
_TLM_STATES = list(LinkState)


def encode_telemetry(t: Telemetry) -> bytes:
    body = struct.pack(
        _TLM_BODY, MAGIC_TLM, VERSION, _TLM_STATES.index(t.state),
        t.seq_echo & 0xFFFFFFFF, _milli_u16(t.vbat_v),
        _milli(t.up_z), _milli(t.vx_est), _milli(t.wz_est),
        t.servo_err & 0xFFFFFFFF, max(0, min(255, int(t.loop_late_pct))),
    )
    if not 0 <= t.t_us < 2 ** 64:
        raise ProtocolError(f"t_us {t.t_us} does not fit a u64")
    body += struct.pack("<Q", t.t_us)
    if t.joints:
        if len(t.joints) != NUM_JOINTS:
            raise ProtocolError(f"{len(t.joints)} joints, want {NUM_JOINTS}")
        body += struct.pack(f"<{NUM_JOINTS}h", *(_milli(q) for q in t.joints))
    if t.up_xy:
        if len(t.up_xy) != 2:
            raise ProtocolError(f"up_xy is {len(t.up_xy)} long, want 2")
        body += struct.pack("<2h", *(_milli(v) for v in t.up_xy))
    if t.pwr is not None:
        p = t.pwr
        for name, v, top in (("pack_mv", p.pack_mv, 0xFFFF), ("batt", p.batt, 0xFF),
                             ("flags", p.flags, 0xFF), ("rail_mv", p.rail_mv, 0xFFFF)):
            if not 0 <= v <= top:
                raise ProtocolError(f"power {name} {v} out of range")
        body += struct.pack("<HBBH", p.pack_mv, p.batt, p.flags, p.rail_mv)
    return body + struct.pack("<H", crc16_ccitt(body))


def decode_telemetry(buf: bytes) -> Telemetry:
    if len(buf) not in TLM_LENS:
        raise ProtocolError(f"telemetry frame is {len(buf)} B, want one of "
                            f"{TLM_LENS}")
    (magic, ver, state, seq, vbat_mv, up_z, vx, wz, err,
     late) = struct.unpack(_TLM_BODY, buf[:_TLM_TIME_OFF])
    if magic != MAGIC_TLM:
        raise ProtocolError(f"bad magic {magic!r}")
    if ver != VERSION:
        raise ProtocolError(f"protocol version {ver}, want {VERSION}")
    (crc,) = struct.unpack("<H", buf[-2:])
    if crc != crc16_ccitt(buf[:-2]):
        raise ProtocolError("CRC mismatch")
    if state >= len(_TLM_STATES):
        raise ProtocolError(f"unknown link state {state}")
    # Length selects the layout: the power block on the six +pwr lengths,
    # then, of what is left, joints on the two long lengths and the attitude
    # pair on the two +att ones.
    pwr_len = len(buf) not in _TLM_LENS_NO_PWR
    n = len(buf) - TLM_PWR_BYTES if pwr_len else len(buf)
    at = _TLM_TIME_OFF
    (t_us,) = struct.unpack("<Q", buf[at:at + 8])
    at += 8
    joints = ()
    if n in (TLM_LEN_EXT, TLM_LEN_EXT_ATT):
        joints = tuple(v / 1000.0 for v in
                       struct.unpack(f"<{NUM_JOINTS}h",
                                     buf[at:at + 2 * NUM_JOINTS]))
        at += 2 * NUM_JOINTS
    up_xy = ()
    if n in (TLM_LEN_ATT, TLM_LEN_EXT_ATT):
        up_xy = tuple(v / 1000.0 for v in struct.unpack("<2h", buf[at:at + 4]))
        at += TLM_ATT_BYTES
    pwr = None
    if pwr_len:
        pwr = Power(*struct.unpack("<HBBH", buf[at:at + TLM_PWR_BYTES]))
    return Telemetry(seq_echo=seq, state=_TLM_STATES[state],
                     vbat_v=vbat_mv / 1000.0, up_z=up_z / 1000.0,
                     vx_est=vx / 1000.0, wz_est=wz / 1000.0,
                     servo_err=err, loop_late_pct=late, joints=joints,
                     t_us=t_us, up_xy=up_xy, pwr=pwr)


# -- the leg odometry's pose (#88) -----------------------------------------
# A frame of its own behind the beacon, not a telemetry block: a block must be
# asked for, and the command's flag byte is full. A client that does not know
# the frame drops it (decode_telemetry refuses it) and reads every beacon as
# before. Only a LEG_ODOM=1 image sends it: docs/control-channel.md "The
# leg-odometry pose". Firmware reference: linkproto/leg_pose.h.
_LEG_POSE_BODY = "<2sBBIQHiii"   # magic, version, flags, epoch, t_us, age_ms, x, y, yaw
LEG_POSE_LEN = struct.calcsize(_LEG_POSE_BODY) + 2      # 32
LEG_POSE_VALID = 1 << 0          # the other flag bits are sent 0 and ignored
LEG_POSE_AGE_MAX = 0xFFFF        # that many ms, or more


class LegPose(NamedTuple):
    """The torso's pose on the floor, from the leg odometry.

    The frame is the floor frame of the epoch's first reading: x forward and
    y left as the robot stood at that reading, yaw + to the left, not wrapped.
    valid False: the board runs the odometry but has used no reading in this
    epoch, so there is no pose, and x, y and yaw are None (never a zero pose).
    """
    valid: bool
    epoch: int                       # another value = restarted from (0, 0, 0): a reset, or the board
    x: Optional[float] = None        # m
    y: Optional[float] = None        # m
    yaw: Optional[float] = None      # rad
    t_us: int = 0                    # when the servos were read, as Telemetry.t_us; 0 = not synced
    age_ms: int = LEG_POSE_AGE_MAX   # that reading's age when the frame was built: it grows while the
                                     # board reads no servos or cannot use what it reads

    @property
    def text(self) -> str:
        """For a status line."""
        if not self.valid:
            return f"odom #{self.epoch:08x} no pose yet"
        return (f"odom #{self.epoch:08x} x={self.x:+.3f} y={self.y:+.3f} m "
                f"yaw={math.degrees(self.yaw):+.1f} deg, {self.age_ms} ms old")


def _micro(x: float) -> int:
    return max(-2 ** 31, min(2 ** 31 - 1, int(round(x * 1e6))))


def encode_leg_pose(p: LegPose) -> bytes:
    if p.valid:
        body = struct.pack(_LEG_POSE_BODY, MAGIC_LEG_POSE, VERSION, LEG_POSE_VALID, p.epoch & 0xFFFFFFFF,
                           p.t_us, max(0, min(LEG_POSE_AGE_MAX, p.age_ms)), _micro(p.x), _micro(p.y), _micro(p.yaw))
    else:
        body = struct.pack(_LEG_POSE_BODY, MAGIC_LEG_POSE, VERSION, 0, p.epoch & 0xFFFFFFFF,
                           0, LEG_POSE_AGE_MAX, 0, 0, 0)
    return body + struct.pack("<H", crc16_ccitt(body))


def decode_leg_pose(buf: bytes) -> LegPose:
    if len(buf) != LEG_POSE_LEN:
        raise ProtocolError(f"leg pose frame is {len(buf)} B, want {LEG_POSE_LEN}")
    magic, ver, flags, epoch, t_us, age_ms, x, y, yaw = struct.unpack(_LEG_POSE_BODY, buf[:-2])
    if magic != MAGIC_LEG_POSE:
        raise ProtocolError(f"bad magic {magic!r}")
    if ver != VERSION:
        raise ProtocolError(f"protocol version {ver}, want {VERSION}")
    if struct.unpack("<H", buf[-2:])[0] != crc16_ccitt(buf[:-2]):
        raise ProtocolError("CRC mismatch")
    if not flags & LEG_POSE_VALID:
        return LegPose(valid=False, epoch=epoch)
    return LegPose(valid=True, epoch=epoch, x=x / 1e6, y=y / 1e6, yaw=yaw / 1e6, t_us=t_us, age_ms=age_ms)


def decode_from_robot(buf: bytes):
    """A datagram on TLM_PORT: a Telemetry or a LegPose. ProtocolError otherwise."""
    return decode_leg_pose(buf) if buf[:2] == MAGIC_LEG_POSE else decode_telemetry(buf)


# -- robot-side supervisor -------------------------------------------------
class Watchdog:
    """What the robot does with (and without) commands. Firmware reference.

    The clock is injected as now_ms on every call rather than read from
    time.monotonic(), so the sim twin and the unit tests can drive link loss
    deterministically instead of sleeping through it.
    """

    def __init__(self, stale_ms: float = STALE_MS,
                 relax_ms: float = RELAX_MS):
        if not 0 < stale_ms < relax_ms:
            raise ValueError("need 0 < stale_ms < relax_ms")
        self.stale_ms = stale_ms
        self.relax_ms = relax_ms
        self._last_rx_ms = None
        self._last_seq = None
        self._cmd = (0.0, 0.0)
        self._ext = _EXT_DEFAULTS
        self._estop = False
        self.rejected = 0      # stale/duplicate frames, for telemetry

    def accept(self, pkt: Command, now_ms: float) -> bool:
        """Apply a decoded command. False = dropped as stale/reordered.

        UDP may reorder, so an older seq is not evidence of a live link and
        must not pet the watchdog -- otherwise a reordered burst could hold
        the robot LIVE on a command that is already history.
        """
        if self._last_seq is not None and pkt.seq <= self._last_seq \
                and self._last_seq - pkt.seq < SEQ_RESYNC_GAP:
            self.rejected += 1
            return False

        self._last_seq = pkt.seq
        self._last_rx_ms = now_ms

        if pkt.estop:
            self._estop = True
        elif self._estop and not pkt.enabled:
            # Leaving E-stop requires passing through a disabled command, so a
            # released dead-man cannot re-arm straight back into motion.
            self._estop = False

        self._cmd = clamp_to_envelope(pkt.vx, pkt.wz) if pkt.enabled \
            else (0.0, 0.0)
        # ENABLE gates the extended channels too: disabled = a plain stand
        # (extras at trained defaults), exactly like vx/wz.
        self._ext = clamp_ext_to_envelope(pkt) if pkt.enabled \
            else _EXT_DEFAULTS
        if pkt.enabled and envelope().volume:
            # a volume-trained run: (vx, vy) together into its ellipse (off otherwise)
            vx, vy = clamp_to_volume(self._cmd[0], self._ext[0])
            self._cmd = (vx, self._cmd[1])
            self._ext = (vy,) + tuple(self._ext[1:])
        return True

    def state(self, now_ms: float) -> LinkState:
        if self._estop:
            return LinkState.ESTOP
        if self._last_rx_ms is None:
            # Never heard from anyone: stand, do not relax into a heap. The
            # robot may be powered up and already on its feet.
            return LinkState.STAND
        age = now_ms - self._last_rx_ms
        if age >= self.relax_ms:
            return LinkState.RELAX
        if age >= self.stale_ms:
            return LinkState.STAND
        return LinkState.LIVE

    def command(self, now_ms: float) -> tuple:
        """The (vx, wz) to hand the policy right now."""
        return self._cmd if self.state(now_ms) is LinkState.LIVE else (0.0,
                                                                       0.0)

    def command_ext(self, now_ms: float) -> tuple:
        """The full 7-wide ext_cmd vector (vx, vy, wz, crouch, lift,
        foot_dx, foot_dz). Stale links decay to the trained stand command,
        same as command()."""
        if self.state(now_ms) is LinkState.LIVE:
            (vx, wz), (vy, crouch, lift, fdx, fdz) = self._cmd, self._ext
        else:
            (vx, wz), (vy, crouch, lift, fdx, fdz) = (0.0, 0.0), _EXT_DEFAULTS
        return (vx, vy, wz, crouch, lift, fdx, fdz)

    @property
    def last_seq(self) -> int:
        return self._last_seq or 0


class ArmLatch:
    """Turns the ARM bit into bench/run mode requests. Firmware reference.

    ARM is a *level* on the wire ("the operator wants the loop armed"), like
    ENABLE, but the robot acts on its EDGES only:

      0 -> 1   arm: hand the servo bus to the control loop (the tethered `run`)
      1 -> 0   disarm: bench it -- torque off, bus back to the CLI

    Edges rather than the level, for two reasons. A sender that has never
    heard of the bit (the script/gamepad commanders, a pre-ARM firmware's
    twin) sends 0 forever and produces no edge, so it can drive a robot that
    was armed over the tether without benching it on its first frame. And the
    very first frame from a sender never counts: a robot that reboots under a
    client still holding ARM=1 stays benched until that client deliberately
    re-arms -- the client sees BENCH in telemetry and says so.

    Deliberately NOT inside Watchdog: the watchdog is re-created on every
    bench -> run handover (fresh link state for a fresh run), while this must
    outlive it to see the 1 -> 0 edge that ends the run. Sequence order is
    the watchdog's business; this sees every decoded frame in arrival order,
    duplicates included (a duplicate has the same level and makes no edge).
    """

    def __init__(self):
        self._level = None

    def update(self, flags: int):
        """Feed one decoded frame's flags. True = arm, False = disarm,
        None = no change requested."""
        level = bool(flags & FLAG_ARM)
        prev, self._level = self._level, level
        if prev is None or prev == level:
            return None
        return level

    @property
    def level(self):
        """The last ARM level seen, or None before the first frame."""
        return self._level


class HomeLatch:
    """The FLAG_HOME rising edge. Firmware reference (linkproto::HomeLatch).

    Same first-frame rule as ArmLatch -- a client that boots with the bit
    already set makes no edge and therefore moves nothing -- but ONE-SIDED:
    only 0 -> 1 is an event. Dropping the bit means "request over", not
    "un-home", so there is nothing to report on the falling edge.
    """

    def __init__(self):
        self._level = None

    def update(self, flags: int) -> bool:
        """Feed one decoded frame's flags. True exactly on the 0 -> 1 edge."""
        level = bool(flags & FLAG_HOME)
        prev, self._level = self._level, level
        return prev is False and level

    @property
    def level(self):
        return self._level


class Supervisor:
    """ArmLatch + Watchdog + the bench/run mode, as the firmware composes
    them (firmware/main/ctrl_task.cpp). Reference for the twins.

    Benched (the boot state) the link commands nothing, torque is off and
    telemetry says BENCH. An ARM edge arms: fresh Watchdog, fresh run. The
    1 -> 0 edge benches again. `arm_allowed` stands in for the firmware's
    refusal to run without an as-built calibration in NVS -- and, like the
    firmware (cli.cpp cmdMode), the refusal is RECORDED so the beacon can
    say why rather than leaving the operator with a silent BENCH.
    """

    def __init__(self, armed: bool = False, arm_allowed: bool = True):
        self.armed = armed
        self.arm_allowed = arm_allowed
        self.result = ArmResult.NONE
        self.latch = ArmLatch()
        self.home_latch = HomeLatch()
        self.dog = Watchdog()
        self.homes = 0        # completed servo resets, for the twins' log
        self.holding = False  # benched with torque HELD (a soft operator stop)

    def accept(self, pkt: Command, now_ms: float) -> bool:
        """Feed one decoded frame. Returns the watchdog's verdict (always
        False while benched: nothing was applied)."""
        # An operator stop is out of band: no latch, no watchdog sees it, so
        # it can neither make edges against another sender's ARM level nor
        # be undone by one. Armed, it ends the run -- torque off (hard, with
        # FLAG_ESTOP) or held where it is (soft); benched it changes no mode.
        if pkt.stop:
            if self.armed:
                self.armed = False
                self.result = ArmResult.DISARMED_STOP
                self.holding = not pkt.estop
            elif pkt.estop:
                self.holding = False
            return False
        want = self.latch.update(pkt.flags)
        if want is not None and want != self.armed:
            if want and not self.arm_allowed:
                self.result = ArmResult.REFUSED_NO_CAL   # refused; stays BENCH
            else:
                self.result = ArmResult.ACCEPTED
                self.armed = want
                if want:
                    self.dog = Watchdog()         # fresh run, fresh link state
                    self.holding = False          # the loop owns the bus now
        # A home request outranks everything: it is honoured benched, fallen
        # and E-stopped, and it ends any run first. The mode goes to bench
        # BEFORE the joints move, because on the robot the move is a CLI bus
        # transaction and the CLI only owns the bus while benched. It ENDS
        # with torque released, as cli.cpp homeVerify does after the readback
        # (pass or fail alike): gear friction holds the stand. That also ends
        # a soft stop's hold.
        if self.home_latch.update(pkt.flags):
            self.homes += 1
            self.armed = False
            self.holding = False
            self.result = ArmResult.DISARMED_HOME
            self.dog = Watchdog()
            return False
        if not self.armed:
            return False
        return self.dog.accept(pkt, now_ms)

    def fell(self) -> None:
        """The armed loop's fall latch tripped (firmware ctrl_task.cpp,
        components/fallguard): the run is over. Bench with torque released and
        DISARMED_FALL recorded, as the firmware does on the trip tick, so the
        BENCH beacon says why (wifi_link.cpp reports BENCH as soon as the mode
        request is bench). Re-arming takes a fresh ARM edge: the level the
        commander still holds makes none. No-op while benched."""
        if not self.armed:
            return
        self.armed = False
        self.holding = False
        self.result = ArmResult.DISARMED_FALL

    def tether_run(self) -> None:
        """The tethered CLI's `run` (firmware cli.cpp cmdMode): arms as an
        ARM edge does, fresh watchdog, with no frame and no edge -- so a
        commander's ARM level does not change. Refused (and recorded) without
        a calibration, like an edge. No-op while armed."""
        if self.armed:
            return
        if not self.arm_allowed:
            self.result = ArmResult.REFUSED_NO_CAL
            return
        self.result = ArmResult.ACCEPTED
        self.armed = True
        self.dog = Watchdog()
        self.holding = False

    def diag(self) -> int:
        """The bench diagnostic byte the robot would beacon right now.

        `arm_allowed` IS the firmware's g_cal_from_nvs: same gate, same bit.
        """
        return pack_diag(self.armed, self.arm_allowed, self.result)

    def state(self, now_ms: float) -> LinkState:
        return self.dog.state(now_ms) if self.armed else LinkState.BENCH

    def command(self, now_ms: float) -> tuple:
        return self.dog.command(now_ms) if self.armed else (0.0, 0.0)

    def command_ext(self, now_ms: float) -> tuple:
        return (self.dog.command_ext(now_ms) if self.armed
                else (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0))

    def torque_on(self, now_ms: float) -> bool:
        # Benched, torque is off except after a soft operator stop, which
        # freezes the joints where they were and holds them. A home ends
        # released (cli.cpp homeVerify). The link commands nothing.
        if not self.armed:
            return self.holding
        return self.state(now_ms) not in (LinkState.RELAX, LinkState.ESTOP,
                                          LinkState.BENCH)

    def seq_echo(self, now_ms: float) -> int:
        """What belongs in a telemetry frame's seq_echo field right now.

        One place decides which field the diag byte rides in, so a twin
        cannot drift from the firmware (wifi_link.cpp does the same thing).
        """
        return (self.diag() if self.state(now_ms) is LinkState.BENCH
                else self.last_seq)

    @property
    def last_seq(self) -> int:
        return self.dog.last_seq
