"""Command sources: the three things allowed to steer the robot.

All of them live laptop-side and emit the same (vx, wz, flags, ext) tuple, so
the robot only ever learns one wire format (link/protocol.py) no matter who is
driving. `ext` is a dict of the extended channels (EXT_KEYS: vy, crouch, lift,
foot_dx, foot_dz), possibly empty; a key left out rides at its trained
default, and encode_command(..., **ext) picks the 14 B or 24 B frame. Adding a fourth commander is a class here, not a firmware change.

  script  -- time-scripted sequences, the on-hardware twin of
             sim/eval_commands.py, so a real run and a sim eval are the same
             shape of test.
  gamepad -- sticks, with a held dead-man. Hand-driving.
  goal    -- proportional goal-seeker; the seam the goal-conditioning layer
             plugs into. SIM-ONLY today (see GoalSource).
"""
import math

from protocol import (FLAG_ENABLE, FLAG_ESTOP, V_BACK_MAX, V_BACK_MIN,
                      V_FWD_MAX, V_FWD_MIN, VY_MAX, VY_MIN, W_MAX)

# Sticks rest noisily around zero; below this the axis reads as "let go".
STICK_DEADZONE = 0.15


class CommandSource:
    """Emit (vx m/s, wz rad/s, flags, ext) for wall-clock time t (seconds).

    `ext` is a dict keyed by EXT_KEYS (empty when no extended channel is
    asked for)."""

    name = "base"

    def poll(self, t: float) -> tuple:
        raise NotImplementedError

    def close(self):
        pass


def stick_to_speed(axis: float) -> float:
    """Map a [-1,1] stick axis (+ = forward) onto the *trained* speed band.

    The naive `vx = axis * V_FWD_MAX` is wrong on this plant: the policy was
    trained on a stand (0,0) or a walk inside a band -- forward
    [V_FWD_MIN, V_FWD_MAX], backward [-V_BACK_MAX, -V_BACK_MIN]
    (protocol.py, generated from the deployed run) -- so the hole under a
    band's minimum is not a slow walk. A stick at 20 % would ask for a speed
    the policy has never once been rewarded for tracking, and the behavior
    there is undefined rather than merely slow.

    So: dead zone snaps to a stand, and everything above it is remapped onto
    the band of the stick's direction -- the stick's full travel buys real,
    trained speeds, and full deflection is the trained maximum. A direction
    whose band was never trained (V_BACK_MAX == 0) stays a stand.
    """
    lo, hi = (V_FWD_MIN, V_FWD_MAX) if axis > 0.0 else (V_BACK_MIN, V_BACK_MAX)
    return _stick_to_band(axis, lo, hi)


def stick_to_lateral(axis: float) -> float:
    """Map a [-1,1] stick axis onto the trained sidestep band, sign kept.

    Same reasoning as stick_to_speed: |vy| under VY_MIN is a hole the robot
    snaps to zero, so a light push past the dead zone must already ask for
    VY_MIN, and full deflection is VY_MAX. No sidestep band trained
    (VY_MAX == 0): a stand.
    """
    return _stick_to_band(axis, VY_MIN, VY_MAX)


def _stick_to_band(axis: float, lo: float, hi: float) -> float:
    """Dead zone -> 0; past it, the travel maps linearly onto [lo, hi]."""
    mag = abs(axis)
    if mag < STICK_DEADZONE or hi <= 0.0:
        return 0.0
    frac = (mag - STICK_DEADZONE) / (1.0 - STICK_DEADZONE)
    return math.copysign(lo + frac * (hi - lo), axis)


# -- scripted --------------------------------------------------------------
def _stand(t):
    return 0.0, 0.0


def _walk(t):
    return 0.6, 0.0


def _dash_stop(t):
    # eval_commands.scen_dash_stop keyed on x >= 2 m; we have no odometry off
    # the robot, so the hardware twin keys on time instead.
    return (min(0.8, V_FWD_MAX), 0.0) if t < 4.0 else (0.0, 0.0)   # 0.8 = the referee's dash


def _line_1m(t):
    # eval_precision.scen_line_1m: 1 s settle, 0.4 m/s until x crosses 1 m.
    # Keyed on time like dash_stop; 2.73 s is loco_v14turn_s128's referee
    # mean time_to_1m (sim/runs/loco_v14turn_s128/scorecard.json), NOT a
    # hardware measurement -- tape the floor and correct it.
    if t < 1.0:
        return 0.0, 0.0
    return (0.4, 0.0) if t < 1.0 + 2.73 else (0.0, 0.0)


def _turn(t):
    return (0.4, 0.5) if t % 6.0 < 3.0 else (0.4, -0.5)


def _pivot(t):
    return (0.0, 0.5) if t % 6.0 < 3.0 else (0.0, -0.5)


def _square(t):
    # 3 s straight, then a ~90 deg pivot at 0.8 rad/s (1.96 s), repeat.
    leg = 3.0 + math.pi / 2 / 0.8
    return (0.5, 0.0) if t % leg < 3.0 else (0.0, 0.8)


def _rom_feet(t):
    """Policy-driven foot range-of-motion, through the TRAINED foot-target
    channels (2026-08-31): each foot in turn -- target forward, target back,
    down to rest. These are cm-scale offsets (traj_radius draws +-5 cm); a
    90-degree leg swing is bench `pose` territory, not the policy's.

    Dict scripts carry any subset of the 7 ext_cmd channels; omitted keys
    ride at their trained defaults. lift: -1 = left foot, +1 = right."""
    def leg(lift, tl):
        if tl < 3.0:
            return dict(lift=lift, foot_dx=+0.04)
        if tl < 6.0:
            return dict(lift=lift, foot_dx=-0.04)
        return {}
    if t < 2.0:
        return {}
    if t < 8.0:
        return leg(-1.0, t - 2.0)      # left foot fwd, back
    if t < 10.0:
        return {}
    if t < 16.0:
        return leg(+1.0, t - 10.0)     # right foot fwd, back
    return {}


def _march(t):
    """Knee-high march in place: the lift channel alternates on a 1.5 s
    cadence with a raised swing target, the trained march command shape
    (walker_env traj_on == 4)."""
    import math as _m
    if t < 2.0:
        return {}
    th = 2 * _m.pi * (t - 2.0) / 1.5
    left = _m.sin(th) > 0
    return dict(lift=-1.0 if left else 1.0,
                foot_dz=0.04 * abs(_m.sin(th)))


# -- march in place at the trained gait clock -----------------------------------------
# The trained march (env_mjx traj_on == 4, --march-mix) is the lift channel c4
# alternating ON THE GAIT CLOCK -- c4 = -1 (left) while sin(phase) >= 0, +1 while
# it is < 0 -- with c6 = dz * |sin(phase)|. A plain stand holds the clock at the
# stand phase pi/2 (kClockStandCoast), and the clock runs from there the tick a
# lift is commanded, so the script's own time reproduces the clock: phase(t) =
# pi/2 + 2 pi f t. The march therefore starts half-way through a LEFT swing (pi/2
# -> pi, a quarter cycle) and every later swing is a full half cycle, R first:
# n full swings end at phase pi + n pi, on a zero crossing, and the stand follows.
# The script is open loop: it assumes the firmware clock runs at `hz` (the
# deployed obs::kGaitFreqHz; 0.75 for the slow-gait line) and starts when it
# does, so a policy that has seen c4 move holds the same phase the command does.
MARCH_HZ = 0.75      # the slow-gait line's trained clock (gait_freq_range 0.7,0.8 -> 0.75)
MARCH_DZ = 0.02      # c6 peak, m (the link clamps c6 to FOOT_D_MAX = 5 cm); the recipes' --march-lift 0.08
MARCH_T0 = 2.0       # s of stand before the march


def march_swings_s(n, hz=MARCH_HZ):
    """Duration of n full swings plus the half-way first one, s."""
    return (0.25 + 0.5 * n) / hz


def march_cmd(tm, hz=MARCH_HZ, dz=MARCH_DZ):
    """The march command tm seconds after it started: (lift, foot_dz)."""
    th = math.pi / 2 + 2 * math.pi * hz * tm
    return (-1.0 if math.sin(th) >= 0 else 1.0), dz * abs(math.sin(th))


def _march_n(n, hz=MARCH_HZ, dz=MARCH_DZ):
    def script(t):
        tm = t - MARCH_T0
        if tm < 0.0 or tm >= march_swings_s(n, hz) - 1e-9:
            return {}
        lift, foot_dz = march_cmd(tm, hz, dz)
        return dict(lift=lift, foot_dz=foot_dz)
    return script


EXT_KEYS = ("vy", "crouch", "lift", "foot_dx", "foot_dz")

# Which referee scenario grades each script's skill. arm_script's hardware
# preflight looks up the DEPLOYED run's row before arming: on 2026-08-31 a
# crouch was commanded on the standing robot while the scorecard already
# said squat_reps 0/8 -- the robot ignored it and fell. The scorecard is
# the record of what the deployed policy can do; consult it by machine,
# not by memory. Unmapped scripts skip the check.
SCRIPT_SCENARIO = {
    "walk": "line_1m",
    "line_1m": "line_1m",
    "stride1": "line_1m",
    "stride1_03e": "line_1m",
    "stride1_02s": "line_1m",
    "steps5_02s": "line_1m",
    "back3_02s": "line_1m",
    "dash_stop": "speed_ladder",
    "turn": "turn_180",
    "pivot": "turn_180",
    "square": "square_return",
    "crouch1": "squat_reps",
    "sidestep1": "sidestep_L",
    "march": "metronome",
    "march5": "march_10s",
    "stand": "stand_10s",
}

def _stride1(t):
    # ONE gait-clock cycle of walk (the deployed clock runs 1.5 Hz fixed;
    # clock_stand_freeze holds phase outside the window), stand either side.
    return (0.6, 0.0) if 2.0 <= t < 2.0 + 1.0 / 1.5 else (0.0, 0.0)


def _stride1_03e(t):
    # One stride at 0.3 m/s on the 1.5 Hz clock, ending EARLY: 0.61 s instead of one cycle
    # (0.667 s). A command that ends past the stand phase lets the clock coast a whole extra
    # cycle under cmd 0, and the leg makes a swing the sim never makes (2026-11-06 flight
    # record: ~33 ms late, a third swing, a flail trip). Sim, 8 seeds: ending 40 ms early
    # 0/8 trips, 20 ms late 8/8; 57 ms early leaves margin. Above the 0.75 Hz policies'
    # band (the robot clamps it to their maximum): those use the *_02s scripts.
    return (0.3, 0.0) if 2.0 <= t < 2.61 else (0.0, 0.0)


# The slow-gait scripts, for the policies trained on the 0.75 Hz clock (gait_freq_range
# 0.7-0.8; forward band 0.05-0.24 m/s): 1.333 s per gait cycle at 0.2 m/s, stand either
# side. Each command ends SLOW_END_EARLY_S before its cycle boundary, the lesson of
# stride1_03e (a late end coasts the clock through an extra swing).
SLOW_GAIT_HZ = 0.75
SLOW_END_EARLY_S = 0.05


def _slow_steps(vx, cycles):
    def script(t):
        end = 2.0 + cycles / SLOW_GAIT_HZ - SLOW_END_EARLY_S
        return (vx, 0.0) if 2.0 <= t < end else (0.0, 0.0)
    return script


def _crouch1(t):
    # One crouch cycle through the trained crouch channel (cmd[3] drawn
    # 0.7-1.0 in training): ramp down, hold, ramp back up. Ramps rather
    # than steps -- training resamples the command, it never sees jumps
    # mid-episode... but a slow ramp is inside the distribution everywhere.
    if t < 2.0:
        return dict(crouch=1.0)
    if t < 4.0:
        return dict(crouch=1.0 - 0.3 * (t - 2.0) / 2.0)
    if t < 6.0:
        return dict(crouch=0.7)
    if t < 8.0:
        return dict(crouch=0.7 + 0.3 * (t - 6.0) / 2.0)
    return dict(crouch=1.0)


def _sidestep1(t):
    # ONE gait-clock cycle of leftward sidestep (vy +0.2 = scen_sidestep L,
    # the deployed line's strongest referee skill: 8/8).
    if 2.0 <= t < 2.0 + 1.0 / 1.5:
        return dict(vy=0.2)
    return {}


SCRIPTS = {
    "stand": _stand,
    "stride1": _stride1,
    "stride1_03e": _stride1_03e,
    # one stride (a step per foot, one cycle), five steps (2.5 cycles), three steps back
    # (1.5 cycles), all at 0.2 m/s on the 0.75 Hz clock
    "stride1_02s": _slow_steps(0.2, 1.0),
    "steps5_02s": _slow_steps(0.2, 2.5),
    "back3_02s": _slow_steps(-0.2, 1.5),
    "sidestep1": _sidestep1,
    "crouch1": _crouch1,
    "rom_feet": _rom_feet,
    "march": _march,
    "march5": _march_n(5),
    "walk": _walk,
    "dash_stop": _dash_stop,
    "line_1m": _line_1m,
    "turn": _turn,
    "pivot": _pivot,
    "square": _square,
}


class ScriptSource(CommandSource):
    def __init__(self, script: str, duration: float | None = None):
        if script not in SCRIPTS:
            raise ValueError(f"unknown script {script!r}; "
                             f"have {sorted(SCRIPTS)}")
        self.name = f"script:{script}"
        self._fn = SCRIPTS[script]
        self._duration = duration

    def poll(self, t):
        if self._duration is not None and t >= self._duration:
            return 0.0, 0.0, 0, {}    # disabled -> robot stands
        out = self._fn(t)
        if isinstance(out, dict):
            # dict scripts: any subset of the 7 ext_cmd channels
            ext = {k: out[k] for k in EXT_KEYS if k in out}
            return out.get("vx", 0.0), out.get("wz", 0.0), FLAG_ENABLE, ext
        v, w = out
        return v, w, FLAG_ENABLE, {}


# -- gamepad ---------------------------------------------------------------
class GamepadSource(CommandSource):
    """Sticks via pygame, with a held dead-man.

    Dead-man is held-to-enable rather than toggled: letting go of the pad --
    or dropping it -- must stop the robot, and a toggle fails that test.
    """

    name = "gamepad"

    # Xbox/PS layout under SDL2.
    AX_LAT = 0          # left stick X (left is negative; left = +vy)
    AX_FWD = 1          # left stick Y (up is negative)
    AX_YAW = 2          # right stick X
    BTN_DEADMAN = 5     # right shoulder
    BTN_ESTOP = 1       # B / circle

    def __init__(self, index: int = 0):
        try:
            import pygame
        except ImportError as e:
            raise SystemExit(
                "gamepad source needs pygame: pip install pygame") from e
        self._pygame = pygame
        pygame.init()
        pygame.joystick.init()
        if pygame.joystick.get_count() <= index:
            raise SystemExit(f"no gamepad at index {index} "
                             f"({pygame.joystick.get_count()} connected)")
        self._js = pygame.joystick.Joystick(index)
        self._js.init()
        self.name = f"gamepad:{self._js.get_name()}"

    def poll(self, t):
        self._pygame.event.pump()
        if self._js.get_button(self.BTN_ESTOP):
            return 0.0, 0.0, FLAG_ESTOP, {}
        if not self._js.get_button(self.BTN_DEADMAN):
            return 0.0, 0.0, 0, {}
        vx = stick_to_speed(-self._js.get_axis(self.AX_FWD))
        yaw = self._js.get_axis(self.AX_YAW)
        # Yaw has no training hole -- any |wz| <= 1.0 is in-distribution -- so
        # it gets a plain dead zone and a linear map, unlike stick_to_speed.
        wz = 0.0 if abs(yaw) < STICK_DEADZONE else -yaw * W_MAX
        # Lateral: mapped onto the trained sidestep band like the forward axis
        # (the robot snaps |vy| < VY_MIN to a stand). Left is +vy (as is left
        # for +wz), so the sign flips like yaw's.
        vy = stick_to_lateral(-self._js.get_axis(self.AX_LAT))
        return vx, wz, FLAG_ENABLE, ({"vy": vy} if vy else {})

    def close(self):
        self._pygame.quit()


# -- goal-seeking ----------------------------------------------------------
# Goal-seeker gains. These aim at the MIDDLE of the trained command
# distribution, not its edges, and that is the whole trick -- see the class
# docstring. Cruise is mid-band; yaw is capped below cmd_w_range's 1.0.
V_CRUISE = 0.6
W_GOAL_MAX = 0.8
FACE_FIRST_RAD = 1.2


class GoalSource(CommandSource):
    """Proportional goal-seeker: arc toward the goal, pivot only if lost.

    This is the seam the goal-conditioning work plugs into -- swap this
    controller for a learned policy and nothing else in the stack moves.

    **Aim at the middle of the trained distribution, not its edge.** The
    obvious controller (high yaw gain, turn-to-face, then sprint at V_FWD_MAX)
    falls over, and measurably so: it asks for pivots at wz=1.0, which is the
    exact upper bound of walker_env's cmd_w_range and a regime eval_commands
    only ever validates at +-0.5. Meanwhile walking-while-turning is the
    best-trained behavior there is -- 60 % of walker_env's moving commands
    pair a v with a w. So: arc toward the goal by default, cruise at a
    mid-band 0.6 m/s rather than the 1.0 m/s ceiling, cap yaw at 0.8, and
    pivot in place only when the goal is really behind you (> ~70 deg).
    Being in-distribution beats being fast.

    SIM-ONLY until the robot reports its own pose. pose_fn wants world
    (x, y, yaw); MuJoCo hands that over for free, but the robot sends none.
    leg_odom.LegOdom estimates it from the joints, the IMU and the hip load,
    and its `pose` fits here; measured on slow track-player walks only, and
    not wired into the firmware or the link
    (docs/design-v6/2026-12-18-leg-odometry.md).
    """

    name = "goal"

    def __init__(self, goal: tuple, pose_fn, tol: float = 0.25,
                 k_yaw: float = 1.0, face_first_rad: float = FACE_FIRST_RAD,
                 cruise: float = V_CRUISE):
        self.goal = tuple(goal)
        self._pose = pose_fn
        self._tol = tol
        self._k_yaw = k_yaw
        self._face_first = face_first_rad
        self._cruise = min(cruise, V_FWD_MAX)   # the trained maximum, if lower
        self.name = f"goal:({goal[0]:.1f},{goal[1]:.1f})"

    def poll(self, t):
        x, y, yaw = self._pose()
        dx, dy = self.goal[0] - x, self.goal[1] - y
        dist = math.hypot(dx, dy)
        if dist < self._tol:
            return 0.0, 0.0, FLAG_ENABLE, {}  # arrived: stand on the spot
        err = math.atan2(math.sin(math.atan2(dy, dx) - yaw),
                         math.cos(math.atan2(dy, dx) - yaw))
        wz = max(-W_GOAL_MAX, min(W_GOAL_MAX, self._k_yaw * err))
        if abs(err) > self._face_first:
            # Goal is behind us: pivot. Walking a wide arc backwards wastes
            # battery and floor, and this is the one case worth the risk.
            return 0.0, wz, FLAG_ENABLE, {}
        # Ease off near the goal, but never into the untrained (0, V_FWD_MIN) band --
        # clamp_to_envelope would snap that to a stand anyway: stop honestly.
        v = self._cruise if dist > 1.0 else max(V_FWD_MIN,
                                                self._cruise * dist)
        return v, wz, FLAG_ENABLE, {}


class PoseFeed:
    """Ground-truth (x, y, yaw) from a simulator's debug pose socket.

    SIM ONLY, and deliberately not part of the robot protocol: it exists so
    the goal-seeking layer can be built and demonstrated against a real UDP
    link now, with the odometry gap represented by exactly one swappable
    object. When the robot can estimate its own pose, this class is what gets
    replaced -- nothing else in link/ knows the difference.
    """

    def __init__(self, port: int = 4212):
        import socket
        import struct
        self._struct, self._pose = struct, (0.0, 0.0, 0.0)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", port))
        self._sock.setblocking(False)

    def __call__(self):
        while True:                       # drain to the freshest pose
            try:
                buf = self._sock.recv(32)
            except BlockingIOError:
                return self._pose
            if len(buf) == 12:
                self._pose = self._struct.unpack("<3f", buf)

    def close(self):
        self._sock.close()


def build(args, pose_fn=None) -> CommandSource:
    """Construct the source an argparse namespace asks for."""
    if args.source == "script":
        return ScriptSource(args.script, duration=args.duration)
    if args.source == "gamepad":
        return GamepadSource(args.gamepad_index)
    if args.source == "goal":
        if not args.goal:
            raise SystemExit("goal source needs --goal X Y")
        return GoalSource(tuple(args.goal),
                          pose_fn or PoseFeed(getattr(args, "pose_port",
                                                      4212)))
    raise ValueError(f"unknown source {args.source!r}")
