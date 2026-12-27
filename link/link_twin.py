#!/usr/bin/env python3
"""Plant-free twin of the robot's link end: protocol, arm latch, watchdog.

    .venv/bin/python link/link_twin.py [--port 4210] [--tlm-port 4211]

No MuJoCo, no policy: this answers a client exactly as the firmware's link
does -- BENCH until an ARM edge, LIVE/STAND/RELAX/ESTOP from the reference
Watchdog, 10 Hz telemetry -- and prints every state change and command it
would hand the policy. It exists so a commander (link/tui.cpp above all) can
be exercised end to end on a laptop with nothing else running; the full
sim twin with a plant is sim/sil_twin.py, which runs the firmware's own code.

Telemetry is synthetic: vx_est/wz_est echo the applied command, vbat is a
fixed 11.4 V, up_z is 1.0.

A HOME edge runs the firmware's home on the twin's joints, timed as
firmware/main/cli.cpp homeAll and homeVerify time it (HomeSlew): benched,
torque ON, every joint to the home pose (home_pose.h: legs and neck at zero,
arms folded) in one minimum-jerk move as long as the longest move takes at
300 steps/s (2.5..8 s), 700 ms later each hip roll 5 deg out and back
(600 ms moves, 250 ms settles), then DISARMED_HOME and torque released.
The beacon says HOME_PENDING until then, and the pose block and the flight
records carry the slew; the joints rest at the home pose until the next arm
hands them back to the wobble. An arm during the home ends it (the arm's
verdict stands; homeVerify skips the readback); a new HOME restarts it from
where the joints are. tests/test_link_twin_home.py reads the constants off
the firmware's source.

The per-tick line carries the EXTENDED channels too, but only when they are
off their trained defaults -- so the ordinary two-channel trace stays exactly
as it was, and a client that moves a slider (link/gui.cpp) is visibly
different from one that cannot (link/tui.cpp).

Options for tests and launch recipes that drive a commander (the Pi's
bipedd, pi/bipedd) rather than a console. None of them changes what the twin
does without it:

    --bind HOST        the address the command port binds (default every
                       interface; 127.0.0.1 keeps a test off the LAN)
    --ready-file PATH  written once the command port is bound
    --record PATH      one JSON line per datagram received: its arrival time
                       (time.monotonic(), when the loop read it), on Linux the
                       kernel's arrival time too (t_rx), length, bytes and,
                       when it decodes, its fields -- what a test asserts the
                       wire carried
    --power            answer FLAG_PWR with the power block (pack 11.4 V,
                       battguard level 0), as the firmware does; without it
                       the twin sends none, as before
    --leg-odom         a LEG_ODOM=1 image (#88): the leg odometry's pose in a
                       frame of its own behind each beacon. The pose is the
                       applied command, integrated while armed; benched, the
                       twin reads no servos (a board with `rec` off), so it
                       ages. A new epoch per start, `restart` and `stat odom
                       reset`. With --pty the frame goes out only after `stat
                       odom tether on` on the CLI, as on the board
    --control          read commands from stdin, one per line, applied on the
                       next tick: `fall` (the armed loop's fall latch trips),
                       `batt N` (battguard level 0-3), `pack MV` (the INA219's
                       pack_mv; 0 = no reading), `servo_err MASK`, `cal 0|1`
                       (arming refused or allowed), `silence S` (out of reach
                       for S seconds: frames dropped, no beacon), `mute S`
                       (a one-way link for S seconds: frames arrive and act,
                       no beacon goes out; `mute 0` ends it), `restart`
                       (a reboot: benched, no verdict, and it forgets its
                       commander until the next frame), `run` (the tethered
                       CLI's `run`: arms with no ARM edge)
    --state-log PATH   one JSON line per change of the link state or of the
                       torque: its time (time.monotonic()), the state's name
                       and torque on/off -- what the robot did while it sent
                       no beacon (out of reach, or no commander)
    --pty PATH         the board's UART0 instead of UDP (issue #395): a
                       pseudo-terminal whose device PATH links to, carrying
                       what the firmware's link task does -- command frames
                       split from CLI lines by the firmware's rule
                       (framing.h: 14 B when those bytes decode, else 24 B),
                       the classic 31 B beacon while armed until a commander
                       frame arrives, then that commander's beacon in every
                       mode with the blocks it asked for. Text shares the
                       wire, as on the board: a boot banner at start and
                       after `restart`, "? (try `help`)" for every CLI line,
                       and `say TEXT` (with --control) writes TEXT as a line.
                       Each CLI line goes into --record as {"t", "cli"}. The
                       CLI here is a STAND-IN, not the firmware's: it knows
                       `tether`, which answers one line saying whether UART0
                       has a commander and how many frames came (the real
                       `tether` says more), and the firmware's `rec` (below),
                       and answers every other line as an unknown one
    --flight HOST:PORT the board's flight recorder (firmware/main/flight_rec.h,
                       robo-control#134), sending there: real packets in the
                       firmware's wire format (tools/flightrec.py, which the
                       firmware's encoder is tested against byte for byte) --
                       a ctrl tick record every control tick while armed, an
                       idle one at 10 Hz while benched, a hello every second,
                       link-state events, a fresh boot_id per start and per
                       `restart`. Each tick carries the twin's state: link
                       state, torque, command, pack voltage, battguard level,
                       and the 17 joints at the wobble the pose beacon sends.
                       Off without it. With --pty, `rec <a.b.c.d>[:port]`,
                       `rec on|off|idle <hz>|status` typed on the stand-in CLI
                       do what the firmware's do (default port 4220), and each
                       CLI line and reply is a cmd/out event
    --flight-log PATH  each flight record sent, one hex line: what a test
                       compares the receiver's bytes with
"""
import argparse
import json
import math
import os
import select
import signal
import socket
import struct
import sys
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from protocol import (CMD_LEN, CMD_LEN_EXT, CMD_PORT, FLAG_HOME,  # noqa
                      NUM_JOINTS, TLM_PORT, ArmResult, LegPose, LinkState, Power, ProtocolError,
                      Supervisor, Telemetry, decode_command, diag_reason,
                      encode_leg_pose, encode_telemetry)

# What a board says on UART0 when it boots (the ROM, then the firmware), and the
# CLI's answer to a line it does not know: text the beacons share the wire with.
BOOT_TEXT = (b"ets Jun  8 2016 00:22:57\r\n\r\nrst:0x1 (POWERON_RESET),boot:0x13\r\n"
             b"I (312) bimo: link twin on a pty\r\nbimo ready -- `help` for commands\r\n")
CLI_REPLY = b"? (try `help`)\r\n"
MAX_CLI_LINE = 192                     # linkproto::kMaxCliLine


def _cli_reply(line, commander, frames):
    """The stand-in CLI's answer to one line (--pty): `tether`, else unknown."""
    if line.strip() == b"tether":
        return (f"tether: commander {'yes' if commander else 'no'}, "
                f"frames {frames}\r\n").encode()
    return CLI_REPLY


def _joint_wobble(ph):
    """The twin's joint angles (rad, bus order) at `ph` seconds since it
    started: a slow, deterministic wobble. No plant here, but a client in
    mirror mode should see something MOVE, or it cannot tell a working pose
    feed from ten zeros. The flight records carry the same angles."""
    return tuple(0.3 * math.sin(ph + 0.6 * i) for i in range(NUM_JOINTS))


# obs/bus_map.h kBusServoId: the servo ID of each bus joint, for the hello.
BUS_SERVO_ID = (52, 6, 7, 8, 51, 2, 3, 4, 10, 9, 11, 12, 13, 14, 15, 16, 17)
_LINK_STATES = list(LinkState)       # the wire encoding (linkproto::LinkState), as in the beacon
FLIGHT_FW = "link_twin"              # the hello's firmware version string
FLIGHT_IDLE_HZ = 10                  # flight_rec.cpp's default `rec idle` rate
ZERO_STEPS = 2048                    # the twin's calibration: every joint fitted, dir +1, zero 2048
STEPS_PER_REV = 4096

# The home (firmware/main/cli.cpp homeAll + homeVerify, home_pose.h). Bus order.
HOME_DEG = (0.0,) * 13 + (-15.0, -100.0, -15.0, -100.0)   # home_pose.h kHomeDeg: arms folded
HOME_STEPS_PER_SEC = 300             # cli.cpp kHomeStepsPerSec: the longest move's rate
HOME_MIN_MS, HOME_MAX_MS = 2500, 8000  # homeAll's clamp on the move's duration
HOME_SETTLE_MS = 700                 # homeAll: the slew deadline is the move + this
HOME_WIGGLE_DEG = 5.0                # kHomeWiggleDeg: each hip roll out and back (play take-up)
HOME_WIGGLE_MS = 600                 # kHomeWiggleMs, per move
HOME_WIGGLE_SETTLE_MS = 250          # kHomeWiggleSettleMs, after each
BUS_R_ROLL, BUS_L_ROLL = 0, 4        # obs/bus_map.h: R_hip_roll, L_hip_roll


def _to_steps(a):
    """A joint angle (rad) as the twin's servo ticks (dir +1, zero 2048)."""
    return ZERO_STEPS + round(a * STEPS_PER_REV / (2.0 * math.pi))


def _to_rad(s):
    return (s - ZERO_STEPS) * 2.0 * math.pi / STEPS_PER_REV


def _min_jerk(x):
    """cli.cpp's smooth streamer: the quintic minimum-jerk s(t), t in [0, 1]."""
    x = min(1.0, max(0.0, x))
    return x * x * x * (10.0 + x * (-15.0 + 6.0 * x))


class HomeSlew:
    """The firmware's home, timed as the robot times it (cli.cpp homeAll and
    homeVerify), from the joints where they are (`start`, rad, bus order) at
    `t_ms`:

      * every joint to the home pose (home_pose.h: legs and neck at zero, the
        arms folded) in one minimum-jerk move whose length is the longest
        move at 300 steps/s, clamped to 2.5..8 s;
      * 700 ms after the move ends, the hip-roll play take-up: the left roll
        5 deg out and back, then the right, each a 600 ms move + 250 ms settle;
      * then the readback (every joint is where it was sent: the twin has no
        load to miss it by) and torque RELEASED.

    The beacon says HOME_PENDING with torque on until `done_ms`, then
    DISARMED_HOME with torque off."""

    def __init__(self, t_ms, start):
        tgt = [_to_steps(math.radians(d)) for d in HOME_DEG]
        cur = [_to_steps(a) for a in start]
        worst = max(abs(c - g) for c, g in zip(cur, tgt))
        self.move_ms = min(HOME_MAX_MS, max(HOME_MIN_MS, worst * 1000 // HOME_STEPS_PER_SEC))
        self.worst = worst
        # (start ms, duration ms, from steps, to steps): the move, then the four wiggles.
        self.moves = [(t_ms, self.move_ms, cur, tgt)]
        t = t_ms + self.move_ms + HOME_SETTLE_MS
        ticks = int(HOME_WIGGLE_DEG * STEPS_PER_REV / 360.0 + 0.5)   # homeVerify's rounding: 57
        prev = tgt
        for b, sign in ((BUS_L_ROLL, 1), (BUS_L_ROLL, 0), (BUS_R_ROLL, -1), (BUS_R_ROLL, 0)):
            to = list(tgt)
            to[b] += sign * ticks
            self.moves.append((t, HOME_WIGGLE_MS, prev, to))
            prev = to
            t += HOME_WIGGLE_MS + HOME_WIGGLE_SETTLE_MS
        self.done_ms = t
        self.final = tuple(_to_rad(s) for s in tgt)

    def angles(self, t_ms):
        """The joints (rad, bus order) at `t_ms`: whole servo steps, as a readback gives."""
        t0, dur, a, b = self.moves[0]
        for m in self.moves:
            if t_ms >= m[0]:
                t0, dur, a, b = m
        s = _min_jerk((t_ms - t0) / dur)
        return tuple(_to_rad(round(x + (y - x) * s)) for x, y in zip(a, b))


def _flightrec():
    """tools/flightrec.py, the wire format's Python side (stdlib only)."""
    tools = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools")
    if tools not in sys.path:
        sys.path.append(tools)
    import flightrec
    return flightrec


def _parse_dest(text, default_port):
    """`a.b.c.d[:port]` -> (host, port), or None when it is not one (the
    firmware's `rec` parses the same)."""
    host, _, port = text.partition(":")
    parts = host.split(".")
    try:
        if len(parts) != 4 or not all(0 <= int(p) <= 255 for p in parts):
            return None
        port = int(port) if port else default_port
    except ValueError:
        return None
    if not 0 < port <= 65535:
        return None
    return host, port


class FlightRecorder:
    """The board's flight recorder (firmware/main/flight_rec.h), played by the
    twin: real packets in the firmware's wire format, encoded by
    tools/flightrec.py -- the encoder firmware/host/test_flightrec.cpp holds
    the firmware's own to, byte for byte -- and sent over UDP to `dest`.

    What goes out is what the board's recorder sends in the same state: armed
    (any state but BENCH), a ctrl TICK every control tick, and a LINK_STATE
    event when the reported state changes; benched, an idle TICK at 10 Hz
    (`rec idle`'s default); a HELLO every second; with --pty, a CMD event per
    CLI line and an OUT event per line printed; REC events from `rec`. One
    seq counter per boot, a random boot_id per twin start (and per `restart`),
    t_boot_us from the boot, t_utc_us from the host clock (a twin is always
    synced). Out of reach (`silence`) or muted, packets are dropped and
    counted in drop_net, as the board's are with no Wi-Fi.

    Each tick carries the twin's state: the link state, torque, the fall
    latch, the applied command, the pack voltage and battguard level, and all
    17 joints with PRESENT position = the twin's joints (the wobble, or a
    home's slew and rest: the angles its pose beacon sends), FB_OK, and
    while torque is on the same steps as the goal
    written. No IMU: the IMU block stays invalid."""

    def __init__(self, dest=None, log=None, t0=None):
        self.F = _flightrec()
        self.t0 = time.monotonic() if t0 is None else t0   # the twin's start: the wobble's phase origin
        self.dest = dest                 # (host, port), or None: no collector address
        self.enabled = dest is not None
        self.idle_hz = FLIGHT_IDLE_HZ
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.log = open(log, "a") if log else None
        self.boot(self.t0)

    def boot(self, t=None):
        """A (re)boot at time.monotonic() `t` (default now): a new boot_id,
        every counter from zero."""
        self.boot_id = int.from_bytes(os.urandom(4), "little") or 1
        self.t_boot = time.monotonic() if t is None else t
        self.seq = self.sent = self.drop_net = 0
        self.house_ticks = 0              # the idle records' own tick counter
        self.next_hello = 0.0
        self.next_idle = 0.0
        self.last_link_state = None

    def _send(self, encode, body, t, offline):
        if not self.enabled:
            return
        h = {"boot_id": self.boot_id, "seq": self.seq,
             "t_boot_us": max(0, int((t - self.t_boot) * 1e6)),
             "t_utc_us": int((time.time() - (time.monotonic() - t)) * 1e6),
             "drop_net": self.drop_net}
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        pkt = encode(h, body)
        if offline:
            self.drop_net += 1
            return
        # SIGTERM held across the send and its log line, so the --flight-log always matches the wire.
        held = signal.pthread_sigmask(signal.SIG_BLOCK, {signal.SIGTERM})
        try:
            try:
                self.sock.sendto(pkt, self.dest)
            except OSError:
                self.drop_net += 1
                return
            self.sent += 1
            if self.log:
                self.log.write(pkt.hex() + "\n")
                self.log.flush()
        finally:
            signal.pthread_sigmask(signal.SIG_SETMASK, held)

    def event(self, code, text="", a=0, b=0, src=0, offline=False, t=None):
        self._send(self.F.encode_event, {"code": code, "src": src, "text": text, "a": a, "b": b},
                   time.monotonic() if t is None else t, offline)

    def tick(self, t, *, tick, state, torque, cmd, pack_mv, batt, arm_allowed, offline, joints=None):
        """One control tick of the twin at time.monotonic() `t`; `joints` (rad, bus order) are
        where the twin's joints are (default: the wobble)."""
        if not self.enabled:
            return
        F = self.F
        if t >= self.next_hello:
            self.next_hello = t + 1.0
            self._send(F.encode_hello, {
                "fw": FLIGHT_FW, "utc_synced": 1, "enabled": 1, "idle_hz": self.idle_hz,
                "cal_ok": 1 if arm_allowed else 0, "produced": self.seq, "sent": self.sent,
                "drop_net": self.drop_net, "ctrl_ticks": tick,
                "uptime_ms": int((t - self.t_boot) * 1000) & 0xFFFFFFFF,
                "id": list(BUS_SERVO_ID), "fitted": [1] * NUM_JOINTS, "dir": [1] * NUM_JOINTS,
                "zero": [ZERO_STEPS] * NUM_JOINTS}, t, offline)
        armed = state is not LinkState.BENCH
        if not armed:
            if self.idle_hz <= 0 or t < self.next_idle:
                return
            self.next_idle = t + 1.0 / self.idle_hz
        link_state = _LINK_STATES.index(state)
        steps = [_to_steps(a) for a in (_joint_wobble(t - self.t0) if joints is None else joints)]
        joints = []
        for b, pos in enumerate(steps):
            j = {"bus": b, "flags": F.JF_FB_OK, "pos": pos,
                 "voltage_dv": min(255, pack_mv // 100)}
            if armed and torque:
                j.update(flags=F.JF_FB_OK | F.JF_GOAL_VALID | F.JF_WRITTEN | F.JF_NOM_VALID
                         | F.JF_DRIVEN, goal=pos, nominal=pos)
            joints.append(j)
        flags = F.TF_FB_READ
        if armed:
            if torque:
                flags |= F.TF_TORQUE | F.TF_WROTE
            if state is LinkState.FALLEN:
                flags |= F.TF_FALLEN
            source, n = F.SRC_CTRL, tick
        else:
            self.house_ticks += 1
            source, n = F.SRC_BENCH_IDLE, self.house_ticks
        self._send(F.encode_tick, {
            "source": source, "flags": flags, "link_state": link_state, "tick": n,
            "joints": joints,
            "ctrl": {"cmd": list(cmd), "vbat_mv": pack_mv, "batt": batt & 0xFF}}, t, offline)
        if armed and link_state != self.last_link_state:
            self.event(F.EV_LINK_STATE, a=-1 if self.last_link_state is None else self.last_link_state,
                       b=link_state, src=1, offline=offline, t=t)
            self.last_link_state = link_state

    def cli(self, line):
        """The firmware's `rec` command (cli.cpp cmdRec) on the stand-in CLI:
        the reply, or None for a line that is not `rec`."""
        words = line.split()
        if not words or words[0] != "rec":
            return None
        F = self.F
        if words[1:2] == ["off"]:
            self.event(F.EV_REC, "rec off")
            self.enabled = False
            return "rec: off"
        if words[1:2] == ["on"]:
            if self.dest is None:
                return "rec: no collector address yet -- `rec <ip>[:port]`"
            self.enabled = True
            self.event(F.EV_REC, "rec on")
            return "rec: on"
        if len(words) >= 3 and words[1] == "idle":
            try:
                self.idle_hz = max(0, min(255, int(words[2])))
            except ValueError:
                pass
            return f"rec: idle sample {self.idle_hz} Hz while benched and not streaming"
        if len(words) >= 2 and words[1] != "status":
            dest = _parse_dest(words[1], F.DEFAULT_PORT)
            if dest is None:
                return "usage: rec [status] | rec <a.b.c.d>[:port] | rec on | rec off | rec idle <hz>"
            self.dest, self.enabled = dest, True
            self.event(F.EV_REC, f"rec -> {dest[0]}:{dest[1]}")
            return f"rec: on -> {dest[0]}:{dest[1]}"
        host, port = self.dest or ("0.0.0.0", F.DEFAULT_PORT)
        return (f"rec {'ON' if self.enabled else 'off'} -> {host}:{port}  wifi up  utc synced  "
                f"boot {self.boot_id:08x}")

    def close(self):
        self.sock.close()
        if self.log:
            self.log.close()


def _decodes(buf):
    try:
        decode_command(bytes(buf))
        return True
    except ProtocolError:
        return False


class StreamDemux:
    """firmware/components/linkproto's Demux (framing.cpp), byte for byte in
    behaviour: at the start of a line "BM" begins a command frame, which is
    14 B when those 14 bytes decode and 24 B otherwise; anything else is a CLI
    line, ended by CR or LF. feed() returns ("frame", bytes) and ("line",
    bytes) items in order."""

    def __init__(self):
        self.buf = bytearray()
        self.in_frame = False

    def feed(self, data):
        out = []
        for b in data:
            if self.in_frame:
                self.buf.append(b)
                n = len(self.buf)
                if (n == CMD_LEN and _decodes(self.buf)) or n == CMD_LEN_EXT:
                    out.append(("frame", bytes(self.buf)))
                    self.buf.clear()
                    self.in_frame = False
                continue
            if not self.buf and b == ord("B"):
                self.buf.append(b)
                continue
            if len(self.buf) == 1 and self.buf[0] == ord("B") and b == ord("M"):
                self.buf.append(b)
                self.in_frame = True
                continue
            if b in (10, 13):
                if self.buf:
                    out.append(("line", bytes(self.buf)))
                    self.buf.clear()
                continue
            if len(self.buf) >= MAX_CLI_LINE:
                self.buf.clear()
                out.append(("overflow", b""))
                continue
            self.buf.append(b)
        return out


class LegOdom:
    """--leg-odom: what firmware/main/leg_odom.h puts on the link."""

    def __init__(self, on_wire):
        self.on_wire = on_wire       # the radio: always; UART0: `stat odom tether on`
        self.epoch = int.from_bytes(os.urandom(4), "little")
        self.x = self.y = self.yaw = 0.0
        self.t = None                # of the last reading, time.time(); None = none in this epoch

    def tick(self, cmd, dt=0.02):
        """One armed tick. cmd: Supervisor.command_ext()."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        if self.t is not None:       # the first reading only takes the stance
            self.x += (c * cmd[0] - s * cmd[1]) * dt
            self.y += (s * cmd[0] + c * cmd[1]) * dt
            self.yaw += cmd[2] * dt
        self.t = time.time()

    def frame(self):
        if self.t is None:
            return encode_leg_pose(LegPose(valid=False, epoch=self.epoch))
        return encode_leg_pose(LegPose(True, self.epoch, self.x, self.y, self.yaw, t_us=int(self.t * 1e6),
                                       age_ms=int((time.time() - self.t) * 1e3)))

    def cli(self, line):
        """The firmware's `stat odom ...` that touches the link, or None."""
        words = line.split()
        if words == ["stat", "odom", "reset"]:
            self.epoch = (self.epoch + 1) & 0xFFFFFFFF
            self.x = self.y = self.yaw = 0.0
            self.t = None
            return "leg odom: pose, counters and costs to zero at the next tick"
        if words in (["stat", "odom", "tether", "on"], ["stat", "odom", "tether", "off"]):
            self.on_wire = words[3] == "on"
            return f"leg odom: the pose goes {'to' if self.on_wire else 'no longer to'} the tether's commander"
        return None


class Faults:
    """What `--control` has asked the twin to play. The defaults are the twin
    as it has always been."""

    def __init__(self):
        self.batt = 0                # battguard level in the power block
        self.pack_mv = 11400         # the INA219's pack voltage (vbat's 11.4 V)
        self.servo_err = 0
        self.silent_until = 0.0      # time.monotonic() before which the twin is out of reach
        self.mute_until = 0.0        # ... before which it hears frames but sends no beacon
        self.fall = False            # one-shot: trip the fall latch
        self.restart = False         # one-shot: reboot
        self.arm_allowed = None      # None = unchanged; else the new calibration state
        self.say = []                # --pty: lines to write on the wire
        self.run = False             # one-shot: the tethered `run`

    def apply(self, line):
        """One control line; returns False for one the twin does not know."""
        words = line.split()
        if not words:
            return True
        cmd, args = words[0], words[1:]
        try:
            if cmd == "fall" and not args:
                self.fall = True
            elif cmd == "restart" and not args:
                self.restart = True
            elif cmd == "run" and not args:
                self.run = True
            elif cmd == "batt" and len(args) == 1 and 0 <= int(args[0]) <= 255:
                self.batt = int(args[0])
            elif cmd == "pack" and len(args) == 1 and 0 <= int(args[0]) <= 65535:
                self.pack_mv = int(args[0])
            elif cmd == "servo_err" and len(args) == 1:
                self.servo_err = int(args[0], 0) & 0xFFFFFFFF
            elif cmd == "cal" and args in (["0"], ["1"]):
                self.arm_allowed = args[0] == "1"
            elif cmd == "silence" and len(args) == 1 and float(args[0]) >= 0:
                self.silent_until = time.monotonic() + float(args[0])
            elif cmd == "mute" and len(args) == 1 and float(args[0]) >= 0:
                self.mute_until = time.monotonic() + float(args[0])
            elif cmd == "say" and args:
                self.say.append(" ".join(args))
            else:
                return False
        except ValueError:
            return False
        return True


_TS_LEN = struct.calcsize("@ll")     # Linux's struct timespec: time_t and long, both native longs


def _record(fh, buf, addr, silent, t_rx=None):
    """One JSON line for a received datagram (--record). `silent`: it arrived
    while the twin played out of reach, and was dropped. `t_rx`: the kernel's
    arrival time (SO_TIMESTAMPNS, CLOCK_REALTIME seconds), where the system
    gives one: unlike `t`, which is when this loop read the datagram, it does
    not move when the twin is late, so the gaps between two of them are the
    sender's on loopback."""
    rec = {"t": time.monotonic(), "len": len(buf), "src_port": addr[1],
           "hex": buf.hex(), "silent": silent}
    if t_rx is not None:
        rec["t_rx"] = t_rx
    try:
        p = decode_command(buf)
        rec.update(seq=p.seq, flags=p.flags, vx=p.vx, wz=p.wz, vy=p.vy,
                   crouch=p.crouch, lift=p.lift, foot_dx=p.foot_dx,
                   foot_dz=p.foot_dz)
    except ProtocolError as e:
        rec["error"] = str(e)
    fh.write(json.dumps(rec) + "\n")
    fh.flush()


def _open_pty(path):
    """A pseudo-terminal for --pty: (master fd, slave fd), with `path` a symlink
    to the slave's device. The twin keeps the slave open (a master whose slave
    nobody holds reads EIO) and never reads it: bipedd opens the device."""
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    tmp = path + ".tmp"
    if os.path.lexists(tmp):
        os.unlink(tmp)
    os.symlink(os.ttyname(slave), tmp)
    os.replace(tmp, path)
    return master, slave


def _pty_write(master, data):
    """Onto the wire, or dropped when the reader has let the pty fill: a UART
    with nobody reading loses bytes too."""
    try:
        os.write(master, data)
    except (BlockingIOError, OSError):
        pass


def run(port=CMD_PORT, tlm_port=TLM_PORT, armed=False, arm_allowed=True,
        duration=None, quiet=False, deaf_home=False, bind="0.0.0.0",
        ready_file=None, record=None, power=False, control=False,
        state_log=None, pty=None, flight=None, flight_log=None,
        leg_odom=False):
    rx = None
    master = slave = None
    demux = StreamDemux()
    if pty:
        master, slave = _open_pty(pty)
        _pty_write(master, BOOT_TEXT)
    else:
        rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        rx.bind((bind, port))
        rx.setblocking(False)
    # --record stamps each datagram with the kernel's arrival time where the system has it: Linux's
    # SO_TIMESTAMPNS (Python's socket module does not name it; 35 is the asm-generic value, x86 and
    # ARM included). Refused, the record goes without it.
    ts_opt = None
    if record and rx is not None and sys.platform.startswith("linux"):
        ts_opt = getattr(socket, "SO_TIMESTAMPNS", 35)
        try:
            rx.setsockopt(socket.SOL_SOCKET, ts_opt, 1)
        except OSError:
            ts_opt = None
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rec_fh = open(record, "a") if record else None
    state_fh = open(state_log, "a") if state_log else None
    logged = None                     # (state, torque) last written to --state-log
    faults = Faults()
    control_open = control
    control_buf = b""

    sup = Supervisor(armed=armed, arm_allowed=arm_allowed)
    peer, last_state, last_diag = None, None, None
    last_cmd = (0.0,) * 7
    # Mirror mode: joint angles ride the beacon only for a commander that asks
    # (FLAG_POSE). A level, not an edge -- stop asking and the very next
    # beacon is classic again. See docs/mirror-mode.md.
    want_pose, last_pose = False, None
    want_att, last_att = False, None
    want_pwr = False
    homes_seen = sup.homes
    # The home under way (HomeSlew), and where it left the joints: they rest there,
    # benched and released, until the next arm hands them back to the wobble.
    home, rest = None, None
    pty_frames = 0                    # --pty: valid command frames since boot (`tether`)
    t0 = time.monotonic()
    tick = 0
    # The flight recorder: on with --flight; with --pty there is one to turn on with `rec <ip>`.
    frec = FlightRecorder(flight, flight_log, t0) if flight or pty else None
    odom = LegOdom(on_wire=not pty) if leg_odom else None
    if pty:
        print(f"link_twin: UART0 on {pty} -> {os.ttyname(slave)}, "
              f"boot {'armed' if armed else 'benched'}", flush=True)
    else:
        print(f"link_twin: listening on :{port}, telemetry -> :{tlm_port}, "
              f"boot {'armed' if armed else 'benched'}", flush=True)
    if ready_file:
        with open(ready_file + ".tmp", "w") as f:
            f.write(f"pty {pty}\n" if pty else f"{port} {tlm_port}\n")
        os.replace(ready_file + ".tmp", ready_file)
    while duration is None or time.monotonic() - t0 < duration:
        now_ms = (time.monotonic() - t0) * 1000.0
        # Raw reads, not sys.stdin.readline(): a buffered reader would take two
        # lines off the pipe and leave the second where select() cannot see it.
        while control_open and select.select([sys.stdin.fileno()], [], [], 0)[0]:
            chunk = os.read(sys.stdin.fileno(), 4096)
            if not chunk:
                control_open = False      # EOF: nothing more will come
                break
            control_buf += chunk
        while b"\n" in control_buf:
            raw, control_buf = control_buf.split(b"\n", 1)
            line = raw.decode(errors="replace")
            ok = faults.apply(line)
            if not quiet:
                print(f"  [{now_ms/1000:7.2f}s] control: {line.strip()}"
                      f"{'' if ok else ' (unknown, ignored)'}", flush=True)
        if faults.arm_allowed is not None:
            sup.arm_allowed = faults.arm_allowed
            arm_allowed = faults.arm_allowed
            faults.arm_allowed = None
        if faults.fall:
            faults.fall = False
            sup.fell()
        if faults.run:
            faults.run = False
            sup.tether_run()
        if faults.restart:
            # A reboot: the loop boots benched with no verdict, and the WiFi
            # task has no commander until a frame arrives (wifi_link.cpp).
            faults.restart = False
            sup = Supervisor(armed=False, arm_allowed=arm_allowed)
            homes_seen = sup.homes
            if home is not None:      # the streamer stops where it was; nothing reads back
                rest, home = home.angles(now_ms), None
            peer = None
            pty_frames = 0
            want_pose = want_att = want_pwr = False
            if odom is not None:
                odom = LegOdom(on_wire=master is None)      # RAM only, on the board too
            if frec is not None:
                frec.boot(t0 + now_ms / 1000.0)      # this tick's time: its t_boot_us is 0
            if master is not None:
                demux = StreamDemux()
                _pty_write(master, BOOT_TEXT)
        if master is not None:
            while faults.say:
                _pty_write(master, faults.say.pop(0).encode() + b"\r\n")
        silent = time.monotonic() < faults.silent_until
        # UART0 (--pty): what the link task reads, split by the firmware's demux.
        while master is not None:
            try:
                chunk = os.read(master, 4096)
            except (BlockingIOError, OSError):
                break                     # nothing waiting (EIO: nobody has the device open)
            if not chunk:
                break
            for kind, data in demux.feed(chunk):
                if kind == "overflow":
                    if not silent:
                        _pty_write(master, b"line too long\r\n")
                    continue
                if kind == "line":
                    if rec_fh:
                        rec_fh.write(json.dumps({"t": time.monotonic(), "cli": data.decode(errors="replace"),
                                                 "silent": silent}) + "\n")
                        rec_fh.flush()
                    if not silent:
                        text = data.decode(errors="replace")
                        frec.event(frec.F.EV_CMD, text, a=frec.F.CHAN_TETHER)
                        reply = frec.cli(text)
                        if reply is None and odom is not None:
                            reply = odom.cli(text)
                        reply = (reply + "\r\n").encode() if reply is not None \
                            else _cli_reply(data, peer is not None, pty_frames)
                        for out in reply.decode(errors="replace").splitlines():
                            frec.event(frec.F.EV_OUT, out, a=frec.F.CHAN_TETHER)
                        _pty_write(master, reply)
                    continue
                if rec_fh:
                    _record(rec_fh, data, ("pty", 0), silent)
                if silent:
                    continue              # out of reach: it never arrived
                try:
                    pkt = decode_command(data)
                except ProtocolError:
                    continue
                # Whoever sent it is the tether's commander from now on
                # (linkproto::TetherCommander), an operator stop included.
                peer = "pty"
                pty_frames += 1
                if deaf_home:
                    pkt = pkt._replace(flags=pkt.flags & ~FLAG_HOME)
                sup.accept(pkt, now_ms)
                want_pose = pkt.pose
                want_att = pkt.att
                want_pwr = pkt.pwr
        while rx is not None:
            t_rx = None
            try:
                if ts_opt is not None:
                    buf, anc, _fl, addr = rx.recvmsg(64, 64)
                    for level, kind, data in anc:
                        if level == socket.SOL_SOCKET and kind == ts_opt and len(data) >= _TS_LEN:
                            sec, nsec = struct.unpack("@ll", data[:_TS_LEN])   # struct timespec
                            t_rx = sec + nsec * 1e-9
                else:
                    buf, addr = rx.recvfrom(64)
            except BlockingIOError:
                break
            if rec_fh:
                _record(rec_fh, buf, addr, silent, t_rx)
            if silent:
                continue                  # out of reach: it never arrived
            peer = addr[0]
            try:
                pkt = decode_command(buf)
            except ProtocolError:
                continue
            if deaf_home:
                # A robot that PREDATES the servo-reset bit: bit 4 means
                # nothing to it and the frame is otherwise ordinary, so the
                # console gets a perfectly reasonable-looking BENCH beacon
                # about something else entirely. That is what a console met on
                # 2026-09-02, and why it now says so out loud.
                pkt = pkt._replace(flags=pkt.flags & ~FLAG_HOME)
            sup.accept(pkt, now_ms)
            want_pose = pkt.pose
            want_att = pkt.att
            want_pwr = pkt.pwr
        # The home, as the firmware runs it (HomeSlew): the request benches the
        # loop, torque goes on and the joints slew from wherever they are --
        # mid-way through an earlier home included, which a new one restarts
        # (homeAll) -- with HOME_PENDING in the beacon until the readback says
        # DISARMED_HOME and torque is released. Announced BEFORE the state
        # line, because that is the order it happens in.
        if sup.homes != homes_seen:
            homes_seen = sup.homes
            start = (home.angles(now_ms) if home is not None
                     else rest if rest is not None else _joint_wobble(now_ms / 1000.0))
            home, rest = HomeSlew(now_ms, start), None
            sup.result = ArmResult.HOME_PENDING
            if not quiet:
                print(f"  [{now_ms/1000:7.2f}s] home: benched, all "
                      f"{NUM_JOINTS} joints -> the home pose (the stand) over "
                      f"{home.move_ms} ms (worst move {home.worst} ticks), hips "
                      f"out/back, readback, then torque RELEASED "
                      f"at {home.done_ms/1000:.2f}s", flush=True)
        if home is not None and sup.armed:
            # Armed before the readback: the arm's verdict replaced the home's
            # and the loop owns the bus (homeVerify skips the readback).
            home = None
        if home is not None and now_ms >= home.done_ms:
            rest, home = home.final, None
            sup.result = ArmResult.DISARMED_HOME
            if not quiet:
                print(f"  [{now_ms/1000:7.2f}s] readback: all {NUM_JOINTS} "
                      f"joints at the home pose, torque released", flush=True)
        if sup.armed:
            rest = None                     # the loop has the joints again: the wobble
        joints_now = (home.angles(now_ms) if home is not None
                      else rest if rest is not None else _joint_wobble(now_ms / 1000.0))
        torque = sup.torque_on(now_ms) or home is not None
        state = sup.state(now_ms)
        # (vx, vy, wz, crouch, lift, foot_dx, foot_dz) -- walker_env ext_cmd
        # order, which is NOT the wire order (vy sits between vx and wz).
        cmd = sup.command_ext(now_ms)
        diag = sup.diag()
        if state_fh:
            now_logged = (state, torque)
            if now_logged != logged:
                logged = now_logged
                state_fh.write(json.dumps({"t": time.monotonic(), "state": state.name,
                                           "torque": now_logged[1]}) + "\n")
                state_fh.flush()
        if not quiet and (state is not last_state or cmd != last_cmd
                          or diag != last_diag):
            why = f"  -- {diag_reason(diag)}" if state is LinkState.BENCH \
                else ""
            # Only the channels that are saying something: an unchanged trace
            # for every commander that predates the extended frame.
            ext = ""
            if (cmd[1], cmd[3], cmd[4], cmd[5], cmd[6]) != (0.0, 1.0, 0.0,
                                                            0.0, 0.0):
                ext = (f" vy {cmd[1]:+.2f} crouch {cmd[3]:.2f} "
                       f"lift {cmd[4]:+.0f} fdx {cmd[5]:+.3f} "
                       f"fdz {cmd[6]:+.3f}")
            print(f"  [{now_ms/1000:7.2f}s] {state.value:5s} "
                  f"vx {cmd[0]:+.2f} wz {cmd[2]:+.2f}{ext} "
                  f"torque {'on' if torque else 'off'}{why}",
                  flush=True)
            last_state, last_cmd, last_diag = state, cmd, diag
        if want_pose is not last_pose:
            print(f"  [{now_ms/1000:7.2f}s] pose "
                  f"{'requested -- beaconing joint angles' if want_pose else 'off -- classic beacon'}",
                  flush=True)
            last_pose = want_pose
        if want_att is not last_att:
            print(f"  [{now_ms/1000:7.2f}s] att "
                  f"{'requested -- beaconing the up vector' if want_att else 'off'}",
                  flush=True)
            last_att = want_att
        if odom is not None and sup.armed:
            odom.tick(cmd)
        muted = time.monotonic() < faults.mute_until
        if frec is not None:
            frec.tick(t0 + now_ms / 1000.0, tick=tick, state=state, torque=torque,
                      cmd=cmd, pack_mv=faults.pack_mv, batt=faults.batt, arm_allowed=arm_allowed,
                      offline=silent or muted, joints=joints_now)
        # UART0 without a commander: the classic 31 B beacon while armed only,
        # no blocks (link_task.cpp houseTask), as the tether always had.
        classic = master is not None and not peer and state is not LinkState.BENCH
        if (peer or classic) and tick % 5 == 0 and not silent and not muted:
            # seq_echo carries the bench diagnostic while BENCH, exactly as
            # firmware/main/wifi_link.cpp does it -- the twin has to be
            # faithful about that or the console is tested against a fiction.
            # The joints: the twin's wobble (_joint_wobble), or a home's slew
            # and the home pose it leaves them at until the next arm.
            joints = ()
            if want_pose and not classic:
                joints = joints_now
            # Attitude, on the same terms: only when asked (FLAG_ATT), and
            # visibly moving so a client can tell a working feed from a
            # hard-coded upright. A slow lean (<= 14.5 deg), well inside the firmware's
            # armed fall line (fallguard::kPolicyLimits, 45 deg).
            up_xy = ()
            if want_att and not classic:
                ph = now_ms / 1000.0
                up_xy = (0.25 * math.sin(0.5 * ph), 0.25 * math.cos(0.5 * ph))
            frame = encode_telemetry(Telemetry(
                seq_echo=sup.seq_echo(now_ms), state=state, vbat_v=11.4,
                up_z=(1.0 - (up_xy[0] ** 2 + up_xy[1] ** 2)) ** 0.5
                if up_xy else 1.0,
                vx_est=cmd[0], wz_est=cmd[2], servo_err=faults.servo_err,
                loop_late_pct=0, joints=joints, up_xy=up_xy,
                t_us=int(time.time() * 1e6),      # a twin is always synced
                pwr=Power(pack_mv=faults.pack_mv, batt=faults.batt, flags=0)
                if power and want_pwr and not classic else None,
            ))
            frames = [frame]
            if odom is not None and odom.on_wire and not classic:
                frames.append(odom.frame())
            for out in frames:
                if master is not None:
                    _pty_write(master, out)
                else:
                    tx.sendto(out, (peer, tlm_port))
        tick += 1
        time.sleep(0.02)                          # the 50 Hz control tick


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("--port", type=int, default=CMD_PORT)
    p.add_argument("--tlm-port", type=int, default=TLM_PORT)
    p.add_argument("--bind", default="0.0.0.0",
                   help="address the command port binds (default: every interface)")
    p.add_argument("--ready-file", default=None,
                   help="write this file once the command port is bound")
    p.add_argument("--record", default=None,
                   help="append one JSON line per datagram received")
    p.add_argument("--power", action="store_true",
                   help="answer FLAG_PWR with the power block")
    p.add_argument("--leg-odom", action="store_true",
                   help="a LEG_ODOM=1 image: the leg odometry's pose behind "
                        "each beacon")
    p.add_argument("--control", action="store_true",
                   help="read fault commands from stdin (see the module doc)")
    p.add_argument("--state-log", default=None,
                   help="append one JSON line per change of state or torque")
    p.add_argument("--boot-armed", action="store_true",
                   help="start in run mode, as if `run` was typed on the "
                        "tether")
    p.add_argument("--no-cal", action="store_true",
                   help="refuse ARM, like a robot with no calibration in NVS")
    p.add_argument("--deaf-home", action="store_true",
                   help="ignore FLAG_HOME, like firmware older than "
                        "2026-09-02")
    p.add_argument("--pty", default=None,
                   help="the board's UART0 on a pseudo-terminal, linked from "
                        "this path, instead of UDP")
    p.add_argument("--flight", default=None, metavar="HOST:PORT",
                   help="send flight records there (the board's `rec <ip>`)")
    p.add_argument("--flight-log", default=None,
                   help="append each flight record sent, as one hex line")
    p.add_argument("--duration", type=float, default=None)
    p.add_argument("--quiet", action="store_true")
    a = p.parse_args()
    flight = None
    if a.flight:
        host, _, port = a.flight.rpartition(":")
        if not host or not port.isdigit() or not 0 < int(port) <= 65535:
            p.error(f"--flight {a.flight}: want HOST:PORT")
        flight = (host, int(port))
    run(a.port, a.tlm_port, armed=a.boot_armed, arm_allowed=not a.no_cal,
        duration=a.duration, quiet=a.quiet, deaf_home=a.deaf_home,
        bind=a.bind, ready_file=a.ready_file, record=a.record,
        power=a.power, leg_odom=a.leg_odom, control=a.control, state_log=a.state_log, pty=a.pty,
        flight=flight, flight_log=a.flight_log)


if __name__ == "__main__":
    main()
