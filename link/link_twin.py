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
                       one command, `tether`, which answers one line saying
                       whether UART0 has a commander and how many frames came
                       (the real `tether` says more), and answers every other
                       line as an unknown one
"""
import argparse
import json
import math
import os
import select
import socket
import struct
import sys
import time
import tty

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from protocol import (CMD_LEN, CMD_LEN_EXT, CMD_PORT, FLAG_HOME,  # noqa
                      NUM_JOINTS, TLM_PORT, LinkState, Power, ProtocolError,
                      Supervisor, Telemetry, decode_command, diag_reason,
                      encode_telemetry)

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
        state_log=None, pty=None):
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
    pty_frames = 0                    # --pty: valid command frames since boot (`tether`)
    t0 = time.monotonic()
    tick = 0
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
            peer = None
            pty_frames = 0
            want_pose = want_att = want_pwr = False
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
                        _pty_write(master, _cli_reply(data, peer is not None, pty_frames))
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
        state = sup.state(now_ms)
        # (vx, vy, wz, crouch, lift, foot_dx, foot_dz) -- walker_env ext_cmd
        # order, which is NOT the wire order (vy sits between vx and wz).
        cmd = sup.command_ext(now_ms)
        diag = sup.diag()
        if state_fh:
            now_logged = (state, sup.torque_on(now_ms))
            if now_logged != logged:
                logged = now_logged
                state_fh.write(json.dumps({"t": time.monotonic(), "state": state.name,
                                           "torque": now_logged[1]}) + "\n")
                state_fh.flush()
        # Announced BEFORE the state line, because that is the order it
        # happens in: the request benches the loop and only then moves the
        # joints. There is no plant here, so "moved" is a claim about what
        # the firmware would do (cli.cpp cmdHome) -- the honest twin of a
        # bus transaction this file cannot perform.
        if sup.homes != homes_seen:
            homes_seen = sup.homes
            if not quiet:
                print(f"  [{now_ms/1000:7.2f}s] home: benched, all "
                      f"{NUM_JOINTS} joints -> calibrated zero (the stand), "
                      f"then torque RELEASED", flush=True)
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
                  f"torque {'on' if sup.torque_on(now_ms) else 'off'}{why}",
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
        muted = time.monotonic() < faults.mute_until
        # UART0 without a commander: the classic 31 B beacon while armed only,
        # no blocks (link_task.cpp houseTask), as the tether always had.
        classic = master is not None and not peer and state is not LinkState.BENCH
        if (peer or classic) and tick % 5 == 0 and not silent and not muted:
            # seq_echo carries the bench diagnostic while BENCH, exactly as
            # firmware/main/wifi_link.cpp does it -- the twin has to be
            # faithful about that or the console is tested against a fiction.
            # A slow, deterministic wobble: no plant here, but a client in
            # mirror mode should see something MOVE, or it cannot tell a
            # working pose feed from ten zeros.
            joints = ()
            if want_pose and not classic:
                ph = now_ms / 1000.0
                joints = tuple(0.3 * math.sin(ph + 0.6 * i)
                               for i in range(NUM_JOINTS))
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
            if master is not None:
                _pty_write(master, frame)
            else:
                tx.sendto(frame, (peer, tlm_port))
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
    p.add_argument("--duration", type=float, default=None)
    p.add_argument("--quiet", action="store_true")
    a = p.parse_args()
    run(a.port, a.tlm_port, armed=a.boot_armed, arm_allowed=not a.no_cal,
        duration=a.duration, quiet=a.quiet, deaf_home=a.deaf_home,
        bind=a.bind, ready_file=a.ready_file, record=a.record,
        power=a.power, control=a.control, state_log=a.state_log, pty=a.pty)


if __name__ == "__main__":
    main()
