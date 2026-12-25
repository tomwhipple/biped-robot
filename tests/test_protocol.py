"""Wire-protocol and watchdog tests.

Run:  .venv/bin/python -m pytest tests/ -q

The Watchdog takes its clock as an argument, so every link-loss case here is
exact and instant -- no sleeps, no flakes.
"""
import os
import sys

import pytest
import struct

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))), "link"))

import protocol as P                                     # noqa: E402
from protocol import (CMD_LEN, DIAG_ARM_SHIFT, DIAG_CAL_OK,  # noqa: E402
                      DIAG_RUN, FLAG_ARM, FLAG_ENABLE, FLAG_ESTOP, FLAG_HOME,
                      FLAG_POSE,
                      NUM_JOINTS, RELAX_MS,
                      STALE_MS, TLM_LEN, TLM_LEN_EXT, V_BACK_MAX, V_BACK_MIN,
                      V_FWD_MAX, V_FWD_MIN, VY_MAX, VY_MIN, W_MAX, CROUCH_MIN,
                      Envelope, clamp_ext_to_envelope,
                      ArmLatch, ArmResult, HomeLatch, is_home_result,
                      Command, LinkState, ProtocolError, Supervisor,
                      Telemetry, Watchdog, clamp_to_envelope, crc16_ccitt,
                      decode_command, decode_telemetry, diag_arm_result,
                      diag_reason, encode_command, encode_telemetry,
                      pack_diag)


# a speed inside the deployed run's forward band (generated: cmd_envelope.py)
V_MID = 0.5 * (V_FWD_MIN + V_FWD_MAX)


# -- CRC -------------------------------------------------------------------
def test_crc16_ccitt_false_check_vector():
    # The standard CRC-16/CCITT-FALSE check value, so a C port can be diffed
    # against this exact number rather than against "whatever Python said".
    assert crc16_ccitt(b"123456789") == 0x29B1


# -- command frame ---------------------------------------------------------
def test_command_roundtrip():
    pkt = decode_command(encode_command(7, 0.85, -0.4, FLAG_ENABLE))
    assert pkt.seq == 7
    assert pkt.vx == pytest.approx(0.85, abs=1e-3)
    assert pkt.wz == pytest.approx(-0.4, abs=1e-3)
    assert pkt.enabled and not pkt.estop


def test_command_frame_is_fixed_size():
    assert len(encode_command(0, 0.0, 0.0, 0)) == CMD_LEN
    assert len(encode_command(2**32 - 1, 99.0, -99.0, 0xFF)) == CMD_LEN


def test_milli_quantization_is_within_a_millimetre():
    pkt = decode_command(encode_command(0, 0.6667, 0.3333, FLAG_ENABLE))
    assert pkt.vx == pytest.approx(0.6667, abs=1e-3)
    assert pkt.wz == pytest.approx(0.3333, abs=1e-3)


def test_seq_wraps_not_raises():
    assert decode_command(encode_command(2**32 + 5, 0, 0, 0)).seq == 5


@pytest.mark.parametrize("mutate,msg", [
    (lambda b: b[:-1], "frame"),                    # short
    (lambda b: b + b"\x00", "frame"),               # long
    (lambda b: b"XX" + b[2:], "magic"),             # foreign traffic
    (lambda b: b[:2] + b"\x09" + b[3:], "version"),  # future firmware
    (lambda b: b[:8] + b"\xff\xff" + b[10:], "CRC"),  # corrupted payload
])
def test_bad_frames_rejected(mutate, msg):
    good = encode_command(1, 0.5, 0.0, FLAG_ENABLE)
    with pytest.raises(ProtocolError, match=msg):
        decode_command(mutate(good))


def test_crc_catches_every_single_bit_flip():
    good = encode_command(3, 0.7, -0.2, FLAG_ENABLE)
    for byte in range(len(good) - 2):        # payload bytes only
        for bit in range(8):
            bad = bytearray(good)
            bad[byte] ^= 1 << bit
            with pytest.raises(ProtocolError):
                decode_command(bytes(bad))


# -- telemetry frame -------------------------------------------------------
def test_telemetry_roundtrip():
    t = Telemetry(seq_echo=99, state=LinkState.STAND, vbat_v=11.4, up_z=0.98,
                  vx_est=0.55, wz_est=-0.1, servo_err=0b0000_0100,
                  loop_late_pct=3)
    got = decode_telemetry(encode_telemetry(t))
    assert len(encode_telemetry(t)) == TLM_LEN
    assert got.seq_echo == 99 and got.state is LinkState.STAND
    assert got.vbat_v == pytest.approx(11.4, abs=1e-3)
    assert got.up_z == pytest.approx(0.98, abs=1e-3)
    assert got.servo_err == 0b0000_0100 and got.loop_late_pct == 3


def test_telemetry_every_state_roundtrips():
    # The wire encoding is LinkState declaration order; appending a state
    # (VLAND, VSAFE, FALLEN...) must round-trip and never renumber the rest.
    for i, st in enumerate(LinkState):
        t = Telemetry(seq_echo=i, state=st, vbat_v=11.1, up_z=0.2,
                      vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0)
        assert decode_telemetry(encode_telemetry(t)).state is st
    assert list(LinkState)[6] is LinkState.FALLEN   # frozen wire value


def test_telemetry_rejects_command_frame():
    # Both sockets are on the same host; crossing them must not decode.
    with pytest.raises(ProtocolError):
        decode_telemetry(encode_command(1, 0, 0, 0) + b"\x00" * 6)


# -- timestamps (2026-09-02, docs/control-channel.md "Time on the wire") ---
T_REAL = 1788390475605401       # 2026-09-02T22:27:55.605401Z, a real reading


def test_timestamp_round_trips_on_both_lengths():
    t = Telemetry(seq_echo=1, state=LinkState.LIVE, vbat_v=11.4, up_z=1.0,
                  vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0,
                  t_us=T_REAL)
    wire = encode_telemetry(t)
    assert len(wire) == TLM_LEN == 31
    assert struct.unpack("<Q", wire[21:29]) == (T_REAL,)     # LE, after body
    got = decode_telemetry(wire)
    assert got.t_us == T_REAL
    assert got.t_utc == pytest.approx(1788390475.605401, abs=1e-6)
    long = encode_telemetry(t._replace(joints=(0.1,) * NUM_JOINTS))
    assert len(long) == TLM_LEN_EXT == 65
    assert decode_telemetry(long).t_us == T_REAL
    assert decode_telemetry(long).joints == pytest.approx((0.1,) * NUM_JOINTS)


def test_zero_means_unsynced():
    t = Telemetry(seq_echo=1, state=LinkState.BENCH, vbat_v=11.4, up_z=0.0,
                  vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0)
    assert t.t_us == 0 and t.t_utc is None
    assert decode_telemetry(encode_telemetry(t)).t_utc is None


def test_u64_range_is_enforced():
    base = dict(seq_echo=1, state=LinkState.LIVE, vbat_v=11.4, up_z=1.0,
                vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0)
    top = Telemetry(t_us=2 ** 64 - 1, **base)
    assert decode_telemetry(encode_telemetry(top)).t_us == 2 ** 64 - 1
    for bad in (-1, 2 ** 64):
        with pytest.raises(ProtocolError):
            encode_telemetry(Telemetry(t_us=bad, **base))


def test_leg_pose_round_trip():
    """The leg odometry's frame (#88): fields, resolution and what it says when there is no pose."""
    p = P.LegPose(valid=True, epoch=0xFFFFFFFF, x=0.123456, y=-1.5, yaw=-7.0, t_us=T_REAL, age_ms=12)
    wire = P.encode_leg_pose(p)
    assert len(wire) == P.LEG_POSE_LEN == 32 and wire[:3] == b"BO\x02"
    assert P.decode_leg_pose(wire) == p == P.decode_from_robot(wire)
    # the origin is a pose; no pose is not the origin
    zero = P.LegPose(True, 3, 0.0, 0.0, 0.0, age_ms=0)
    none = P.LegPose(valid=False, epoch=3)
    assert P.decode_leg_pose(P.encode_leg_pose(zero)) == zero
    got = P.decode_leg_pose(P.encode_leg_pose(none))
    assert got == none and (got.x, got.y, got.yaw) == (None, None, None)
    assert "no pose" in got.text and "x=+0.000" in zero.text


def test_leg_pose_is_refused_by_everything_older():
    """Both directions of compatibility: a client that knows only beacons drops the frame and reads every
    beacon as before; a board that sends none leaves decode_from_robot with beacons alone."""
    wire = P.encode_leg_pose(P.LegPose(True, 1, 1.0, 2.0, 3.0, T_REAL, 0))
    assert P.LEG_POSE_LEN not in P.TLM_LENS and P.LEG_POSE_LEN < P.TLM_RECV_BYTES
    with pytest.raises(ProtocolError):
        decode_telemetry(wire)
    t = Telemetry(seq_echo=9, state=LinkState.LIVE, vbat_v=11.4, up_z=1.0, vx_est=0.0, wz_est=0.0,
                  servo_err=0, loop_late_pct=0)
    assert P.decode_from_robot(encode_telemetry(t)) == decode_telemetry(encode_telemetry(t)) == t
    for bad in (wire[:-1], wire + b"\0", b"BO", b"", wire[:20] + b"\xff" + wire[21:], wire[:2] + b"\x01" + wire[3:]):
        with pytest.raises(ProtocolError):
            P.decode_from_robot(bad)


def test_version_one_frames_are_refused():
    """Protocol version 2 (issue #81) changed the telemetry BASE block (a u32
    servo_err, 17 joints), which no length can express. So the version byte
    is 2 in both directions and a version-1 frame of either kind is refused
    outright -- never half-read as the new layout."""
    t = Telemetry(seq_echo=4242, state=LinkState.STAND, vbat_v=11.2,
                  up_z=0.97, vx_est=0.25, wz_est=-0.1, servo_err=0x03,
                  loop_late_pct=4, t_us=T_REAL)
    for wire in (encode_telemetry(t), encode_command(7, 0.5, 0.0, FLAG_ENABLE)):
        body = bytearray(wire[:-2])
        assert body[2] == P.VERSION == 2
        body[2] = 1
        v1 = bytes(body) + struct.pack("<H", crc16_ccitt(bytes(body)))
        with pytest.raises(ProtocolError, match="version"):
            (decode_telemetry if wire[1:2] == b"T" else decode_command)(v1)
    # ... and the v1 lengths (28 B classic, 48 B with ten joints) are not
    # layouts any more.
    long = encode_telemetry(t._replace(joints=(0.0,) * NUM_JOINTS))
    for n in (20, 28, 40, 48):
        with pytest.raises(ProtocolError):
            decode_telemetry(long[:n])


def test_servo_err_carries_all_seventeen_servos():
    """Bit b = servo ID b + 1; the prototype's byte-wide field folded IDs 9
    and 10 onto bits 0 and 1, and could not name 11-17 at all."""
    for err in (1 << 16, 1 << 9, 0x1FFFF, 0xFFFFFFFF):
        t = Telemetry(seq_echo=1, state=LinkState.LIVE, vbat_v=11.4,
                      up_z=1.0, vx_est=0.0, wz_est=0.0, servo_err=err,
                      loop_late_pct=0)
        assert decode_telemetry(encode_telemetry(t)).servo_err == err
    assert P.NUM_JOINTS == len(P.JOINT_NAMES) == 17
    assert P.JOINT_NAMES[:10] == (
        "R_hip_roll", "R_hip_pitch", "R_knee", "R_ankle", "L_hip_roll",
        "L_hip_pitch", "L_knee", "L_ankle", "R_hip_yaw", "L_hip_yaw")


def test_the_crc_covers_the_timestamp():
    t = Telemetry(seq_echo=1, state=LinkState.LIVE, vbat_v=11.4, up_z=1.0,
                  vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0,
                  t_us=T_REAL)
    wire = bytearray(encode_telemetry(t))
    wire[24] ^= 0x10                       # a bit inside t_us
    with pytest.raises(ProtocolError):
        decode_telemetry(bytes(wire))


# -- training envelope -----------------------------------------------------
# The envelope itself is generated (tools/gen_envelope.py); these pin the
# clamp's behaviour on whatever band the deployed run has, and on a prec-style
# one (tests/test_cmd_envelope.py pins the generated values against the run).
def test_clamp_snaps_the_untrained_speed_band_to_stand():
    # The policy trained on a stand or a walk inside a band: (0, V_FWD_MIN) was
    # never trained, so it must not be passed through as a "slow walk".
    for v in (V_FWD_MIN * 0.1, V_FWD_MIN * 0.5, V_FWD_MIN * 0.99):
        assert clamp_to_envelope(v, 0.0)[0] == 0.0
    # ... on the backward side too, which has a band of its own
    for v in (V_BACK_MIN * 0.5, V_BACK_MIN * 0.99):
        assert clamp_to_envelope(-v, 0.0)[0] == 0.0


def test_clamp_preserves_trained_turn_in_place():
    # vx=0, wz!=0 IS trained (cmd_w_range), so the snap must keep the yaw.
    assert clamp_to_envelope(0.0, 0.7) == (0.0, 0.7)
    assert clamp_to_envelope(V_FWD_MIN * 0.5, 0.7) == (0.0, 0.7)


def test_clamp_bounds_speed_and_yaw():
    assert clamp_to_envelope(9.0, 9.0) == (V_FWD_MAX, W_MAX)
    # backward is bounded by its own band, not the forward one
    assert clamp_to_envelope(-9.0, -9.0) == (-V_BACK_MAX if V_BACK_MAX else 0.0,
                                             -W_MAX)


def test_clamp_passes_the_band_edges_through():
    assert clamp_to_envelope(V_FWD_MIN, 0.0) == (V_FWD_MIN, 0.0)
    assert clamp_to_envelope(V_FWD_MAX, 0.0) == (V_FWD_MAX, 0.0)
    if V_BACK_MAX > 0:
        assert clamp_to_envelope(-V_BACK_MIN, 0.0) == (-V_BACK_MIN, 0.0)
        assert clamp_to_envelope(-V_BACK_MAX, 0.0) == (-V_BACK_MAX, 0.0)


def test_clamp_lateral_band_both_signs():
    for sgn in (1.0, -1.0):
        def vy(x):
            return clamp_ext_to_envelope(Command(0, 0.0, 0.0, 0, vy=sgn * x))[0]
        assert vy(VY_MIN * 0.5) == 0.0           # the hole under the band: a stand
        assert vy(VY_MIN) == sgn * VY_MIN
        assert vy(VY_MAX) == sgn * VY_MAX
        assert vy(VY_MAX + 1.0) == sgn * VY_MAX


def test_clamp_crouch_to_the_trained_range():
    assert clamp_ext_to_envelope(Command(0, 0.0, 0.0, 0, crouch=0.0))[1] == CROUCH_MIN
    assert clamp_ext_to_envelope(Command(0, 0.0, 0.0, 0, crouch=2.0))[1] == 1.0


def test_clamp_on_a_prec_style_envelope():
    env = Envelope(v_fwd_min=0.05, v_fwd_max=0.24, v_back_min=0.15,
                   v_back_max=0.4, vy_min=0.1, vy_max=0.25, w_max=1.0,
                   crouch_min=1.0)
    assert clamp_to_envelope(0.03, 0.5, env) == (0.0, 0.5)
    assert clamp_to_envelope(0.1, 0.0, env) == (0.1, 0.0)
    assert clamp_to_envelope(1.0, 0.0, env) == (0.24, 0.0)
    assert clamp_to_envelope(-0.1, 0.0, env) == (0.0, 0.0)
    assert clamp_to_envelope(-0.3, 0.0, env) == (-0.3, 0.0)
    assert clamp_to_envelope(-1.0, 0.0, env) == (-0.4, 0.0)
    ext = clamp_ext_to_envelope(Command(0, 0.0, 0.0, 0, vy=-0.05, crouch=0.7), env)
    assert ext[:2] == (0.0, 1.0)
    # no backward band trained: backward is a stand
    env0 = env._replace(v_back_min=0.0, v_back_max=0.0)
    assert clamp_to_envelope(-0.3, 0.0, env0) == (0.0, 0.0)


def test_protocol_imports_without_the_generated_envelope():
    """tools/estop.py and the arm script import protocol.py on a checkout that
    may not have run `make` yet: the generated envelope loads on first use,
    and only a clamp needs it."""
    import subprocess
    code = ("import sys; sys.path.insert(0, 'link'); import protocol as P\n"
            "assert len(P.encode_command(1, 0.0, 0.0, P.FLAG_ESTOP)) == P.CMD_LEN\n"
            "try:\n    P.V_FWD_MAX\nexcept ImportError as e:\n"
            "    print('missing:', e)\n")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    r = subprocess.run([sys.executable, "-c", code], cwd=root,
                       env=dict(os.environ, BIMO_POLICY="no_such_set"),
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert "missing:" in r.stdout and "make envelope" in r.stdout, r.stdout


def test_protocol_reads_the_profile_twin_named_by_the_environment(monkeypatch):
    import protocol
    monkeypatch.setenv("BIMO_POLICY", "v6legs")
    mod = protocol._import_envelope()
    assert mod.PROFILE == "v6legs"
    monkeypatch.setenv("BIMO_POLICY", "../x")
    with pytest.raises(ValueError):
        protocol._import_envelope()


# -- watchdog --------------------------------------------------------------
def live(seq=1, v=V_MID, w=0.0, flags=FLAG_ENABLE):
    return Command(seq=seq, vx=v, wz=w, flags=flags)


def test_stands_before_it_has_ever_heard_anything():
    # Powered up but no commander yet: hold a stand, do not flop.
    dog = Watchdog()
    assert dog.state(0.0) is LinkState.STAND
    assert dog.command(0.0) == (0.0, 0.0)


def test_tracks_a_fresh_command():
    dog = Watchdog()
    assert dog.accept(live(), 0.0)
    assert dog.state(10.0) is LinkState.LIVE
    assert dog.command(10.0) == (V_MID, 0.0)


def test_decays_to_stand_then_relax():
    dog = Watchdog()
    dog.accept(live(), 0.0)
    assert dog.state(STALE_MS - 1) is LinkState.LIVE
    assert dog.state(STALE_MS + 1) is LinkState.STAND
    assert dog.command(STALE_MS + 1) == (0.0, 0.0)   # the trained failsafe
    assert dog.state(RELAX_MS + 1) is LinkState.RELAX


def test_a_late_packet_revives_the_link():
    dog = Watchdog()
    dog.accept(live(seq=1), 0.0)
    assert dog.state(STALE_MS + 1) is LinkState.STAND
    dog.accept(live(seq=2), STALE_MS + 2)
    assert dog.state(STALE_MS + 3) is LinkState.LIVE


def test_disabled_command_stands_without_dropping_the_link():
    dog = Watchdog()
    dog.accept(live(flags=0), 0.0)
    assert dog.state(1.0) is LinkState.LIVE      # link is healthy...
    assert dog.command(1.0) == (0.0, 0.0)        # ...the operator said stop


def test_command_is_clamped_on_the_way_in():
    dog = Watchdog()
    dog.accept(live(v=9.0, w=9.0), 0.0)
    assert dog.command(1.0) == (V_FWD_MAX, W_MAX)


def test_reordered_packet_is_dropped():
    dog = Watchdog()
    dog.accept(live(seq=5, v=V_MID), 0.0)
    assert not dog.accept(live(seq=4, v=V_FWD_MIN), 1.0)
    assert dog.command(1.0) == (V_MID, 0.0)        # old command not applied
    assert dog.rejected == 1


def test_reordered_packet_does_not_pet_the_watchdog():
    # The bug this guards: if a stale frame refreshed _last_rx_ms, a burst of
    # reordered packets would hold the robot LIVE on a command from the past.
    dog = Watchdog()
    dog.accept(live(seq=5), 0.0)
    dog.accept(live(seq=4), STALE_MS + 10)
    assert dog.state(STALE_MS + 11) is LinkState.STAND


def test_duplicate_packet_is_dropped():
    dog = Watchdog()
    dog.accept(live(seq=5), 0.0)
    assert not dog.accept(live(seq=5), 1.0)


def test_sender_restart_resyncs():
    # Commander restarted at seq 0; without resync the robot would ignore it
    # forever and stand there looking broken.
    dog = Watchdog()
    dog.accept(live(seq=50_000), 0.0)
    assert dog.accept(live(seq=0, v=0.5), 10.0)
    assert dog.command(11.0) == (0.5, 0.0)


def test_estop_latches_and_needs_a_disabled_command_to_clear():
    dog = Watchdog()
    dog.accept(live(seq=1, flags=FLAG_ESTOP), 0.0)
    assert dog.state(1.0) is LinkState.ESTOP
    # Still stopped even when told to walk -- no instant re-arm.
    dog.accept(live(seq=2, flags=FLAG_ENABLE), 2.0)
    assert dog.state(3.0) is LinkState.ESTOP
    # Pass through neutral to clear.
    dog.accept(live(seq=3, flags=0), 4.0)
    assert dog.state(5.0) is LinkState.LIVE
    dog.accept(live(seq=4, flags=FLAG_ENABLE), 6.0)
    assert dog.command(7.0) == (V_MID, 0.0)


def test_estop_outranks_a_dead_link():
    dog = Watchdog()
    dog.accept(live(flags=FLAG_ESTOP), 0.0)
    assert dog.state(RELAX_MS + 1) is LinkState.ESTOP
    assert dog.command(RELAX_MS + 1) == (0.0, 0.0)


def test_rejects_nonsense_timeouts():
    with pytest.raises(ValueError):
        Watchdog(stale_ms=500, relax_ms=100)


def test_end_to_end_encode_decode_accept():
    dog = Watchdog()
    wire = encode_command(1, V_MID, -0.5, FLAG_ENABLE)
    assert dog.accept(decode_command(wire), 0.0)
    v, w = dog.command(0.0)
    assert v == pytest.approx(V_MID, abs=1e-3)
    assert w == pytest.approx(-0.5, abs=1e-3)


# -- arm latch -------------------------------------------------------------
def test_arm_bit_rides_the_frame():
    pkt = decode_command(encode_command(1, 0.0, 0.0, FLAG_ARM | FLAG_ENABLE))
    assert pkt.arm and pkt.enabled and not pkt.estop
    assert not decode_command(encode_command(2, 0.0, 0.0, FLAG_ENABLE)).arm


def test_arm_is_an_edge_not_a_level():
    latch = ArmLatch()
    assert latch.level is None
    assert latch.update(0) is None               # first frame never counts
    assert latch.update(0) is None
    assert latch.update(FLAG_ARM) is True        # 0 -> 1: arm
    assert latch.update(FLAG_ARM | FLAG_ENABLE) is None   # held: nothing
    assert latch.update(FLAG_ENABLE) is False    # 1 -> 0: disarm
    assert latch.update(0) is None
    assert latch.level is False


def test_first_frame_never_arms():
    # A robot rebooting under a client that is still holding ARM=1 stays
    # benched until that client deliberately re-arms.
    latch = ArmLatch()
    assert latch.update(FLAG_ARM) is None
    assert latch.update(FLAG_ARM) is None
    assert latch.update(0) is False
    assert latch.update(FLAG_ARM) is True


def test_arm_ignorant_sender_never_benches_a_tethered_run():
    # The script/gamepad commanders send ARM=0 forever: no edge, no bench.
    latch = ArmLatch()
    for seq in range(50):
        assert latch.update(FLAG_ENABLE if seq % 2 else 0) is None


def test_arm_latch_is_independent_of_the_watchdog():
    # The watchdog drops a reordered frame; the latch still sees its level,
    # and a duplicate makes no edge either way.
    dog, latch = Watchdog(), ArmLatch()
    for seq, flags in [(1, 0), (2, FLAG_ARM), (2, FLAG_ARM), (1, FLAG_ARM)]:
        pkt = Command(seq=seq, vx=0.0, wz=0.0, flags=flags)
        dog.accept(pkt, float(seq))
        latch.update(pkt.flags)
    assert dog.rejected == 2
    assert latch.level is True


def test_home_bit_rides_the_frame_with_every_other_flag():
    # The states a servo reset is FOR are the ones the other bits describe,
    # so it has to coexist with all of them.
    pkt = decode_command(encode_command(1, 0.0, 0.0,
                                        FLAG_HOME | FLAG_ESTOP | FLAG_POSE))
    assert pkt.home and pkt.estop and pkt.pose
    assert not pkt.arm and not pkt.enabled
    assert not decode_command(encode_command(2, 0.0, 0.0, FLAG_ESTOP)).home


def test_home_is_a_rising_edge_only():
    latch = HomeLatch()
    assert latch.update(0) is False               # first frame: level seen
    assert latch.update(FLAG_HOME) is True        # 0 -> 1: the one event
    assert latch.update(FLAG_HOME) is False       # held: no re-home at 20 Hz
    assert latch.update(0) is False               # 1 -> 0 is not an "un-home"
    assert latch.update(FLAG_HOME) is True        # ... and the next press works


def test_first_frame_never_homes():
    # A client that reboots with the bit set must not re-pose ten joints on a
    # robot nobody is watching -- the same rule ArmLatch keeps, and it matters
    # more here, because this request MOVES the robot from a standstill.
    latch = HomeLatch()
    assert latch.update(FLAG_HOME) is False
    assert latch.update(FLAG_HOME) is False
    assert latch.update(0) is False
    assert latch.update(FLAG_HOME) is True


def test_home_works_from_the_states_that_refuse_to_move():
    # E-stopped and armed: the request ends the run and homes the joints --
    # a latched E-stop is exactly when an operator needs the robot back on
    # its feet. The home then ends with torque RELEASED, as the firmware's
    # does (cli.cpp homeVerify): gear friction holds the stand.
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 1.0)
    assert sup.state(1.0) is LinkState.LIVE
    sup.accept(live(seq=3, flags=FLAG_ARM | FLAG_ESTOP), 2.0)
    assert sup.state(2.0) is LinkState.ESTOP and not sup.torque_on(2.0)

    sup.accept(live(seq=4, flags=FLAG_ARM | FLAG_ESTOP | FLAG_HOME), 3.0)
    assert sup.homes == 1
    assert sup.state(3.0) is LinkState.BENCH        # the run is over ...
    assert not sup.torque_on(3.0)                   # ... and torque released
    assert diag_arm_result(sup.diag()) is ArmResult.DISARMED_HOME
    assert "standing pose" in diag_reason(sup.diag())

    # It does not arm: a walk command after a home still moves nothing, and
    # re-arming stays a deliberate fresh edge.
    assert not sup.accept(live(seq=5, flags=FLAG_ENABLE), 4.0)
    assert sup.command(4.0) == (0.0, 0.0)


def test_every_home_verdict_reaches_the_operator():
    # A reset that quietly does nothing looks exactly like a dead button, so
    # each way it can fail has its own line -- and each is recognisable AS a
    # home verdict, which is how a console tells "answered" from "ignored by
    # a robot that predates the bit".
    for r in (ArmResult.DISARMED_HOME, ArmResult.HOME_NO_CAL,
              ArmResult.HOME_LOW_BATT, ArmResult.HOME_BUS_FAILED,
              ArmResult.HOME_PENDING, ArmResult.HOME_NOT_REACHED,
              ArmResult.RAIL_DOWN):
        assert is_home_result(r)
        why = diag_reason(pack_diag(False, True, r))
        assert "reset" in why and "unknown to this client" not in why
    for r in (ArmResult.ACCEPTED, ArmResult.REFUSED_NO_CAL,
              ArmResult.DISARMED_FALL, ArmResult.NONE):
        assert not is_home_result(r)


def test_home_needs_no_arm_and_never_arms():
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_HOME), 1.0)
    assert sup.homes == 1 and not sup.armed
    assert sup.state(1.0) is LinkState.BENCH
    assert not sup.torque_on(1.0)                   # a home ends released
    # Arming afterwards is an ordinary edge, and it hands the bus back to the
    # loop.
    sup.accept(live(seq=3, flags=FLAG_ARM), 2.0)
    assert sup.armed and not sup.holding


def test_tether_run_arms_without_an_edge():
    # The tethered CLI's `run` arms with no frame: a commander holding ARM
    # low keeps it low, and its next frame neither benches nor re-arms.
    sup = Supervisor(arm_allowed=False)
    sup.tether_run()
    assert not sup.armed
    assert diag_arm_result(sup.diag()) is ArmResult.REFUSED_NO_CAL
    sup.arm_allowed = True
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.tether_run()
    assert sup.armed and sup.state(0.0) is not LinkState.BENCH
    sup.accept(live(seq=2, flags=0), 1.0)
    assert sup.armed
    sup.accept(live(seq=3, flags=FLAG_ARM), 2.0)     # 0 -> 1 to a running robot
    sup.accept(live(seq=4, flags=0), 3.0)            # 1 -> 0 benches it
    assert not sup.armed and sup.state(3.0) is LinkState.BENCH


def test_home_ends_a_soft_stops_hold_released():
    # A soft operator stop freezes the joints and HOLDS them; a home after it
    # takes the bus over and, like every home, ends with torque off -- on the
    # robot the readback is followed by a torque-off broadcast whether it
    # passed or failed (cli.cpp homeVerify; control-channel.md).
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 1.0)
    sup.accept(live(seq=3, flags=P.FLAG_STOP), 2.0)
    assert sup.state(2.0) is LinkState.BENCH and sup.torque_on(2.0)
    sup.accept(live(seq=4, flags=FLAG_HOME), 3.0)
    assert sup.homes == 1 and not sup.torque_on(3.0)
    assert diag_arm_result(sup.diag()) is ArmResult.DISARMED_HOME
    assert "torque RELEASED" in diag_reason(sup.diag())


def test_supervisor_boots_benched_and_arms_on_an_edge():
    sup = Supervisor()
    assert sup.state(0.0) is LinkState.BENCH
    assert not sup.torque_on(0.0)
    # A walk command from an unarmed client moves nothing.
    assert not sup.accept(live(seq=1, flags=FLAG_ENABLE), 0.0)
    assert sup.command(1.0) == (0.0, 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 2.0)               # 0 -> 1
    assert sup.state(3.0) is LinkState.LIVE
    assert sup.torque_on(3.0)
    sup.accept(live(seq=3, v=0.4, flags=FLAG_ARM | FLAG_ENABLE), 4.0)
    assert sup.command(5.0) == (0.4, 0.0)
    sup.accept(live(seq=4, flags=0), 6.0)                       # 1 -> 0
    assert sup.state(7.0) is LinkState.BENCH
    assert not sup.torque_on(7.0)
    assert sup.command(7.0) == (0.0, 0.0)


def test_supervisor_tethered_run_survives_an_arm_ignorant_client():
    sup = Supervisor(armed=True)
    for seq in range(1, 20):
        sup.accept(live(seq=seq, flags=FLAG_ENABLE), float(seq))
    assert sup.state(20.0) is LinkState.LIVE


def test_supervisor_refuses_to_arm_without_calibration():
    sup = Supervisor(arm_allowed=False)
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 1.0)
    assert sup.state(2.0) is LinkState.BENCH


def test_supervisor_rearm_is_a_fresh_run():
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM | FLAG_ESTOP), 1.0)
    assert sup.state(2.0) is LinkState.ESTOP
    sup.accept(live(seq=3, flags=FLAG_ESTOP), 3.0)              # disarm
    sup.accept(live(seq=4, flags=FLAG_ARM), 4.0)                # re-arm
    assert sup.state(5.0) is LinkState.LIVE                     # not ESTOP


# -- bench diagnostics -----------------------------------------------------
def test_diag_values_are_append_only():
    # Same rule as LinkState: the wire meaning of an existing value must
    # never move, or an old client mis-reports a new robot.
    assert [(r.name, r.value) for r in ArmResult] == [
        ("NONE", 0), ("ACCEPTED", 1), ("REFUSED_NO_CAL", 2),
        ("DISARMED_FALL", 3), ("DISARMED_HOME", 4), ("HOME_NO_CAL", 5),
        ("HOME_LOW_BATT", 6), ("HOME_BUS_FAILED", 7),
        ("HOME_PENDING", 8), ("HOME_NOT_REACHED", 9),
        ("REFUSED_GAINS", 10), ("REFUSED_POLICY", 11),
        ("DISARMED_FLAIL", 12), ("DISARMED_STOP", 13), ("RAIL_DOWN", 14)]
    assert DIAG_RUN == 1 and DIAG_CAL_OK == 2 and DIAG_ARM_SHIFT == 4


def test_diag_packs_the_three_facts_into_one_byte():
    d = pack_diag(False, False, ArmResult.REFUSED_NO_CAL)
    assert not d & DIAG_RUN and not d & DIAG_CAL_OK
    assert diag_arm_result(d) is ArmResult.REFUSED_NO_CAL
    d = pack_diag(True, True, ArmResult.ACCEPTED)
    assert d & DIAG_RUN and d & DIAG_CAL_OK
    assert diag_arm_result(d) is ArmResult.ACCEPTED
    assert pack_diag(False, False, ArmResult.NONE) == 0   # boot state


def test_diag_reason_names_the_gate_that_actually_refused():
    d = pack_diag(False, False, ArmResult.REFUSED_NO_CAL)
    assert "REFUSED" in diag_reason(d)
    assert "no as-built calibration in NVS" in diag_reason(d)
    # Uncalibrated but nobody has tried yet: warn BEFORE the operator waits.
    assert "REFUSED" in diag_reason(pack_diag(False, False, ArmResult.NONE))
    assert "ready to arm" in diag_reason(pack_diag(False, True,
                                                   ArmResult.NONE))
    # Plan B: a servo whose gains read back wrong (or not at all) says so,
    # instead of reading like a calibration problem.
    g = diag_reason(pack_diag(False, True, ArmResult.REFUSED_GAINS))
    assert "REFUSED" in g and "gains" in g and "calibration" not in g
    # An untrained test net compiled in (a policy profile) says that, too.
    p = diag_reason(pack_diag(False, True, ArmResult.REFUSED_POLICY))
    assert "REFUSED" in p and "not a policy" in p and "calibration" not in p


def test_diag_from_a_newer_firmware_is_not_mistaken_for_an_old_reason():
    # Reason 15 does not exist yet. A client that guessed would send someone
    # to re-run `cal` for a fault that has nothing to do with calibration.
    future = 0xF0 | DIAG_CAL_OK
    assert diag_arm_result(future) is None
    assert "unknown to this client" in diag_reason(future)


def test_diag_rides_seq_echo_only_while_benched():
    # The whole compatibility argument: seq_echo is "the seq the robot
    # APPLIED", and a benched loop applies nothing, so only there is the
    # field free. Everywhere else it must stay a sequence number.
    d = pack_diag(False, False, ArmResult.REFUSED_NO_CAL)
    t = Telemetry(seq_echo=d, state=LinkState.BENCH, vbat_v=11.4, up_z=0.0,
                  vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0)
    assert decode_telemetry(encode_telemetry(t)).diag == d
    live_t = t._replace(state=LinkState.LIVE, seq_echo=1234)
    assert decode_telemetry(encode_telemetry(live_t)).diag == 0
    assert decode_telemetry(encode_telemetry(live_t)).seq_echo == 1234


def test_diag_frame_still_decodes_on_a_client_that_knows_nothing_of_it():
    # A commander that knows nothing of the diag sees an ordinary frame with a
    # small seq_echo -- indistinguishable from a fresh boot, and never a false
    # servo fault.
    t = Telemetry(seq_echo=pack_diag(False, True, ArmResult.REFUSED_NO_CAL),
                  state=LinkState.BENCH, vbat_v=11.4, up_z=0.0, vx_est=0.0,
                  wz_est=0.0, servo_err=0, loop_late_pct=0)
    wire = encode_telemetry(t)
    assert len(wire) == TLM_LEN and wire[2] == P.VERSION
    got = decode_telemetry(wire)
    assert got.servo_err == 0 and got.loop_late_pct == 0


def test_supervisor_publishes_the_refusal_it_just_made():
    # The incident this closes: ARM frames for seconds, robot stays BENCH,
    # and the only way to learn why was the tether.
    sup = Supervisor(arm_allowed=False)
    assert diag_arm_result(sup.diag()) is ArmResult.NONE
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 1.0)
    assert sup.state(2.0) is LinkState.BENCH
    assert diag_arm_result(sup.diag()) is ArmResult.REFUSED_NO_CAL
    assert not sup.diag() & DIAG_CAL_OK
    assert sup.seq_echo(2.0) == sup.diag()             # it rides seq_echo
    assert "no as-built calibration in NVS" in diag_reason(sup.diag())


def test_supervisor_seq_echo_is_a_real_sequence_once_armed():
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=7, flags=FLAG_ARM), 1.0)
    assert sup.state(2.0) is LinkState.LIVE
    assert sup.seq_echo(2.0) == 7
    assert diag_arm_result(sup.diag()) is ArmResult.ACCEPTED
    assert sup.diag() & DIAG_RUN
    sup.accept(live(seq=8, flags=0), 3.0)              # disarm
    assert sup.state(4.0) is LinkState.BENCH
    assert not sup.diag() & DIAG_RUN
    assert "disarmed on request" in diag_reason(sup.seq_echo(4.0))


def test_bench_state_is_last_on_the_wire():
    # Append-only enum: BENCH must not have displaced anything.
    assert list(LinkState)[-1] is LinkState.BENCH
    assert list(LinkState).index(LinkState.FALLEN) == 6
    assert len(LinkState.BENCH.value) <= 5


# -- extended telemetry: mirror mode (docs/mirror-mode.md) -----------------
def _tlm(**kw):
    base = dict(seq_echo=1, state=LinkState.LIVE, vbat_v=12.0, up_z=1.0,
                vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0)
    base.update(kw)
    return Telemetry(**base)


def test_joint_angles_round_trip():
    q = tuple(0.1 * i - 0.5 for i in range(NUM_JOINTS))
    wire = encode_telemetry(_tlm(joints=q))
    assert len(wire) == TLM_LEN_EXT
    back = decode_telemetry(wire)
    assert back.joints == pytest.approx(q, abs=1e-3)
    # ... and the classic body is untouched by the extra channels.
    assert back.state is LinkState.LIVE and back.vbat_v == pytest.approx(12.0)


def test_not_asking_changes_nothing():
    """The property every existing commander depends on.

    A robot that is not asked for joint angles must beacon the classic frame,
    byte for byte -- otherwise bimo_tui, commander.py and both twins go blind
    at once, which is why this frame is requested rather than volunteered.
    ("Classic" is the 31 B stamped frame.)
    """
    t = _tlm()
    assert len(encode_telemetry(t)) == TLM_LEN
    assert decode_telemetry(encode_telemetry(t)).joints == ()


def test_a_length_between_the_four_is_refused():
    wire = encode_telemetry(_tlm(joints=(0.0,) * NUM_JOINTS))
    for bad in (wire[:TLM_LEN + 2], wire[:-1], wire + b"\x00",
                wire[:28], wire[:48], wire[:TLM_LEN - 1]):
        with pytest.raises(ProtocolError):
            decode_telemetry(bad)


def test_the_crc_covers_the_joints():
    q = [0.0] * NUM_JOINTS
    wire = bytearray(encode_telemetry(_tlm(joints=tuple(q))))
    wire[TLM_LEN] ^= 0x01                  # flip a bit inside a joint field
    with pytest.raises(ProtocolError):
        decode_telemetry(bytes(wire))


def test_wrong_joint_count_is_refused():
    with pytest.raises(ProtocolError):
        encode_telemetry(_tlm(joints=(0.0, 0.0)))


def test_pose_is_a_level_and_does_not_disturb_the_other_flags():
    c = decode_command(encode_command(1, 0.0, 0.0, FLAG_ARM | FLAG_POSE))
    assert c.pose and c.arm and not c.enabled and not c.estop
    assert not decode_command(encode_command(2, 0.0, 0.0, FLAG_ARM)).pose
    # Bit 3, so it cannot collide with the three that predate it.
    assert FLAG_POSE == 8


# -- the attitude block (2026-09-03) ----------------------------------------
# up_z alone is how FAR from upright, never which way. FLAG_ATT adds up_x/up_y
# so mirror mode can draw the robot in the attitude it is actually in.

def test_attitude_block_is_additive():
    """The two frames that existed before must not have changed one byte.

    The robot is the SENDER here, so a client that meets a length it does not
    know drops the frame. That is why the block is requested rather than
    volunteered, and why this asserts on the PREFIX rather than just on the
    round trip.
    """
    base = dict(seq_echo=4242, state=P.LinkState.LIVE, vbat_v=11.4,
                up_z=0.887, vx_est=0.4, wz_est=-0.25, servo_err=0,
                loop_late_pct=3)
    plain = P.encode_telemetry(P.Telemetry(**base))
    assert len(plain) == P.TLM_LEN

    att = P.encode_telemetry(P.Telemetry(**base, up_xy=(0.45, -0.10)))
    assert len(att) == P.TLM_LEN_ATT
    assert att[:TLM_LEN - 2] == plain[:TLM_LEN - 2]   # only the CRC moved

    got = P.decode_telemetry(att)
    assert got.up_xy == pytest.approx((0.45, -0.10), abs=1e-3)
    assert got.up_z == pytest.approx(0.887, abs=1e-3)
    assert got.joints == ()

    joints = tuple(0.1 * i - 0.4 for i in range(P.NUM_JOINTS))
    pose_only = P.encode_telemetry(P.Telemetry(**base, joints=joints))
    both = P.encode_telemetry(
        P.Telemetry(**base, joints=joints, up_xy=(0.45, -0.10)))
    assert len(pose_only) == P.TLM_LEN_EXT
    assert len(both) == P.TLM_LEN_EXT_ATT
    assert both[:P.TLM_LEN_EXT - 2] == pose_only[:P.TLM_LEN_EXT - 2]

    g2 = P.decode_telemetry(both)
    assert g2.joints == pytest.approx(joints, abs=1e-3)
    assert g2.up_xy == pytest.approx((0.45, -0.10), abs=1e-3)

    # A frame nobody asked attitude for reports NONE -- not zeros, which would
    # read as "perfectly upright".
    assert P.decode_telemetry(plain).up_xy == ()

    for bad_len in (P.TLM_LEN_ATT - 1, 42, P.TLM_LEN_EXT + 1):
        with pytest.raises(P.ProtocolError):
            P.decode_telemetry(both[:bad_len])


def test_receive_buffer_outsizes_every_telemetry_frame():
    """A receiver sized to exactly the longest frame could not tell an
    oversize datagram from a valid one: UDP truncates silently. One byte more
    and an oversize datagram arrives oversize, and decode refuses it."""
    assert P.TLM_RECV_BYTES > max(P.TLM_LENS)


def test_att_flag_is_its_own_bit():
    c = P.decode_command(P.encode_command(1, 0.0, 0.0, P.FLAG_ATT))
    assert c.att and not c.pose and not c.arm and not c.home
    c2 = P.decode_command(
        P.encode_command(2, 0.0, 0.0, P.FLAG_POSE | P.FLAG_ATT))
    assert c2.att and c2.pose


def test_attitude_frame_matches_firmware():
    """Pinned to the same literal firmware/host/test_protocol.cpp asserts.

    Two encoders that only ever check themselves agree perfectly right up
    until they don't; the house rule is that the port is diffed against a
    number, not against whatever the other side said.
    """
    # Pinned to link/protocol.py's encoder, version 2: the u32 servo_err at
    # 16, loop_late_pct at 20, the u64 t_us (zero here -- never synced) at 21,
    # then the att block, then the CRC. Same literal as
    # firmware/host/test_protocol.cpp asserts; re-pin both when the layout
    # changes.
    want = bytes.fromhex(
        "4254020092100000ec2c7703900106ff0000000003"
        "0000000000000000c2019cff044d")
    got = P.encode_telemetry(P.Telemetry(
        seq_echo=4242, state=P.LinkState.LIVE, vbat_v=11.5, up_z=0.887,
        vx_est=0.4, wz_est=-0.25, servo_err=0, loop_late_pct=3,
        up_xy=(0.45, -0.10)))
    assert got == want


# -- the power block (issue #109) --------------------------------------------
# FLAG_PWR adds the INA219 pack voltage, battguard's level, and power lite's
# RAIL_V / ESTOP_N / SERVO_EN, so the operator and the Pi see the battery
# whether or not the servo bus is up.

def test_power_block_is_additive():
    base = dict(seq_echo=4242, state=P.LinkState.LIVE, vbat_v=11.4,
                up_z=0.887, vx_est=0.4, wz_est=-0.25, servo_err=0,
                loop_late_pct=3)
    pwr = P.Power(pack_mv=11840, batt=P.BattLevel.WARN.value,
                  flags=P.PWR_LITE | P.PWR_SERVO_EN | P.PWR_RAIL_VALID,
                  rail_mv=11720)
    joints = tuple(0.1 * i - 0.4 for i in range(P.NUM_JOINTS))
    for kw, want_len in ((dict(), P.TLM_LEN), (dict(up_xy=(0.45, -0.1)), P.TLM_LEN_ATT),
                         (dict(joints=joints), P.TLM_LEN_EXT),
                         (dict(joints=joints, up_xy=(0.45, -0.1)), P.TLM_LEN_EXT_ATT)):
        plain = P.encode_telemetry(P.Telemetry(**base, **kw))
        withp = P.encode_telemetry(P.Telemetry(**base, **kw, pwr=pwr))
        assert len(plain) == want_len
        assert len(withp) == want_len + P.TLM_PWR_BYTES
        assert withp[:want_len - 2] == plain[:want_len - 2]   # only the CRC moved
        got = P.decode_telemetry(withp)
        assert got.pwr == pwr
        assert len(got.joints) == len(kw.get("joints", ()))
        assert len(got.up_xy) == len(kw.get("up_xy", ()))
        # A frame nobody asked power for reports none, not a 0 V pack.
        assert P.decode_telemetry(plain).pwr is None
    assert len(set(P.TLM_LENS)) == 8
    assert max(P.TLM_LENS) == 75


def test_power_fields():
    p = P.Power(pack_mv=11840, batt=1, flags=P.PWR_LITE | P.PWR_RAIL_VALID,
                rail_mv=11720)
    assert p.pack_v == pytest.approx(11.84)
    assert p.level is P.BattLevel.WARN
    assert p.lite and p.rail_v == pytest.approx(11.72)
    none = P.Power(pack_mv=0, batt=0, flags=0, rail_mv=11720)
    assert none.pack_v is None          # 0 is "no reading"
    assert none.rail_v is None          # not a power-lite image
    assert P.Power(0, 9, 0, 0).level is None   # a newer firmware's level
    with pytest.raises(P.ProtocolError):
        P.encode_telemetry(P.Telemetry(
            seq_echo=1, state=P.LinkState.LIVE, vbat_v=11.4, up_z=1.0,
            vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0,
            pwr=P.Power(70000, 0, 0, 0)))


def test_power_block_rejects_bad_lengths_and_bits():
    t = P.Telemetry(seq_echo=1, state=P.LinkState.BENCH, vbat_v=0.0, up_z=1.0,
                    vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0,
                    pwr=P.Power(11840, 0, 0, 0))
    wire = P.encode_telemetry(t)
    for bad_len in (P.TLM_LEN + P.TLM_PWR_BYTES - 1, P.TLM_LEN + P.TLM_PWR_BYTES + 1,
                    max(P.TLM_LENS) + 1):
        with pytest.raises(P.ProtocolError):
            P.decode_telemetry((wire + b"\x00" * 64)[:bad_len])
    bad = bytearray(wire)
    bad[P.TLM_LEN - 2] ^= 0x01            # inside the block
    with pytest.raises(P.ProtocolError):
        P.decode_telemetry(bytes(bad))


def test_pwr_flag_is_its_own_bit():
    assert P.FLAG_PWR == 0x80
    c = P.decode_command(P.encode_command(1, 0.0, 0.0, P.FLAG_PWR))
    assert c.pwr and not (c.pose or c.att or c.arm or c.home or c.stop
                          or c.estop or c.enabled)


def test_power_frame_matches_firmware():
    """Pinned to the same literal firmware/host/test_protocol.cpp asserts."""
    want = bytes.fromhex(
        "42540207310000000000e8030000000000000000"
        "000000000000000000402e0115d400e785")
    got = P.encode_telemetry(P.Telemetry(
        seq_echo=0x31, state=P.LinkState.BENCH, vbat_v=0.0, up_z=1.0,
        vx_est=0.0, wz_est=0.0, servo_err=0, loop_late_pct=0,
        pwr=P.Power(11840, 1, P.PWR_LITE | P.PWR_ESTOP | P.PWR_RAIL_VALID, 212)))
    assert got == want


def test_vbat_millivolt_round_trip():
    """mV -> float32 -> wire -> mV is the identity (issue #54).

    The robot holds the pack voltage as an integer millivolt count
    (shared.h: std::atomic<uint16_t> vbat_mv) and hands encodeTelemetry a
    float32 of it. float32(11400 / 1000) is 11.399999619 V, so an encoder
    that truncates puts 11399 on the wire -- one millivolt lost on every
    beacon, and, worse, a C++ port that no longer agrees byte-for-byte with
    this reference on an ordinary 3S reading. Both encoders round.
    """
    import numpy as np
    mvs = list(range(0, 65536, 7)) + [11400, 11100, 9900, 3700, 8191, 65535]
    for mv in mvs:
        as_float32 = float(np.float32(mv / 1000.0))
        t = P.Telemetry(seq_echo=0, state=P.LinkState.LIVE, vbat_v=as_float32,
                        up_z=1.0, vx_est=0.0, wz_est=0.0, servo_err=0,
                        loop_late_pct=0)
        (on_wire,) = struct.unpack_from("<H", P.encode_telemetry(t), 8)
        assert on_wire == mv, f"{mv} mV -> float32 -> {on_wire} mV"


def test_vbat_saturates():
    """Out-of-range volts clamp into the u16 rather than wrapping."""
    for volts, want in ((-1.0, 0), (0.0, 0), (99.0, 65535)):
        t = P.Telemetry(seq_echo=0, state=P.LinkState.LIVE, vbat_v=volts,
                        up_z=1.0, vx_est=0.0, wz_est=0.0, servo_err=0,
                        loop_late_pct=0)
        (on_wire,) = struct.unpack_from("<H", P.encode_telemetry(t), 8)
        assert on_wire == want


# -- operator stop (2026-11-01) ---------------------------------------------
# FLAG_STOP: a stop button's frames, out of band -- no latch or watchdog sees
# them, so a second sender can stop the robot without fighting a commander.

def test_stop_flag_is_bit_6_and_disturbs_no_other():
    assert P.FLAG_STOP == 64
    assert P.FLAG_STOP not in (FLAG_ENABLE, FLAG_ESTOP, FLAG_ARM, P.FLAG_POSE,
                               FLAG_HOME, P.FLAG_ATT)
    c = decode_command(encode_command(1, 0.0, 0.0, P.FLAG_STOP | FLAG_ESTOP))
    assert c.stop and c.estop and not c.arm and not c.enabled and not c.home
    assert not decode_command(encode_command(2, 0.0, 0.0, FLAG_ESTOP)).stop


def test_hard_stop_ends_a_tethered_run_with_no_commander():
    # The first policy stand: armed by the tethered `run`, no radio sender,
    # so the latch has never seen a frame. A stop button's first frame ends
    # the run and torque goes off.
    sup = Supervisor(armed=True)
    assert sup.torque_on(0.0)
    sup.accept(live(seq=0, flags=P.FLAG_STOP | FLAG_ESTOP), 1.0)
    assert sup.state(1.0) is LinkState.BENCH and not sup.torque_on(1.0)
    assert diag_arm_result(sup.diag()) is ArmResult.DISARMED_STOP
    assert "operator STOP" in diag_reason(sup.diag())


def test_soft_stop_ends_the_run_holding_torque():
    sup = Supervisor(armed=True)
    sup.accept(live(seq=0, flags=P.FLAG_STOP), 1.0)
    assert sup.state(1.0) is LinkState.BENCH
    assert sup.torque_on(1.0)                       # held, not limp
    assert diag_arm_result(sup.diag()) is ArmResult.DISARMED_STOP


def test_stop_does_not_fight_a_running_commander():
    # A commander holds ARM=1 at 20 Hz; the stop button sends ARM=0 frames
    # between them. Were those fed to the ArmLatch, every pair would be a
    # bench edge then an ARM edge -- a re-arm, a fresh watchdog, a fresh run.
    sup = Supervisor()
    sup.accept(live(seq=1, flags=0), 0.0)
    sup.accept(live(seq=2, flags=FLAG_ARM), 1.0)
    assert sup.state(1.0) is LinkState.LIVE
    seq = 3
    for k in range(20):
        sup.accept(live(seq=seq, flags=FLAG_ARM | FLAG_ENABLE), 2.0 + k)
        seq += 1
        sup.accept(live(seq=k, flags=P.FLAG_STOP | FLAG_ESTOP), 2.5 + k)
        assert sup.state(3.0 + k) is LinkState.BENCH, k
        assert not sup.torque_on(3.0 + k)
    # The commander's level never changed, so it made no edge: still benched
    # until that operator deliberately drops and raises ARM again.
    assert diag_arm_result(sup.diag()) is ArmResult.DISARMED_STOP
    sup.accept(live(seq=seq, flags=0), 30.0)
    sup.accept(live(seq=seq + 1, flags=FLAG_ARM), 31.0)
    assert sup.state(31.0) is LinkState.LIVE


def test_flail_and_stop_reasons_name_themselves():
    f = diag_reason(pack_diag(False, True, ArmResult.DISARMED_FLAIL))
    assert "FLAIL" in f and "HELD" in f and "REFUSED" not in f
    s = diag_reason(pack_diag(False, True, ArmResult.DISARMED_STOP))
    assert "STOP" in s and "REFUSED" not in s
