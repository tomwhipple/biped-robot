"""torso_screws_v9: every screw joint of torso v9, and whether its screw fits.

SCREWS() lists the screws: where the head seats, which parts it clamps, what it
threads into, its length (named in dimensions_v6). measure() takes the joint's
stack from the parts' SOLIDS, not from the numbers they were drawn with, so a
plate, boss or hole that changes without its screw is found:

  seat     how far a flat head sinks below the face: the countersinks are
           CASE_CS_D across, wider than the head, so the screw goes in that much deeper
  clamp    head face .. far face of the clamped parts
  gap      air between them and the threaded part
  engage   thread in the insert (at most its length) or in the pilot
  free     tip .. the first thing behind it (the hole's floor, a pack, a servo),
           with the smallest head the standard allows

check() fails a screw that has too little thread, that comes closer than
FREE_MIN to what is behind it, whose insert's hole is blocked, whose pilot is not a pilot (a
self-tapper needs plastic round its thread and none in its core), whose head is proud of its
countersink, or whose head or shank meets any other part, stand-in or lead route.

ORDER is the order the torso goes together in: what each step adds and which screws it drives.
access() runs a driver (D.ACCESS_D across, DRIVER_REACH long) back out of every screw's head
against everything in place at its step, and says for each joint what has to wait for it.

    .venv/bin/python cad/v6/torso_screws_v9.py             # the table and the checks
    .venv/bin/python cad/v6/torso_screws_v9.py --markdown  # the table for the documents
    .venv/bin/python cad/v6/torso_screws_v9.py --order     # the order's table for the documents
"""
from __future__ import annotations

import math
import os
import statistics
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]

from build123d import Align, Cylinder, Edge, Location, Plane  # noqa: E402
import dimensions_v6 as V  # noqa: E402
import torso_v9 as T  # noqa: E402

D = V.D
INSERT_HOLE_D = {"M2.5": T.INS_D, "M3": T.KD}
INSERT_L = {"M2.5": 4.0, "M3": 4.0}            # M2.5: Hanglife HLTI-M2.5-001 (torso_v9.INS_D). M3: the shortest in the kit (4-6): TO MEASURE
SIZE = {"M2": 2.0, "M2.5": 2.5, "M3": 3.0}
ENGAGE_MIN = {"insert": 1.0, "tap": 0.8}       # x the screw's diameter: in brass; in printed plastic or the servo's case (torso_v8's MIN_BITE, 2.0)
FREE_MIN = 0.3                                 # tip to whatever is behind it: the length tolerance of a screw this size
PILOT_RIM, PILOT_CORE = 0.1, 0.78              # a self-tapper's pilot: the thread's outer 0.1 is in plastic; this much of its diameter is open
DRIVER_REACH = 100.0                           # a driver's shaft, back out of the head along the screw
SLIM_DRIVER_D = 5.0                            # a slim shaft, where D.ACCESS_D does not pass
RING = 2.9                                     # stacks are measured along lines this far off the axis: outside the countersinks, inside the bosses
AZIMUTHS = 8


def SCREWS():
    """{name, joint, size, head, length, pos, axis, through, into, thread}: pelvis frame; pos is on the
    clamped part's outer face, axis points head -> tip; through and into are names in solids().
    depth: a hole the stand-in does not have. free_min: a joint that does not keep FREE_MIN (see the record)."""
    import yaw_bearing_housing as H
    out = []

    def add(joint, pts, size, head, length, axis, through, into, thread, **k):
        for i, p in enumerate(pts):
            out.append(dict(name=f"{joint} {i + 1}", joint=joint, size=size, head=head, length=length, pos=p,
                            axis=axis, through=through, into=into, thread=thread, **k))

    up, down, fwd, aft = (0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0)
    body = ("M2.5", "flat", V.BODY_SCREW_L)
    add("frame's feet, down into the pelvis", [(x, y, T.ZC + T.FOOT_T) for x, y in T.PEL_S], *body, down, ["frame_v9"], "pelvis_v9", "tap")
    add("tray to the pelvis", [(T.TW[0], y, z) for y, z in T.TRAY_P], *body, fwd, ["tray_v9"], "pelvis_v9", "tap")
    add("tray to the bulkhead", [(T.TW[0], y, z) for y, z in T.TRAY_F], *body, fwd, ["tray_v9"], "frame_v9", "tap")
    add("deck to the frame", [(x, y, T.TOP) for x, y in T.ROOF_S], *body, down, ["roof_v9"], "frame_v9", "tap")
    add("switch panel to the frame", [(x, y, T.TOP) for x, y in T.PAN_S], *body, down, ["switch_panel_v9"], "frame_v9", "tap")
    add("front cover to the frame", [(T.XF + T.W, s * T.FC_Y, T.FCZ) for s in (1, -1)], *body, aft, ["front_cover_v9"], "frame_v9", "tap")
    add("front cover to the pelvis", [(T.XF + T.W, y, z) for y, z in T.COV_P], *body, aft, ["front_cover_v9"], "pelvis_v9", "tap")
    housing = [s["pos"] for s in H.SCREWS()]
    for part, front in (("tray_v9", False), ("pelvis_v9", True)):
        add(f"bearing housing to the {part[:-3]}", [p for p in housing if (p[:2] == V.YAW_HOUSING_SCREW_FRONT) == front],
            "M2.5", "flat", V.YAW_HOUSING_SCREW_L, up, ["yaw_bearing_housing"], part, "tap")
    add("Pi to the bulkhead", [(T.PI_X1, y, z) for y in T.PI_HOLES_Y for z in T.PI_HOLES_Z],
        "M2.5", "standoff", V.PI_STANDOFF_MALE, aft, ["pi4"], "frame_v9", "insert")
    add("power lite and carrier to the frame", [(T.XP, y, z) for y, z in T.PL_HOLES],
        "M2.5", "pan", V.CARRIER_SCREW_L, fwd, ["power_lite", "bms_carrier_v9"], "frame_v9", "insert")
    add("rear door to the switch panel", [(T.XA - T.W, T.KY, T.KZ)],
        "M3", "thumb", V.REAR_DOOR_SCREW_L, fwd, ["rear_door_v9"], "switch_panel_v9", "insert")
    # nothing shorter holds and nothing longer fits: 0.1 is left in a 3.0 hole under the smallest head
    add("yaw servos to the cell ceilings",
        [(xr, by + s * D.CASE_HOLE_LAT, T.ZC) for by in T.HIPS for xr in D.YAW_CASE_HOLES_IDLER for s in (1, -1)],
        "M2.5", "flat", V.STATOR_SCREW_L, down, ["pelvis_v9"], "yaw_servos", "tap", depth=V.CASE_HOLE_DEPTH_IDLER, free_min=0.0)
    for part, win, s in (("sd_door_v9", T.SD_WIN, -1), ("usb_door_v9", T.USB_WIN, 1)):
        x, z = T._door_screw(win)
        add(f"{part[:-8]} door to the frame", [(x, s * T.HY, z)], "M2.5", "flat", V.SIDE_DOOR_SCREW_L, (0, -s, 0), [part], "frame_v9", "tap")
    x1 = T.CAR[1] + V.PCM_PCB_T + 0.1 + T.HOLD_T
    add("protection board's holder to the carrier", [(x1, 0.0, z) for z in T._holder_screws()],
        "M2", "flat", V.HOLDER_SCREW_L, aft, ["bms_holder_v9"], "bms_carrier_v9", "tap")
    import assembly_v6 as A
    if A.arms_on():
        import shoulder_girdle_v6 as G
        # the pilot's floor is 0.9 of deck rail, which a self-tapper's tip may mark
        add("shoulder girdle to the deck", [(x, y, T.TOP + G.BASE_T) for x, y in V.GIRDLE_PILOT_XY],
            "M2.5", "flat", V.GIRDLE_DECK_SCREW_L, down, ["shoulder_girdle_v6"], "roof_v9", "tap", free_min=0.0)
    return out


def solids():
    """name -> solid: the torso's prints and every stand-in, in place."""
    import assembly_v6 as A
    S = T.parts()
    if not A.arms_on():
        S["roof_v9"] = T.roof_v9(False)
    S.update({n: s for n, (s, _) in T.mocks().items() if n != "door_screw"})   # that one is a screw
    return S


def _frame(sc, t=0.0):
    """The joint's plane t along the screw: its z axis points head -> tip."""
    return Plane(origin=tuple(p + t * a for p, a in zip(sc["pos"], sc["axis"])), z_dir=sc["axis"])


def _spans(solid, sc, r=0.0, az=0.0, t0=-0.5, t1=40.0):
    """[(start, end)] along the screw, mm from the head's face, where a line r off its axis is inside solid."""
    f = _frame(sc)
    a, b = (f.from_local_coords((r * math.cos(az), r * math.sin(az), t)) for t in (t0, t1))
    hit = solid & Edge.make_line(a, b)
    if hit is None:
        return []
    out = []
    for e in hit.edges():
        q = sorted(f.to_local_coords(v.center()).Z for v in e.vertices())
        if q[-1] - q[0] < 1e-4:
            continue
        out.append((q[0], q[-1]))
    out.sort()
    joined = out[:1]
    for a, b in out[1:]:
        if a - joined[-1][1] < 1e-3:
            joined[-1] = (joined[-1][0], max(b, joined[-1][1]))
        else:
            joined.append((a, b))
    return joined


def _ring(solid, sc, r):
    return [_spans(solid, sc, r, 2 * math.pi * k / AZIMUTHS) for k in range(AZIMUTHS)]


_BOX = {}                                      # id(solid) -> (solid, its bounding box)


def _near(solid, sc, r=4.0, reach=40.0):
    """Whether solid's bounding box comes within r of the screw's axis, from its head to reach."""
    b = _BOX.get(id(solid))
    if b is None or b[0] is not solid:
        b = _BOX[id(solid)] = (solid, solid.bounding_box())
    b = b[1]
    for lo, hi, p, a in zip(b.min, b.max, sc["pos"], sc["axis"]):
        u, v = sorted((p - 4 * a * (1 if reach > 0 else -1), p + reach * a))
        if lo > v + r or hi < u - r:
            return False
    return True


def _cyl(sc, r, t0, t1):
    c = Cylinder(r, t1 - t0, align=(Align.CENTER, Align.CENTER, Align.MIN))
    return c.moved(Location(_frame(sc, t0)))


def measure(sc, S):
    """The joint's stack from the solids S: the docstring's numbers, and `problems`, a list of strings."""
    bad, L, d = [], sc["length"], SIZE[sc["size"]]
    free_min = sc.get("free_min", FREE_MIN)
    first = S[sc["through"][0]]
    N = {n: s for n, s in S.items() if n in sc["through"] or n == sc["into"] or _near(s, sc)}
    head = V.SCREW_HEADS.get((sc["size"], sc["head"]))
    most = lambda v: len(v) > AZIMUTHS // 2                            # noqa: E731  a wall or a window beside the joint may cut the rest
    # the head's seat
    sink = [0.0, 0.0]                                                  # the largest head, the smallest
    if sc["head"] == "flat":
        for i in (0, 1):
            starts = [s[0][0] for s in _ring(first, sc, head[i] / 2) if s]
            if most(starts):
                sink[i] = statistics.median_low(starts)
            elif i == 0:
                bad.append(f"nothing under the head: {sc['through'][0]} has a hole there")
        if not -1e-3 <= sink[0] <= 1.0:
            bad.append(f"a {head[0]} flat head does not sit in its countersink (rim {sink[0]:.2f} below the face)")
    # the clamped parts, one after the other
    t = 0.0
    for n in sc["through"]:
        ends = [b for spans in _ring(S[n], sc, RING) for a, b in spans if abs(a - t) < 0.06]
        if not most(ends):
            bad.append(f"{n} is not there to clamp at {t:.2f}")
        t = statistics.median_low(ends) if ends else t
    clamp = t
    # the threaded part
    into = [next(((a, b) for a, b in spans if a > clamp - 0.06), None) for spans in _ring(S[sc["into"]], sc, RING)]
    into = [ab for ab in into if ab]
    if not most(into):
        bad.append(f"no {sc['into']} behind the clamped parts")
        into = into or [(clamp, clamp)]
    mouth, far = min(a for a, _ in into), statistics.median_low([b for _, b in into])
    # what is behind the tip: the hole's floor, or whatever an open hole looks at
    if "depth" in sc:
        behind, what = mouth + sc["depth"], "the case hole's floor"
    else:
        behind, what = min(((max(a, mouth), n) for n, s in N.items() if n not in sc["through"]
                            for a, b in _spans(s, sc) if b > mouth + 0.05), default=(float("inf"), "nothing"))
        if what == sc["into"]:
            what = "the hole's floor"
    hole = min(behind, far) - mouth                                    # where a thread can be
    if sc["thread"] == "insert" and hole < INSERT_L[sc["size"]]:
        bad.append(f"the insert's hole is {hole:.2f} deep, the insert {INSERT_L[sc['size']]:.1f}")
    if sc["thread"] == "insert":                                       # the whole hole, not only its axis, down to the insert's end
        plug = T.vol(_cyl(sc, INSERT_HOLE_D[sc["size"]] / 2 - 0.05, mouth + 0.02, mouth + INSERT_L[sc["size"]]), S[sc["into"]])
        if plug > 0.05:
            bad.append(f"the insert's hole is blocked: {plug:.1f} mm3 of {sc['into']} in it")
    thread = min(hole, INSERT_L[sc["size"]]) if sc["thread"] == "insert" else hole
    tip, deep = L + sink[0], L + sink[1]
    engage = min(tip - mouth, thread)
    if sc["thread"] == "tap" and "depth" not in sc and engage > 0.5:   # a pilot: plastic round the thread, none in its core
        a, b = mouth + 0.25, mouth + engage - 0.05
        rim = _cyl(sc, d / 2, a, b) - _cyl(sc, d / 2 - PILOT_RIM, a - 1, b + 1)
        bite = T.vol(rim, S[sc["into"]]) / rim.volume
        if bite < 0.9:
            bad.append(f"no pilot: the hole in {sc['into']} is wider than the thread ({100 * bite:.0f} % of its rim is plastic)")
        core = _cyl(sc, PILOT_CORE * d / 2, a, b)
        if T.vol(core, S[sc["into"]]) > 0.02 * core.volume:
            bad.append(f"no pilot: {sc['into']} is solid where the screw goes")
    need = ENGAGE_MIN[sc["thread"]] * d
    if engage < need - 1e-6:
        bad.append(f"{engage:.2f} mm of thread, needs {need:.2f}")
    free = behind - deep
    if free < free_min - 1e-6:
        bad.append(f"the tip is {free:.2f} from {what}, needs {free_min:.2f}")
    # the shank past the thread's mouth, and a head that stands on the face, against everything
    skip = set(sc["through"]) | ({sc["into"]} if sc["thread"] == "tap" else set())
    if deep > mouth + 0.1:
        shank = _cyl(sc, d / 2, mouth + 0.1, deep)
        bad += [f"the shank meets {n}" for n, s in N.items() if n not in skip and T.vol(shank, s) > 0.02]
    if sc["head"] == "pan":
        h = _cyl(sc, head[0] / 2, -head[2], -0.02)
        bad += [f"the head meets {n}" for n, s in N.items() if T.vol(h, s) > 0.02]
        bad += [f"the head is in the way of the lead {n}" for n, p in T.lead_routes().items()
                if any(T.vol(h, T._lead_rod(a, b)) > 0.02 for a, b in zip(p[1:-2], p[2:-1]))]
    return dict(sink=sink[0], clamp=clamp, gap=mouth - clamp, hole=hole, engage=engage, free=free, behind=what, problems=bad)


# The order the torso goes together in (docs/assembly.md's sections): what each step adds, in
# solids()' names, and the joints it drives. bench: done on the bench, with nothing else there.
ORDER = [
    dict(step="7a", title="the frame down onto the pelvis", adds=["pelvis_v9", "frame_v9"],
         joints=["frame's feet, down into the pelvis"]),
    dict(step="7b", title="the yaw servos up into their cells", adds=["yaw_servos"],
         joints=["yaw servos to the cell ceilings"]),
    dict(step="7c", title="the battery tray onto the pelvis's aft wall", adds=["tray_v9"],
         joints=["tray to the pelvis", "tray to the bulkhead"]),
    dict(step="7e", title="the bearing housing up under the cells", adds=["yaw_bearing_housing"],
         joints=["bearing housing to the tray", "bearing housing to the pelvis"]),
    dict(step="9a", title="the Pi onto the bulkhead, the General Driver onto the Pi",
         adds=["plug_yaw_L", "plug_yaw_R", "pi4", "stack_standoffs", "general_driver", "plug_H1", "plug_H5", "plug_spare40", "plug_audio"],
         joints=["Pi to the bulkhead"], before=["stack_standoffs", "general_driver", "plug_H1", "plug_H5", "plug_spare40"]),   # the standoffs are the screws
    dict(step="9a", title="the front cover", adds=["front_cover_v9"],
         joints=["front cover to the frame", "front cover to the pelvis"]),
    dict(step="9b", title="the protection board in its holder on the carrier", bench=True,
         adds=["bms_carrier_v9", "bms", "bms_holder_v9"], joints=["protection board's holder to the carrier"]),
    dict(step="9b", title="power lite and the carrier into the back bay",
         adds=["bms_carrier_v9", "bms", "bms_holder_v9", "power_lite"], joints=["power lite and carrier to the frame"],
         before=["plug_XT60", "plug_balance", "plug_J4", "plug_J5", "plug_J6", "plug_J7", "plug_J8"]),
    dict(step="9c", title="the switch panel, its switches in it", adds=["switch_panel_v9", "main_switch", "estop", "button"],
         joints=["switch panel to the frame"]),
    dict(step="9c", title="the deck", adds=["roof_v9"], joints=["deck to the frame"]),
    dict(step="9c", title="the side doors", adds=["sd_door_v9", "usb_door_v9"], joints=["sd door to the frame", "usb door to the frame"]),
    dict(step="10", title="the pack, then the rear door",
         adds=["plug_J4", "plug_J5", "plug_J6", "plug_J7", "plug_J8", "pack", "plug_XT60", "plug_balance", "rear_door_v9"],
         joints=["rear door to the switch panel"]),
    dict(step="11b", title="the shoulder girdle onto the deck", adds=["neck_floor", "shoulder_girdle_v6"],
         joints=["shoulder girdle to the deck"]),
]
FROM = {(0, 0, -1): "above", (0, 0, 1): "below", (1, 0, 0): "aft", (-1, 0, 0): "the front", (0, 1, 0): "the right", (0, -1, 0): "the left"}
BY_HAND = ("thumb",)                           # no driver


def _driver(sc, d):
    return _cyl(sc, d / 2, -DRIVER_REACH, -0.3 if sc["head"] == "flat" else -V.SCREW_HEADS.get((sc["size"], sc["head"]), (0, 0, 0.3))[2])


def _blocked(sc, S, names, d):
    """The names whose solid a d-wide driver on this screw would pass through."""
    drv = _driver(sc, d)
    return [n for n in names if _near(S[n], sc, r=d / 2, reach=-DRIVER_REACH) and T.vol(drv, S[n]) > 0.5]


def access(S=None, screws=None):
    """One row per step of ORDER that drives screws: dict(step, title, adds, joints, n, driver, blocked, waits).
    driver: the widest of D.ACCESS_D and SLIM_DRIVER_D that reaches every screw of the step with
    everything up to it in place (None: neither); blocked: [(screw, parts in its way)] then;
    waits: the parts that go on later and would be in the way: this step has to come before them."""
    S = S or solids()
    screws = SCREWS() if screws is None else screws
    rows, there = [], []
    listed = {j for o in ORDER for j in o["joints"]}
    for o in ORDER:
        mine = [sc for sc in screws if sc["joint"] in o["joints"]]
        present = [n for n in (o["adds"] if o.get("bench") else there + o["adds"]) if n in S and n not in o.get("before", ())]
        if not o.get("bench"):
            there += [n for n in o["adds"] if n not in there]
        if not mine:
            continue
        row = dict(o, n=len(mine), axis=mine[0]["axis"], driver=None, blocked=[], waits=[])
        if mine[0]["head"] not in BY_HAND:
            for d in (V.D.ACCESS_D, SLIM_DRIVER_D):
                row["blocked"] = [(sc["name"], hit) for sc in mine for hit in [_blocked(sc, S, present, d)] if hit]
                if not row["blocked"]:
                    row["driver"] = d
                    break
            later = [n for n in S if n not in present]
            row["waits"] = sorted({n for sc in mine for n in _blocked(sc, S, later, row["driver"] or SLIM_DRIVER_D)})
        rows.append(row)
    rows.append(dict(step="-", title="joints in no step", joints=sorted({sc["joint"] for sc in screws} - listed)))
    return rows


def check_access(verbose=True, S=None, screws=None):
    """How many steps of ORDER have a screw no driver reaches, or a joint ORDER leaves out."""
    fails = 0
    for r in access(S, screws):
        if r["step"] == "-":
            fails += len(r["joints"])
            if verbose and r["joints"]:
                print(f"access   FAIL  in no step of ORDER: {r['joints']}")
            continue
        by_hand = r["driver"] is None and not r["blocked"]
        fails += bool(r["blocked"])
        if verbose:
            how = "by hand" if by_hand else f"{r['driver']:g} mm driver from {FROM[r['axis']]}" if r["driver"] else "NO DRIVER REACHES"
            print(f"access   {r['step']:4s} {r['title']:52s} {r['n']:2d} screws, {how:28s} {'FAIL' if r['blocked'] else 'ok'}"
                  + (f"   before: {', '.join(r['waits'])}" if r["waits"] else ""))
            for name, hit in r["blocked"]:
                print(f"           {name}: the driver meets {', '.join(hit)}")
    return fails


KIND = {"flat": "flat head", "pan": "pan head", "standoff": "standoff, male end", "thumb": "thumbscrew"}
MADE = {"insert": "machine", "tap": "self-tapping"}


def table(S=None, screws=None):
    """One row per joint: (screw, count, the joint's worst numbers, problems)."""
    S = S or solids()
    rows = {}
    for sc in SCREWS() if screws is None else screws:
        m = measure(sc, S)
        r = rows.setdefault(sc["joint"], dict(sc=sc, n=0, m=m, problems=[]))
        r["n"] += 1
        r["problems"] += [f"{sc['name']}: {p}" for p in m["problems"]]
        if (not m["problems"], round(m["free"], 3)) < (not r["m"]["problems"], round(r["m"]["free"], 3)):
            r["m"] = m                                                 # the row shows the joint's worst screw
    return rows


def label(sc):
    return f"{sc['size']} × {sc['length']:g} {KIND[sc['head']]}, {MADE[sc['thread']]}"


def check(verbose=True, S=None, screws=None):
    """How many screws have a problem; prints one row per joint."""
    fails = 0
    for joint, r in table(S, screws).items():
        m = r["m"]
        fails += len(r["problems"])
        if verbose:
            print(f"{'screw':8s} {joint:42s} {r['n']:2d} x {label(r['sc']):38s} clamp {m['clamp'] + m['gap']:5.2f}  sinks {m['sink']:4.2f}  "
                  f"engages {m['engage']:4.2f}  free {m['free']:5.2f} ({m['behind']})  {'FAIL' if r['problems'] else 'ok'}")
            for p in r["problems"]:
                print(f"           {p}")
    return fails


def markdown():
    out = ["| joint | screw | qty | clamped (air) | head sinks | hole | thread engaged | tip to what is behind |",
           "|---|---|---|---|---|---|---|---|"]
    for joint, r in table().items():
        m = r["m"]
        air = f" ({m['gap']:.2f})" if m["gap"] > 0.01 else ""
        out.append(f"| {joint} | {label(r['sc'])} | {r['n']} | {m['clamp']:.2f}{air} | {m['sink']:.2f} | {m['hole']:.2f} | "
                   f"{m['engage']:.2f} | {m['free']:.2f}, {m['behind']} |")
    return "\n".join(out)


def order_markdown():
    out = ["| | step | goes on | screws | driver | has to come before |", "|---|---|---|---|---|---|"]
    by = {sc["joint"]: sc for sc in SCREWS()}
    for i, r in enumerate(access()[:-1], 1):
        sc = by[r["joints"][0]]
        how = "by hand" if sc["head"] in BY_HAND else f"{r['driver']:g} mm shaft, from " + " and ".join(
            dict.fromkeys(FROM[by[j]["axis"]] for j in r["joints"]))
        waits = ", ".join(f"`{w}`" for w in r["waits"] if not w.startswith("plug_")) or "—"
        out.append(f"| {i} | §{r['step']} | {r['title']}{' (on the bench)' if r.get('bench') else ''} | {r['n']} × {label(sc)} | {how} | {waits} |")
    return "\n".join(out)


if __name__ == "__main__":
    if "--order" in sys.argv:
        print(order_markdown())
        sys.exit(0)
    if "--markdown" in sys.argv:
        print(markdown())
        sys.exit(0)
    n = check()
    n += check_access()
    print("torso_screws_v9: " + ("OK" if not n else f"{n} PROBLEMS"))
    sys.exit(1 if n else 0)
