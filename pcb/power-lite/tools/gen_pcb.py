"""Build pcb/power-lite/power-lite.kicad_pcb from the schematic netlist (run with KiCad's python).

Placement, outline, rules and the high-current pours are set here; Freerouting routes the rest
(tools/route.py), then tools/post_pcb.py imports the session and fills the pours.
usage: gen_pcb.py <netlist>   (from pcb/power-lite)
"""
import os
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sexpr as S  # noqa: E402

PROJ = HERE.parent
BOARD = str(PROJ / "power-lite.kicad_pcb")
# KiCad's footprint libraries; $KICAD_FOOTPRINT_DIR overrides (e.g. a Linux or docker install)
FPROOT = os.environ.get("KICAD_FOOTPRINT_DIR", "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints").rstrip("/") + "/"
W, H = 97.0, 64.5
REV = "B"   # the board's revision: its title block, and the silkscreen title (tools/post_pcb.py)
OX, OY = 100.0, 60.0
MM = pcbnew.FromMM


def P(x, y):
    return pcbnew.VECTOR2I(MM(OX + x), MM(OY + y))


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# ref: (x, y, rotation) in board mm, y down, rotation CCW as KiCad
PLACE = {
    # pack, BMS and main-switch connectors (left)
    # J1: the mating face (the footprint's straight edge) 0.25 mm past the left edge,
    # the pins 16.1 mm in; pin 2 (B+) above pin 1 (B-)
    "J1": (16.1, 19.0, 90),
    # J9, the main switch's terminal block, in the top band over F1 and clear of the BMS bracket's plate (x < 25):
    # its wire openings face right, along the top edge toward K1, pin 2 (B+) above pin 1 (VIN)
    "J9": (30.0, 11.5, 90),
    # J10, the BMS's B-/P- terminal block, under J1 (and under the bracket's plate, 13.5 of its 15 mm): its wire
    # openings face down, toward the bottom edge
    "J10": (14.0, 29.2, 0),
    # J2, the side-entry balance header: its mating face 0.25 mm inside the left edge (its pin row 9.45 in, its
    # body reaches 9.2 forward of the pins: JST's dimension C), opening out of the board with the XT60, pin 1 (B-) at the top;
    # below the balance park in the XT60's room (cad/v6/dimensions_v6.py BAL_*)
    "J2": (9.45,46.25, 270),
    # J13, the BMS's taps, beside J2 pin for pin: J2.2-J2.4 straight across to J13.1-J13.3
    "J13": (16.5, 48.75, 270),
    "D3": (22.0, 42.0, 0),
    # fuses, relay, servo rail (top band)
    "F1": (30.0, 17.8, 0), "F2": (30.0, 33.0, 0), "K1": (68.0, 22.0, 90),
    "D2": (76.0, 6.0, 270), "C1": (76.0, 31.0, 0),
    "J4": (88.0, 9.0, 90), "J5": (88.0, 20.0, 90), "J6": (88.0, 31.0, 90), "J7": (88.0, 42.0, 90),
    "J8": (88.0, 53.0, 90),
    # coil drive and telemetry (bottom band)
    "D1": (46.0, 40.0, 0), "Q1": (57.0, 45.5, 0), "R1": (66.0, 42.0, 270), "R2": (69.5, 42.0, 270),
    "R3": (74.0, 44.0, 270), "R4": (77.5, 44.0, 270), "R8": (81.0, 44.0, 270),
    "R5": (49.5, 47.0, 270), "R6": (53.0, 47.0, 270), "R7": (44.0, 47.0, 270),
    "Q2": (57.5, 51.5, 0), "C2": (72.0, 57.5, 0),
    "LED1": (34.0, 50.0, 0), "LED2": (82.0, 60.0, 0),
    "J3": (28.0, 59.5, 0), "J11": (40.0, 61.0, 0), "J12": (52.0, 61.0, 0),
}
HOLES = [(3.2, 3.2), (W - 3.2, 3.2), (3.2, H - 3.2), (W - 3.2, H - 3.2)]
# silkscreen references that the footprints' defaults would put on a neighbour
REF_AT = {"K1": (61.0, 22.0), "D3": (29.6, 46.4), "J2": (5.0, 41.6), "Q2": (60.0, 55.2), "C2": (74.5, 60.6),
          "J9": (23.0, 2.6), "J10": (8.4, 35.4), "J13": (21.4, 51.2)}

# top-layer pours for the high-current nets: (net, polygon). The 15 A paths: BATP from J1.2 to J9.2 (7.2 mm at
# its narrowest, the strip along the top edge into J9.2), VIN from J9.1 to F1 (8.2 mm), BATN from J1.1 to J10.1
# (8.9 mm); the return from J10.2 is the bottom GND plane
F_ZONES = [
    ("BATP", [(1.0, 6.4), (5.5, 6.4), (5.5, 1.4), (32.6, 1.4), (32.6, 8.6), (25.6, 8.6), (25.6, 15.0), (1.0, 15.0)]),
    ("BATN", [(8.0, 15.8), (25.6, 15.8), (25.6, 24.0), (16.9, 24.0), (16.9, 32.2), (8.0, 32.2)]),
    ("VIN", [(26.4, 9.4), (34.6, 9.4), (34.6, 44.8), (20.0, 44.8), (20.0, 39.4), (26.4, 39.4)]),
    ("SRV_F", rect(38.4, 15.4, 56.4, 25.4)),
    ("SERVOP", rect(64.4, 1.4, 85.6, 38.6)),
]
# (layer, width, net, points): the SERVO+ stubs from the pour to each servo header's pin 2
TRACKS = [(pcbnew.F_Cu, 1.5, "SERVOP", [(85.0, y - 2.5), (88.0, y - 2.5)]) for y in (9.0, 20.0, 31.0, 42.0)]
# the balance header's ends: B+ (J2.4) straight up into the BATP pour; B- (J2.1) on the bottom to J1's B- pad
# the servo data bus on the bottom, OUTSIDE the header column, so the headers' GND pins (pin 3) meet the
# plane directly and the servo return current does not detour around a cut
TRACKS += [(pcbnew.B_Cu, 0.5, "SERVO_DATA", [(88.0, 53.0), (89.9, 53.0), (89.9, 9.0), (88.0, 9.0)])]
TRACKS += [(pcbnew.B_Cu, 0.5, "SERVO_DATA", [(88.0, y), (89.9, y)]) for y in (20.0, 31.0, 42.0)]
# the two transistors' emitters tied to J12's GND pin on the top, so their ground does not depend on
# whichever patch of the bottom plane the signal traces leave around them
TRACKS += [(pcbnew.F_Cu, 0.6, "GND", [(57.0, 45.5), (57.5, 51.5), (56.0, 61.0)])]
# the balance header J2 and the taps header J13, pin for pin straight across (J2.2-4 to J13.1-3); J2.4 (B+)
# up the left side, under J2's body and past the BATN pour, into the BATP pour; J2.1 (B-) up into the BATN pour
TRACKS += [(pcbnew.F_Cu, 1.0, "BATP", [(9.45, 53.75), (4.0, 53.75), (4.0, 14.4)]),
           (pcbnew.F_Cu, 0.6, "BATP", [(9.45, 53.75), (16.5, 53.75)]),
           (pcbnew.F_Cu, 0.4, "CELL1", [(9.45, 48.75), (16.5, 48.75)]),
           (pcbnew.F_Cu, 0.4, "CELL2", [(9.45, 51.25), (16.5, 51.25)]),
           (pcbnew.F_Cu, 0.8, "BATN", [(9.45, 46.25), (9.45, 31.7)])]
POWER_NETS = ("BATP", "BATN", "VIN", "SRV_F", "SERVOP", "GND")
WIDE_NETS = ("LOGIC", "COIL_HI", "COIL_LO")


def load_netlist(path):
    net = S.parse(open(path).read())[0]
    comps = {}
    for comp in S.find_all(S.find(net, "components"), "comp"):
        ref = S.find(comp, "ref")[1]
        fields = {S.find(f, "name")[1]: (f[2] if len(f) > 2 else "")
                  for f in S.find_all(S.find(comp, "fields") or [], "field")}
        comps[ref] = dict(value=S.find(comp, "value")[1], fp=S.find(comp, "footprint")[1],
                          uuid=S.find(comp, "tstamps")[1], pins={},
                          datasheet=(S.find(comp, "datasheet") or ["", "", "~"])[1],
                          desc=(S.find(comp, "description") or ["", ""])[1], mpn=fields.get("MPN", ""))
    for n in S.find_all(S.find(net, "nets"), "net"):
        name = S.find(n, "name")[1]   # as the schematic names it, e.g. "/SERVOP"
        for node in S.find_all(n, "node"):
            ref, pin = S.find(node, "ref")[1], S.find(node, "pin")[1]
            if ref in comps:
                comps[ref]["pins"][pin] = name
    return comps


MODEL3D = "${KIPRJMOD}/power-lite.3dshapes/"


def set_3d_models(ref, fp):
    """The 3D viewer's picture: the stock LED model is red, KiCad's Mini-SPOX model does not fit the turned
    footprint, and the holders' blade fuses are not footprints (bodies from tools/gen_3d.py).
    Models() hands back copies, so a model is replaced by clearing the list and adding a new one."""
    def only(filename):
        ms = fp.Models()
        ms.clear()
        m = pcbnew.FP_3DMODEL()
        m.m_Filename = filename
        ms.push_back(m)

    if ref == "LED1":
        only("${KICAD10_3DMODEL_DIR}/LED_THT.3dshapes/LED_D3.0mm_Green.step")
    elif ref in ("J4", "J5", "J6", "J7", "J8"):
        only(MODEL3D + "Molex_SPOX_5267-03A_KeyPin1_body.step")
    elif ref in ("F1", "F2"):
        m = pcbnew.FP_3DMODEL()
        m.m_Filename = MODEL3D + ("MINI_fuse_15A.step" if ref == "F1" else "MINI_fuse_3A.step")
        fp.Models().push_back(m)


def load_fp(ref, c):
    """A footprint from its library, named and filled in from the netlist's component <c> (also
    tools/refresh_fp.py)."""
    lib, name = c["fp"].split(":")
    path = str(PROJ / "power-lite.pretty") if lib == "power-lite" else FPROOT + lib + ".pretty"
    fp = pcbnew.FootprintLoad(path, name)
    assert fp is not None, c["fp"]
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    fp.SetReference(ref)
    fp.SetValue(c["value"])
    fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
    fp.SetSheetname("/")
    fp.SetSheetfile("power-lite.kicad_sch")
    fp.SetField("Datasheet", c["datasheet"])
    fp.SetField("Description", c["desc"])
    if c["mpn"]:
        fp.SetField("MPN", c["mpn"])
    for f in ("Datasheet", "Description", "MPN"):
        if fp.HasField(f):
            fp.GetField(f).SetVisible(False)
    set_3d_models(ref, fp)
    return fp


def place(fp, ref):
    """Put a footprint (already on the board) where PLACE says, and its reference text."""
    x, y, rot = PLACE[ref]
    fp.SetPosition(P(x, y))
    fp.SetOrientationDegrees(rot)
    rf = fp.Reference()
    if ref.startswith("R"):          # axial, rotated 270: the reference inside the body, along it
        rf.SetPosition(P(x, y + 5.08))
        rf.SetTextAngleDegrees(90)
        rf.SetTextSize(pcbnew.VECTOR2I(MM(0.8), MM(0.8)))
        rf.SetTextThickness(MM(0.12))
    elif ref in ("J4", "J5", "J6", "J7", "J8"):   # beside each servo header, level with pin 1, past its body
        rf.SetPosition(P(x + 4.4, y))
        rf.SetTextAngleDegrees(90)
    elif ref in REF_AT:
        rf.SetPosition(P(*REF_AT[ref]))
        rf.SetTextAngleDegrees(0)


# J4's housing beside H2's screw head: their courtyards overlap, the parts do not (the M2.5 button head,
# 4.7 mm across, clears the housing by 0.35 mm: tools/netcheck.py --keys measures it). power-lite.kicad_dru
# lets DRC pass the same pair.
COURTYARD_OK = {frozenset(("J4", "H2"))}
# the connectors whose mating face is on the left edge, their courtyards past it: the XT60 and the balance header
EDGE_MOUNT = ("J1", "J2")


def check_courtyards(board):
    boxes = []
    for fp in board.GetFootprints():
        c = fp.GetCourtyard(pcbnew.F_CrtYd)
        if c.OutlineCount():
            boxes.append((fp.GetReference(), c.BBox()))
    bad = 0
    for i, (a, ba) in enumerate(boxes):
        for b, bb in boxes[i + 1:]:
            if ba.Intersects(bb) and frozenset((a, b)) not in COURTYARD_OK:
                print(f"courtyard overlap: {a} {b}")
                bad += 1
    edge = pcbnew.BOX2I(P(0, 0), pcbnew.VECTOR2I(MM(W), MM(H)))
    for ref, bx in boxes:
        if not edge.Contains(bx) and ref not in EDGE_MOUNT:
            print(f"courtyard past the edge: {ref}")
            bad += 1
    print(f"courtyard check: {bad} problems")


def main():
    comps = load_netlist(sys.argv[1])
    missing = sorted(set(comps) - set(PLACE))
    assert not missing, f"unplaced: {missing}"
    board = pcbnew.NewBoard(BOARD)
    board.SetCopperLayerCount(2)
    tb = board.GetTitleBlock()
    tb.SetTitle("Power lite")
    tb.SetRevision(REV)
    tb.SetDate("2026-12-07")
    tb.SetCompany("biped-robot")
    ds = board.GetDesignSettings()
    ds.m_MinClearance = MM(0.2)
    ds.m_TrackMinWidth = MM(0.2)
    ds.m_ViasMinSize = MM(0.8)
    ds.m_ViasMinAnnularWidth = MM(0.15)   # PCBWay's minimum ring
    ds.m_MinThroughDrill = MM(0.4)
    ds.m_CopperEdgeClearance = MM(0.5)
    ds.m_HoleClearance = MM(0.25)
    ds.m_HoleToHoleMin = MM(0.25)
    ns = ds.m_NetSettings
    dflt = ns.GetDefaultNetclass()
    dflt.SetTrackWidth(MM(0.4))
    dflt.SetClearance(MM(0.25))
    dflt.SetViaDiameter(MM(0.8))
    dflt.SetViaDrill(MM(0.4))
    for name, width in (("Power", 1.5), ("Wide", 1.0)):
        nc = pcbnew.NETCLASS(name)
        nc.SetTrackWidth(MM(width))
        nc.SetClearance(MM(0.25))   # one clearance everywhere: the router and DRC then agree
        nc.SetViaDiameter(MM(1.2))
        nc.SetViaDrill(MM(0.6))
        ns.SetNetclass(name, nc)
    for n in POWER_NETS:
        ns.SetNetclassPatternAssignment("/" + n, "Power")
    for n in WIDE_NETS:
        ns.SetNetclassPatternAssignment("/" + n, "Wide")

    nets = {}

    def net(name):
        if name not in nets:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]

    for ref, c in sorted(comps.items()):
        fp = load_fp(ref, c)
        board.Add(fp)
        place(fp, ref)
        for pad in fp.Pads():
            n = c["pins"].get(pad.GetNumber())
            if n:
                pad.SetNet(net(n))

    for i, (x, y) in enumerate(HOLES, 1):
        h = pcbnew.FootprintLoad(FPROOT + "MountingHole.pretty", "MountingHole_2.7mm_M2.5")
        h.SetFPID(pcbnew.LIB_ID("MountingHole", "MountingHole_2.7mm_M2.5"))
        h.SetReference(f"H{i}")
        h.Reference().SetVisible(False)
        h.SetValue("M2.5")
        h.SetAttributes(h.GetAttributes() | pcbnew.FP_BOARD_ONLY | pcbnew.FP_EXCLUDE_FROM_BOM
                        | pcbnew.FP_EXCLUDE_FROM_POS_FILES)
        board.Add(h)
        h.SetPosition(P(x, y))

    for (x0, y0), (x1, y1) in (((0, 0), (W, 0)), ((W, 0), (W, H)), ((W, H), (0, H)), ((0, H), (0, 0))):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(x0, y0))
        s.SetEnd(P(x1, y1))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(MM(0.1))
        board.Add(s)

    def zone(layer, netname, pts, prio=0, conn=pcbnew.ZONE_CONNECTION_FULL, name=""):
        z = pcbnew.ZONE(board)
        z.SetLayer(layer)
        z.SetNet(net(netname))
        o = z.Outline()
        o.NewOutline()
        for x, y in pts:
            o.Append(MM(OX + x), MM(OY + y))
        z.SetAssignedPriority(prio)
        z.SetPadConnection(conn)
        z.SetLocalClearance(MM(0.4))
        z.SetMinThickness(MM(0.3))
        z.SetZoneName(name)
        board.Add(z)

    # the bottom GND plane is added after routing (post_pcb.py), so the router can use the bottom layer
    for n, pts in F_ZONES:
        zone(pcbnew.F_Cu, "/" + n, pts, prio=1, name=f"{n} pour")
    for layer, width, n, pts in TRACKS:
        for a, b in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(P(*a))
            t.SetEnd(P(*b))
            t.SetWidth(MM(width))
            t.SetLayer(layer)
            t.SetNet(net("/" + n))
            t.SetLocked(True)
            board.Add(t)

    board.BuildConnectivity()
    check_courtyards(board)
    pcbnew.SaveBoard(BOARD, board)
    print("footprints", len(comps), "nets", len(nets))


if __name__ == "__main__":
    main()
