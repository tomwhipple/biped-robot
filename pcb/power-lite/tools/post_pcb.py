"""After Freerouting (run with KiCad's python): import the session, add the silkscreen labels, fill the
pours and save. usage: post_pcb.py <board> <session.ses>"""
import sys

import pcbnew

MM = pcbnew.FromMM
OX, OY = 100.0, 60.0
REV = "B"   # as tools/gen_pcb.py's REV
BOARD, SES = sys.argv[1], sys.argv[2]
LABELS = [  # text, x, y, size, back side
    (f"BIPED POWER LITE rev {REV}", 48.0, 2.2, 1.0, False),
    ("PACK", 1.5, 25.6, 1.0, False), ("BAL", 0.8, 41.6, 1.0, False),
    # each terminal's lead beside its wire opening: J9's face right, J10's face down
    ("SW B+", 36.0, 6.9, 0.8, False), ("SW VIN", 36.0, 11.9, 0.8, False),
    ("BMS", 2.0, 35.4, 0.8, False), ("B-", 13.3, 36.4, 0.8, False), ("P-", 18.3, 36.4, 0.8, False),
    ("TAPS", 19.6, 49.0, 0.8, False),
    ("15A", 36.0, 13.8, 1.0, False), ("3A", 34.0, 29.0, 1.0, False),
    # every part is on top, so the connector legends go on the back, in the pad-free areas;
    # mirrored text runs left from its anchor as seen from the front
    ("J9 SW 1=VIN 2=B+", 44.0, 23.8, 0.8, True), ("J10 BMS 1=B- 2=P-", 44.0, 25.6, 0.8, True),
    ("J13 TAPS B2 B3 B4", 44.0, 27.4, 0.8, True), ("J2 BAL 1=B- 4=B+", 44.0, 29.2, 0.8, True),
    ("J3 TO GD H1 (1=+)", 24.0, 56.0, 0.8, True), ("J11 E-STOP NC", 24.0, 57.8, 0.8, True),
    ("J4 R LEG  J5 R UPPER  J6 L LEG", 63.0, 3.0, 0.8, True),
    ("J7 L UPPER  J8 DATA IN (D V G)", 63.0, 5.0, 0.8, True),
    ("F1 15A SERVO  F2 3A LOGIC", 63.0, 7.0, 0.8, True),
    ("J12 2 SRV_EN", 47.0, 51.6, 0.8, True), ("3 GND 5 RAIL_V", 47.0, 53.4, 0.8, True),
    ("6 ESTOP_N", 47.0, 55.2, 0.8, True),
]

W, H = 97.0, 64.5
# pads the plane joins with full copper: small pads a thermal would starve (the connectors, the
# TO-92 emitters), and the return path (J10.2, the BMS's P-, takes all of it, up to 15 A; J4-J7 a branch each;
# C1, D2 and D3 the pulses), where four 0.5 mm spokes are 2 mm of 1 oz copper
SOLID_GND = {("J3", "2"), ("J11", "2"), ("J12", "3"), ("Q1", "1"), ("Q2", "1"), ("J10", "2"), ("J4", "3"),
             ("J5", "3"), ("J6", "3"), ("J7", "3"), ("J8", "3"), ("C1", "2"), ("D2", "2"), ("D3", "2")}

board = pcbnew.LoadBoard(BOARD)
assert pcbnew.ImportSpecctraSES(board, SES), "SES import failed"
gnd = board.FindNet("/GND")
z = pcbnew.ZONE(board)
z.SetLayer(pcbnew.B_Cu)
z.SetNet(gnd)
o = z.Outline()
o.NewOutline()
for x, y in ((0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)):
    o.Append(MM(OX + x), MM(OY + y))
z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
z.SetLocalClearance(MM(0.4))
z.SetMinThickness(MM(0.3))
z.SetZoneName("GND plane")
board.Add(z)
for fp in board.GetFootprints():
    for pad in fp.Pads():
        if (fp.GetReference(), pad.GetNumber()) in SOLID_GND:
            pad.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
for text, x, y, size, back in LABELS:
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    t.SetPosition(pcbnew.VECTOR2I(MM(OX + x), MM(OY + y)))
    t.SetLayer(pcbnew.B_SilkS if back else pcbnew.F_SilkS)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size)))
    t.SetTextThickness(MM(0.15))
    if back:
        t.SetMirrored(True)   # read from the back; mirrored text is right-aligned to its anchor
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    else:
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_LEFT)
    board.Add(t)
filler = pcbnew.ZONE_FILLER(board)
filler.Fill(board.Zones())
board.BuildConnectivity()
pcbnew.SaveBoard(BOARD, board)
print("session imported, labels added, pours filled")
