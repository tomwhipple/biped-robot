"""Simple 3D bodies for parts whose models this KiCad install lacks, so its 3D viewer shows the board populated.

KiCad model coordinates: x right, y UP (= -footprint y), z up from the board's top.
- Amass XT60PW-M: 18.2 x 15.5 x 8.4 mm (Amass datasheet V1.2), on the footprint's F.Fab outline.
- TE Power Relay F7 cover: 26.2 x 26.2 x 25.2 mm max (TE V23134).
- Molex 22-03-5035 (Mini-SPOX 5267-03A): 9.9 x 4.9 x 5.9 mm (Molex 5267 sheet B-104,
  docs/datasheets/power-lite/molex-5267.pdf), a shroud with the bevelled corner and the three pins, on the
  footprint's turned outline (power-lite:Molex_SPOX_5267-03A_1x03_P2.50mm_Vertical_KeyPin1: the bevel at pin 1).
- Littelfuse MINI blade fuses in the Keystone 3568 holders (whose stock model tops out at 7.37 mm): a body
  10.9 x 3.8 mm above the holder, in the standard colours, violet 3 A and light blue 15 A.
- Phoenix Contact PT 2,5/ 2-5,0-H terminal blocks (J9, J10): 10 x 9 x 13.5 mm (Phoenix 1935776 sheet p.1,
  docs/datasheets/power-lite/phoenix-pt-2.5-2-5.0-h.pdf), wire openings toward footprint +y.
usage: python3 tools/gen_3d.py   (from pcb/power-lite)
"""
from pathlib import Path

from build123d import Axis, Box, Color, Cylinder, Pos, chamfer, export_step

OUT = Path(__file__).resolve().parent.parent / "power-lite.3dshapes"
OUT.mkdir(exist_ok=True)


def box(x0, x1, y0, y1, z0, z1, color):
    b = Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)
    b.color = Color(*color)
    return b


BODIES = {   # file: (x0, x1, y0, y1, z0, z1, rgb); one solid each, so the colour survives the export
    "AMASS_XT60PW-M_body.step": (-4.15, 11.35, -1.85, 16.35, 0.0, 8.4, (0.95, 0.75, 0.10)),
    "TE_PowerRelay_F7_body.step": (-13.1, 13.1, -2.7, 23.5, 1.5, 26.7, (0.12, 0.12, 0.12)),
    "MINI_fuse_3A.step": (-0.49, 10.41, -3.6, 0.2, 7.4, 15.4, (0.55, 0.30, 0.80)),
    "MINI_fuse_15A.step": (-0.49, 10.41, -3.6, 0.2, 7.4, 15.4, (0.45, 0.72, 0.95)),
}
for name, (x0, x1, y0, y1, z0, z1, rgb) in BODIES.items():
    export_step(box(x0, x1, y0, y1, z0, z1, rgb), OUT / name)


def spox_keypin1():
    """The Mini-SPOX header on its turned footprint: footprint y -1.8..3.1 is model y -3.1..1.8; the near wall
    (model +y) carries the bevelled corner at pin 1 (x = 0); pins at x = 0, 2.5, 5."""
    body = box(-2.45, 7.45, -3.1, 1.8, 0.0, 5.9, (0.93, 0.93, 0.90))
    corner = body.edges().filter_by(Axis.Z).sort_by(Axis.X)[:2].sort_by(Axis.Y)[-1]
    body = chamfer(corner, 1.0)
    body -= box(-1.85, 6.85, -2.5, 1.2, 1.9, 6.0, (0, 0, 0))   # the cavity, 0.6 mm walls on a 1.9 mm floor
    for x in (0.0, 2.5, 5.0):
        body += Pos(x, 0, 3.4) * Box(0.64, 0.64, 3.0)
    body.color = Color(0.93, 0.93, 0.90)
    return body


export_step(spox_keypin1(), OUT / "Molex_SPOX_5267-03A_KeyPin1_body.step")


def pt25_block():
    """The Phoenix PT 2,5/ 2-5,0-H terminal block (J9, J10) on its footprint (power-lite:TerminalBlock_Phoenix_PT-2,5-
    2-5.0-H...): 10 x 9 x 13.5 mm, pins at x = 0 and 5 mid-depth, the wire openings in the face toward footprint +y
    (model -y). The openings and the screw wells are drawn to show the way in; Phoenix does not dimension them."""
    body = box(-2.5, 7.5, -4.5, 4.5, 0.0, 13.5, (0.55, 0.72, 0.55))
    for x in (0.0, 5.0):
        body -= box(x - 1.8, x + 1.8, -4.6, 0.5, 1.5, 5.0, (0, 0, 0))   # the wire opening, into the clamp
        body -= Pos(x, 0, 12.5) * Cylinder(1.9, 2.2)                      # the screw's well
    body.color = Color(0.55, 0.72, 0.55)
    return body


export_step(pt25_block(), OUT / "Phoenix_PT-2,5-2-5.0-H_body.step")
print("written:", sorted(BODIES) + ["Molex_SPOX_5267-03A_KeyPin1_body.step", "Phoenix_PT-2,5-2-5.0-H_body.step"])
