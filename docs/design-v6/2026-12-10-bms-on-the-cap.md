# The protection board on the power cap (2026-12-10)

*A dated decision record for #405 and #371: where the pack protection board (BatterySpace
PCB-LI3S10A, "the BMS" in the CAD) goes in the power bay, and what holds it. It replaces the
holder over power lite of the [2026-12-01 record](2026-12-01-pcm-bracket-and-button.md). The
numbers are in `cad/v6/dimensions_v6.py` (`BMS_*`, `BMF_*`) and `cad/v6/torso_v8.py`
(`power_cover_v8`, `bms_frame_v8`).*

## What was chosen (Tom, 2026-12-10)

**The board lies on the power cap's inner face, in a frame screwed to the cap.**

- It stands 60 mm tall (z) and 34 mm across (y 4 … 38) beside the relay K1, its parts face
  forward toward power lite and its bare face 1.0 mm off the cap, on small pads under its bare
  edge spans (`BMS_BARE`).
- **The frame** (`bms_frame_v8`, 3.1 g, 64.5 × 48.0 × 2.5 mm) is one flat plate 2.5 mm thick
  round the board, with lips 1.2 mm over its bare edge spans and four M2.5 × 6 pan-head
  self-tapping screws, one at each corner, into four bosses on the cap. The bosses stop 0.2 mm
  short of the frame, so tightening the screws clamps the board between the lips and the pads.
  No tape.
- **Every lead leaves the board's parts face** (Tom resolders them there) and goes forward: B−
  and P− (14 AWG) to two WAGO 221 lever-nuts, the taps B2, B3, B4 (24 AWG) to power lite's tap
  header. The cap comes off with the board on it once the lever-nuts and the tap plug are
  undone. The CAD keeps room only for each lead's first 10 mm off the board; the routes on are
  still to draw (#405).
- **Power lite goes back to four plain screws** into the four heat-set inserts in the aft wall's
  bosses: M2.5 × 6 button heads, no standoffs. The old holder (`power_bracket_v8`), its two
  M2.5 × 15 standoffs, its two flat heads and its foam pad are gone.
- **The cap is held by four M2.5 × 8 flat-head skin screws**, one per corner: its fourth corner
  post is back, and the torso gets its fourth skin hole in the +y bottom aft corner. The cap's
  tab is gone.

## Why the holder over power lite was dropped

- J4 sits 4 mm from power lite's −y top hole.
- The fuses are 16.3 mm long, which forces a holder 18 mm out from power lite.
- The cap's −y corner blocks take the holder's corners, leaving a 2 × 2.5 mm bridge at the +z,
  −y corner.

## The measurement

The board's PCB is **1.13 mm thick** (measured by Tom, 2026-12-10); with its tallest part the
board is 2.5 mm overall (`BMS_PCB_T`, `BMS_H`).

## The 1.0 mm lift

The lift (`BMS_LIFT`) keeps the board and its frame clear of the switch pod's two flush screw
heads that sit under it. More lift pushes the frame into the main switch pair's run over the
fuses, so 1.0 mm is the limit.

## Still open

- The routes of the board's leads to the lever-nuts and the tap header (#405).
- The board's bare edge spans (`BMS_BARE`) and its pads are read from a photo, not calipered:
  look at the board at the lips' places before printing the frame.
