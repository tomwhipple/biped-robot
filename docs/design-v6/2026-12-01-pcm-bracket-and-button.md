# The PCB-LI3S10A's bracket and its activation button (2026-12-01)

*A dated decision record for #371: where the pack protection board (BatterySpace PCB-LI3S10A)
stands in the power bay, how its bracket holds it, and where the activation button goes. The
evidence is the [bench record](2026-12-01-power-lite-pcm-bench.md) and its three photos. The
numbers are in `cad/v6/dimensions_v6.py` (`BMS_*`, `BTN_*`) and `cad/v6/torso_v8.py`
(`power_bracket_v8`, `switch_pod_v8`). The CAD calls the protection board "the BMS".*

## What was chosen

**The board stands 60 mm tall and 34 mm across in the old board's slot beside the fuses**, bare
side forward on 1 mm of foam tape on its bracket, component side aft (bay coordinates: x
−66.91 … −69.41, y 11.53 … 45.53, z −69.55 … −9.55). Laid across, it would need 60 mm where
45.4 mm is free.

- **The cap's +y top corner block.** The board's top is 1.45 mm above the block's underside,
  but at 34 mm across it ends 5.73 mm inboard of the block (y 45.53 against 51.26). It passes
  beside the block, so the block and the cap are unchanged. The assert now says that: the board
  clears the block in y by 1.0 mm or more, or in z.
- **Its turn, seen from aft:** the photo turned a quarter clockwise, so the photo's left edge
  (C1, C2, the P− pad) is its top and the photo's bottom edge (B−, J1) is its +y edge
  (`bms_yz`). P− is then its top −y corner (y 14.0, z −12.3), B− mid-height on its +y edge
  (y 42.1, z −45.1) and the balance taps low on that edge (y 43.0, z −61.3 … −67.8). The
  other turn puts P− at its bottom +y corner, whose 14 AWG lead would have to cross the whole
  bay to W2; this one keeps P−'s lead over the fuses' holders, clear of their way out.
- **Its leads.** P−'s 14 AWG leaves its top corner toward −y, runs forward over the fuses'
  holders (0.26 mm from F1's), across behind the bracket and down to W2. B−'s leaves its +y
  edge, goes up beside it, forward under J1's plug (0.65 mm) and across behind the bracket to
  W1; the two cross there, one behind the other. The balance taps' three 24 AWG leave its +y
  edge low, pass 0.1 mm over the bracket's bottom standoff and go up to W3–W5. Nothing covers
  its parts: the cap is 7.7 mm off them, and it carries 12 A peaks.

**The bracket grips bare PCB edge only.** From the front photo, the edges are bare (no part or
pad within about 1.5 mm, solder mask over traces counted as bare) at: the photo's left edge, py
0–13 and 21–27 mm; its right edge, py 5–11.5 and 18–29; its bottom edge, px 0–12 and 40–46.5;
its top edge, px 34.5–46 (parts 1.7 mm in). C1 and C2 stand within 0.3 mm of the left edge,
R26 and R27 within about 1 mm of the right, and the tinned bus strips run along the top and
bottom edges. So:

| hold | where on the board (photo) | in the bay |
|---|---|---|
| ledge | under the bottom edge (the photo's right), on the PCB's end face only | z −69.85 |
| fixed hook, lip 0.8 mm | top edge (photo left), py 1.0–4.5 | y 41.03 … 44.53 |
| snap, lip 0.8 mm | bottom edge (photo right), py 20.5–25.5 | y 20.03 … 25.03, on the ledge's −y stretch, rooted at the bottom standoff's pad |
| snap, lip 0.8 mm | −y edge (photo top), px 35.5–39.5 | z −49 … −45 |
| stop, no lip | +y edge (photo bottom), px 41.5–45.5 | z −55.05 … −51.05 |

The bottom snap's beam bends 1.22 % at full deflection, the −y one 0.85 %. The top hook sits
by the +y corner so that it and a 7 mm driver on the top standoff's screw miss each other. The
board's top edge now comes up past the top standoff's screw head, so **both bracket screws are
M2.5 × 6 flat heads countersunk flush** (the top one was a button head). The torso and the power
board are unchanged. The bracket is 3.5 g.

**The activation button hangs in the switch pod.** Tom's RadioShack 275-1549 reaches about
21 mm behind its panel (record, "The activation button"); 25 mm are kept. Over the board there
are 7.7 mm to the cap, and beside it about 10 mm to the +y skin, against a body 10 × 14 mm: it
does not fit in the bay. In the pod, below the E-stop, it does:

- It goes through the pod's −y side wall, axis across the robot, at x −88.0, z −52.8, the
  body's face on the wall's inner face. The 6 mm wall is thinned to a 3 mm panel by a Ø13 mm
  recess in its outer face (the keyed washer is 12 mm). The panel hole is Ø6.5 mm, which takes
  M6 × 0.75 or 1/4 in. A Ø1.6 mm hole 6 mm aft of the axis takes the keyed washer's tab. Every
  bore is teardropped toward the print's up.
- Its 25 mm room behind the panel clears: the E-stop's keep-out (3.65 mm), the E-stop's lead
  (0.25 mm), the main switch's terminals' keep-out (0.61 mm), and the main pair along the floor
  channel (0.30 mm). The E-stop's lead now turns aft and goes down the pod's aft wall behind it.
  The room is 8.1 mm from the board's parts at its nearest, since it is outside the bay
  altogether: the board, the fuses, their leads and the battery door are not near it.
- **The guard pocket.** The pod gets a pocket on its −y side: its aft wall, a fin above and a
  fin below (pocket 19 mm tall), the cap's plate in front, open outboard. Its rim is at
  y −52.36. The button's cap, released, is at y −50.86 (bushing 10 mm, plunger 8.8, cap top
  1.0 past the plunger, all estimates), 1.5 mm under the rim. The top fin stops 3.7 mm short of
  the cap so the cap's −y vent stays 2.0 mm clear. The pocket ends 7.7 mm inside the torso's
  side. The pod becomes 89.4 mm wide and 51.2 g (from 74.1 mm and 48.7 g).
- **Its leads.** A 24 AWG pair on COM and NO, the 470 Ω soldered at the NO lug and sleeved, in
  the button's room. It goes down to the floor channel and through the cap's notch in the
  E-stop's lane, to a two-pin inline disconnect parked in the bay −y of the board (assumed
  JST-PH size, 16 × 6 × 4.5 mm mated; 0.25 mm off the cap), so the cap comes off whole. From
  there one wire goes up the board's +y side to B−, the other up its −y edge to P−, both aft of
  the board.

**Which printed parts change:** `power_bracket_v8` (new) and `switch_pod_v8` (the guard pocket,
the recess, the hole and the tab hole). `power_cover_v8` is unchanged: its fourth-corner tab
keeps its printed size (2.75 mm tall, forward end at x −71.31), and it has no symmetric
difference from origin/main's. The torso is unchanged.

## Can a printed part be drilled?

- **The cap:** nothing to do. It fits the new board as printed.
- **The switch pod:** the hole can be drilled, but the guard pocket cannot be added; for the
  guard, print the pod again. To drill one: on its −y side wall (the side away from the main
  switch), **8.3 mm aft of the face that sits against the cap and 21.7 mm above the pod's
  bottom face**,
  - a Ø6.5 mm hole through the wall;
  - a Ø13 mm flat-bottomed recess 3.0 mm deep from the outside (a Forstner or spade bit), so
    the panel left is 3 mm;
  - a Ø1.6 mm hole 1.5 mm deep in the recess's floor, 6.0 mm aft of the hole's centre, for the
    keyed washer's tab.

  Without the guard, the button's cap stands about 13.8 mm proud of that wall. It is still
  13 mm forward of the pod's aft face and about 9 mm inside the torso's side.

## What the checks said

`torso_v8.py`: every fit, gap and keep-out passes, including the new ones:

- the button's room against everything in the pod and the bay;
- the button against every other keep-out;
- each fuse's way out (12 mm straight aft, 1.5 mm over and under its head for a finger and
  thumb, 0.5 mm off its ends) against the board, the bracket, their leads and the button's
  leads. The board is 0.5 mm from it.

Printability passes for the bracket, the pod and the cap with no supports. Not new, and only
reported: the main switch's board-side pair, which runs up aft of the fuses to W6/W7, crosses
both fuses' way out; move it aside to pull a fuse. The four yaw-stator driver-access FAILs are
unchanged by this change.

## TO MEASURE, TO CONFIRM, ESTIMATE

**The protection board** (from the front photo, ±0.7 mm; `BMS_*`):

- its outline, 60 × 34 mm;
- its PCB thickness, 1.5 mm, and its overall height, 2.5 mm (Tom: about 2.4);
- its parts' nearest approach to its edges, 0.3 mm;
- the P− hole (2.7, 31.5) and its 6 × 6 corner pad;
- the B− hole (35.5, 3.4) and its pad, px 31.5–39.5;
- J1's B1–B4, px 48.7, 51.7, 55.0, 58.2 at py 2.5;
- T1 and T2, px 47.3, 50.0, 54.2, 56.9 at py 32.2;
- the bare edge spans above (`BMS_BARE`): look at the board where the lips go.

Its mass, 7.5 g, is an **ESTIMATE**: FR-4 60 × 34 × 1.5 mm at 1.85 g/cm³ is 5.7 g, plus about
2 g of copper, solder and parts. None is listed.

**The button** (from Tom's photos, ±0.5 mm; `BTN_*`):

- the bushing: 6.0 mm (M6 × 0.75 by the look) and 10 mm long;
- the plunger: 2.7 mm across, 8.8 mm past the bushing's end;
- the cap: 8.7 mm across and 8.0 mm long; its top 1.0 mm past the plunger (assumed);
- the nut: 7.75 mm across the flats, 2.0 mm thick;
- the lock washer: 10.3 mm across, 0.6 mm thick (thickness assumed);
- the keyed washer: 12 mm across, 0.8 mm thick (thickness assumed); its tab 6.0 mm from the axis
  and about 1 mm wide (assumed);
- the body: 14 mm along the lugs and 13 mm deep, and 10 mm in the third direction, which is in
  neither photo (assumed);
- the barriers, 3.5 mm; the lugs, 4.0 mm long at 4.8 mm pitch.

**TO CONFIRM:** the button's inline disconnect (a 2-pin JST-PH-style pair, 16 × 6 × 4.5 mm
mated, assumed), and that a fingertip presses a cap 1.5 mm under a 19 mm-tall pocket's rim
(not tried).

**Not settled here:** whether the board carries the get-up's 12 A (#371). The bench guides
(`pcb/power-lite/bringup.md`, power lite's assembly step 13) change when it is fitted.
