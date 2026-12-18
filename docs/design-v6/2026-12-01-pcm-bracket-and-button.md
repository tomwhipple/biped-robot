# The PCB-LI3S10A's bracket and its activation button (2026-12-01)

*A dated decision record for #371: where the pack protection board (BatterySpace PCB-LI3S10A)
stands in the power bay, how its bracket holds it, and where the activation button goes. The
evidence is the [bench record](2026-12-01-power-lite-pcm-bench.md) and its three photos. The
numbers are in `cad/v6/dimensions_v6.py` (`BMS_*`, `BTN_*`) and `cad/v6/torso_v8.py`
(`power_bracket_v8`, `switch_pod_v8`). The CAD calls the protection board "the BMS".*

## What was chosen

**The board stands 60 mm tall and 34 mm across in the old board's slot beside the fuses**, bare
face forward on six rigid pads on its bracket, component side aft (bay coordinates: x
−66.91 … −69.41, y 11.53 … 45.53, z −69.15 … −9.15). Laid across, it would need 60 mm where
45.4 mm is free.

- **The cap's +y top corner block.** The board's top is 1.85 mm above the block's underside,
  but at 34 mm across it ends 5.73 mm inboard of the block (y 45.53 against 51.26). It passes
  beside the block, so the block and the cap are unchanged. The assert says that: the board
  clears the block in y by 1.0 mm or more, or in z.
- **Its turn, seen from aft:** the photo turned a quarter clockwise, so the photo's left edge
  (C1, C2, the P− pad) is its top and the photo's bottom edge (B−, J1) is its +y edge
  (`bms_yz`). P− is then its top −y corner (y 14.0, z −11.9), B− mid-height on its +y edge
  (y 42.1, z −44.7) and the balance taps low on that edge (y 43.0, z −60.9 … −67.4).
- **Its leads are hardwired and leave its bare face** (Tom, 2026-12-02, after the first print:
  "redesign for already hardwired leads on the bottom of the board"; "the bottom" read as its
  bare back face, the face toward the bracket and power lite, which he confirmed). Each wire
  goes into its pad's hole from the bare side, its solder joint on the parts face, and leaves
  the bare face straight forward: the 14 AWG B− and P−, the button's two 24 AWG on the same
  two pads, and the three 24 AWG at J1. **How each leaves its pad, straight out or bent along
  the face, is TO CONFIRM on the board.** Both ends of every lead are soldered, so no lead can
  be threaded through a closed hole: the bracket gives each a **slot open to its edge**
  (`pbr_lead_slots`):

  | slot | for | where (bay) | size | open to |
  |---|---|---|---|---|
  | P− | P−'s 14 AWG and the button's 24 AWG | the plate's top −y corner cut away: y < 16.63, z > −14.45 | 5.2 mm round the 14 AWG's axis | −y and the top |
  | B− | B−'s 14 AWG and the button's 24 AWG | y > 39.53, z −47.25 … −42.05 | 5.2 mm tall | +y |
  | J1 | B2, B3, B4 (24 AWG) | y > 40.98, z −68.85 … −59.35 | 9.5 mm tall, 2.7 mm wide round the column | +y |

  A 14 AWG (3.4 mm) has 0.8 mm round it in its slot (the 2 mm wire margin starts past the
  plate) and bends forward of the plate, in the 11.7 mm between the bracket and power lite.
  The routes get shorter: P−'s 38 mm to W2 (was 51), B−'s 61 mm to W1 (was 75), the balance
  leads 52 mm. The button's two leads leave the same slots, turn round the board's side edges
  and run aft of it to its disconnect: 75 mm to B− and 80 mm to P− (were 64 and 59).
- **What it rests on:** six rigid pads, 4 × 4 mm and 1.0 mm tall, on the plate under bare,
  joint-free areas of its back face, each at least 1 mm from every slot (`PBR_PADS`): y 17.25
  at z −30 and −52 (the plate's −y band), y 36.84 at z −24 and −52 (the spine), y 28.0 at
  z −11.4 (the top band) and z −65.0 (the bottom band). No foam.
- Nothing covers its parts: the cap is 7.7 mm off them, and it carries 12 A peaks.

**The bracket holds it with rigid hooks, rigid stops and one latch, on bare PCB only.** From
the front photo, the edges are bare (no part or pad within about 1.5 mm, solder mask over
traces counted as bare) at: the photo's left edge, py 0–13 and 21–27 mm; its right edge, py
5–11.5 and 18–29; its bottom edge, px 0–12 and 40–46.5; its top edge, px 34.5–46 (parts 1.7 mm
in). The printed snaps on long arms broke at once (Tom, 2026-12-02), so nothing flexes but one
short latch:

| hold | type | where (bay) | lip over the PCB |
|---|---|---|---|
| ledge | rigid; the board stands on it | z −69.15, y 17.0 … 43.0 | — |
| top hook 1 | rigid, 0.1 mm over the top edge | y 41.03 … 44.53 (photo py 1.0–4.5, in 0–13) | 0.5 mm |
| top hook 2 | rigid, 0.1 mm over the top edge | y 19.03 … 24.03 (photo py 21.5–26.5, in 21–27) | 0.5 mm |
| −y stops | rigid ribs, 0.3 mm off the edge, on plate tabs their own length | z −21 … −17 and −55.0 … −44.6 | none |
| +y stops | the same | z −22 … −14 and −55.55 … −50.05 | none |
| latch | a tongue in the plate, bending down in the plate's plane | free end y 17.0, root y 24.5; lip y 17.0 … 18.0 (photo py 27.5–28.5, in 18–29) | 0.5 mm |

**The latch.** It is the ledge's stretch under the bottom edge toward the −y corner, cut free
of the plate by a 0.6 mm slot over it. The slot ends at the root in a Ø2 mm relief hole, which
is its root fillet (radius 1 mm). Its free end is open at the plate's corner. It is 7.5 mm
free, 2.0 mm thick at its root and 0.8 mm at its tip (its underside rises), 5.0 mm deep (the
plate and the ledge, from the bed up), and it carries its lip at its tip.

To let the board by, it bends down 0.5 mm at its lip, 7.0 mm from its root. It bends in the
plate's own plane, the bed's plane as it prints flat: its stress runs along its layers, not
across them.

| | free length | root thickness | lever | deflection | strain (repo formula, root t) | peak strain, tapered |
|---|---|---|---|---|---|---|
| the latch | 7.5 mm | 2.0 → 0.8 mm | 7.0 mm | 0.5 mm | 3.06 % | **1.75 %**, about 16 N |
| bottom snap (broke) | 15.4 mm | 1.0 mm | 10.4 mm | 0.8 mm | 1.11 % | — |
| −y snap (broke) | 15.4 mm on a 6 mm bar 1.5 mm tall | 1.2 mm | 11.7 mm | 0.8 mm | 1.05 % | — |
| +y snap (broke) | 19.8 mm on a 5 mm bar 1.6 mm tall | 1.2 mm | 17.1 mm | 0.8 mm | 0.50 % | — |
| torso snap fingers (accepted) | — | 2.6 mm | — | 0.5 mm | 1.35 % | — |

The three snaps that broke were bent less than the robot's accepted snaps at their full
deflection. What broke them was their form, not their design strain. They were 1.0–1.2 mm
walls (two or three perimeters) 15–20 mm long, two of them on thin bars at the end of an
arm, loaded at their tips through a lip standing out of their plane. That puts twist and a
lever on a small root, which handling and fitting can overload.

The latch is the opposite form. It is short and 2.0 mm at its root, rooted straight in the
plate with a 1 mm fillet, and it bends in its layers' plane. It is bent harder: 1.75 % at full
deflection, against the 1.35 % the robot's snaps were designed to. Eastman gives 50 MPa at
yield and a 2000–2100 MPa modulus for PETG (Eastar 6763), so about 2.5 % at yield as a linear
figure, which puts the latch at about 70 % of yield.

At the 6.0 mm the owner asked for, with the same taper and lip, it would bend 2.86 %, past
yield, so it is 7.5 mm. A 0.4 mm lip at 6.0 mm (2.28 %) was the other choice; it would leave
0.3 mm of reach after the board's 0.1 mm of play.

**Unproven until printed:**
- whether printed PETG takes 1.75 % in this latch, for the few times the board goes in and
  out, without whitening or a set;
- whether 16 N is a comfortable press.

**What else changed with it.**
- The board stands 0.4 mm higher (`PBR_LEDGE_T` 2.0 mm), so that the latch's root is 2.0 mm
  thick and its underside, bent, stays above the torso's bottom.
- The top hooks are rigid, deeper (risers 2.0 mm) and 0.1 mm over its top edge, with 1.6 mm
  lips.
- Both bracket screws are M2.5 × 6 flat heads, countersunk flush under the board.
- The torso, the cap and the power board are unchanged.
- The bracket is 3.9 g.

**Retention, now that it rests on rigid pads.** A pull straight aft at any point of the board
is taken when the line from some pad to that point passes through the lips' contact patches:
the board is a lever, the lips its fulcrum, the pad its far end. `bms_retention` checks it at
the four corners, which covers every point between them, with the line 1.0 mm inside the
lips' hull. Each corner is held, on the pad at (36.8, −24.0) or at (17.2, −30.0).

Against its stops it moves at most 0.30 mm across, 0.10 mm up and down and 0.1 mm aft, and
turns at most 0.18° in its plane. Every lip still reaches 0.40 mm over the PCB, the latch's
least (≥ 0.4 asserted).

The first bracket, on foam, had no rigid pads. Its four lips were checked by the corner rule
that went with foam (a lip within 15 mm of every corner) in the previous revision.

**Fitting it over the wired board.**
1. Power lite goes onto its bosses with the protection board hanging on its leads.
2. The bracket goes on from aft onto its standoffs with each lead laid sideways into its
   slot: P−'s pair into the top −y corner, B−'s pair and J1's three into the +y edge.
   `check_fits` sweeps the bracket in over the leads' cores, which pass in their slots,
   0.00 mm³.
3. Its two screws are driven from aft while the board is held out of the bay on its leads,
   which are 38–61 mm long. A 7 mm driver on either screw clears the leads in their slots
   (`check_screw_access`).
4. Then the board goes in: tilted 25°, its top edge under both rigid hooks, swung in. The
   latch's ramp lets its bottom edge by (the swing: worst intersection 0.15 mm³ with the lip
   aside).
5. To take it out, press the latch's lip down 0.5 mm with a fingertip or a small screwdriver,
   swing the bottom out and lower the top out of the hooks.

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

**Which printed parts change:** `power_bracket_v8` (new; reprint it) and `switch_pod_v8` (the guard pocket,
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
- the board held on its bracket (`bms_retention`, above), the board swung in under both top
  hooks (worst intersection 0.15 mm³, under the 0.5 mm³ the sweep allows), the bracket in
  over the leads in its slots (0.00 mm³), and its two screws' drivers clear of the leads;
- each fuse's way out (12 mm straight aft, 1.5 mm over and under its head for a finger and
  thumb, 0.5 mm off its ends) against the board, the bracket, their leads and the button's
  leads. The board is 0.5 mm from it.

Printability passes for the bracket, the pod and the cap with no supports. Not new, and only
reported: the main switch's board-side pair, which runs up aft of the fuses to W6/W7, crosses
both fuses' way out; move it aside to pull a fuse. The four yaw-stator driver-access FAILs are
unchanged by this change.

## TO MEASURE, TO CONFIRM, ESTIMATE

The board's outline is measured: 60 × 34 mm (Tom, calipers, 2026-12-01). The bracket's pocket for it is 60.6 mm from the ledge to the top hook and 0.3 mm clear of each long edge.

**The protection board** (from the front photo, ±0.7 mm; `BMS_*`):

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

**TO CONFIRM:**
- the button's inline disconnect (a 2-pin JST-PH-style pair, 16 × 6 × 4.5 mm mated, assumed);
- that a fingertip presses a cap 1.5 mm under a 19 mm-tall pocket's rim (not tried);
- how each hardwired lead leaves the board's bare face (straight out is assumed), and that
  nothing on that face but the leads stands proud where the six pads touch it;
- the latch: that it takes its 1.75 % without whitening or a set, and that about 16 N
  presses it.

**Not settled here:** whether the board carries the get-up's 12 A (#371). The bench guides
(`pcb/power-lite/bringup.md`, power lite's assembly step 13) change when it is fitted.
