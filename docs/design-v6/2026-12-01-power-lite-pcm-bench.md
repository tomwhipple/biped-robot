# The BatterySpace PCB-LI3S10A on the bench: it cuts off at 2.5 V a cell, and needs activating (2026-12-01)

*A dated record of Part 1 of [`pcb/power-lite/bringup.md`](../../pcb/power-lite/bringup.md),
run by Tom on the replacement pack protection board (#371), with one lab supply and a meter.
The board is BatterySpace's
[PCB-LI3S10A](https://www.batteryspace.com/protection-circuit-module-pcb-for-3s-li-ion-battery-pack-at-10a-limit.aspx)
(#3511), chosen on 2026-11-29 ([options record](2026-11-19-bms-replacement-options.md)). The
steps were adapted to its pads as the session went; the session was not filmed.*

## Result

**The board protects the pack against deep discharge, and it must be activated every time it
gets power.**

- **It cuts off at about 7.5 V, 2.5 V a cell**, the middle of the listing's 2.50 ±0.1 V.
- **Each cell is watched on its own:** pulling any one cell to 2.0 V, with the other two at
  4.0 V, cut the output off.
- **It stays off after a cut-off.** The output did not come back with the supply raised to
  12.5 V, nor with the load lifted. The listing's "release at 3.0 V" did not happen.
- **It comes up off.** As delivered, after the supply was switched off and on, and after the
  supply's + lead was unclipped and reclipped, the output was off.
- **A one-second link from B− to P− turns it on**, and it stays on. The link also works
  through 470 Ω. Nothing else tried did. The product page says nothing about activation.

So the robot needs a way to make that link: a push-button with 470 Ω in series, across B− and
P− (W1 and W2). And a
drained pack cannot switch the robot back on by itself when its voltage rebounds.

**Not settled here:** whether it carries the get-up's 12 A (no load resistor on the bench),
and its standing drain when on (the reading was not valid, below).

## The board as received

![The board, component side](figs/2026-12-01-pcm-board-front.jpg)
![The board, bare side](figs/2026-12-01-pcm-board-back.jpg)

| | the listing's drawing ([3511-drawing.jpg](https://www.batteryspace.com/prod-specs/3511-drawing.jpg)) | the board received |
|---|---|---|
| silkscreen | not legible | `PCM-L04S20-G72`, `L60*W34MM` |
| MOSFETs | Q1B, Q1D, Q2B, Q2D shown; Q1A, Q1C, Q2A, Q2C painted over in grey | Q1B, Q1D, Q2B, Q2D fitted; the other four positions empty |
| sense resistors | three marked R005 (RS1, RS2, RS3) | two marked R010 (RS1, RS2); RS3 empty |
| T1, T2 | two pairs of holes, a 0 Ω (R24, R30, marked 000) under each | the same; R24 and R30 marked 0 |
| cell taps (J1) | B1–B4; B2, B3 and B4 have been soldered, B1 has not | B1–B4, untouched |
| chip (U2) | 20 pins, marking not legible | 20 pins, marking not legible in the photo |

- **Size:** 60 × 34 mm (the silkscreen, and the cutting mat's grid in the photo; not
  calipered). **About 2.4 mm over its tallest part with the PCB** (Tom); 2.5 mm is the figure
  to design to.
- **It is a lower-current build of a shared PCB, not a faulty one** (read from the photos).
  The empty MOSFET positions are the ones the drawing paints out, and the MOSFETs in each row
  are in parallel, as are the sense resistors. Fitting more of either raises the current the
  board carries and the current it trips at; it adds no function.
- **The sense resistance is 5 mΩ** (two 10 mΩ in parallel), not the drawing's 1.67 mΩ. The
  over-current trip scales inversely with it. The listing's 20 ±5 A fits a chip that trips at
  100 mV across 5 mΩ; that is an inference from a common threshold, not a measurement.
- **B1 is not used on this build.** It read open to B− unpowered and 0 V powered, and linking
  it to B− changed nothing. The cell-input resistors R20, R22 and R29 are empty on this board
  and on the drawing's.
- **T1 and T2 need nothing connected** (read from the photos, not metered): each pair has a
  0 Ω link under it, the usual stand-in for an optional temperature switch.
- **The maker is probably AYAA Technology** (an inference from the part naming: AYAA publishes
  [`PCM-L04S20-E22`](https://ayaatech.com/wp-content/uploads/2025/02/PCM-L04S20-E22.pdf), a
  different and larger board, and BatterySpace sells other boards named this way). AYAA's
  sheets list "NTC", "Temperature switch" and "Activation Method" as options a board has or
  has not. No document for `-G72` was found (three guessed URLs on ayaatech.com returned 404;
  its site search has no such listing), and the BatterySpace page links none.

## Readings

The rig: the lab supply as the pack, limited to 0.1 A. Three 1 kΩ in series as the cells:
supply + on B4, the taps on B3 and B2, the bottom on the supply's −, which also goes to the B−
pad. A 1 kΩ load from the supply's + to P− (the board has no P+ pad), the meter across it as
the output. B1, T1 and T2 open.

| step | reading | expected | measured | pass |
|---|---|---|---|---|
| 0 | B1 to B−, unpowered | — | open | — |
| 0 | B2 and B3 to B−, unpowered | megohms | about 15 MΩ, falling to about 5 MΩ | — |
| 0 | B4 to B−, unpowered | megohms | about 10 MΩ, rising to open | — |
| 1.2 | taps at 11.1 V | 3.7 / 7.4 / 11.1 V | as expected (Tom) | yes |
| 1.2 | output at 11.1 V, as delivered | ≈ 11.1 V | **0.054 V: off** | — |
| 1.2 | B1 against B−, powered | — | 0 V; linking B1 to B− left the output off | — |
| 1.2 | powered up with no load, the load connected 5 s later | — | 0.054 V: still off | — |
| 1.2 | after a 1 s link from B− to P−, the supply on and the load connected | — | **11.08 V, and it held** | — |
| 1.4 | cut-off, sweeping down from 10.5 V in 0.1 V steps of 5 s | 7.2–7.8 V | **about 7.5 V** | yes |
| 1.5 | back on with the supply raised in steps | about 9.0 V (listing) | **not back at 12.5 V** | no |
| 1.5 | back on at 11.1 V with the load lifted and replaced | — | no | — |
| 1.5 | back on at 11.1 V after the 1 s link | — | yes, 11.03 V | — |
| 1.6 | on by itself after the supply was off for 10 s | yes | **no, 0.054 V**; the link brought it back | no |
| 1.6 | on by itself after the supply's + lead was off for 10 s | yes | **no**; the link brought it back | no |
| — | the link made with the load unclipped from P− | — | on: 11.03 V with the load back | — |
| — | powered up with nothing on P− (no load, no meter), the load connected 5 s later | — | still off | — |
| — | the link made through 470 Ω, the load unclipped from P− | — | **on** with the load back | — |
| — | one cell at 2.0 V, the others at 4.0 V (supply 10.0 V, a fourth 1 kΩ across one divider resistor), each cell in turn | cuts off | cut off, all three | yes |
| 1.3 | standing current, off (before the link) | µA | 0 mV across 1 kΩ in the B− lead | — |
| 1.3 | standing current, on | ≤ 150 µA a cell (listing) | **not valid:** 1.894 V and 4.251 V across the 1 kΩ | — |

- **0.054 V across the 1 kΩ load when off** is 54 µA: the board holds P− towards B− through
  about 200 kΩ. So with the load unclipped, a meter from the supply's + to P− reads about 11 V
  whether the board is on or off. **Only a reading with the load connected says which.**
- **Two attempts at the charger wake of bringup.md 1.2** (the supply's − moved to P−, a 470 Ω
  between B− and P−) showed nothing: the connections were changed with the supply off, so the
  board lost its power each time. They are not a test of that wake.
- **1.6 was run once each way**, not three times.
- **The standing current with the board on is in the milliamp range, and was not measured.**
  With volts across the 1 kΩ, the board's negative sat volts above the supply's and its bottom
  cell no longer read 3.7 V, so the two readings do not give a current. A resistor of 100 Ω or
  less in the B− lead would. At 2 mA, for example, a 4.2 Ah pack left plugged in with the
  board on would reach the board's own cut-off in about two months.
- **Not run:** 1.7 (12 A for 2 s: no load resistor); the short-circuit, over-current and
  over-charge cut-offs.

## What it means for the robot

- **Wiring:** W1 to B−, W2 to P−, W3 to B2, W4 to B3, W5 to B4. B1, T1 and T2 stay open.
- **An activation push-button with 470 Ω in series, across B− and P−.** The board is on the
  pack's side of the main switch, so it comes up off at every pack change and stays off after
  every cut-off, and it does not turn itself on with nothing on P−. Through 470 Ω the link
  works with the load unclipped, which is the robot with its main switch off: press the
  button, then switch on. The resistor keeps a held button from bypassing the protection (it
  passes 27 mA at most), and with a load connected it cannot pull P− down to B−.
- **A cut-off cannot undo itself.** A pack that rebounds past 9.0 V at rest does not switch the
  logic back on, the question the options record left open. The robot stays dark until the
  button is pressed.
- **Any other trip may need the button too** (not tested). The listing gives "cut load" as the
  release after an over-current or short-circuit trip, and it also gave a voltage release that
  did not happen. So the relay's inrush (bring-up Part 4) and the get-up's 12 A matter more: a
  trip would leave the robot without power until someone reaches the button.
- **The 12 A check** can use the robot as the load: the board in the negative lead between the
  bench supply and the robot, the divider as the cells, and a get-up. It needs 14 AWG leads
  soldered to B− and P−.
- **The firmware's pack guard stays the protection at 3.0 V a cell** (it lands below 10.0 V).
  This board is the backstop at 2.5 V, the level OVONIC calls likely unrecoverable.
- **Keep unplugging the pack after every session** until the standing current with the board
  on is measured.
- **It does not fit the power bay's bracket**, which is drawn for the ShillehTek's
  56.8 × 44.8 × 4.0 mm (`BMS_*` in `cad/v6/dimensions_v6.py`). Standing 60 mm tall, its top
  edge is 2.45 mm inside the clearance kept under the cap's +y top block; laid 60 mm across,
  it needs more than the 45.4 mm free beside the fuses. Its B− and P− pads are also in
  different places. The bracket needs redrawing (#371).

## The activation button (Tom, the same day)

![The button in its bag](figs/2026-12-01-activation-button.jpg)

Tom chose a button he has: a RadioShack 275-1549 "SPDT Momentary Mini Switch", a panel-mount
push-button with a threaded bushing and three solder lugs marked NC, COM and NO. Its bag gives
"Contacts rated 3A at 125VAC, 1A at 250VAC" and no DC rating or drawing. It is wired COM and NO,
with the 470 Ω in series, so it carries 27 mA at most.

![The button taken apart, on the cutting mat's inch rule](figs/2026-12-01-activation-button-parts.jpg)

Its sizes, **estimated from this photo** against the mat's 1/8 in ticks (11.1 px/mm beside the
parts; ±0.5 mm, the parts standing a few millimetres over the mat). They are to be calipered
before anything is printed to them:

| | estimate |
|---|---|
| bushing thread | 5.7–6.0 mm across, about 0.75 mm pitch: it reads as M6 × 0.75, not 1/4 in (the keyed washer's bore is 6.2 mm, the nut's 5.1 mm) |
| bushing length | about 10 mm from the body, with one nut left on it; about 6 mm of thread above that nut |
| plunger | 2.7 mm across (2.3 mm at its tip), standing 8.8 mm past the bushing's end, released |
| cap | about 8.7 mm across, its skirt's bore about 7.5 mm; its length is not in this view (about 8 mm in the bag photo) |
| nut | 7.5–8 mm across flats, about 2 mm thick |
| lock washer | about 10.3 mm across, internal teeth |
| keyed washer | about 12 mm across, 6.2 mm bore, a bent locating tab about 6 mm from the axis |
| body | about 14 mm along the row of lugs, about 13 mm from the bushing's base to the plastic's shoulder, then 3.5 mm of barriers between the lugs; its third dimension is not in this view |
| lugs | three in a row at about 4.8 mm pitch, about 3.5–4 mm past the barriers |
| behind the panel | about 20–21 mm from the bushing's base to the lugs' tips; allow 25 mm or more with the soldered leads |
| overall | about 40 mm from the plunger's top to the lugs' tips, without the cap |

The body is marked with a maker's logo, a part number that reads as 55PE106, "3A 125V AC",
"1A 250V AC" and "NC COM NO" over "1 2 3".

## Next

Tracked in #371: the activation button, the 12 A check with the robot as the load, the
bracket, and the pad names in the assembly guide and the README when it is fitted.
