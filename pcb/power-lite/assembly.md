# Power lite: assembling the board

*How to solder and check the [power lite](README.md) board, make its leads, and wire the BMS
and main switch. The powered checks are the README's
[Before it goes in the robot](README.md#before-it-goes-in-the-robot). The figures are renders
of this board (`tools/asm_figs.py`), so each one shows the board after its step; they do not show
the wire-pad connectors.*

**No wire is soldered to this board** ([DESIGN.md §14](../../DESIGN.md#14-design-principles), #385).
Rev A has single-hole wire pads, W1–W7, for the BMS and main-switch leads. Each takes a drop-in
connector instead: a binding post in W1, W2, W6 and W7, and a JST PH tap header across W3–W5. Every
lead then unplugs, or comes out of its post, and the board can be replaced.

![The finished board](../../docs/design-v6/figs/powerlite_3d.png)

## Order of work

1. Solder the parts, lowest first (steps 1–12), then the wire-pad connectors.
2. Clean the board, inspect it, and run the meter checks with no power.
3. Make the leads.
4. Fit the fuses and bring the board up on the lab supply: the README's step 2.
5. Check the BMS on the bench, then wire it and the main switch to the board (step 13).
6. Check the inrush with the pack and the servos: the README's step 3.

## What you need

**Parts for one board:**

| ref        | part                                                                          | qty    |
| ---------- | ----------------------------------------------------------------------------- | ------ |
| R1         | 470 Ω, ¼ W, 1 %, axial                                                        | 1      |
| R2, R4, R6 | 10 kΩ                                                                         | 3      |
| R3, R5     | 47 kΩ                                                                         | 2      |
| R7, R8     | 4.7 kΩ                                                                        | 2      |
| D1         | 1N4007                                                                        | 1      |
| C2         | 100 nF, 50 V, ceramic                                                         | 1      |
| Q1, Q2     | PN2222A, TO-92                                                                | 2      |
| LED1, LED2 | 3 mm LED: green (LED1), red (LED2)                                            | 2      |
| D2, D3     | 1.5KE16A TVS                                                                  | 2      |
| J2, J3     | JST B4B-XH-A, B2B-XH-A                                                        | 1 each |
| J11, J12   | JST B2B-PH-K-S (or a straight 2-pin PH header from the IWISS kit), B8B-PH-K-S | 1 each |
| J4–J8      | Molex 22-03-5035                                                              | 5      |
| F1, F2     | Keystone 3568 MINI fuse holder                                                | 2      |
| C1         | 1000 µF, 25 V electrolytic                                                    | 1      |
| J1         | Amass XT60PW-M                                                                | 1      |
| K1         | TE 1-1414610-0 relay                                                          | 1      |
| fuses      | MINI blade, 15 A (F1) and 3 A (F2)                                            | 1 each |
| W1, W2, W6, W7 | Keystone 8737 mini binding post (M2.5 screw, 15 A)                        | 4      |
| W3–W5      | JST B5B-PH-K-S, pins 2 and 4 pulled                                           | 1      |
| tap lead   | JST PHR-5 and 3 SPH contacts                                                  | 1      |

**Tools and supplies:**

- A temperature-controlled iron with a chisel tip, solder and flux.
- Desoldering braid or a pump, flush cutters and wire strippers.
- A multimeter with a diode range.
- A crimper for the JST PH and XH contacts.
- Pliers, to pull the tap header's two spare pins and to hold a binding post while its screw
  is tightened, and a screwdriver for the posts' M2.5 screws.
- Isopropyl alcohol and a brush, and tape to hold parts while you solder.
- Heat-shrink.

## Before you start

- **Every part goes on the top**, the side printed "BIPED POWER LITE rev A". Solder from the
  bottom, and trim each lead to about 1.5 mm after its joint.

- **Lowest parts first.** The board then lies flat on the new parts while you solder them.

- **The wire pads W1, W2, W6 and W7 are named by function on the top**, not by number; only the
  bottom's legend, near its lower edge, gives their numbers. Seen from the top, with "BIPED
  POWER LITE rev A" reading upright along the top edge and J1 (silkscreen "PACK") at the left:
  
  | pad        | top silkscreen               | where                                                    | net                   |
  | ---------- | ---------------------------- | -------------------------------------------------------- | --------------------- |
  | W6         | SW (one label over the pair) | the left of the two pads along the top edge, right of J1 | pack B+               |
  | W7         | SW                           | the right of that pair                                   | switched input (VIN)  |
  | W1         | BMS B- (above it)            | right of J1, under W6                                    | pack −                |
  | W2         | BMS P- (below it)            | under W1                                                 | system ground         |
  | W3, W4, W5 | W3, W4, W5                   | the column right of J2 (silkscreen "BAL"); W5 at the top | cell taps: 1, 2, 3 cells |
  
  A switch has no polarity, so W6 and W7 can take either of its wires. W1 and W2 must not swap.

- **Some pads take more heat.** These join the bottom ground plane with full copper, not thermal
  spokes, because they carry the return current:
  
  - W2, C1's − lead, and the unbanded ends of D2 and D3;
  - pin 3 of J4–J8 and J12, and pin 2 of J3;
  - the emitters of Q1 and Q2.
  
  The large pads in the top copper pours also soak up heat: J1, W1, W6, W7, F1, F2, K1's
  contacts, C1's + lead, and the banded ends of D2 and D3. Use more flux and hold the iron until the solder
  flows through the hole to the top.

- **Check the bare board** with the meter. Each of these should read open:
  
  - W6 (SW, left) to W1 (BMS B-), the pack's + and −;
  - W7 (SW, right) to W2 (BMS P-), the switched input and ground;
  - the + pad of C1 to W2 (BMS P-).

## Solder the parts

### Step 1: resistors R1–R8

![Step 1](../../docs/design-v6/figs/powerlite_asm_01_resistors.png)

Lay them flat, leads bent to 10 mm (0.4"). Either way round is fine.

| ref        | value  | bands (5-band, 1 %)                 |
| ---------- | ------ | ----------------------------------- |
| R1         | 470 Ω  | yellow violet black **black** brown |
| R7, R8     | 4.7 kΩ | yellow violet black **brown** brown |
| R3, R5     | 47 kΩ  | yellow violet black **red** brown   |
| R2, R4, R6 | 10 kΩ  | brown black black red brown         |

470 Ω, 4.7 kΩ and 47 kΩ differ only in the fourth band, so measure each one before you fit it.

### Step 2: D1 (1N4007)

![Step 2](../../docs/design-v6/figs/powerlite_asm_02_d1.png)

**The band goes to the square pad**, the end marked K, on the left. D1 clamps the relay coil when
it turns off. Fitted backwards, it shorts the coil: the relay never closes, and Q1 and D1 carry
the short.

### Step 3: C2 (100 nF)

![Step 3](../../docs/design-v6/figs/powerlite_asm_03_c2.png)

Either way round. Its 5.08 mm leads go into the 5.0 mm holes.

### Step 4: Q1 and Q2 (PN2222A)

![Step 4](../../docs/design-v6/figs/powerlite_asm_04_transistors.png)

- **The flat face goes toward the bottom edge** (toward J12), matching the flat side of the
  printed outline.
- The emitter then lands on the square pad, on the left: onsemi's pin order is E, B, C, left to
  right, facing the flat side.
- Leave about 3 mm of lead under the body, and don't hold the iron on a joint for long.

### Step 5: LED1 (green) and LED2 (red)

![Step 5](../../docs/design-v6/figs/powerlite_asm_05_leds.png)

- **The short lead goes into the square pad**, the side of the flat on the LED's rim. That is
  the cathode.
- LED1 is the green one, below D3: it shows the logic feed. LED2 is the red one, bottom right:
  it shows the servo rail.

### Step 6: D2 and D3 (1.5KE16A)

![Step 6](../../docs/design-v6/figs/powerlite_asm_06_tvs.png)

- **The band goes to the square pad marked K.** On D3 that is the left end. On D2 it is the end
  toward the top edge.
- **Both are polarized, and a backwards one is a short.**
  - D3 sits before the fuses. Backwards, it shorts the pack as soon as the switch is on.
  - D2 backwards blows F1 when the relay closes.
- Their unbanded ends are on the ground plane, so give those joints time.

### Step 7: JST headers J2, J3, J11, J12

![Step 7](../../docs/design-v6/figs/powerlite_asm_07_jst.png)

- **Pin 1 is the square pad.**
- **Line each header's body up with its printed outline.** The pins sit off-centre in the body,
  so it matches only one way:
  - J3, J11 and J12: the wider side of the body faces the bottom edge.
  - J2: the wider side faces W3–W5, toward the middle of the board.
- **Backwards is a wrong connection.** A 2-pin header turned round swaps its pins: J3
  backwards feeds the General Driver reversed.
- J2 and J3 are XH (2.5 mm pitch); J11 and J12 are PH (2.0 mm). A straight 2-pin PH header
  from the IWISS kit works for J11 if it sits within the outline.
- Tack one pin, check that the header sits flat and square, then solder the rest. J12's pins are
  2.0 mm apart: check for bridges.

### Step 8: servo headers J4–J8 (Molex 22-03-5035)

![Step 8](../../docs/design-v6/figs/powerlite_asm_08_servo_headers.png)

![J4–J8 from the top: data at the bevelled corner](../../docs/design-v6/figs/powerlite_servo_header_keys.png)

- **Pin 1 is the square pad**, the lowest pin of each header.
- **The housing's bevelled corner goes at pin 1**, as the printed outline shows: at the
  header's lower end, on the side toward the middle of the board. The wall with the bevel, the
  one the pins sit close to, faces the middle of the board; the wider side faces the right edge.
  - That is how the General Driver's H5 is keyed: its D (data) pin is at its bevelled corner,
    and a stock lead joins the two bevelled corners.
  - Turned the other way, a header still fits the same holes, but a stock lead then puts the
    data wire on ground ([harness.md](harness.md#j4j8-servo-branches-and-the-data-line), #342).
- Pin 3 (the top pin) is on the ground plane.
- **J4 stands 0.35 mm from H2's screw head** (the M2.5 button head in the top-right hole). Seat
  it flat and square, and use no washer under that head.
- **Which header is which:** J4–J7 are the servo branches: right leg, right upper, left leg,
  left upper. J8 is the data input from the General Driver. J8's middle pin is unconnected on
  purpose.

### Step 9: fuse holders F1 and F2 (Keystone 3568)

![Step 9](../../docs/design-v6/figs/powerlite_asm_09_fuse_holders.png)

- Either way round. F1 is the upper one (15 A), F2 the lower one (3 A).
- All four pins sit in copper pours. Fill each hole.
- Leave the fuses out for now.

### Step 10: C1 (1000 µF, 25 V)

![Step 10](../../docs/design-v6/figs/powerlite_asm_10_c1.png)

**The long lead (+) goes into the square pad marked +**, on the left. The stripe on the can (−)
then faces the servo headers. A backwards electrolytic on the 12 V rail fails, and can vent.

### Step 11: J1, the XT60 (Amass XT60PW-M)

![Step 11](../../docs/design-v6/figs/powerlite_asm_11_xt60.png)

- **The plug face points out over the left edge**, overhanging it by 0.25 mm. Its two small
  fixing legs go into the two slots. The slots are plated, so if the legs are metal, solder them
  too: they take the force of plugging and unplugging.
- The upper pin is + and the lower one −, as printed.
- Both pins sit in copper pours. Hold the iron until the solder fills the hole, and add solder
  until the joint is full.

### Step 12: K1, the relay (TE 1-1414610-0)

![Step 12](../../docs/design-v6/figs/powerlite_asm_12_relay.png)

- It fits one way only. Seat it flat.
- Its pins are printed on the board: 85 and 86 are the coil, 30 and 87 the contacts.
- **The contact pins carry the servo rail, up to 15 A.** There are three 30s and three 87s. Fill
  every hole.

### Wire-pad connectors: binding posts in W1, W2, W6, W7, and the tap header in W3–W5

No render: the connectors are not parts of the board's design.

- **The binding posts** (Keystone 8737) go in W1, W2, W6 and W7, from the top. Each is a
  4 mm square body on a single 1.0 mm pin; the wire passes through a 2.8 mm cross hole and the
  M2.5 screw clamps it.
  - The pin is much thinner than the 2.5 mm hole. Tape the post square to the board, with its
    cross hole facing where the lead will leave, and fill the hole from the bottom until the
    solder shows on the top.
  - These pads are in the copper pours (W2 also on the ground plane): use more flux and hold
    the iron until the solder flows through.
- **The tap header** (JST B5B-PH-K-S) goes across W3, W4 and W5, from the top.
  - Pull pins 2 and 4 out of the body with pliers first. Pins 1, 3 and 5 are 4.0 mm apart,
    as W3–W5 are.
  - Seat it flat, clear of J2, tack one pin, check that it is square, then solder the other two.
  - Which end is pin 1 does not matter on the board. The tap lead is checked with the meter in
    step 13 so that each wire reaches the right pad.

## Clean, inspect and check

1. **Clean off the flux** with isopropyl alcohol and a brush, and let the board dry.
2. **Inspect every joint.** Each should be shiny and concave and fill its hole, with no bridges.
   Look hardest at J12, J2, J3 and the TO-92 legs.
3. **Meter checks, with no power and the fuses out:**

| between                                                         | reads                                                                                                          | it checks                |
| --------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- | ------------------------ |
| J1's + pin and W6 (SW, left); J1's − pin and W1 (BMS B-)        | 0 Ω                                                                                                            | J1's polarity            |
| W6 (SW, left) and W1 (BMS B-)                                   | open                                                                                                           | no short across the pack |
| diode range, red on W2 (BMS P-), black on W7 (SW, right)        | a diode drop, about 0.5–0.7 V; open with the leads swapped                                                     | D3 the right way round   |
| diode range, red on W2 (BMS P-), black on C1's + lead           | a diode drop, after a second or two as C1 charges. A reading that keeps climbing to open means D2 is backwards | D2 the right way round   |
| K1's pin 85 (red) and 86 (black)                                | about 75 Ω: the 90 Ω coil with its built-in 470 Ω                                                              | the relay coil           |
| J3 pin 1 and F2's right-hand pins                               | 0 Ω                                                                                                            | J3 the right way round   |
| J3 pin 2, J12 pin 3, and pin 3 of each of J4–J8, to W2 (BMS P-) | 0 Ω                                                                                                            | the grounds              |
| pin 2 of each of J4–J7, to C1's + lead                          | 0 Ω                                                                                                            | the servo rail           |
| pin 1 of each of J4–J7, to J8 pin 1                             | 0 Ω                                                                                                            | the servo data line      |
| pin 1 of each of J4–J8, to W2 (BMS P-) and to C1's + lead       | open                                                                                                           | data apart from GND and SERVO+ |
| each of J4–J8, from the top                                     | its bevelled corner at pin 1, the square pad                                                                   | the headers keyed like H5 |

## Make the leads

**Crimping:** strip each wire so that the conductor fills the contact's wire barrel and the
insulation sits in its insulation barrel. Push each contact into its housing until it clicks,
then tug the wire to check it is held.

| lead                          | board end                               | far end                            | wire                                  | pins                                             |
| ----------------------------- | --------------------------------------- | ---------------------------------- | ------------------------------------- | ------------------------------------------------ |
| J3 to the General Driver's H1 | XHP-2                                   | XHP-2                              | 22 or 24 AWG (XH contacts take 22–28) | pin 1 to pin 1; H1 pin 1 is + (harness check P3) |
| J11 to the E-stop             | PHR-2                                   | the E-Switch's solder lugs 2 and 3 | 24–26 AWG (PH contacts take 24–30)    | below                                            |
| J12 to the General Driver     | PHR-8                                   | P3, H3, H2                         | 24–26 AWG                             | below                                            |
| J4–J8 to the servos           | stock servo leads, 5264-03 at both ends |                                    |                                       | J8 to the General Driver's H5                    |
| W3–W5 to the BMS's taps       | PHR-5, contacts at positions 1, 3, 5    | the BMS's B2, B3, B4 pads, soldered  | 24 AWG (PH contacts take 24–30)     | step 13                                          |

- **The E-stop** is an E-Switch 100SP1T1B1M1QEH miniature toggle (5 A at 28 V DC; the coil
  current is about 0.16 A at a full pack). It is a 2-position changeover: solder the lead to
  terminal 2, the middle one, and terminal 3. Check with the meter that the two wires read 0 Ω
  in the position you call "run" and open in "stop".

- **J12** uses pins 2, 3, 5 and 6 only. Their far ends follow the
  harness.md#j12-control-to-the-esp32:
  
  - pin 2 `SERVO_EN` to P3 pin 4 (IO16);
  - pin 3 GND to P3 pin 3;
  - pin 5 `RAIL_V` to H3 pin 4 (GPIO34);
  - pin 6 `ESTOP_N` to H2 pin 1 (IO4).
  
  The figure in [harness.md, J12](harness.md#j12-control-to-the-esp32) shows where each one
  plugs in. P3 and H2 are 2.54 mm pin headers, which take the elechawk kit's Dupont
  housings; H3 is a JST PH 6-pin header, which takes a PHR-6 (harness.md, "Connector families").

- **The servo leads** are stock: they must put the General Driver's D wire on pin 1 here and its
  G wire on pin 3. Check it with the meter before any servo is connected (harness check P4,
  [bringup.md 4.1](bringup.md#41-p4-the-servo-headers-before-any-servo)).

- **J2 takes the pack's balance plug directly.** Meter the plug first (harness check P2): pin 1
  must be B−.

## First power

1. **Fit the fuses:** 15 A in F1 (the upper holder) and 3 A in F2 (the lower one).
2. **Bring the board up on the lab supply**, without the BMS or the pack: the README's step 2.

## Step 13: wire the BMS and the main switch

![Step 13](../../docs/design-v6/figs/powerlite_asm_13_wires.png)

Do this after the BMS's bench check (the README's step 1) and the first power.

The pack plugs into the board itself: its XT60 into J1, its balance plug into J2. The BMS,
the pack's protection board (a BatterySpace PCB-LI3S10A, #371), is a separate module beside
the board, wired to it, with the activation button on its B− and P−:

```
pack ─XT60─> J1 ─┬─ + ─> W6 ─wire─> main switch ─wire─> W7 ─> fuses, relay, servos
                 └─ − ─> W1 ─wire─> BMS B−  [BMS switch]  BMS P− ─wire─> W2 = system ground
balance plug ─> J2 ─> W3, W4, W5 ─PHR-5 lead─> BMS B2, B3, B4    (cell-voltage sensing)
```

The BMS sits in the pack's negative lead, so a trip cuts the whole robot off from the pack.

| pad        | top silkscreen                   | connector    | to                              | wire                   |
| ---------- | -------------------------------- | ------------ | ------------------------------- | ---------------------- |
| W1         | BMS B-                           | binding post | the BMS's B−, by a WAGO 221 lever-nut | 14 AWG silicone, black |
| W2         | BMS P-                           | binding post | the BMS's P−, the system ground, by a WAGO 221 lever-nut | 14 AWG silicone, black |
| W3, W4, W5 | W3, W4, W5 (see below)           | tap header   | the BMS's B2, B3 and B4         | 24 AWG, PHR-5 lead     |
| W6, W7     | SW (the pair along the top edge) | binding post | the main switch's two terminals | 14 AWG silicone, red   |

- **Rev A's back silkscreen names the taps "W3 B3  W4 B2  W5 B1+"**: those are the pads of
  the BMS the board was drawn for. On the PCB-LI3S10A, W3 goes to B2, W4 to B3 and W5 to B4,
  as the table says.
- **Solder the leads to the BMS's pads first**: the BMS has pads only, so its end of each lead
  stays soldered.
- **The heavy leads go into the binding posts bare.** Strip enough to pass through the cross
  hole, twist the strands, and do not tin them: a tinned end creeps under the screw and loosens.
  Push the wire through, hold the post's body with pliers so the joint does not take the
  torque, tighten the screw, and tug the wire. On the first board, check that a 14 AWG
  silicone conductor passes the 2.8 mm cross hole.
- **The tap lead:** crimp the three wires into the PHR-5 at positions 1, 3 and 5, and plug it
  into the tap header. With the meter, before the pack is connected, find which wire reaches W3,
  W4 and W5, and solder those to the BMS's B2, B3 and B4 in that order (its B1 stays empty).
  Check each again, BMS pad to board pad, 0 Ω.
- **Keep the heavy wires short**, and tie them down so the posts don't carry their weight.
- **Without the main switch,** join the W6 and W7 posts (the two SW pads) with a short 14 AWG
  link. Unplugging the XT60 is then the off switch.
- Then check the inrush with the pack and the servos: the README's step 3.

## Rework: J4–J8 seated with the bevel at pin 3

A board whose servo headers sit with the bevelled corner at pin 3 (the top pin, GND) fails P4:
a stock lead puts the General Driver's data wire on ground. The copper is right; the headers
are turned. Fix it on the board, not in the leads: leads with moved contacts are non-standard.

1. **Unplug everything:** the pack (J1, then J2), every lead in J3–J12. Fuses out.
2. **Desolder each of J4–J8.**
   - Pin 3 of each joins the ground plane with full copper and takes a lot of heat. Add fresh
     solder and flux to each joint first, then clear the holes with a desoldering pump or braid,
     from the bottom.
   - If a pin will not come free, cut the housing's plastic away and take the three pins out one
     at a time, then fit a new 22-03-5035.
   - Do not lever a header out with heat on only one pin: that lifts pads.
3. **Turn each header 180° and solder it back** in the same three holes, as in step 8: the
   bevelled corner at the lower end (pin 1, the square pad), the bevelled wall toward the middle
   of the board.
4. **Check J4 against H2's screw head** when the board goes back in: the head must not touch
   the housing (0.35 mm apart).
5. **Meter checks, no power:**
   - pin 1 of each of J4–J7 to J8 pin 1: 0 Ω;
   - pin 1 of each of J4–J8 to W2 (BMS P-) and to C1's + lead: open;
   - pin 3 of each of J4–J8 to W2: 0 Ω;
   - then harness check P4 with a stock lead, [bringup.md 4.1](bringup.md#41-p4-the-servo-headers-before-any-servo).
6. **Before any torque on the robot**, with the servos back on J4–J7 and J8 to H5: a full bus
   scan, and every leg servo's status and voltage read back. Servos that ran with the swap had no
   proper ground (#342).

## Regenerating the figures

The step figures are renders of `power-lite.kicad_pcb`. Each shows only the parts placed by its
step, with those parts outlined and their pin 1 or polarity marked. The close-up of J4–J8
(`powerlite_servo_header_keys.png`) marks each header's data and GND pads and the bevel of its
outline; `--keys` renders only that one. Run from `pcb/power-lite`:

```
uv run --with matplotlib --with pillow --with numpy python tools/asm_figs.py <work dir> [--keys]
```
