# Power lite: assembling the board

*How to solder and check the [power lite](README.md) board, make its leads, and wire the BMS
and main switch. The powered checks are the README's
[Before it goes in the robot](README.md#before-it-goes-in-the-robot). The figures are renders
of this board (`tools/asm_figs.py`), so each one shows the board after its step.*

![The finished board](../../docs/design-v6/figs/powerlite_3d.png)

## Order of work

1. Solder the parts, lowest first (steps 1–12).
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
| J2, J3     | JST S4B-XH-A (side entry), B2B-XH-A                                           | 1 each |
| J13        | JST B3B-XH-A                                                                  | 1      |
| J9, J10    | Phoenix Contact PT 2,5/ 2-5,0-H (1935776), 2-position screw terminal          | 2      |
| J11, J12   | JST B2B-PH-K-S (or a straight 2-pin PH header from the IWISS kit), B8B-PH-K-S | 1 each |
| J4–J8      | Molex 22-03-5035                                                              | 5      |
| F1, F2     | Keystone 3568 MINI fuse holder                                                | 2      |
| C1         | 1000 µF, 25 V electrolytic                                                    | 1      |
| J1         | Amass XT60PW-M                                                                | 1      |
| K1         | TE 1-1414610-0 relay                                                          | 1      |
| fuses      | MINI blade, 15 A (F1) and 3 A (F2)                                            | 1 each |

**Tools and supplies:**

- A temperature-controlled iron with a chisel tip, solder and flux.
- Desoldering braid or a pump, flush cutters and wire strippers.
- A multimeter with a diode range.
- A crimper for the JST PH and XH contacts.
- A 0.6 × 3.5 mm flat screwdriver for J9 and J10 (Phoenix SZS 0.6×3.5 or any of that size).
- Isopropyl alcohol and a brush, and tape to hold parts while you solder.
- Heat-shrink.

## Before you start

- **Every part goes on the top**, the side printed "BIPED POWER LITE rev B". Solder from the
  bottom, and trim each lead to about 1.5 mm after its joint.

- **Lowest parts first.** The board then lies flat on the new parts while you solder them.

- **The leads' connectors are named by function on the top**; the bottom's legend, in the
  middle, gives their pins. Seen from the top, with "BIPED POWER LITE rev B" reading upright
  along the top edge and J1 (silkscreen "PACK") at the left:
  
  | ref | top silkscreen                      | where                                               | pins                                      |
  | --- | ----------------------------------- | --------------------------------------------------- | ----------------------------------------- |
  | J9  | J9; SW B+ and SW VIN at its openings | on the top edge, right of J1; openings face right   | 1 (lower) switched input VIN, 2 (upper) pack B+ |
  | J10 | J10, BMS; B- and P- at its openings | under J1; openings face the bottom edge             | 1 (left) B− to the BMS, 2 (right) P−: the system ground |
  | J2  | BAL J2                              | on the left edge, under J10; the plug goes in from the left | 1 (upper) B−, 2, 3, 4 (lower) B+     |
  | J13 | J13, TAPS                           | right of J2                                         | 1 (upper) 3.7 V, 2 7.4 V, 3 (lower) 11.1 V |
  
  A switch has no polarity, so J9 can take either of its wires. J10's two must not swap.

- **Some pads take more heat.** These join the bottom ground plane with full copper, not thermal
  spokes, because they carry the return current:
  
  - J10 pin 2, C1's − lead, and the unbanded ends of D2 and D3;
  - pin 3 of J4–J8 and J12, and pin 2 of J3;
  - the emitters of Q1 and Q2.
  
  The large pads in the top copper pours also soak up heat: J1, J9, J10 pin 1, F1, F2, K1's
  contacts, C1's + lead, and the banded ends of D2 and D3. Use more flux and hold the iron until the solder
  flows through the hole to the top.

- **Check the bare board** with the meter. Each of these should read open:
  
  - J9 pin 2 (SW B+) to J10 pin 1 (B-), the pack's + and −;
  - J9 pin 1 (SW VIN) to J10 pin 2 (P-), the switched input and ground;
  - the + pad of C1 to J10 pin 2 (P-).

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

### Step 7: JST headers J2, J3, J11, J12, J13

![Step 7](../../docs/design-v6/figs/powerlite_asm_07_jst.png)

- **Pin 1 is the square pad.**
- **Line each header's body up with its printed outline.** The pins sit off-centre in the body,
  so it matches only one way:
  - J3, J11 and J12: the wider side of the body faces the bottom edge.
  - J13: the wider side faces J2, toward the left edge.
- **J2 is the side-entry header (S4B-XH-A).** Its body lies flat on the board, the opening
  toward the left edge, its face 0.25 mm inside it; the pins come down at the back, pin 1 the
  upper one. Hold it flat while you tack the first pin: tilted, the plug will not seat.
- **Backwards is a wrong connection.** A 2-pin header turned round swaps its pins: J3
  backwards feeds the General Driver reversed.
- J2, J3 and J13 are XH (2.5 mm pitch); J11 and J12 are PH (2.0 mm). A straight 2-pin PH header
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

### Step 9: fuse holders F1 and F2 (Keystone 3568), screw terminals J9 and J10 (Phoenix PT 2,5)

![Step 9](../../docs/design-v6/figs/powerlite_asm_09_fuse_holders.png)

- **The fuse holders:** either way round. F1 is the upper one (15 A), F2 the lower one (3 A).
  All four pins sit in copper pours. Fill each hole. Leave the fuses out for now.
- **J9 and J10's wire openings face where the leads go**, as the printed outlines and the
  labels beside them show: J9's to the right (the labels SW B+ and SW VIN), J10's toward the
  bottom edge (B- and P-). Turned round, a block still fits its holes, but its leads then run
  into the parts beside it.
- Seat each block flat and solder both pins: they sit in the copper pours (J10's pin 2 on the
  ground plane), so give them time and fill each hole. Their pins carry 15 A.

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

## Clean, inspect and check

1. **Clean off the flux** with isopropyl alcohol and a brush, and let the board dry.
2. **Inspect every joint.** Each should be shiny and concave and fill its hole, with no bridges.
   Look hardest at J12, J2, J3, J13 and the TO-92 legs.
3. **Meter checks, with no power and the fuses out:**

| between                                                         | reads                                                                                                          | it checks                |
| --------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- | ------------------------ |
| J1's + pin and J9 pin 2 (SW B+); J1's − pin and J10 pin 1 (B-)   | 0 Ω                                                                                                            | J1's polarity            |
| J9 pin 2 (SW B+) and J10 pin 1 (B-)                             | open                                                                                                           | no short across the pack |
| diode range, red on J10 pin 2 (P-), black on J9 pin 1 (SW VIN)  | a diode drop, about 0.5–0.7 V; open with the leads swapped                                                     | D3 the right way round   |
| diode range, red on J10 pin 2 (P-), black on C1's + lead        | a diode drop, after a second or two as C1 charges. A reading that keeps climbing to open means D2 is backwards | D2 the right way round   |
| J2 pins 1–4 to J10 pin 1, J13 pin 1, J13 pin 2, J9 pin 2         | 0 Ω each                                                                                                       | J2 and J13 pin for pin   |
| K1's pin 85 (red) and 86 (black)                                | about 75 Ω: the 90 Ω coil with its built-in 470 Ω                                                              | the relay coil           |
| J3 pin 1 and F2's right-hand pins                               | 0 Ω                                                                                                            | J3 the right way round   |
| J3 pin 2, J12 pin 3, and pin 3 of each of J4–J8, to J10 pin 2 (P-) | 0 Ω                                                                                                            | the grounds              |
| pin 2 of each of J4–J7, to C1's + lead                          | 0 Ω                                                                                                            | the servo rail           |
| pin 1 of each of J4–J7, to J8 pin 1                             | 0 Ω                                                                                                            | the servo data line      |
| pin 1 of each of J4–J8, to J10 pin 2 (P-) and to C1's + lead    | open                                                                                                           | data apart from GND and SERVO+ |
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
| J13 to the BMS's taps         | XHP-3                                   | the BMS's three tap pads, soldered | 24 AWG (XH contacts take 22–28)       | step 13                                          |
| J9, J10                       | bare stranded ends in the screw terminals (no crimp) | the switch's terminals; the BMS's B− and P− pads | 14 AWG silicone          | step 13                                          |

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

- **J2 takes the pack's balance plug directly**, from the left edge. Meter the plug first
  (harness check P2): pin 1 must be B−.

## First power

1. **Fit the fuses:** 15 A in F1 (the upper holder) and 3 A in F2 (the lower one).
2. **Bring the board up on the lab supply**, without the BMS or the pack: the README's step 2.

## Step 13: wire the BMS and the main switch

![Step 13](../../docs/design-v6/figs/powerlite_asm_13_wires.png)

Do this after the BMS's bench check (the README's step 1) and the first power.

The pack plugs into the board itself: its XT60 into J1, its balance plug into J2. The BMS
([ShillehTek 3S, 25 A](https://shillehtek.com/products/3s-12v-18650-lithium-battery-protection-board-11-1v-12-6v-balanced-25a))
is a separate module beside the board, wired to it:

```
pack ─XT60─> J1 ─┬─ + ─> J9.2 ─wire─> main switch ─wire─> J9.1 ─> fuses, relay, servos
                 └─ − ─> J10.1 ─wire─> BMS B−  [BMS switch]  BMS P− ─wire─> J10.2 = system ground
balance plug ─> J2 ─> J13 ─XHP-3 lead─> BMS B3, B2, B1+   (cell-voltage sensing)
```

The BMS sits in the pack's negative lead, so a trip cuts the whole robot off from the pack.

| board        | top silkscreen      | to                                                  | wire                   |
| ------------ | ------------------- | --------------------------------------------------- | ---------------------- |
| J10 pin 1    | B-                  | the BMS's B−                                        | 14 AWG silicone, black |
| J10 pin 2    | P-                  | the BMS's P−, the system ground                     | 14 AWG silicone, black |
| J13 (XHP-3)  | TAPS                | the BMS's taps, pin 1 to 3: B3, B2, B1+ on the ShillehTek (B2, B3, B4 on the PCB-LI3S10A) | 24 AWG |
| J9 pins 1, 2 | SW VIN, SW B+       | the main switch's two terminals                     | 14 AWG silicone, red   |

- **Solder the leads to the BMS's pads first**, and crimp J13's XHP-3 (harness.md, J13).
- **Into J9 and J10:** strip 6.5 mm, twist the strands and do not tin them. Push each end in
  until its insulation meets the block, tighten the screw to 0.45–0.5 N·m with the 0.6 × 3.5 mm
  blade, and tug the wire (harness.md, J9 and J10).
- **J10 goes in before the BMS bracket**: under the bracket's plate its screws cannot be reached.
  To change J10's leads later, take out the bracket's two screws.
- **Check J10's leads** with the meter (harness check P2b) before the pack goes in: B− and P−
  must not swap.
- **Keep the heavy wires short**, and tie them down so the terminals don't carry their weight.
- **Without the main switch,** join J9's two terminals with a short 14 AWG link. Unplugging the
  XT60 is then the off switch.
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
   - pin 1 of each of J4–J8 to J10 pin 2 (P-) and to C1's + lead: open;
   - pin 3 of each of J4–J8 to J10 pin 2: 0 Ω;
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
