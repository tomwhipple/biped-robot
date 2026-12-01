# Bill of materials

Everything needed to build the robot described in [DESIGN.md](../DESIGN.md): 17
servos, the controller board, a Raspberry Pi 4B and its head camera, a 3S pack
and its protection, fasteners, filament and tools. The printed parts are in
[cad/PRINT_LIST.md](../cad/PRINT_LIST.md); how it goes together is
[assembly.md](assembly.md); power and wiring detail is [wiring.md](wiring.md).

**Status.** Nothing for the robot has been bought. The servo purchase waits on
the bench test in issue #73, then #74. The non-servo order is #78.

**Buying rules**

- **Buy to the spec filter in each row, not to a listing.** Listings churn: a
  pack the prototype was designed around disappeared mid-project. Anything that
  meets the filter fits. A cached listing title is not a live listing, so check
  stock and price in a browser.
- **Electronics need real manufacturer documentation**: a datasheet with specs
  and a connector or outline drawing. Reseller renders and self-authored
  "manuals" do not count. When one is bought, mirror its datasheet into
  `docs/datasheets/`. The rule is for electronics only: mechanical and passive
  parts (bearings, mirrors, fasteners) can be generic. Measure any dimension
  the CAD depends on when the part arrives, and put the measured value in the
  design.
- Prices are indicative and dated, and none has been re-checked.

In the **have** column, *on hand* means the repo's records say it is in the
lab. A blank means buy it.

## 1. Servos

| item | qty | spec | have |
|---|---|---|---|
| **Feetech STS3215, 12 V class: ST-3215-C018** | 15 + spares | 12 V, 30 kg·cm; case 45.22 × 24.72 × 35 mm; 55 ± 1 g; 25T spline; half-duplex TTL bus; 5264 3-pin connector with a 150 mm lead | **12 on hand** (10 of them are in the prototype today) |
| **Feetech STS3250 (ST-3250-C001 / C002)** | 2 | the two hip rolls; same case, horn and connector; 12 V, 50 kg·cm, 74.5 ± 1 g | **2 ordered** 2026-10-02 (#74) |

- **Why 15 + 2:** 12 in the legs, the neck, and 4 in the arms, with the two hip
  rolls on STS3250s ([DESIGN.md §4](../DESIGN.md)). How many STS3215s to buy,
  with spares, is #74.
- **Datasheet, drawing and STEP model:** `docs/datasheets/st3215/` and
  `cad/vendor/ST3215.step`.
- **Never buy the 7.4 V class** (STS3215 C001, rated 4–7.4 V). It cannot run
  on 3S. Both classes share one case, so the model number on the label is what
  tells them apart.
- **Sources:**
  - Waveshare direct, <https://www.waveshare.com/st3215-servo.htm>. Choose the
    12 V / 30 kg·cm version. It was $21.99 on 2026-07-11.
  - Amazon RCmall 6-pack, B0FLPQQ4FR. This listing was checked and is the
    12 V class.
- **Gain setup** ([DESIGN.md §4](../DESIGN.md)): on the four ankle-roll and
  knee STS3215s, raise the position-loop P (register 21, default 32) and set D
  (register 22) to the values #73 establishes (the sim assumes P 96 / D 0,
  ≈ 2.8×). Record the values per ID in [servo-map.md](servo-map.md).

**Incoming check.** Run it on every servo before it shares the bus with another:

1. **Weigh it and read the label.** An STS3215 weighs 55 ± 1 g and its label
   reads ST-3215-C018.
2. **Read Model_Number, alone on the bus.** Servos ship as ID 1, and two
   servos with the same ID do not enumerate.
   - The register is address 3, 2 bytes, little-endian.
     `firmware/components/scsbus/include/scsbus/registers.h` names the two bytes
     `kRegServoMajor` / `kRegServoMinor`.
   - **Expected values:** STS3215 = 777, STS3250 = 2825. These come from
     Feetech's model numbering as found during sourcing.
   - **Confirm the read on an on-hand STS3215 first.**
   - A read is not a motion command. Opening the serial port does reboot the
     board, though, so drain it before sending anything
     ([AGENTS.md](../AGENTS.md), bench safety).

*Why:* a relabelled or clone servo silently invalidates the stiffness
measurement the whole servo plan rests on.

**If #73 fails.** The fallbacks come in DESIGN.md §4's order, after trying the
I term. Both are the same case, horn and protocol, so no CAD change:

| item | qty | spec | role |
|---|---|---|---|
| Feetech STS3235 (ST-3235-C001) | 1 | 12 V, 30 kg·cm, 70.5 g, aluminium case, steel gears 1:345, backlash ≤ 0.5°, 2.7 A stall (Feetech spec A/0, 2021-11-19) | shows whether the gear train, not the loop gain, is what is soft |
| Feetech STS3250 (ST-3250-C001 / C002), beyond the two hip rolls | up to 4 more (ankle rolls, knees) | 12 V, 50 kg·cm, 74.5 ± 1 g, aluminium case, 4.2 A stall, measured loaded backlash 0.33° (third-party bench) | only if the bench comparison (#73) calls for them |

**STS3250 sources** (checked 2026-09-26):

- **Feetech direct on Alibaba.** The storefront is feetechrc.en.alibaba.com
  (supplier Shenzhen Feite Model Co., Ltd., Feetech's own company); the listing
  is 1601808172007.
  - $47.77 each for 2–9, $45 for 10–99, minimum order 2.
  - US shipping and import charges are included. Delivery is slow (quoted
    October to December).
  - The C001 / C002 / URT variants share one price ladder.
- **WowRobo** (Dongguan; sells LeRobot kits): $43 for the C002. The stock count
  is hidden, and US duties are not published on the servo page.
- **Avoid:**
  - AliExpress. The Feetech Official Store there is genuine, but the servo SKU
    costs $80.86 plus about 40 % import charges at checkout, and the listings
    headline the URT-1 board instead.
  - US resellers at $65–97: BABSCO $64.99 (out of stock), Amazon $67–75,
    AIFITLAB $88–97.
  - Any listing that gives the mass as about 50 g.
- **Incoming check:** 74.5 ± 1 g, an aluminium case, a label reading
  STS3250-C00x, and Model_Number 2825. Feetech's STS3250 datasheet is not yet
  in `docs/datasheets/`.

Feetech's TTL catalogue lists exactly three 12 V servos in this case (checked
2026-09-26): ST-3215-C018, ST-3235-C001 and ST-3250-C001. Ruled out:

- the RS485 SM series, because the General Driver's bus is TTL;
- 7.4 V parts, because a 3S pack is over their rating;
- anything without a manufacturer datasheet.

## 2. Controller, computer, camera

| item | qty | spec | have |
|---|---|---|---|
| **Waveshare General Driver for Robots** | 1 | ESP32 with onboard QMI8658C IMU, AK09918C magnetometer and INA219 (0x42); two servo ports H5/H6 (pin 1 DATA, 2 DC_IN, 3 GND), of which the robot uses H5 for the data line only ([wiring.md](wiring.md#servo-bus)); power inlet XH2.54 2-pin; outline 65.01 × 56.01 mm, holes 58 × 49 mm | **on hand** (in the prototype today) |
| Raspberry Pi 4B | 1 | 2–4 GB; 85 × 56 mm, M2.5 holes on 58 × 49 mm | not recorded |
| Pi heatsink | 1 | low profile, no fan: it must stay within the 16 mm the USB/Ethernet stack already occupies above the board | |
| microSD card | 1 | 32 GB | |
| Raspberry Pi Camera Module 3 **Wide** | 1 | Sony IMX708, 102° horizontal / 120° diagonal field of view; 25 × 24 × 12.4 mm; M2 holes on 21 × 12.5 mm; 15-pin 1 mm FPC | |
| camera cable | 1 (+1 spare) | Raspberry Pi 15-pin 1 mm FPC camera cable, **≥ 300 mm** | |

- **General Driver.** Its documents are in `docs/datasheets/general-driver/`.
  - The outline comes from the dimension drawing; the wiki's "65 × 65 mm" is
    wrong.
  - The input rating is 7–13 V on the wiki but "DC 9–12.6V" on the rev 1.2
    silkscreen. A 3S pack is inside both.
- **Pi 4B.** It stands in the torso's front bay with the General Driver on it as a HAT, on a 2 × 20 riser (the riser part is open: `HAT_GAP`).
- **Camera cable.** The camera ships with a 200 mm cable, too short. The route
  runs from the Pi's CSI edge under the deck up to the head, plus a slack loop
  for ±90° of neck yaw. 300 mm is the design estimate; the routed length has
  not been measured.

The Pi ↔ ESP32 link is not chosen yet (#87).

**On hand, not in the build:** a Teyleten GY-BNO085 IMU breakout. It is the
upgrade path if the onboard IMU proves insufficient, and would plug into the
board's I²C header P1.

## 3. Power

The power path runs pack → **power lite** ([pcb/power-lite](../pcb/power-lite/README.md),
#207) → the servos, and through power lite's J3 → the General Driver's inlet H1.
Power lite carries the protection board's pads, the main switch's pads, the two fuses (F1, F2),
the relay K1 with the E-stop, the bulk capacitor C1 and the four servo branches
J4–J7. The General Driver's own 5 V buck feeds the Pi.

*History:* before power lite, this section planned the path as pack → protection
board → inline fuse → inline switch → board inlet, with a bulk capacitor at the
board. The parts of that plan that are still bought are marked below.

**Current** (the sim budget is in
[wiring.md, "Current: measured budget"](wiring.md#current-measured-budget-issue-77), #77):

- The General Driver's XH inlet contact is rated **3 A**. On the robot the inlet
  carries only the logic and the Pi, through power lite's F2 (3 A).
- Waveshare's FAQ limits the board's servo power path to **5 A continuous**
  (about 5 STS3215s, not stalled at once). The robot does not use that path:
  the servos are on power lite's F1 (15 A) and K1.
- The robot puts 17 servos on power lite. The prototype measured 6.8 A peaks on
  10.
- The sim budget, per power-lite branch, on the robot's servo set:
  - **The dwell walk:** a 3.8 A bus peak and 2.3 A on a leg's lead (upper
    model).
  - **The get-ups:** a 10–14 A bus peak (5.5–8.2 A in the lower model).
  - **The prone get-up's leg leads:** 7.3–8.5 A peaks.
  - It is a sim figure; the bench number with a watt meter on the pack lead is
    still owed.
- *History:* the fix under consideration for the board's inlet was to solder
  the power lead to the inlet pads instead of using the XH plug. It is not
  needed for the servo current now, which does not use the inlet.
- The fuses and the bulk capacitor are on power lite and are required before the
  first powered floor run.

| item | qty | spec / filter | have |
|---|---|---|---|
| **3S LiPo pack** | 1–2 | OVONIC 3S 4200 mAh 130C, XT60 (#107): 205 g weighed, listed 96 × 44.5 × 25.5 mm; **11.1 V, not 11.4 V HV** | ordered 2026-10-07 |
| **3S protection board** | 1 | BatterySpace PCB-LI3S10A (#3511): cuts off at about 2.5 V a cell, needs activating ([bench record](design-v6/2026-12-01-power-lite-pcm-bench.md)). 60 × 34 × 2.5 mm (silkscreen, not calipered), on its bracket in the power bay (#371) | ordered 2026-11-29 |
| activation button | 1 | RadioShack 275-1549 SPDT momentary panel-mount push-button, threaded bushing (M6 × 0.75 by the look), cap, nut and washers; reaches about 21 mm behind its panel; COM and NO across the protection board's B− and P− with a **470 Ω** inline: in the switch pod's −y guard pocket ([assembly.md §9c](assembly.md)). Its sizes are estimated from a photo: measure them | on hand |
| inline 2-pin disconnect, small | 1 pair | in the activation button's 24 AWG pair, so the cap comes off; JST-PH size assumed (16 × 6 × 4.5 mm mated) | |
| 3S balance extension lead | 1 | JST-XH 4-pin, female (into power lite's J2) to male (pins, takes the pack's balance plug), about 100 mm; parks its male end in `balance_park_v8` ([assembly.md §9c](assembly.md)). Its male end's body is taken as JST's B4B-XH-A (12.4 × 5.75 × 7.0 mm): measure it | |
| main switch | 1 | heavy-duty SPST toggle, "20A 125VAC", two screw terminals, 11.8 mm bushing with 9.25 mm of thread and a keyway (its width and depth to measure), no washer, body 30 × 15.5 × 19 mm behind the panel, 27 mm with its terminals (Tom's, measured 2026-11-04): on W6/W7, in `switch_pod_v8` on the cap ([assembly.md §9c](assembly.md)) | on hand |
| E-stop | 1 | E-Switch 100SP1T1B1M1QEH: miniature toggle, SPDT ON-NONE-ON, standard lever, 1/4-40 threaded bushing, solder lugs, silver contacts, epoxy seal, with its hardware ([100 series datasheet](datasheets/switches/e-switch-100-series.pdf)); body 12.70 × 6.86 × 8.89 mm, 12.9 mm behind the panel with its lugs. On J11 (a PHR-2 lead, 24–26 AWG) across terminals 2 and 3, beside the main switch in `switch_pod_v8` ([assembly.md §9c](assembly.md)) | |
| inline 2-pin disconnect | 1 pair | in the main switch's 14 AWG pair, so the cap comes off; XT30 size assumed (26 × 11 × 6 mm mated): check its current rating against the maker's datasheet | |
| 14 AWG ring lugs | 2 | for the main switch's terminal screws | |
| fuse holders F1, F2 | 2 | Keystone 3568 MINI, on power lite | on hand (README) |
| MINI blade fuses | 1 each | **15 A** (F1, the servo rail) and **3 A** (F2, the logic); spares | |
| bulk capacitor C1 | 1 | 1000 µF, 25 V electrolytic (EEU-FR1E102), on power lite | |
| balance-lead low-voltage alarm | 1–2 | 1S–8S, plugs onto the JST-XH balance lead, per-cell display, settable alarm point | |
| 3S balance charger | 1 | with a storage mode | check what is on hand |
| inline watt meter | 1 | ≥ 60 A, XT60/XT30, shows peak current | |
| LiPo charging bag | 1 | fits the pack | |

- **Pack**
  - The torso's battery layer is sized to the pack (`BATT` and `BATT_MASS` in
    `cad/v6/dimensions_v6.py`). Its mass is weighed (205 g); its size is still
    the listing's 96 × 44.5 × 25.5 mm: measure it and put the values there.
  - It lies on two 1.5 mm adhesive foam pads and is held down by the neck
    floor; it has no belt ([DESIGN.md §5.3](../DESIGN.md)).
  - An HV pack charges to 13.05 V, above the 12.6 V the servo listing and the
    board's silkscreen allow.
- **Protection board**
  - The BatterySpace PCB-LI3S10A (Tom, 2026-11-29:
    [the replacement options](design-v6/2026-11-19-bms-replacement-options.md)),
    characterised on the bench before it goes in the robot
    ([2026-12-01](design-v6/2026-12-01-power-lite-pcm-bench.md)).
  - The torso holds one 60 × 34 × 2.5 mm board, standing, on its bracket over
    power lite ([DESIGN.md §5.3](../DESIGN.md), [assembly.md §9c](assembly.md));
    one more than 45 mm across or wider than 34 mm standing has no place
    without a new bracket.
  - The UART "smart" boards that give per-cell telemetry are the JBD SP04S010
    (80 × 60 × 12 mm) and the Daly R05J (100 × 65 × 13 mm).
- **The Pi's 5 V** comes from the General Driver's own buck, through the
  40-pin header the board plugs onto as a HAT ([wiring.md](wiring.md#pi-supply)):
  there is no separate buck.
- **Fuses:** F1 is 15 A on the servo rail and F2 is 3 A on the logic. F1 is for
  a dead short, not the operating current. *History:* the earlier plan was one
  inline 15 A fuse, dropped to 10 A once the peak current had been measured; the
  inline holder and the 10 A fuse are no longer on the list. **Never use a
  polyfuse/PPTC**: it takes seconds to trip, and its series resistance sags the
  rail.
- **Bulk capacitor:** C1 is on power lite, observing polarity (the long lead
  into the + pad). It must be rated 25 V because a full 3S pack is 12.6 V.
  *History:* the earlier plan was a capacitor soldered across the servo bus at
  the board.
- **Power switch:** the main switch (above) is on power lite's W6/W7, and the
  E-stop drops the servo rail through K1. The General Driver's own slide switch
  SW1 stays in its logic path, and the schematic does not state its rating.
  *History:* the earlier plan was an inline switch rated for the fuse current.
- **Low-voltage alarm:** it is the only protection that is independent of the
  firmware, and it is per cell. One weak cell hides inside a normal-looking
  pack voltage.
- **Charger:** storage-charge to 3.8 V/cell if a pack will sit for more than a
  few days.
- **Watt meter:** it measures the peak current #77 needs, and that number sets
  the fuse.

**Not needed:**

- a UPS HAT. The Waveshare UPS Module 3S's pack output is 2 A, an order of
  magnitude under the servo bus.
- an anti-spark connector. At 3S the connection arc is negligible.
- PCA9685-type servo boards. They drive PWM servos and cannot talk to ST/SC bus
  servos.

## 4. Leads and connectors

| item | qty | spec | notes |
|---|---|---|---|
| pack pigtail | 1 | XT60 or XT30 to match the pack; ≥ 20 AWG silicone lead | the pack's own lead plugs straight into power lite's J1, no extension ([assembly.md §12a](assembly.md#12a-which-lead-goes-where)); a pigtail is needed only if the pack comes without one |
| board power pigtail | 1 + 1 spare | JST XH 2.54 mm 2-pin female (housing XHP-2, SXH contacts), pre-crimped, 22 AWG, ≥ 100 mm | power lite's J3 to the General Driver inlet H1 (connector diagram no. 10, silkscreen "− +"); XHP-2 to XHP-2, pin 1 to pin 1 ([assembly.md §12a](assembly.md#12a-which-lead-goes-where)) |
| servo extension leads | ~4 | 3-pin 5264 bus-servo cable, 200–300 mm | each servo ships with a 150 mm lead |
| silicone wire, heat-shrink | — | 20 AWG for the power path | |
| USB-C data cable | 1 | for flashing the General Driver | likely on hand |

- **Board power pigtail.** XH crimps take 22 AWG at most, so splice the pigtail
  to the 20 AWG lead and heat-shrink the joint. Pigtail wire colours are not
  standard: check polarity against the silkscreen. This is not a balance-lead
  connector.
- **Servo extension leads.** Per-hop lengths from the v6 CAD are in
  [wiring.md](wiring.md) (`cad/v6/lead_lengths.py`, #77): every hop rides a
  stock 150 mm lead except **shoulder → elbow, both arms**: 312 mm along its
  route through the girdle's aft slot, plus the shoulder fold's loop: buy two
  ~380 mm leads for it.

## 5. Hip-yaw bearing

A thin-section bearing between each yaw carrier and the bearing housing
screwed under the pelvis ([DESIGN.md §5.2](../DESIGN.md); background:
[study-yaw-bearing.md](design-v6/study-yaw-bearing.md), option A):

| bearing | qty | spec | have |
|---|---|---|---|
| **6810-2RS**, 50 × 65 × 7 mm, rubber-sealed deep-groove | 2 | inner race on the carrier hub (+0.08 mm), outer race in the bearing housing's recess (−0.04 mm) | **2 in hand** (arrived 2026-10-13; ordered 2026-10-06): generic, no brand, USA Bearings & Belts, $16.04 each ([listing](https://usbearingsandbelts.com/products/6810-2rs)) |

- **Measured on arrival** (2026-10-13/14, calipers): OD 65.0, bore 50.0
  (re-measured 2026-10-14; the first reading was 49.9),
  width 7.0 mm (nominal 65 / 50 / 7); the outer ring's inside diameter at the
  seal, D2 62.0, under the 62.6 that keeps the housing's shoulder on the
  outer ring face and off the seal; the inner ring's outside diameter at the
  seal, d1 54.6; 50 g each. The exposed steel face widths, harder to measure, were 1.45
  on the outer ring (65.0 − 2 × 1.45 = 62.1, agrees with D2) and 1.5 on the
  inner ring (50.0 + 2 × 1.5 = 53.0, does not agree with d1; the direct d1 is
  used). All are in `cad/v6/dimensions_v6.py` (`YAW_BRG_*`).
- **Still to check:** the radial and tilting play by hand (the bearing is
  there to remove yaw play). For what is not measured the CAD carries SKF's
  published 61810-2RS1 values: Da max 63, r1,2 min 0.3, C 6.76 / C0 6.8 kN
  ([SKF sheet](https://docs.rs-online.com/f06f/A700000007138802.pdf)).

- **Retaining compound**, on both seats: Loctite 641 (medium strength, fills a
  0.15–0.25 mm gap, can be taken apart), or 648 if it never needs to come
  apart. The CAD's 0.04 / 0.08 mm interference fits are inside the printer's
  error band, and PETG creeps.
- **6710-2RS (50 × 62 × 6 mm)** can replace the 6810 if its rating is
  confirmed. Only `YAW_BRG_W` and `YAW_BRG_OD` in `cad/v6/dimensions_v6.py`
  would change.

## 6. Fasteners

The counts come from each part module's `SCREWS()` (the robot's build, with
arms), times the number of each part.

**The build uses no washers, and heat-set inserts only for power lite.** All
servo-case and printed-pilot screws are M2.5 flat-head self-tappers. The servo
case holes take M2.5, not M3. Power lite mounts on M2.5 machine screws and
standoffs into four M2.5 heat-set inserts (Tom, 2026-11-18), its holes used as
made.

| fastener | qty | where | have |
|---|---|---|---|
| **M2.5 × 8 flat-head (90° countersunk) self-tapping**, stainless | **131** | leg links 24, ankle links 12, feet 12 (tabs 8, near-row bosses 4), yaw-carrier walls 16, bearing housing to the pelvis 5, front cover 4 and power cap 3 to the torso, switch pod to the cap 4, battery door 1, neck floor to the neck tube 4, neck-servo stators 4, head face 4, girdle to deck 10, shoulder cheeks to the pods 8, shoulder servos 8, elbow grips 12 | **24 on hand** |
| M2.5 × 5 flat-head self-tapping | 8 | yaw-servo stators: 2.6 mm through the cell ceiling, 2.4 mm into the idler-face holes (3.0 deep in the vendor STEP; an × 8 would bottom out) | |
| M2.5 × 17 male-female standoff, 6 mm male | 4 | the Pi onto its four bosses; the General Driver screws onto them | |
| M2.5 × 6 pan, machine | 4 | the General Driver onto the Pi's standoffs | |
| 2 × 20 GPIO riser | 1 | the General Driver on the Pi, 17 mm board to board (`HAT_GAP`): part **open** | |
| M2.5 heat-set insert, M2.5 × 5.7 × Ø4.0 | 4 | power lite's four bosses in the torso (Ø3.6 pilots, 6.5 deep; assumed: check against the inserts bought) | |
| M2.5 × 15 male-female standoff, 6 mm male, 5 mm hex | 2 | power lite onto its +y bosses; the protection board's bracket screws onto them | |
| M2.5 × 6 button head, machine | 2 | power lite onto its −y bosses | |
| M2.5 × 6 flat head (90° countersunk), machine | 2 | the protection board's bracket onto its two standoffs, flush under the board | |
| double-sided foam tape, about 1 mm | 1 strip | a pad between the protection board and its bracket (its hooks hold it), the balance park onto the aft inner wall (#213) | |
| M2 × 4 self-tap | 4 | Camera Module 3 onto the head face | |
| **M3 button head, disc screws** | **116** = 56 × M3×5 + 52 × M3×6 + 8 × M3×8 | 4 per servo disc | **40 M3 × 6 on hand** |

- **Disc screw lengths.** The horn and idler discs are tapped through a thin
  flange: 2.5 mm on the horn and 2.1 mm on the idler, measured on the bench and
  confirmed on the vendor STEP.
  - A disc screw must engage 1.5 mm up to the flange depth, and no more. A
    longer screw bottoms out and jacks the joint apart instead of clamping it.
  - So the length follows the stack under the head, as tabulated per joint in
    [assembly.md §1](assembly.md#1-the-joint-the-servo-is-the-axle). The part
    modules' `SCREWS()` lists take it from the stack, and `check_assembly_v6`
    checks every one's engagement.
  - By length: **M3 × 5** at the leg-link horn pads 16, ankle-link tines 16,
    hip-yoke pitch horns 8, yaw carriers 8, elbow horns 8; **M3 × 6** at the
    leg-link idler pads 16, hip-yoke roll horns 8 and pitch idlers 8, shoulder
    horns 8, elbow idlers 8, head 4; **M3 × 8** at the hip-yoke roll idlers 8.
  - Buy a pack of each length.
- **The armless variant** (`ARMS=0`, not a print target) would need 88 M2.5 × 8
  flat-heads and 92 M3 disc screws (48 × M3×5, 36 × M3×6, 8 × M3×8).
- **Spares:** add about 20 % to every line, and buy the M2.5 × 8 flat-heads as a
  200-pack.

## 7. Materials

| item | qty | notes | have |
|---|---|---|---|
| PETG, 1.75 mm | 2 × 1 kg | the print set is ≈ 0.86 kg before supports and brims ([PRINT_LIST](../cad/PRINT_LIST.md)) | on hand (quantity not recorded) |
| silicone rubber sheet, **2 mm** thick: BENECREAT white silicone, 300 × 300 mm, 2 sheets ([bom-sourced](bom-sourced.md) item 16, [Amazon B08P7P69WQ](https://www.amazon.com/dp/B08P7P69WQ)) | 1 sheet cuts both soles | the soles, cut to the foot plate's outline (130 × 84 mm, R14 corners) and bonded to its flat underside; 2 mm is the design's sole (`TPU_SOLE_T`) | |
| adhesive for the soles | — | needed unless the sheet is self-adhesive (the listing shows no backing): a silicone-rubber adhesive. Plain CA and epoxy don't hold silicone; CA does over a polyolefin primer | |
| CA or epoxy | — | the pelvis glued into the torso: the web faces, the ledge and the skins ([assembly §7a](assembly.md)); the two upper-arm head inserts ([assembly §11d](assembly.md)) | |
| adhesive foam pads, **1.5 mm** thick | 2 (about 30 × 20 mm) | under the pack, one over each yaw cell on the pelvis's ceiling, clear of the yaw servos' post holes (`BATT_PAD_T`) | |
| foam pad | 1 | in the 4.0 mm between the pack and the neck floor, which holds the pack down through it | |
| thread-locker, medium strength (removable) | 1 | on the M3 disc screws (the design calls for thread-locked horn screws); keep it off the printed parts | |
| retaining compound | — | §5 | |
| zip ties, 2.5 mm | 1 pack | cable dressing | |
| glue stick, isopropyl alcohol | — | glue is the release layer for PETG on the PEI plate; degrease the plate with IPA | glue ships with the printer |
| desiccant / dry box | — | keep PETG and TPU dry | |

## 8. Tools

| tool | notes | have |
|---|---|---|
| FlashForge Adventurer 5M Pro | enclosed CoreXY, 220 × 220 × 220 mm, 280 °C hotend, PEI plate, no filament lock ([PRINT_LIST](../cad/PRINT_LIST.md), Slicing) | **on hand** |
| digital calipers | | **on hand** |
| drivers for M2.5 flat-heads, M3 button heads and M2 | a slim shaft: the CAD checks a 7 mm driver cylinder over every screw, and a few screws near walls need slimmer | |
| flush cutters, deburring blade | support removal | |
| soldering iron, wire strippers, heat-shrink | power splices, the bulk capacitor, the XH pigtail | |
| lever and weights for 0.5 / 1.0 / 1.5 N·m | the #73 stiffness bench | |

A heat-set insert tip for M2.5 (power lite's four inserts).
