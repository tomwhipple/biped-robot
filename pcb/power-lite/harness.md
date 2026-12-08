# Power lite: cables and connectors

How the board connects to the rest of the robot, connector by connector. The board is
[README.md](README.md); how to crimp and wire the leads is [assembly.md](assembly.md); the robot's
other wiring is in [docs/wiring.md](../../docs/wiring.md) and the General Driver's headers are in
[docs/sensor-expansion.md](../../docs/sensor-expansion.md).

Every lead reaches the board through a connector: a crimped housing on a header, or a screw
terminal. Leads are soldered only at their far ends, where the part has nothing else: the
E-stop's lugs, the main switch's and the BMS's pads. The four checks **P1–P4** need the real
parts and are done before the first connection.

## Summary

| board | to | board part | mating part | current |
|---|---|---|---|---|
| J1 | the pack's discharge lead | Amass XT60PW-M (right-angle, male, 45 A) | the pack's XT60 female | up to 15 A (F1) |
| J2 | the pack's balance lead | JST S4B-XH-A (side entry, from the left edge) | the pack's XHP-4 | µA |
| J9 | the main switch | Phoenix PT 2,5/ 2-5,0-H screw terminal | two 14 AWG wires, bare stranded ends | up to 15 A |
| J10 | the BMS's B− and P− | Phoenix PT 2,5/ 2-5,0-H screw terminal | two 14 AWG wires, bare stranded ends | up to 15 A |
| J13 | the BMS's cell taps | JST B3B-XH-A | XHP-3, three 24 AWG wires | µA–mA |
| J3 | General Driver H1 (logic power), through F2 | JST B2B-XH-A | XHP-2 to XHP-2 lead, 22 AWG | about 1.1 A with a Pi 4B, 1.3 A with a Pi 5 |
| J4–J7 | first servo of each branch | Molex 22-03-5035 (5267 header) | stock servo lead (5264-03 both ends) | branch peak 3.7–4.3 A |
| J8 | General Driver H5 (servo data) | Molex 22-03-5035 | stock servo lead | mA |
| J11 | E-stop | JST B2B-PH-K-S | PHR-2 lead to the switch | 0.13 A |
| J12 | General Driver P3, H3, H2 (control) | JST B8B-PH-K-S | PHR-8 to the housings the headers take | mA |

## J1: the pack

- **Board:** Amass XT60PW-M, board-mount right-angle **male**
  ([spec sheet](../../docs/datasheets/power-lite/amass-xt60pw.pdf): 45 A rated, 60 A
  momentary). Its female twin, XT60PW-F, is the battery side. The mating face is 0.25 mm past the
  board's left edge.
- **Pins:** pin 2, the contact on the housing's straight side, is **B+**; pin 1, on the angled
  (chamfered) side, is **B−**. The silkscreen carries + and − beside the pads.
- **Pack:** OVONIC 4200 mAh 3S 130C (O-130C-4200-3S1P-XT60-2P): 12 AWG leads, an XT60 and a
  JST-XHR-4P balance plug. The listing does not state the XT60's gender or polarity. **P1:** check
  that the pack's XT60 is female with + on the housing's straight side, before first connection:
  a reversed J1 reverses the whole board.
- **Lead:** the pack's own discharge lead plugs in directly, with no extension.

## J2: the balance lead

- **Board:** JST S4B-XH-A, the side-entry XH header
  ([datasheet](../../docs/datasheets/power-lite/jst-xh.pdf): 3 A, 250 V, p.1; the S4B's
  outline p.5, its board layout p.2). Its mating face is 0.25 mm inside the board's left edge,
  below J1, so the plug goes in from the left like the XT60's and the lead leaves into the room
  beside that edge.
- **Pins:** 1 B− (0 V), 2 cell 1+, 3 cell 2+, 4 B+, pin 1 the upper one (toward J1), the
  pack's plug order. The pack's 4-pin XH plug mates directly.
- **P2:** meter the pack's balance plug before first connection. Taking the contact that mates
  pin 1 as 0 V, the others must read about 3.7, 7.4 and 11.1 V in order.

## J9 and J10: the main switch and the BMS's heavy leads

- **Board:** two Phoenix Contact PT 2,5/ 2-5,0-H, 1935776
  ([datasheet](../../docs/datasheets/power-lite/phoenix-pt-2.5-2-5.0-h.pdf)): 2 positions at
  5.0 mm, screw clamps (M3), 10 × 9 mm and 13.5 mm tall (p.1–2).
  - Rated 32 A, 250 V (IEC, III/3) and **20 A**, 300 V (UL/cUL, use group B) per position
    (p.1–2). Its derating curve carries 24 A at 2.5 mm² up to about 55 °C (p.4). The load is 15 A
    at most (F1 and the 3 A logic feed together), and a get-up's 12 A lasts about 2 s.
  - Takes stranded wire of 0.5–4 mm², AWG 20–10 (UL: AWG 20–12; p.2–3): **14 AWG (2.1 mm²) is
    in the middle of its range.** Two wires in one clamp only up to 1.5 mm² each (p.3), so the
    BMS's activation button (#371) is not wired into J10: its wires go to the BMS's pads.
- **J9, the main switch:** pin 1 VIN (the switched side, "SW VIN"), pin 2 pack B+ ("SW B+").
  The switch has no polarity, so either of its wires goes in either terminal. The openings face
  right, along the top edge toward K1.
- **J10, the BMS:** pin 1 B− (to the BMS's B− pad, "B-"), pin 2 P− (from its P− pad, "P-": the
  system ground). **These two must not swap**: P− on pin 1 puts the BMS's switch out of the
  circuit and B− straight onto the system ground. The openings face the bottom edge.
- **Wire:** 14 AWG silicone, about 3.4 mm across the insulation: red for J9, black for J10.
- **The ends need no crimp tool.** Strip 6.5 mm (p.2), twist the strands tight and do not tin
  them: solder in a screw clamp creeps and the clamp loosens. Push the end in until the
  insulation meets the housing, and tighten the M3 screw to 0.45–0.5 N·m with a 0.6 × 3.5 mm
  flat blade (Phoenix SZS 0.6×3.5, p.4, or any blade of that size). Tug each wire; check the
  screws again after the first run.
- **A ferrule is optional.** Phoenix's for 2.5 mm² (AI 2,5-8 BU, 3200522, Digi-Key 277-2193-ND;
  [sheet](../../docs/datasheets/power-lite/phoenix-ai-2.5-8-bu.pdf) p.1) has an 8 mm sleeve,
  longer than the 6.5 mm the clamp takes, so it would stand 1.5 mm out of the housing, and it
  needs its own crimper (a square ferrule crimper such as Phoenix's CRIMPFOX 6). Bare twisted
  strands are within the terminal's datasheet.

## J13: the BMS's cell taps

- **Board:** JST B3B-XH-A, the top-entry XH header (jst-xh.pdf: 3 A at AWG 22, p.1; the
  header p.5), beside J2.
- **Pins,** lowest voltage first: 1 cell 1+ (3.7 V), 2 cell 2+ (7.4 V), 3 B+ (11.1 V). On the
  ShillehTek they go to B3, B2 and B1+; on the PCB-LI3S10A to B2, B3 and B4 (#371). The BMS takes
  its B− from J10's pin 1.
- **Lead:** an XHP-3 housing (Digi-Key 455-2219-ND) with SXH-001T-P0.6 contacts (AWG 28–22,
  insulation 0.9–1.9 mm, p.3), three 24 AWG wires soldered to the BMS's tap pads.
- **Crimp tool:** an open-barrel ratchet crimper for JST XH, the one the J3 lead uses. JST's own
  hand tools for SXH-001T-P0.6 are the YC-110R and YRS-110
  ([JST's tool list](../../docs/datasheets/power-lite/jst-hand-crimp-tools.pdf) p.6). The taps
  carry only the BMS's sense and balance current.

## J3: logic power to the General Driver

- **Board:** JST B2B-XH-A. Pin 1 is LOGIC (+, the switched pack voltage through F2); pin 2 is GND.
- **F2** is a 3 A MINI blade fuse in a Keystone 3568 holder
  ([datasheet](../../docs/datasheets/power-lite/keystone-3568.pdf)), pulled and replaced by
  hand. Keep spares. A short on this cable can blow it.
- **Cable:** XHP-2 to XHP-2, pin 1 to pin 1, 22 AWG, as short as the torso allows. The General
  Driver's H1 takes conductors of 22–30 AWG at 3 A per contact.
- **P3:** H1 is silkscreened "− +". Confirm with a meter that H1 pin 1 is +, through to the
  AO4407.

## J4–J8: servo branches and the data line

**Board:** Molex 22-03-5035 (5267 Mini-SPOX header). **Pins:** 1 data, 2 SERVO+, 3 GND: the
General Driver's H5 order ("D V G"). **Leads:** stock servo leads, with a 5264-03 housing at each
end.

**Orientation: data is at the bevelled corner.** The header's housing has one bevelled corner,
on the long wall the pins sit close to.
- **On the General Driver's H5,** D is at the bevelled corner: in Waveshare's top photo (H5 is
  the left of the two white 3-pin headers above the power switch, silkscreen "D V G" over it), the
  bevel is at the housing's top left, under the D.
- **A stock lead joins its two housings' bevelled corners,** so the wire at H5's D lands at the
  bevelled corner of whichever header the other end plugs into.
- **So on J4–J8 the bevelled corner is at pin 1** (data, the square pad), and pin 3 (GND) is at
  the square corner at the far end. Seen from the top, with "BIPED POWER LITE rev B" upright,
  each header's bevel is at its lower end, on the side toward the middle of the board; the
  silkscreen outline shows it. `tools/netcheck.py --keys` checks the board against the one fact
  it takes from H5, `H5_FROM_BEVEL` in `tools/parts.py`.

![J4–J8 from the top: data at the bevelled corner](../../docs/design-v6/figs/powerlite_servo_header_keys.png)

| header | branch | first servo, then the chain | walking peak / RMS (upper model) | get-up peak (range over the two sides) |
|---|---|---|---|---|
| J4 | right leg | 10 → 52, 6, 7, 8, 11 | 3.7 A / 1.6 A | 3.0–4.3 A |
| J5 | right upper | 13 → 14, 15 | 0.3–0.4 A / 0.1 A | 2.9–3.0 A |
| J6 | left leg | 9 → 51, 2, 3, 4, 12 | 3.7 A / 1.6 A | 3.0–4.3 A |
| J7 | left upper | 16 → 17 | 0.3–0.4 A / 0.1 A | 2.9–3.0 A |
| J8 | data in from General Driver H5 | pin 2 unconnected on the board | | |

- **Contact rating:** a 5264 contact is rated about 2.5–3 A, which is not yet read from Molex's
  datasheet. The leg branches' RMS current is under that; their peaks exceed it for moments.
  Measure the first lead's temperature on the bench.
- **P4:** a stock lead from H5 must put H5's D wire on pin 1 of each of J4–J8, and its G wire on
  pin 3. It is a meter check, done before any servo is connected: [bringup.md, 4.1](bringup.md#41-p4-the-servo-headers-before-any-servo).
  **It failed on the first board** (2026-11-21, #342): its headers sat with the bevel at pin 3,
  so H5's data wire landed on GND and the whole bus read as shorted to ground. That board is
  reworked by turning J4–J8 ([assembly.md](assembly.md#rework-j4j8-seated-with-the-bevel-at-pin-3)).

## J11: the E-stop

JST B2B-PH-K-S ([datasheet](../../docs/datasheets/power-lite/jst-ph.pdf)): pin 1 LOGIC, pin 2 to
K1's coil. Any latching switch that carries the coil's 0.13 A and is closed in "run" works; the
E-stop is a miniature toggle wired across terminals 2 and 3 ([assembly.md](assembly.md)). Open
means the servo rail is off.

## J12: control to the ESP32

JST B8B-PH-K-S, pins 2, 3, 5 and 6 only, fanned out to three headers:

| J12 pin | net | to | ESP32 |
|---|---|---|---|
| 2 | `SERVO_EN` | General Driver P3 pin 4 | IO16 |
| 3 | GND | P3 pin 3 | GND |
| 5 | `RAIL_V` | H3 pin 4 | GPIO34 (ADC1) |
| 6 | `ESTOP_N` | H2 pin 1 | IO4 |

![Where J12's four wires land on the General Driver](../../docs/design-v6/figs/powerlite_j12_general_driver.png)

*Waveshare's top photo of the General Driver
([General_Driver_for_Robots-top.jpg](../../docs/datasheets/general-driver/General_Driver_for_Robots-top.jpg)),
oriented with the ESP32 module at the top and the USB-C ports at the bottom. Drawn by
`tools/gd_fig.py`.*

- **Where the headers are:** P3 and H2 share one 1×10 pin-header column, just left of the
  LiDAR and IIC connectors. Its silkscreen reads, top to bottom, RX, LiDAR, IO27, **IO16**,
  **GND**, 3V3, IO5 (P3, pins 7 to 1), then **IO4**, 5V, GND (H2, pins 1 to 3). H3 is the left
  one of the two tall white 6-pin connectors on the left edge. Its silkscreen reads MA2, GND,
  AC2, **AC1**, 3V3, MA1 (pins 1 to 6). The right one is H4: its BC2 pin is IO16 too, so H4 stays
  empty.
- **`ESTOP_N` levels:** an open collector (Q2) read by IO4 with its internal pull-up on. Low means
  the E-stop is released; high means it is pressed, the board is unpowered, F2 has blown or the
  lead is unplugged.
- **Unwired header pins:** H3 pins 1 and 6 are motor A outputs, and H2 pin 2 is 5 V. None of them
  is wired.
- **Connector families:** in Waveshare's product photos, P3 and H2 are a fitted 1×10 male pin
  header at 2.54 mm, so 2.54 mm Dupont housings (the elechawk kit's) plug onto them. H3 is a JST
  PH 2.0 mm 6-pin header (Waveshare's wiki: "Motor interface PH2.0 6P"), so its wire takes a PHR-6
  with one contact in position 4. The J12 end is a PHR-8. Both PH ends take SPH-002T-P0.5S
  contacts (24–30 AWG).

## A bench supply instead of the pack

A supply on J9 pin 1 (SW VIN, +) and J10 pin 2 (P−, −) in place of the BMS and pack runs the
board (README, bring-up step 2): 14 AWG leads in the screw terminals, nothing else in J9 and J10. For the robot's servos it must give 15 A or more: a get-up draws 12 A for 2 s.

- **T1, before the first motion on a supply:** most supplies cannot sink current, so the energy
  the servos push back into SERVO+ when they brake or are back-driven charges C1, the servos' own
  capacitors and the supply's output capacitors instead. The ST3215 stops driving above 14 V. Scope
  SERVO+ while back-driving a joint by hand with torque on, and during a sit-down. If it passes
  about 13.5 V, run on the pack, or add a supply that can sink (or a load across its output).

## Checks before the first connection

| | check | how | why |
|---|---|---|---|
| P1 | the pack's XT60 is female, with + on the housing's straight side | look and meter the pack lead | a reversed J1 reverses the whole board |
| P2 | balance-plug order | meter the plug: 0, 3.7, 7.4, 11.1 V from the pin-1 side | J2 pin 1 must be B− |
| P2b | J10's two leads | meter, BMS wired, no pack: J10's pin 1 lead to the BMS's B− pad, pin 2's to its P− pad, each 0 Ω | swapped, the BMS's switch is out of the circuit |
| P3 | General Driver H1 pin 1 is + | meter to the AO4407 | J3 is wired pin 1 to pin 1 |
| P4 | a stock lead from H5 puts D on pin 1 (the bevelled corner) of J4–J8 | meter, before any servo ([bringup.md 4.1](bringup.md#41-p4-the-servo-headers-before-any-servo)) | J4–J8 copy H5; failed on the first board, 2026-11-21 (#342) |
