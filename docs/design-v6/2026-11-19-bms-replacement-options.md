# Replacing the power lite's BMS: options (2026-11-19)

*A dated record. The ShillehTek CF-3SJH25A-C has no under-voltage cut-off
([bench record](2026-11-19-power-lite-bms-bench.md)), so the pack is unprotected if the robot
is left on. A research agent searched for documented replacements on 2026-11-19; "opened"
means it downloaded the maker's document and read the numbers.*

## Chosen 2026-11-29: BatterySpace PCB-LI3S10A (Tom, #371)

Tom chose and ordered the BatterySpace PCB-LI3S10A (#3511) for pack protection. Its bench
check is [the 2026-12-01 record](2026-12-01-power-lite-pcm-bench.md): it cuts off at 2.5 V a
cell, does not release on voltage, and must be activated at every power-up. Its product
page gives:

| item | value |
|---|---|
| under-voltage trip | 2.50 ±0.1 V a cell, after 10–300 ms |
| under-voltage release | 3.0 ±0.1 V a cell |
| over-current trip | 20 ±5 A (15–25 A), after 50–300 ms |
| short-circuit delay | 200–800 µs |
| continuous current | 10 A |
| on-resistance | ≤ 20 mΩ |
| overcharge | 4.25 V a cell |

What follows from the numbers:

- **The trip is below OVONIC's 3.0 V floor** (2.4–2.6 V a cell, the level OVONIC calls
  likely unrecoverable). The board is the backstop, not the protection at 3.0 V a cell: the
  firmware's pack guard on the INA219 (lands below 10.0 V) is.
- **The get-up's 12 A for about 2 s** is above the 10 A continuous rating but below the lowest
  over-current trip (15 A). Bench-check it (bringup.md 1.7); do not assume it.
- **The short-circuit delay (200 µs at the least) is longer than the relay's inrush**
  (52–132 µs), so the inrush should not trip it. A margin of about 1.5×; bench-check it.

**Which lead it switches (drawing, 3511-drawing.jpg, read 2026-11-30).** The drawing is
headed "P- = Charge- / Discharge -". The board has pads B-, B1–B4 and P-, and **no P+ pad**.
The MOSFET banks (Q1A–D, Q2A–D) and three sense resistors (RS1–RS3) sit between the B- pad and
the P- pad. So it switches the negative lead, as the power lite is wired: W1 to B-, W2 to P-,
and the pack's + goes straight from J1, as with the ShillehTek. Its balance taps are
numbered the other way round from the ShillehTek's: the diagram puts B2 after cell 1 (3.7 V),
B3 after cell 2 (7.4 V) and B4 at B+ (11.1 V). So **W3 goes to B2, W4 to B3, W5 to B4**.
The drawing does not settle what the B1 pad is (probably the cell-1 negative tap, the same
net as B-); it is not wired, and a continuity check B1 to B- before fitting will say. It
also does not say anything about waking from sleep or recovery after a trip (bringup.md 1.2,
1.5, 1.6), so those stay to be measured. The board's maker and IC are not named.

## What the replacement must do

- **Cut the pack off at low voltage, at no less than 3.0 V a cell (9.0 V).** OVONIC's
  [user manual](https://us.ovonicshop.com/pages/user-manual), the pack maker's own (no datasheet
  for the 3S 4200 130C itself): "Under load: Never discharge below 3.0V per cell", "<3.0V per
  cell causes irreversible damage", a pack that is "Over-discharged (<2.5V per cell)" is "Likely
  unrecoverable — replace", and the "Resting voltage: Should recover to ≥3.3V after use". The
  firmware warns at 10.5 V and lands the robot at 9.9 V (3.3 V a cell), so the cut-off is the
  backstop.
- **Carry the get-up**, 12 A for about 2 s, without an over-current trip.
- **Ride through the relay's inrush**, 176–341 A for 52–132 µs (README, Checks): its
  short-circuit delay must be longer than that.
- **Switch the negative lead** (P−), as the power lite is wired (W1 B−, W2 P−, W3–W5 taps).
- **Have a maker's specification** (AGENTS.md, Sourcing).

## Candidates

| part | maker doc | cont. A | UV trip / delay / release | short-circuit delay | Iq | size (mm) | price, from |
|---|---|---|---|---|---|---|---|
| Bestech HCX-D113V1 | datasheet, opened | 15 | 2.50 ±0.05 V / 50–200 ms / 3.00 V | 200–500 µs | ≤ 20 µA | 45 × 35 × 4 | quote, CN |
| Bestech HCX-D123 (Ricoh R5432N505BD) | datasheet, opened | 20 | 2.50 V / 50–200 ms / 3.00 V | 200–500 µs | ≤ 50 µA | 50 × 50 × 5 | quote, CN |
| Bestech HCX-D690V3 (Cellwise CW1243) | datasheet, opened | 12 | 2.7 ±0.08 V / 0.5–1.5 s / 3.0 V | 140–550 µs | ≤ 50 µA | 60 × 25 × 4 | quote, CN |
| BatterySpace PCB-LI3S10A (#3511) | none: specs in the product page's text and a drawing; the board's maker is not named | 10 | 2.50 V / 10–300 ms / 3.0 V | 200–800 µs | ≤ 150 µA a cell | 60 × 34 × 2 | $20.64, US |
| Tenergy 32007 | none: specs in the product page's text | 9 (OC 17 ±4 A) | 2.5 V / 100 ms / 3.0 V | not stated | 40 µA | 50 × 16 × 3.5 | $23.99, US |
| LLT (Shenzhen Li Lu Tong) 3S 20 A | none: specs in the maker's product page's text, two sizes stated | 20 | 2.7 ±0.1 V / ≤ 1.5 s / 3.0 V | not stated | 10 µA | 62 × 45 × 10 or 36 × 18 × 5 | $26.20 for 5, CN |
| Victron Smart BatteryProtect 12/24V-65A (BPR065022000) | datasheet, opened | 65 (250 A for 30 s) | 9.5 V pack (preset) / 90 s / 11.5 V | not stated | 0.7–1.4 mA | 106 × 48 × 40, 200 g | $53.55, US |

### Where to get them

| part | maker's document | buy | seen on 2026-11-19 |
|---|---|---|---|
| Bestech HCX-D113V1 | [datasheet (PDF)](https://bestechpower.com/wp-content/uploads/2026/04/Same-port-D113V1-3S-Li-ion-BesTech-Power-datasheet.pdf) | [product page, "Get A Quote"](https://bestechpower.com/product/3s-11-1v-bms-ltn3s15a15a001/) (SKU LTN3S15A15A001) | 100 in stock, no price |
| Bestech HCX-D123 | [datasheet (PDF)](https://bestechpower.com/wp-content/uploads/2026/04/D123-3S-Li-ion-BesTech-Power-datasheet-compressed.pdf) | [product page, "Get A Quote"](https://bestechpower.com/product/3s-11-1v-bms-ltn3s20a20a001/) (SKU LTN3S20A20A001) | 100 in stock, no price |
| Bestech HCX-D690V3 | [datasheet (PDF)](https://bestechpower.com/wp-content/uploads/2026/04/Same-ports-3S-D690V3-Li-ion-BesTech-Power-datasheet.pdf) | [product page, "Get A Quote"](https://bestechpower.com/product/3s-11-1v-bms-ltn3s12a12a001/) (SKU LTN3S12A12A001) | 100 in stock, no price |
| BatterySpace PCB-LI3S10A | none ([drawing](https://www.batteryspace.com/prod-specs/3511-drawing.jpg) only) | [BatterySpace](https://www.batteryspace.com/protection-circuit-module-pcb-for-3s-li-ion-battery-pack-at-10a-limit.aspx) | $20.64, in stock, ships from California |
| Tenergy 32007 | none | [Tenergy](https://power.tenergy.com/protection-circuit-module-pcb-for-11-1v-3s-li-ion-battery-pack-working-9a-cutoff-17a/) | $23.99, in stock, ships in 1 business day |
| LLT 3S 20 A | none | [LLT's store](https://www.lithiumbatterypcb.com/product/3s-or-4s-li-ion-12v-battery-bms-with-20a-or-30a-constant-current/) | $26.20 for 5 |
| Victron Smart BatteryProtect 65 A | [datasheet (PDF)](https://www.victronenergy.com/upload/documents/Datasheet-Smart-Battery-Protect-65-A--100-A--220-A-EN.pdf), [manual (PDF)](https://www.victronenergy.com/upload/documents/Smart_BatteryProtect_12V_24V/114439-Smart_BatteryProtect-pdf-en.pdf), [product page](https://www.victronenergy.com/battery_protect/smart-battery-protect) | [Fisheries Supply](https://www.fisheriessupply.com/victron-energy-smart-batteryprotect); [eMarine](https://emarineinc.com/products/victron-smart-batteryprotect-12-24v-65a) | $53.55; 1 left at Fisheries Supply, sold out at eMarine |

- **Bestech's quotes:** the product pages' "Get A Quote" form, or
  [the contact page](https://bestechpower.com/contact/) (info@BesTechPower.com); the
  datasheets give sales@BesTechPower.com. They ship from Shenzhen/Dongguan.
- **The Bestech over-current trips** are 30 ±10 A (D113V1) and 40 ±10 A (D123), after 5–20 ms,
  so the 12 A get-up is below the lowest.
- **Daly** still publishes no thresholds: its
  [3S 20 A page](https://www.dalybms.com/good-quality-bms-3s-20a-12-6-v-standard-nmc-bms-20s-21s-24s-27s-32s-20a-250a-common-port-daly-product/)'s
  "Data download" is an email link, and its
  [hardware-BMS manual (PDF)](https://www.dalybms.com/uploads/Old-series-hardware-BMS-manual.pdf)
  gives wiring and models only. **TI's** [BQ77915EVM-014](https://www.ti.com/tool/BQ77915EVM-014)
  is documented ([SLUUBU2](https://www.ti.com/lit/pdf/SLUUBU2)) but rated 4 A at most.
- **The LLT board is not JBD's.** Its store's footer is Shenzhen Li Lu Tong Electronic
  Technology; only forum posts link LLT with JBD, and jbdbms.com refused the fetch.
- **All the boards release on voltage** (3.0 V a cell). Whether a pack that tripped under
  the logic's 1 A recovers past that at rest, and so switches the logic back on, is not known.
  The bench check of the replacement tests it (bringup.md 1.5).
- **Every documented board trips below OVONIC's 3.0 V floor:** the Bestech D113V1 and D123 at
  2.50 V, the level OVONIC calls likely unrecoverable, and the D690V3 at 2.7 V.
- **Not chosen:** BatterySpace and Tenergy are rated under the 12 A get-up and have no
  document; the LLT has no document. **The Victron is ruled out** (Tom: it is for a big,
  non-portable system): four times the bay's height, 200 g, and it switches the positive lead.

## A cut-off on the board instead

The logic, the Pi and K1's coil all take their power after F2, so one 3 A switch there would
turn the whole robot off; K1 then drops the servo rail. The trip can sit at 3.0 V a cell and
latch off until the main switch is cycled. It needs a circuit design, a simulation in
`sim/lite_sim.py` and a new board. Documented through-hole parts for it:

| part | maker's document | buy | seen on 2026-11-19 |
|---|---|---|---|
| Renesas ICL7665S: over/under-voltage detector, resistor-set trip and hysteresis, 3 µA, PDIP-8 | [product page](https://www.renesas.com/en/products/icl7665s), [datasheet FN3182](https://www.renesas.com/en/document/dst/icl7665s-datasheet?r=533401) | [Digi-Key ICL7665SACPAZ](https://www.digikey.com/en/products/detail/renesas-electronics-corporation/ICL7665SACPAZ/1034930); [ICL7665SCPAZ](https://www.digikey.com/en/products/detail/renesas-electronics-corporation/ICL7665SCPAZ/1034934) | **both obsolete at Digi-Key**, $4.68 / $4.10; about 1,410 left of one of them |
| TI TL431ACLP: shunt reference, 2.495 V, TO-92 | [product page](https://www.ti.com/product/TL431), [datasheet](https://www.ti.com/lit/gpn/TL431) | [Digi-Key TL431ACLP](https://www.digikey.com/en/products/detail/texas-instruments/TL431ACLP/276229) | active, 6,091 in stock, $0.89 |
| TI LM393P: dual comparator, PDIP-8 | [product page](https://www.ti.com/product/LM393), [datasheet](https://www.ti.com/lit/gpn/LM393) | [Digi-Key LM393P](https://www.digikey.com/en/products/detail/texas-instruments/LM393P/277045) | active, 19,348 in stock, $0.53 |

The ICL7665S is the simpler circuit but is being discontinued in through-hole; the TL431 with
the LM393 is the one to design around.

## Recommendation

**The cut-off on the board, at 3.0 V a cell, latched off until the main switch is cycled,**
from the TL431 and the LM393. It is the only option that meets OVONIC's floor without depending
on a vendor, and its parts are in stock for about $1.50. With it, the BMS has nothing left to
do: the hobby charger balances the cells and stops the charge off the robot, and F1 and F2
cover shorts downstream. It needs a circuit, a simulation in `sim/lite_sim.py`, a new board
and the CAD's BMS bracket reconsidered.

**The fallback is a Bestech HCX-D113V1 with its trip set to 3.0 V a cell,** if Bestech will
set it (their sheets head the table "Criteria (Adjustable)"; ask with the quote, from the
[product page](https://bestechpower.com/product/3s-11-1v-bms-ltn3s15a15a001/)). As delivered,
its 2.50 V trip does not protect this pack.

**Until either is fitted,** unplug the pack's XT60 after every session.
