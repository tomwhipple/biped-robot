# Power lite: the robot's battery protection and power distribution

*The choices behind it are in
[2026-11-02-power-lite-options.md](../../docs/design-v6/2026-11-02-power-lite-options.md). It
is how the robot is powered. How to solder and wire it: [assembly.md](assembly.md); its
connectors and cables: [harness.md](harness.md).*

![Power lite, top](../../docs/design-v6/figs/powerlite_top.png)

A 2-layer board, 97 × 64.5 mm, with through-hole parts only, soldered by hand. It carries:
- the pack's connectors;
- the screw terminals and the tap header for an off-the-shelf 3S BMS, and the main switch's screw
  terminal;
- the fuses;
- a relay that the E-stop drops;
- the servo distribution;
- the signals to the ESP32.

## How power flows

![Power lite, circuit](../../docs/design-v6/figs/powerlite_circuit.png)

*The circuit as a wired drawing: `tools/draw_circuit.py`, with the same parts and nets as
`tools/parts.py`. The KiCad schematic carries the same nets as labels on every pin.*

```
pack XT60 (J1) ─ BMS (J10, cuts the negative lead) ─ main switch (J9) ─┬─ F2 3 A ─ J3 ─ General Driver H1 (and the Pi)
pack balance lead (J2) ─ BMS cell taps (J13)                           ├─ F2 3 A ─ J11 E-stop NC ─ K1 coil ─ Q1 ─ GND
                                                                        └─ F1 15 A ─ K1 contact ─ SERVO+ ─ J4-J7
```

- **The BMS** is a ShillehTek CF-3SJH25A-C ($6.99, ships from the US).
  - It sits on wires: its B− and P− pads go to the screw terminal J10, and its three cell-tap
    pads to the header J13, lowest first: B3 (3.7 V), B2 (7.4 V), B1+ (11.1 V) on J13 pins 1–3.
    The PCB-LI3S10A's taps for the same pins are B2, B3 and B4.
  - It switches the negative lead, so the system ground is its P−. The pack's balance lead
    goes only to the BMS, through J2.
  - Its thresholds are not documented. **On the bench it has no under-voltage cut-off**: its
    output stayed on down to 2.13 V a cell
    ([2026-11-19 record](../../docs/design-v6/2026-11-19-power-lite-bms-bench.md)). So it does
    not protect the pack if the robot is left on.
  - **Its replacement is the BatterySpace PCB-LI3S10A, bench-checked and not yet fitted
    (#371).** It cuts off at 2.5 V a cell, each cell watched on its own, and stays off. It
    comes up off at every power-up, and a one-second link from B− to P− turns it on, so it
    needs a push-button across its B− and P− pads
    ([2026-12-01 record](../../docs/design-v6/2026-12-01-power-lite-pcm-bench.md)).
- **The main switch** is a 20 A panel toggle on the screw terminal J9, in the power bay's switch pod
  (#213). It is marked 20 A 125 VAC, with no DC rating: carrying 15 A is within it, but
  breaking DC under load is not rated. So turn it off only after the E-stop has dropped the
  servo rail, and it breaks only the logic's 1 A or so.
- **The servo rail** is fed through the TE 1-1414610-0 relay (K1; 70 A, operates at 7.2 V).
  - The relay's coil current, about 0.13 A, flows only while the E-stop's NC contact (J11) is
    closed and the ESP32 holds `SERVO_EN` high.
  - Pressing the E-stop drops the rail without firmware.
  - Until the ESP32 drives `SERVO_EN`, R2 holds Q1 off and the rail stays off.
- **The coil:** D1 clamps its turn-off. The relay's built-in 470 Ω alone would put about 63 V
  on Q1 (rated 40 V), and about −66 V on the E-stop and Q2's base when the E-stop opens.
  - TE warns that a coil diode slows the release and shortens the contact life (V23134 notes
    4 and 6).
  - The relay switches a few times a session, far inside its 10⁵-operation life, and the
    simulated release still takes only 5.3 ms.
- **The General Driver and the Pi** are fed through F2 and stay up through an E-stop.
- **Surge:** D2 and D3 (1.5KE16A) clamp the servo rail and the switched input. C1 (1000 µF)
  is the servo bulk.

## Connectors

| ref | what | part | pins |
|---|---|---|---|
| J1 | the pack | Amass XT60PW-M | 1 B− (angled side), 2 B+ |
| J2 | the pack's balance lead | JST S4B-XH-A (side entry) | 1 B−, 2 cell 1+, 3 cell 2+, 4 B+; the plug goes in from the left edge |
| J3 | General Driver H1 | JST B2B-XH-A | 1 LOGIC (+), 2 GND; the lead runs pin 1 to pin 1 |
| J4–J7 | servo branches: R leg, R upper, L leg, L upper | Molex 22-03-5035 | 1 data, 2 SERVO+, 3 GND (the General Driver's H5 order, "D V G"); data at the housing's bevelled corner, as on H5 |
| J8 | servo data from the General Driver's H5 | Molex 22-03-5035 | 1 data, 2 unconnected, 3 GND; data at the bevelled corner |
| J11 | the E-stop's NC contact | JST B2B-PH-K-S | 1 LOGIC, 2 to K1's coil; any latching switch (0.13 A) |
| J12 | control to the ESP32 | JST B8B-PH-K-S | 2 `SERVO_EN` (IO16), 3 GND, 5 `RAIL_V` (GPIO34), 6 `ESTOP_N` (IO4, with its internal pull-up on); 1, 4, 7, 8 unconnected |
| J9 | the main switch | Phoenix Contact PT 2,5/ 2-5,0-H screw terminal (1935776) | 1 switched (VIN), 2 pack B+; 14 AWG |
| J10 | the BMS's heavy leads | Phoenix Contact PT 2,5/ 2-5,0-H (1935776) | 1 B− (to the BMS's B−), 2 P− (from its P−: the system GND); 14 AWG |
| J13 | the BMS's cell taps | JST B3B-XH-A | 1 the 3.7 V tap, 2 the 7.4 V tap, 3 the 11.1 V tap (B+); 24 AWG |

- **J1's plug faces out of the left edge.** The XT60's mating face overhangs the edge by 0.25 mm,
  with its pins 16.1 mm in. Ask the board house for no rail or panel on
  that edge.
- **J2's plug goes in from the left edge too**, beside J1's: the S4B-XH-A's mating face is
  0.25 mm inside the edge, its pins 9.45 mm in (the header reaches 9.2 mm forward of them), pin 1 (B−) the upper one. The pack's XHP-4
  mates directly, and its lead leaves into the same room beside the board as the XT60's.
- **J9 and J10 are screw terminals for 14 AWG**, no crimp tool needed (harness.md). Their wire
  openings face where the leads go: J9's along the top edge toward K1, the way the switch's pair
  comes in from the cap; J10's toward the bottom edge, under J1. Each block stands 13.5 mm. J10
  sits under the BMS bracket's plate (15 mm up) with 1.5 mm to spare, so its leads go in before
  the bracket; J9 is beside the plate, its screws reachable.
- **J13 has three pins and J2 four**, both XH, so the pack's balance plug cannot go into the
  BMS's tap header.
- **J3 and J11 are different families** (XH and PH), so the two 2-pin leads cannot swap.
- **The ESP32's readings:**
  - `RAIL_V` is SERVO+ divided by 5.7, giving 2.21 V at 12.6 V.
  - `ESTOP_N` is an open collector (Q2), read by IO4 with its internal pull-up on.
    - It reads low while the E-stop is released, because Q2 conducts while the coil supply is up.
    - It reads high when the E-stop is pressed, the board is unpowered, F2 has blown, or the
      lead is unplugged. Every failure reads as stop.
  - C2 (100 nF) filters `RAIL_V` for the ADC.
- **J3 and J4–J8 follow the General Driver's pin orders**: the cables and checks P1–P4 are in
  [harness.md](harness.md).
- **J4–J8 are keyed like H5.** A stock servo lead joins its two housings' bevelled corners, and
  H5's D is at its bevelled corner, so each header's bevelled corner is at pin 1 (data). The
  board's footprint (`power-lite.pretty/Molex_SPOX_5267-03A_1x03_P2.50mm_Vertical_KeyPin1`) is
  KiCad's stock Mini-SPOX with the housing turned 180° on the same pads.

## The firmware

`rail` reads the state, `SERVO_EN`, `RAIL_V`, `ESTOP_N`, the fault, the last drop and why the
ESP32 last reset (power-on, brown-out, panic, a watchdog), over Wi-Fi too: a reboot that
a Wi-Fi session saw only as "session lost" can be told apart afterwards.

A robot with this board runs its own image: `make firmware POWER_LITE=1`, in
`build/firmware-powerlite` (it combines with `POLICY=`). It is a build option because on
a robot without the board IO4 is the WS2812 net and IO16 goes nowhere, and a floating
`ESTOP_N` must read as stop, so nothing can detect the board at run time: this image
would never arm that robot. A default image does not touch these pins.

The logic is `firmware/components/railguard` (its header has the derivations), and the
hardware half `firmware/main/power_rail.cpp`.

- **Arming.** `ESTOP_N` must be low, and the rail must have fallen below 8 V since it was
  last on. `SERVO_EN` goes high; `RAIL_V` must pass 8 V within 250 ms; the servos get
  500 ms to boot. Only then is the bus used. On a timeout `SERVO_EN` drops and the fault
  is reported.
- **The servos are off until something asks.**
  - An arm (`run`, an ARM edge) powers the rail itself. So do `home`, the wireless reset
    and the fall pick-up's autohome, which turn it off again when the home has released
    torque.
  - Bench work (`scan`, `pos`, `cal`, `pose`) needs `rail on` first, over
    the tether or Wi-Fi (`tools/wcli.py rail on`; Tom 2026-11-21, see the
    [record](../../docs/design-v6/2026-11-21-rail-over-wifi.md)). Without it those commands
    say so. Scripts in `tools/` that talk to the servos need it too. `rail panic` and
    `rail clear` stay on the tether, and every interlock below applies to a Wi-Fi line as it
    does to a tether one.
  - No servo is read at boot: the gain check is the arm's, with the rail up, and it
    re-applies the servos' RAM settings, which a power cycle loses.
- **`SERVO_EN` drops on:** a disarm (`bench`, ARM off), a hard operator stop in any mode,
  the link's RELAX and `ESTOP`, the pack guard's safe state, a fall, `ESTOP_N` going high,
  and the rail collapsing below 7 V for 500 ms. Each of those ends a run: `RAIL_DOWN` in
  the beacon, or `DISARMED_FALL` / `DISARMED_STOP`. A flail-guard or soft-stop hold keeps
  the rail, because it holds with torque on, until the bench home has released it, or
  `release` does. Benched, the pack guard's trip drops nothing: until `batt reset` it
  refuses `rail on` and a home, and an arm goes limp at once, but a rail already on stays.
- **A commander's `ESTOP` press drops it benched too**, whoever powered it. The press is
  the edge: the frame where the flag goes up, or the first one with it after 500 ms with no
  frame. The rail is refused until the commander lets go or for 500 ms, whichever is first.
  A flag still held after that blocks nothing, so a console left E-stopped needs nobody at
  it (Tom 2026-11-19): **RESET SERVOS** from it, `rail on` and the pick-up's autohome all
  power the rail, and the held flag does not take it back. A fresh press does. An ARM edge
  in a frame with `ESTOP` is refused.
- **A rail the firmware powered goes when its reason does**: a home that ends or fails, and `release` of all the servos, each of which has released torque. A soft stop during a
  home holds torque, as on a default image, so the rail stays until the next `home` ends,
  `release` or `bench`. A typed `rail on` stays until `rail off`, `bench` or a drop.
- **Nothing brings the rail back by itself.**
  - `ESTOP_N` going high latches. `bench` clears the latch from the tether or over Wi-Fi
    (it is on the Wi-Fi allowlist), so after a power cycle `bench`, `rail on` works the same on
    both. Back at RUN, the rail stays off and an arm is refused
    until a disabled command arrives: `bench`, or a frame with `ENABLE`, `ARM` and `ESTOP`
    clear. Then it takes a fresh arm. So: RUN, disarm, arm.
  - Except the pick-up autohome, as on a default image (Tom 2026-11-19): upright and still
    for 1 s after a fall, it powers the rail, homes, and drops the rail again. `fall
    autohome off` turns it off. Refused (E-stop latched, a fault), it says why and the fall
    latch stands. A latch clears when a home starts, not when one is refused.
- **A welded K1.** `RAIL_V` above 8 V with `SERVO_EN` low, for 8 s with no new low of
  150 mV, raises the stuck-rail fault. It also runs from the first sample after boot. A
  rail that is still falling never raises it, however slowly: without servos it takes
  2.9 s to reach 8 V through LED2, and 31 s if LED2 is open. The fault refuses arming, and
  `rail clear` is refused until the rail has fallen.
- **A reset.** A panic or a restart takes `SERVO_EN` low first: the linker wraps the panic
  handler and `esp_restart_noos`, because that CPU reset alone leaves the ESP32's GPIOs as
  they were. A brown-out is a full system reset, which leaves the pin to R2. The task
  watchdog panics in this image (in a default image it only warns), so a
  wedged control loop drops the rail within 1 s. The robot goes limp where it is, and comes
  back benched with the rail off. An ARM bit held high makes no edge, so it does not re-arm.
- **Telemetry.** `stat` and `rail` print the state, `SERVO_EN`, `RAIL_V`, `ESTOP_N`, the
  latch, the fault and the last drop's reason; every change prints and is a flight-recorder
  event (`rail`). The beacon's power block (asked for with `PWR`;
  [control-channel.md](../../docs/control-channel.md#the-power-block)) carries `RAIL_V`,
  `ESTOP_N`, `SERVO_EN` and the E-stop latch, with the INA219's pack voltage and the pack
  guard's level. `vbat` (the servos' register 62) reads 0 with the rail off; the pack
  guard then runs on the INA219 alone.

### The bench check, with the ESP32

Bring-up step 2 below, the ESP32 in place of the 3.3 V on J12.2: it needs Part 2 of
[bringup.md](bringup.md) and no BMS. One session covers the rail (#218, steps 1-8) and the
pack sense (#109, steps 9-12). No servo is connected, so filming is optional (AGENTS.md).

**Set up**, supply off:
- The supply as in bringup.md 2.1: 12.0 V, limit 0.5 A, + to J9 pin 1 (SW VIN), − to J10 pin 2
  (P−). Both fuses in, the
  J11 jumper in (or the E-stop lead at RUN). No BMS, no pack, J4–J8 empty.
- The breadboard rig off. The J12 lead on the General Driver: P3 pin 4, P3 pin 3, H3 pin 4 and
  H2 pin 1 ([harness.md](harness.md#j12-control-to-the-esp32)).
- **The J3 lead into the General Driver's H1** (harness check P3), its switch SW1 on. Then the
  INA219 reads the supply, as it reads the pack on the robot. Without this lead it reads under
  6.0 V, which the guard takes as no reading: steps 1-8 still work, but 9-12 cannot run.
- **No Pi on the General Driver**, or the limit at 2 A: a Pi draws about 1.1 A through J3
  ([harness.md](harness.md)), and a supply in current limit sags `VIN` into the guard.
- The USB tether in the port silkscreened `USB`. With the J3 lead the ESP32 has two feeds, so
  it stays up when the supply goes off.
- Supply on, then flash the power-lite image ([firmware/README.md](../../firmware/README.md#build-and-flash)):
  `make firmware POWER_LITE=1`, then
  `idf.py -C firmware -B build/firmware-powerlite -p <port> flash`.

**The pack guard is live in this image** (#109: `firmware/components/battguard`). Benched, it
reads the INA219 only. At 12.0 V it reads about 12 V and stays `ok`, so steps 1-8 do not
depend on it. If `VIN` stays under 10.0 V for 0.5 s it latches SAFE, and then `rail on` and
`home` are refused until `batt reset`. Switching the supply off with the USB attached can do
that on the way down. It also latches the E-stop: `ESTOP_N` goes high when the coil feed goes.
So **after every supply off and on** (steps 6, 7 and 12): `bench`, then `batt`, and
`batt reset` if it says SAFE. Note whether it did; step 12 is the measurement. Should the
INA219 misread, `batt pack off` takes it out of the guard until the next boot.

Type on the tether:

1. **Boot.** `rail` reads OFF, `SERVO_EN` low, `RAIL_V` under 1 V, `ESTOP_N` low, no
   latch, no fault. (The ESP32's ADC at 12 dB reads nothing under about 0.15 V at the pin, so
   a rail at 0 V reads about 0.8 V.) `batt` reads `pack ok` with the INA219 near 12 V, `guarded on`. J12.2
   reads 0 V, and K1 did not click during the reset.
2. **Arm.** `rail on`: K1 clicks, LED2 lights, `rail` reads ON with `RAIL_V` at 12 V. Compare
   it with a meter on SERVO+ and on J12.5 (2.1 V); note the error. Probe SERVO+ on D2's
   banded lead or C1's + lead: J4–J7's pins are 2.5 mm apart, and a slip shorts the rail. `rail off`: K1 drops; time
   how long `RAIL_V` takes to read below 8 V (2-3 s here). No fault within 30 s.
3. **E-stop.** `rail on`, then open J11: K1 drops, and the tether prints `rail: OFF
   (E-stop pressed)` and the latch, with `ESTOP_N` high. Close J11: K1 stays open.
   `rail on` is refused, naming the latch. `bench`, then `rail on`: K1 clicks.
4. **Unplugged lead.** Pull J12 from the ESP32's headers: `rail` shows `ESTOP_N` high and
   `rail on` is refused. Replug; RUN, `bench`.
5. **Stuck rail.** With `SERVO_EN` low, clip a lead from D3's banded lead (VIN) to D2's
   banded lead (SERVO+): it bypasses K1, as a weld would (and F1; the rail draws a few mA).
   LED2 lights. `rail FAULT: STUCK RAIL` within 8-9 s. `rail on` is refused. `rail clear` is
   refused until the lead is off and the rail has fallen; then it clears.
6. **No rail.** Supply off, pull F1, supply on; `bench`, `batt`. `rail on`: `SERVO_EN` drops
   within 250 ms and `rail` reports `NO RAIL`. Supply off, F1 back, supply on; `bench`,
   `batt`.
7. **Reset.** `rail on`, `rail panic`: K1 must drop as soon as the line prints, before the
   reboot banner ends. Press the EN button with the rail on: the same. Scope J12.2 through a
   power cycle (USB out and the supply off, then the supply on and USB in) and a reset: it
   never goes high. A reboot clears the pack guard and the E-stop latch; `rail` and `batt`
   read as in step 1.
8. **Console E-stop.** `rail on`, then the console's E-stop: K1 drops, `rail` says `link
   ESTOP`. With the console still holding it, `rail on` works after 0.5 s, and K1 stays shut
   while the console keeps sending. Release and press the console's E-stop again: K1 drops.
   Benched, run `link/release.py`, whose first frame is an ARM edge with `ESTOP`: K1 stays
   open. Release the console's E-stop.

The pack sense (#109), with `bimo_gui` or `bimo_tui` connected (both ask for the power block)
and the rail off. On the INA219 the guard warns below 10.6 V and lands below 10.0 V; it reads
`VIN`, behind the General Driver's input FET, SW1 and its shunt, within a few tens of mV of a
meter on J3:

9. **Reading.** `volt` reads `pack <v> V (INA219, 4 mV)`, about 12 V, then `rail off: the
   servos have no power`. `batt`: `pack ok`, the INA219 reading, `guarded on`, failures not
   growing, `config 0x399F`; it prints the lines as `warn 10.5 V, land 9.9 V`, at or below in
   0.1 V steps. The console's power line reads `pack <v> V  batt ok  rail ...`. Meter J3
   (pin 1 to 2): note the INA219's error. `rail on`, `volt`, `rail off`: the coil's 0.17 A
   moves it by tens of mV at most.
10. **Warn.** Lower the supply to 10.4 V: within a second `batt` reads `pack WARN (land it)`,
    and the console `batt WARN`. Raise it 0.05 V at a time: note the INA219 reading where it
    goes back to `ok` (expected: 10.60 V). WARN does not latch.
11. **Safe, benched.** From 10.4 V, lower the supply to 9.8 V: within a second `batt` reads
    `pack SAFE (torque off, latched)`, with no LANDING on the way, and the console
    `batt SAFE (latched)`.
    - `rail on` is refused: `REFUSED: the pack under-voltage guard is latched; the rail stays
      off.` `home` is refused the same way. K1 never clicks.
    - Supply back to 12.0 V: still SAFE. `batt reset`: `pack guard cleared`, and `batt` reads
      `ok`. `rail on` works; `rail off`.
    - With the rail on: `rail on` at 12.0 V, then the supply straight to 9.8 V. SAFE as above,
      and the rail stays on: benched, a trip refuses power but drops nothing. `rail off`,
      12.0 V, `batt reset`.
    - `batt pack off` at 12.0 V, then 9.8 V: `batt` stays `ok`, `NOT guarded on`, and
      `rail on` works (K1 operates at 7.2 V); `rail off`. `batt pack on`: SAFE within a
      second. 12.0 V, `batt reset`.
12. **Supply off, with USB attached** (the pack switched off, on the robot). At 12.0 V, the
    rail off, guard `ok`: watch the console's pack line and turn the supply off. Note how
    long `VIN` takes from 10.0 V down to 6.0 V (a scope on J3, or the console's 10 Hz line),
    and whether `batt` ends SAFE. It latches if `VIN` spends 0.5 s between 6.0 and 10.0 V;
    under 6.0 V it is no reading, and the guard keeps whatever it reached. Supply on,
    `bench`, `batt reset` if SAFE. Repeat with the rail on, which loads the supply's fall.

Not testable here: a missing INA219 (that needs U2 lifted). The host tests cover it: `batt`
says `not answering`, and the guard falls back to the servos.

Then, with the real servos, as part of step 3 below:

13. **Servo boot.** Time `rail on` and read `scan` straight after. If a servo is missing,
   lengthen `railguard::kServoBootMs` (500 ms, a guess until now). The whole of `run` must
   finish inside the console's 1.5 s `kArmSyncMs`, or the console drops ARM again.
14. **First arm.** On the stand, torque-off pose: `run` must not twitch. A freshly powered
   servo's goal register has never been written, and the arm writes targets within a tick
   of enabling torque.
15. **Tick cost.** `stat` armed: the rail's ADC reads land in `other`.
16. **Pick-up autohome.** Rail off, tip it past 30 deg until `FALL` prints, stand it up and
    hold it still: after 1 s K1 clicks, it homes, and the rail goes at the end. With `fall
    autohome off`, the same: it does not move until `home`. `rail on` by itself
    never moves anything.
17. **Stops during a home.** `home`, then the console's E-stop: limp at once, `RAIL_DOWN` on
    the beacon. `home`, then `tools/estop.py --soft`: it stops and holds, torque on, the rail
    stays, `DISARMED_STOP`; `release`: K1 drops. From an E-stopped console, **RESET SERVOS**:
    it homes, and the rail goes at the end. `run`, a soft stop while held, with `fall
    autohome off`, then `release`: K1 drops.

## Before it goes in the robot

The step-by-step procedure, with the expected readings and a results table for each part, is
[bringup.md](bringup.md). In outline:

1. **Check the BMS on the bench** (the exception to the datasheet rule, Tom 2026-11-02). Use
   the lab supply as the pack: its + to B1+, its − to B−. Feed B3 and B2 from a divider of
   three 1 kΩ resistors across the supply, so each "cell" is a third of the supply voltage.
   Load P+ to P− with about 1 kΩ, and record each value:
   - **Under-voltage trip:** lower the supply until P− lets go. The trip per cell is the supply
     voltage ÷ 3. Raise it again and record where it recovers.
   - **No trip at 12 A for 2 s:** supply at 12.0 V with a 15 A limit, and a 1 Ω load of 150 W or
     more switched across P+ and P− for 2 s.
   - **The short-circuit trip** needs a stiff source, a pack, and is not done on the bench. F1
     and F2 protect against shorts downstream.
2. **Bring up the board without the BMS or the pack.** Put the lab supply at 12.0 V, limited
   to 0.5 A, on J9 pin 1 (SW VIN, +) and J10 pin 2 (P−, −).
   - At power-on LED1 lights (it shows the logic feed, after F2) and J3 reads 12 V.
   - The supply's + stands in for the ESP32's 3.3 V, so no second supply is needed.
   - With J11 jumpered, J12.6 (`ESTOP_N`), pulled up to the supply's + through 47 kΩ, reads
     below 0.1 V. J12.5 (`RAIL_V`) reads 0.
   - The supply's + through three 470 Ω in series on J12.2 (`SERVO_EN`; with R1, about an
     ESP32 pin's base current): K1 clicks, LED2 lights, and `RAIL_V` reads about 2.1 V.
   - Remove the J11 jumper: K1 drops, and `ESTOP_N` reads the supply voltage.
3. **Check the inrush with the real load.** First, before any servo is connected, harness check
   P4 with the meter: a stock lead from H5 puts H5's data wire on pin 1 of each of J4–J8
   ([bringup.md 4.1](bringup.md#41-p4-the-servo-headers-before-any-servo)). Then wire the BMS
   and the pack, with the servos connected. Switch the rail on with `SERVO_EN` ten times.
   - The BMS must not trip, and the relay must open every time the E-stop is pressed.
   - The simulation puts the peak at 176–341 A, above 100 A for 52–132 µs, depending on the
     servos' own capacitance (below).
   - If the BMS trips, the options are a smaller C1, or a pre-charge resistor in series with C1.

## Checks

- **Schematic:** ERC reports 0, and the netlist matches `tools/parts.py` (33 parts, 19 nets).
- **Board:** DRC reports 0 with schematic parity, and 0 unconnected pads. One pair is let
  through by a rule (`power-lite.kicad_dru`): J4's courtyard overlaps H2's, because J4's housing
  stands 2.7 mm from H2's centre; the M2.5 button head there (4.7 mm across) clears it by
  0.35 mm.
- **Servo headers:** `tools/netcheck.py --keys` (run by `fab.sh` and `tools/route.py`, tested in
  `tests/test_power_lite_keys.py`) reads J4–J8 off the board: from each silkscreen outline's
  bevelled corner, the pads must carry `SERVO_DATA`, `SERVOP`, `GND` (`H5_FROM_BEVEL` in
  `tools/parts.py`). It also checks each header's body against the screw heads and standoffs in
  the mounting holes.
- **Copper on the 15 A path,** 1 oz, the narrowest filled section of each top pour: `BATP`
  from J1 to J9, 7.2 mm; `VIN` from J9 to F1, 8.2 mm; `BATN` from J1 to J10, 8.9 mm. Past F1
  the servo copper runs to K1 and J4–J7. The return is the bottom GND plane, and the return
  pads (J10 pin 2, each servo header's pin 3, C1, D2, D3) join it with full copper: four
  0.5 mm thermal spokes would be 2 mm of copper carrying up to 15 A (`tools/post_pcb.py`).
- **Simulation:** `tests/test_power_lite_sim.py` runs in `make pytest` and passes 23 of 23. It
  uses ngspice, through `sim/lite_sim.py`, which builds the netlist from `tools/parts.py`. Its
  assumptions are listed in that file.

| case | result | limit |
|---|---|---|
| the rail, over pack 9.0–12.6 V × E-stop × `SERVO_EN` high, low or floating | on only with the E-stop released and `SERVO_EN` high | — |
| K1's coil at a 9.0 V pack | 8.77 V, 97.5 mA | operates at 7.2 V, 80 mA (TE) |
| Q1 saturation; the `SERVO_EN` pin's current | 0.17–0.23 V; 4.9 mA | ESP32: 20 mA |
| `ESTOP_N`, released / pressed | 0.007 V / 3.30 V | ESP32: low ≤ 0.83 V, high ≥ 2.48 V |
| `RAIL_V` at 9.0 / 12.6 V | 1.58 / 2.21 V | ADC ~3.1 V |
| LEDs | 1.5–2.3 mA | — |
| release after the E-stop opens, or `SERVO_EN` drops | 5.3 ms (coil inductance assumed 0.3 H) | — |
| clamps during release | COIL_HI −0.78 V; Q2's base −0.2 V; Q1's collector 11.8 V | Q1 VCEO 40 V; Q2 VEBO 6 V |
| a 12 A get-up at a 9.0 V pack | logic ≥ 8.71 V, SERVO+ ≥ 8.66 V, coil ≥ 94.8 mA | K1 holds |
| the relay closing onto the rail, with 0–2 mF of servo capacitance | 176–341 A at the contact; above 100 A for 52–132 µs; F1 I²t 1.3–7.8 A²s | F1 melts at 135 A²s |

- **The inrush is the open question.** It is set by the pack, BMS and wiring resistance and by
  the servos' own input capacitance, not by this board.
  - The pulse is shorter than a typical 3-cell protection IC's short-circuit delay (ABLIC
    S-8254A: 320 µs). But the ShillehTek board's IC is not known.
  - The peak is above the 200 A capacitive make that TE lists for the 24 V-coil part.
  - A welded contact would defeat the E-stop. The firmware's stuck-rail check (see "The
    firmware") reports it, and bring-up step 3 tests it with the real servos.

## Ordering (two robots)

The quantities include spares. Prices are Digi-Key's, as listed on 2026-11-02.
- **Boards:** `fab/power-lite-gerbers.zip`, 2 layers, 97 × 64.5 mm, 1.6 mm, 1 oz, HASL. Landed
  prices for 5 boards: about $32 from JLCPCB with the duty prepaid, about $51 from PCBWay, or
  $48.49 for 3 from OSH Park (made in the US, no duty). The quotes are in
  [the 2026-11-03 record](../../docs/design-v6/2026-11-03-power-lite-quotes.md).
- **BMS:** ShillehTek CF-3SJH25A-C, $6.99 each.
- **Already on hand:** the XT60PW-M connectors, the Keystone 3568 fuse holders, MINI blade
  fuses, the main-switch toggles, hook-up wire, and a JST PH kit (housings, contacts, 2–7 pin
  headers: J11's header and the PHR-2 housing come from it).

| part | Digi-Key | qty | each |
|---|---|---|---|
| relay TE 1-1414610-0 | 17-1-1414610-0-ND | 2 | $13.37 |
| E-stop: E-Switch 100SP1T1B1M1QEH miniature toggle (5 A @ 28 VDC), wired across terminals 2 and 3 | EG2350-ND | 3 | $3.08 |
| TVS 1.5KE16A | 1.5KE16ACT-ND | 5 | $1.06 |
| 1N4007 | 4786-1N4007CT-ND | 3 | $0.16 |
| 1000 µF 25 V EEU-FR1E102 | P14424-ND | 3 | $1.42 |
| PN2222ATA (Q1, Q2) | PN2222ATACT-ND | 10 | $0.32 |
| 100 nF 50 V X7R radial KEMET C322C104K5R5TA (C2) | 399-4329-ND | 6 | $1.49 |
| resistors Yageo 1 % ¼ W metal film: 470R, 10k, 47k, 4K7 | MFR-25FBF52-470R-ND, 10.0KXBK-ND, 13-MFR-25FRF52-47KCT-ND, 13-MFR-25FRF52-4K7CT-ND | 10 each (10k: 20) | $0.04 |
| LEDs WP710A10GD / WP710A10ID | 754-1603-ND / 754-1606-ND | 3 / 3 | $0.24 |
| headers B2B-XH-A, B8B-PH-K-S | 455-B2B-XH-A-ND, 455-1710-ND | 3–4 each | $0.10–0.35 |
| J2: side-entry header JST S4B-XH-A | 455-2243-ND | 3 | $0.22 |
| J13: header JST B3B-XH-A | 455-2248-ND | 3 | $0.13 |
| J9, J10: screw terminal Phoenix Contact PT 2,5/ 2-5,0-H (1935776) | 277-6405-ND | 6 | $0.55 |
| servo headers Molex 22-03-5035 | 900-0022035035-ND | 11 | $0.20 |
| housings XHP-2, XHP-3 (the BMS's tap lead), PHR-8 and XH crimps SXH-001T-P0.6 | 455-2266-ND, 455-2219-ND, 455-1189-ND, 455-1135-500-ND | 6, 3, 3, 500 | |

- **Rev B's connectors** were in stock at Digi-Key on 2026-12-07 at the prices above: S4B-XH-A
  1,380 (its factory lead time is 16 weeks, so order the spares now), B3B-XH-A 21,921, 1935776
  2,652. The SXH-001T-P0.6 strip of 100 (455-1135-100-ND) was out of stock; the strip of 500 is
  listed. The ratings and the pages they come from are in harness.md.

- **The 47k and 4K7 resistors** are MFR-25FRF52: the MFR-25FBF52 values in `tools/parts.py`
  are out of stock at Digi-Key until 2027-03. The two series have the same rating, size and
  tempco.
- **Total:** the Digi-Key cart for two robots, with spares, was $60.22 before shipping, tariff
  and tax on 2026-11-04. The two relays are the largest part of it.

## Regenerating

The KiCad files are generated: edit the tools, not the files.
1. Edit `tools/parts.py`, the parts and the net of every pin.
2. Run `python3 tools/gen_sch.py` to draw the schematic.
3. Run `FREEROUTING_JAR=<freerouting-2.5.0.jar> python3 tools/route.py <work dir>`. It checks the
   netlist against `parts.py`, places the parts (`tools/gen_pcb.py`), routes with Freerouting,
   adds the GND plane and the silkscreen (`tools/post_pcb.py`), checks the servo headers' keys
   and runs DRC.
   - **Freerouting's analytics are on by default** (they send the command line, host details and a
     per-install ID), so `route.py` passes the switches that turn them off, and keeps its settings
     and logs in the work dir, on every platform. Its update check cannot be turned off; a dead
     proxy catches it.
   - **On Linux (mira)** it runs only the reviewed `freerouting-2.5.0.jar` (checked by sha256),
     only inside `bwrap` with no network and `/run` hidden, and writes only the work dir
     (tomwhipple/biped-robot#385, the dependency review of 2026-12-07). The jar and its Java 25
     default to `~/.local/share/freerouting/`; `$FREEROUTING_JAR` and `$JAVA` override.
   - **A footprint change that keeps every pad** (its silkscreen, outline, courtyard or 3D
     model) needs no re-route: `<KiCad's python> tools/refresh_fp.py power-lite.kicad_pcb <ref>
     ...` rebuilds those footprints as `gen_pcb.py` would, and refuses if a pad moved or changed.
4. Run `sh fab.sh` to write the fab outputs, after ERC, DRC and the key check.

The tools default to the macOS KiCad install. `KICAD_SYMBOL_DIR` (`gen_sch.py`),
`KICAD_FOOTPRINT_DIR` (`gen_pcb.py`), `KICAD_PYTHON` and `KICAD_CLI` (`route.py`,
`asm_figs.py`; `KICAD_CLI` also `fab.sh`) point them at another, such as the `kicad/kicad`
docker image's. The schematic embeds its symbols, so `gen_sch.py` writes the same file only
from the same library version; a newer one changes the copies it embeds.

The relay's footprint (`power-lite.pretty/TE_PowerRelay_F7_PCB`) is drawn from TE's V23134
datasheet; the XT60's is from Amass's spec sheet.

![Power lite, populated](../../docs/design-v6/figs/powerlite_3d.png)

Bodies drawn by `tools/gen_3d.py` (in `power-lite.3dshapes/`) stand in where this KiCad has no 3D
model, or where the part is not a footprint:
- the XT60, the relay and the Mini-SPOX servo headers, from the makers' outlines;
- the blade fuses in their holders, 15 A light blue and 3 A violet;
- the Phoenix screw terminals J9 and J10, from Phoenix's outline, with their wire openings drawn.

The other parts use KiCad's stock models; LED1 uses the green one. The renders here were made
with the `kicad/kicad` docker image, which has no stock models, so the parts drawn only by them
(the resistors, D1–D3, Q1, Q2, the LEDs, C1, C2, J2, J3, J11–J13) show as their outlines.

![Power lite, bottom](../../docs/design-v6/figs/powerlite_bottom.png)

## Open

- **The pack's under-voltage protection:** the ShillehTek BMS has none (above). The
  BatterySpace PCB-LI3S10A replaces it once it has an activation button, a bracket that fits
  its 60 × 34 mm, and a check that it carries the get-up's 12 A (#371).
- **The torso mounting:** the power bay (#213) holds the board on the torso's aft bosses, the
  BMS on a bracket over its +y end, and the switches on the cap.
- **Boards already built (rev A)** keep their soldered BMS and main-switch leads and their
  upright J2 until they are replaced (#385). This README, harness.md and assembly.md describe
  rev B; [bringup.md](bringup.md) was written on a rev A board and maps its pads to rev B's
  terminals.
- **The leads' routes in the bay** are drawn in the CAD for rev A's pads and upright J2
  (`cad/v6/dimensions_v6.py` `PWRB_PARTS`, `cad/v6/torso_v8.py` `wire_paths` and
  `balance_lead_path`). Rev B's J9, J10, J13 and side-entry J2 are not yet in it, and the
  BMS bracket for the PCB-LI3S10A (#371) has to leave J10's and J13's leads a way out. Both are for when rev B is built (#390).
- **The BMS end of its leads** is still soldered: the ShillehTek and the PCB-LI3S10A have
  pads only.
