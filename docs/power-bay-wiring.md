# Wiring the power bay: the switches, the button, the protection board and power lite

*How to make and connect every lead in the power bay, in the order to do it, with a meter
check after each stage. Where the parts go mechanically is
[assembly.md §9c](assembly.md#9c-power-lite-the-protection-board-its-bracket-and-the-cap);
why the circuit is as it is, [wiring.md](wiring.md) and
[power lite's README](../pcb/power-lite/README.md).*

Five things are wired here:

| part | what it does | where it sits |
|---|---|---|
| **power lite** | the power board: the pack plugs into it, and it feeds the servos and the logic | on the aft inner wall of the bay |
| **the protection board** (BatterySpace PCB-LI3S10A, "BMS" in the CAD) | disconnects the pack below about 2.5 V a cell | on its holder, a plate aft of power lite |
| **the main switch** (20 A toggle, screw terminals) | on/off for the whole robot | in the switch pod on the cap |
| **the E-stop** (E-Switch 100SP1T1B1M1QEH toggle) | drops the servo rail; the logic stays up | in the switch pod, beside the main switch |
| **the activation button** (RadioShack 275-1549 push-button) | turns the protection board on after every power-up or cut-off | in the guard pocket on the pod's −y side |

## The circuit

![The power bay's wiring: the pack, power lite, the protection board, the main switch, the activation button and the E-stop, with each lead's gauge and both inline connectors](img/power_bay_wiring.png)

- **The protection board is in the pack's negative lead.** When it is off, nothing on the
  robot has a ground, so nothing runs.
- **It is off at every power-up and after every cut-off**, and stays off until B− and P− are
  linked for about a second. The button does that through 470 Ω, which limits the link to
  27 mA: it cannot carry the robot's current round the protection.
- **W6 is live whenever the pack is plugged in**, straight from the pack, with no fuse before
  it: F1 and F2 come after the main switch. A short on the main switch's red pair is limited
  only by the protection board's over-current trip, which is not confirmed for this board
  (#371). Insulate every joint on that pair, and unplug the pack before working on it.

![Power lite's wire pads: W6 and W7 at the top, W1 and W2 beside the fuses, W3–W5 beside J2](design-v6/figs/powerlite_asm_13_wires.png)

*Power lite from its parts side. W1's silkscreen reads "BMS B-" and W2's "BMS P-". The
silkscreen beside W3–W5 names another board's pads: go by the table below, not by it.*

![The protection board, parts side](img/pcm_board_front.jpg)

*The protection board from its parts side. **P−** is the plated hole in the top-left corner.
**B−** is the pad at the bottom edge, right of the three sense resistors. **J1**, at the
bottom right, has four holes marked B1 to B4. T1 and T2, at the top right, are not used.*

## What you need

| item | for |
|---|---|
| 14 AWG silicone wire, black, about 300 mm | B− and P−, four leads |
| 2 × WAGO 221-412 lever-nuts (2 ports) | B− and P−: each joins the protection board's lead to power lite's |
| 14 AWG silicone wire, red, about 400 mm | the main switch's pair, both halves |
| 24 AWG wire, about 700 mm, in three colours if you have them | the balance taps, the button |
| 24–26 AWG wire, about 220 mm | the E-stop |
| 470 Ω resistor, ¼ W | the button's lead |
| 2 × ring lugs for 14 AWG, to fit the main switch's terminal screws | the main switch |
| a 2-pin inline connector pair rated for 15 A or more (XT30 size) | the main switch's pair, so the cap comes off |
| a small 2-pin inline connector pair (JST-PH size) | the button's pair, so the cap comes off |
| a JST PHR-2 housing and 2 PH contacts | the E-stop's plug for J11 |
| a JST PHR-5 housing and 3 PH contacts | the balance taps' plug for power lite's tap header |
| heat-shrink: about 3 mm, 5 mm and 7 mm | every joint |
| soldering iron, strippers, crimper, a multimeter | |

**To confirm before buying:** the two inline connectors are assumed sizes (XT30: 26 × 11 ×
6 mm mated; JST-PH: 16 × 6 × 4.5 mm mated), the room the CAD keeps for them. Check the larger
one's current rating against its maker's datasheet.

## The leads

Lengths are the routes in the CAD (`torso_v8.wire_paths`), rounded up; a lever-nut's leads
end at its port, so add the 11 mm stripped into it. **Cut each about 20 mm longer** and trim
at the joint: a lead that is too short pulls on its pad.

B− and P− each come in two halves joined in a **WAGO 221 lever-nut**, so the protection board
comes out with its own short leads: lift the levers, pull its two wires, and the board is free
of power lite.

| # | lead | from | to | wire | routed length |
|---|---|---|---|---|---|
| 1a | B−, board half | power lite W1's binding post | the B− lever-nut | 14 AWG black | 103 mm |
| 1b | B−, protection board half | protection board B− | the B− lever-nut | 14 AWG black | 32 mm |
| 2a | P−, board half | power lite W2's binding post | the P− lever-nut | 14 AWG black | 32 mm |
| 2b | P−, protection board half | protection board P− | the P− lever-nut | 14 AWG black | 58 mm |
| 3 | balance taps, three wires | PHR-5 into power lite's tap header (W3, W4, W5) | protection board J1: B2, B3, B4 | 24 AWG | 57 mm each |
| 4 | main switch, board half | power lite W6's and W7's binding posts | the large inline connector | 14 AWG red, a pair | 80 mm |
| 5 | main switch, cap half | the large inline connector | the main switch's two terminals | 14 AWG red, a pair, ring lugs | 89 mm |
| 6 | E-stop | the E-stop's lugs 2 and 3 | PHR-2 into J11 | 24–26 AWG, a pair | 99 mm |
| 7 | button, cap half | the button's COM and NO lugs | the small inline connector | 24 AWG, a pair, 470 Ω at NO | 57 mm |
| 8 | button, board half | the small inline connector | protection board B− and P− | 24 AWG, two wires | 75 mm to B−, 80 mm to P− |

The balance taps, exactly:

| power lite pad | carries | protection board hole |
|---|---|---|
| W3 | one cell above B− (3.7 V nominal) | **B2** |
| W4 | two cells (7.4 V) | **B3** |
| W5 | three cells, the pack's + (11.1 V) | **B4** |
| — | — | **B1 stays empty** |

## Order of work

Everything in stages 1 to 4 is done on the bench **with no pack connected**.

### Stage 1: the protection board to power lite

Do this after power lite's own bench check
([bringup.md](../pcb/power-lite/bringup.md)), with the board out of the robot.

No wire is soldered to power lite: its W pads carry binding posts (W1, W2, W6, W7) and a JST
PH tap header (W3–W5), fitted when the board is assembled
([its assembly guide](../pcb/power-lite/assembly.md#wire-pad-connectors-binding-posts-in-w1-w2-w6-w7-and-the-tap-header-in-w3w5)).
Only the protection board's ends are soldered: it has pads only.

1. Cut leads 1a, 1b, 2a, 2b, 3 and the board half of lead 4. Strip 4 mm at a pad or post and
   11 mm at a lever-nut; tin only the ends that are soldered (the protection board's), not
   those that go under a binding post's screw or into a lever-nut.
2. **On power lite:**
   - W1 and W2: leads 1a and 2a, bare and twisted, through each post's cross hole; hold the
     post's body with pliers, tighten its screw, and tug the wire.
   - W3, W4, W5: crimp the three 24 AWG wires into the PHR-5 at positions 1, 3 and 5 and plug
     it into the tap header. Use three colours, or mark W3's and W5's wires, and find with the
     meter which wire reaches which pad.
   - W6 and W7: the 14 AWG red pair, into their posts the same way.
3. **On the protection board:** every wire goes in from its **bare side** (the face that goes
   toward the bracket and power lite) and is soldered on its parts side, so each leaves the
   bare face straight out; the bracket has a slot for each, open to its edge, and the board
   rests on rigid pads clear of them. (The board on the robot is wired this way already, Tom
   2026-12-02; the exact way each wire leaves its pad is to be confirmed on it.)
   - Lead 1b into the **B−** hole, lead 2b into the **P−** hole. All four 14 AWG leads are
     black: mark the B− pair (1a, 1b) before they go any further.
   - W3's wire into **B2**, W4's into **B3**, W5's into **B4**. Leave **B1** empty.
   - Keep the solder on the parts side, and the insulation right up to the bare face.
4. Leave room on the B− and P− pads: the button's two 24 AWG wires go on beside the 14 AWG in
   stage 3.
5. **The lever-nuts:** lift a lever, push a stripped end in to the stop, close the lever:
   leads 1a and 1b into one, 2a and 2b into the other. Tug each wire.

**Check, with the meter on continuity:**

| between | must read |
|---|---|
| W1 and the protection board's B−, through its lever-nut | 0 Ω |
| W2 and its P−, through the other | 0 Ω |
| W1 and W2 | open (the protection board is off) |
| W3 and B2; W4 and B3; W5 and B4 | 0 Ω each |
| B1 and anything | open |
| W3 and W4; W4 and W5; W5 and W1 | not 0 Ω: no solder bridge between the taps |
| each lead, tugged | does not move in its post or housing |

### Stage 2: the large inline connector on the main switch's pair

1. Solder the **board half** of the connector to the red pair from W6/W7. **Use the half
   whose contacts are recessed (the female half) here:** these two wires are live with the
   pack plugged in, and recessed contacts cannot touch anything when the cap is off.
2. Heat-shrink each joint separately, then check there is no bare metal showing.
3. Cut lead 5, the cap half: crimp a ring lug on one end of each wire and solder the other
   ends to the mating half of the connector. Heat-shrink each joint.

The main switch only joins its two wires, so it does not matter which wire goes on which
terminal.

### Stage 3: the switches and the button in the pod

Fit the three into the switch pod first
([assembly.md §9c](assembly.md#9c-power-lite-the-protection-board-its-bracket-and-the-cap),
step 6), then wire them. It is easier to solder the E-stop's and the button's wires to their
lugs **before** they go into the pod, and to leave the plug and connector ends for after.

1. **The main switch:** the two ring lugs of lead 5 onto its two screw terminals, tight. Lay
   the pair down the channel along the pod's floor and out through the notch in the cap's
   bottom edge.
2. **The E-stop** has three lugs. Solder lead 6 to **lug 2 (the middle one) and lug 3**;
   leave lug 1 empty. Heat-shrink both. Run the pair down the pod's aft wall, behind the
   button, into the same channel and notch. Crimp the two PH contacts on the far ends and
   push them into the PHR-2; either wire in either position.
3. **The button** has three lugs marked NC, COM and NO (1, 2, 3). Use **COM and NO**; leave
   NC empty.
   - Solder one lead of the **470 Ω** to the **NO** lug, and one wire of lead 7 to the
     resistor's other lead. Sleeve the resistor and both its joints in one piece of
     heat-shrink.
   - Solder the other wire of lead 7 to **COM**. Heat-shrink it.
   - Run the pair down the pod, through the notch with the E-stop's pair, and solder the cap
     half of the small connector on its end.
4. **Lead 8, the button's board half:** solder two 24 AWG wires to the other half of the
   small connector. Solder one to the protection board's **B−** pad and the other to its
   **P−** pad, each beside the 14 AWG already there. Which goes to which does not matter.

**Check:**

| test | must read |
|---|---|
| across lead 5's connector pins, main switch OFF | open |
| the same, main switch ON | 0 Ω |
| across the PHR-2's two pins, E-stop lever IN (toward the main switch: RUN) | 0 Ω |
| the same, lever OUT (STOP) | open |
| across the button's connector pins, not pressed | open |
| the same, pressed | **470 Ω** (450–490) |
| with both button halves plugged together: B− to P− on the protection board, pressed | 470 Ω |

If the E-stop reads the other way round, its wires are on lugs 1 and 2: move the outer wire
to lug 3. If the button reads 470 Ω when *not* pressed, its wire is on NC: move it to NO.

### Stage 4: into the bay

In the order of [assembly.md §9c](assembly.md#9c-power-lite-the-protection-board-its-bracket-and-the-cap),
steps 2 to 7. The wiring part of each:

1. **Power lite** goes onto its four standoffs (15 mm in its +y holes, 12 mm in its −y
   holes), each screwed through the board into its boss, with the protection board hanging
   on its wires.
2. **The balance extension** into J2, its free end into the balance park.
3. **The lever-nuts into their places:** P−'s under where the holder goes, between J3 and
   J2, ports up, levers aft; B−'s past the board's +y edge under the balance park, ports aft,
   levers toward the board.
4. **The holder** onto the four standoffs, the board's leads laid into its three slots as it
   goes on: P−'s (with the button's wire beside it) into the cut-away top corner on the fuses'
   side, B−'s (with the button's) into the slot in the other long edge, and the three balance
   wires into the slot under J1. Hold the board out of the bay on its leads while the holder's
   four screws go in. Then **the protection board** into the holder, parts side aft. Its leads
   lie as the CAD routes them:
   - **P−'s black wire (2b)** goes straight forward out of its top corner, over the fuse
     holders, down beside W1 and W2, under J1 and down into its lever-nut. W2's lead (2a)
     takes the same way down from W2.
   - **B−'s black wire (1b)** goes forward into its slot, out past the board's +y edge and
     down into its lever-nut. W1's lead (1a) runs from W1 under J1's plug, past the board's
     +y edge, aft of the holder and down to the same lever-nut.
   - **The three balance wires** go forward through the slot under J1, out past the board's
     +y edge, up beside the balance park, across over J2 and down to W3–W5.
   - **The button's two wires** come out of the same slots as B−'s and P−'s, turn round the
     board's edges and run aft of it, one down each side, to the small connector's board half.
   - **The main switch's red pair** runs from W6/W7 out over the fuses and down to the large
     connector's board half, which parks over the low parts at the bottom of the board. It
     crosses in front of the fuses: it is moved aside to pull one.
5. **The cap**, with the pod on it, comes up to the bay. Before it closes, plug in three
   things: **the large connector** (main switch), **the small connector** (button) and
   **the PHR-2 into J11** (E-stop). J11 is the 2-pin header on power lite's bottom edge,
   beside J3; J3 is a different family and the PHR-2 does not fit it.
6. Check that no wire is trapped under the cap's edge and that nothing metal touches the
   protection board's pads or its tinned strips, which are at pack voltage. Then the cap's
   three screws.

### Stage 5: first power with the pack

The pack is an RC LiPo with no protection inside it. Have the pack's XT60 in reach so it can
be pulled.

1. Main switch **OFF**, E-stop **OUT (STOP)**, both fuses in.
2. **Before plugging the pack in,** meter its balance plug (harness check P2 in
   [bringup.md](../pcb/power-lite/bringup.md)): pin 1 must be the pack's −.
3. Plug the pack's XT60 into J1 and its balance plug onto the extension in the balance park.
4. **Check the cell taps**, black probe on W1 (or the protection board's B−):

   | red probe on | must read |
   |---|---|
   | B2 (W3) | one cell: 3.5–4.2 V |
   | B3 (W4) | two cells: 7.0–8.4 V |
   | B4 (W5) | the pack: 10.5–12.6 V |

   Each must be one cell higher than the one before. If they are not, unplug the pack: two
   balance wires are swapped.
5. **Check that the protection board is off.** Main switch **ON**, without pressing the
   button: nothing may start, no light on the General Driver or the Pi. Main switch **OFF**
   again. (A meter alone between P− and the pack's + is not a good test here: with nothing
   connected it can show a voltage through the board's switched-off transistors.)
6. **Press the activation button for about a second** and let go.
7. Main switch **ON**. The General Driver and the Pi start; the servo rail stays down because
   the E-stop is at STOP. With the black probe on W2 and the red on W7, the meter reads the
   pack's voltage.
8. E-stop **IN (RUN)**: the firmware can now raise the servo rail.

If nothing starts at step 7, switch off and repeat steps 6 and 7 once, holding the button a
little longer. If it still does not start, unplug the pack and redo stage 3's button checks.

## Using it

- **To turn the robot on:** main switch off, press the activation button for a second, then
  main switch on. Pressing or bumping the button at any other time is harmless: through
  470 Ω it cannot switch anything on or off.
- **To turn it off:** E-stop OUT first, then the main switch. The main switch is not rated
  to break DC under load, so it should only ever break the logic's current.
- **After every session, unplug the pack's XT60**, until the protection board's standing
  current and its 12 A behaviour have been checked (#371).
- **If the robot is dead with the main switch on,** the protection board is off: it has cut
  off, or it was never activated. Switch off, press the button, switch on. If it cuts off
  again at once, charge the pack before anything else.

## Not yet checked

- Whether the protection board carries the get-up's 12 A without tripping, and whether
  switching the robot on trips it (#371).
- Its standing current while on.
- The two inline connectors' types and sizes.
- The lead lengths are from the CAD's routes; nothing has been cut to them yet.
