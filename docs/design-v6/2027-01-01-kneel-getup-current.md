# The kneeling get-up's bus current (2027-01-01)

*#417, #371. Simulation only. Student `robot_getup_x10k_kneel_z_s1_s128r24an3`; tool `sim/getup_current.py`.*

**Answer.** The kneeling get-up is above 5 A too, and that does not matter on this robot.

- **How much:** 14–16 A at the peak on the upper current model, 8–10 A on the lower, and about 6 s at a stretch above 5 A
  (upper; 0.2–0.6 s lower). The old motion draws about the same. Its replacement brings no relief here.
- **Why 5 A does not matter:** it is Waveshare's long-term rating for servos fed through the General Driver. On power lite
  the servo current does not cross that board ([wiring.md](../wiring.md#current-measured-budget-issue-77)).
- **What does matter, in this order:**
  1. **A bench supply will probably end the get-up.** On the November bench leads the servo voltage stays at the pack
     guard's landing line for over 0.5 s in 55 of 64 get-ups, even on the lower model. The guard then cuts torque 1.5 s later.
     **Use a charged pack, 12.0 V or more at rest:** there it happens in none of 64 on either model.
  2. **The protection board might trip, from the back only, if the upper model is right.** Its over-current trip is 15–25 A
     after 50–300 ms. The upper model passes 15 A for 50 ms or more in 20 of 32 get-ups from the back and in none from the
     front. The lower model never passes 12.4 A. **Do the first get-up from the front.**

No firmware limit and no motion was changed.

## Figures

32 seeds a cell (the cards' own), median (min–max) over the get-ups that stood, in amps. Upper = motor-current model,
lower = lossless bridge. Body **C** is the get-up cards' nominal one, at a fixed 11.1 V; **D** is their uncertain one (mass
±25 %, CoM, joint zeros ±2°, friction, IMU mount). Both include the referee's servo spread.

**From the back**

| | body | stood | peak, upper | peak, lower | 100 ms, upper / lower | 1 s, upper / lower | longest above 5 A, upper / lower (s) |
|---|---|---|---|---|---|---|---|
| **kneel, student** | C | 32 | **15.6** (13.9–17.3) | **10.0** (7.8–12.3) | 15.0 / 9.5 | 10.2 / 4.9 | 6.0 / 0.2 |
| | D | 32 | 15.1 (13.0–17.0) | 9.3 (7.4–11.8) | 14.6 / 8.9 | 10.5 / 5.3 | 6.2 / 0.3 |
| kneel, no policy | C | 32 | 12.1 (10.4–13.0) | 6.8 (4.8–8.0) | 12.0 / 6.8 | 10.9 / 6.0 | 4.9 / 1.0 |
| | D | 32 | 11.7 (10.8–14.1) | 6.5 (5.0–9.6) | 11.7 / 6.4 | 10.4 / 5.5 | 5.6 / 0.9 |
| old, student | C | 32 | 16.5 (14.9–17.7) | 12.3 (9.8–14.4) | 15.9 / 11.5 | 10.6 / 5.6 | 5.0 / 0.4 |
| | D | 32 | 16.1 (14.0–18.9) | 11.2 (9.0–15.6) | 15.7 / 10.8 | 10.7 / 5.7 | 5.7 / 0.4 |
| old, no policy | C | 32 | 11.6 (9.9–12.6) | 6.8 (5.3–8.6) | 11.5 / 6.6 | 11.0 / 6.0 | 4.9 / 1.3 |
| | D | 32 | 11.5 (10.2–13.4) | 6.8 (4.8–10.4) | 11.2 / 6.5 | 10.5 / 5.7 | 5.6 / 1.1 |

**From the front**

| | body | stood | peak, upper | peak, lower | 100 ms, upper / lower | 1 s, upper / lower | longest above 5 A, upper / lower (s) |
|---|---|---|---|---|---|---|---|
| **kneel, student** | C | 32 | **13.7** (12.0–15.0) | **7.6** (6.0–9.3) | 13.6 / 7.5 | 11.0 / 5.4 | 6.0 / 0.6 |
| | D | 32 | 13.3 (11.7–15.9) | 7.2 (5.8–10.3) | 13.2 / 7.2 | 10.5 / 5.2 | 6.0 / 0.5 |
| kneel, no policy | C | 32 | 12.8 (11.1–14.8) | 7.2 (5.6–9.6) | 12.7 / 7.2 | 10.6 / 5.3 | 4.8 / 0.6 |
| | D | 31 | 12.4 (10.6–14.9) | 7.0 (5.0–9.4) | 12.3 / 6.9 | 10.5 / 5.3 | 5.6 / 0.6 |
| old, student | C | 32 | 13.7 (11.8–15.0) | 8.1 (6.2–9.7) | 13.4 / 7.9 | 11.2 / 5.7 | 9.2 / 0.3 |
| | D | 26 | 13.0 (10.7–14.2) | 7.3 (5.4–9.1) | 12.7 / 7.1 | 10.8 / 5.3 | 8.9 / 0.3 |
| old, no policy | C | 32 | 12.0 (10.4–13.6) | 6.3 (4.8–7.9) | 11.9 / 6.2 | 11.3 / 5.6 | 4.8 / 0.9 |
| | D | 32 | 11.4 (9.4–14.1) | 5.8 (4.4–8.3) | 11.4 / 5.8 | 10.9 / 5.4 | 5.6 / 0.8 |

- **The phase is the press** (from head and feet to hands and feet), for the peak and for the worst second, in every one
  of the kneeling student's 64 get-ups on body C. The time above 5 A (about 22 s in all, upper) is spread over the whole rise.
- **The joints are both shoulders, both hip pitches and the knees.** From the back, upper: about 2.0 A in each shoulder
  and hip pitch, 1.7 A and 1.2 A in the knees. From the front the left hip pitch leads (1.9 A, right 1.4 A).
- **The policy makes the peak from the back.** Without it the same press draws about 12 A, on both motions. Why was not looked at.
- **The measured servo chain and 0.23 Ω of supply resistance do not change the picture** (kneeling student: upper peaks
  14.2 and 13.7 A back, 13.3 and 13.0 A front).
- A peak is a 20 ms tick, as in the earlier records. Single 2 ms substeps reach 19.9 A on C and 20.6 A on D (upper).

## Which model is nearer

Neither was measured at these currents. On the walking legs (at most 3.3 A) the servos' own current register summed to
0.8–1.3 times the **lower** model; at 40–70 % duty it lay halfway between the two
([record](2026-11-22-supply-resistance-estimate.md)). So the lower model is the better guess and the upper one is a bound.

## Against the parts that carry it

| part | rating | kneeling student | verdict |
|---|---|---|---|
| General Driver | 5 A long-term | not in the servo path | does not apply on power lite. Never run a get-up with the servos on its H5/H6 |
| fuse F1 | 15 A; at 200 % opens in 0.15–5 s | upper: above 15 A for at most 0.12 s (C), 0.48 s (D), peak 17.3 A | should hold: 115 % for half a second |
| protection board (#371) | 10 A continuous; trips at 20 ±5 A after 50–300 ms, not confirmed on this build | RMS 4.8–5.2 A. Upper, above 15 A for ≥ 50 ms: back 20 of 32 (C), 11 of 32 (D); front 0 and 1 of 32. Lower: never above 12.4 A | fine on the lower model; possible trip from the back on the upper, if this board sits at the bottom of its tolerance |
| relay K1, XT60 | 70 A, 45 A | – | fine |
| J4–J7 (Molex 5267) | 3.0 A a contact at 22 AWG, 2.5 A at 24 AWG | a leg, worst of 32 on C: peak 7.6 A, worst 2 s 4.3 A (upper); 5.4 and 2.5 A (lower) | over its continuous rating for seconds, as with the old motion. Feel the leg plugs after the first get-ups |

If the protection board trips, servos and logic lose power together, in the press, with hands and feet on the floor.
It needs its button to come back.

**The 12 A check of #371 is too low for the upper model.** Its real test is the get-up from the back.

## The supply

The guard (`battguard`) lands the robot when its voltage reads 9.9 V for 0.5 s; a get-up then plays on for 1.5 s and goes limp.
Kneeling student, get-ups of 64 (32 back, 32 front) in which that would happen. The guard was not in the loop.

| supply | body | lower model | upper model |
|---|---|---|---|
| pack, 0.11 Ω (nominal estimate), 12.6 V at rest | C, D | 0, 0 | 0, 0 |
| **pack, 0.11 Ω, 12.0 V** | C, D | **0, 0** | **0, 0** |
| pack, 0.11 Ω, 11.1 V | C | 0 | 36 |
| pack, 0.23 Ω (high estimate), 12.6 V | C | 0 | 15 |
| pack, 0.23 Ω, 11.1 V | C | 55 | 64 |
| **bench supply, 0.39 Ω, 12.0 V** | C, D | **55, 55** | 64, 64 |
| bench supply, 0.39 Ω, 12.6 V | C | 25 | 64 |

0.39 Ω is the pack's 0.11 plus the 0.28 that the November bench leads measured above a pack. Shorter, thicker leads
lower it. In the simulator, which has no guard, every one of these get-ups still stands.

## What to do

Cheapest first; none needs a part.

1. **First get-ups on the pack, at 12.0 V or more at rest, protection board in place.** Not on the bench supply, which is
   what #371 step 2 asks for now.
2. **Start from the front.** Go to the back once the front has run and the board stayed on.
3. **Read the servos' current and voltage registers** from that first flight record. They settle which model is right,
   and the pack path's real resistance.
4. Only if the board trips: stay with the front start, and decide then about the board.

## What was reproduced

- **The old motion's recorded figure: yes.** `current_budget_2026-12-18_refs.txt` has 10.92 / 5.40 A from the front and
  10.06 / 4.67 A from the back (upper / lower, nominal, no policy). Today's `main` gives 10.93 / 5.41 and 10.10 / 4.70.
- **That figure was the recording alone, on one body.** No bus current was on record for the old *student*. In the
  referee the bare recording reads a little higher (12.0 / 6.3 A front): servo spread, and the arms at the stiffness built.
- **The cards' stands: yes.** On D the kneeling student 32 and 32 of 32, the old one 26 front and 32 back, the bare
  kneeling recording 31 front and 32 back, as in the ledger.

## Assumptions

- The STS3250's 4.2 A stall is from retailers. The hip rolls carry little here.
- The pack path's 0.11 and 0.23 Ω are a budget, not a measurement. The sag in the simulator follows the lower model; the
  upper rows price it afterwards.
- Python referee, with its gentle 5 N pushes. The student was not run through the firmware here.
- Not counted: the logic and the Pi, about 1.4 A at the pack. They cross the protection board but not F1.

## Re-run

```bash
make plant-data
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1 SIM_WORKERS=6
K=robot_getup_x10k_kneel_z_s1_s128r24an3; O=robot_getup_x4k_s128r24an3     # in sim/runs, or --runs DIR
.venv/bin/python sim/getup_current.py --case kneel=$K --case kneel_ref=$K@getup_ref_v6ar_fwdk \
    --case old=$O --case old_ref=$O@getup_ref_v6ar_fwd --cells C,D,C_sag,D_meas --episodes 32      # 16 min
.venv/bin/python sim/getup_current.py --case kneel=$K --episodes 32 \
    --cells C@0.11/12.6,C@0.11/12.0,C@0.11/11.1,C@0.23/12.6,C@0.23/11.1,C@0.39/12.0,C@0.39/12.6    # 7 min
.venv/bin/python sim/getup_current.py --case kneel=$K --episodes 32 --cells D@0.11/12.6,D@0.11/12.0,D@0.39/12.0
.venv/bin/python sim/current_budget.py --trace refs --all-conds            # the 2026-12-18 record
```
