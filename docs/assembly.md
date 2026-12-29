# Assembly

How the robot goes together, written from the CAD in `cad/v6/`. **Nothing has
been built yet**: the first build (#79) will correct this guide.

**The figures** in each section are rendered from the CAD
(`cad/v6/render_steps_v6.py`; `make figures` renders them and copies them into
`docs/assembly/v6_*.png`): installed parts in their own colours, the part
going in orange, backed off along its insertion path, with a ghost at its
seat. They show the left leg and arm; the right side is built the same way.

On mira, render on the CPU (Mesa llvmpipe), never on the GPU the night
training owns, with all of these set:

```bash
export MUJOCO_GL=egl __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json \
  EGL_PLATFORM=surfaceless LIBGL_ALWAYS_SOFTWARE=1 CUDA_VISIBLE_DEVICES= JAX_PLATFORMS=cpu
```

A harmless `EGLError` traceback may print at exit. Check that `nvidia-smi
--query-compute-apps=pid,process_name --format=csv,noheader` lists no render.

**Other visual references:**

- **Fly-in filmstrips.** Every part flies in along its insertion path in
  `cad/v6/animate_v6.py`; the second row of each strip closes in on the parts
  that build is about:
  - [the robot](assembly/assembly_v6_flyin_arms_strip.png)
    (and the armless variant's [strip](assembly/assembly_v6_flyin_strip.png))

  `make movies` writes the movies, with their strips, to `build/v6/movies/`.
  The CPU recipe above renders them clean: the script sets `<statistic extent>` and
  the shadow-map size so llvmpipe does not speckle the floor's horizon (#80).
- **STEP models to open in FreeCAD:** `build/v6/step/assembly_v6_arms.step`
  (the robot, from `make assembly`) and the per-part STEPs beside it (from
  `make cad`; [cad/README.md](../cad/README.md)).

The fly-in is a feasibility check that builds the robot in place, bottom-up.
It is not the bench order; the figures and this text are. The differences:

- **Legs and hip stack:** the strip builds each leg up from the foot under the
  pelvis; on the bench the leg is a subassembly offered up onto the hip-roll
  servo (§8).
- **Hip-roll servo:** the strip brings it in from the front; on the bench it
  goes up into its bay from below (§7g).
- **Hip-yaw bearings:** the strip lowers the housing and bearings onto the
  carriers' hubs; on the bench the housing goes up under the yaw cells first,
  and each carrier goes up through its bearing (§7e–7f).
- **Neck:** the strip lowers the girdle with its floor, then drops the neck
  servo in; on the bench the servo is screwed to the floor before the girdle
  goes on (§11a).

**Companion docs:**

- [Print list](../cad/PRINT_LIST.md) and [BOM](bom.md)
- [Wiring](wiring.md), [servo map and calibration](servo-map.md), and
  [bring-up](bringup.md)
- **Read [AGENTS.md](../AGENTS.md)'s bench-safety rules before any powered
  step.**

**Order at a glance:**

1. Prepare the servos (§2).
2. Build each leg from the foot up (§3–§6).
3. Screw the frame onto the pelvis, seat the yaw servos, screw on the battery
   tray, build the rest of the hip stack (§7), then hang the legs on it (§8).
4. Fit the boards, power lite, the switches and the deck (§9).
5. Put the pack in and close the rear door (§10).
6. Build the neck into the girdle on the bench, then fit the girdle,
   shoulders, arms and head (§11).
7. Cable it (§12), power it up and calibrate (§13), then test the play (§14).

---

## 1. The joint: the servo is the axle

Every servo carries its joint on **both** ends of its output:

- a driven metal **horn** on one face;
- a **free-spinning idler disc** on the other face.

Both are Ø19.2 discs with 4 × M3 tapped on a Ø14 bolt circle. The case also has
mounting holes on both faces. They take **M2.5, not M3**. The rows sit 8.30 and
29.00 mm behind the axis on the horn face, and 8.30 and 32.75 mm on the idler
face, at ±10.25 mm across the width. So two printed parts meet at every servo:

1. **The distal link forks onto the output.** One plate bolts to the horn and
   the other to the idler disc: a two-sided joint with no separate bearing.
   This link turns with the horn.
2. **The proximal link grips the case.** It uses six M2.5 × 8 flat-head
   self-tappers: four on the horn-side face and two on the idler face.
   - **The heads must sit flush** in their 90° countersinks. On the prototype,
     proud heads on the grip plates rode the sweeping fork arms and skewed the
     links.

[`assembly/joint_anatomy.svg`](assembly/joint_anatomy.svg) shows this
arrangement. **Its screw callouts are not the current ones; use the tables
below.**

**Rules at every joint:**

- **Horn side first**, with the servo at mechanical zero and the limb in the CAD
  standing pose. Then do the idler side.
- **The idler boss is a locator, not a seat.** The printed Ø20 boss inside the
  case's Ø25 recess has about 3 mm of radial clearance. Concentricity comes from
  the four screws, so snug the idler screws at zero and check runout before the
  final torque.
- **Thread-lock the M3 disc screws** with a medium-strength thread-locker, kept
  off the plastic. Loose horn screws cost the prototype its zeros.
- **Watch the idler threads.** The idler disc's moulded M3 threads carry the
  far-side bending load, so inspect them after the first hours of walking. If
  they wear, the upgrade is a shoulder bolt through the disc or a thin washer
  bearing under the arm.

### Disc screws: length by stack, no washers

The discs are tapped through a thin flange:

- **2.5 mm on the horn and 2.1 mm on the idler**, measured on the bench and
  confirmed by sectioning `cad/vendor/ST3215.step` (`HORN_THREAD`,
  `DISC_THREAD` in `cad/common/dimensions.py`);
- an M3 × 6 has **5.6 mm** of thread (measured).

A disc screw has to engage **at least 1.5 mm and no deeper than the flange**. A
longer screw bottoms out and jacks the joint apart instead of clamping it, so a
washer is never the fix. The length therefore follows the stack under the head:

| stack under the head | where | screw | engagement |
|---|---|---|---|
| 3.0 mm: a 3 mm plate straight on the **horn** | leg-link fork horn pads; ankle-link front tine; hip-yoke pitch horn arm; yaw carrier; forearm at the elbow horn | **M3 × 5** | ≈ 1.6–2.0 of 2.5 |
| 3.0 mm: a 3 mm plate straight on the **idler** | ankle-link rear tine | **M3 × 5** | ≈ 1.6–2.0 of 2.1 |
| 3.6 mm: plate + 0.6 mm locating boss, **idler** | leg-link fork idler pads; hip-yoke pitch idler; forearm at the elbow idler | **M3 × 6** | 2.0 of 2.1 |
| 4.0 mm: plate on a 1 mm boss, or the head's 4 mm base, **horn** | hip-yoke roll horn arm; upper arm at the shoulder horn; head | **M3 × 6** | ≈ 1.6 of 2.5 |
| 5.8 mm: the pad sunk 1.35 mm behind the carrier's bay wall, **idler** | hip-yoke roll idler | **M3 × 8** | 1.8 of 2.1 |

**What this table rests on:**

- The stacks come from each part's CAD. The part modules' `SCREWS()` lists
  take their lengths from the stack (`dimensions_v6.disc_screw`), and
  `cad/v6/check_assembly_v6.py` checks every disc screw's engagement against
  its flange (the `discscrew` rows of
  [cad_rom_check.txt](design-v6/cad_rom_check.txt)).
- The M3 × 5's thread length (taken as 4.6 mm, the same 0.4 mm short of
  nominal as the measured M3 × 6) is not measured. **Confirm on the first
  joint of each kind before torquing the rest.**

### Fasteners by step

The numbers are totals for the robot (both legs, both arms), from each module's
`SCREWS()`.

| step | fastener | total |
|---|---|---|
| §3 foot tabs and near-row bosses | M2.5 × 8 flat-head self-tap | 12 |
| §4 grip channels (4 leg links, 2 ankle links) | M2.5 × 8 flat | 36 |
| §5 ankle roll (ankle-link tines) | M3 × 5 | 16 |
| §5 ankle pitch, knee (leg-link forks) | M3 × 5 horn / M3 × 6 idler | 16 / 16 |
| §6 hip pitch (hip-yoke pitch clevis) | M3 × 5 horn / M3 × 6 idler | 8 / 8 |
| §7a frame onto the pelvis, down through its feet | M2.5 × 8 flat, self-tap | 2 |
| §7b yaw-servo stators | M2.5 × 5 flat | 8 |
| §7c battery tray: onto the pelvis / onto the bulkhead | M2.5 × 8 flat, self-tap | 4 / 2 |
| §7e bearing housing: into the tray / into the pelvis's front fin | M2.5 × 8 flat, self-tap | 4 / 1 |
| §7f carrier to the yaw horn | M3 × 5 | 8 |
| §7g hip-roll servo into the carrier bay | M2.5 × 8 flat | 16 |
| §8 hip roll (hip-yoke roll clevis) | M3 × 6 horn / M3 × 8 idler | 8 / 8 |
| §9a Pi (through its holes into the bulkhead's inserts) | M2.5 × 17 male-female standoff (6 mm male) | 4 |
| §9a General Driver onto the standoffs / front cover into the frame / into the pelvis | M2.5 × 6 pan, machine / M2.5 × 8 flat, self-tap / the same | 4 / 2 / 2 |
| §9b protection board's holder into the carrier | M2 × 6 self-tapping flat | 2 |
| §9b power lite and carrier into the frame | M2.5 × 12 pan, machine | 4 |
| §9c switch panel / deck into the frame | M2.5 × 8 flat, self-tap | 2 / 4 |
| §10 rear door | M3 knurled thumbscrew into an M3 heat-set insert | 1 |
| §10 pack strap | hook-and-loop, 20 mm | 1 |
| §11a neck floor to the tube / neck-servo stators | M2.5 × 8 flat | 4 / 4 |
| §11b girdle to deck | M2.5 × 8 flat | 10 |
| §11c shoulder cheeks to the pod lugs / shoulder servos through the cheeks | M2.5 × 8 flat | 8 / 8 |
| §11d shoulder horns | M3 × 6 | 8 |
| §11d elbow grips (upper arms) | M2.5 × 8 flat | 12 |
| §11d elbows (forearm forks) | M3 × 5 horn / M3 × 6 idler | 8 / 8 |
| §11e head to neck horn / head face / camera | M3 × 6 / M2.5 × 8 flat / M2 × 4 self-tap | 4 / 4 / 4 |

The torso has **8 M2.5 heat-set inserts** (Hanglife M2.5 × OD 3.5 × L 4.0),
for the boards only, and one M3 one for the rear door, listed in §7. A screw into
an insert is a **machine** screw. Every screw that joins the torso's printed parts
is an M2.5 × 8 self-tapping flat-head. Self-tappers go into printed pilots and
servo cases. The robot has no washers.

## 2. Servo prep (before any plastic)

1. **Incoming check** on every servo: weight, label and Model_Number
   ([bom.md §1](bom.md#1-servos)).
2. **IDs, one servo at a time.** Servos ship as ID 1, and two servos with the
   same ID do not enumerate. Assign each ID alone on the bus and label the
   case.
   - The ID map is [servo-map.md §2.1](servo-map.md#21-the-robot-the-map-as-assembled),
     drawn below. The leg IDs are the ones on the robot; the neck and arm IDs
     (13–17) are still a proposal (#77). The procedure is [bringup.md §2](bringup.md#2-servo-ids-and-gains).

   ![Front view of the robot with every joint marked: servo ID, joint name, bus port, STS3250s](img/servo_map.png)
3. **Centre each servo at 2048, then fit its horn** with the centre screw.
   - The horn seats on discrete splines, so a mechanical zero is never exact.
     Calibration (§13) records the residual offset.
   - Centring first keeps each joint's travel clear of the encoder's 0/4095
     wrap. On the prototype, a zero at 3273 capped a hip's backward pitch at
     +72°.
   - **The two hip-yaw servos and the two shoulder servos go in without their
     idler disc.** Nothing rides their idler side: the hip yaws' seats flat
     on the cell ceiling (§7b), the shoulders' against the girdle's inboard
     wall (§11c). Leave the disc off and keep it in the bag as a spare; the
     other 13 servos keep theirs.
4. **Gains.** On the four ankle-roll and knee STS3215s, write the
   position-loop P (register 21) and D (register 22) that the bench test (#73)
   settled. The hip rolls are STS3250s; their row in the table comes from the
   same bench. They are EEPROM registers: clear the lock flag (register 55)
   first.
   - **Do it with torque off. Every bus write is a motion command.**
   - Record the values per ID in servo-map.md.
   - A factory reset or a swapped spare comes back at P = 32.
5. **Orientation rules:**
   - **Legs are translations, not mirrors.** Leg links, ankle links, hip yokes
     and carriers are identical left and right, and every pitch-joint horn faces
     +Y (robot left) on both legs.
   - **Ankle-roll servos:** horn forward, cable end outboard.
   - **Hip-roll servos:** horn forward, cable end up.
   - **Yaw servos:** horn down. **Neck:** horn up.
   - **Feet and arms are mirror pairs.** The shoulder horns face outboard on
     both sides.

## 3. Feet ×2

![Ankle-roll servo into the foot](assembly/v6_01_foot_servo.png)

1. **Bond the silicone sole** to the foot plate's flat underside: 2 mm
   silicone rubber sheet cut to the plate's outline (130 × 84 mm, R14 corners;
   `sole_tpu_L/R`). Degrease the PETG first. Silicone needs a silicone-rubber
   adhesive, or CA over a polyolefin primer, unless the sheet is self-adhesive
   ([bom.md §7](bom.md)).
2. **Drop the ankle-roll servo into the cradle** from above.
   - Its output axis runs fore-aft, with the horn forward.
   - Its output end sits against the inboard end stop, and the cable end points
     outboard. The lead leaves through the notch in the rear rail.
3. **Screw the two retention tabs:** the front tab onto the horn-side case face,
   the rear tab onto the idler face. Each takes **2 × M2.5 × 8 flat-heads** into
   the far hole rows, driven from outside between the tab's two bracing fins.
4. **Screw the two near-row bosses:** the short bosses beside the discs, one
   on each case face, take **1 × M2.5 × 8 flat-head** each into the low hole of
   the row nearest the output end. The idler-side boss stands just short of
   the connector trench, so plug the lead in before the servo goes into the
   cradle.

## 4. Grip channels: ankle link, shin, thigh

- **Which link grips which servo:**
  - `ankle_link` grips the **ankle-pitch** servo;
  - the shin (`leg_link_v6`) grips the **knee** servo;
  - the thigh (the same part) grips the **hip-pitch** servo.
- **Slide the link on from the case's cable end.** The case enters the grip
  channel lengthwise, from below. Sliding a link on "from the front" instead
  drives the horn disc into the grip plate.
- **6 × M2.5 × 8 flat-heads** per link: 4 on the horn-side face (rows 8.30 and
  29.00) and 2 on the idler face (row 32.75). All heads flush.

![Ankle-pitch servo into the ankle link's grip channel](assembly/v6_02_ankle_link_grip.png)

## 5. Close the leg joints: fork onto horn and idler

Each fork closes on the next servo's two discs. Work horn first at zero, then
the idler, with thread-locker, and check runout.

| joint | fork | horn side | idler side |
|---|---|---|---|
| ankle roll | the `ankle_link`'s two tines, lowered onto the roll servo in the foot: front tine to the horn, rear tine to the idler | 4 × M3 × 5 | 4 × M3 × 5 |
| ankle pitch | the shin's lower fork onto the ankle-pitch servo in the ankle link: horn +Y, idler −Y | 4 × M3 × 5 | 4 × M3 × 6 |
| knee | the thigh's lower fork onto the knee servo in the shin | 4 × M3 × 5 | 4 × M3 × 6 |

![Ankle link onto the roll servo](assembly/v6_03_ankle_roll_fork.png)
![Shin onto the ankle-pitch servo](assembly/v6_04_shin_on_ankle.png)
![Thigh onto the knee servo](assembly/v6_05_thigh_on_knee.png)

## 6. Hip yoke onto the hip-pitch servo

- **Join the yoke.** Press `hip_yoke_glued_roll` onto `hip_yoke_glued_pitch`
  until both split prongs click under the pitch flange, pull them apart, glue
  the lap (CA or epoxy, faces lightly sanded, the whole ~1058 mm² wetted) and
  press them back together. Let it cure before any load: the lap carries the
  servo torque. There are no flange bolts or inserts.
- **Pitch clevis.** Lower the yoke's pitch clevis (`hip_yoke_glued_pitch`,
  the lower half) onto the hip-pitch servo in the thigh.
  - It straddles the servo's two discs: a horn arm on +Y (4 × M3 × 5) and an
    idler hub on −Y (4 × M3 × 6).
- **Roll clevis.** The upper half (`hip_yoke_glued_roll`) waits for §8.

The leg is now a subassembly from the hip yoke down to the foot.

![Hip yoke onto the hip-pitch servo](assembly/v6_06_hip_yoke.png)

## 7. Hip stack in the pelvis (×2)

The torso is three printed bodies screwed together, with no glue and no
supports: the **pelvis** (`pelvis_v9`: both yaw cells under one ceiling), the
**frame** (`frame_v9`: the bulkhead and the front bay's sides) and the
**battery tray** (`tray_v9`). The frame goes onto the pelvis first, then the
yaw servos go up into their cells, then the tray goes onto the pelvis's aft
wall. From §7d on, work with the torso upright on a stand, so that the leg
hangs below it later. Everything in the battery layer is done **before the
pack goes in** (§10).

*The robot on the bench still has the earlier torso (`torso_v8`, glued
together); this guide is for the torso that replaces it.*

**Screws.** Every screw that joins the torso's printed parts is an **M2.5 × 8
flat-head (90° countersunk) self-tapping screw**. Its head sits in a countersink
(Ø5.4 mouth over a Ø2.9 clearance hole). Its thread cuts into a Ø2.05 pilot,
6.3 mm deep, in the printed part behind (`PILOT_D`, `PILOT_DEPTH` in
`cad/v6/torso_v9.py`). There is no insert. Drive them by hand and stop when the
head seats in its countersink: a pilot in printed plastic strips if the screw is over-tightened.

**Heat-set inserts first.** Inserts are used only to mount the circuit boards and
for the rear door's thumbscrew. Press them in with the iron, flush with their
faces, before the parts meet. There are **8 M2.5 inserts** (Hanglife M2.5 ×
OD 3.5 × L 4.0: hole Ø3.2, 5.5 deep), all in `frame_v9`:

| part | inserts | for |
|---|---|---|
| frame | 4 / 4 | the Pi's standoffs, on the bulkhead's forward bosses (§9a) / power lite's carrier, aft of the bulkhead (§9b) |

The switch panel takes one more, an **M3 heat-set insert** (the project's kit
M3 × D4.6, pilot Ø4.1), for the rear door's thumbscrew (§10). The pilots are
sized for the Hanglife insert; **check them against the inserts in hand on
the first part** (`INS_D`, `INS_DEPTH` in `cad/v6/torso_v9.py`).

### The order, and what each screw needs

A driver reaches every screw at its step with a shaft 7 mm across, except the yaw
servos' eight stator screws, which need a slim one, 5 mm or less. CAD checks this
with a shaft 100 mm long run straight back out of each head against everything in
place at that step (`cad/v6/torso_screws_v9.py`).

![The order the torso goes together in: each step's screws and the way the driver comes](img/torso_v9_order.png)

| | step | goes on | screws | driver | has to come before |
|---|---|---|---|---|---|
| 1 | §7a | the frame down onto the pelvis | 2 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from above | the deck |
| 2 | §7b | the yaw servos up into their cells | 8 × M2.5 × 5 flat head, self-tapping | 5 mm shaft, from above | the Pi, the General Driver, the deck, the girdle |
| 3 | §7c | the battery tray onto the pelvis's aft wall | 6 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from aft | the pack, the rear door |
| 4 | §7e | the bearing housing up under the cells | 5 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from below | — |
| 5 | §9a | the Pi onto the bulkhead, then the General Driver onto the Pi | 4 × M2.5 × 17 standoffs (6 mm male) | 7 mm shaft, from the front | the General Driver, the front cover |
| 6 | §9a | the front cover | 4 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from the front | — |
| 7 | §9b | the protection board in its holder on the carrier (on the bench) | 2 × M2 × 6 flat head, self-tapping | from the carrier's forward face | the carrier going into the back bay |
| 8 | §9b | power lite and the carrier into the back bay | 4 × M2.5 × 12 pan head, machine | 7 mm shaft, from aft | the switch panel (its main switch), the pack, the rear door |
| 9 | §9c | the switch panel, its switches in it | 2 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from above | — |
| 10 | §9c | the deck | 4 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from above | the girdle |
| 11 | §9c | the side doors | 2 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from each side | — |
| 12 | §10 | the pack, then the rear door | 1 × M3 thumbscrew | by hand | — |
| 13 | §11b | the shoulder girdle onto the deck | 10 × M2.5 × 8 flat head, self-tapping | 7 mm shaft, from above | — |

To take a yaw servo out, the girdle, the deck and the Pi stack come off first.

### 7a. The frame down onto the pelvis

The frame goes on first: its feet are reached from above, before the boards.

1. **Set the frame on the pelvis's ceiling**, bulkhead aft, its feet on
   the ceiling.
2. **Drive 2 M2.5 × 8 self-tapping flat-heads down through the frame's feet** into
   the pelvis's pilots (x −5.6 mm, y ±21 mm). Do this before the deck goes on.

The frame's front end is held by the front cover (§9a). Until that is on, do
not lift the torso by the frame or load the arms.

![The frame down onto the pelvis](assembly/v6_07b_frame_on_pelvis.png)

### 7b. Yaw servos up into the cells

Each yaw servo is turned half round its axis from the earlier torso: its
**case is forward** of the axis, and its connector plugs come up through the
ceiling into the front bay.

1. **Offer the servo up into its cell from below** (the mouth has a 1.2 mm
   lead-in).
   - Output axis vertical, **horn down**, case length fore-aft, **case
     forward**, **no idler disc** (§2).
   - The idler-side case face goes up flat against the ceiling. Its four
     mounting holes are flush with the face, so the ceiling clamps them
     directly. The free-hub post (2.6 mm proud) passes into a hole in the
     ceiling, and the moulded back-cover platform (1.9 mm proud) into a
     window: the face should sit flat with no rocking.
2. **Drive 4 × M2.5 × 5 flat-heads down through the ceiling**, from the front
   bay (the deck and the front cover are not on yet), into the idler-face rows
   (8.30 and 32.75). A 5 mm screw takes 2.7 mm of the hole (its head sinks
   0.35 mm into the countersink), which the vendor STEP shows 3.0 deep;
   **check the hole depth on the first servo**, and use an × 6 only if it is
   at least 4.1 mm deep. These eight need a slim driver, shaft 5 mm or less, and
   must be driven before the Pi, the General Driver and the deck go on.
3. **The leads** plug into the connector trench on the idler face, from above
   through the slit in the ceiling (§12b).

![Yaw servo up into its cell](assembly/v6_07_yaw_servo.png)

### 7c. The battery tray onto the pelvis's aft wall

The tray is the pack's floor, front wall and sides. **Thread the strap
first**: a 20 mm hook-and-loop strap through both slots in the tray's front
wall and round the bar between them, its turn made in the window in the
pelvis's aft wall. Once the tray is screwed on, the strap cannot be threaded.

1. **Offer the tray to the pelvis's aft wall** from aft, its front wall
   against the wall, the strap through the window.
2. **Drive 6 M2.5 × 8 self-tapping flat-heads from inside the tray**, through its
   front wall: 4 into the pilots in the pelvis's aft wall, and 2 into the pilots
   in the bulkhead (y ±36 mm).

![The battery tray onto the pelvis](assembly/v6_07c_tray.png)

### 7d. The hip-yaw bearings into the housing (bench)

Each hip turns on a **6810-2RS** (nominal 50 × 65 × 7 mm, sealed, generic; the
ones in hand measure 50.0 × 65.0 × 7.0: [bom.md §5](bom.md#5-hip-yaw-bearing)). Its outer race sits
in a recess of the **bearing housing** (`yaw_bearing_housing`, one print for
both hips, Ø64.96, −0.04 mm) against a shoulder, which takes the leg's thrust.
Its inner race goes on the carrier's round hub (Ø50.08 as printed, +0.08 mm)
and sits on the **lip** under the hub (Ø52.3), which passes that thrust to it. The housing
is a separate print screwed under the pelvis and the tray because the yaw servo
goes up into its cell through the space the housing occupies. Background:
[study-yaw-bearing.md](design-v6/study-yaw-bearing.md) (option A).

1. **Measure the bearings and the printed seats first.** Both fits are inside
   the printer's error band and are fitted with **retaining compound** (Loctite
   641) on both seats. The carrier's hub is modelled 0.4 mm over
   (`YAW_BRG_BOSS_PRINT_ALLOW`), a value set by test prints. It then takes a
   clamp to press into the bearing (7f). If a clamp will not seat it, or it
   will not stay, correct that allowance and reprint.
2. **Press each bearing into its recess, pushing on the outer race only**,
   until it bottoms on the shoulder. The housing lies face down (the face that
   goes against the pelvis), recess mouth up.

![Both bearings pressed into the housing](assembly/v6_08_bearings_into_housing.png)

### 7e. Housing and bearings up under the yaw cells

1. **Offer the housing up from below**, square, recess mouths down, the yaw
   horns passing inside the shoulders, until its top face meets the pelvis and
   the tray.
2. **Drive 5 × M2.5 × 8 self-tapping flat-heads up**: four through the housing's
   rear bar into the pilots in the tray's floor, under the pack's ribs, and one
   through the bridge between the hips, on the centre line, into the pilot in the
   pelvis's front fin.

![Housing and bearings up under both yaw cells](assembly/v6_09_housing.png)

### 7f. Yaw carrier up through the bearing onto the yaw horn

The carrier's lip is wider than the bore, so the carrier goes into the bearing
from below and the bearing can never go on over it.

1. **Compound on the hub**, then **push the carrier up through the bearing**,
   horn plate first, roll bay opening downward, with the yaw servo at
   mechanical zero, until the **lip seats on the inner race**. The hub's top
   edge has a lead-in. The fit is tight: the printed hub takes a clamp. In
   this order the pressing force goes through the balls, so press slowly and
   squarely. Then turn the bearing: it should run smooth, not notchy.
2. **Check the horn plate against the horn disc** with the lip seated. If the
   plate stands off the horn, shim that gap rather than close it with the horn
   screws: they would pull the inner race up against the balls and the yaw
   servo's output shaft down.
3. **Square it before torquing**: a clocked carrier is a permanent yaw offset.
4. **Drive 4 × M3 × 5 up into the horn** through the bay ceiling, from inside
   the empty bay. Do this before the roll servo goes in.
5. **Turn the hip through ±45° by hand** before the compound sets: the carrier
   should turn on the bearing without touching the housing or the pelvis.

![Yaw carrier up through the bearing onto the yaw horn](assembly/v6_09a_yaw_carrier.png)

### 7g. Hip-roll servo up into the carrier bay

1. **Slide the servo up into the downward-open bay**, cable end first: output
   end down, horn forward.
   - The rear wall carries an idler seat with a detent channel for the case's
     moulded back-cover platform, so the servo should feel **snug against the
     rear wall** before any screw goes in. If it does not, check that the
     platform is running in the channel rather than sitting on top of it.
2. **Drive 8 × M2.5 × 8 flat-heads:** 4 through the front (horn) wall and 4
   through the rear (idler) wall, into the case. The carrier's 5 mm spacer
   keeps all eight below the bearing and the lip, so a driver reaches them with
   the housing on (to change a roll servo, take the leg off and these eight
   out; the carrier, bearing and housing stay).
3. **Plug the hip-roll servo's leads** in the trench on its idler face,
   through the window in the bay's rear wall, and route them outside the
   housing.

![Hip-roll servo up into the carrier's bay](assembly/v6_09b_hip_roll_servo.png)

- **Never heat-set a bearing into PETG.** PETG must reach about 230 °C to flow,
  and a 2RS bearing's seals and grease are good to roughly 100 °C.
- **The ring dimensions in the CAD are the bearings' measured ones** (bore
  50.0, OD 65.0, width 7.0, inner ring shoulder d1 54.6, outer ring shoulder
  D2 62.0 mm). The housing's shoulder (Ø62.6) bears on the outer ring face,
  0.3 mm outside the seal's edge (D2) and inside SKF's Da max of 63. A
  replacement bearing gets measured the same way, and its values go into
  `cad/v6/dimensions_v6.py`.

## 8. Legs onto the roll servos

Offer each leg up so that the hip yoke's roll clevis straddles its roll servo:

- **Front:** the roll horn arm (on a 1 mm boss) bolts to the roll horn with
  **4 × M3 × 6**, at zero, with the leg hanging straight.
- **Rear:** the idler arm's long boss reaches through the slot in the carrier's
  rear wall to the idler disc, and takes **4 × M3 × 8**.
  - The heads land in a pad sunk 1.35 mm into the arm's outer face. That sink
    is what brings the screws into thread, so do not fill or file it.
  - Snug at zero, then check runout.

![The leg offered up onto the roll servo](assembly/v6_10_leg_to_hip.png)

## 9. Torso electronics

The torso has two bays either side of the **bulkhead**. The **front bay**
(computer bay) holds the Pi and the General Driver, stacked on the bulkhead's
forward face; the **back bay** holds power lite, on a **carrier**, standing
above the pack and facing aft toward the rear door.

![The Pi and the General Driver: which way up, and which edge faces where](img/torso_v9_boards.png)

*Read the figure before fitting a board; the General Driver is turned half
round in its own plane from the earlier torso, so its IMU axes are too (see
Open).*

### 9a. Raspberry Pi 4B and General Driver, from the front

The leg leads and the General Driver's data lead (§12b, step 1) are laid in
the front bay's floor first. Then the stack goes in from the front, with the
front cover off.

- **Pi:** on the bulkhead's four bosses (the Pi's solder side 9 mm off the
  bulkhead), parts facing forward, its 40-pin header along its **top** edge.
  Its USB and Ethernet end faces the robot's left (+y), its microSD the right
  (−y); its bottom edge (USB-C, HDMI, camera ribbon, audio jack) is down, the
  jack pointing into the space between the yaw cells. Fit its low-profile
  heatsink first.
- **Four M2.5 × 17 male-female standoffs** (6 mm male thread) go through the
  Pi's holes into the bosses' inserts.
- **General Driver:** plugs onto the Pi's header as a HAT, **17 mm** off the
  Pi's parts face (`HAT_GAP`: the board's side plugs pass over the Pi's
  16 mm jacks), parts facing forward. Its bus edge (H5, H6) is **down**, its
  service edge (H1 power in, two USB-C) toward the robot's left, its ESP32
  toward the right. Its tab with the spare 40-pin socket stands up, the
  socket's mouth aft, with room for a plug. Fix it with 4 M2.5 × 6 pan-heads into
  the standoffs.
- **Camera ribbon:** connect it at the Pi's bottom edge and loop it up the
  front of the stack to the slot in the deck (§11b).
- **No servo lead plugs into the General Driver except one.** The servos plug
  into power lite's J4–J7 (§12). The General Driver's **H5** takes one stock
  lead, to power lite's J8 (the servo data line); **H6 is not used**. Its
  **H1** (the power inlet) takes power lite's J3 lead, which also feeds the Pi
  through the board's buck and the INA219 (§12). **Never power the Pi from its
  own USB-C while it is on the General Driver.**
- **The IMU is the board's onboard QMI8658C.** Its axes are fixed by this
  mounting, and the firmware's `imu::Mount` has to be set for it as part of
  the 17-joint port (#81, Open).
- **The front cover:** set it on the front bay and drive **4 M2.5 × 8 self-tapping flat-heads**:
  one in the middle of each side edge into the frame, two through its lower
  edge (y ±21 mm) into the pelvis's front wall. The lower two hold the frame's
  front end down: never drive the arms with the cover off. The two side windows take **doors, one screw
  each**: the microSD door on the robot's right (`sd_door_v9`), the USB and
  Ethernet door on the left (`usb_door_v9`). They go on after the cover and
  the deck (§9c).

![The Pi and the General Driver onto the bulkhead from the front, then the front cover](assembly/v6_11_boards.png)

### 9b. Protection board, power lite and the carrier, from the rear

Power lite ([pcb/power-lite](../pcb/power-lite/README.md)) stands on the
**carrier** (`bms_carrier_v9`), a plate the size of power lite, between it and
the bulkhead. Power lite's solder joints face the carrier, so it sits on 3 mm
spacers on the carrier's aft face (the 3 mm is assumed: **check it on the
board**). The pack's **protection board** (a BatterySpace PCB-LI3S10A, 60 ×
34 mm: [power lite's README](../pcb/power-lite/README.md#how-power-flows)) is
on the carrier's **forward** face, back to back with power lite.

**Before this step, the board comes already bench-checked, with its servo
headers checked.** Do power lite's bring-up Part 2 and bench check, and the P4
meter check on J4–J8
([bringup.md](../pcb/power-lite/bringup.md#41-p4-the-servo-headers-before-any-servo)),
on the bench first. **J4–J8 must have their bevelled corner at pin 1, the
square pad.** The first board built had them turned 180° the other way (the
files are fixed, #342, #344); its five headers have to be turned before any
servo is plugged in (rework: power lite's
[assembly guide](../pcb/power-lite/assembly.md#rework-j4j8-seated-with-the-bevel-at-pin-3)).
Whether that board has been reworked is **(check on first fit, #207)**.

1. **The protection board into its holder, on the bench.** Lay the board on
   the carrier's forward face, parts forward, bare face on the carrier, 60 mm
   across. Set the **holder** (`bms_holder_v9`) over it: a frame whose lips
   reach over the board's bare edge spans only (its parts come within 0.3 mm
   of its edges elsewhere). Drive **2 M2 × 6 self-tapping flat-heads**,
   countersunk in the holder, into the 1.6 mm pilots in the carrier. Do this
   **before the carrier goes in**.
2. **Wire it to power lite**, on the bench, by power lite's
   [assembly guide](../pcb/power-lite/assembly.md), step 13. The BMS's B−
   and P− and its 14 AWG leads are soldered flat to its pads, and the CAD
   leaves 6 mm between the carrier's forward face and the bulkhead for the
   board and these leads.
   - **Wire the taps by voltage.** W3, W4 and W5 go to the BMS's B2, B3 and
     B4; the P+ pad does not exist (the board takes the pack's + straight from
     J1). Meter each tap against B− first.
   - Its **activation button** (a link from B− to P− through 470 Ω, about a
     second) goes in the switch panel (§9c): see
     [power lite's README](../pcb/power-lite/README.md#how-power-flows). The
     board comes up off at every pack plug-in.
3. **Power lite onto the carrier's aft face**, J3's edge up, J4–J8 on the
   robot's-left (+y) edge, J1 (the pack's XT60) on the robot's-right (−y)
   edge, parts facing aft. **One M2.5 × 12 at each of power lite's four
   corners** goes through power lite and its spacer and the carrier into an
   M2.5 insert in the frame: drive them in step 4, not now.
4. **The carrier into the back bay**, from aft, with the **pack still out**:
   power lite aft, the protection board forward, the leads round the
   carrier's edge, the carrier against the bulkhead's inserts. Drive the
   **4 × M2.5 × 12**, before the switch panel goes on: its left boss is close
   over the upper left screw's driver.

![The protection board on the carrier, power lite on it, into the back bay](assembly/v6_11b_power_bay.png)

**What is reached how**, with the rear door off:

- **F1/F2**, the fuses, pull straight out aft. Grip their wide faces, or use a
  MINI fuse puller.
- **J1**, the pack's XT60, is on power lite's −y edge: the plug pulls off
  **sideways**. **J2**, the balance plug's socket, takes the pack's own balance
  plug, with no extension lead.
- **J4–J8**, the servo headers, are on the board's +y edge, and J3, J11 and J12
  along its top edge. **J4–J8 are keyed like the General Driver's H5** (§12):
  a stock lead only goes in one way round, and that way is right only if the
  header's bevelled corner is at pin 1.
- The board's wiring is power lite's ([README](../pcb/power-lite/README.md),
  [harness.md](../pcb/power-lite/harness.md)); its leads to the servos, the
  General Driver and the switches are §12. The sim current budget is in
  [wiring.md](wiring.md#current-measured-budget-issue-77); the bench current
  figure, with a watt meter on the pack lead, is still owed (#77).

### 9c. Switches, the switch panel, the deck and the side doors

The **switch panel** (`switch_panel_v9`) is a flat plate at deck level, aft of
the deck, with all three switches in one row facing up, along y:

| switch | y | notes |
|---|---|---|
| main switch (20 A toggle, screw terminals) | −21.4 (the robot's right) | **spade connectors** on its terminals |
| activation button (RadioShack 275-1549) | +12.6 | 6.5 mm hole; its bushing reads as M6, **to measure** |
| E-stop (E-Switch 100SP1T1B1M1QEH, solder lugs) | +43.4 (the robot's left) | lever OUT (+y) is RUN, pushed IN (−y) is STOP |

1. **Fit the switches into the panel** and wire them on the bench: the main
   switch to power lite's W6/W7 (14 AWG), the E-stop's lugs 2 (common) and 3
   to J11, the activation button with its 470 Ω across the protection
   board's B− and P−
   ([power lite's assembly guide](../pcb/power-lite/assembly.md)). The
   levers' throw and finger room are checked in CAD
   (`torso_v9.check`: a fingertip each side of each lever).
2. **The panel onto the frame**, behind the deck, with its leads going down
   into the back bay: **2 M2.5 × 8 self-tapping flat-heads** down into the frame's
   pilots (x −47.2, y ±57.5 mm). It takes the rear door's M3 insert in a boss under its aft edge,
   centred (§10).
3. **The deck** (`roof_v9`) onto the frame: a 2.6 mm plate with rails under
   the girdle's ten pilots, an aperture the neck floor hangs through, and a
   slot at the front for the camera ribbon. **4 M2.5 × 8 self-tapping
   flat-heads** down into the frame's pilots (x −6.5 and +33.0, y ±49 and
   ±57.5 mm). Lead the camera
   ribbon up its slot first.
4. **The side doors**: the microSD door in the robot's right side, the USB and
   Ethernet door in the left. Hook the lip at the middle of the door's top edge behind
   the wall, swing the door flush, and drive **1 M2.5 × 8 self-tapping
   flat-head** through the middle of its bottom edge into the frame's ear.

![The switch panel and the deck onto the frame; the side doors](assembly/v6_11c_deck.png)

**Turning the board off:** E-stop to STOP first, so K1 drops the servo rail,
**then** the main switch (§12c).

## 10. The pack and the rear door

The pack goes in and out from the rear, through the one **rear door**
(`rear_door_v9`): a hook 79 mm wide along its bottom edge drops behind a 5.5 mm curb on the tray's floor,
and one centred M3 thumbscrew holds its top. The door covers the pack, both of
its plugs, power lite and the switches' wiring, and reaches up behind the
switches to the girdle.

1. **Finish everything in the back bay first:** the servo leads (§12), the
   protection board, power lite and the switches (§9).
2. **Slide the pack in from aft**, on edge, lead end toward −y, onto the tray's
   ribs behind the yaw cells. It is the OVONIC 3S 4200 mAh, 96 × 44.5 × 25.5 mm
   (the listing's size: **measure the pack on arrival**).
3. **Strap it:** close the strap over the pack and press the hook-and-loop.
4. **Plug it in:** the balance plug into **J2**, then the XT60 onto **J1**
   from the side (−y). Switch off and E-stop at STOP before the XT60 goes on.
5. **Close the door:** its lip down through the slot in the tray's floor, then
   its top swung in against the switch panel, then the M3 thumbscrew (a knurled head, assumed Ø12 × 8: **measure on arrival**)
   into the panel's insert.

![The pack in from the rear, strapped, then the rear door](assembly/v6_12_pack.png)

**Changing the pack** leaves the girdle on:

1. **Switch off**, E-stop to STOP first.
2. **Undo the thumbscrew**, tip the door's top out, lift it off the lip and
   draw it aft.
3. **Pull the XT60 off J1** sideways, and the balance plug off J2.
4. **Undo the strap** and draw the pack straight aft.
5. Fit the new one as steps 2–5 above.

## 11. Girdle, neck, shoulders, arms, head

The bench order, girdle first. The neck floor hangs down through the deck's
aperture, so the neck is built into the girdle before the girdle goes onto the
robot.

### 11a. Neck into the girdle (on the bench)

1. **Neck floor into the tube.** Offer `neck_floor` up into the bottom of the
   girdle's neck tube, pads up, and drive **4 × M2.5 × 8 flat-heads** up
   through its lugs into the four bosses on the tube's side walls.

   ![Neck floor up into the girdle's tube](assembly/v6_13_neck_floor.png)

2. **Plug the neck servo's leads first.** The bus ports face down, in the
   connector trench on the idler face. The floor has a window under the trench
   that runs out toward the robot's left (+Y) as a tunnel under the floor's
   edge rail: the plugs sit in the window, and the leads are laid into the
   tunnel from below and leave sideways at floor level.
3. **Drop the neck servo into the tube from above**, horn up, case length
   fore-aft with the cable end aft. Its idler face lands on the floor's four
   pads; the turning idler disc and hub clear the floor by 0.6 mm.
4. **Drive 4 × M2.5 × 8 flat-heads up through the floor and the pads** into
   the idler-face rows (8.30 and 32.75). The heads seat in 1 mm counterbores,
   so each screw bites 4 mm into the case.

   ![Neck servo down into the tube](assembly/v6_14_neck_servo.png)

### 11b. Girdle onto the deck

- **Lower the girdle onto the deck** (`roof_v9`), the neck floor passing down
  through the deck's aperture. Lead the neck's and the shoulders' leads up the
  aperture beside the neck tube (§12b), and the camera ribbon up the slot at
  the deck's front.
- **Screw it down with 10 × M2.5 × 8 flat-heads** from above into the ten
  pilots in the deck's two edge rails (x −27, −18, −9, 0, +6 mm at y ±57 mm).
  The rail pilots are clear of the pods, so the shoulder servos can go in
  before or after.

![The girdle lowered onto the deck](assembly/v6_15_girdle.png)

### 11c. Shoulder servos and cheeks

Each pod's outboard wall is a separate print, the **cheek**
(`shoulder_cheek_v6`, the same part for both pods). The servo cannot drop in from above: its
output boss and horn-side rib (outboard), and its back-cover platform and
free-hub post (inboard), all stand proud along the shoulder axis into
pockets in the pod's walls. So the servo goes in along that axis, from
outboard, with the cheek off.

1. **Plug its leads first.** They rise from the connector trench on the idler
   face and leave up through the open-topped notch in the pod's inboard wall.
   One of them is the shoulder-to-elbow lead (about 380 mm, [wiring.md](wiring.md#per-hop-lead-lengths-from-the-v6-cad-arms1)): run it aft
   inside the girdle and out through the square opening in the aft tie beside
   the pod (its print support cleared out), plug first, and leave it hanging
   behind the pod for the arm.
2. **Push the servo in along the shoulder axis from outboard**, **no idler
   disc** (§2): case length fore-aft with the cable end aft, width vertical,
   horn outboard. Rest it on the pod's floor, between the end walls, and slide
   it inboard. The free-hub post enters its hole, the platform its detent, and
   the leads slide into the notch. Stop when the idler face meets the four
   crush pads on the inboard wall.

   ![Shoulder servos in from outboard](assembly/v6_16_shoulder_servos.png)

3. **Put the cheek on along the same axis.** Thread its large hole over the
   output boss and drop it into the rebate between the two end lugs' rims,
   onto the floor's ledge, countersinks outboard and its rib pocket against the
   case's horn-side rib. Both cheeks are the same part: it is symmetric top to
   bottom about the shoulder axis, so either way up fits.
4. **Drive the 4 corner screws** (M2.5 × 8 flat-heads, from outboard, into
   the end lugs). They push the case the last 0.25 mm home onto the crush
   pads, so it ends up clamped between the inboard wall and the cheek.
5. **Drive the 4 case screws** (M2.5 × 8 flat-heads) through the cheek into
   the horn-side case face, from outboard. The inboard face sits 1.24 mm off
   the torso's skin, where no driver fits.

   ![Cheeks on over the boss](assembly/v6_16b_shoulder_cheeks.png)

To take a shoulder servo out, remove the arm (§11d) first. The cheek comes
off outboard, and then the servo slides out the way it went in.

### 11d. Arms (a mirror pair)

Each arm link carries its side, **L** or **R**, on its outboard rail: the
letter faces out and reads upright with the arm hanging.

![The four arm links from outboard as they hang, left pair then right pair, over a close-up of each letter](img/arm_side_labels.png)

1. **Glue the head insert into the upper arm first**, on the bench
   (`arm_head_insert_v6`, a mirror pair: the right one for an arm is the one
   whose lip lands on the horn plate). Lower it into the head's U from above,
   lip toward the horn plate, until the lip sits on the horn plate's front and
   top edges. Apply CA or epoxy on both flanges' inner faces, the web and the
   end wall. It closes the U's open front and top,
   which otherwise leave the horn plate free on two edges, so the arm wobbles
   (#199). The access bore stays open, so the disc screws still go in after.
2. **Upper arm onto the shoulder horn.** Offer it straight in along the joint
   axis, with the shoulder at zero (arm hanging). It is a single-sided horn
   joint.
   - **4 × M3 × 6** (the horn plate sits on a 1 mm seating boss: a 4.0 mm
     stack), driven through the access bore in the arm's outboard face.

   ![Upper arm onto the shoulder horn](assembly/v6_17_upper_arm.png)

3. **Elbow servo into the upper arm.** Slide it into the grip channel at the
   upper arm's lower end from the front, output end down, horn outboard, so the
   case runs up the arm. **6 × M2.5 × 8 flat-heads**: four from outboard, two
   from inboard. Plug the shoulder-to-elbow lead in first and take it out
   through the web window just above the case. Its other end comes from the
   slot in the girdle's aft tie, round the pod's aft lug, and down the back
   of the upper arm's web.

   ![Elbow servo into the upper arm](assembly/v6_18_elbow_servo.png)

4. **Forearm onto the elbow servo.** Lift it up so its fork tines pass either
   side of the servo's output end onto the two discs, with the elbow straight:
   - horn side **4 × M3 × 5**;
   - idler side **4 × M3 × 6**.

   ![Forearm onto the elbow servo](assembly/v6_19_forearm.png)

### 11e. Head and camera

1. **Camera onto the face.** Fit the Camera Module 3 to the four M2 bosses on
   the inside of `head_face` (4 × M2 × 4 self-taps), lens through the aperture.
2. **Route the camera cable** through the slot in the head's base beside the
   neck axis. Leave a slack loop for ±90° of yaw.
3. **Shell onto the neck horn.** Seat `head_shell` on the neck horn with the
   neck at zero and the head facing forward. Drive **4 × M3 × 6** through the
   4 mm base plate, from inside the open shell.
4. **Close the face** with **4 × M2.5 × 8 flat-heads**.

![Head onto the neck horn](assembly/v6_20_head.png)

![The robot as drawn](assembly/v6_21_complete.png)

## 12. Cabling

**The harness is drawn in [wiring-general-driver.svg](wiring-general-driver.svg)**
(power lite and its four servo branches, #77); every connector, pin and check
is in power lite's [harness.md](../pcb/power-lite/harness.md). Power lite is
in the back bay, behind the bulkhead (§9b); the General Driver and the Pi are
in the front bay (§9a). Every servo plugs into power lite, not into the
General Driver.

What is settled and what is not:

- The leg IDs are as assembled; the neck and arm IDs (13–17) are still a
  proposal until the neck and arms are fitted
  ([servo-map.md §2.1](servo-map.md#21-the-robot-the-map-as-assembled)).
- The per-hop lead lengths are measured from the CAD
  ([wiring.md](wiring.md#per-hop-lead-lengths-from-the-v6-cad-arms1)). The
  hops from J4–J7 and J8 are routed in CAD (`torso_v9.lead_routes`), each
  checked against every torso part with a 3 mm rod. Nothing has been
  assembled, so no route has been tried by hand.
- The current budget is a sim figure
  ([wiring.md](wiring.md#current-measured-budget-issue-77)); the bench number
  with a watt meter on the pack lead is still owed.

### 12a. Which lead goes where

Do these with the **pack out, the fuses out and the main switch off**. The
leads are made as in power lite's
[assembly guide](../pcb/power-lite/assembly.md#make-the-leads).

| from | to | lead | length (CAD route) |
|---|---|---|---|
| pack XT60 | **J1**, the XT60 on the board's −y edge | the pack's own lead, no extension | the pack's own |
| pack balance plug | **J2** | the pack's own balance plug | the pack's own |
| **J3** | the General Driver's **H1** (power inlet) | XHP-2 to XHP-2, 22 AWG, pin 1 to pin 1 | not routed **(check on first fit, #207)** |
| **J4** | servo **10**, the right hip yaw: the right leg's chain, 10, 52, 6, 7, 8, 11 | **200 mm** servo lead | 195 mm: **5 mm to spare** |
| **J5** | servo **13**, the neck: the right upper chain, 13, 14, 15 | 200 mm servo lead | 148 mm |
| **J6** | servo **9**, the left hip yaw: the left leg's chain, 9, 51, 2, 3, 4, 12 | stock 150 mm servo lead | 122 mm |
| **J7** | servo **16**, the left shoulder: the left upper chain, 16, 17 | 200 mm servo lead | 160 mm |
| **J8** | the General Driver's **H5**, the servo data line | a lead **longer than 200 mm** | 216 mm |
| **J11** | the E-stop's lugs 2 (common) and 3 (§9c) | PHR-2, 24–26 AWG | not routed **(check on first fit, #207)** |
| **J12** | the General Driver's P3, H3 and H2 (below) | PHR-8, 24–26 AWG, pins 2, 3, 5 and 6 only | not routed **(check on first fit, #207)** |
| **W1, W2, W3–W5, W6/W7** | the protection board and the main switch (§9b, §9c) | soldered | §9b, §9c |

**Which leads are long** (the table is
[wiring.md](wiring.md#per-hop-lead-lengths-from-the-v6-cad-arms1)):

- **Longer than the stock 150 mm:** J4 to the right hip yaw (195 mm), J7 to the
  left shoulder (160 mm), J8 to H5 (216 mm), and each shoulder to elbow hop
  (335 mm with its fold loop). J5 to the neck (148 mm) leaves 2 mm: use a
  200 mm lead.
- **Longer than 200 mm:** the J8 to H5 data lead (216 mm) and both shoulder to
  elbow leads (about 380 mm to buy; §12d). The 200 mm servo leads on hand fit
  every other run.
- Neck to right shoulder (94 mm) and J6 to the left hip yaw (122 mm) ride the
  stock lead.

**Beyond J4–J7, each chain is a daisy chain of stock leads**, case to case: each
servo has two paralleled ports. A branch's first lead carries the whole chain's
current ([wiring.md](wiring.md#servo-bus)).

**J4–J8 orientation (read this before plugging in a servo).**

- **A header turned the wrong way round puts the data wire on ground.** The
  General Driver's H5 has its D (data) pin at its bevelled corner, and a stock
  lead joins the two housings' bevelled corners. So on J4–J8 the **bevelled
  corner must be at pin 1**, the square pad: the header's lower end, on the side
  toward the middle of the board, as the silkscreen outline shows
  ([harness.md](../pcb/power-lite/harness.md#j4j8-servo-branches-and-the-data-line)).
- **The first board built had all five turned 180° the other way** (#342). With
  a stock lead from H5 to J8 the whole bus read as shorted to ground (`scan`
  found nothing), and the servos on J4 and J6 ran with no proper ground. The
  board files are fixed (#344); a board made from them is right. **A board built
  before that has to have J4–J8 desoldered and turned** (the rework is in power
  lite's [assembly guide](../pcb/power-lite/assembly.md#rework-j4j8-seated-with-the-bevel-at-pin-3)).
  Do not swap the contacts in the leads instead: that leaves non-standard leads.
- **Meter it, with no servo connected:** check P4, the steps in
  [bringup.md §4.1](../pcb/power-lite/bringup.md#41-p4-the-servo-headers-before-any-servo).
  Look at each header's bevel first, then check pin 1 of J4–J7 to J8's pin 1
  (0 Ω) and to ground and SERVO+ (open), then a stock lead from H5.
  Whether the fitted board has passed this is **(check on first fit, #207)**.

### 12b. In order

1. **The servo leads first, before the Pi stack (§9a) and the pack.** Lay
   each lead from its servo end, and leave the board end free until power lite
   is in (§9b).
   - **Leg leads (J4, J6) and the data lead (J8):** plug the servo end into the
     yaw servo's connector trench, from above through the slit in the cell's
     ceiling. The lead runs along the front bay's floor and **aft through the
     port** in the bulkhead and the tray's wall, beside the pack's +y end, then
     up that end to the header. J8's runs the same way, to the General Driver's
     H5 along the front bay's floor.
   - **Neck lead (J5):** from its header over power lite's top edge, down the
     gap between the carrier and the bulkhead, and up through the neck floor's window to the neck
     servo. Plug its neck end in as the neck is built (§11a).
   - **Shoulder leads (J7, and the neck to the right shoulder):** over power
     lite's top edge and down the gap between the carrier and the bulkhead, then up the deck's
     aperture beside the neck tube and over the girdle to each pod's notch.
   - **Wire passes:** the bulkhead has a pass either side of the carrier and
     three over it (§12d).
   - **Roll servos:** their ports face rearward through the carrier's
     rear-wall window.
2. **Power lite's end of each servo lead:** plug it into J4 to J7 as the table
   says, **after** the P4 meter check (§12a). Each stock lead's housing
   goes on one way.
3. **J8 to the General Driver's H5:** one lead of at least 216 mm, from J8 to
   H5 (the General Driver's bus edge faces down). Only data matters on it: J8's middle
   pin is not connected on purpose. H6 stays empty.
4. **J3 to the General Driver's H1.** Before the first plug-in, meter H1:
   it is silkscreened "− +", and **pin 1 must be +** (harness check P3, through
   to the AO4407). Plug the XHP-2 lead pin 1 to pin 1.
   - **The General Driver's slide switch SW1 must be on**, or the Pi gets no
     power.
   - **This lead also lets the INA219 read the pack.** Without it the INA219
     reads under 6 V, which the firmware takes as no reading, and the pack
     guard falls back to the servos' own voltage reading.
   - **Nothing else feeds the Pi.** Do not plug a USB-C supply into it.
   - **F2** (3 A) is in this lead's path: a short on it can blow it. Keep
     spares.
5. **J12 to the General Driver.** Pin 2 `SERVO_EN` to P3 pin 4 (IO16), pin 3
   GND to P3 pin 3, pin 5 `RAIL_V` to H3 pin 4 (GPIO34), pin 6 `ESTOP_N` to H2
   pin 1 (IO4). The figure in
   [harness.md](../pcb/power-lite/harness.md#j12-control-to-the-esp32) draws where
   each lands. P3 and H2 take 2.54 mm Dupont housings; H3 takes a PHR-6 with one
   contact in position 4. **The landing pins are drawn on Waveshare's photo and
   not yet checked on the General Driver in hand (check on first fit, #207).**
   An unplugged J12 reads as an E-stop, so the rail never closes.
6. **The E-stop and the main switch** (§9c): J11's PHR-2 lead to the E-stop,
   and the main switch's leads to W6/W7. Check with the meter that the E-stop's
   two wires read 0 Ω in RUN (lever OUT, toward +y) and open in STOP.
7. **The pack's lead** into J1, last, and its balance plug into J2 (§10). The
   pack goes in after the board is checked, not before.

### 12c. Before first power

Checks, with the fuses out and the pack out. The step-by-step procedure, with
the expected readings, is power lite's
[bringup.md](../pcb/power-lite/bringup.md) and the README's
[bench check with the ESP32](../pcb/power-lite/README.md#the-bench-check-with-the-esp32);
do not redo it from here.

1. **Polarity and orientation** (harness.md, "Checks before the first
   connection"):
   - **P1**: the pack's XT60 is female, with + on the housing's straight side.
     A reversed J1 reverses the whole board.
   - **P2**: meter the pack's balance plug from the pin-1 side: 0, about 3.7,
     7.4 and 11.1 V.
   - **P3**: the General Driver's H1 pin 1 is +.
   - **P4**: J4–J8 are keyed as H5 (above).
2. **Fuses:** a **15 A** blade in F1 (the upper holder, the servo rail) and a
   **3 A** blade in F2 (the lower one, the logic and the Pi). Fit them last,
   when the checks pass.
3. **The protection board** is wired by voltage (§9b), and it has no P+ pad.
4. **The switches:** the E-stop at STOP and the main switch off when the pack
   goes in; the protection board is off until the activation button is pressed. **Switch off in the other order too**: E-stop to STOP first, so
   K1 drops the servo rail, **then** the main switch. The main switch has no DC
   rating for breaking a load; it should break only the logic's current.
5. **K1** (the relay) closes only when the E-stop is at RUN **and** the
   ESP32 drives `SERVO_EN` high; until then the rail is off. Pressing the
   E-stop opens it without the firmware. The firmware's arming and its stuck-rail
   check are in the README's "The firmware"; the robot runs its own image
   (`make firmware POWER_LITE=1`), not the default.
6. **What has not been done on this robot.** Power lite's bring-up Part 2 (the
   board on a lab supply, no pack) and the ESP32 bench check passed on the
   bench ([2026-11-20](design-v6/2026-11-20-power-lite-board-bench.md),
   [2026-11-21](design-v6/2026-11-21-power-lite-esp32-bench.md)). Parts 3 and 4
   (the pack on the board; the relay closing onto the real servos, ten times,
   with the protection board not tripping) wait on the servos; the relay's closing inrush is a simulation figure, 176–341 A for
   52–132 µs. **(check on first fit, #207)**
7. **After the first power-up with servos:** a full `scan`, and read every
   servo's status and voltage before any torque. Then read `stat`'s "last
   reset" with the pack and no USB: the ESP32 reset each time K1 closed with
   no USB attached, on the board with the swapped headers, and whether it still
   does is **(check on first fit, #342)**.

### 12d. What the CAD provides

- **Port beside the pack:** a notch in the tray's front wall and a matching
  opening in the bulkhead, beside the pack's +y end (y 49.6 to 56.8 mm), pass
  the leg and data leads between the bays.
- **Wire passes in the bulkhead:** one each side of the carrier (y −57 to −45
  and +48 to +57 mm), and three over the carrier's top, 21 mm wide each. The
  neck's and shoulders' leads use these, over power lite's top edge and down
  the gap between the carrier and the bulkhead.
- **Deck aperture beside the neck tube:** the neck's and shoulders' leads rise
  here; the girdle is open at it.
- **Camera ribbon slot:** at the deck's front. The ribbon leaves the Pi at its
  bottom edge, loops up the front of the stack and is about 124 mm to the deck:
  **a longer ribbon than the stock one is probably needed.**
- **Neck:** the leads leave the plugs through the neck floor's window, toward
  +Y, and rise through the deck aperture beside the tube.
- **Shoulder to elbow:** the lead rises out of the notch in the pod's inboard
  wall, runs aft inside the girdle and leaves through the slot in the aft
  tie's web beside the pod (square, 11 × 11 mm; the plug passes), then
  goes round the pod's aft lug and down the back of the upper arm's web to
  the window above the elbow servo's case (#198). **The stock 150 mm lead is
  too short for it: it is 312 mm of route plus a 23 mm fold loop, so buy
  about 380 mm leads and trim on the bench** (wiring.md). The drawing
  [wiring-general-driver.svg](wiring-general-driver.svg) still says about
  200 mm; wiring.md is the newer figure.

**Rules:**

- **Daisy-chain.** Each servo has two paralleled ports, so the bus hops from case
  to case. Each servo ships with a 150 mm lead; where a hop needs more, use an
  extension lead.
- **Leave a slack loop across every joint, sized at full flexion.**
  - That means knee 130°, hip pitch −120°, and the shoulder through its whole
    −90° … +200°: its lead crosses a joint that folds 290°.
  - Fold each joint to its limit before cinching the zip ties.
- **Strain relief for the arm leads is not designed yet.**

## 13. First power-up and zero calibration

**Before anything powered,** read AGENTS.md's bench-safety rules:

- any bus write is a motion command;
- opening the serial port reboots the board and eats the first command;
- check torque before a bench run;
- disarming does not lower the robot.

Bare board to first arm: [bringup.md](bringup.md).

**The compiled policy drives the v6 legs' 12 joints.** The firmware's
bus side carries all 17 servos: the bus map, calibration blob v4, and the gain
check at boot and before every arm. The 17-servo bench steps and a 17-joint
policy are open (#81, #86). The procedure:

1. **Zero.** Standing is angle zero for every joint.
   - Hold the robot in the CAD standing pose on a stand, then run `cal zero` and
     `cal save`. The zeros are stored in NVS.
   - The table lives in [servo-map.md](servo-map.md); update it and
     `firmware/main/asbuilt_cal.h` in the same commit.
   - **Re-zero after any mechanical work on a joint.** Tightening loose horn
     screws moved the prototype's zeros by up to 4.7°.
2. **Directions.** Verify every joint's sign against the simulation at low
   torque limit and slow speed before trusting any gait. A wrong knee sign
   drives the knee into hyperextension.
3. **Gains.** Read registers 21 and 22 back on every servo the table raises.
4. **Pack.** Land the robot by 3.5 V/cell (10.5 V).

## 14. Play test, per roll joint

Measure play on every roll joint (both hip rolls, both ankle rolls) on the
assembled robot, **before the first walk**. Do the knees and hip yaws too.

- **The requirement:** ≤ 3° per roll joint, with ≤ 1° as the target. At ≤ 1°, a
  3× gain is enough (DESIGN.md §4).
- **The method is tilt hysteresis.** The encoders sit on the shaft side of any
  slop, so they cannot see it; the IMU can.
  - With the robot standing, step one joint slowly out and back: 0.5° steps to
    ±4°, slow slew, 1 s settle.
  - Read the torso tilt from the IMU at each step. The dead band at reversal is
    the play.
- **Tools.** `tools/joint_sweep.py` runs this; its ID and zero table are the
  earlier prototype's and need porting. For hip yaw, `tools/yaw_probe.py` yaws both hips
  together and reads the pelvis's yaw from the gyro.
- **On the earlier prototype** this test found 2–3° at a hip roll.
- **If a joint is over the limit,** check the disc screws, the idler seating and
  the grip screws, then re-zero.

## Open

| item | where |
|---|---|
| ID map, harness, lead lengths, current budget | #77 |
| power lite on the robot: the J4–J8 rework on the built board (#342); the J3, J11 and J12 leads' routes and lengths; J12's landing pins on the General Driver; bring-up Parts 3 and 4; whether the protection board carries the get-up's 12 A (#371) | §9b, §12; #207, #342 |
| the torso as printed: the parts as now drawn have not been printed or assembled, so every fit, every lead route and the screw order is from the CAD only; the heat-set inserts' pilots against the inserts in hand; the heads of the screws bought (Ø4.7 flat, Ø5.0 × 2.1 pan assumed); the Ø2.05 pilots' fit on the M2.5 × 8 self-tappers (first print) | §7, §9 |
| the spacers' 3 mm under power lite (`PWRB_SOLDER_GAP`, assumed): check on the board | §9b |
| how the protection board's leads reach power lite's W pads round the carrier (the CAD keeps 6 mm for them) | §9b |
| the rear door's M3 thumbscrew head (assumed Ø12 × 8) and its insert | §10 |
| the activation button's bushing (reads as M6; the panel hole is 6.5 mm), the main switch's spade connectors and the E-stop's hardware | §9c |
| the J8 to H5 data lead: 216 mm, longer than the 200 mm leads on hand; the camera ribbon: about 124 mm to the deck, probably a longer ribbon than the stock one | §12 |
| the IMU's mounting rotation: the General Driver is turned half round in its plane from the earlier torso, so the IMU's axes flip; `imu::Mount` has to change when the robot is rebuilt on this torso | §9a; #81 |
| the pack's size (the listing's 96 × 44.5 × 25.5 mm) and its balance and XT60 leads' fit at power lite's J1 and J2 | §10 |
| 17-joint firmware: calibration, IMU mounting rotation, register-21 check | #81 |
