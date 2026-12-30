# Design

The current design of the robot: what it is, why each choice was made, what
has been validated and how, and what is still open. Dated records and the
evidence behind these numbers are in [docs/design-v6/](docs/design-v6/README.md);
the project's earlier history is in [docs/archive/](docs/archive/README.md).

**State:** the CAD is complete and passes its swept-ROM interference gate
(armless and with arms); the design passes simulation Gates A–D with the servo
set below. The servos are bought and the legs are built (12 leg servos and the
control board); a trained legs policy runs on the ESP32 and holds the robot
standing (§11). The pack, Pi, head, neck and arms are not yet on it.

![The robot as drawn (front 3/4, side, front)](docs/img/assembly_v6_arms.png)

## 1. Goal and requirements

A small 3D-printed biped that **walks by lifting one foot completely off the
ground**, gets itself up after a fall, and carries an onboard computer and a
head camera for navigation. Walking is driven by a learned policy on the
ESP32: standing, balance, stepping, turning and walking all come from it, with
no separate scripted gait or balance mode on the robot. Simulation proves first
that the body has the margins; safety (fall detection, stop, autohome) is one
module serving whatever drives the robot.

Each requirement traces to a measurement on the earlier prototype
(see [lessons learned](docs/archive/2026-09-13-lessons-learned-walking.md)):

| | requirement | how the design meets it |
|---|---|---|
| R1 | A **static single-foot stance** must exist, with margin | ankle roll: a 6th joint per leg (Gate A: 30 mm CoM margin on one foot) |
| R2 | Margins are proven on the body **before a policy is trusted** | Gates A–D in simulation (the open-loop gait is a design gate, not a gait the robot runs); the policy (Gate E) is trained in a simulation that reproduces what the robot has shown (#259) |
| R3 | The **roll chains must be stiff** | every roll joint double-supported (horn + idler); servo stiffness measured on the bench and on the legs (§4) |
| R4 | **Speed and torque margin** under load: ≥ 2× speed, ≥ 1.5× torque at 11.1 V | met at the design cadence (§8) |
| R5 | Contact realism made adversarial | every gate runs μ 0.3–1.0, full self-collision, free play on the rolls, and the deployed actuation chain |
| R6 | An onboard computer and camera | Raspberry Pi 4B in the torso, Camera Module 3 Wide in a head on a neck servo |
| R7 | Keep what is proven | hip yaw (decisive for turning in place), the "servo is the axle" leg link, the 50 Hz ESP32 control loop, the General Driver board, a 3S pack |
| R8 | Size may grow to ~45 cm and a bigger pack | deck top 516 mm, head top 611 mm |

## 2. The robot at a glance

| | |
|---|---|
| joints | **17**: per leg hip yaw, hip roll, hip pitch, knee, ankle pitch, ankle roll (12); neck yaw (1); per arm shoulder pitch, elbow (4) |
| servos | 15 × Feetech STS3215 (12 V, ST-3215-C018) and 2 × STS3250 at the hip rolls, all at the factory position-loop gains (§4) |
| height | deck top 516 mm, camera 585 mm, head top 611 mm |
| mass | ≈ 2.49 kg as drawn (§7) |
| controller | Waveshare General Driver for Robots (ESP32, onboard QMI8658C IMU), 1 Mbaud half-duplex servo bus |
| compute | Raspberry Pi 4B (vision, navigation), talking to the ESP32. What runs on it runs as `robot`, the Pi's no-login service account, never as a login account (`tw`, `claw`) |
| camera | Raspberry Pi Camera Module 3 Wide (102° HFOV) in the head, ±90° neck yaw |
| power | OVONIC 3S LiPo, 4200 mAh, 130C, XT60 (#107; 205 g weighed, listed 96 × 44.5 × 25.5 mm), protection board, inline fuse; #112 replaces these two with power lite (`pcb/power-lite/`), which the torso holds (§5.3); the Pi takes 5 V from the General Driver it carries as a HAT |
| structure | PETG prints, 2 mm silicone rubber soles; M2.5 flat-head self-tappers into printed pilots, M3 screws on the servo horns and idler discs |

![Front view of the robot with every joint marked: servo ID, joint name, bus port, STS3250s](docs/img/servo_map.png)

## 3. Kinematics

Frames: +X forward, +Y left, +Z up. Leg chain from the pelvis down: yaw → roll →
pitch → knee → ankle pitch → ankle roll.

| joint | axis | range as drawn | servo placement |
|---|---|---|---|
| hip yaw | Z | ±45° | in a cell of the pelvis, case forward of the axis, horn down; the yaw carrier (the whole leg) bolts to the horn |
| hip roll | X | ±55° swept (sim: 30° adduction, 45° abduction) | in the yaw carrier's bay, output forward |
| hip pitch | Y | −120° … +90° | at the thigh top, 50 mm below the roll axis, gripped by the leg link |
| knee | Y | 0 … 130° flexion | at the shin top; relief cuts on the leg link allow the deep flexion the get-up needs |
| ankle pitch | Y | ±40° | hangs in the ankle link's grip channel |
| ankle roll | X | ±25° | lies across the foot, output axis fore-aft; the ankle link forks onto its horn (front) and idler (rear) |
| neck yaw | Z | ±90° | stands on the deck, horn up; the head bolts to the horn |
| shoulder pitch | Y | −90° … +200° (0 = hanging, 90 = straight back, 180 = up along the torso) | lies fore-aft inside the shoulder girdle, horn outboard |
| elbow | Y | −100° … +10° | in the upper arm's grip channel, case running up the arm; the forearm forks round it on both discs |

**Axis stack** above the sole: ankle roll 18.4 → ankle pitch 76.4 → knee 186.4 →
hip pitch 296.4 → hip roll 346.4 → hip yaw 391.5 → deck top 515.9 → shoulder
532.2 mm. Thigh and shin are 110 mm each (the same printed part); ankle pitch to
roll 58 mm; hip roll to hip yaw 45.1 mm (the yaw carrier, §5.2).

**Why these numbers** (Gate A/D sweeps, `docs/design-v6/gateA_geometry_sweep.txt`):

- **Hip separation 84 mm.** The one-foot CoM margin is half the foot width
  whatever the hips do, so the foot is the margin budget and the hips set roll
  torque: narrower is stiffer (3.4× torque margin at 70 mm, 1.0× — stalled — at
  96 mm). At 72 mm the swing foot, which sags 12–15 mm inward while it hangs,
  lands on the stance foot. 84 mm leaves 37 mm between the soles and room for
  the pack between the yaw servos.
- **Legs 110 + 110 mm.** Longer levers lower the joint rates for the same step:
  the swing knee's speed margin goes 1.1× → 1.64× from 90 to 110 mm links.
- **Feet 130 × 84 mm, sole centreline 18.5 mm outboard of the ankle-roll axis**
  (23.5 mm inboard half, 60.5 mm outboard; 75 mm toe, 55 mm heel). The open-loop
  walk fails outward — the pelvis swings inward in single support and the closed
  chain throws it out at touchdown — so the sole extends outboard. The inboard
  half is as wide as the two feet allow: at the walk's 3° mutual hip-roll
  adduction they clear each other by 2.7 mm. 4 mm PETG plate, 2 mm silicone
  rubber sole bonded flat; mirrored left/right.
- **Forward knee.** A backward knee is the forward knee with time reversed in
  the sagittal plane; it gains nothing here and needs ±55° of ankle pitch.
- **Hip yaw on every leg.** It is what makes turning work (the walk turns up to
  20° per step, §8).

## 4. Actuation: STS3215s, with an STS3250 at each hip roll

Fifteen joints are STS3215s. The two **hip rolls are STS3250s**: same case,
horn and screw rows, +19.5 g, and ≈ 4× the STS3215's stiffness in the model.
The walk and get-up are limited by **roll-chain compliance, not torque or
speed**: under single-support load a soft hip or ankle roll sags, the pelvis
drifts toward the swing side, and the closed chain springs it outward at
touchdown. With the model's base STS3215 (1×) at the rolls and knees the design walks 0/4
gate cases and gets up 0/12 (`docs/design-v6/no3250_*.txt`). Nothing that
leaves joint stiffness alone moves that — cadence, lift, CoM aim, landing
offsets, a lighter torso or shorter legs.

**The servo set: STS3250s at the hip rolls, and every servo at the factory
position-loop gains (P / D 32 / 32).** The model's servo (kp 12 N·m/rad) is
soft for a real one: an STS3215 at P 32 measured 34 ± 3 N·m/rad on the bench
(≈ 2.8×, [experiments/plan-b-bench/](experiments/plan-b-bench/README.md)), and
the legs' one-leg lift puts the stance roll encoders where the model does at
2.8× (STS3215) and 4× (STS3250) ([docs/servo-map.md](docs/servo-map.md) §4).
Raising P buys little: P 96 / D 0 was the STS3215's smoothest high gain on the
bench, P 128 shakes more, P 160 limit-cycles under a rigid inertia, and the
STS3250 limit-cycles from P 96. With the STS3215s at 2.8×, the extra stiffness
matters at the hip rolls, and two STS3250s there match the six-STS3250
assignment (design record §14.4a; on the robot's plant with the arms,
`docs/design-v6/no3250_mixsweep28_arms_bearingA.txt` and
`no3250_mixsweep28rolls_arms_bearingA.txt`):

| servo set (the other rolls and knees: STS3215 at 2.8×) | adversity matrix (18 cases × 3 seeds) |
|---|---|
| 6 STS3250, rolls + knees | 17/18 |
| no STS3250 | 14/18 |
| 2 STS3250 at the knees | 14/18 |
| 2 STS3250 at the ankle rolls | 13/18 |
| **2 STS3250 at the hip rolls** | **18/18** (17/18 on the 74.5 g plant) |
| 4 STS3250 at all four rolls | 17/18 |

The plant builder gives the sweep one servo mass for all six roll and knee
places, so a mixed set runs on the 55 g plant and is bracketed by the 74.5 g
one. The model does not represent the bench's sweep roughness at P ≥ 96.

**What stiffness buys, in the model.** The walk loads (≤ 1.2 N·m, under 45 %
of stall) sit in the servo's linear region, so P raises static stiffness
roughly in proportion. At P × 4 on rolls and knees, above what the bench could
hold smoothly, the STS3215 matches the STS3250 case for case:

| | walk, CAD plant (4 cases) | adversity matrix (18 × 3 seeds) | walk with arms (5 cases) | get-up, as drawn |
|---|---|---|---|---|
| STS3215 at 1× | 0/4 | 0/18 | 0/5 | 0/12 |
| **P × 4, rolls + knees** | **4/4**, CoM margin 7.5–12.2 mm, clearance 15–20 mm | **15/18** | **4/5** | **robust 6/6** |
| P × 3, rolls + knees, ≤ 1° roll play | 4/4, margin 14.1–14.7 mm | — | — | — |
| STS3250 at rolls + knees | 4/4 | 15/18 | 5/5 | robust 6/6 |

Envelope under P × 4 at the design cadence: torque margins 2.7× (hip roll),
3.2× (knee), 2.3× (ankle roll); speed 6.0×, 2.3×, 2.2×. The STS3215 knee is
under the 2× speed rule at a 1.2 s swing (1.7×), so **the gait keeps a ≥ 1.6 s
swing**. Torque is not what binds: "servos −30 %" still passes.

The STS3250's 4× rests on the hip-roll encoder in the one-leg lift; its
stiffness was not measured with the bench's loads. If a joint proves too soft,
the fallbacks in order are the I term (register 23), one STS3235 (same case,
metal gears) to see whether the gears are what is soft, the ST-3025
(brushless, different case: a CAD redo), and last a Dynamixel XC430 (new bus
and board). Verified STS3250 sources and its Model_Number (2825) are in
[docs/bom.md](docs/bom.md).

The gain is a register, so it can silently revert: a factory reset or a
swapped spare comes back at 32 and the robot falls at its first crossover. The
firmware reads registers 21/22 at boot and before every arm and refuses to arm
on a mismatch with its per-ID table (`firmware/main/servo_gains.h`, recorded
in [docs/servo-map.md](docs/servo-map.md) §4).

**Deploy servo model** used by every gate: kp 12 N·m/rad fitted to the
STS3215 (scaled per servo to the as-built 2.8× / 4× in training), a torque–speed clamp at 11.1 V, the
bench-measured actuation response as a 2 Hz lag plus 80 ms dead time (the
firmware's 10 Hz command shaper and the servo's own response), integer goal
ticks, 5 ms bus latency, 1° gear backlash and 3° of free play on the four roll
joints. P × N is modelled as N × the fitted stiffness on the same envelope.
Measured STS3215 facts: no-load speed 4.04 rad/s at 12 V (14 % under the
datasheet), stall ≈ 2.94 N·m, dead time ≈ 85 ms plus a first-order lag.

**The shoulder** is the most heavily loaded servo in the seat push. On the
get-up references (`getup_ref_v6ar_prone_ikc.npz`,
`getup_ref_v6ar_ik.npz`, replayed open loop on the plant with the as-built torso's shoulder height;
they do not stand on the plant with the torso of §5.3, see §12) it peaks at
2.14 N·m, 79 % of its 2.72 N·m stall at 11.1 V, and at up to 2.25 N·m (83 %)
across joint friction, sole μ, play and +10 % mass. Through each push it runs
torque-limited, at full duty, for 0.4–1.0 s. STS overload protection drops a
servo to 20 % torque after > 80 % of its maximum for 2 s (registers 34–36,
modelled in `sim/sts_servo_model.py`). At full strength it never fires. With
weakened servos it fires before the get-up runs out of strength: on the 11.1 V
envelope, servos 15 % weak with +10 % mass and μ 1.0 trip the knees and then
the shoulders on the duty reading
([getup-overload-2026-11-10.md](docs/design-v6/getup-overload-2026-11-10.md)).
The margin is about half the protection timer. The bench should confirm which
reading of load the servo uses (#83).

## 5. The body

All parts are parametric build123d under `cad/v6/`, driven by
`cad/v6/dimensions_v6.py`, which takes every servo-interface number (case,
discs, screw rows, idler face, countersinks, fits) from `cad/common/dimensions.py` —
measured from the vendor's STEP model (`cad/vendor/ST3215.step`). Print list:
[cad/PRINT_LIST.md](cad/PRINT_LIST.md); code map: [cad/README.md](cad/README.md).

### 5.1 Legs

- **`leg_link_v6`** (×4, thigh = shin): the servo is the axle — a grip channel
  holds one servo's case, and a fork at the other end straddles the next
  servo's horn and idler discs. 110 mm, an open-front U (back web, two side
  walls) with a wall between the sides at each end of the open span against
  twist; it prints on its back. Relief cuts for 130° of knee flexion and for
  −120° of hip flexion.
- **`ankle_link`** (×2): grips the ankle-pitch servo with the leg link's grip
  plates and forks fore/aft onto the ankle-roll servo's discs. The grip is a
  box around the servo's base: the back web, both plates, and the front tine
  carried up across the full width as the front wall, on a floor the rear
  tine hangs from. The plates cannot reach straight down: beside the servo
  the rolling ankle-roll servo leaves no room under them. It prints on its
  back, with supports.
- **`foot_L` / `foot_R`**: the roll servo lies across the foot plate in a
  cradle with two screwed retention tabs; the sole (`sole_tpu_L/R`, the
  outline) is 2 mm silicone rubber, cut, for edge compliance and grip. A tab
  is a thin plate standing 26 mm off the plate, and printed sole-down it
  bends across its own layer lines at the root, so each one is braced by two
  buttress fins on its outer face, one at each end, with the screws driven
  between them (a 7 mm driver channel); the inboard fins stay inside the
  tab's width, where the ankle link is cut clear of the tab at full roll. The
  rear tab's inboard top corner is chamfered out of the rear tine's sweep. The
  tabs hold the case only at its far hole rows, so a short boss on each case
  face also takes the low hole of the row nearest the output end (one M2.5
  each, six per foot), kept off the discs and the rear tine's pad by an arc
  about the roll axis.

### 5.2 Hip

- **Hip-yaw servos** (×2) stand in their cells horn down, **built without the
  idler disc**: nothing rides their idler side, which seats flat on the cell
  ceiling (§5.3). The disc stays in the bag as a spare.
- **Yaw carrier** (×2): hangs from the yaw servo's horn and carries the hip-roll
  servo in its bay. It is `cad/common/hip_parts.py`'s carrier with a 5 mm
  spacer between its horn plate and the bay (roll axis 45.1 mm below the horn face), so the
  roll servo and all eight of its wall screws sit below the bearing band:
  every screw has a clear driver path with the hip fully assembled.
- **Hip-yaw bearing: a 6810-2RS** (nominal 50 × 65 × 7 mm; the ones in hand
  measure 50.0 × 65.0 × 7.0; sealed deep-groove, 50 g) per hip. Without
  it the yaw servo's horn and four M3 screws would be the only connection
  between a 0.34 m leg and the pelvis (single-support thrust ~15 N, roll
  moment ~0.65 N·m). The bearing moves thrust and moment
  into the pelvis and leaves the servo shaft carrying torque only.
  - The inner race sits on a round hub on the carrier, Ø50.08 as printed
    (+0.08 mm). The printer prints this hub undersize though its STL and
    sliced toolpath are on size, so it is modelled 0.4 mm over (Ø50.48), a
    value set by test prints; it presses into the bearing with a clamp. The
    outer race sits in a recess (Ø64.96, −0.04 mm)
    in the **bearing housing** (`yaw_bearing_housing`), against a shoulder that
    takes the thrust. Both seats get retaining compound.
  - **The housing** is one print for both hips: two skirts joined by a bridge,
    and a rear bar reaching y ±49.5, screwed up under the pelvis with five
    M2.5 × 8 self-tappers into pilots in the tray and the pelvis (§5.3): four through the rear bar, one
    through the bridge, on the centre line, into the front web's boss. It is
    not part of the pelvis print because the yaw servo goes up into its cell
    through the space it occupies (the servo's cable end reaches 35.1 mm from
    the yaw axis, past the Ø62.6 shoulder). It goes up after the yaw servos,
    with both bearings pressed into it, and each carrier then goes up through
    its bearing (docs/assembly.md §7).
  - The bearing band is the top 7 mm of the carrier. The hub wraps the bay
    walls' footprint, and the bore is the smallest class that leaves a 1.5 mm
    wall around the bay's open interior (the horn screws are driven up through
    it). Under the band a lip (Ø52.3 × 1.2 mm, inside the seal's Ø54.6) stops
    the inner race's bottom face: it seats the carrier in the bearing, and the
    leg's thrust goes lip → inner race → balls → outer race → shoulder.
  - The bearings are generic 6810-2RS. The CAD's bore, OD, width and ring
    shoulders (d1 54.6, D2 62.0) are calipered values of the ones in hand,
    and the mass (50 g) is weighed; their play is not checked yet, and the
    CAD carries SKF's published 61810-2RS1 Da max. The housing's shoulder (Ø62.6)
    bears on the outer ring face between D2 (62.0, the seal) and Da max
    (63).
  - Load margin > 100×. Selection, alternatives (a 6811-2RS wrapping the
    rectangular carrier; screwed race retention) and checks:
    [study-yaw-bearing.md](docs/design-v6/study-yaw-bearing.md) (option A,
    #75).
- **`hip_yoke_glued_roll` + `hip_yoke_glued_pitch`** (×2 sets): the hip-roll
  clevis straddling the roll servo's discs and the hip-pitch clevis straddling
  the pitch servo's discs (`cad/v6/hip_yoke_glued.py`). Each is a U-channel
  that prints on edge, without supports or brim, at 100 % infill; they snap
  together on two split-prong clips and are glued on a lap of about 1058 mm²
  (CA or epoxy). No flange bolts or inserts. The roll servo's torque
  (4.9 N·m stall) goes from the roll horn arm across the roll flange onto the
  lap by way of the pitch flange's toe, a fin along the roll flange's +y edge
  and a web beside each roll arm; the pitch idler arm is a plate the width of
  its hub. FEM at the servos' stall torques puts the worst stress across a
  piece's layers at 14 MPa (roll), 13 MPa (pitch) and the glue at 18 MPa
  ([record](docs/design-v6/2026-11-02-hip-yoke-roll-failure.md)). The pair
  weighs 28.85 g.

### 5.3 Torso

Eleven prints, a three-piece body with its covers, plugs and a board carrier
(`cad/v6/torso_v9.py`). The robot on the bench still has the earlier torso
(`torso_v8.py`, kept as reference parts for the legs-only plants) until this one
is reprinted. The parts as now drawn have not been printed. Frame: +x forward, +y
the robot's left, z = 0 the plane of the bearing housing's deck; the deck top is
**+50.6 mm** (`TORSO_TOP_Z`), 515.9 mm above the ground (`GIRDLE_Z`). The torso is
x −61.4 … +40.9 (102.3 long), 122.5 wide, z −72.0 … +50.6.

![The Pi, the General Driver, power lite, the protection board and the pack seen from forward and from aft, with every connector edge labelled](docs/img/torso_v9_boards.png)

**Layout.** Two bays either side of one bulkhead, the pack low behind the hips:

- The hip-yaw servos are turned half round their axes: their cases are
  forward of the axes (x −13 … +38) and their plugs come up through the
  pelvis's ceiling into the front bay.
- The **pack** (OVONIC 3S 4200, 96 × 44.5 × 25.5 mm) stands on edge right
  behind the yaw cells, x −43.5 … −18, z −66 … −21.5, on ribs in the tray, held
  by a 20 mm hook-and-loop strap through two slots in the tray's front wall.
- **Power lite** stands above the pack in the back bay, parts facing aft,
  J3's edge up, the servo branches and data (J4 … J8) on its +y edge and the
  pack's XT60 (J1) on its −y edge, so the pack's plug pulls off sideways. It is
  1.5 mm over the pack and 6.1 mm under the deck top.
- The **bulkhead**, part of the frame, separates the bays and has wire passes
  beside and over power lite's carrier.
- The **front bay** holds the Pi 4B on four M2.5 inserts in the bulkhead, 9 mm
  off it, and the General Driver on it as a HAT on 17 mm standoffs
  (`HAT_GAP`).

**The body is three prints screwed together, with no glue, and no supports but under the tops of the windows through their walls.**
The yaw cells are open to the bed, so no support goes where it cannot be got
out (the printability audit finds only bridges of 23 mm or less for the wire
and strap slots and the 2.3 mm lip at each side door's top edge); the
supports under each window's top (`torso_v9.support_enforcers`: the frame's side
windows and bulkhead openings, the strap's slots in the tray and its window in
the pelvis) stand on the sill and come out through the window.

| print | what it is | printed |
|---|---|---|
| `pelvis_v9` (62.5 g) | both yaw cells under one ceiling; pilots for the frame, the tray and the front cover; the bearing housing's front pilot | ceiling down |
| `tray_v9` (46.0 g) | the pack's floor, sides and front wall, the strap's slots; the pilots for four of the bearing housing's five screws | floor down |
| `frame_v9` (61.8 g) | the bulkhead, the front bay's sides, the inserts for the Pi and the carrier, and pilots for the tray, the deck, the switch panel and the front cover | as it stands |

The frame goes to the pelvis with two screws down through its feet at the
bulkhead, and its front end is held down by the front cover, which is screwed
to the frame and to the pelvis's front wall. The tray goes on with four screws into pilots in the
pelvis's aft wall and two into the bulkhead, all from inside the tray, before
the pack. The strap is threaded through a window in the pelvis's aft wall
before the tray goes on.

**Screws.** Every screw that joins the torso's printed parts is an M2.5 × 8 self-tapping
flat head in a countersink (Ø5.4 mouth, Ø2.9 clearance hole), into a Ø2.05 pilot
6.3 deep. Heat-set inserts hold the boards only: eight M2.5 in the frame (the Pi's
standoffs, and power lite's carrier with its M2.5 × 12), and one M3 in the switch
panel for the rear door's thumbscrew. `cad/v6/torso_screws_v9.py` lists every joint,
checks each length against the parts' solids, holds the assembly order and checks
that a driver reaches every screw at its step (a 7 mm shaft; 5 mm or less for the yaw
servos' stator screws);
[the tables](docs/design-v6/2026-12-18-torso-v9.md#self-tapping-screws-and-driver-access-2026-12-29).

**Board orientation** (the figure above; `cad/v6/torso_figures_v9.py`):

- **Pi 4B**: parts forward, the 40-pin header along its top edge, USB and
  Ethernet toward the robot's left, microSD toward the right, the bottom edge
  (USB-C, HDMI, camera ribbon, audio jack) down. The jack points into the space
  between the yaw cells.
- **General Driver**: parts forward, its bus edge (H5, H6) down, its tab with the
  spare 40-pin socket up (socket mouth aft, room for a plug), the ESP32 toward
  the right, the service edge (H1 power in, two USB-C) toward the left. This
  is the board turned half round in its plane from the earlier torso, so the
  IMU's axes flip. The IMU's mounting is a setting in the board's NVS
  (`imu mount`), not in the firmware image: nominal `0.5 -0.5 -0.5 0.5`,
  predicted `0.4940 -0.4945 -0.4686 0.5402` from the earlier torso's measured
  one. Both are predictions until a forward lean checks them
  ([the bench script](docs/design-v6/2026-12-29-v9-bench-bringup.md)).

**Carrier and protection board.** `bms_carrier_v9` (18.8 g) is a plate the size
of power lite (97 × 64.5 mm). Power lite sits on 3 mm spacers on its aft face,
which clear its solder joints; four M2.5 × 12 screws, one at each corner, go
through power lite, spacer and carrier into inserts in the frame. The pack
protection board (BatterySpace PCB-LI3S10A, 60 × 34 × 2.5 mm) is on the
carrier's forward face, back to back with power lite, parts forward, under
`bms_holder_v9` (3.4 g; its outline and UP / FRONT are engraved in the carrier's face): a frame with lips over the board's bare edge spans
only, since its parts come within 0.3 mm of its edges elsewhere. Two M2 × 6
self-tapping flat heads, countersunk in the holder, go into 1.6 mm pilots in the
carrier; they are fitted before the carrier goes in.

**Access.**

- **Rear door** (`rear_door_v9`, 54.6 g): one door over the pack, both of its
  plugs, power lite and the switches' wiring. A lip at its bottom hooks through a
  slot in the tray's floor, and one centred M3 thumbscrew at its top goes into
  an M3 insert in the switch panel's boss. It reaches up behind the switches to
  the girdle. To change the pack: undo the thumbscrew, tip the door out and
  lift it, pull the XT60 off sideways and the balance plug, undo the strap and
  draw the pack straight aft.
- **Front cover** (`front_cover_v9`, 32.2 g): two M2.5 screws into the frame, one in the middle
  of each side edge, and two through its lower edge into the pelvis: it is what holds
  the frame's front end against the arms' pull. The boards come out of the front.
- **Side doors**: `sd_door_v9` (right, the microSD) and `usb_door_v9` (left, the
  Pi's USB and Ethernet) close windows in the front bay's sides: a lip at the
  middle of the top edge hooks behind the wall, and one M2.5 × 8 self-tapping
  flat head through the middle of the bottom edge goes into an ear on the frame,
  below the connectors. The USB door, 64 mm long, has two ribs on its inner face.

**Deck and switches.** `roof_v9` (23.3 g) is a 2.6 mm plate with rails under the
girdle's ten pilots; the neck floor hangs through its aperture and a slot at
the front passes the camera ribbon. Four screws go down into the frame.
`switch_panel_v9` (7.3 g) is a flat plate at deck level aft of the deck, with
all three switches in one row facing up: the main switch on the right
(spade connectors on its terminals), the activation button between them (6.5 mm
hole), the E-stop on the left. Two screws go down into the frame.

**Leads.** Six lead routes are checked against every part with a 3 mm rod by
`torso_v9.py`'s self-check (`cad/v6/lead_lengths.py` tabulates them):

| route | length |
|---|---|
| J4 to the right hip yaw | 195 mm |
| J6 to the left hip yaw | 122 mm |
| J5 to the neck | 148 mm |
| neck to the right shoulder | 94 mm |
| J7 to the left shoulder | 160 mm |
| J8 to the General Driver's H5 (data) | 216 mm |

The 200 mm servo leads on hand fit every servo run; the right hip's has 5 mm to
spare. The J8 to H5 data lead must be longer than 200 mm. The leg leads leave
the header aft, run down beside the pack's +y end, forward through a port in the
tray's wall and the bulkhead, and along the front bay's floor. The neck's and
the shoulders' go over power lite's top edge and down the gap behind the carrier;
the neck's goes up through the neck floor's window, the shoulders' up the deck
aperture beside the neck tube and over the girdle to the pod's notch. The camera
ribbon leaves the Pi at its bottom edge and loops up the front to the deck slot,
about 124 mm to the deck: a longer ribbon than the stock one is probably needed.

`torso_v9.py` checks that every part is one solid, none overlaps another, every
removal path is clear, both toggles have finger room and the six lead routes
pass. `make check-cad` adds the swept checks and the screws.

**Assumed, to measure on the parts:** the 3 mm solder gap under power lite; the
M3 thumbscrew's head (12 mm across, 8 tall, nominal); the protection board's bare
edge spans (read from a photograph, ±0.7 mm); the activation button's bushing
(6.5 mm hole); the pack's real size (the listing's, `BATT`).

The torso carries the girdle's ten deck pilots. The code's `ARMS=0` variant (no
girdle, no arms, `neck_collar` for the neck) builds the roof without them, as
`roof_v9_armless`; that variant is kept for the CAD checks and is not a print
target. The reasons for this layout are in
[the record](docs/design-v6/2026-12-18-torso-v9.md).

### 5.4 Arms and shoulder girdle

- **`shoulder_girdle_v6`** (one print, 98 g, 200 × 62 × 33 mm, square-edged, slicer supports in the elbow lead's two openings only)
  sits on the deck and holds both shoulder servos in pods open at the top and
  outboard, plus the neck servo's tube, whose side walls carry four bosses for
  the neck floor (§5.5). Ten M2.5 × 8 flat-heads into deck pilots on two edge
  rails. The neck is built into the girdle on the bench first: the neck floor's
  screws are under it once it is on the deck. The trapezius webs from the tube
  out to the pods are thin walls, with one opening on each side: the **elbow
  lead's opening** through the aft tie beside the pod, square, 11 × 11 mm
  (|y| 45–56, z 10–21 from the tie beam's top), which passes the lead's plug.
  Its flat top is supported by the slicer from the opening's sill, inside an
  enforcer box, and the support is cleared out after printing
  ([PRINT_LIST](cad/PRINT_LIST.md)). The shoulder-to-elbow lead rises out of the pod's
  inboard notch, runs aft through it, round the pod's aft lug and down the
  back of the upper arm (#198).
- **Each pod's outboard grip plate is its own print, the cheek**
  (`shoulder_cheek_v6`, 3.3 g, 58 × 30 × 2.4 mm, square-edged). It is
  symmetric about the shoulder axis, so one part fits both pods.
  Every feature on the servo's two big faces stands proud along the shoulder
  axis into a pocket in the pod's walls: the Ø19.6 output boss and the
  horn-side rib outboard, the back-cover platform and the free-hub post
  inboard. A servo dropped in from above hits the walls on both sides. So it
  goes in along the axis from outboard, and the cheek follows on the same
  axis over the boss. The cheek nests in a rebate between rims on two end lugs
  and takes four M2.5 × 8 flat-heads into them (assembly §11c).
- **Shoulder servos** lie fore-aft in the pods, horn outboard, **without their
  idler disc**. Their four case screws go through the cheek into the
  horn-side face from outboard. Nothing reaches the inboard face, so the pod's
  inboard wall holds that side by fit: it seats on the bare case face, with a
  hole for the free-hub post and a detent for the platform. Four crush pads
  (0.40 mm proud, 0.25 mm interference) are squashed as the cheek's screws
  push the case home, so the case is clamped between the wall and the cheek.
- **Shoulder axis in the hip plane** (x = 0), 16 mm above the deck top, arm
  planes at y = ±103.35 mm.
- **Upper arm 160 mm, forearm 160 mm.** The 0.32 m reach is a measured
  threshold: the hand must reach the floor behind the hips at hip level; 0.30 m
  never stands.
- **Arm links** (`arm_upper_v6`, `arm_fore_v6`, mirror pairs, 28 g and 42 g):
  the leg links' section, an open-front U printed on its back, with an end wall
  across each end of the open span against twist. The upper arm is
  single-sided on the shoulder horn, its four disc screws driven through a bore
  in the outboard flange; at the elbow it grips the **elbow servo's case**, the
  leg link's grip channel turned end for end so the case runs up the arm. The
  forearm forks round the elbow servo's horn and idler discs. So the elbow
  servo turns with the upper arm, and its lead crosses only the shoulder. The
  elbow clears −118° … +60° as drawn. Each link's side, L or R, is debossed
  0.6 mm into its outboard rail, 8 mm tall and upright as the arm hangs.
- **Upper-arm head insert** (`arm_head_insert_v6`, mirror pair, 1.8 g): the
  head's U is open at the front and the top, so the horn plate's front and top
  edges are free and the head twists. A separate flat print is glued into the
  U between the flanges, outside the access bore, and closes both sides. Its
  lip laps the horn plate's front and top edges and seats it. The disc screws
  still go in through the bore after it is glued (#199).
- Hand: a 12 mm-radius knuckle, bare PETG.
- **Rest pose: folded** — shoulder 15° forward, elbow folded 95°, so the
  forearm points forward and 20° up (`ARM_REST` in `cad/v6/dimensions_v6.py`;
  the plant's rest pose and the training preset's held targets). The arms hold
  it whenever they are not doing something else, standing and walking
  included. There, every leg joint clears the arm through its full range by
  ≥ 8.8 mm (the CAD gate), and a walking grid (hip roll ±15°, hip pitch
  −45° … +30°, knee 0 … 70°) by ≥ 17.8 mm
  ([arm_walk_grid_2026-10-07.txt](docs/design-v6/arm_walk_grid_2026-10-07.txt)).
  - **Why forward.** With the upper arm down or back, a folded forearm sits at
    the hip yoke's height, and rolling a leg outward past about 30° drives the
    yoke, the hip-pitch servo and the thigh into it. Raising the elbow forward
    lifts it out of their reach; 15° is the smallest lean with the full margin.
  - **Cost.** The arms' mass moves forward about 69 mm each, about 7 mm on the
    robot's CoM.
  - **Hanging straight** (torque off) the forearms touch the swinging legs.

### 5.5 Neck and head

The neck STS3215 stands on its idler face in the girdle's neck tube, horn up,
±90° yaw. The deck cannot seat it (its aperture runs under the whole
servo), so its seat is **`neck_floor`**: a 2 mm plate with edge rails under
the tube walls, a closed ring, its own print (4.5 g),
screwed up into four bosses on the tube's side walls with M2.5 × 8
flat-heads, dropping into the aperture with its top 3 mm below the deck top.
Four pads rise from it to the case's idler face, trimmed clear of the turning
idler disc and hub and of the moulded back-cover platform, and take the four
stator screws (M2.5 × 8 up through the floor, 4 mm of bite). The plate sits
in the deck's aperture, so the neck goes in on the bench: plate into the tube,
servo down onto the pads (leads plugged first, out through a window in the
floor under the connector trench and sideways under the floor's +y rail),
stator screws from below; then the girdle
goes onto the deck. The head (`head_shell` +
`head_face`, ~35 g) bolts to its horn with 4 × M3 and carries the Camera
Module 3 Wide on M2 bosses; the ribbon runs through a slot beside the axis.
A stereo alternative from one camera and four mirrors is proposed in PR #71
(not merged).

## 6. Electronics and power

Detail: [docs/wiring.md](docs/wiring.md), [docs/sensor-expansion.md](docs/sensor-expansion.md).

- **One servo bus**: all 17 servos on the General Driver's 1 Mbaud half-duplex
  TTL bus. Bus timing is not expected to bind: 12 servos take ≈ 3.4 ms of the
  20 ms tick; the 17-servo figure has not been computed.
- **Current is open**: the board's servo power path is rated 5 A continuous,
  and the servos can draw more than that in transients. The simulated budget
  per power-lite branch ([wiring.md](docs/wiring.md#current-measured-budget-issue-77))
  has the dwell walk inside 5 A on the bus and 3 A on every lead. The get-ups
  peak at 10–14 A on the bus (5.5–8.2 A in the lower current model), and the
  prone get-up at 7.3–8.5 A on one leg's lead. The fuse and the bulk capacitor
  are required before the first powered floor run.
- **Power path**: pack → protection board (≥ 15 A, over-discharge cut-off) →
  10–15 A fuse → switch → board inlet; bulk capacitor (1000 µF, ≥ 25 V) at the
  board; the Pi powered from the General Driver's 5 V buck through the 40-pin
  header, the board plugged onto it as a HAT (§5.3).
- **The ESP32 runs the 50 Hz control loop** and the servo bus; the Pi does
  vision and navigation and talks to the ESP32.
- **The Pi halts on a low pack**: the pack's guard (LANDING, SAFE) ends with the
  BMS or the operator cutting the power, so the Pi shuts itself down first.
  `bipedd` reads the guard's level from the beacon's power block; held at
  LANDING or SAFE for 5 s, it requests the halt and root units power the Pi off
  ([pi/bipedd/README.md](pi/bipedd/README.md#the-pis-low-battery-halt)).

## 7. Mass

The robot as drawn, from the CAD-inertial plant
(`build/v6/sim/bimo_biped_v6ar.xml`) and the rollup
(`build/v6/reports/parts_v6_rollup.txt`, written by `make cad`):

| | |
|---|---|
| robot | ≈ 2.50 kg (the plant: 2.502 kg) |
| servos | 15 × 55 g + 2 × 74.5 g = 974 g |
| printed parts | 1034 g in the rollup, of which the torso's eleven prints 320 g: pelvis 62.5 g, tray 46.0 g, frame 61.8 g, roof 23.3 g, switch panel 7.3 g, rear door 59.5 g, front cover 32.2 g, carrier 18.8 g, holder 3.4 g, SD door 0.8 g, USB door 4.5 g; bearing housing 24.5 g, girdle 98 g + two cheeks 3.3 g, arm links 139 g, legs from the yaw carriers down ≈ 0.34 kg, head 35 g, neck floor 4.5 g |
| hip-yaw bearings | 100 g (2 × 6810-2RS) |
| pack, boards, protection board and wiring | 392 g in the rollup; the pack alone 205 g (weighed) |

With STS3215s at the hip rolls too it is 39 g lighter, and with STS3250s at
all six roll and knee joints 78 g heavier. The P × 4 table in §4 and the gates
in §8 and §9 were run on earlier plants: the armless CAD-inertial plant (1.67 kg) for the
walk, the lumped as-drawn get-up plant (2.10 kg, no bearings) for the arms, and
the as-drawn CAD-inertial plant before the OVONIC pack and the power bay
(2.281 kg) for the rest. The current plant (2.375 kg) passes Gates A and B
(`tests/test_v6_design_gates.py`); the walk and get-up studies below are not
re-run on it yet (#108). On the 2.281 kg plant with STS3215s at the hip rolls
(2.224 kg), P × 4 on the rolls and
knees walks the four gate cases 4/4, with 32–37 mm of CoM margin, and stock
STS3215s still fall 0/4 (`docs/design-v6/no3250_walk_bearingA.txt`). With the
arms at their folded rest pose and self-collision on, no arm touches a leg in
any case; the robot's servo set (STS3250s at the hip rolls, the other rolls and
knees at 2.8×) stays up in 4 of 5 cases, and the μ 0.9 −15° turn falls
(`no3250_arms_walk_rest_folded.txt`).

The plant carries every part at its CAD inertia (`sim/build_v6_inertia.py`):
the printed parts from their STLs, each servo on its case mock at its CAD
place, the bearing as two rings split between the housing and the carrier, the
pack and boards as boxes. It is replaced by weighed masses once the parts
exist.

## 8. Walking

**The design-gate walk is open-loop**: `sim/static_gait.py` shifts the whole-robot CoM 5 mm
*inboard* of the stance sole centreline (so any drift falls toward the incoming
foot), swings the other foot on a sine arc, settles, and crosses over; joint
targets from the analytic IK (`sim/v6_kin.py`) at 50 Hz, min-jerk transitions
throughout. The robot does not run this gait: on hardware, scripted open-loop
motion exists only as system-identification probes (the one-leg lifts, the sway
probe, #260) whose measurements feed the simulation fit.

- **Cadence**: shift 1.6 s per 60 mm, swing 1.6 s, land 0.5 s — 5.25 s per 6 cm
  step. A step command is a fall; the swing leg lags its command ~0.3 s through
  the actuation lag and dead time, so the 0.5 s settle before the next shift is what
  separates a walk from a fall at the crossover. A 4 cm commanded lift gives
  15–25 mm of real clearance.
- **Turning** is walking in an arc: each swing foot is placed in a frame
  rotated from the stance foot and each leg is solved in its own yawed frame.
  Up to 20° of heading per step holds the same margins; the achieved heading
  is 10–15 % short of commanded (yaw-chain compliance), which a heading-aware
  controller closes.
- **Limits the gates found**: 5° of roll play fails at some friction values —
  hence the ≤ 3° requirement and ≤ 1° target per roll joint; a faster 1.2 s
  cadence loses the low-friction case.

**The policy** (Gate E) trains on the robot's plants with the measured masses,
stiffness, play and joint stops in it —
[docs/training.md](docs/training.md). The robot is fully policy-driven. The
walking milestones on hardware, in order: march in place with full weight
transfer (#261), a stride, the full vx/vy/wz command volume so the robot
follows arbitrary directional commands (#263), then goal-conditioned
locomotion (#88). A policy trained in the simulation is trusted only once the
simulation reproduces what the robot has shown (#259).

## 9. Get-up

**Backward falls (supine) → the seat push with the arms**, a scripted sequence:
sit up with the arms folded up along the torso, plant the hands behind the
hips, tuck to hip −120° / knee −130°, and push (shoulder 90° → 0°, elbow −90° →
0°) while the ankles dorsiflex. On the as-drawn robot it stands, robust 6/6
(play 5°, μ 0.3–1.0, servos at 65–100 %), with 1° of margin on hip flexion (the
tuck needs ≥ 119°; the leg link's relief gives 120°). Config
`r5_asdrawn_rom120` in `sim/getup_v6_shoulder.py`.

**Forward falls (prone) → a roll onto the back with the arms stowed, then the
seat push** (simulation only, #85, #137). From the arms' walking pose (+15°,
where a forward fall leaves them) the arms swing up and stow, five leg
keyframes roll the body onto its back, and the arms fold to 180° as it lands.
The roll is searched (CEM, worst of seven conditions) on the current plant by
`sim/getup_ref_analytic.py`; with the seat push and its analytic rise it stands
216/216 open loop over joint friction 0.05–0.5, μ 0.5–1.0, play 1–4°, servos at
85–100 %, +10 % mass and ±10° start tilt. The legs-only roll with the arms
folded fails at 0.35 N·m joint friction, and the 2026-09-29 searched roll does
not carry over to the current plant.

**Paths that do not work**, each measured (full record in
[getup-decision-2026-09-17.md](docs/design-v6/getup-decision-2026-09-17.md) and
[getup-noappendage-2026-09-14.md](docs/design-v6/getup-noappendage-2026-09-14.md)):

| path | why not |
|---|---|
| legs only (≈ 150 sequences + continuous searches, deep flexion, kneel, pincer) | legs (0.335 m) are shorter than torso + head (0.55 m): every pivot on a leg contact lands the head, and below pelvis ~0.33 m no grounded pose puts the CoM over a sole |
| arms with reach ≤ 0.30 m | they push on the torso, not the floor behind the hips; the body pivots over the head |
| a third shoulder DOF; a one-arm side push; a prone push-up | 0 of hundreds of variants |
| no appendage at all: kip, bear, crow, bridge, rock-rise, a pelvis skid or rear bumper | the pelvis only lifts with a push from far behind the hips; a kip is bandwidth-bound under the deploy servo, not torque-bound. A hip −90…−100° crouch does keep the CoM 33–69 mm over the feet (full −125° flexion parks it behind the heel) — the target if a learned rise is ever tried |
| a tail at the hips | works in sim, rejected for the robot |
| a flat "bird" chassis with side-mounted hips | stands up in sim and is the documented fallback if the arm path fails on hardware, but needs a new chassis, hip and gait; most falls end on an edge |
| RL (PPO) reward shaping | reaches the kneel, never the rise (≈ 1.3 B steps) |

**Rules for get-up work**: search continuously before declaring a path dead;
verify a winner at 3× slower and across play, μ and servo strength; always run
with full self-collision; gate every idle pose of a hanging part in a walk; on
hardware, only with a sim margin, one motion per go, on the floor.

## 10. Validation method

Simulation can prove a design's capability before anything is ordered. The
gates, in order:

| gate | question | tool |
|---|---|---|
| A — kinematic capability | does a static single-foot stance exist, with margin, inside every joint limit and without self-contact? | `sim/design_gates.py` |
| B — actuator envelope | do the needed motions leave ≥ 2× speed and ≥ 1.5× torque at 11.1 V? | `sim/design_gates.py` |
| C — contact realism | does it survive μ 0.3–1.0, play as free travel, self-collision, the measured actuation lag and dead time? | built into D |
| D — open-loop capability | does the scripted walk (and get-up) hold across the adversity matrix? it is a design gate in simulation; on the robot only system-identification probes run, and they feed the plant | `sim/static_gait.py`, `sim/gate_no3250.py walk|sweep|envelope|arms|getup`, `sim/getup_v6_shoulder.py` |
| E — policy | trusted once the simulation reproduces what the robot has shown (#259) | [docs/training.md](docs/training.md) |

`tests/test_v6_design_gates.py` pins the plant, the IK and Gates A/B in the
pre-push suite.

**CAD gates** (`make check-cad`: `sh cad/run_checks.sh`, its output saved to
`build/v6/reports/cad_rom_check.txt`): `cad/v6/check_assembly_v6.py` poses the
articulated assembly through every joint's range for every pair of pieces that
move relative to each other, checks the relatively fixed pairs that must keep
their distance (the neck floor over the pack) and every disc screw's thread
engagement, on the robot's build and the `ARMS=0` variant (results in
`docs/design-v6/cad_rom_check.txt`); printability audits report bridges,
ceilings and islands for the slicer's support settings; `cad/v6/animate_v6.py`
flies the parts in along their insertion paths to prove they assemble.

**Plants**: `sim/gen_plant_v6.py` builds a parametric plant (`DesignParams`) for
design sweeps; `sim/build_v6_inertia.py` builds the CAD-inertial plant of the robot as
drawn (17 actuators, arms at their folded rest pose, the servo set's masses,
the bearing housing, the hip-yaw bearings split between it and the carriers); `build/v6/sim/bimo_biped_v6ar.xml` is the plant (built by `make plant`),
pinned by the tests. `build/v6/sim/bimo_biped_v6legs.xml` (`build_v6_inertia.py --asbuilt-legs`) is the body as it stands on the bench: the 12 leg servos and the control board on the torso frame, no pack, Pi, head, neck or arms (tethered); it is the plant the nightly walk and balance runs train on while the body is in that state.

## 11. Software

The software stack runs on hardware today and is shared by every body:

- **Firmware** (`firmware/`): the 50 Hz control loop on the ESP32 with the policy
  network in flash, a 250 Hz IMU sampler and attitude fusion, the command
  shaper, calibration in NVS, arming, fall and battery guards —
  [firmware/README.md](firmware/README.md), [docs/firmware-design.md](docs/firmware-design.md).
- **Link** (`link/`): a UDP protocol over Wi-Fi with a failsafe, and the
  consoles (`bimo_gui`, `bimo_tui`, `link/commander.py`) —
  [docs/control-channel.md](docs/control-channel.md).
- **Training** (`sim/mjx/`, `sim/walker_env.py`): brax PPO on MuJoCo MJX,
  graded by a CPU referee, distilled into the firmware —
  [docs/training.md](docs/training.md).
- **SIL** (`sim/sil/`): the real firmware code against the simulated plant —
  [docs/sil-harness.md](docs/sil-harness.md).

**The deployed policy is `robot_legs_walk16_act_s128r24`**, a distilled
(128, 128) student on the v6 legs plant (`build/v6/sim/bimo_biped_v6legs.xml`, the 12
leg joints), on the ESP32 ([docs/first-policy-stand.md](docs/first-policy-stand.md)).
The training envs and the referee run on the robot's plants (12 leg joints
driven, neck and arms held, per-servo stiffness;
[docs/training.md](docs/training.md) §13). The firmware's bus side is the
robot's 17 servos (calibration, `pose`, telemetry, SIL ABI; the ID map in
[docs/servo-map.md](docs/servo-map.md) §2.1); the arms and neck on hardware
and a 17-servo policy are open work (#81, #86).

## 12. Open decisions and open work

See [GitHub issues](https://github.com/tomwhipple/biped-robot/issues)

Open on the torso (§5.3), until the robot is rebuilt on it:

- **The arm-assisted get-up does not stand on the plant with this torso** (shoulders 50.6 mm
  higher, arms unchanged): the recorded references fail and a keyframe search found no
  replacement ([the record](docs/design-v6/2026-12-18-torso-v9.md), get-up). Longer arms, a
  different get-up or a lower torso are the candidates; none is tried.
- The IMU's mounting (`imu mount`, in the board's NVS) has to be set and checked
  by a forward lean: the General Driver is turned half round in its plane from
  the earlier torso ([the bench script](docs/design-v6/2026-12-29-v9-bench-bringup.md)).
- Measure the 3 mm solder gap under power lite, the M3 thumbscrew's head, and
  the protection board's bare edge spans.
- A longer camera ribbon than the stock one (the route to the deck slot is about
  124 mm).
- A data lead over 200 mm from J8 to the General Driver's H5 (216 mm).
- The screws' lengths for the frame, the tray and the deck are not fixed in the CAD.

## 13. Build sequence

0. **Bench** (done, #73, [experiments/plan-b-bench/](experiments/plan-b-bench/)):
   the STS3215's position-loop gain ladder, P 32 → 160, and the STS3250's;
   no raised P is worth its roughness (§4).
1. **Stance test**: not run; the one-leg lift on the built legs measures the
   roll compliance instead ([roll-compliance-2026-10-24.md](docs/design-v6/roll-compliance-2026-10-24.md)).
2. **Buy** (servos done, #74): 15 STS3215s and the two STS3250s for the hip
   rolls, plus spares; the two generic 6810-2RS bearings (in hand, measured
   2026-10-13/14); the non-servo parts ([docs/bom.md](docs/bom.md), #78).
3. **Configure** P and D per ID (done): every servo at the factory 32 / 32,
   recorded in `firmware/main/servo_gains.h` and `docs/servo-map.md` §4.
4. **Print and assemble** ([cad/PRINT_LIST.md](cad/PRINT_LIST.md),
   [docs/assembly.md](docs/assembly.md)); weigh every part; measure play per roll
   joint (≤ 3° required, ≤ 1° target). The legs and the torso frame are built,
   tethered; the pack, Pi, head, neck and arms are not yet on. Hips as
   fitted: the right carries the redesigned yoke, the left the original,
   weaker one, replaced only if it breaks
   ([record](docs/design-v6/2026-11-02-hip-yoke-roll-failure.md) §7).
5. **Put the measurements in the plant** and re-run the gates
   (`gate_no3250.py walk | sweep | arms | getup`).
6. **Floor work, over the tether, one motion per go**: system-identification
   rungs (stand → crouch → shift → one-foot, the sway probe #260), each a
   margin, clearance and slip number against the sim's, whose measurements go
   into the plant; then the policy milestones: march in place with full weight
   transfer (#261), a stride, the full command volume (#263). Then the scripted
   get-up. No catch line for now: carpet falls have been fine and reprints are
   cheap. Powered from a
   bench supply instead of the pack, the supply tether's check T1
   ([pcb/power-lite/harness.md](pcb/power-lite/harness.md)) comes first.
7. **Gate E**: train a policy on the measured plant, trusted once the
   simulation reproduces what the robot has shown (#259). A legs policy holds the
   built legs standing (§11); walking and the 17-servo policy are open (#86).

## 14. Design principles

- The servos are the skeleton: geometry comes from the vendor's STEP and
  datasheet, never from photos.
- Measure before you model. The simulation must reproduce what the robot has
  shown before a policy trained in it is trusted (#259).
- Model a term only after the bench has measured it; a guessed
  domain-randomization range makes a policy robust to a thing the robot does
  not do.
- Calibrate the simulation where the question lives, and run the deployed
  actuation chain (lag, dead time, ticks, play) inside every gate.
- Stiffness of the roll chains is the whole game: double-support every roll
  joint, thread-lock horn screws, measure play per joint before the first walk.
- Every relatively-moving pair is enumerated and swept; a pair that is not
  listed is a pair that was never checked.
- Supports are the slicer's job; model printable geometry, not support slabs.
- Every circuit board can be unplugged and replaced: a wire reaches a board
  through a connector (a header for a crimped housing, a screw terminal, a
  binding post, a spade tab), never soldered to it. Choose parts big enough to
  assemble by hand (#385).
- Dynamic tests on hardware need the sim margin first and a go per attempt.

## Source-of-truth files

| what | file |
|---|---|
| every CAD dimension | `cad/v6/dimensions_v6.py` (servo interface from `cad/common/dimensions.py`) |
| the torso | `cad/v6/torso_v9.py` (its `V.TORSO_TOP_Z` and `PCM_*`, `PWRB_*` constants are in `dimensions_v6.py`); the lead routes `cad/v6/lead_lengths.py`; the board figure `cad/v6/torso_figures_v9.py` |
| the parts | `cad/v6/*.py`, exported by `cad/v6/parts_v6.py` (`make cad`): STLs to `build/v6/stl`, STEPs to `build/v6/step` |
| the assembly and ROM gate | `cad/v6/assembly_v6.py`, `cad/v6/check_assembly_v6.py` |
| the plant | `sim/gen_plant_v6.py`, `sim/build_v6_inertia.py` → `build/v6/sim/bimo_biped_v6ar.xml` |
| gait, IK, gates | `sim/static_gait.py`, `sim/v6_kin.py`, `sim/design_gates.py`, `sim/gate_no3250.py` |
| get-up | `sim/getup_v6_shoulder.py` (with `sim/getup_v6.py`) |
| records and evidence | `docs/design-v6/` |
