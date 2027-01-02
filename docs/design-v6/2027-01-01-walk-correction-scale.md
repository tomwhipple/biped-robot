# A smaller correction at play time, and why cables topple the walk (2027-01-01)

*#417, #263. Follows [the open-floor falls](2027-01-01-open-floor-falls.md) and
[the longer reach with a range sensor](2027-01-01-walk-v10r-range.md). CPU simulation only, servos as measured, no
training, nothing on the robot. All on `analytic7`. Students: the candidate `robot_v9_walk_r7_labc_s128r24d1` and seed 87's
`robot_v9_walk_r7_labc_s3_s128r24d2`.*

**Answer: leave the correction at full size, and leave the controller as it is.**

- **A smaller correction makes the candidate worse.** At half size, falls on the five room cards go from 61 to 101 of 1280,
  falls under kicks from 34 to 66 of 384, and the compass probes held from 8 to 3 of 18 (seed 87: 5 to 3). At 0.75 the
  kicks and the compass are already worse. Nothing measured got better.
- **The open-floor gain does not carry over to R7.** On 128 fresh draws with splayed roll zeros, four R7 students fell 3
  times in 512 at full size and 7 times at half. R7 hardly falls there, so there is nothing to win. The earlier 22 → 3 came
  from draws picked because they fell, and from students of other recipes (R12, R17, R19, R20).
- **Most cable falls come from standing on the cable, not from tripping over it.** In 76 of 109 falls the robot had just put its
  weight on a foot with the cable under it; in 18 the cable stopped the foot. The sole is about as long as a step, so a
  foot lands on the cable in nearly every crossing.
- **Two controller settings against that did nothing:** 72 cable falls of 512 as it is, 71 and 73 with them.

## 1. The correction scale

The policy's action is multiplied by the scale before the simulator sees it, so the policy also sees the scaled value as its
last action, as in the open-floor record. Scales 1, 0.75, 0.5 and 0 were fixed in advance, with the rule for a winner: fewest
falls over rooms, splayed floor and kicks, with no fewer probes held. None qualified, so there was nothing to confirm on
fresh seeds.

Falls, both students on the same episodes. At scale 0 every student is the same controller, so that column is one run.

| card | 1.0 | 0.75 | 0.5 | 0 | *1.25, added later* |
|---|---|---|---|---|---|
| wander, of 256 | **24** | 29 | 37 | 20 of 128 | *26* |
| cables, of 256 | **37** | 44 | 58 | 43 of 128 | *64* |
| push, of 256 | **0** | 0 | 2 | 5 of 128 | *14* |
| line, of 256 | **0** | not run | 3 | not run | *not run* |
| route, of 256 | **0** | not run | 1 | not run | *not run* |
| repeated kicks of 0.03–0.3 m/s, of 128 | **20** | 33 | 38 | 18 of 64 | *19* |
| one kick of 0.2–0.3 m/s, of 128 | **3** | 4 | 6 | 4 of 64 | *4* |
| one kick of 0.3–0.4 m/s, of 128 | **11** | 18 | 22 | 12 of 64 | *13* |
| open floor, splay above 2.5°, four students, of 512 | **3** | 5 | 7 | 3 of 128 | *not run* |
| compass probes held of 18, candidate / seed 87 | **8 / 5** | 3 / 4 | 3 / 3 | 2 | *not run* |
| compass episodes held of 288, candidate / seed 87 | **144 / 116** | 72 / 84 | 64 / 73 | 64 | *not run* |

The candidate alone on the five room cards: 28 of 640 at full size, 49 at half. Seed 87: 33 and 52.

Change in falls against full size, episode by episode (95 % interval from resampling episodes, both students of an episode
together; p from a sign test):

| | 0.75 | 0.5 | *1.25* |
|---|---|---|---|
| wander + cables (512) | +12 [−8, +32], p 0.26 | **+34 [+12, +56], p 0.002** | *+29 [+9, +50], p 0.006* |
| all kicks (384) | **+21 [+10, +33], p 0.0005** | **+32 [+16, +49], p < 10⁻⁴** | *+2 [−11, +15], p 0.86* |
| splayed open floor (512) | +2 [−2, +6], p 0.62 | +4 [−3, +14], p 0.29 | |

- **What the correction does:** it keeps the robot up when something outside pushes it (kicks, cables, walls), and it
  speeds up sideways and diagonal walks. Without it the robot sidesteps left at 0.26 of the commanded speed instead of 0.53,
  and walks the straight diagonals a fifth to two fifths slower.
- **The compass loses by speed, not by falls:** the only fall in any probe was one at scale 0. `analytic7` holds few probes at any scale, because
  its own reach is short. A probe counts as held at 12 of 16 robots.
- **Splayed floor:** the 95 % range at full size is 0.2–1.7 %. All three falls are seed 89's. The draws are the first 128
  after episode 255 with a splay above 2.5°, chosen before any episode was run.
- **1.25 was added after seeing that falls rise as the scale drops**, so it is exploratory. It is worse too, on cables and on
  the open floor. Full size, as trained, is the best of the five.

## 2. What makes a cable trip a fall

Each foot was logged against the 7 mm cable on every tick: height, load, and where the cable touches it. Both students at
full size, 768 crossings (episodes 0–383), 109 falls. One row is one step at the cable:

| what the cable did to the step | steps | falls that followed within 1.5 s | sole's peak height, median |
|---|---|---|---|
| **stood on:** the cable carried part of the foot's load | 1541 | **76 (4.9 %)** | 9.4 mm |
| **blocked:** the cable met the foot's front edge, and it went less than half a normal step | 114 | 18 (15.8 %) | 4.6 mm |
| brushed | 1372 | – | 9.8 mm |
| clean | 776 | – | 8.3 mm |

A fall is only ever assigned to one of the first two kinds. The other 15 falls had neither in the 1.5 s before. I read the cause from episodes 0–127; the other 512 alone say the same (54 stood on, 9 blocked,
9 neither, of 72).

- **Landing on it is the main cause, and it is unavoidable without seeing the cable.** One foot travels about 135 mm a step.
  Its pads alone span 129 mm and the plate reaches about 35 mm further. Two steps per crossing end on the cable.
- **Where the cable lies under the foot matters most.** Under the rear half of the middle (a quarter to half of the way from heel
  pads to toe pads), 11 % of steps end in a fall (22 of 201). Under the toe pads or ahead of them, 1.2 % (6 of 480); everywhere else 5–6 %. The foot
  rocks on the ridge: before a fall the torso's lean grows from 4.8° to 11.7° during the next step, against 3.1° to 4.3°
  otherwise.
- **Clearance is the smaller cause.** Of steps that peak below 4 mm, 11 % are blocked; above 7 mm, 1–2 %. It explains at most
  the 18 blocked falls.
- **A dragged, loaded foot goes with being blocked, but does not decide the fall.** In blocked swings the floor still carries
  3.7 N of the foot, against 1.8 N in the steps that end on the cable. Blocked steps that fall carry no more of it than
  those that do not (3.4 and 4.0 N).

**Lifting higher or earlier was not tried again.** Section 26.2 of
[the walking record](2026-12-22-walk-ref-analytic.md) did, with a toe-compensated lift as well: all did worse. That fits the
cause found here, since a higher foot still comes down on the cable.

**Two settings against the rocking**, fixed before either was run, on episodes not used to find the cause (128–383):

| | cable falls of 512 | saved / lost | net | splayed open floor, of 256 | probes held |
|---|---|---|---|---|---|
| `analytic7` | 72 | | | 0 | 8 / 5 |
| stance ankle gain `fb_ka` 0.25 → 0.4 | 71 | 36 / 35 | −1 [−18, +16] | 1 | 8 / 5 |
| torso pitch gain `fb_kh` 0.25 → 0.4 | 73 | 29 / 30 | +1 [−15, +17] | 0 | 8 / 5 |

The candidate gains a little from both (40 falls → 31 and 34) and seed 87 loses as much (32 → 40 and 39). That is noise. It also
settles `fb_ka` 0.4, which section 26.2 had left open.

## What is left for cables

1. **Measure the real cables** (#417, robot step 4). The simulated one is rigid, round and 7 mm high. A soft or flat one would
   not make a ridge, and these falls may not exist on the robot.
2. **See the cable and place the foot.** With the cable under the toes or ahead of the foot, a step falls about an
   eighth as often as with it under the rear middle. That needs a sensor that sees a 7 mm object on the floor.

More gain tuning is not worth the time.

## Doubts

- Two students for most cards. They disagree on 0.75 in the room (+12 and 0) and agree elsewhere.
- **The steps are sorted by rule.** "Stood on" is also what most steps that go well do. It is the last thing before the fall, not
  a proof of its cause. The link with where the cable lies is the stronger evidence, but I looked at it after the fact.
- Contacts are read at the end of each 20 ms tick, so short touches are missed.

**Cut for time:** 16 robots a compass probe instead of 32; 64 episodes of each kick probe instead of 128; `line_1m` and
`lab_route` at 0.75 and 0; the plain servos.

## Run it again

```sh
make plant-data policy
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES= OMP_NUM_THREADS=1
R=robot_v9_walk_r7_labc; C=${R}_s128r24d1; S=${R}_s3_s128r24d2; A=analytic7
X=$A,$A@scale=0.75,$A@scale=0.5; F=".venv/bin/python sim/walk_room_falls.py"
$F run /tmp/card.jsonl --runs $C,$S --refs $X --feet /tmp/feet                                       # the five room cards
$F run /tmp/kicks.jsonl --runs $C,$S --refs $X --scen kicks,kick1_02,kick1_03 --seeds 0:64
$F draws /tmp/splay.json --runs $C --seeds 256:1500 --min 2.5 --n 128                                # splayed draws
$F run /tmp/splay.jsonl --runs $C,$S,${R}_s4_s128r24d1,${R}_s5_s128r24d1 --refs $X --scen push_gauntlet --seeds @/tmp/splay.json
GRADE_ACTION_SCALE=0.5 GRADE_WALK_REF=$A COMPASS=only WORKERS=8 RUNS=$C,$S \
   .venv/bin/python experiments/policy/shaper-train/grade.py 16 /tmp/bar.json                         # RUNS=zero:$C for scale 0
$F run /tmp/cables.jsonl --runs $C,$S --refs $A,$A@fb_ka=0.4,$A@fb_kh=0.4 --scen lab_cables --seeds 128:384 --feet /tmp/feet3
$F compare /tmp/card.jsonl                                                                           # falls, saved / lost
.venv/bin/python sim/walk_cable_feet.py /tmp/feet /tmp/feet3 --pool --like __analytic7__              # steps at the cable
.venv/bin/python -m pytest tests/test_walk_correction_scale.py
```
