#!/bin/sh
# The gate's tables on the mass-split plant (#364; README "Round 9"; docs/design-v6/2026-11-29-mass-split.md),
# beside the same tables on the measured-sole plant as is and with MASS_SYM (the same 1621 g, split as the
# CAD sums put it plus an 83 g pack). CPU only, ~15 min on 8 workers.
#   sh experiments/policy/weight-transfer-gate/run_split364.sh       # from the repo root; needs `make plant policy`
# Writes results/split364/*.md (+ .json).
set -e
export JAX_PLATFORMS=cpu CUDA_VISIBLE_DEVICES=
cd "$(dirname "$0")"
PY=../../../.venv/bin/python
W=${WORKERS:-8}
O=results/split364
mkdir -p $O
SPLIT_XML=bimo_biped_v6legs_meas_sole_split.xml
MS="torso_kg=0.4855,pack=0.083,zoff_La=0"      # gate_common.MASS_SYM
SP="torso_kg=0.5051,zoff_La=0"                 # gate_common.SPLIT (on the split XML)
SER="ser_ankle=17.75,ser_hip=11.0"             # round 3's clamp refit springs
# the same as ladder.py plant specs ('|' between terms)
MSP="torso_kg=0.4855|pack=0.083|zoff_La=0"; SPP="torso_kg=0.5051|zoff_La=0"; SERP="ser_ankle=17.75|ser_hip=11.0"
# check 1: the one-leg protocol (10-24 / 10-25) and the clamp
$PY check1_oneleg.py --plants train,train:lash2.0,grade --workers $W --md $O/check1_asis.md --json $O/check1_asis.json > /dev/null
$PY check1_oneleg.py --plants train,train:lash2.0,grade --terms "$MS" --workers $W --md $O/check1_mass_sym.md --json $O/check1_mass_sym.json > /dev/null
GATE_XML=$SPLIT_XML $PY check1_oneleg.py --plants train,train:lash2.0,grade --terms "$SP" --workers $W --md $O/check1_split.md --json $O/check1_split.json > /dev/null
# check 2: the 11-09 prec16 stride under the robot's command (closed loop), its goals and its joints (open loop)
$PY check2_replay.py --plants grade,train --schedules record --seeds 8 --workers $W --md $O/check2_asis.md --json $O/check2_asis.json > /dev/null
$PY check2_replay.py --plants grade,train --schedules record --seeds 8 --terms "$MS" --workers $W --md $O/check2_mass_sym.md --json $O/check2_mass_sym.json > /dev/null
GATE_XML=$SPLIT_XML $PY check2_replay.py --plants grade,train --schedules record --seeds 8 --terms "$SP" --workers $W --md $O/check2_split.md --json $O/check2_split.json > /dev/null
GATE_XML=$SPLIT_XML $PY check2_replay.py --plants grade,train --schedules "" --seeds 0 --workers $W --md $O/check2_split_open.md > /dev/null   # the bare XML: goals + joints
# round 3: the 2026-11-10 scale ladder, and the 2026-11-10 stride
$PY ladder.py --plants "grade,grade:$MSP,grade:$MSP|$SERP,train:$MSP" --workers $W --md $O/ladder_meas_sole.md --json $O/ladder_meas_sole.json > /dev/null
GATE_XML=$SPLIT_XML $PY ladder.py --plants "grade:$SPP,grade:$SPP|$SERP,train" --workers $W --md $O/ladder_split.md --json $O/ladder_split.json > /dev/null
$PY check2_replay.py --stride3 --seeds 8 --workers $W --stride3-plants "MASS_SYM=$MS;MASS_SYM + springs=$MS,$SER" --md $O/stride3_mass_sym.md --json $O/stride3_mass_sym.json > /dev/null
GATE_XML=$SPLIT_XML $PY check2_replay.py --stride3 --seeds 8 --workers $W --stride3-plants "SPLIT=$SP;SPLIT + springs=$SP,$SER" --md $O/stride3_split.md --json $O/stride3_split.json > /dev/null
# grade.py's weight-transfer columns (prec16, prec37) on MASS_SYM / SPLIT, with and without the springs
$PY wt_grade.py 8 --round 364 --workers $W --md $O/wt_grade.md --json $O/wt_grade.json > /dev/null
