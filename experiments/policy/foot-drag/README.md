# Foot drag: does the swing foot clear the floor? (2026-12-22, #137)

`foot_drag.py` measures, on `steps5 0.24 robot`, how much of the middle half of each foot's swing it still carries weight
(**drag**) and how far its lowest pad rises (**clear**). `grade.py`'s `lift_cm` is the sole's centre and reads 1-2 cm for a
tilted foot whose edge is on the floor. `NOSCUFF=R` makes one foot frictionless during its swing (the counterfactual).

First use, plant C (roll play + inset sole), six policies that spin, 4 seeds:

| | body-rate trips |
|---|---|
| as is | 21 / 24 |
| right foot slippery in its swing | 0 / 24 |
| left foot slippery in its swing | 22 / 24 (exploratory version of the script) |

IL students at seeds 129-134 (18, 3 seeds): drag R 0.38, L 0.36; clear R 2.8 mm, L 1.4 mm.
These have the run's own sag under plant C as well. With `GRADE_ONE_YIELD=1` (one yield model): 18 / 0 / 21 of 24, and drag R 0.30, L 0.30;
clear R 2.6 mm, L 2.0 mm ([record](../../../docs/design-v6/2026-12-23-one-yield-legs-verdicts.md)).

Verdicts and what followed: the ledger, `docs/design-v6/getup-campaign-2026-10.md`, "Night of 2026-12-21".
