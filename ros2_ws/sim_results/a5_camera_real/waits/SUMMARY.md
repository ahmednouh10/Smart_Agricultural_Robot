# Where the missions waited (made by tools/a5_sim/mission_waits.py, SIMULATION, do not edit)

80 recorded runs with at least one cut or alignment.

## Shear closing time against what was really cut

| runs | closes | leaf cut: closes, shortest to longest s | no leaf fell: closes, shortest to longest s |
|---|---|---|---|
| camera / clean | 80 | 80, 1.21 to 1.56 | 0 |
| camera / real | 37 | 24, 1.02 to 1.92 | 13, 0.10 to 0.17 |
| ground truth / real | 55 | 55, 1.30 to 1.51 | 0 |

## Looks after a cut (camera, realistic scene)

| look | how often | saw the place (at least 30 %) | confirmed the cut | mean time s | total s |
|---|---|---|---|---|---|
| 1 | 35 | 0 | 0 | 4.7 | 164 |
| 2 | 31 | 28 | 19 | 2.5 | 78 |

## Fine alignment (camera, realistic scene)

| end | how often | total time s |
|---|---|---|
| failed 1 | 8 | 121 |
| failed 2 | 10 | 159 |
| failed 8 | 2 | 5 |
| seen | 16 | 101 |
| unseen | 24 | 387 |

What a limit on the FIRST sight of the stalk would have changed (estimate from the logs, time counted from the start of the alignment):

| limit s | successful alignments that saw the stalk later than this | time saved s |
|---|---|---|
| 3 | 4 of 16 | 484 |
| 4 | 3 of 16 | 442 |
| 5 | 1 of 16 | 395 |
| 6 | 1 of 16 | 359 |
| 8 | 1 of 16 | 287 |
