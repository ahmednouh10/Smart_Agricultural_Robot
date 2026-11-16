| case | math model | simulation | difference % | motor capacity | margin | result |
|---|---|---|---|---|---|---|
| V1 flat 0.2 m/s, empty: axle torque (by construction) | 3.6 N m | 3.63 N m | +0.8 | - | - | PASS |
| V2 5° start, empty: peak axle torque (Eq. 5) | 8.19 N m | 8.61 N m | +5.2 | - | - | PASS |
| V2 5° steady climb, empty: axle torque (Eq. 5, a = 0) | 6.72 N m | 6.73 N m | +0.2 | - | - | PASS |
| V2 5° start, empty: rear normal force (Eq. 6, a = 0.4) | 235 N | 236 N | +0.4 | - | - | PASS |
| V2 5° steady, empty: rear normal force (Eq. 6, a = 0) | 224 N | 224 N | -0.0 | - | - | PASS |
| V3 drive motor torque T_d/(nη), empty | 3.21 N m | 3.38 N m | +5.2 | 14 | 24 % of cap (limit 80 %) | PASS |
| V3 drive motor speed n·v/r, empty | 5.83 rad/s | 5.83 rad/s | -0.0 | 10.5 | 55 % of cap (limit 80 %) | PASS |
| V2 5° start from rest, empty, μ 0.5: climbs? | math (μ≥0.34): climbs; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.4: climbs? | math (μ≥0.34): climbs; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.3: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.25: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): climbs | climbs (v 0.20 m/s, slip 0 %, 1.73 m) | - | - | - | PASS |
| V2 5° start from rest, empty, μ 0.2: climbs? | math (μ≥0.34): slips; traction-only (μ≥0.24): slips | slips (v 0.00 m/s, slip 100 %, 0.00 m) | - | - | - | PASS |
| V1 flat 0.2 m/s, full: axle torque (by construction) | 4.84 N m | 4.85 N m | +0.2 | - | - | PASS |
| V2 5° start, full: peak axle torque (Eq. 5) | 11 N m | 11.5 N m | +4.5 | - | - | PASS |
| V2 5° steady climb, full: axle torque (Eq. 5, a = 0) | 9.04 N m | 9.06 N m | +0.2 | - | - | PASS |
| V2 5° start, full: rear normal force (Eq. 6, a = 0.4) | 386 N | 388 N | +0.4 | - | - | PASS |
| V2 5° steady, full: rear normal force (Eq. 6, a = 0) | 370 N | 370 N | -0.1 | - | - | PASS |
| V3 drive motor torque T_d/(nη), full | 4.32 N m | 4.52 N m | +4.5 | 14 | 32 % of cap (limit 80 %) | PASS |
| V3 drive motor speed n·v/r, full | 5.83 rad/s | 5.83 rad/s | +0.0 | 10.5 | 55 % of cap (limit 80 %) | PASS |
| V2 5° start from rest, full, μ 0.5: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.73 m) | - | - | - | PASS |
| V2 5° start from rest, full, μ 0.4: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V2 5° start from rest, full, μ 0.3: climbs? | math (μ≥0.28): climbs; traction-only (μ≥0.18): climbs | climbs (v 0.20 m/s, slip 0 %, 1.74 m) | - | - | - | PASS |
| V5 steering at standstill: kingpin torque (Eq. 11) | 3.03 N m | 1.41 N m | -54 | 11.9 | 25 % of cap (limit 50 %), from Eq. 11 | NOT VALIDATABLE (point contact: no torsional scrub in ODE); motor OK on Eq. 11 |
| V6 tipping backward, full, arm worst pose (Eq. 12 with this pose; nominal 18.4°) | 17.3 deg | 17.5 deg | +1.4 | - | - | PASS |
| V6 tipping sideways, full, arm worst pose (Eq. 12 with this pose; nominal 33.5°) | 31.4 deg | 31.5 deg | +0.4 | - | - | PASS |
