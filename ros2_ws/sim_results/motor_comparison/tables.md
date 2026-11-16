### E1
| drive | tanks | distance in 120.8 s (vs 24.16 m) | mean speed [m/s] | mean / peak wheel torque [N·m] | motor torque, % of rated | mean normal force RL [N] | mean wheel ang. vel. [deg/s] |
|---|---|---|---|---|---|---|---|
| OLD 32GP-31ZY 30 rpm, 1:1 | empty | 24.10 m (-0.3 %) | 0.200 | 1.80 / 2.46 | 4.24 N·m = 127 % | 102.3 | 111.0 |
| NEW 2x 36GP-555 118 rpm, 5:1 | empty | 24.10 m (-0.2 %) | 0.200 | 1.80 / 2.46 | 0.85 N·m = 39 % | 102.2 | 111.0 |
| OLD 32GP-31ZY 30 rpm, 1:1 | full | 20.71 m (-14.3 %) | 0.171 | 2.42 / 3.11 | 5.70 N·m = 171 % | 170.4 | 95.4 |
| NEW 2x 36GP-555 118 rpm, 5:1 | full | 24.10 m (-0.3 %) | 0.199 | 2.43 / 3.31 | 1.14 N·m = 53 % | 170.6 | 111.0 |

### E2
| drive (constant rated motor torque) | μs (sim μ) | displacement [m] | max linear velocity [m/s] | normal force [N] | wheel torque [N·m] | angular velocity [deg/s] |
|---|---|---|---|---|---|---|
| OLD 32GP-31ZY 30 rpm, 1:1, T_m = 3.34 N·m | 0.5 | 0.029 | 0.000 | 102.5 | 1.419 | 0.1 |
| OLD 32GP-31ZY 30 rpm, 1:1, T_m = 3.34 N·m | 0.4 | 0.030 | 0.001 | 102.5 | 1.419 | 0.1 |
| OLD 32GP-31ZY 30 rpm, 1:1, T_m = 3.34 N·m | 0.3 | 0.030 | 0.002 | 102.4 | 1.419 | 0.1 |
| NEW 2x 36GP-555 118 rpm, 5:1, T_m = 2.16 N·m | 0.5 | 27.152 | 0.235 | 102.2 | 1.803 | 125.0 |
| NEW 2x 36GP-555 118 rpm, 5:1, T_m = 2.16 N·m | 0.4 | 27.152 | 0.235 | 102.3 | 1.803 | 125.0 |
| NEW 2x 36GP-555 118 rpm, 5:1, T_m = 2.16 N·m | 0.3 | 27.152 | 0.235 | 102.3 | 1.803 | 125.0 |

### 5° climb (dominance check)
| drive | fill | sim speed on 5° [m/s] | model [m/s] | sim motor torque, % rated | model % rated |
|---|---|---|---|---|---|
| old | empty | 0.113 | 0.113 | 237 % | 237 % |
| old | full | 0.040 | 0.040 | 319 % | 319 % |
| new | empty | 0.199 | 0.199 | 73 % | 73 % |
| new | full | 0.180 | 0.180 | 99 % | 99 % |
