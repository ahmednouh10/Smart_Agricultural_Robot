### base_link components (base_link frame; COM in mm)

| group | part | material | volume source | volume [cm³] | mass [kg] | COM x, y, z |
|---|---|---|---|---|---|---|
| diff | open bevel differential, sized (i=3, m2.5 gears + Al housing; drivetrain_sizing.py) | sized | CAT (typical datasheet, not verified); placed on CAD shell | 438.0 | 2.390 | -191, -5, -104 |
| drive | drive gearmotor 12 V DC planetary 57 mm, >=7 N.m @ 85 rpm, + mount (sized) | catalog/est | CAT/EST: not in CAD | - | 1.200 | -105, -30, -120 |
| electronics | 5x TB6600 stepper drivers | catalog/est | CAT (typical) | - | 0.900 | 300, 154, 100 |
| electronics | BTS7960 + ESP32 + 2x DC-DC + fuses/terminals | catalog/est | CAT/EST | - | 0.400 | 300, 122, 100 |
| electronics | on-robot supply cable 2 m 2x6 mm2 + strain relief | catalog/est | EST (Cu 53.8 g/m/conductor) | - | 0.300 | -330, 0, 200 |
| electronics | Jetson Orin Nano devkit | catalog/est | CAT (typical) | - | 0.180 | 300, 167, 100 |
| electronics | Raspberry Pi 4 + case | catalog/est | CAT (typical) | - | 0.100 | 300, 197, 100 |
| fluid | 5x Janatics 12 V solenoid valve | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 599.0 | 1.250 | -100, 122, 167 |
| fluid | 12 V diaphragm pump (Pump-1 + mask-1) | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 724.0 | 0.750 | -95, -114, 48 |
| fluid | manifold, pipes, hoses (PVC) | PVC | CAD STL volume | 223.9 | 0.313 | -59, 108, 124 |
| fluid | valve bracket (tank_mount), printed | PLA_eff | CAD STL volume | 320.1 | 0.218 | -53, 122, 87 |
| frame | rear-bay U-frame (sides) | Al6061 | CAD STL volume | 720.0 | 1.944 | -201, -5, 155 |
| frame | lower chassis frame (SQUARE_CUBIC_ASSIMBLY) | Al6061 | CAD STL volume | 582.4 | 1.572 | 0, 0, -39 |
| frame | rear Pi-frame (back-1) | Al6061 | CAD STL volume | 339.9 | 0.918 | -335, -5, 303 |
| frame | 20x20 profile bars | Al6061 | CAD STL volume | 287.3 | 0.776 | 45, 0, -19 |
| frame | under-floor cross members | Al6061 | CAD STL volume | 173.1 | 0.467 | 0, -1, -55 |
| frame | rear axle bearing rails (rear_bearing_housing) | Al6061 | CAD STL volume | 156.8 | 0.423 | -189, 0, -99 |
| frame | front steering side plates | Al6061 | CAD STL volume | 132.0 | 0.356 | 174, -0, -90 |
| frame | tower diagonal brace | Al6061 | CAD STL volume | 120.6 | 0.326 | -174, -5, 603 |
| frame | door hinges / corner blocks | steel | CAD STL volume | 28.1 | 0.221 | -335, -5, 227 |
| hardware | frame fasteners, T-nuts, corner brackets | catalog/est | EST | - | 0.600 | -50, 0, 50 |
| hardware | small hardware (screws, fittings) | steel | CAD STL volume | 15.9 | 0.125 | -72, -29, 35 |
| missing | enclosure panels, doors, table, tank enclosure (not exported) | catalog/est | EST: 0.62 m2 x 1 mm steel | - | 0.974 | -200, 0, 230 |
| missing | SK8 x4, 605ZZ x5, GT2 pulley, collars, shoulder screws, nuts (in assembly, not exported) | catalog/est | EST from part names | - | 0.250 | 34, 0, 700 |
| motor | lift stepper NEMA 23 (76 mm body) | catalog | CAT (typical datasheet, not verified); placed on CAD shell | 290.8 | 1.000 | 34, -3, 63 |
| sheet | floor deck sheet + edge frame (sheet2/support) | steel | CAD STL volume | 1155.9 | 1.815 | 51, 30, 14 |
| sheet | front bulkhead panel + frame (five_hole_back_side / sides) | steel | CAD STL volume | 916.6 | 1.440 | -10, -5, 303 |
| sheet | top deck sheet (top-1) | steel | CAD STL volume | 544.8 | 0.856 | -139, -10, 432 |
| steering | steering stepper NEMA 17 (48 mm) + belt | catalog/est | CAT/EST: not in CAD | - | 0.400 | 262, -110, -95 |
| steering | steering linkage Steering (frozen, visual-only) | steel | CAD STL volume (signed tetrahedra) | 35.3 | 0.277 | 261, 21, -123 |
| steering | steering linkage SJ1 (frozen, visual-only) | steel | CAD STL volume (signed tetrahedra) | 14.6 | 0.115 | 178, -7, -108 |
| steering | steering timing pulley (3709N25) | Al6061 | CAD STL volume | 29.9 | 0.081 | 262, -61, -124 |
| steering | steering threaded rod M8 (99055A314) | steel | CAD STL volume | 7.9 | 0.062 | 262, 1, -124 |
| steering | steering linkage SJ M1 (frozen, visual-only) | Al6061 | CAD STL volume (signed tetrahedra) | 12.6 | 0.034 | 143, 20, -126 |
| steering | steering linkage SJ M2 (frozen, visual-only) | Al6061 | CAD STL volume (signed tetrahedra) | 12.6 | 0.034 | 124, -90, -135 |
| steering | steering bearing housings | Al6061 | CAD STL volume | 10.0 | 0.027 | 262, 0, -119 |
| tanks | pesticide tank 1 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, 180, 160 |
| tanks | pesticide tank 2 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, 60, 160 |
| tanks | pesticide tank 3 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, -60, 160 |
| tanks | pesticide tank 4 (empty, HDPE 3 L) | catalog/est | CAT/EST | - | 0.300 | -250, -180, 160 |
| tower | C-beam lift column (clargebeam) | Al6061 | CAD STL volume | 502.0 | 1.356 | 22, -2, 471 |
| tower | tower top bracket (carrier1/beamstarting) | Al6061 | CAD STL volume | 218.4 | 0.590 | 12, -5, 749 |
| tower | lift guide shafts 8 mm | steel | CAD STL volume | 69.1 | 0.543 | 33, -2, 373 |
| tower | lift lead screw T8 (spindle) | steel | CAD STL volume | 46.5 | 0.365 | 34, -3, 460 |
| tower | lift motor mount + coupling (motor_mount) | Al6061 | CAD STL volume | 78.5 | 0.212 | 29, -3, 149 |
| wiring | wiring harness (motors, sensors, valves) | catalog/est | EST | - | 0.800 | -80, 0, 150 |
| **sum** | | | | | **28.159** | |

### other links (bottom-up estimate; arm links then scaled to the spreadsheet masses)

| link | part | material | volume [cm³] | est. mass [kg] |
|---|---|---|---|---|
| RR WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| RR WHEEL | wheel drums/disk | Al6061 | 63.5 | 0.172 |
| RR WHEEL | half-shaft (transimission_shaft) | steel | 18.3 | 0.144 |
| RL WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| RL WHEEL | wheel drums/disk | Al6061 | 63.5 | 0.172 |
| RL WHEEL | half-shaft (transimission_shaft) | steel | 18.3 | 0.144 |
| FL WHEEL | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| FL WHEEL | wheel drums | Al6061 | 32.8 | 0.088 |
| FL WHEEL | flange bearing BFH12 | steel | 13.5 | 0.106 |
| FR wheel | solid rubber tyre (rupper) | rubber | 1082.7 | 1.245 |
| FR wheel | wheel drums | Al6061 | 32.8 | 0.088 |
| FR wheel | flange bearing BFH12 | steel | 13.5 | 0.106 |
| SJ L | knuckle (steering_angel, housings) | Al6061 | 48.0 | 0.130 |
| SJ R | knuckle (steering_angel, housings) | Al6061 | 48.0 | 0.130 |
| PRISMATIC | carriage body incl. 2x NEMA17 (shell merges motors) | catalog | 395.1 | 0.680 |
| PRISMATIC | 3-hole plate | Al6061 | 26.3 | 0.071 |
| PRISMATIC | SCS8UU linear bearings | catalog | 29.9 | 0.090 |
| PRISMATIC | pulleys, shafts, screws | steel | 9.9 | 0.078 |
| R1 | link1 plate | Al6061 | 77.9 | 0.210 |
| R1 | GT2 60T pulley | Al6061 | 14.5 | 0.039 |
| R2 | link2 plate | Al6061 | 83.0 | 0.224 |
| R2 | NEMA 11 + bracket | catalog | 33.0 | 0.150 |
| R2 | GT2 60T pulley | Al6061 | 14.5 | 0.039 |
| R2 | screws | steel | 0.1 | 0.000 |
| R3 | cutter body, gears, gear pushers (PLA) | PLA_eff | 103.2 | 0.070 |
| R3 | RealSense D405 + mount | catalog | 52.8 | 0.060 |
| R3 | shear servo MG996R-class (in servo holder) | catalog | - | 0.055 |
| RIGHT BLADE | grip arm + linkage (PLA) | PLA_eff | 14.3 | 0.010 |
| LEFT BLADE | grip arm + linkage (PLA) | PLA_eff | 14.1 | 0.010 |

| arm link | bottom-up [kg] | spreadsheet [kg] | scale applied |
|---|---|---|---|
| PRISMATIC | 0.919 | 0.447 | 0.486 |
| R1 | 0.250 | 0.219 | 0.877 |
| R2 | 0.414 | 0.234 | 0.565 |
| R3 | 0.185 | 0.256 | 1.382 |
| RIGHT BLADE | 0.010 | 0.013 | 1.382 |
| LEFT BLADE | 0.010 | 0.013 | 1.382 |
