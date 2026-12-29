# Bill of materials: FANUC CRX GELLO, STS3215 version

Quantities are for one arm; double them for a dual-arm setup. The purchased
parts are the same for all four robots, except for the split upper arm.
[BOM.csv](BOM.csv) lists suppliers and prices in Japan (in Japanese, checked
December 2026).

> **Never connect a 12 V supply.** The C001, C044 and C046 are 7.4 V servos
> (4.0 to 7.4 V). Use a regulated 5 V supply.

## Electronics

| No. | Part | Qty | Notes |
|---|---|---|---|
| E-01 | FEETECH STS3215-C001 (7.4 V, 1:345) | 1 | J2, ID 2. Horn, M3x6 and M2x6 screws and a 150 mm cable included |
| E-02 | FEETECH STS3215-C044 (7.4 V, 1:191) | 2 | J1 and J3, IDs 1 and 3. C046 is an alternative |
| E-03 | FEETECH STS3215-C046 (7.4 V, 1:147) | 4 | J4 to J6 and gripper, IDs 4 to 7 |
| E-04 | Waveshare serial bus servo driver board (25514) | 1 | USB-C, 5.5 x 2.1 mm DC jack. Alternatives: Seeed bus servo driver board for XIAO, FEETECH FE-URT-2 |
| E-05 | 5 V 4 A regulated power supply | 1 | 5.5 x 2.1 mm plug, centre positive |
| E-06 | 5264-3P servo cable, 300 mm | 3 | J1 to J2, J2 to J3 and J4 to J5 |
| E-07 | USB-A to USB-C data cable | 1 | Charge-only cables do not work |

## Hardware

| No. | Part | Qty | Used for |
|---|---|---|---|
| H-01 | M3x6 machine screw | 31 | Servo horns except J2 (24) and horn centres (7). Included with the servos |
| H-02 | M2x6 tapping screw | 28 | Servo bodies. Included with the servos |
| H-03 | M3x10 socket head cap screw | 8 | Support ring to base (4) and J2 horn (4). 4 more for the split `04_L2` |
| H-04 | M3 hex nut (5.5 mm across flats) | 4 | Pockets under the base. 4 more for the split `04_L2` |
| H-05 | M5x25 socket head cap screw | 4 | Base to wedge (wedge only) |
| H-06 | M5 hex nut (8 mm across flats) | 4 | Pockets in the wedge (wedge only) |
| H-07 | M5 flat washer | 4 | On top of the base (wedge only) |
| H-08 | C or F clamp, 50 mm opening or more | 2 | Fixing to the table. The 5.5 mm holes also take M5 bolts |
| H-09 | Light tension spring, 15 to 18 mm free length, or rubber band | 1 | Trigger return |
| H-10 | Rubber bands #16, 60 mm folded length, 1.1 x 1.1 mm | 10 | Gravity compensation at J2 (up to 8) and J3 (2) |
| H-11 | Cable ties, 2.5 x 100 mm | 10 | Cables and driver board |
| H-12 | M4x25 button head cap screw (ISO 7380) | 1 | Band spool to the tail of `04_L2` |
| H-13 | M4 hex nut | 1 | On the band spool |

## Printed parts

Masses are estimates for PLA at 40 % infill, without supports.

### Common parts (`stl_models/common/`)

| Part | Size (mm) | Mass (g) |
|---|---|---|
| `01_base` | 190 x 130 x 9 | 168 |
| `02_j1_support_ring` | 112 x 112 x 34.5 | 28 |
| `05_L3_elbow_bracket` | 73.2 x 38.4 x 47.5 | 23 |
| `08_gripper_handle` | 46 x 116.5 x 54.1 | 50 |
| `09_gripper_trigger` | 33.5 x 69.5 x 16.5 | 7 |
| `10_wedge_30deg` (optional) | 190 x 152.6 x 77 | 358 |
| `11_band_spool` | 12 x 12 x 15.5 | 1 |

### Links (print one set)

| Folder | Robot | `03_L1`, `04_L2`, `06_L4`, `07_L5` (g) | Total without / with wedge (g) |
|---|---|---|---|
| `crx5ia` | CRX-5iA | 242 | 519 / 877 |
| `crx10ia` | CRX-10iA | 241 | 518 / 876 |
| `crx10ia_l_and_20ia_l` | CRX-10iA/L, CRX-20iA/L | 257 | 533 / 892 |

`04a` and `04b` replace `04_L2` on beds smaller than 256 x 256 mm.
