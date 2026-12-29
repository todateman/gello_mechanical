# Bill of materials: FANUC CRX GELLO

Quantities are for one arm; double them for a dual-arm setup, except where
noted. The purchased parts are the same for all four robots.
[BOM.csv](BOM.csv) lists suppliers and prices in Japan (in Japanese, checked
December 2026).

> **Use a 5 V supply only.** The XL330 is rated for 3.7 to 6.0 V. A 12 V supply
> will destroy it.

## Electronics

| No. | Part | Qty | Notes |
|---|---|---|---|
| E-01 | DYNAMIXEL XL330-M288-T (902-0163-000) | 6 | J1 to J6, IDs 1 to 6. Horn, M2 screws and a 180 mm cable included |
| E-02 | DYNAMIXEL XL330-M077-T (902-0162-000) | 1 | Gripper, ID 7 |
| E-03 | U2D2 (902-0132-000) | 1 | USB to TTL adapter. OpenRB-150 is an alternative |
| E-04 | U2D2 Power Hub Board Set (902-0145-001) | 1 | DC jack is 5.5 x 2.5 mm, centre positive. Not needed with OpenRB-150 |
| E-05 | X3P cable, 240 mm or longer | 3 | J1 to J2, J2 to J3 and J4 to J5. 300 mm recommended for J2 to J3 on the CRX-10iA/L and 20iA/L |
| E-06 | 5 V 3 A regulated power supply | 1 | Centre positive |
| E-07 | USB data cable for the U2D2 | 1 | USB-C or Micro-B, depending on the U2D2 version. Recent ones include it |
| E-08 | DC plug adapter, 5.5 x 2.1 mm to 5.5 x 2.5 mm | 1 | Only if the E-06 plug is 5.5 x 2.1 mm |

The FPX330-H101 frame is not needed.

## Hardware

| No. | Part | Qty | Used for |
|---|---|---|---|
| H-01 | M2x6 tapping screw | 28 | Servo horns. Included with the servos |
| H-02 | M2x8 tapping screw | 28 | Servo bodies. Included with the servos |
| H-03 | M3x10 socket head cap screw | 4 | Support ring to base |
| H-04 | M3 hex nut (5.5 mm across flats) | 4 | Pockets under the base |
| H-05 | M5x25 socket head cap screw | 4 | Base to wedge (wedge only) |
| H-06 | M5 hex nut (8 mm across flats) | 4 | Pockets in the wedge (wedge only) |
| H-07 | M5 flat washer | 4 | On top of the base (wedge only) |
| H-08 | C or F clamp, 50 mm opening or more | 2 | Fixing to the table. The 5.5 mm holes also take M5 bolts |
| H-09 | Light tension spring, 15 to 18 mm free length, or rubber band | 1 | Trigger return |
| H-10 | Rubber bands #16, 60 mm folded length, 1.1 x 1.1 mm | 6 | Gravity compensation at J2 (up to 4) and J3 (2) |
| H-11 | Cable ties, 2.5 x 100 mm | 10 | Cables and U2D2 |
| H-12 | PTFE tape or silicone grease (optional) | | Sliding face of the support ring |
| H-13 | M4x25 button head cap screw (ISO 7380) | 1 | Band spool to the tail of `04_L2` |
| H-14 | M4 hex nut | 1 | On the band spool |

## Printed parts

Masses are estimates for PLA at 40 % infill, without supports. The denser
`03_L1` and `04_L2` settings recommended in the README add to them.

### Common parts (`stl_models/common/`)

| Part | Size (mm) | Mass (g) |
|---|---|---|
| `01_base` | 160 x 100 x 8 | 97 |
| `02_j1_support_ring` | 83 x 83 x 25.8 | 16 |
| `08_gripper_handle` | 42 x 104.5 x 43.5 | 34 |
| `09_gripper_trigger` | 29.5 x 60 x 15 | 5 |
| `10_wedge_30deg` (optional) | 160 x 126.6 x 62 | 219 |
| `11_band_spool` | 12 x 12 x 15.5 | 1 |

### Links (print one set)

| Folder | Robot | Links `03_L1` to `07_L5` (g) | Total without / with wedge (g) |
|---|---|---|---|
| `crx5ia` | CRX-5iA | 173 | 324 / 544 |
| `crx10ia` | CRX-10iA | 172 | 323 / 542 |
| `crx10ia_l_and_20ia_l` | CRX-10iA/L, CRX-20iA/L | 162 | 313 / 533 |
