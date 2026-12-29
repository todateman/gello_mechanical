# FANUC CRX series (CRX-5iA / 10iA / 10iA/L / 20iA/L)

<img src="renders/all_models_comparison.png" width="900">

GELLO leader-arm parts for four FANUC CRX collaborative robots. Link lengths
are the `l_*` values of FANUC's official URDFs
([fanuc_description](https://github.com/FANUC-CORPORATION/fanuc_description))
multiplied by a scale factor α. Everything that touches hardware (servo
pockets, screw patterns, plate thickness) stays 1:1.

> **Status:** checked in CAD only. These parts have not yet been confirmed by
> printing, assembling and driving a real robot. See
> [Verification](#verification).

## Models

All models share the base, J1 support ring, gripper handle, trigger and
optional wedge. Only the five links `03_L1` to `07_L5` differ. CRX-10iA/L and
CRX-20iA/L use the same links.

| | CRX-5iA | CRX-10iA (CRX-10/12A) | CRX-10iA/L and CRX-20iA/L |
|---|---|---|---|
| Link folder | `crx5ia` | `crx10ia` | `crx10ia_l_and_20ia_l` |
| Scale α | 0.45 | 0.35 | 0.30 |
| `l_base`, base to J2 axis (real → leader, mm) | 185 → 83.25 | 245 → 85.75 | 245 → 73.5 |
| `l_2`, upper arm | 410 → 184.5 | 540 → 189.0 | 710 → 213.0 |
| `l_4`, forearm | 430 → 193.5 | 540 → 189.0 | 540 → 162.0 |
| `l_5`, wrist offset along the J5 axis | 130 → 58.5 | 150 → 52.5 | 150 → 45.0 |
| `l_6`, J5 axis to flange | 145 → 65.25 | 160 → 56.0 | 160 → 48.0 |
| Reach | 993.5 → 447.1 | 1249.0 → 437.2 | 1418.0 → 425.4 |

J4 rolls about the forearm, and the `l_5` offset makes the wrist
non-spherical, as on the real arm.

## Files

- [`stl_models/`](stl_models): STLs in print orientation. Print everything in
  `common/` (the wedge is optional) plus **one** link folder for your robot.
- [`Gello_CRX10iA.3mf`](Gello_CRX10iA.3mf): Bambu Studio project with all ten
  CRX-10iA parts, set up for a Bambu Lab A1.
- [`step/models/`](step/models): the same parts as STEP.
- [`step/assembly/`](step/assembly): assemblies per robot: plain,
  `_with_motors`, and `_30deg` (on the wedge).
- [`BOM.md`](BOM.md): bill of materials. [`BOM.csv`](BOM.csv) adds sourcing
  notes for Japan (in Japanese).
- [`scripts/`](scripts): parametric CAD generator and verification.
- [`renders/`](renders): images and the verification report.

## Printing

PLA+ or PETG, 0.4 mm nozzle, 0.20 mm layers, 4 walls, 35 to 40 % infill.

- **Enable supports.** The flange pads of `02_j1_support_ring` and the sloped
  plate of `10_wedge_30deg` overhang in the supplied orientation, and the
  links have smaller overhangs. The 3MF project uses automatic tree supports.
- On a 220 x 220 mm bed, `04_L2_upper_arm` for the CRX-10iA/L and 20iA/L
  (242 mm long) must be placed diagonally. All other parts fit straight.

## Assembly

> **Power the servos from 5 V only.** The XL330 is rated for 3.7 to 6.0 V;
> a 12 V supply will destroy it.

1. Before assembly, use
   [DYNAMIXEL Wizard 2.0](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/)
   to assign IDs 1 to 6 to the XL330-M288-T servos (J1 to J6) and ID 7 to the
   XL330-M077-T (gripper).
2. Press four M3 nuts into the underside of `01_base` and bolt on
   `02_j1_support_ring` with four M3x10 screws. Fix the J1 servo from below
   with four M2x8 tapping screws.
3. Build the chain from `03_L1` to `07_L5`, following the `_with_motors`
   assembly for your robot. Each servo takes four M2x6 tapping screws on the
   horn side and four M2x8 on the body side.
   - J4: the long end of the servo body points to -X, away from the L3 arm.
   - J6: the long end points to +X (inwards) on the CRX-5iA and 10iA, and to
     -X (outwards) on the CRX-10iA/L and 20iA/L.
   - Use the longer X3P cables for J2 to J3 and J4 to J5. The supplied 180 mm
     cables are too short.
4. Bolt `08_gripper_handle` to the J6 horn, then fit the ID 7 servo,
   `09_gripper_trigger` and its return spring or rubber band.
5. Hook rubber bands over the pins at J2 and J3 for gravity compensation.
6. For a tilted mount, bolt the base to `10_wedge_30deg` with four M5x25
   screws and nuts.

<img src="renders/detail_and_30deg_views.png" width="800">

For software, see [gello_software](https://github.com/wuphilipp/gello_software).
With the servos mounted as above, the joint signs relative to the FANUC URDF
work out to `[1, 1, 1, -1, 1, -1]` for every model. Confirm them one joint at a
time in simulation before connecting a robot. The assembly files show the arm
stretched out horizontally, which is not the URDF zero pose.

## Regenerating and verifying

```bash
pip install cadquery trimesh matplotlib numpy scipy networkx rtree

# Rewrite the STL and STEP files (--model crx5ia|crx10ia|crx10ia_l|crx20ia_l|all)
python scripts/generate_gello_crx10ia.py --model all

# Try another scale without touching the files here
python scripts/generate_gello_crx10ia.py --model crx10ia_l --alpha 0.32 --out-dir /tmp/crx

# Check all models; rewrites renders/verification_report.json and the comparison image
python scripts/verify_and_render.py
```

### Verification

`verify_and_render.py` passes for all four models. It checks that:

- every STL is watertight, a single body and fits a 220 x 220 mm bed;
- the joint axes match the scaled URDF dimensions;
- a screwdriver has straight access to all 56 M2 screws;
- parts do not collide in the home pose, or when each joint alone turns
  through 360° in 30° steps (checked against neighbouring parts only).

It does not cover combined joint motions, cables, print tolerances or strength.

## Coordinate frame

Assemblies use the same convention as the UR5 GELLO: Y up (the J1 axis), Z
along the arm, X along the pitch axes, origin on the J1 axis at the top of the
base plate.
