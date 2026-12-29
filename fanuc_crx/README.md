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

All models share the base, J1 support ring, gripper handle, trigger, band
spool and optional wedge. Only the five links `03_L1` to `07_L5` differ. CRX-10iA/L and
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
- [`Gello_CRX10iA.3mf`](Gello_CRX10iA.3mf): Bambu Studio project with all eleven
  CRX-10iA parts, set up for a Bambu Lab A1.
- [`step/models/`](step/models): the same parts as STEP.
- [`step/assembly/`](step/assembly): assemblies per robot: plain,
  `_with_motors`, and `_30deg` (on the wedge).
- [`BOM.md`](BOM.md): bill of materials. [`BOM.csv`](BOM.csv) adds sourcing
  notes for Japan (in Japanese).
- [`scripts/`](scripts): parametric CAD generator and verification.
- [`renders/`](renders): images and the verification report.

## Printing

PLA+ or PETG, 0.4 mm nozzle, 0.20 mm layers, 4 walls, 35 to 40 % infill, except
`03_L1_shoulder_column` (6 walls, 60 % infill) and `04_L2_upper_arm` (6 walls,
40 %), which carry the load of the J2 rubber bands. The 3MF project has these
settings.

- **Enable supports.** The flange pads of `02_j1_support_ring` and the sloped
  plate of `10_wedge_30deg` overhang in the supplied orientation, and the
  links have smaller overhangs. The 3MF project uses automatic tree supports.
- `04_L2_upper_arm` is 245 mm (CRX-5iA), 249.5 mm (CRX-10iA) or 264 mm
  (CRX-10iA/L and 20iA/L) long. Place it diagonally on the bed. All other parts
  fit a 220 x 220 mm bed straight.
- `02_j1_support_ring` is 25.8 mm tall, for a 0.2 mm running gap under `03_L1`.
  Check that J1 turns freely, and sand the top of the ring if it rubs.

If you printed an earlier version, print `01_base`, `02_j1_support_ring`,
`03_L1` and `04_L2` again and add `11_band_spool`. The other parts are unchanged.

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
   - Lay the J1 cables in the two grooves under the base and bring them up through
     the slots: the one at -X leads to J2, the diagonal one to the U2D2. The base
     can then stand flat on a desk, without the wedge.
3. Bolt `11_band_spool` to the tail of `04_L2` with an M4x25 button-head screw
   from the inner face and an M4 nut on the spool. Do this first, because the
   J2 servo covers the screw later.
4. Build the chain from `03_L1` to `07_L5`, following the `_with_motors`
   assembly for your robot. Each servo takes four M2x6 tapping screws on the
   horn side and four M2x8 on the body side.
   - J4: the long end of the servo body points to -X, away from the L3 arm.
   - J6: the long end points to +X (inwards) on the CRX-5iA and 10iA, and to
     -X (outwards) on the CRX-10iA/L and 20iA/L.
   - Fix `06_L4` to the J4 horn before fitting the J5 servo. With the servo in
     place, only a screwdriver with a thin shaft of 90 mm (CRX-10iA/L and 20iA/L)
     or 120 mm still reaches the screws.
   - Use the longer X3P cables for J1 to J2, J2 to J3 and J4 to J5. The supplied
     180 mm cables are too short, or leave no slack at J1. Try the whole range of
     J1 by hand.
5. Bolt `08_gripper_handle` to the J6 horn, then fit the ID 7 servo,
   `09_gripper_trigger` and its return spring or rubber band.
6. Fit the gravity-compensation bands (see below).
7. For a tilted mount, bolt the base to `10_wedge_30deg` with four M5x25
   screws and nuts.

<img src="renders/detail_and_30deg_views.png" width="800">

### Range of J2

J2 cannot turn a full circle. Below horizontal, the upper arm meets the edge of
the base:

| | CRX-5iA | CRX-10iA | CRX-10iA/L and CRX-20iA/L |
|---|---|---|---|
| First contact, below horizontal | 51° | 52° | 47° |

Stay within 40° below horizontal. Upwards and over to the back, J2 is clear up to
210° from horizontal. These limits are for the upper arm alone: with the elbow
bent, the forearm or the handle can touch the base or the desk earlier.

With the base flat on a desk and the arm stretched out level, the handle clears
the desk surface by only 1 mm (CRX-5iA) or 4 mm (CRX-10iA), and reaches 8.5 mm
below it on the CRX-10iA/L and 20iA/L. Put the base at the edge of the desk or on
a board if you need those poses.

### Gravity load and rubber bands at J2

With the arm stretched out horizontally, the estimated moment at J2 is 0.68 to
0.69 N·m. The XL330-M288 stalls at 0.52 N·m at 5 V, so the motor cannot hold the
arm in that pose. Rubber bands, gear friction and the operator's hand carry the
load.

The bands run from the spool on the tail of `04_L2` down to the hook on `03_L1`.
Pass a #16 band (60 mm folded) under the hook bar and put both ends on the spool.

| | Start with | Never more than | Mean J2 moment, without → with the most bands |
|---|---|---|---|
| CRX-5iA and 10iA, flat on a desk | 2 bands | 3 bands | 0.49 → 0.09 N·m |
| CRX-5iA and 10iA, on the 30° wedge | 1 band | 2 bands | 0.33 → 0.16 N·m |
| CRX-10iA/L and 20iA/L, flat on a desk | 2 bands | 4 bands | 0.48 → 0.12 N·m |
| CRX-10iA/L and 20iA/L, on the 30° wedge | 1 band | 3 bands | 0.31 → 0.18 N·m |

- The figures are averages over poses in an assumed working range. The stiffness
  of the rubber is assumed too, so take the counts as a guide: add one band at a
  time while holding the arm, and stop as soon as it no longer sinks. With too
  many, or with the arm folded back, it can swing up instead.
- The bands pull on the horn of the J2 servo: about 20 to 25 N with the most
  bands. ROBOTIS gives no permitted shaft load for the XL330 in its e-Manual, so
  use as few bands as you can. Check now and then that the J2 horn has no play and
  that its screws are tight.
- A stress estimate for the CRX-10iA in PLA with the print settings above gives a
  safety factor of 2.5 for `03_L1` and 2.4 for the tail of `04_L2`, at a pull of
  30 N kept up for about 80 days. It has not been tested on printed parts.
- The bands do not hold the arm in every pose. With the arm stretched out level,
  they carry about half to two thirds of the load. Support the arm before you let
  go.
- Take the bands off when the arm is not in use, and replace them when they crack.
- Two pins at J3 take bands in the same way as before.
- The hook sweeps a radius of about 105 mm, 26 mm above the base. Keep clamps,
  cables and fingers out of its way.

### Software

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

# Check all models; rewrites the images and report in renders/
python scripts/verify_and_render.py
```

### Verification

`verify_and_render.py` passes for all four models. It checks that:

- every STL is watertight, a single body and fits a 220 x 220 mm bed;
- the joint axes match the scaled URDF dimensions;
- a screwdriver has straight access to all 56 M2 screws;
- parts do not collide in the home pose, or when each joint alone turns
  through 360° in 30° steps (checked against neighbouring parts only). J2 is
  swept from -210° to +40° from horizontal, with the base included, and the angle
  of first contact is reported;
- the gap between the support ring and `03_L1` is 0.2 mm, measured from the servo
  seat in the base;
- a cable fits through both grooves under the base.

It does not cover combined joint motions, real cables, print tolerances or strength.

## Coordinate frame

Assemblies use the same convention as the UR5 GELLO: Y up (the J1 axis), Z
along the arm, X along the pitch axes, origin on the J1 axis at the top of the
base plate.
