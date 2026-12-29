# FANUC CRX series, FEETECH STS3215 version (CRX-5iA / 10iA / 10iA/L / 20iA/L)

<img src="renders/all_models_comparison.png" width="900">

GELLO leader-arm parts for four FANUC CRX collaborative robots, using FEETECH
STS3215 servos (the type used in the SO-101 arm) instead of the DYNAMIXEL
XL330, which can be hard to buy. For the XL330 version, see
[`fanuc_crx`](../fanuc_crx/README.md). The two versions do not share printed
parts.

Link lengths are the `l_*` values of FANUC's official URDFs
([fanuc_description](https://github.com/FANUC-CORPORATION/fanuc_description))
multiplied by a scale factor α. Everything that touches hardware (servo
pockets, screw patterns, plate thickness) stays 1:1.

> **Status:** checked in CAD only. These parts have not yet been confirmed by
> printing, assembling and driving a real robot. See
> [Verification](#verification).

## Models

All models share the base, J1 support ring, elbow bracket (`05_L3`), gripper
handle, trigger, band spool and optional wedge. The CRX-10iA, 10iA/L and 20iA/L use the
same scale, so among them only `04_L2_upper_arm` differs.

| | CRX-5iA | CRX-10iA (CRX-10/12A) | CRX-10iA/L and CRX-20iA/L |
|---|---|---|---|
| Link folder | `crx5ia` | `crx10ia` | `crx10ia_l_and_20ia_l` |
| Scale α | 0.45 | 0.35 | 0.35 |
| `l_base`, base to J2 axis (real → leader, mm) | 185 → 83.25 | 245 → 85.75 | 245 → 85.75 |
| `l_2`, upper arm | 410 → 184.5 | 540 → 189.0 | 710 → 248.5 |
| `l_4`, forearm | 430 → 193.5 | 540 → 189.0 | 540 → 189.0 |
| `l_5`, wrist offset along the J5 axis | 130 → 58.5 | 150 → 52.5 | 150 → 52.5 |
| `l_6`, J5 axis to flange | 145 → 65.25 | 160 → 56.0 | 160 → 56.0 |
| Reach | 993.5 → 447.1 | 1249.0 → 437.2 | 1418.0 → 496.3 |

## Servos

All three variants have the same outer dimensions and share one bus.

| Joint | ID | Servo | Gear ratio |
|---|---|---|---|
| J1, J3 | 1, 3 | STS3215-C044 | 1:191 |
| J2 | 2 | STS3215-C001 | 1:345 |
| J4, J5, J6, gripper | 4, 5, 6, 7 | STS3215-C046 | 1:147 |

## Files

- [`stl_models/`](stl_models): STLs in print orientation. Print everything in
  `common/` (the wedge is optional) plus **one** link folder for your robot.
- [`gello_crx_sts3215.3mf`](gello_crx_sts3215.3mf): Bambu Studio project with
  all eleven CRX-10iA parts on five plates, set up for a Bambu Lab A1. Print
  plate 1 first and check that a servo seats flat in the parts.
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
40 %), which carry the load of the J2 rubber bands.

- **Enable supports.** The wedge and the support ring have large overhangs in
  the supplied orientation, and most other parts have smaller ones. The 3MF
  project uses automatic tree supports.
- `04_L2_upper_arm` is 239 mm (CRX-5iA) or 246 mm (CRX-10iA) long, so place
  it diagonally on a 220 x 220 mm bed.
- For the CRX-10iA/L and 20iA/L it is 305.5 mm long and needs a 256 x 256 mm
  bed, placed diagonally. For smaller beds, print `04a` and `04b` instead and
  join them with four M3x10 screws and nuts.
- `02_j1_support_ring` is 34.4 mm tall, for a 0.2 mm running gap under `03_L1`.
  Check that J1 turns freely, and sand the top of the ring if it rubs. If you
  printed an earlier version (ring 34.5 mm tall), print the ring and `01_base`
  again: with those two, the gap was used up.

## Assembly

> **Never connect a 12 V supply.** These are the 7.4 V variants of the
> STS3215. Use a regulated 5 V supply.

1. Before assembly, connect the servos one at a time and assign IDs 1 to 7 as
   in the table above. They all ship as ID 1 at 1 Mbps.
2. Fit each horn so that its four M3 holes sit at 45° to the servo body, and
   fix it with the supplied centre screw.
3. Press four M3 nuts into the underside of `01_base` and bolt on
   `02_j1_support_ring` with four M3x10 screws. Fix the J1 servo from below.
   - Leave the free (rear) horn off every servo. There is no room for it.
   - Lay the J1 cables in the two grooves under the base and bring them up
     through the slots: the one at -X leads to J2, the diagonal one to the driver
     board. The base can then stand flat on a desk, without the wedge.
4. Bolt `11_band_spool` to the tail of `04_L2` with an M4x25 button-head screw
   from the inner face and an M4 nut on the spool. Do this first, because the J2
   servo covers the screw later.
5. Build the chain from `03_L1` to `07_L5`, following the `_with_motors`
   assembly for your robot. Each servo takes four M3x6 screws on the horn side
   and four M2x6 tapping screws on the body side. J2 is the exception: its horn
   takes four M3x10 screws.
   - Plug in the cables **before** fixing each servo, and lead them out
     through the window in the plate.
   - J2: the long end of the servo body points up.
   - J4 and J6: the long end points to -X, away from the L3 arm and L5 plate.
   - Fix `06_L4` to the J4 horn before fitting the J5 servo, which would block
     the screwdriver.
   - Use 300 mm cables for J1 to J2, J2 to J3 and J4 to J5. The supplied 150 mm
     cables are too short. Leave slack at J1 and try its whole range by hand.
6. Bolt `08_gripper_handle` to the J6 horn, then fit the ID 7 servo,
   `09_gripper_trigger` and its return spring or rubber band.
7. Fit the gravity-compensation bands (see below).
8. For a tilted mount, bolt the base to `10_wedge_30deg` with four M5x25
   screws and nuts.

<img src="renders/detail_and_30deg_views.png" width="800">

### Range of J2

J2 cannot turn a full circle. Below horizontal, the upper arm meets the edge of
the base at 43° (CRX-5iA) or 44° (the other models). Stay within 40° below
horizontal. Upwards and over to the back, J2 is clear up to 210° from horizontal.
These limits are for the upper arm alone: with the elbow bent, the forearm or the
handle can touch the base or the desk earlier.

### Gravity load and rubber bands at J2

With the arm stretched out horizontally, the estimated moment at J2 is 1.46 to
1.74 N·m. The C001 stalls at 1.91 N·m at 7.4 V, and lower at 5 V, so do not
count on the motor to hold the arm. If the leader runs with torque off, the
rubber bands, gear friction and the operator's hand carry all of the load.

The bands run from the spool on the tail of `04_L2` down to the hook on `03_L1`.
Pass a #16 band (60 mm folded) under the hook bar and put both ends on the spool.

| CRX-10iA | Start with | Calculated best | Mean J2 moment, without → with bands |
|---|---|---|---|
| On the 30° wedge | 3 bands | 5 bands | 0.53 → 0.21 N·m |
| Flat on a desk | 4 bands | 7 bands | 0.72 → 0.16 N·m |

- The figures are averages over random poses in an assumed working range. The
  stiffness of the rubber is assumed too, so take the counts as a guide: add one
  band at a time while holding the arm, and stop as soon as it no longer sinks.
  With too many, or with the arm folded back, it can swing up instead.
- Never fit more than 8 bands. The strength of the parts was checked for a pull of
  45 N. The calculated pull of 8 bands is 45 to 47 N with the arm level and rises
  to 51 N (49 N on the CRX-5iA) with the arm 40° below horizontal. Up to 7 bands
  stay within 45 N in every position.
- The bands do not hold the arm in every pose. With the arm stretched out level,
  7 bands leave about half of the load. Support the arm before you let go.
- Take the bands off when the arm is not in use, and replace them when they crack.
- Two pins at J3 take bands in the same way as before.
- With the base flat on a desk, the handle reaches about 5 mm (8 mm on the
  CRX-5iA) below the desk surface when the arm is stretched out level at shoulder
  height. Put the base at the edge of the desk or on a board if you need those poses.
- The hook sweeps a radius of about 120 mm, 34 mm above the base. Keep clamps, cables and
  fingers out of its way.

### Software

The STS3215 uses the FEETECH protocol, not DYNAMIXEL, so the leader software
must support FEETECH servos. Calibrate the joint offsets after assembly,
because the 25-tooth horn spline only allows steps of 14.4°. Confirm the joint
signs one at a time in simulation before connecting a robot: they may be
opposite to those of the XL330 version.

## Regenerating and verifying

```bash
pip install cadquery trimesh matplotlib numpy scipy networkx rtree

# Rewrite the STL and STEP files (--model crx5ia|crx10ia|crx10ia_l|crx20ia_l|all)
python scripts/generate_gello_crx_sts3215.py --model all

# Try another scale without touching the files here
python scripts/generate_gello_crx_sts3215.py --model crx10ia_l --alpha 0.38 --out-dir /tmp/crx

# Check all models; rewrites the images and report in renders/
python scripts/verify_and_render_sts3215.py
```

### Verification

`verify_and_render_sts3215.py` passes for all four models. It checks that:

- every STL is watertight, a single body and sits flat on the bed;
- the joint axes match the scaled URDF dimensions;
- a screwdriver has straight access to all 56 horn and body screws;
- parts do not collide in the home pose, or when each joint alone turns
  through 360° in 30° steps (checked against neighbouring parts only). J2 is
  swept from -210° to +40° from horizontal: beyond that the arm meets the base;
- the gap between the support ring and `03_L1` is 0.2 mm, measured from the servo
  seat in the base;
- the servo model includes the raised pad on the back of the STS3215 (1.8 mm),
  so a mounting face without a pocket for it is reported;
- a cable fits through both grooves under the base.

It does not cover combined joint motions, real cables, the bolted joint of the
split `04_L2`, print tolerances or strength.

## Coordinate frame

Assemblies use the same convention as the UR5 GELLO: Y up (the J1 axis), Z
along the arm, X along the pitch axes, origin on the J1 axis at the top of the
base plate.
