#!/usr/bin/env python3
"""Parametric CAD generator for FANUC CRX series GELLO leader arms.

Supported FANUC CRX models (exact dimensions from official FANUC-CORPORATION/fanuc_description):
  - crx5ia    (CRX-5iA / CRX/5-10A)     : l_base=185, l_2=410, l_4=430, l_5=130, l_6=145 mm (default alpha=0.45)
  - crx10ia   (CRX-10iA / CRX/10-12A)   : l_base=245, l_2=540, l_4=540, l_5=150, l_6=160 mm (default alpha=0.35)
  - crx10ia_l (CRX-10iA/L / CRX/10-14A) : l_base=245, l_2=710, l_4=540, l_5=150, l_6=160 mm (default alpha=0.30)
  - crx20ia_l (CRX-20iA/L / CRX/20-14A) : l_base=245, l_2=710, l_4=540, l_5=150, l_6=160 mm (default alpha=0.30; identical links to crx10ia_l)

Common parts shared identically across ALL 4 models:
  01_base, 02_j1_support_ring, 08_gripper_handle, 09_gripper_trigger, 10_wedge_30deg, 11_band_spool

Model-specific links:
  03_L1_shoulder_column, 04_L2_upper_arm, 05_L3_elbow_bracket, 06_L4_forearm, 07_L5_wrist_offset
  (crx10ia_l and crx20ia_l share the exact same 03_L1..07_L5 geometry!)

Coordinate convention (assembly frame, matching wuphilipp/gello_mechanical UR5):
  +Y : Up (J1 vertical axis; corresponds to FANUC +Z)
  +Z : Forward arm extension in home pose (corresponds to FANUC +X)
  +X : Pitch axis direction (corresponds to FANUC +Y; right-handed X x Y = Z)
  Origin (0, 0, 0): J1 axis at top mounting face of the base plate.
"""

import argparse
import json
import math
from pathlib import Path
from typing import Dict, Optional

import cadquery as cq
import numpy as np


# ---------------------------------------------------------------------------
# Official FANUC CRX Kinematic Specs (from fanuc_crx_description/urdf/*_urdf_macro.xacro)
# ---------------------------------------------------------------------------

CRX_HARDWARE_SPECS: Dict[str, dict] = {
    "crx5ia": {
        "display_name": "CRX-5iA (CRX/5-10A)",
        "link_group": "crx5ia",
        "default_alpha": 0.45,
        "l_base": 185.0,
        "l_1": 0.0,
        "l_2": 410.0,
        "l_3": 0.0,
        "l_4": 430.0,
        "l_5": 130.0,
        "l_6": 145.0,
    },
    "crx10ia": {
        "display_name": "CRX-10iA (CRX/10-12A)",
        "link_group": "crx10ia",
        "default_alpha": 0.35,
        "l_base": 245.0,
        "l_1": 0.0,
        "l_2": 540.0,
        "l_3": 0.0,
        "l_4": 540.0,
        "l_5": 150.0,
        "l_6": 160.0,
    },
    "crx10ia_l": {
        "display_name": "CRX-10iA/L (CRX/10-14A)",
        "link_group": "crx10ia_l_and_20ia_l",
        "default_alpha": 0.30,
        "l_base": 245.0,
        "l_1": 0.0,
        "l_2": 710.0,
        "l_3": 0.0,
        "l_4": 540.0,
        "l_5": 150.0,
        "l_6": 160.0,
    },
    "crx20ia_l": {
        "display_name": "CRX-20iA/L (CRX/20-14A)",
        "link_group": "crx10ia_l_and_20ia_l",
        "default_alpha": 0.30,
        "l_base": 245.0,
        "l_1": 0.0,
        "l_2": 710.0,
        "l_3": 0.0,
        "l_4": 540.0,
        "l_5": 150.0,
        "l_6": 160.0,
    },
}

COMMON_PART_NAMES = (
    "01_base",
    "02_j1_support_ring",
    "08_gripper_handle",
    "09_gripper_trigger",
    "10_wedge_30deg",
    "11_band_spool",
)


# ---------------------------------------------------------------------------
# Parametric Design Configuration
# ---------------------------------------------------------------------------

def build_params(alpha: Optional[float] = None, model: str = "crx10ia"):
    if model not in CRX_HARDWARE_SPECS:
        raise ValueError(f"Unsupported model '{model}'. Choose from {list(CRX_HARDWARE_SPECS.keys())}")
    spec = CRX_HARDWARE_SPECS[model]
    if alpha is None:
        alpha = float(spec["default_alpha"])
    else:
        alpha = float(alpha)

    crx = {k: float(spec[k]) for k in ("l_base", "l_1", "l_2", "l_3", "l_4", "l_5", "l_6")}
    model_name = model
    display_name = spec["display_name"]
    link_group = spec["link_group"]

    # Scaled kinematic dimensions [mm]
    D1 = crx["l_base"] * alpha
    A2 = crx["l_2"] * alpha
    A3 = crx["l_4"] * alpha
    D5 = crx["l_5"] * alpha
    D6 = crx["l_6"] * alpha

    # Unscaled hardware dimensions [mm]
    T = 8.0          # structural plate thickness
    R = 14.5         # link half-width (29 mm link width)
    DW = 20.0        # XL330 body width
    DL = 34.0        # XL330 body length
    DH = 23.0        # XL330 case height
    DHORN = 3.0      # XL330 horn protrusion
    DFH = DH + DHORN # 26.0 mm: motor back face to horn mating face
    DTOP = 9.5       # horn axis to near end of motor body
    DBOT = DL - DTOP # 24.5 mm: horn axis to far end of motor body
    HORN_R = 8.2     # clearance radius around 16 mm horn
    TAP_R = 2.35 / 2 # M2 screw clearance hole radius
    CB_R = 4.4 / 2   # M2 pan-head counterbore radius (generous for FDM & driver)
    HORN_SHOULDER = 3.1  # for M2x6 TAP (~2.9 mm engagement into horn)
    BODY_SHOULDER = 2.0  # for M2x8 TAP (~6.0 mm engagement into XL330 case)

    # J1 mounting & support ring (FIXED: DFH = 26.0 mm above base top Y=0)
    J1_HORN_Y = DFH              # 26.0 mm
    RING_CLEARANCE = 0.2         # running clearance between ring land and L1 skirt
    RING_TOP_Y = J1_HORN_Y - RING_CLEARANCE  # 25.8 mm = 129 layers of 0.20 mm
    RING_BORE_R = 28.0           # clears XL330 corner radius (26.46 mm)
    RING_OUT_R = 33.0            # thrust annulus R28..33 (mean R30.5 mm)
    RING_PAD_R = 41.5            # bolt pads around R36 M3 bolt circle
    RING_BOLT_R = 36.0           # M3 bolt circle radius
    RING_PAD_H = 5.5             # flange pad thickness
    RING_LAND_H = 5.0            # continuous top rim height
    RING_LEG_HW = 12.0           # half width of 4 legs (cables exit between legs)
    SKIRT_R = RING_OUT_R         # 33.0 mm L1 sole plate radius

    # Base plate dimensions (shared across all 4 models)
    BASE_W = 160.0   # along X (-80 .. +80)
    BASE_D = 100.0   # along Z (-50 .. +50)
    BASE_T = 8.0     # Y = -8.0 .. 0.0
    BASE_M5_X = 70.0 # 140 mm pitch
    BASE_M5_Z = 40.0 # 80 mm pitch

    # Cable grooves under the base, so that it can also stand flat on a desk
    GROOVE_D = 5.0      # depth from the underside (3.0 mm of plate stays above it)
    GROOVE_W = 8.0      # fits one X3P cable
    GROOVE_XZ = 9.5     # |X| and Z of the grooves where they leave the J1 connector slots
    OUTLET_W, OUTLET_L = 12.0, 9.0  # passes an X3P plug (JST EHR-03)
    OUTLET_X = -52.0    # J2 cable outlet, beside the ring
    OUTLET_DIAG = 30.0  # driver cable outlet at X = Z = 30, between two ring legs

    # J2 gravity compensation: rubber bands from a tail on L2 (opposite the arm) down to a
    # hook on L1. The bands shorten as the arm rises, so their moment follows the arm's weight.
    TAIL_R = 8.0        # tail tip radius
    # J2 axis to tail pin: as long as the tail can be without touching the L1 sole, up to 38 mm,
    # because a longer lever needs less pull and so loads the J2 servo shaft less
    TAIL_C = min(38.0, D1 - DFH - T - TAIL_R - 3.0)
    SPOOL_SEAT = 1.0    # spool base sits this deep in the tail
    HOOK_Z = 28.0       # hook is this far forward of the J2 axis, which also offsets the forearm
    HOOK_W = 10.0       # hook bar width
    HOOK_H = 14.0       # hook bar height (the rail is 5 mm higher)
    HOOK_X0 = 61.0      # free end of the hook bar (2 mm outside L2)
    HOOK_X1 = 80.0      # hook bar meets its rail (1.6 mm past the tip of the M4x25 spool screw)
    HOOK_X2 = 94.0      # outer edge of the rail
    NECK_HW = 14.0      # half-width of the neck where L2 passes over it

    # Derived joint frames in assembly coordinates
    Y_ARM = D1
    YLO = Y_ARM - R
    YHI = Y_ARM + R

    X1 = 25.0               # +X face of L1 column (seats J2 motor back)
    X2H = X1 + DFH          # 51.0: J2 horn face (+X)
    X3H = X2H - DFH         # 25.0: J3 horn face (-X)
    Z3 = A2                 # J3 & J4 axis intersection
    Z5 = A2 + A3            # J5 axis
    J3_TO_J4H = 44.0        # unscaled clearance from J3 axis to J4 horn face
    Z4H = Z3 + J3_TO_J4H    # J4 horn face (+Z)
    X4 = 15.0               # -X face of L4 arm (seats J5 motor back)
    X5H = X4 - DFH          # -11.0: J5 horn face (-X)
    X6 = -D5                # J6 roll axis (-X = -Y_fanuc)
    Z6H = Z5 + D6           # J6 horn face (+Z) = scaled flange face

    # Choose J6 body orientation automatically for compactness vs screwdriver clearance.
    # Note: z_dir=(0,0,+1) stays unchanged either way, so joint_signs[5] == -1 for ALL models!
    if (X6 + DBOT) <= (X5H - T - 5.0):
        j6_y_dir = (-1, 0, 0)
    else:
        j6_y_dir = (1, 0, 0)

    # Assertions for geometric feasibility
    assert D1 > J1_HORN_Y + T + DBOT + 2.0, (
        f"model={model}, ALPHA={alpha} too small: J2 motor bottom ({D1-DBOT:.1f}) collides with L1 sole ({J1_HORN_Y+T:.1f})"
    )
    assert A3 > J3_TO_J4H + T + DBOT + 6.0, (
        f"model={model}, ALPHA={alpha} too small: L4 forearm too short for J4 horn and J5 motor"
    )
    assert D5 > DFH + 4.0, (
        f"model={model}, ALPHA={alpha} too small: J6 wrist offset ({D5:.1f}) overlaps J5 motor"
    )
    assert D6 > DFH + T + 8.0, (
        f"model={model}, ALPHA={alpha} too small: J5-to-J6 flange distance ({D6:.1f}) too short for J6 motor + plate"
    )

    motors = {
        "J1": ((0.0, J1_HORN_Y, 0.0), (0, 1, 0), (0, 0, -1)),
        "J2": ((X2H, Y_ARM, 0.0), (1, 0, 0), (0, 1, 0)),
        "J3": ((X3H, Y_ARM, Z3), (-1, 0, 0), (0, 0, 1)),
        "J4": ((0.0, Y_ARM, Z4H), (0, 0, 1), (1, 0, 0)),
        "J5": ((X5H, Y_ARM, Z5), (-1, 0, 0), (0, 0, 1)),
        "J6": ((X6, Y_ARM, Z6H), (0, 0, 1), j6_y_dir),
    }

    # Gripper motor (ID 7: XL330-M077-T) mounted on the pistol-grip handle below J6 axis
    # Relative geometry from (X6, Y_ARM, Z6H) is identical across all 4 models -> handle & trigger are 100% shared!
    GRIP_M_Y = Y_ARM - 22.0
    GRIP_M_Z = Z6H + 28.0
    GRIP_BODY_X_BACK = X6 - 4.0
    GRIP_HORN_X = GRIP_BODY_X_BACK + DFH
    motors["GRIP"] = ((GRIP_HORN_X, GRIP_M_Y, GRIP_M_Z), (1, 0, 0), (0, 1, 0))

    return locals()


# ---------------------------------------------------------------------------
# Geometry Helpers (all dimensions in mm)
# ---------------------------------------------------------------------------

def _norm(v):
    arr = np.asarray(v, dtype=float)
    return tuple((arr / np.linalg.norm(arr)).tolist())


class LocalFrame:
    """Right-handed local frame: +z is horn axis pointing into mating part,
    origin is on the horn face, +y points along the 34 mm motor length toward the horn end."""

    def __init__(self, origin, z_dir, y_dir):
        self.o = np.asarray(origin, dtype=float)
        self.z = np.asarray(_norm(z_dir), dtype=float)
        self.y = np.asarray(_norm(y_dir), dtype=float)
        self.x = np.cross(self.y, self.z)

    def p(self, lx, ly, lz):
        pt = self.o + self.x * lx + self.y * ly + self.z * lz
        return (float(pt[0]), float(pt[1]), float(pt[2]))

    def plane(self, lz_offset=0.0):
        origin = self.p(0, 0, lz_offset)
        return cq.Plane(origin=origin, xDir=tuple(self.x.tolist()), normal=tuple(self.z.tolist()))


def make_box(x0, x1, y0, y1, z0, z1):
    cx, cy, cz = (x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0
    return cq.Workplane("XY").transformed(offset=(cx, cy, cz)).box(
        abs(x1 - x0), abs(y1 - y0), abs(z1 - z0)
    )


def make_cyl(p0, p1, r):
    v = np.asarray(p1, dtype=float) - np.asarray(p0, dtype=float)
    h = float(np.linalg.norm(v))
    z = v / h
    ref = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(ref, z)
    x = x / np.linalg.norm(x)
    mid = (np.asarray(p0, dtype=float) + np.asarray(p1, dtype=float)) / 2.0
    pl = cq.Plane(origin=tuple(mid.tolist()), xDir=tuple(x.tolist()), normal=tuple(z.tolist()))
    return cq.Workplane(pl).cylinder(h, r)


def make_hex_prism(p0, p1, flat_to_flat):
    """Regular hexagonal prism (for nut pockets) from p0 to p1."""
    v = np.asarray(p1, dtype=float) - np.asarray(p0, dtype=float)
    h = float(np.linalg.norm(v))
    z = v / h
    ref = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = np.cross(ref, z)
    x = x / np.linalg.norm(x)
    pl = cq.Plane(origin=tuple(np.asarray(p0, dtype=float).tolist()),
                  xDir=tuple(x.tolist()), normal=tuple(z.tolist()))
    circum_dia = flat_to_flat / math.cos(math.pi / 6.0)
    return cq.Workplane(pl).polygon(6, circum_dia).extrude(h)


def make_triangle_prism_y(y0, y1, pts_xz):
    """Extrude a 2D polygon given in (X, Z) coordinates across Y in [y0, y1]."""
    pl = cq.Plane(origin=(0.0, y1, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, -1.0, 0.0))
    return cq.Workplane(pl).polyline(pts_xz).close().extrude(y1 - y0)


def make_prism_x(x0, x1, pts_zy):
    """Extrude a 2D polygon given in (Z, Y) coordinates across X in [x0, x1]."""
    pl = cq.Plane(origin=(x1, 0.0, 0.0), xDir=(0.0, 0.0, 1.0), normal=(-1.0, 0.0, 0.0))
    return cq.Workplane(pl).polyline(pts_zy).close().extrude(x1 - x0)


def make_band_pin_y(x, y_base, z, height=11.0, flat_x=None):
    """Gravity-compensation rubber-band / spring hook pin protruding along +Y."""
    shaft = make_cyl((x, y_base - 1.5, z), (x, y_base + 3.0, z), 3.0)
    groove = make_cyl((x, y_base + 3.0, z), (x, y_base + height - 2.5, z), 2.2)
    cap = make_cyl((x, y_base + height - 2.5, z), (x, y_base + height, z), 3.8)
    pin = shaft.union(groove).union(cap)
    if flat_x is not None:
        keeper = make_box(flat_x, flat_x + 30.0, y_base - 3.0, y_base + height + 2.0, z - 10.0, z + 10.0)
        pin = pin.intersect(keeper)
    return pin


def make_dxl_cutout(cfg, origin, z_dir, y_dir, mode="both", seat_recess=0.1):
    """Boolean subtraction volume for a DYNAMIXEL XL330. The servo seat is cut seat_recess deep."""
    f = LocalFrame(origin, z_dir, y_dir)
    DW, DL, DFH, DHORN = cfg["DW"], cfg["DL"], cfg["DFH"], cfg["DHORN"]
    DTOP, DBOT = cfg["DTOP"], cfg["DBOT"]
    HORN_R, TAP_R, CB_R = cfg["HORN_R"], cfg["TAP_R"], cfg["CB_R"]
    H_SH, B_SH = cfg["HORN_SHOULDER"], cfg["BODY_SHOULDER"]

    solids = []

    if mode in ("body", "both"):
        pl_body = f.plane(lz_offset=-(DFH + DHORN + seat_recess - 0.1) / 2.0)
        body_box = cq.Workplane(pl_body).center(0, (DTOP - DBOT) / 2.0).box(
            DW + 0.4, DL + 0.4, DFH - DHORN + 0.1 + seat_recess
        )
        solids.append(body_box)
        solids.append(make_cyl(f.p(0, 0, -DFH + 1.0), f.p(0, 0, 0.0), HORN_R))

        for lx, ly in ((8.0, DTOP - 2.0), (-8.0, DTOP - 2.0),
                       (8.0, -(DBOT - 2.0)), (-8.0, -(DBOT - 2.0))):
            solids.append(make_cyl(f.p(lx, ly, -DFH + 0.5), f.p(lx, ly, -DFH - 14.0), TAP_R))
            solids.append(make_cyl(f.p(lx, ly, -DFH - B_SH), f.p(lx, ly, -DFH - 16.0), CB_R))

        pl_cab = f.plane(lz_offset=-DFH - 6.0)
        for lx in (7.5, -7.5):
            slot = cq.Workplane(pl_cab).center(lx, -9.5).box(5.5, 11.0, 12.5)
            solids.append(slot)

    if mode in ("horn", "both"):
        for lx, ly in ((6.0, 0.0), (-6.0, 0.0), (0.0, 6.0), (0.0, -6.0)):
            solids.append(make_cyl(f.p(lx, ly, -0.5), f.p(lx, ly, 14.0), TAP_R))
            solids.append(make_cyl(f.p(lx, ly, H_SH), f.p(lx, ly, 16.0), CB_R))
        solids.append(make_cyl(f.p(0, 0, -0.5), f.p(0, 0, 1.5), 2.8))

    out = solids[0]
    for s in solids[1:]:
        out = out.union(s)
    return out


def make_dxl_visual(cfg, origin, z_dir, y_dir):
    """Exact 1:1 visual/collision reference model of an XL330 servo (20x34x23 + horn dia16x3)."""
    f = LocalFrame(origin, z_dir, y_dir)
    DW, DL, DH, DHORN, DFH = cfg["DW"], cfg["DL"], cfg["DH"], cfg["DHORN"], cfg["DFH"]
    DTOP, DBOT = cfg["DTOP"], cfg["DBOT"]
    pl_body = f.plane(lz_offset=-(DFH + DHORN) / 2.0)
    body = cq.Workplane(pl_body).center(0, (DTOP - DBOT) / 2.0).box(DW, DL, DH)
    horn = make_cyl(f.p(0, 0, -DHORN), f.p(0, 0, 0.0), 8.0)
    return body.union(horn)


def tail_hull_points(cfg):
    """(Z, Y - Y_ARM) corners of the tangent hull between the L2 end disc and the tail tip."""
    R, c, r = cfg["R"], cfg["TAIL_C"], cfg["TAIL_R"]
    nz = (R - r) / c
    ny = math.sqrt(1.0 - nz * nz)
    return [(-R * nz, R * ny), (-c - r * nz, r * ny), (-c - r * nz, -r * ny), (-R * nz, -R * ny)]


# ---------------------------------------------------------------------------
# Individual Printable Part Builders (in Assembly Coordinates)
# ---------------------------------------------------------------------------

def build_base(cfg):
    """01_base (common across all CRX models)."""
    W, D, BT = cfg["BASE_W"], cfg["BASE_D"], cfg["BASE_T"]
    M5X, M5Z = cfg["BASE_M5_X"], cfg["BASE_M5_Z"]
    R_BOLT = cfg["RING_BOLT_R"]

    plate = (
        cq.Workplane(cq.Plane(origin=(0, -BT, 0), xDir=(1, 0, 0), normal=(0, 1, 0)))
        .rect(W, D)
        .extrude(BT)
        .edges("|Y")
        .fillet(10.0)
    )

    # No seat recess here: it would lower the J1 horn and use up the ring clearance
    cuts = [make_dxl_cutout(cfg, *cfg["motors"]["J1"], mode="body", seat_recess=0.0)]
    for rx, rz in ((R_BOLT, 0.0), (-R_BOLT, 0.0), (0.0, R_BOLT), (0.0, -R_BOLT)):
        cuts.append(make_cyl((rx, -BT - 1.0, rz), (rx, 1.0, rz), 3.4 / 2))
        cuts.append(make_hex_prism((rx, -BT - 0.2, rz), (rx, -BT + 3.0, rz), 5.7))

    for mx in (-M5X, M5X):
        for mz in (-M5Z, M5Z):
            cuts.append(make_cyl((mx, -BT - 1.0, mz), (mx, 1.0, mz), 5.5 / 2))

    for tx in (52.0, 62.0):
        for tz in (-20.0, 20.0):
            cuts.append(make_box(tx - 1.5, tx + 1.5, -BT - 1.0, 1.0, tz - 4.0, tz + 4.0))

    # Underside cable grooves, one from each J1 connector slot. The -X one leads the J2 cable up
    # beside the ring; the diagonal one leads the driver cable up between two ring legs.
    y0, y1 = -BT - 1.0, -BT + cfg["GROOVE_D"]
    gw, ow, ol, zc = cfg["GROOVE_W"], cfg["OUTLET_W"], cfg["OUTLET_L"], cfg["GROOVE_XZ"]
    ox = cfg["OUTLET_X"]
    cuts.append(make_box(ox, -5.0, y0, y1, zc - gw / 2, zc + gw / 2))
    cuts.append(make_box(ox - ol / 2, ox + ol / 2, y0, 1.0, zc - ow / 2, zc + ow / 2))
    diag = cq.Workplane(cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 1), normal=(0, 1, 0)))
    r0, r1 = (zc - 1.5) * math.sqrt(2.0), cfg["OUTLET_DIAG"] * math.sqrt(2.0)
    cuts.append(diag.center((r0 + r1) / 2, 0).rect(r1 - r0, gw).extrude(y1 - y0))
    cuts.append(diag.center(r1, 0).rect(ol, ow).extrude(BT + 2.0))

    cuts.append(make_box(-2.0, 2.0, -1.2, 1.0, D / 2 - 6.0, D / 2 + 1.0))

    for c in cuts:
        plate = plate.cut(c)
    return plate


def build_ring(cfg):
    """02_j1_support_ring (common across all CRX models)."""
    R_IN, R_OUT, R_PAD = cfg["RING_BORE_R"], cfg["RING_OUT_R"], cfg["RING_PAD_R"]
    R_BOLT, TOP_Y = cfg["RING_BOLT_R"], cfg["RING_TOP_Y"]
    PAD_H, LAND_H, LEG_HW = cfg["RING_PAD_H"], cfg["RING_LAND_H"], cfg["RING_LEG_HW"]

    def annulus(r_in, r_out, y0, y1):
        return make_cyl((0, y0, 0), (0, y1, 0), r_out).cut(
            make_cyl((0, y0 - 1.0, 0), (0, y1 + 1.0, 0), r_in)
        )

    legs = (
        make_box(R_IN - 6.0, R_PAD + 2.0, -1.0, TOP_Y + 1.0, -LEG_HW, LEG_HW)
        .union(make_box(-(R_PAD + 2.0), -(R_IN - 6.0), -1.0, TOP_Y + 1.0, -LEG_HW, LEG_HW))
        .union(make_box(-LEG_HW, LEG_HW, -1.0, TOP_Y + 1.0, R_IN - 6.0, R_PAD + 2.0))
        .union(make_box(-LEG_HW, LEG_HW, -1.0, TOP_Y + 1.0, -(R_PAD + 2.0), -(R_IN - 6.0)))
    )

    land = annulus(R_IN, R_OUT, TOP_Y - LAND_H, TOP_Y)
    shaft = annulus(R_IN, R_OUT, 0.0, TOP_Y - LAND_H).intersect(legs)
    pads = annulus(R_IN, R_PAD, 0.0, PAD_H).intersect(legs)
    body = land.union(shaft).union(pads)

    for rx, rz in ((R_BOLT, 0.0), (-R_BOLT, 0.0), (0.0, R_BOLT), (0.0, -R_BOLT)):
        body = body.cut(make_cyl((rx, -1.0, rz), (rx, PAD_H + 1.0, rz), 3.4 / 2))
        body = body.cut(make_cyl((rx, 2.5, rz), (rx, PAD_H + 2.0, rz), 6.2 / 2))
    return body


def build_l1(cfg):
    """03_L1_shoulder_column: J1 horn -> J2 motor carrier. The sole reaches out under L2 to a hook
    for the J2 gravity-compensation bands."""
    T, R = cfg["T"], cfg["R"]
    J1Y, Y_ARM = cfg["J1_HORN_Y"], cfg["Y_ARM"]
    X1, SKIRT_R = cfg["X1"], cfg["SKIRT_R"]

    sole = make_cyl((0.0, J1Y, 0.0), (0.0, J1Y + T, 0.0), SKIRT_R)
    sole_ext = make_box(0.0, X1, J1Y, J1Y + T, -R, R)
    top = Y_ARM + 10.0   # just above the J2 servo; the column keeps its full width up to here
    col_rect = make_box(X1 - T, X1, J1Y, top, -R, R)
    col_top = make_cyl((X1 - T, Y_ARM, 0.0), (X1, Y_ARM, 0.0), R)

    # Twin side gussets at |Z|=11.0..14.5 clear J1 horn screws (|Z|<=8.2) & J2 body screws (|Z|<=10.2)
    # They run past the J2 axis: the bands pull outside L2 and so bend the column sideways, which
    # pulls its printed layers apart. Ending the gussets lower concentrates that at their tips.
    pts_2d = [(-26.0, J1Y + T - 0.5), (X1 - T + 0.5, J1Y + T - 0.5), (X1 - T + 0.5, top),
              (X1 - T - 1.0, top), (X1 - T - 14.0, Y_ARM)]
    gusset_pos = (
        cq.Workplane(cq.Plane(origin=(0, 0, 11.0), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline(pts_2d).close().extrude(R - 11.0)
    )
    gusset_neg = (
        cq.Workplane(cq.Plane(origin=(0, 0, -R), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline(pts_2d).close().extrude(R - 11.0)
    )

    # Band hook: neck under L2, rail outside it, and a hook bar whose free end faces L2.
    # Bands slip on from the free end and pass under the bar; its wider tip keeps them on.
    hz, hw, nw = cfg["HOOK_Z"], cfg["HOOK_W"] / 2.0, cfg["NECK_HW"]
    hx0, hx1, hx2 = cfg["HOOK_X0"], cfg["HOOK_X1"], cfg["HOOK_X2"]
    y0, y1 = J1Y, J1Y + T
    neck = make_box(X1 - T, hx2 - 4.0, y0, y1, -nw, nw)
    # Rib from the column down to the neck, clear of the J2 servo above and the L2 tail beyond it
    rib = (
        cq.Workplane(cq.Plane(origin=(0, 0, -R), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline([(X1 - 1.0, y0), (cfg["X2H"] - 2.0, y0), (cfg["X2H"] - 2.0, y1), (X1 - 1.0, Y_ARM - cfg["DBOT"] - 5.0)])
        .close().extrude(2 * R)
    )
    arm_out = make_box(hx1, hx2, y0, y1, -nw, nw).edges("|Y and >X and <Z").fillet(4.0)
    rail = make_box(hx1, hx2, y0, y0 + cfg["HOOK_H"] + 5.0, -nw + 8.0, hz + hw + 6.0).edges("|Y and >X and >Z").fillet(4.0)
    bar = make_box(hx0, hx1 + 1.0, y0, y0 + cfg["HOOK_H"], hz - hw, hz + hw).edges("|X").chamfer(1.5)
    tip = make_box(hx0, hx0 + 2.0, y0, y0 + cfg["HOOK_H"], hz - hw - 2.0, hz + hw + 2.0)
    frame = neck.union(arm_out).union(rail).edges(cq.selectors.NearestToPointSelector((hx1, y0 + 3.0, nw))).fillet(5.0)
    root = make_triangle_prism_y(y0, y0 + cfg["HOOK_H"], [
        (hx1 + 0.5, hz - hw - 7.5), (hx1 + 0.5, hz + hw + 5.5), (hx1, hz + hw + 5.0),
        (hx1 - 5.0, hz + hw), (hx1 - 7.0, hz - hw), (hx1, hz - hw - 7.0)])
    hook = rib.union(frame).union(root).union(bar).union(tip)

    body = sole.union(sole_ext).union(col_rect).union(col_top).union(gusset_pos).union(gusset_neg).union(hook)
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J1"], mode="horn"))
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J2"], mode="body"))
    return body


def build_l2(cfg):
    """04_L2_upper_arm: J2 horn -> J3 motor carrier (axis-to-axis length A2), with a tail behind
    the J2 axis that carries the gravity-compensation band spool on its outer face."""
    T, R = cfg["T"], cfg["R"]
    X2H, Y_ARM, YLO, YHI, Z3 = cfg["X2H"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"], cfg["Z3"]

    plate = (
        make_box(X2H, X2H + T, YLO, YHI, 0.0, Z3)
        .union(make_cyl((X2H, Y_ARM, 0.0), (X2H + T, Y_ARM, 0.0), R))
        .union(make_cyl((X2H, Y_ARM, Z3), (X2H + T, Y_ARM, Z3), R))
    )

    pin_offset = min(42.0, Z3 * 0.24)
    pin_j3 = make_band_pin_y(X2H + T / 2.0, YHI - 0.5, Z3 - pin_offset, height=11.0, flat_x=X2H)
    # Tail for the gravity-compensation bands. An M4x25 button-head screw (head recessed in the
    # inner face) holds 11_band_spool in a shallow seat on the outer face.
    c, r = cfg["TAIL_C"], cfg["TAIL_R"]
    tail = make_prism_x(X2H, X2H + T, [(z, Y_ARM + y) for z, y in tail_hull_points(cfg)]).union(
        make_cyl((X2H, Y_ARM, -c), (X2H + T, Y_ARM, -c), r)
    )
    plate = plate.union(tail).union(pin_j3)
    plate = plate.cut(make_cyl((X2H - 1.0, Y_ARM, -c), (X2H + T + 1.0, Y_ARM, -c), 4.4 / 2))
    plate = plate.cut(make_cyl((X2H - 1.0, Y_ARM, -c), (X2H + 2.4, Y_ARM, -c), 8.2 / 2))
    plate = plate.cut(make_cyl((X2H + T - cfg["SPOOL_SEAT"], Y_ARM, -c), (X2H + T + 1.0, Y_ARM, -c), 12.3 / 2))

    for zc in (Z3 * 0.35, Z3 * 0.65):
        for dy in (-6.5, 6.5):
            plate = plate.cut(make_box(X2H - 1.0, X2H + T + 1.0, Y_ARM + dy - 1.5, Y_ARM + dy + 1.5, zc - 2.5, zc + 2.5))

    plate = plate.cut(make_dxl_cutout(cfg, *cfg["motors"]["J2"], mode="horn"))
    plate = plate.cut(make_dxl_cutout(cfg, *cfg["motors"]["J3"], mode="body"))
    return plate


def build_band_spool(cfg):
    """11_band_spool (common across all CRX models): holds the J2 gravity-compensation bands.
    Separate from L2 so that the M4 screw through it carries the lasting band load, not the bond
    between printed layers."""
    x0, y, z = cfg["X2H"] + cfg["T"] - cfg["SPOOL_SEAT"], cfg["Y_ARM"], -cfg["TAIL_C"]

    def cone(x, r0, r1, h):
        return cq.Workplane("XY").add(cq.Solid.makeCone(r0, r1, h, cq.Vector(x, y, z), cq.Vector(1, 0, 0)))

    body = (
        make_cyl((x0, y, z), (x0 + 15.5, y, z), 4.5)
        .union(make_cyl((x0, y, z), (x0 + 1.0, y, z), 6.0))
        .union(cone(x0 + 1.0, 6.0, 4.5, 1.5))
        .union(cone(x0 + 13.0, 4.5, 6.0, 1.5))
        .union(make_cyl((x0 + 14.5, y, z), (x0 + 15.5, y, z), 6.0))
    )
    return body.cut(make_cyl((x0 - 1.0, y, z), (x0 + 17.0, y, z), 4.4 / 2))


def build_l3(cfg):
    """05_L3_elbow_bracket: Short L-bracket from J3 horn to flipped J4 roll motor (l_3 = 0)."""
    T, R = cfg["T"], cfg["R"]
    X3H, Y_ARM, YLO, YHI = cfg["X3H"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"]
    Z3, Z4H, DFH, DBOT = cfg["Z3"], cfg["Z4H"], cfg["DFH"], cfg["DBOT"]

    z_back = Z4H - DFH
    z_plate0 = z_back - T
    x_min = -DBOT - 3.5

    arm = (
        make_box(X3H - T, X3H, YLO, YHI, Z3, z_back)
        .union(make_cyl((X3H - T, Y_ARM, Z3), (X3H, Y_ARM, Z3), R))
    )
    cross = make_box(x_min, X3H, YLO, YHI, z_plate0, z_back)

    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X3H - T - 5.0, z_plate0), (X3H - T + 0.5, z_plate0), (X3H - T + 0.5, z_plate0 - 5.0)]
    )
    pin_j3 = make_band_pin_y(X3H - T / 2.0, YHI - 0.5, z_plate0 + T / 2.0, height=11.0)

    body = arm.union(cross).union(gusset).union(pin_j3)
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J3"], mode="horn"))
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J4"], mode="body"))
    return body


def build_l4(cfg):
    """06_L4_forearm: J4 horn -> J5 motor carrier (length A3; whole forearm rolls with J4)."""
    T, R = cfg["T"], cfg["R"]
    X4, Y_ARM, YLO, YHI = cfg["X4"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"]
    Z4H, Z5 = cfg["Z4H"], cfg["Z5"]

    disc = (
        make_box(0.0, X4 + T, YLO, YHI, Z4H, Z4H + T)
        .union(make_cyl((0.0, Y_ARM, Z4H), (0.0, Y_ARM, Z4H + T), R))
    )
    arm = (
        make_box(X4, X4 + T, YLO, YHI, Z4H, Z5)
        .union(make_cyl((X4, Y_ARM, Z5), (X4 + T, Y_ARM, Z5), R))
    )
    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X4 - 4.5, Z4H + T - 0.5), (X4 + 0.5, Z4H + T - 0.5), (X4 + 0.5, Z4H + T + 6.0)]
    )

    body = disc.union(arm).union(gusset)

    z_mid = (Z4H + T + Z5 - 25.0) / 2.0
    for dy in (-6.5, 6.5):
        body = body.cut(make_box(X4 - 1.0, X4 + T + 1.0, Y_ARM + dy - 1.5, Y_ARM + dy + 1.5, z_mid - 2.5, z_mid + 2.5))

    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J4"], mode="horn"))
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J5"], mode="body"))
    return body


def build_l5(cfg):
    """07_L5_wrist_offset: J5 horn -> J6 roll motor at CRX non-spherical wrist offset (-D5 along X)."""
    T, R = cfg["T"], cfg["R"]
    X5H, X6, Y_ARM, YLO, YHI = cfg["X5H"], cfg["X6"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"]
    Z5, Z6H, DFH, DTOP, DBOT = cfg["Z5"], cfg["Z6H"], cfg["DFH"], cfg["DTOP"], cfg["DBOT"]
    j6_y_dir = cfg["j6_y_dir"]

    z_back = Z6H - DFH
    z_plate0 = z_back - T

    plate = (
        make_box(X5H - T, X5H, YLO, YHI, Z5, z_back)
        .union(make_cyl((X5H - T, Y_ARM, Z5), (X5H, Y_ARM, Z5), R))
    )

    if j6_y_dir[0] < 0:
        x_far = X6 - DTOP - 3.5
    else:
        x_far = X6 - DBOT - 3.5

    cross = make_box(x_far, X5H, YLO, YHI, z_plate0, z_back)

    # Keep gusset size strictly clear of J5 horn counterbore (Z <= Z5 + 8.2)
    gusset_sz = min(4.5, max(2.0, (z_plate0 - (Z5 + 8.8))))
    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X5H - T - gusset_sz, z_plate0 + 0.5), (X5H - T + 0.5, z_plate0 + 0.5), (X5H - T + 0.5, z_plate0 - gusset_sz)]
    )

    body = plate.union(cross).union(gusset)
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J5"], mode="horn"))
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J6"], mode="body"))
    return body


def build_gripper_handle(cfg):
    """08_gripper_handle (common across all CRX models; bolts to J6 horn PCD 12 mm)."""
    T = cfg["T"]
    X6, Y_ARM, Z6H = cfg["X6"], cfg["Y_ARM"], cfg["Z6H"]
    GRIP_M_Y, GRIP_M_Z = cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]
    GRIP_BODY_X_BACK = cfg["GRIP_BODY_X_BACK"]
    GRIP_HORN_X = cfg["GRIP_HORN_X"]

    wall_x0 = GRIP_BODY_X_BACK - T
    wall_x1 = GRIP_BODY_X_BACK

    flange_cyl = make_cyl((X6, Y_ARM, Z6H), (X6, Y_ARM, Z6H + T), 14.5).intersect(
        make_box(wall_x0, X6 + 20.0, Y_ARM - 20.0, Y_ARM + 20.0, Z6H - 1.0, Z6H + T + 1.0)
    )
    flange_neck = make_box(wall_x0, X6 + 10.0, Y_ARM - 20.0, Y_ARM, Z6H, Z6H + T)
    flange = flange_cyl.union(flange_neck)

    motor_wall = make_box(wall_x0, wall_x1, GRIP_M_Y - 30.0, Y_ARM - 10.5, Z6H, GRIP_M_Z + 14.0)

    palm_grip = (
        make_box(wall_x0, X6 + 10.0, GRIP_M_Y - 68.0, GRIP_M_Y - 28.0, Z6H + 2.0, Z6H + 22.0)
        .edges("|Y").fillet(4.5)
    )
    palm_grip = palm_grip.intersect(make_box(wall_x0, X6 + 20.0, GRIP_M_Y - 75.0, Y_ARM + 5.0, Z6H - 5.0, Z6H + 40.0))

    bridge = make_box(wall_x0, X6 + 10.0, GRIP_M_Y - 30.0, Y_ARM - 11.0, Z6H, Z6H + 14.0)

    pin_y = GRIP_M_Y + 5.5
    pin_z = Z6H + 11.0
    post_base = make_cyl((wall_x0, pin_y, pin_z), (GRIP_HORN_X + 1.0, pin_y, pin_z), 3.2)
    post_groove = make_cyl((GRIP_HORN_X + 1.0, pin_y, pin_z), (GRIP_HORN_X + 7.5, pin_y, pin_z), 2.3)
    post_cap = make_cyl((GRIP_HORN_X + 7.5, pin_y, pin_z), (GRIP_HORN_X + 9.5, pin_y, pin_z), 3.4)

    body = flange.union(motor_wall).union(palm_grip).union(bridge).union(post_base).union(post_groove).union(post_cap)
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["J6"], mode="horn"))
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["GRIP"], mode="body"))
    return body


def build_gripper_trigger(cfg):
    """09_gripper_trigger (common across all CRX models)."""
    T = cfg["T"]
    GRIP_HORN_X = cfg["GRIP_HORN_X"]
    GRIP_M_Y, GRIP_M_Z = cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]

    hub = make_cyl((GRIP_HORN_X, GRIP_M_Y, GRIP_M_Z), (GRIP_HORN_X + T, GRIP_M_Y, GRIP_M_Z), 11.5)
    lever_pts_zy = [
        (GRIP_M_Z - 3.0, GRIP_M_Y - 8.5),
        (GRIP_M_Z + 8.5, GRIP_M_Y - 8.5),
        (GRIP_M_Z + 18.0, GRIP_M_Y - 27.0),
        (GRIP_M_Z + 14.0, GRIP_M_Y - 43.0),
        (GRIP_M_Z + 4.5, GRIP_M_Y - 43.0),
        (GRIP_M_Z + 8.5, GRIP_M_Y - 27.0),
        (GRIP_M_Z - 4.0, GRIP_M_Y - 9.5),
    ]
    lever = make_prism_x(GRIP_HORN_X, GRIP_HORN_X + T, lever_pts_zy)

    tab_pts_zy = [
        (GRIP_M_Z - 4.5, GRIP_M_Y + 7.0),
        (GRIP_M_Z + 5.5, GRIP_M_Y + 7.0),
        (GRIP_M_Z + 4.5, GRIP_M_Y + 17.0),
        (GRIP_M_Z - 2.5, GRIP_M_Y + 17.0),
    ]
    tab = make_prism_x(GRIP_HORN_X, GRIP_HORN_X + T, tab_pts_zy)
    tpin_y = GRIP_M_Y + 13.5
    tpin_z = GRIP_M_Z + 1.0
    tpin_groove = make_cyl((GRIP_HORN_X + T - 0.5, tpin_y, tpin_z), (GRIP_HORN_X + T + 5.0, tpin_y, tpin_z), 2.3)
    tpin_cap = make_cyl((GRIP_HORN_X + T + 5.0, tpin_y, tpin_z), (GRIP_HORN_X + T + 7.0, tpin_y, tpin_z), 3.4)

    body = hub.union(lever).union(tab).union(tpin_groove).union(tpin_cap)
    body = body.cut(make_dxl_cutout(cfg, *cfg["motors"]["GRIP"], mode="horn"))
    return body


def build_wedge_30deg(cfg):
    """10_wedge_30deg (common across all CRX models)."""
    W, D = cfg["BASE_W"], cfg["BASE_D"]
    M5X, M5Z = cfg["BASE_M5_X"], cfg["BASE_M5_Z"]

    theta = math.radians(30.0)
    cos_t, sin_t = math.cos(theta), math.sin(theta)

    h_low = 12.0
    h_high = h_low + D * sin_t
    z_low = -(D / 2.0) * cos_t
    z_high = +(D / 2.0) * cos_t
    flange = 20.0
    flange_t = 8.0
    top_t = 8.0

    profile_zy = [
        (z_low - flange, 0.0),
        (z_high + flange, 0.0),
        (z_high + flange, flange_t),
        (z_high, flange_t),
        (z_high, h_high),
        (z_low, h_low),
        (z_low, flange_t),
        (z_low - flange, flange_t),
    ]
    wedge = make_prism_x(-W / 2.0, W / 2.0, profile_zy)

    cav_z0 = z_low + 4.0
    cav_y0_top = h_low + (cav_z0 - z_low) * math.tan(theta) - top_t / cos_t
    cav_y1_top = h_high - top_t / cos_t
    cav_zy = [
        (cav_z0, -1.0),
        (z_high - 4.0, -1.0),
        (z_high - 4.0, cav_y1_top),
        (cav_z0, max(2.0, cav_y0_top)),
    ]
    wedge = wedge.cut(make_prism_x(-56.0, 56.0, cav_zy))

    rear_win = make_box(-36.0, 36.0, flange_t, h_high - 12.0, z_high - 12.0, z_high + flange + 1.0)
    wedge = wedge.cut(rear_win)

    rib_zy = [
        (z_low + 2.0, 0.0),
        (z_high - 2.0, 0.0),
        (z_high - 2.0, cav_y1_top + 1.0),
        (z_low + 2.0, cav_y0_top + 1.0),
    ]
    for rx0 in (-38.0, 32.0):
        wedge = wedge.union(make_prism_x(rx0, rx0 + 6.0, rib_zy))

    top_mid_y = (h_low + h_high) / 2.0
    top_center = np.array([0.0, top_mid_y, 0.0])
    s_dir = np.array([0.0, sin_t, cos_t])
    n_dir = np.array([0.0, cos_t, -sin_t])

    pl_top = cq.Plane(origin=tuple(top_center.tolist()), xDir=(1, 0, 0), normal=tuple(n_dir.tolist()))
    j1_relief = cq.Workplane(pl_top).workplane(offset=-14.0).rect(44.0, 52.0).extrude(18.0)
    wedge = wedge.cut(j1_relief)

    for mx in (-M5X, M5X):
        side_x0 = -W / 2.0 - 1.0 if mx < 0 else 56.0
        side_x1 = -56.0 if mx < 0 else W / 2.0 + 1.0
        wedge = wedge.cut(make_box(side_x0, side_x1, flange_t + 2.0, 38.0, 14.0, z_high - 5.0))
        for ms in (-M5Z, M5Z):
            pt = top_center + np.array([mx, 0.0, 0.0]) + s_dir * ms
            wedge = wedge.cut(make_cyl(pt + n_dir * 4.0, pt - n_dir * 30.0, 5.5 / 2))
            wedge = wedge.cut(make_hex_prism(pt - n_dir * 8.0, pt - n_dir * 26.0, 8.6))

    z_ear_low = z_low - flange / 2.0
    z_ear_high = z_high + flange / 2.0
    for mx in (-M5X, M5X):
        for mz in (z_ear_low, z_ear_high):
            wedge = wedge.cut(make_cyl((mx, -1.0, mz), (mx, flange_t + 1.0, mz), 5.5 / 2))

    return wedge, top_center, n_dir, s_dir


# ---------------------------------------------------------------------------
# Print Orientation & Multi-Model Export
# ---------------------------------------------------------------------------

def orient_for_print(shape: cq.Workplane, rot_xyz_deg):
    s = shape
    rx, ry, rz = rot_xyz_deg
    if rx:
        s = s.rotate((0, 0, 0), (1, 0, 0), rx)
    if ry:
        s = s.rotate((0, 0, 0), (0, 1, 0), ry)
    if rz:
        s = s.rotate((0, 0, 0), (0, 0, 1), rz)
    bb = s.val().BoundingBox()
    cx = (bb.xmin + bb.xmax) / 2.0
    cy = (bb.ymin + bb.ymax) / 2.0
    return s.translate((-cx, -cy, -bb.zmin))


PART_BUILDERS = [
    ("01_base", build_base, (90, 0, 0)),
    ("02_j1_support_ring", build_ring, (-90, 0, 0)),
    ("03_L1_shoulder_column", build_l1, (90, 0, 0)),
    ("04_L2_upper_arm", build_l2, (0, -90, 0)),
    ("05_L3_elbow_bracket", build_l3, (90, 0, 0)),
    ("06_L4_forearm", build_l4, (90, 0, 0)),
    ("07_L5_wrist_offset", build_l5, (90, 0, 0)),
    ("08_gripper_handle", build_gripper_handle, (0, -90, 0)),
    ("09_gripper_trigger", build_gripper_trigger, (0, -90, 0)),
    ("11_band_spool", build_band_spool, (0, -90, 0)),
]

PART_COLORS = {
    "01_base": cq.Color(0.25, 0.25, 0.28, 1.0),
    "02_j1_support_ring": cq.Color(0.85, 0.45, 0.10, 1.0),
    "03_L1_shoulder_column": cq.Color(0.92, 0.92, 0.94, 1.0),
    "04_L2_upper_arm": cq.Color(0.92, 0.92, 0.94, 1.0),
    "05_L3_elbow_bracket": cq.Color(0.18, 0.65, 0.35, 1.0),
    "06_L4_forearm": cq.Color(0.92, 0.92, 0.94, 1.0),
    "07_L5_wrist_offset": cq.Color(0.18, 0.65, 0.35, 1.0),
    "08_gripper_handle": cq.Color(0.20, 0.45, 0.78, 1.0),
    "09_gripper_trigger": cq.Color(0.90, 0.30, 0.20, 1.0),
    "11_band_spool": cq.Color(0.88, 0.45, 0.10, 1.0),
}


def export_model(model: str, alpha: Optional[float], out_root: Path):
    cfg = build_params(alpha=alpha, model=model)
    used_alpha = cfg["alpha"]
    link_group = cfg["link_group"]
    reach = math.hypot(cfg["A2"] + cfg["A3"] + cfg["D6"], cfg["D5"])
    real_reach = math.hypot(cfg["crx"]["l_2"] + cfg["crx"]["l_4"] + cfg["crx"]["l_6"], cfg["crx"]["l_5"])
    alpha_tag = f"alpha{int(round(used_alpha * 100)):03d}"

    print(f"\n=== Building {cfg['display_name']} [{model}] (ALPHA = {used_alpha:.2f}, link_group = {link_group}) ===")
    print(f"  Scaled links [mm]: D1={cfg['D1']:.2f}, A2={cfg['A2']:.2f}, A3={cfg['A3']:.2f}, D5={cfg['D5']:.2f}, D6={cfg['D6']:.2f}")
    print(f"  Leader reach: {reach:.2f} mm (real {model}: {real_reach:.2f} mm) | J6 y_dir={cfg['j6_y_dir']}")

    common_step_dir = out_root / "step" / "models" / "common"
    common_stl_dir = out_root / "stl_models" / "common"
    group_step_dir = out_root / "step" / "models" / link_group
    group_stl_dir = out_root / "stl_models" / link_group
    asm_dir = out_root / "step" / "assembly"
    for d in (common_step_dir, common_stl_dir, group_step_dir, group_stl_dir, asm_dir):
        d.mkdir(parents=True, exist_ok=True)

    asm_parts = {}
    model_summary = {
        "model": model,
        "display_name": cfg["display_name"],
        "link_group": link_group,
        "alpha": used_alpha,
        "reach_mm": round(reach, 2),
        "real_reach_mm": round(real_reach, 2),
        "scaled_links_mm": {
            "D1": round(cfg["D1"], 2),
            "A2": round(cfg["A2"], 2),
            "A3": round(cfg["A3"], 2),
            "D5": round(cfg["D5"], 2),
            "D6": round(cfg["D6"], 2),
        },
        "j6_y_dir": list(cfg["j6_y_dir"]),
        "parts": {},
    }

    for name, fn, print_rot in PART_BUILDERS:
        shape_asm = fn(cfg)
        asm_parts[name] = shape_asm
        shape_print = orient_for_print(shape_asm, print_rot)

        is_common = name in COMMON_PART_NAMES
        step_dir = common_step_dir if is_common else group_step_dir
        stl_dir = common_stl_dir if is_common else group_stl_dir
        cq.exporters.export(shape_print, str(step_dir / f"{name}.step"))
        cq.exporters.export(shape_print, str(stl_dir / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)

        bb = shape_print.val().BoundingBox()
        vol_cm3 = shape_print.val().Volume() / 1000.0
        model_summary["parts"][name] = {
            "common": is_common,
            "print_bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
            "volume_cm3": round(vol_cm3, 2),
            "est_mass_pla_40pct_g": round(vol_cm3 * 1.24 * 0.65, 1),
        }
        tag = "[COMMON]" if is_common else f"[{link_group}]"
        print(f"  {name:24s} {tag:22s} | {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} mm | {vol_cm3:5.1f} cm3")

    # 10_wedge_30deg (common)
    wedge_asm, w_top_c, w_n, w_s = build_wedge_30deg(cfg)
    wedge_print = orient_for_print(wedge_asm, (90, 0, 0))
    cq.exporters.export(wedge_print, str(common_step_dir / "10_wedge_30deg.step"))
    cq.exporters.export(wedge_print, str(common_stl_dir / "10_wedge_30deg.stl"), tolerance=0.05, angularTolerance=0.1)

    bb_w = wedge_print.val().BoundingBox()
    vol_w = wedge_print.val().Volume() / 1000.0
    model_summary["parts"]["10_wedge_30deg"] = {
        "common": True,
        "print_bbox_mm": [round(bb_w.xlen, 2), round(bb_w.ylen, 2), round(bb_w.zlen, 2)],
        "volume_cm3": round(vol_w, 2),
        "est_mass_pla_40pct_g": round(vol_w * 1.24 * 0.65, 1),
    }

    # Assemblies (exported per link_group / model)
    asm_prefix = f"gello_{model}"
    asm_only = cq.Assembly(name=f"{asm_prefix}_{alpha_tag}")
    for name, shp in asm_parts.items():
        asm_only.add(shp, name=name, color=PART_COLORS[name])
    asm_only.export(str(asm_dir / f"{asm_prefix}_assembly_{alpha_tag}.step"))

    asm_full = cq.Assembly(name=f"{asm_prefix}_with_motors_{alpha_tag}")
    for name, shp in asm_parts.items():
        asm_full.add(shp, name=name, color=PART_COLORS[name])
    for mname, mdef in cfg["motors"].items():
        mvis = make_dxl_visual(cfg, *mdef)
        mcol = cq.Color(0.12, 0.12, 0.14, 1.0) if mname != "GRIP" else cq.Color(0.15, 0.15, 0.22, 1.0)
        asm_full.add(mvis, name=f"XL330_{mname}", color=mcol)
    asm_full.export(str(asm_dir / f"{asm_prefix}_assembly_with_motors_{alpha_tag}.step"))

    offset_30 = tuple((w_top_c + 8.0 * w_n).tolist())
    loc_30 = cq.Location(cq.Vector(*offset_30)) * cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -30.0)
    asm_30 = cq.Assembly(name=f"{asm_prefix}_30deg_{alpha_tag}")
    asm_30.add(wedge_asm, name="10_wedge_30deg", color=cq.Color(0.35, 0.35, 0.40, 1.0))
    for name, shp in asm_parts.items():
        asm_30.add(shp, name=name, loc=loc_30, color=PART_COLORS[name])
    for mname, mdef in cfg["motors"].items():
        mvis = make_dxl_visual(cfg, *mdef)
        asm_30.add(mvis, name=f"XL330_{mname}", loc=loc_30, color=cq.Color(0.12, 0.12, 0.14, 1.0))
    asm_30.export(str(asm_dir / f"{asm_prefix}_assembly_30deg_{alpha_tag}.step"))

    return model_summary


def main():
    parser = argparse.ArgumentParser(description="Generate FANUC CRX series GELLO CAD (STEP + STL)")
    parser.add_argument(
        "--model",
        type=str,
        default="all",
        choices=list(CRX_HARDWARE_SPECS.keys()) + ["all"],
        help="Target FANUC CRX model or 'all' (default: all)",
    )
    parser.add_argument(
        "--alpha",
        type=float,
        default=None,
        help="Optional kinematic scale factor override (uses model default if omitted)",
    )
    parser.add_argument(
        "--out-dir",
        type=str,
        default=str(Path(__file__).resolve().parent.parent),
        help="Output project root directory (default: the fanuc_crx folder)",
    )
    args = parser.parse_args()

    out_root = Path(args.out_dir)
    models = list(CRX_HARDWARE_SPECS.keys()) if args.model == "all" else [args.model]
    if args.model == "all" and args.alpha is not None:
        print(f"Warning: applying explicit --alpha={args.alpha} across all models.")

    all_summaries = {}
    for m in models:
        all_summaries[m] = export_model(m, alpha=args.alpha, out_root=out_root)

    meta_path = out_root / "renders" / "build_summary.json"
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    with open(meta_path, "w") as f:
        json.dump({"models": all_summaries}, f, indent=2)
    print(f"\nDone! Summary written to {meta_path}")


if __name__ == "__main__":
    main()
