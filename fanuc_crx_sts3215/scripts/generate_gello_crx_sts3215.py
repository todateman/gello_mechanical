#!/usr/bin/env python3
"""Parametric CAD generator for FANUC CRX series GELLO leader arms using FEETECH STS3215 servos.

Replaces hard-to-source DYNAMIXEL XL330 servos with widely available FEETECH STS3215 (7.4V)
serial bus servos (SO-101 leader gear-ratio mix: C001 1:345 on J2, C044 1:191 on J1/J3,
C046 1:147 on J4/J5/J6/Gripper — all share the exact same mechanical dimensions).

Supported FANUC CRX models (exact dimensions from official FANUC-CORPORATION/fanuc_description):
  - crx5ia    (CRX-5iA / CRX/5-10A)     : l_base=185, l_2=410, l_4=430, l_5=130, l_6=145 mm (default alpha=0.45)
  - crx10ia   (CRX-10iA / CRX/10-12A)   : l_base=245, l_2=540, l_4=540, l_5=150, l_6=160 mm (default alpha=0.35)
  - crx10ia_l (CRX-10iA/L / CRX/10-14A) : l_base=245, l_2=710, l_4=540, l_5=150, l_6=160 mm (default alpha=0.35)
  - crx20ia_l (CRX-20iA/L / CRX/20-14A) : l_base=245, l_2=710, l_4=540, l_5=150, l_6=160 mm (default alpha=0.35)

Note: Using alpha=0.35 for crx10ia, crx10ia_l, AND crx20ia_l means L1, L3, L4, L5 are 100% shared
across all three 10/20 kg models — ONLY 04_L2_upper_arm differs!
For 220x220 mm printers, crx10ia_l / crx20ia_l also exports a 2-piece bolted split L2
(04a_L2_upper_arm_splitA + 04b_L2_upper_arm_splitB, joined with 4x M3x10 + M3 nuts).

Verified FEETECH STS3215 mechanical dimensions (measured from TheRobotStudio/SO-ARM100 STS3215_03a.step):
  - Body length x width: 45.40 x 24.80 mm (nominal 45.23 x 24.73 mm; pocket 45.8 x 25.2 mm)
  - Shaft center from front (+y) end: 10.20 mm; from rear (-y) end: 35.20 mm; centered on width
  - Back mounting plane (Z=-15.90) to front horn face (Z=+18.70): DFH = 34.60 mm
  - Front circular horn (included): dia 20.0 mm, 4x M3x6 screws at 45-deg PCD 14.00 mm (±4.95, ±4.95),
    plus central M3x6 screw head relief (dia 7.2 mm x 2.2 mm deep)
  - Back case mounting screws (included 4x M2x6 TAP):
    lx = ±10.25 mm (pitch 20.5 mm), ly = -8.30 mm and -32.80 mm (pitch 24.5 mm), 2.0 mm shoulder
  - Back 5264-3P dual connector window: lx in [-10.0, +10.0], ly in [-20.0, -8.5] (through-slot)
  - Back idler shaft boss relief: centered on shaft (0, 0), dia 7.6 mm through back face
  - Raised pad on the back face: lx = ±9.20 mm, ly in [-29.90, -16.60], 1.8 mm high
    (cleared by an 18.9 x 13.8 x 2.4 mm pocket, otherwise the servo cannot seat flat)

Assembly coordinate convention:
  +Y : Up (J1 vertical axis; corresponds to FANUC +Z)
  +Z : Forward arm extension in home pose (corresponds to FANUC +X)
  +X : Pitch axis direction (corresponds to FANUC +Y; right-handed X x Y = Z)
"""

import argparse
import json
import math
from pathlib import Path
from typing import Dict, Optional

import cadquery as cq
import numpy as np


# ---------------------------------------------------------------------------
# Official FANUC CRX Kinematic Specs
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
        "default_alpha": 0.35,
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
        "default_alpha": 0.35,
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
    "05_L3_elbow_bracket",
    "08_gripper_handle",
    "09_gripper_trigger",
    "10_wedge_30deg",
    "11_band_spool",
)


# ---------------------------------------------------------------------------
# Parametric Design Configuration (FEETECH STS3215)
# ---------------------------------------------------------------------------

def build_params(alpha: Optional[float] = None, model: str = "crx10ia"):
    if model not in CRX_HARDWARE_SPECS:
        raise ValueError(f"Unsupported model '{model}'. Choose from {list(CRX_HARDWARE_SPECS.keys())}")
    spec = CRX_HARDWARE_SPECS[model]
    alpha = float(spec["default_alpha"]) if alpha is None else float(alpha)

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

    # Unscaled FEETECH STS3215 & structural hardware dimensions [mm]
    T = 9.0          # heavy-duty plate thickness for 55 g metal-gear servos
    R = 18.0         # link half-width (36.0 mm link width -> generous margin around 24.8 mm servo)

    DW = 24.80       # STS3215 case width
    DL = 45.40       # STS3215 case length
    DH = 31.80       # STS3215 case height between back (-15.9) and front (+15.9) mounting planes
    DHORN = 2.80     # front horn face (+18.7) above front case plane (+15.9)
    DFH = DH + DHORN # 34.60 mm: back mounting face (-15.9) to front horn mating face (+18.7)
    DTOP = 10.20     # shaft center to front (+y) case end
    DBOT = 35.20     # shaft center to rear (-y) case end
    HORN_R = 10.3    # clearance radius around Ø20.0 mm circular horn

    # Horn screws: 4x M3x6 machine screws (included with STS3215) at 45-deg PCD 14.00 mm
    HORN_OFFSET = 4.95      # ±4.95 mm in local x and y (r = 7.00 mm)
    HORN_HOLE_R = 3.3 / 2   # M3 clearance hole
    HORN_CB_R = 6.2 / 2     # M3 head / driver clearance
    HORN_SHOULDER = 3.0     # 3.0 mm shoulder -> M3x6 engages 3.0 mm into aluminum/POM horn
    J2_HORN_SHOULDER = 7.0  # J2 also carries the band load, so 7.0 mm there -> M3x10 engages 3.0 mm

    # Back case mounting screws: 4x M2x6 TAP (included with STS3215)
    # Measured from STS3215_03a.step: lx = ±10.25, ly = -8.30 and -32.80
    BODY_LX = 10.25
    BODY_LY_NEAR = -8.30
    BODY_LY_FAR = -32.80
    BODY_HOLE_R = 2.35 / 2  # M2 clearance hole
    BODY_CB_R = 4.6 / 2     # M2 pan-head / driver clearance
    BODY_SHOULDER = 2.0     # 2.0 mm shoulder -> M2x6 engages 4.0 mm into PA+GF case

    # Raised pad on the case back (measured from STS3215_03a.step)
    PAD_W, PAD_L, PAD_H = 18.4, 13.3, 1.8   # local x, local y, height above the back face
    PAD_LY = -23.27                         # pad centre along the body
    PAD_CLEAR = 0.25                        # clearance per side
    PAD_POCKET = 2.4                        # pocket depth (0.6 mm under the pad)

    # J1 mounting & large-radius thrust support ring
    J1_HORN_Y = DFH                        # 34.60 mm above base top Y=0
    RING_CLEARANCE = 0.20                  # running clearance under L1 sole
    RING_TOP_Y = J1_HORN_Y - RING_CLEARANCE # 34.40 mm = 172 layers of 0.20 mm
    RING_BORE_R = 40.0                     # clears STS3215 max corner radius sqrt(12.4^2 + 35.2^2) = 37.32 mm
    RING_OUT_R = 46.0                      # thrust annulus R40..46 (mean radius 43.0 mm!)
    RING_BOLT_R = 50.5                     # 4x M3x10 bolt circle
    RING_PAD_R = 56.0                      # bolt pads outer radius
    RING_PAD_H = 5.5
    RING_LAND_H = 6.0
    RING_LEG_HW = 14.0
    SKIRT_R = RING_OUT_R                   # 46.0 mm L1 sole disc radius

    # Base plate dimensions (sized cleanly for STS3215 ring + Waveshare/FE-URT-2 board)
    BASE_W = 190.0   # X in [-95, +95]
    BASE_D = 130.0   # Z in [-65, +65]
    BASE_T = 9.0     # Y in [-9.0, 0.0]
    BASE_M5_X = 82.0 # 164 mm pitch
    BASE_M5_Z = 52.0 # 104 mm pitch

    # Cable grooves under the base, so that it can also stand flat on a desk
    GROOVE_D = 6.0      # depth from the underside (3.0 mm of plate stays above it)
    GROOVE_W = 10.0     # fits two 5264-3P cables side by side
    OUTLET_W, OUTLET_L = 14.0, 9.0  # passes a 5264-3P plug

    # J2 gravity compensation: rubber bands from a tail on L2 (opposite the arm) down to a
    # hook on L1. The bands shorten as the arm rises, so their moment follows the arm's weight.
    TAIL_R = 8.0        # tail tip radius
    # J2 axis to tail pin: 31 mm, or less where the arm sits lower, so the tail clears the L1 sole
    TAIL_C = min(31.0, D1 - DFH - T - TAIL_R - 3.0)
    SPOOL_SEAT = 1.0    # spool base sits this deep in the tail
    HOOK_Z = 28.0       # hook is this far forward of the J2 axis, which also offsets the forearm
    HOOK_W = 10.0       # hook bar width
    HOOK_H = 14.0       # hook bar height (the rail is 5 mm higher)
    HOOK_X0 = 79.6      # free end of the hook bar (2 mm outside L2)
    HOOK_X1 = 97.0      # hook bar meets its rail
    HOOK_X2 = 112.0     # outer edge of the rail
    NECK_HW = 14.0      # half-width of the neck where L2 passes over it

    # Derived joint frames in assembly coordinates
    Y_ARM = D1
    YLO = Y_ARM - R
    YHI = Y_ARM + R

    X1 = 34.0               # +X face of L1 column (seats J2 motor back)
    X2H = X1 + DFH          # 68.6: J2 horn face (+X)
    X3H = X2H - DFH         # 34.0: J3 horn face (-X)
    Z3 = A2                 # J3 & J4 axis intersection (l_3 = 0)
    Z5 = A2 + A3            # J5 axis
    J3_TO_J4H = 55.0        # unscaled clearance from J3 axis to J4 horn face (11.4 mm back gap + 9 mm plate + 34.6 DFH)
    Z4H = Z3 + J3_TO_J4H    # J4 horn face (+Z)
    X4 = 20.0               # -X face of L4 arm (seats J5 motor back)
    X5H = X4 - DFH          # -14.6: J5 horn face (-X)
    X6 = -D5                # J6 roll axis (-X = -Y_fanuc)
    Z6H = Z5 + D6           # J6 horn face (+Z) = scaled flange face

    # Geometric feasibility assertions
    # Note: J2 uses y_dir=(0, -1, 0) so the short 10.2 mm end goes DOWN (-Y) and the 35.2 mm end goes UP (+Y).
    # That clears L1 sole plate (Y = 34.6 + 9.0 = 43.6) cleanly even for short D1!
    assert D1 > J1_HORN_Y + T + DTOP + 2.0, (
        f"{model} alpha={alpha} too small: J2 bottom ({D1-DTOP:.1f}) collides with L1 sole ({J1_HORN_Y+T:.1f})"
    )
    assert A3 > J3_TO_J4H + T + DBOT + 6.0, (
        f"{model} alpha={alpha} too small: L4 forearm too short for J4 horn and J5 motor"
    )
    # J6 always uses y_dir=(+1, 0, 0) so its short 10.2 mm end faces +X toward L5 plate (X5H-T = -23.6)
    # and all 4 J6 back screws sit at X6-8.3 and X6-32.8, >15 mm clear of L5 plate!
    assert D5 >= abs(X5H - T) + DTOP + 4.0, (
        f"{model} alpha={alpha} too small: D5 ({D5:.1f}) too narrow for J6 body vs L5 plate"
    )
    assert D6 >= DFH + T + 10.0, (
        f"{model} alpha={alpha} too small: D6 ({D6:.1f}) too short for J6 motor + L5 cross plate + J5 screws"
    )

    # Motor frame definitions: (horn_face_origin, z_dir_to_mating_part, y_dir_along_45.4mm_body_toward_horn_end)
    # Note: z_dir is IDENTICAL to XL330 version -> theoretical joint_signs = [1, 1, 1, -1, 1, -1] for ALL 4 models!
    motors = {
        "J1": ((0.0, J1_HORN_Y, 0.0), (0, 1, 0), (0, 0, -1)),
        "J2": ((X2H, Y_ARM, 0.0), (1, 0, 0), (0, -1, 0)),      # short end down, long end up (+Y)
        "J3": ((X3H, Y_ARM, Z3), (-1, 0, 0), (0, 0, 1)),
        "J4": ((0.0, Y_ARM, Z4H), (0, 0, 1), (1, 0, 0)),       # long end -X, completely clear of L3 arm (+25..+34)
        "J5": ((X5H, Y_ARM, Z5), (-1, 0, 0), (0, 0, 1)),
        "J6": ((X6, Y_ARM, Z6H), (0, 0, 1), (1, 0, 0)),        # long end -X, completely clear of L5 plate (-23.6..-14.6)
    }

    # Gripper motor (ID 7: STS3215-C046 1:147) mounted below J6 flange screws
    # J6 flange center is (X6, Y_ARM, Z6H); J6 horn M3 screw counterbores stay inside Y >= Y_ARM - 8.1.
    # Place GRIP motor shaft at Y = Y_ARM - 24.0 with y_dir=(0, +1, 0):
    #   motor body Y spans [Y_ARM - 24.0 - 35.2, Y_ARM - 24.0 + 10.2] = [Y_ARM - 59.2, Y_ARM - 13.8]
    #   -> 100% below J6 horn screws (5.7 mm gap)!
    GRIP_M_Y = Y_ARM - 24.0
    GRIP_M_Z = Z6H + 30.0
    GRIP_BODY_X_BACK = X6 - 8.0            # handle wall X = X6 - 17.0 .. X6 - 8.0
    GRIP_HORN_X = GRIP_BODY_X_BACK + DFH   # X6 + 26.6
    motors["GRIP"] = ((GRIP_HORN_X, GRIP_M_Y, GRIP_M_Z), (1, 0, 0), (0, 1, 0))

    return locals()


# ---------------------------------------------------------------------------
# Geometry Helpers (all dimensions in mm)
# ---------------------------------------------------------------------------

def _norm(v):
    arr = np.asarray(v, dtype=float)
    return tuple((arr / np.linalg.norm(arr)).tolist())


class LocalFrame:
    """Right-handed local motor frame: +z is horn axis pointing into mating part,
    origin is on the horn face (+18.7), +y points along body toward the horn (short 10.2 mm) end."""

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
    pl = cq.Plane(origin=(0.0, y1, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, -1.0, 0.0))
    return cq.Workplane(pl).polyline(pts_xz).close().extrude(y1 - y0)


def make_prism_x(x0, x1, pts_zy):
    pl = cq.Plane(origin=(x1, 0.0, 0.0), xDir=(0.0, 0.0, 1.0), normal=(-1.0, 0.0, 0.0))
    return cq.Workplane(pl).polyline(pts_zy).close().extrude(x1 - x0)


def make_band_pin_y(x, y_base, z, height=12.0, flat_x=None):
    shaft = make_cyl((x, y_base - 1.5, z), (x, y_base + 3.0, z), 3.2)
    groove = make_cyl((x, y_base + 3.0, z), (x, y_base + height - 2.5, z), 2.4)
    cap = make_cyl((x, y_base + height - 2.5, z), (x, y_base + height, z), 4.0)
    pin = shaft.union(groove).union(cap)
    if flat_x is not None:
        keeper = make_box(flat_x, flat_x + 30.0, y_base - 3.0, y_base + height + 2.0, z - 10.0, z + 10.0)
        pin = pin.intersect(keeper)
    return pin


def make_sts3215_cutout(cfg, origin, z_dir, y_dir, mode="both", horn_shoulder=None, seat_recess=0.1):
    """Boolean subtraction volume for a FEETECH STS3215 servo. The servo seat is cut seat_recess deep.
    mode:
      'horn' : 4x M3x6 horn screws (45-deg PCD 14 mm) + central M3 screw head relief
      'body' : body clearance envelope + 4x M2x6 back screws + 5264-3P cable window + back idler boss relief
      'both' : all features
    """
    f = LocalFrame(origin, z_dir, y_dir)
    DW, DL, DFH, DHORN = cfg["DW"], cfg["DL"], cfg["DFH"], cfg["DHORN"]
    DTOP, DBOT, HORN_R = cfg["DTOP"], cfg["DBOT"], cfg["HORN_R"]
    HO = cfg["HORN_OFFSET"]
    H_R, H_CB, H_SH = cfg["HORN_HOLE_R"], cfg["HORN_CB_R"], cfg["HORN_SHOULDER"]
    if horn_shoulder is not None:
        H_SH = horn_shoulder
    B_LX, B_YN, B_YF = cfg["BODY_LX"], cfg["BODY_LY_NEAR"], cfg["BODY_LY_FAR"]
    B_R, B_CB, B_SH = cfg["BODY_HOLE_R"], cfg["BODY_CB_R"], cfg["BODY_SHOULDER"]

    solids = []

    if mode in ("body", "both"):
        # Case body clearance envelope
        pl_body = f.plane(lz_offset=-(DFH + DHORN + seat_recess - 0.1) / 2.0)
        body_box = cq.Workplane(pl_body).center(0, (DTOP - DBOT) / 2.0).box(
            DW + 0.5, DL + 0.5, DFH - DHORN + 0.1 + seat_recess
        )
        solids.append(body_box)
        solids.append(make_cyl(f.p(0, 0, -DFH + 1.0), f.p(0, 0, 0.0), HORN_R))

        # 4x M2x6 TAP case-back screws (lx=±10.25, ly=-8.30 & -32.80)
        for lx in (-B_LX, B_LX):
            for ly in (B_YN, B_YF):
                solids.append(make_cyl(f.p(lx, ly, -DFH + 0.5), f.p(lx, ly, -DFH - 15.0), B_R))
                solids.append(make_cyl(f.p(lx, ly, -DFH - B_SH), f.p(lx, ly, -DFH - 17.0), B_CB))

        # Dual 5264-3P rear connector pass-through window (leaves plenty of room for both 3-pin plugs)
        # In STS3215_03a.step: connectors sit around ly = -14.05, lx = [-9.2, +9.2], protruding past -DFH
        pl_cab = f.plane(lz_offset=-DFH - 6.0)
        cab_win = cq.Workplane(pl_cab).center(0.0, -14.5).box(20.0, 12.0, 16.0)
        solids.append(cab_win)

        # Rear idler shaft boss clearance hole (Ø6 mm boss protrudes 2.4 mm past back face -DFH)
        solids.append(make_cyl(f.p(0, 0, -DFH + 1.0), f.p(0, 0, -DFH - 5.0), 3.8))

        # Pocket for the raised pad on the case back
        pd = cfg["PAD_POCKET"]
        solids.append(
            cq.Workplane(f.plane(lz_offset=-DFH - pd / 2.0 + 0.05)).center(0.0, cfg["PAD_LY"]).box(
                cfg["PAD_W"] + 2 * cfg["PAD_CLEAR"], cfg["PAD_L"] + 2 * cfg["PAD_CLEAR"], pd + 0.1
            )
        )

    if mode in ("horn", "both"):
        # 4x M3x6 machine screws on 45-deg PCD 14.00 mm (±4.95, ±4.95)
        for lx in (-HO, HO):
            for ly in (-HO, HO):
                solids.append(make_cyl(f.p(lx, ly, -0.5), f.p(lx, ly, 16.0), H_R))
                solids.append(make_cyl(f.p(lx, ly, H_SH), f.p(lx, ly, 18.0), H_CB))
        # Center M3x6 horn retention screw head relief (Ø7.2 mm x 2.2 mm deep)
        solids.append(make_cyl(f.p(0, 0, -0.5), f.p(0, 0, 2.2), 3.6))

    out = solids[0]
    for s in solids[1:]:
        out = out.union(s)
    return out


def make_sts3215_visual(cfg, origin, z_dir, y_dir):
    """Exact 1:1 visual/collision reference model of an STS3215 servo
    (45.4x24.8x31.8 + Ø20 horn + rear idler + raised pad on the back)."""
    f = LocalFrame(origin, z_dir, y_dir)
    DW, DL, DH, DHORN, DFH = cfg["DW"], cfg["DL"], cfg["DH"], cfg["DHORN"], cfg["DFH"]
    DTOP, DBOT = cfg["DTOP"], cfg["DBOT"]
    pl_body = f.plane(lz_offset=-(DFH + DHORN) / 2.0)
    body = cq.Workplane(pl_body).center(0, (DTOP - DBOT) / 2.0).box(DW, DL, DH)
    horn = make_cyl(f.p(0, 0, -DHORN), f.p(0, 0, 0.0), 10.0)
    rear_boss = make_cyl(f.p(0, 0, -DFH - 2.4), f.p(0, 0, -DFH), 3.0)
    pad = cq.Workplane(f.plane(lz_offset=-DFH - cfg["PAD_H"] / 2.0 + 0.05)).center(0.0, cfg["PAD_LY"]).box(
        cfg["PAD_W"], cfg["PAD_L"], cfg["PAD_H"] + 0.1
    )
    return body.union(horn).union(rear_boss).union(pad)


def tail_hull_points(cfg):
    """(Z, Y - Y_ARM) corners of the tangent hull between the L2 end disc and the tail tip."""
    R, c, r = cfg["R"], cfg["TAIL_C"], cfg["TAIL_R"]
    nz = (R - r) / c
    ny = math.sqrt(1.0 - nz * nz)
    return [(R * nz, R * ny), (-c + r * nz, r * ny), (-c + r * nz, -r * ny), (R * nz, -R * ny)]


# ---------------------------------------------------------------------------
# Individual Printable Part Builders (in Assembly Coordinates)
# ---------------------------------------------------------------------------

def build_base(cfg):
    """01_base (common across all 4 CRX models): heavy-duty base plate with STS3215 J1 mount,
    M3 nut pockets for R50.5 thrust ring, M5 desk/wedge holes, and Waveshare/FE-URT-2 tie slots."""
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
    cuts = [make_sts3215_cutout(cfg, *cfg["motors"]["J1"], mode="body", seat_recess=0.0)]

    # 4x M3 through holes + bottom hex nut pockets (Y = -9.0 .. -6.0) for support ring
    for rx, rz in ((R_BOLT, 0.0), (-R_BOLT, 0.0), (0.0, R_BOLT), (0.0, -R_BOLT)):
        cuts.append(make_cyl((rx, -BT - 1.0, rz), (rx, 1.0, rz), 3.4 / 2))
        cuts.append(make_hex_prism((rx, -BT - 0.2, rz), (rx, -BT + 3.2, rz), 5.7))

    # 4x M5 holes for desk mounting or 30-deg wedge attachment
    for mx in (-M5X, M5X):
        for mz in (-M5Z, M5Z):
            cuts.append(make_cyl((mx, -BT - 1.0, mz), (mx, 1.0, mz), 5.5 / 2))

    # Cable-tie slots on +X side for Waveshare 25514 / Seeed 105990190 / FE-URT-2 board
    for tx in (64.0, 76.0):
        for tz in (-24.0, 24.0):
            cuts.append(make_box(tx - 1.5, tx + 1.5, -BT - 1.0, 1.0, tz - 4.5, tz + 4.5))

    # Underside cable grooves from the J1 connector window. The -X one leads the J2 cable up beside
    # the ring; the diagonal one leads the driver-board cable up between two ring legs.
    y0, y1 = -BT - 1.0, -BT + cfg["GROOVE_D"]
    gw, ow, ol = cfg["GROOVE_W"], cfg["OUTLET_W"], cfg["OUTLET_L"]
    zc = 15.6
    cuts.append(make_box(-61.0, 16.0, y0, y1, zc - 4.9, zc + 4.9))
    cuts.append(make_box(-61.0 - ol / 2, -61.0 + ol / 2, -BT - 1.0, 1.0, zc - ow / 2, zc + ow / 2))
    diag = cq.Workplane(cq.Plane(origin=(0, y0, 0), xDir=(1, 0, 1), normal=(0, 1, 0)))
    r0, r1 = zc * math.sqrt(2.0), 43.0 * math.sqrt(2.0)
    cuts.append(diag.center((r0 + r1) / 2, 0).rect(r1 - r0, gw).extrude(y1 - y0))
    cuts.append(diag.center(r1, 0).rect(ol, ow).extrude(BT + 2.0))

    # Front (+Z) zero-pose indicator notch
    cuts.append(make_box(-2.5, 2.5, -1.5, 1.0, D / 2 - 7.0, D / 2 + 1.0))

    for c in cuts:
        plate = plate.cut(c)
    return plate


def build_ring(cfg):
    """02_j1_support_ring (common across all 4 CRX models): large-radius thrust support ring
    (R40..46 mm annulus at Y=34.40 mm, 0.2 mm below STS3215 J1 horn face Y=34.60 mm)."""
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

    # M3x10 bolt holes + counterbore (seat at Y=2.5 -> 2.5 - (-6.0) = 8.5 mm + 2.4 mm nut -> M3x10 flush!)
    for rx, rz in ((R_BOLT, 0.0), (-R_BOLT, 0.0), (0.0, R_BOLT), (0.0, -R_BOLT)):
        body = body.cut(make_cyl((rx, -1.0, rz), (rx, PAD_H + 1.0, rz), 3.4 / 2))
        body = body.cut(make_cyl((rx, 2.5, rz), (rx, PAD_H + 2.0, rz), 6.2 / 2))
    return body


def build_l1(cfg):
    """03_L1_shoulder_column: J1 horn -> J2 STS3215 carrier.
    J2 motor uses y_dir=(0,-1,0) so its 35.2 mm rear body extends UPWARD (+Y), clearing the L1 sole
    plate cleanly. The sole reaches out under L2 to a hook for the J2 gravity-compensation bands.
    Twin side gussets at |Z|=14.0..18.0 completely clear J1 M3 horn screws (|Z|<=8.1) and J2 M2 body screws (|Z|<=12.6)."""
    T, R = cfg["T"], cfg["R"]
    J1Y, Y_ARM, DBOT = cfg["J1_HORN_Y"], cfg["Y_ARM"], cfg["DBOT"]
    X1, SKIRT_R = cfg["X1"], cfg["SKIRT_R"]

    col_top_y = Y_ARM + DBOT + 4.0  # covers J2 far body screw at Y_ARM + 32.8 + margin!

    sole = make_cyl((0.0, J1Y, 0.0), (0.0, J1Y + T, 0.0), SKIRT_R)
    sole_ext = make_box(0.0, X1, J1Y, J1Y + T, -R, R)
    col = make_box(X1 - T, X1, J1Y, col_top_y, -R, R)

    # Twin side gussets at Z = [-18.0, -14.0] and [+14.0, +18.0] (4 mm thick each)
    # J2 body M2 screws sit at Z = ±10.25 (counterbore outer edge |Z| = 12.55 < 14.0 -> 100% clear!)
    # J1 horn M3 screws sit at Z = ±4.95 (counterbore outer edge |Z| = 8.05 < 14.0 -> 100% clear!)
    # They run to the top of the column: the J2 bands pull outside L2 and so bend the column sideways,
    # which it could not take alone where the connector window and the pad pocket cut through it.
    pts_2d = [(-14.0, J1Y + T - 0.5), (X1 - T + 0.5, J1Y + T - 0.5), (X1 - T + 0.5, col_top_y), (X1 - T - 14.0, col_top_y)]
    gusset_pos = (
        cq.Workplane(cq.Plane(origin=(0, 0, 14.0), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline(pts_2d).close().extrude(R - 14.0)
    )
    gusset_neg = (
        cq.Workplane(cq.Plane(origin=(0, 0, -R), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline(pts_2d).close().extrude(R - 14.0)
    )

    # Band hook: neck under L2, rail outside it, and a hook bar whose free end faces L2.
    # Bands slip on from the free end and pass under the bar; its wider tip keeps them on.
    hz, hw, nw = cfg["HOOK_Z"], cfg["HOOK_W"] / 2.0, cfg["NECK_HW"]
    hx0, hx1, hx2 = cfg["HOOK_X0"], cfg["HOOK_X1"], cfg["HOOK_X2"]
    y0, y1 = J1Y, J1Y + T
    neck = make_box(X1 - T, hx2 - 4.0, y0, y1 + 1.0, -nw, nw)
    rib_top = Y_ARM - cfg["DTOP"] - 8.0
    # Rib from the column down to the neck, clear of the J2 servo above and the L2 tail beyond it
    rib = (
        cq.Workplane(cq.Plane(origin=(0, 0, -R), xDir=(1, 0, 0), normal=(0, 0, 1)))
        .polyline([(X1 - 1.0, y0), (cfg["X2H"] - 2.0, y0), (cfg["X2H"] - 2.0, y1), (X1 - 1.0, rib_top)]).close().extrude(2 * R)
    )
    arm_out = make_box(hx1, hx2, y0, y1 + 1.0, -nw, nw).edges("|Y and >X and <Z").fillet(4.0)
    rail = make_box(hx1, hx2, y0, y0 + cfg["HOOK_H"] + 5.0, -nw + 8.0, hz + hw + 6.0).edges("|Y and >X and >Z").fillet(4.0)
    bar = make_box(hx0, hx1 + 1.0, y0, y0 + cfg["HOOK_H"], hz - hw, hz + hw).edges("|X").chamfer(1.5)
    tip = make_box(hx0, hx0 + 2.0, y0, y0 + cfg["HOOK_H"], hz - hw - 2.0, hz + hw + 2.0)
    frame = neck.union(arm_out).union(rail).edges(cq.selectors.NearestToPointSelector((hx1, y0 + 3.0, nw))).fillet(5.0)
    root = make_triangle_prism_y(y0, y0 + cfg["HOOK_H"], [
        (hx1 + 0.5, hz - hw - 7.5), (hx1 + 0.5, hz + hw + 5.5), (hx1, hz + hw + 5.0),
        (hx1 - 5.0, hz + hw - 0.0), (hx1 - 7.0, hz - hw + 0.0), (hx1, hz - hw - 7.0)])
    hook = rib.union(frame).union(root).union(bar).union(tip)

    body = sole.union(sole_ext).union(col).union(gusset_pos).union(gusset_neg).union(hook)
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J1"], mode="horn"))
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J2"], mode="body"))
    return body


def build_l2(cfg):
    """04_L2_upper_arm: J2 horn -> J3 STS3215 carrier (axis-to-axis length A2), with a tail behind
    the J2 axis that carries the gravity-compensation band spool on its outer face."""
    T, R = cfg["T"], cfg["R"]
    X2H, Y_ARM, YLO, YHI, Z3 = cfg["X2H"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"], cfg["Z3"]

    plate = (
        make_box(X2H, X2H + T, YLO, YHI, 0.0, Z3)
        .union(make_cyl((X2H, Y_ARM, 0.0), (X2H + T, Y_ARM, 0.0), R))
        .union(make_cyl((X2H, Y_ARM, Z3), (X2H + T, Y_ARM, Z3), R))
    )

    # Tail for the gravity-compensation bands. An M4x25 button-head screw (head recessed in the
    # inner face, clear of the J2 servo) holds 11_band_spool in a shallow seat on the outer face.
    c, r = cfg["TAIL_C"], cfg["TAIL_R"]
    tail = make_prism_x(X2H, X2H + T, [(z, Y_ARM + y) for z, y in tail_hull_points(cfg)]).union(
        make_cyl((X2H, Y_ARM, -c), (X2H + T, Y_ARM, -c), r)
    )

    pin_offset = min(46.0, Z3 * 0.24)
    pin_j3 = make_band_pin_y(X2H + T / 2.0, YHI - 0.5, Z3 - pin_offset, height=12.0, flat_x=X2H)
    plate = plate.union(tail).union(pin_j3)
    plate = plate.cut(make_cyl((X2H - 1.0, Y_ARM, -c), (X2H + T + 1.0, Y_ARM, -c), 4.4 / 2))
    plate = plate.cut(make_cyl((X2H - 1.0, Y_ARM, -c), (X2H + 2.4, Y_ARM, -c), 8.2 / 2))
    plate = plate.cut(make_cyl((X2H + T - cfg["SPOOL_SEAT"], Y_ARM, -c), (X2H + T + 1.0, Y_ARM, -c), 12.3 / 2))

    # Cable-tie slots along arm center
    for zc in (Z3 * 0.36, Z3 * 0.62):
        for dy in (-8.5, 8.5):
            plate = plate.cut(make_box(X2H - 1.0, X2H + T + 1.0, Y_ARM + dy - 1.8, Y_ARM + dy + 1.8, zc - 3.0, zc + 3.0))

    plate = plate.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J2"], mode="horn", horn_shoulder=cfg["J2_HORN_SHOULDER"]))
    plate = plate.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J3"], mode="body"))
    return plate


def build_band_spool(cfg):
    """11_band_spool (common across all 4 CRX models): holds the J2 gravity-compensation bands.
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


def build_l2_split_pair(cfg):
    """Optional 2-piece lap-jointed L2 for 220x220 mm printers (used for long crx10ia_l / crx20ia_l).
    Joined at Z = Z3/2 with a 36 mm stepped lap joint and 4x M3x10 bolts + M3 hex nuts."""
    l2_full = build_l2(cfg)
    T, R = cfg["T"], cfg["R"]
    X2H, Y_ARM, YLO, YHI, Z3 = cfg["X2H"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"], cfg["Z3"]
    z_mid = Z3 / 2.0
    lap = 18.0  # overlap region: [z_mid - 18, z_mid + 18] (36 mm total lap)
    x_mid = X2H + T / 2.0

    # Part A (J2 side): Z <= z_mid - lap full thickness, plus lower-X half (X <= x_mid) across lap
    mask_a = make_box(X2H - 5.0, X2H + T + 20.0, YLO - 20.0, YHI + 25.0, -cfg["TAIL_C"] - 12.0, z_mid - lap).union(
        make_box(X2H - 5.0, x_mid, YLO - 20.0, YHI + 25.0, z_mid - lap - 0.1, z_mid + lap)
    )
    # Part B (J3 side): Z >= z_mid + lap full thickness, plus upper-X half (X >= x_mid) across lap
    mask_b = make_box(X2H - 5.0, X2H + T + 5.0, YLO - 20.0, YHI + 25.0, z_mid + lap, Z3 + R + 5.0).union(
        make_box(x_mid, X2H + T + 5.0, YLO - 20.0, YHI + 25.0, z_mid - lap, z_mid + lap + 0.1)
    )

    part_a = l2_full.intersect(mask_a)
    part_b = l2_full.intersect(mask_b)

    # 4x M3x10 bolt holes + nut pockets (on X2H side) + cap-head counterbores (on X2H+T side)
    for dz in (-10.0, 10.0):
        for dy in (-10.0, 10.0):
            hole = make_cyl((X2H - 2.0, Y_ARM + dy, z_mid + dz), (X2H + T + 2.0, Y_ARM + dy, z_mid + dz), 3.4 / 2)
            nut = make_hex_prism((X2H - 0.2, Y_ARM + dy, z_mid + dz), (X2H + 2.6, Y_ARM + dy, z_mid + dz), 5.7)
            part_a = part_a.cut(hole).cut(nut)
            part_b = part_b.cut(hole)

    return part_a, part_b


def build_l3(cfg):
    """05_L3_elbow_bracket (common across all 4 CRX models): J3 horn -> flipped J4 STS3215 carrier."""
    T, R = cfg["T"], cfg["R"]
    X3H, Y_ARM, YLO, YHI = cfg["X3H"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"]
    Z3, Z4H, DFH, DBOT = cfg["Z3"], cfg["Z4H"], cfg["DFH"], cfg["DBOT"]

    z_back = Z4H - DFH
    z_plate0 = z_back - T
    x_min = -DBOT - 4.0  # -39.2 mm: strong margin past J4 far screw at X=-32.8

    arm = (
        make_box(X3H - T, X3H, YLO, YHI, Z3, z_back)
        .union(make_cyl((X3H - T, Y_ARM, Z3), (X3H, Y_ARM, Z3), R))
    )
    cross = make_box(x_min, X3H, YLO, YHI, z_plate0, z_back)

    # Inner corner gusset (stays well clear of J3 horn M3 counterbores Z <= Z3 + 8.05)
    gsz = min(5.0, max(2.0, z_plate0 - (Z3 + 8.5)))
    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X3H - T - gsz, z_plate0 + 0.5), (X3H - T + 0.5, z_plate0 + 0.5), (X3H - T + 0.5, z_plate0 - gsz)]
    )
    pin_j3 = make_band_pin_y(X3H - T / 2.0, YHI - 0.5, z_plate0 + T / 2.0, height=12.0)

    body = arm.union(cross).union(gusset).union(pin_j3)
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J3"], mode="horn"))
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J4"], mode="body"))
    return body


def build_l4(cfg):
    """06_L4_forearm: J4 horn -> J5 STS3215 carrier (length A3; whole forearm rolls with J4)."""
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
    # Inner corner gusset (J4 horn M3 counterbore outer edge is X <= 8.05 vs X4=20 -> 11.95 mm clear!)
    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X4 - 7.0, Z4H + T - 0.5), (X4 + 0.5, Z4H + T - 0.5), (X4 + 0.5, Z4H + T + 7.0)]
    )

    body = disc.union(arm).union(gusset)

    z_mid = (Z4H + T + Z5 - 38.0) / 2.0
    for dy in (-8.5, 8.5):
        body = body.cut(make_box(X4 - 1.0, X4 + T + 1.0, Y_ARM + dy - 1.8, Y_ARM + dy + 1.8, z_mid - 3.0, z_mid + 3.0))

    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J4"], mode="horn"))
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J5"], mode="body"))
    return body


def build_l5(cfg):
    """07_L5_wrist_offset: J5 horn -> J6 STS3215 roll motor at CRX non-spherical offset (-D5 along X)."""
    T, R = cfg["T"], cfg["R"]
    X5H, X6, Y_ARM, YLO, YHI = cfg["X5H"], cfg["X6"], cfg["Y_ARM"], cfg["YLO"], cfg["YHI"]
    Z5, Z6H, DFH, DBOT = cfg["Z5"], cfg["Z6H"], cfg["DFH"], cfg["DBOT"]

    z_back = Z6H - DFH
    z_plate0 = z_back - T
    x_far = X6 - DBOT - 4.0  # covers J6 far M2 screw at X6 - 32.8 + margin

    plate = (
        make_box(X5H - T, X5H, YLO, YHI, Z5, z_back)
        .union(make_cyl((X5H - T, Y_ARM, Z5), (X5H, Y_ARM, Z5), R))
    )
    cross = make_box(x_far, X5H, YLO, YHI, z_plate0, z_back)

    gsz = min(4.5, max(2.0, z_plate0 - (Z5 + 8.6)))
    gusset = make_triangle_prism_y(
        YLO, YHI,
        [(X5H - T - gsz, z_plate0 + 0.5), (X5H - T + 0.5, z_plate0 + 0.5), (X5H - T + 0.5, z_plate0 - gsz)]
    )

    body = plate.union(cross).union(gusset)
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J5"], mode="horn"))
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J6"], mode="body"))
    return body


def build_gripper_handle(cfg):
    """08_gripper_handle (common across all 4 CRX models): ergonomic pistol-grip bolting to J6 STS3215 horn.
    Carries ID 7 (STS3215-C046 1:147) below J6 horn screws so all 4 J6 M3 screws remain 100% accessible."""
    T = cfg["T"]
    X6, Y_ARM, Z6H = cfg["X6"], cfg["Y_ARM"], cfg["Z6H"]
    GRIP_M_Y, GRIP_M_Z = cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]
    GRIP_BODY_X_BACK = cfg["GRIP_BODY_X_BACK"]
    GRIP_HORN_X = cfg["GRIP_HORN_X"]

    wall_x0 = GRIP_BODY_X_BACK - T  # X6 - 17.0 (flat print-bed face)
    wall_x1 = GRIP_BODY_X_BACK      # X6 - 8.0

    # J6 horn flange (R16.5 mm, D-trimmed cleanly at X >= wall_x0 for flat bed printing)
    flange_cyl = make_cyl((X6, Y_ARM, Z6H), (X6, Y_ARM, Z6H + T), 16.5).intersect(
        make_box(wall_x0, X6 + 22.0, Y_ARM - 22.0, Y_ARM + 22.0, Z6H - 1.0, Z6H + T + 1.0)
    )
    flange_neck = make_box(wall_x0, X6 + 12.0, Y_ARM - 22.0, Y_ARM, Z6H, Z6H + T)
    flange = flange_cyl.union(flange_neck)

    # Motor carrier wall (Y in [GRIP_M_Y - 39.0, Y_ARM - 11.5] clears J6 M3 counterbore at Y >= Y_ARM - 8.05)
    motor_wall = make_box(wall_x0, wall_x1, GRIP_M_Y - 39.0, Y_ARM - 11.5, Z6H, GRIP_M_Z + 16.0)

    # Ergonomic palm grip extending down below motor body (Y_ARM - 63 .. Y_ARM - 98)
    palm_grip = (
        make_box(wall_x0, X6 + 10.0, GRIP_M_Y - 76.0, GRIP_M_Y - 36.0, Z6H + 2.0, Z6H + 25.0)
        .edges("|Y").fillet(5.0)
    )
    palm_grip = palm_grip.intersect(make_box(wall_x0, X6 + 22.0, GRIP_M_Y - 82.0, Y_ARM + 5.0, Z6H - 5.0, Z6H + 45.0))

    # Structural spine behind motor (Z = Z6H .. Z6H + 15.5, clear of GRIP motor at Z >= GRIP_M_Z - 12.4 = Z6H + 17.6)
    bridge = make_box(wall_x0, X6 + 10.0, GRIP_M_Y - 39.0, Y_ARM - 11.5, Z6H, Z6H + 15.0)

    # Upper-rear return-spring post rising vertically (+X = +Z in print orientation -> zero overhang!)
    # Positioned at Y = GRIP_M_Y + 6.0 (Y_ARM - 18.0 -> well below J6 M3 counterbores!) and Z = Z6H + 11.5
    pin_y = GRIP_M_Y + 6.0
    pin_z = Z6H + 11.5
    post_base = make_cyl((wall_x0, pin_y, pin_z), (GRIP_HORN_X + 1.0, pin_y, pin_z), 3.4)
    post_groove = make_cyl((GRIP_HORN_X + 1.0, pin_y, pin_z), (GRIP_HORN_X + 8.5, pin_y, pin_z), 2.4)
    post_cap = make_cyl((GRIP_HORN_X + 8.5, pin_y, pin_z), (GRIP_HORN_X + 10.5, pin_y, pin_z), 3.6)

    body = flange.union(motor_wall).union(palm_grip).union(bridge).union(post_base).union(post_groove).union(post_cap)
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["J6"], mode="horn"))
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["GRIP"], mode="body"))
    return body


def build_gripper_trigger(cfg):
    """09_gripper_trigger (common across all 4 CRX models): bolts directly to ID 7 STS3215 horn (4x M3x6)."""
    T = cfg["T"]
    GRIP_HORN_X = cfg["GRIP_HORN_X"]
    GRIP_M_Y, GRIP_M_Z = cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]

    hub = make_cyl((GRIP_HORN_X, GRIP_M_Y, GRIP_M_Z), (GRIP_HORN_X + T, GRIP_M_Y, GRIP_M_Z), 13.5)

    lever_pts_zy = [
        (GRIP_M_Z - 3.0, GRIP_M_Y - 10.5),
        (GRIP_M_Z + 10.0, GRIP_M_Y - 10.5),
        (GRIP_M_Z + 20.0, GRIP_M_Y - 32.0),
        (GRIP_M_Z + 16.0, GRIP_M_Y - 50.0),
        (GRIP_M_Z + 5.5, GRIP_M_Y - 50.0),
        (GRIP_M_Z + 9.5, GRIP_M_Y - 32.0),
        (GRIP_M_Z - 4.0, GRIP_M_Y - 11.5),
    ]
    lever = make_prism_x(GRIP_HORN_X, GRIP_HORN_X + T, lever_pts_zy)

    # Upper spring-tab + vertical pin (rises along +X = +Z in print -> zero overhang!)
    tab_pts_zy = [
        (GRIP_M_Z - 5.0, GRIP_M_Y + 8.5),
        (GRIP_M_Z + 6.0, GRIP_M_Y + 8.5),
        (GRIP_M_Z + 5.0, GRIP_M_Y + 19.5),
        (GRIP_M_Z - 3.0, GRIP_M_Y + 19.5),
    ]
    tab = make_prism_x(GRIP_HORN_X, GRIP_HORN_X + T, tab_pts_zy)
    tpin_y = GRIP_M_Y + 15.5
    tpin_z = GRIP_M_Z + 1.0
    tpin_groove = make_cyl((GRIP_HORN_X + T - 0.5, tpin_y, tpin_z), (GRIP_HORN_X + T + 5.5, tpin_y, tpin_z), 2.4)
    tpin_cap = make_cyl((GRIP_HORN_X + T + 5.5, tpin_y, tpin_z), (GRIP_HORN_X + T + 7.5, tpin_y, tpin_z), 3.6)

    body = hub.union(lever).union(tab).union(tpin_groove).union(tpin_cap)
    body = body.cut(make_sts3215_cutout(cfg, *cfg["motors"]["GRIP"], mode="horn"))
    return body


def build_wedge_30deg(cfg):
    """10_wedge_30deg (common across all 4 CRX models): detachable 30-degree tilt wedge mount for STS3215 base."""
    W, D = cfg["BASE_W"], cfg["BASE_D"]
    M5X, M5Z = cfg["BASE_M5_X"], cfg["BASE_M5_Z"]

    theta = math.radians(30.0)
    cos_t, sin_t = math.cos(theta), math.sin(theta)

    h_low = 12.0
    h_high = h_low + D * sin_t
    z_low = -(D / 2.0) * cos_t
    z_high = +(D / 2.0) * cos_t
    flange = 20.0
    flange_t = 9.0
    top_t = 9.0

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
    wedge = wedge.cut(
        make_prism_x(-68.0, 68.0, [
            (cav_z0, -1.0),
            (z_high - 4.0, -1.0),
            (z_high - 4.0, cav_y1_top),
            (cav_z0, max(2.0, cav_y0_top)),
        ])
    )

    rear_win = make_box(-42.0, 42.0, flange_t, h_high - 13.0, z_high - 14.0, z_high + flange + 1.0)
    wedge = wedge.cut(rear_win)

    rib_zy = [
        (z_low + 2.0, 0.0),
        (z_high - 2.0, 0.0),
        (z_high - 2.0, cav_y1_top + 1.0),
        (z_low + 2.0, cav_y0_top + 1.0),
    ]
    for rx0 in (-44.0, 38.0):
        wedge = wedge.union(make_prism_x(rx0, rx0 + 6.0, rib_zy))

    top_mid_y = (h_low + h_high) / 2.0
    top_center = np.array([0.0, top_mid_y, 0.0])
    s_dir = np.array([0.0, sin_t, cos_t])
    n_dir = np.array([0.0, cos_t, -sin_t])

    # Central J1 cable/screw/idler relief window (54 x 66 mm)
    pl_top = cq.Plane(origin=tuple(top_center.tolist()), xDir=(1, 0, 0), normal=tuple(n_dir.tolist()))
    j1_relief = cq.Workplane(pl_top).workplane(offset=-16.0).rect(54.0, 66.0).extrude(20.0)
    wedge = wedge.cut(j1_relief)

    for mx in (-M5X, M5X):
        side_x0 = -W / 2.0 - 1.0 if mx < 0 else 68.0
        side_x1 = -68.0 if mx < 0 else W / 2.0 + 1.0
        wedge = wedge.cut(make_box(side_x0, side_x1, flange_t + 2.0, 46.0, 16.0, z_high - 5.0))
        for ms in (-M5Z, M5Z):
            pt = top_center + np.array([mx, 0.0, 0.0]) + s_dir * ms
            wedge = wedge.cut(make_cyl(pt + n_dir * 4.0, pt - n_dir * 32.0, 5.5 / 2))
            wedge = wedge.cut(make_hex_prism(pt - n_dir * 9.0, pt - n_dir * 28.0, 8.6))

    z_ear_low = z_low - flange / 2.0
    z_ear_high = z_high + flange / 2.0
    for mx in (-M5X, M5X):
        for mz in (z_ear_low, z_ear_high):
            wedge = wedge.cut(make_cyl((mx, -1.0, mz), (mx, flange_t + 1.0, mz), 5.5 / 2))

    return wedge, top_center, n_dir, s_dir


# ---------------------------------------------------------------------------
# Print Orientation & Export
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
    "01_base": cq.Color(0.22, 0.24, 0.28, 1.0),
    "02_j1_support_ring": cq.Color(0.88, 0.45, 0.10, 1.0),
    "03_L1_shoulder_column": cq.Color(0.92, 0.93, 0.95, 1.0),
    "04_L2_upper_arm": cq.Color(0.92, 0.93, 0.95, 1.0),
    "05_L3_elbow_bracket": cq.Color(0.16, 0.64, 0.36, 1.0),
    "06_L4_forearm": cq.Color(0.92, 0.93, 0.95, 1.0),
    "07_L5_wrist_offset": cq.Color(0.16, 0.64, 0.36, 1.0),
    "08_gripper_handle": cq.Color(0.20, 0.46, 0.80, 1.0),
    "09_gripper_trigger": cq.Color(0.90, 0.28, 0.20, 1.0),
    "11_band_spool": cq.Color(0.88, 0.45, 0.10, 1.0),
}


def export_model(model: str, alpha: Optional[float], out_root: Path):
    cfg = build_params(alpha=alpha, model=model)
    used_alpha = cfg["alpha"]
    link_group = cfg["link_group"]
    reach = math.hypot(cfg["A2"] + cfg["A3"] + cfg["D6"], cfg["D5"])
    real_reach = math.hypot(cfg["crx"]["l_2"] + cfg["crx"]["l_4"] + cfg["crx"]["l_6"], cfg["crx"]["l_5"])
    alpha_tag = f"alpha{int(round(used_alpha * 100)):03d}"

    print(f"\n=== Building STS3215 {cfg['display_name']} [{model}] (ALPHA={used_alpha:.2f}, group={link_group}) ===")
    print(f"  Scaled links [mm]: D1={cfg['D1']:.2f}, A2={cfg['A2']:.2f}, A3={cfg['A3']:.2f}, D5={cfg['D5']:.2f}, D6={cfg['D6']:.2f}")
    print(f"  Leader reach: {reach:.2f} mm (real {model}: {real_reach:.2f} mm)")

    common_step = out_root / "step" / "models" / "common"
    common_stl = out_root / "stl_models" / "common"
    group_step = out_root / "step" / "models" / link_group
    group_stl = out_root / "stl_models" / link_group
    asm_dir = out_root / "step" / "assembly"
    for d in (common_step, common_stl, group_step, group_stl, asm_dir):
        d.mkdir(parents=True, exist_ok=True)

    asm_parts = {}
    summary = {
        "model": model,
        "servo": "FEETECH STS3215",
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
        "parts": {},
    }

    for name, fn, print_rot in PART_BUILDERS:
        shape_asm = fn(cfg)
        asm_parts[name] = shape_asm
        shape_print = orient_for_print(shape_asm, print_rot)

        is_common = name in COMMON_PART_NAMES
        sdir = common_step if is_common else group_step
        ldir = common_stl if is_common else group_stl
        cq.exporters.export(shape_print, str(sdir / f"{name}.step"))
        cq.exporters.export(shape_print, str(ldir / f"{name}.stl"), tolerance=0.05, angularTolerance=0.1)

        bb = shape_print.val().BoundingBox()
        vol_cm3 = shape_print.val().Volume() / 1000.0
        summary["parts"][name] = {
            "common": is_common,
            "print_bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
            "volume_cm3": round(vol_cm3, 2),
            "est_mass_pla_40pct_g": round(vol_cm3 * 1.24 * 0.65, 1),
        }
        tag = "[COMMON]" if is_common else f"[{link_group}]"
        print(f"  {name:24s} {tag:22s} | {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} mm | {vol_cm3:5.1f} cm3")

    # Export optional 2-piece split L2 whenever L2 exceeds 240 mm (for 220x220 mm printers)
    if (cfg["A2"] + 2.0 * cfg["R"]) > 240.0:  # link length only: the tail does not count here
        l2a, l2b = build_l2_split_pair(cfg)
        for sname, sshape, srot in [
            ("04a_L2_upper_arm_splitA", l2a, (0, -90, 0)),
            ("04b_L2_upper_arm_splitB", l2b, (0, 90, 0)),
        ]:
            sp = orient_for_print(sshape, srot)
            cq.exporters.export(sp, str(group_step / f"{sname}.step"))
            cq.exporters.export(sp, str(group_stl / f"{sname}.stl"), tolerance=0.05, angularTolerance=0.1)
            bb = sp.val().BoundingBox()
            vol = sp.val().Volume() / 1000.0
            summary["parts"][sname] = {
                "common": False,
                "optional_split_for_220mm_bed": True,
                "print_bbox_mm": [round(bb.xlen, 2), round(bb.ylen, 2), round(bb.zlen, 2)],
                "volume_cm3": round(vol, 2),
                "est_mass_pla_40pct_g": round(vol * 1.24 * 0.65, 1),
            }
            print(f"  {sname:24s} [{link_group:20s}] | {bb.xlen:6.1f} x {bb.ylen:6.1f} x {bb.zlen:5.1f} mm | {vol:5.1f} cm3 (220mm split)")

    # 10_wedge_30deg (common)
    wedge_asm, w_top_c, w_n, w_s = build_wedge_30deg(cfg)
    wedge_print = orient_for_print(wedge_asm, (90, 0, 0))
    cq.exporters.export(wedge_print, str(common_step / "10_wedge_30deg.step"))
    cq.exporters.export(wedge_print, str(common_stl / "10_wedge_30deg.stl"), tolerance=0.05, angularTolerance=0.1)
    bb_w = wedge_print.val().BoundingBox()
    vol_w = wedge_print.val().Volume() / 1000.0
    summary["parts"]["10_wedge_30deg"] = {
        "common": True,
        "print_bbox_mm": [round(bb_w.xlen, 2), round(bb_w.ylen, 2), round(bb_w.zlen, 2)],
        "volume_cm3": round(vol_w, 2),
        "est_mass_pla_40pct_g": round(vol_w * 1.24 * 0.65, 1),
    }

    # Assemblies
    asm_prefix = f"gello_sts3215_{model}"
    asm_only = cq.Assembly(name=f"{asm_prefix}_{alpha_tag}")
    for name, shp in asm_parts.items():
        asm_only.add(shp, name=name, color=PART_COLORS[name])
    asm_only.export(str(asm_dir / f"{asm_prefix}_assembly_{alpha_tag}.step"))

    asm_full = cq.Assembly(name=f"{asm_prefix}_with_motors_{alpha_tag}")
    for name, shp in asm_parts.items():
        asm_full.add(shp, name=name, color=PART_COLORS[name])
    for mname, mdef in cfg["motors"].items():
        mvis = make_sts3215_visual(cfg, *mdef)
        mcol = cq.Color(0.10, 0.12, 0.16, 1.0)
        asm_full.add(mvis, name=f"STS3215_{mname}", color=mcol)
    asm_full.export(str(asm_dir / f"{asm_prefix}_assembly_with_motors_{alpha_tag}.step"))

    offset_30 = tuple((w_top_c + cfg["BASE_T"] * w_n).tolist())
    loc_30 = cq.Location(cq.Vector(*offset_30)) * cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -30.0)
    asm_30 = cq.Assembly(name=f"{asm_prefix}_30deg_{alpha_tag}")
    asm_30.add(wedge_asm, name="10_wedge_30deg", color=cq.Color(0.35, 0.35, 0.40, 1.0))
    for name, shp in asm_parts.items():
        asm_30.add(shp, name=name, loc=loc_30, color=PART_COLORS[name])
    for mname, mdef in cfg["motors"].items():
        mvis = make_sts3215_visual(cfg, *mdef)
        asm_30.add(mvis, name=f"STS3215_{mname}", loc=loc_30, color=cq.Color(0.10, 0.12, 0.16, 1.0))
    asm_30.export(str(asm_dir / f"{asm_prefix}_assembly_30deg_{alpha_tag}.step"))

    return summary


def main():
    parser = argparse.ArgumentParser(description="Generate FANUC CRX series FEETECH STS3215 GELLO CAD")
    parser.add_argument(
        "--model",
        type=str,
        default="all",
        choices=list(CRX_HARDWARE_SPECS.keys()) + ["all"],
    )
    parser.add_argument("--alpha", type=float, default=None)
    parser.add_argument(
        "--out-dir",
        type=str,
        default=str(Path(__file__).resolve().parent.parent),
    )
    args = parser.parse_args()

    out_root = Path(args.out_dir)
    models = list(CRX_HARDWARE_SPECS.keys()) if args.model == "all" else [args.model]
    all_summaries = {m: export_model(m, alpha=args.alpha, out_root=out_root) for m in models}

    meta_path = out_root / "renders" / "build_summary.json"
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    with open(meta_path, "w") as f:
        json.dump({"servo": "FEETECH STS3215", "models": all_summaries}, f, indent=2)
    print(f"\nDone! Summary written to {meta_path}")


if __name__ == "__main__":
    main()
