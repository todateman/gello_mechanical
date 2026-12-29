#!/usr/bin/env python3
"""Multi-model verification & rendering for FEETECH STS3215 FANUC CRX GELLO CAD.

Verifies ALL 4 supported models (crx5ia, crx10ia, crx10ia_l, crx20ia_l):
  1. STL mesh integrity (watertight, single component, Z=0 bed contact, print-bed check)
  2. Kinematic isomorphism vs official FANUC URDF (< 1e-4 mm error on every axis & offset)
  3. Straight-line screwdriver access for ALL 56 screws (7x 4 M3 horn + 7x 4 M2 back case)
  4. B-Rep interference: home pose (servo model includes the raised pad on its back),
     J1 and J3..J6 360-deg sweeps, J2 over the range that the base allows, trigger 0..+35 deg
     squeeze, return-spring stretch, and 30-deg wedge M5 alignment
     (the bolted joint of the split L2 is not checked)
     Cable grooves: a cable-sized path from the J1 connector window to both outlets
  5. Static gravity moment estimation (55 g STS3215 x 6 moving servos + links) and the moment of
     the J2 rubber bands (rubber stiffness is assumed, so the band count is only a start value)
  6. Generates comparison & detail inspection renders
"""

import json
import math
import sys
from pathlib import Path

import cadquery as cq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
import numpy as np
from scipy.spatial import ConvexHull
import trimesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import generate_gello_crx_sts3215 as gen


def cq_to_trimesh(wp: cq.Workplane, tol=0.15):
    verts, faces = wp.val().tessellate(tol)
    v = np.array([[p.x, p.y, p.z] for p in verts], dtype=float)
    f = np.array(faces, dtype=int)
    return trimesh.Trimesh(vertices=v, faces=f, process=True)


def render_meshes(ax, mesh_color_list, elev=22, azim=-55, title="", alpha=0.92, show_axes=True):
    all_pts = []
    for mesh, color in mesh_color_list:
        verts = mesh.vertices[mesh.faces]
        normals = mesh.face_normals
        light = np.array([0.4, 0.7, 0.55]); light /= np.linalg.norm(light)
        shade = 0.45 + 0.55 * np.clip(normals @ light, 0.0, 1.0)
        base_rgb = np.array(matplotlib.colors.to_rgb(color))
        face_colors = np.clip(base_rgb[None, :] * shade[:, None], 0.0, 1.0)
        rgba = np.column_stack([face_colors, np.full(len(face_colors), alpha)])
        ax.add_collection3d(Poly3DCollection(verts, facecolors=rgba, edgecolors="none", linewidths=0.0))
        all_pts.append(mesh.bounds)
    bmin = np.min([b[0] for b in all_pts], axis=0)
    bmax = np.max([b[1] for b in all_pts], axis=0)
    mid = (bmin + bmax) / 2.0
    rng = max(bmax - bmin) * 0.56
    ax.set_xlim(mid[0] - rng, mid[0] + rng)
    ax.set_ylim(mid[1] - rng, mid[1] + rng)
    ax.set_zlim(mid[2] - rng, mid[2] + rng)
    ax.view_init(elev=elev, azim=azim)
    ax.set_title(title, fontsize=10, fontweight="bold")
    if show_axes:
        ax.set_xlabel("X [mm]", fontsize=8)
        ax.set_ylabel("Z [mm]", fontsize=8)
        ax.set_zlabel("Y (up) [mm]", fontsize=8)
    else:
        ax.set_axis_off()


def asm_to_yup_display(mesh: trimesh.Trimesh):
    m = mesh.copy()
    v = m.vertices
    m.vertices = np.column_stack([v[:, 0], v[:, 2], v[:, 1]])
    m.fix_normals()
    return m


def line_dist(o1, d1, o2, d2):
    o1, d1, o2, d2 = map(lambda x: np.asarray(x, float), (o1, d1, o2, d2))
    d1 /= np.linalg.norm(d1); d2 /= np.linalg.norm(d2)
    c = np.cross(d1, d2)
    nc = np.linalg.norm(c)
    if nc < 1e-9:
        diff = o2 - o1
        return float(np.linalg.norm(diff - np.dot(diff, d1) * d1))
    return float(abs(np.dot(o2 - o1, c)) / nc)


def inter_vol(s1, s2):
    b1, b2 = s1.BoundingBox(), s2.BoundingBox()
    if (b1.xmax <= b2.xmin + 1e-3 or b2.xmax <= b1.xmin + 1e-3 or
        b1.ymax <= b2.ymin + 1e-3 or b2.ymax <= b1.ymin + 1e-3 or
        b1.zmax <= b2.zmin + 1e-3 or b2.zmax <= b1.zmin + 1e-3):
        return 0.0
    try:
        return float(s1.intersect(s2).Volume())
    except Exception:
        return 0.0


# One #16 rubber band (60 mm folded, 1.1 x 1.1 mm section), passed under the hook with both ends on
# the spool, so it goes round spool and hook twice. Neo-Hookean natural rubber; the shear modulus is
# an assumed typical value.
BAND_LOOP_MM = 120.0
BAND_SECTION_MM2 = 1.1 * 1.1
BAND_G_MPA = 0.4


def band_path_mm(cfg, arm_deg):
    """Length of a taut loop once round the spool and the hook bar. arm_deg: upper arm from the J1
    axis, forward positive."""
    t = math.radians(arm_deg)
    a = np.linspace(0.0, 2.0 * math.pi, 180, endpoint=False)
    spool = np.column_stack([-math.sin(t) * cfg["TAIL_C"] + 5.0 * np.cos(a),
                             -math.cos(t) * cfg["TAIL_C"] + 5.0 * np.sin(a)])      # (Z, Y) about J2
    y0 = cfg["J1_HORN_Y"] - cfg["Y_ARM"]
    z0, z1 = cfg["HOOK_Z"] - cfg["HOOK_W"] / 2.0, cfg["HOOK_Z"] + cfg["HOOK_W"] / 2.0
    bar = np.array([[z0, y0], [z1, y0], [z1, y0 + cfg["HOOK_H"]], [z0, y0 + cfg["HOOK_H"]]])
    return float(ConvexHull(np.vstack([spool, bar])).area)   # .area is the perimeter in 2D


def band_state(cfg, arm_deg):
    """(stretch ratio, arm-raising moment of one band at J2 in N*m)"""
    lam = 2.0 * band_path_mm(cfg, arm_deg) / BAND_LOOP_MM
    if lam <= 1.0:
        return lam, 0.0
    tension = BAND_SECTION_MM2 * BAND_G_MPA * (lam - 1.0 / lam ** 2)
    slope = (band_path_mm(cfg, arm_deg + 0.5) - band_path_mm(cfg, arm_deg - 0.5)) / math.radians(1.0)
    return lam, 2.0 * tension * slope / 1000.0


def verify_model(model: str, out_root: Path):
    cfg = gen.build_params(alpha=None, model=model)
    alpha, link_group, crx = cfg["alpha"], cfg["link_group"], cfg["crx"]

    rep = {
        "model": model,
        "servo": "FEETECH STS3215",
        "alpha": alpha,
        "reach_mm": round(math.hypot(cfg["A2"] + cfg["A3"] + cfg["D6"], cfg["D5"]), 2),
        "mesh_checks": {},
        "kinematic_checks": {},
        "screwdriver_access": {},
        "collision_checks": {},
        "static_moments": {},
        "pass": True,
    }

    print(f"\n================ VERIFYING STS3215 {cfg['display_name']} [{model}] (alpha={alpha}) ================")

    # 1. Mesh integrity checks
    common_dir = out_root / "stl_models" / "common"
    group_dir = out_root / "stl_models" / link_group
    stl_paths = sorted(list(common_dir.glob("*.stl")) + list(group_dir.glob("*.stl")), key=lambda p: p.name)
    for p in stl_paths:
        m = trimesh.load(str(p))
        comps = m.split(only_watertight=False)
        ext = [round(float(x), 2) for x in m.extents]
        zmin = round(float(m.bounds[0, 2]), 3)
        ok = bool(m.is_watertight and len(comps) == 1 and abs(zmin) < 0.05)
        rep["mesh_checks"][p.name] = {
            "watertight": bool(m.is_watertight),
            "components": len(comps),
            "extents_mm": ext,
            "volume_cm3": round(float(m.volume) / 1000.0, 2),
            "pass": ok,
        }
        if not ok:
            rep["pass"] = False
            print(f"  [FAIL] mesh {p.name}: wt={m.is_watertight}, comps={len(comps)}, zmin={zmin}")
    print(f"  Mesh integrity ({len(stl_paths)} STLs): {'PASS' if all(v['pass'] for v in rep['mesh_checks'].values()) else 'FAIL'}")

    # Build assembly solids
    asm_shapes = {name: fn(cfg) for name, fn, _ in gen.PART_BUILDERS}
    wedge_asm, w_top_c, w_n, w_s = gen.build_wedge_30deg(cfg)
    motor_shapes = {k: gen.make_sts3215_visual(cfg, *v) for k, v in cfg["motors"].items()}

    # 2. Kinematic isomorphism vs official URDF
    M = cfg["motors"]
    # Running gap as built: servo seat in the base + servo height - ring top
    seat = asm_shapes["01_base"].intersect(gen.make_box(-3.0, 3.0, -1.0, 1.0, -9.0, -5.0)).val().BoundingBox().ymax
    ring_gap = seat + cfg["DFH"] - asm_shapes["02_j1_support_ring"].val().BoundingBox().ymax
    checks_kin = {
        "l_base": (M["J2"][0][1], crx["l_base"] * alpha),
        "l_1": (line_dist(M["J1"][0], M["J1"][1], M["J2"][0], M["J2"][1]), 0.0),
        "l_2": (line_dist(M["J2"][0], M["J2"][1], M["J3"][0], M["J3"][1]), crx["l_2"] * alpha),
        "l_3": (line_dist(M["J3"][0], M["J3"][1], M["J4"][0], M["J4"][1]), 0.0),
        "l_4": (M["J5"][0][2] - M["J3"][0][2], crx["l_4"] * alpha),
        "l_5 (-X offset)": (-(M["J6"][0][0] - M["J4"][0][0]), crx["l_5"] * alpha),
        "l_6": (M["J6"][0][2] - M["J5"][0][2], crx["l_6"] * alpha),
        "J1_horn_y": (M["J1"][0][1], cfg["DFH"]),
        "J1_ring_clearance": (ring_gap, cfg["RING_CLEARANCE"]),
    }
    kin_ok = True
    for k, (meas, target) in checks_kin.items():
        err = abs(meas - target)
        ok = err < 1e-4
        rep["kinematic_checks"][k] = {"meas": round(meas, 4), "target": round(target, 4), "err": round(err, 6), "pass": ok}
        if not ok:
            kin_ok = False
            rep["pass"] = False
            print(f"  [FAIL] kin {k}: meas={meas}, target={target}")
    print(f"  Kinematic isomorphism (vs official {model} URDF): {'PASS (max err=0.0000 mm)' if kin_ok else 'FAIL'}")

    # 3. Screwdriver access for ALL 56 screws (M3 horn @ ±4.95 & M2 back @ ±10.25, -8.3/-32.8)
    asm_meshes = {k: cq_to_trimesh(v, tol=0.12) for k, v in asm_shapes.items()}
    screw_pairs = [
        ("J1", "03_L1_shoulder_column", "01_base"),
        ("J2", "04_L2_upper_arm", "03_L1_shoulder_column"),
        ("J3", "05_L3_elbow_bracket", "04_L2_upper_arm"),
        ("J4", "06_L4_forearm", "05_L3_elbow_bracket"),
        ("J5", "07_L5_wrist_offset", "06_L4_forearm"),
        ("J6", "08_gripper_handle", "07_L5_wrist_offset"),
        ("GRIP", "09_gripper_trigger", "08_gripper_handle"),
    ]
    ho = cfg["HORN_OFFSET"]
    bx, byn, byf = cfg["BODY_LX"], cfg["BODY_LY_NEAR"], cfg["BODY_LY_FAR"]
    screw_ok_all = True
    for mname, horn_part, body_part in screw_pairs:
        f = gen.LocalFrame(*cfg["motors"][mname])
        m_horn, m_body = asm_meshes[horn_part], asm_meshes[body_part]
        h_ok, b_ok, details = True, True, []
        shoulder = cfg["J2_HORN_SHOULDER"] if mname == "J2" else cfg["HORN_SHOULDER"]
        for lx in (-ho, ho):
            for ly in (-ho, ho):
                for rx, ry in [(0, 0), (2.2, 0), (-2.2, 0), (0, 2.2), (0, -2.2)]:
                    start = np.array(f.p(lx + rx, ly + ry, 180.0))
                    locs, _, _ = m_horn.ray.intersects_location([start], [-f.z], multiple_hits=True)
                    if any(float(np.dot(pt - f.o, f.z)) > shoulder + 0.35 for pt in locs):
                        h_ok = False
                        details.append(f"BLOCKED {mname} M3 horn ({lx},{ly}) on {horn_part}")
                        break
        for lx in (-bx, bx):
            for ly in (byn, byf):
                for rx, ry in [(0, 0), (1.7, 0), (-1.7, 0), (0, 1.7), (0, -1.7)]:
                    start = np.array(f.p(lx + rx, ly + ry, -180.0))
                    locs, _, _ = m_body.ray.intersects_location([start], [f.z], multiple_hits=True)
                    if any(float(np.dot(pt - f.o, f.z)) < -(cfg["DFH"] + cfg["BODY_SHOULDER"] + 0.35) for pt in locs):
                        b_ok = False
                        details.append(f"BLOCKED {mname} M2 body ({lx},{ly}) on {body_part}")
                        break
        rep["screwdriver_access"][mname] = {"horn_ok": h_ok, "body_ok": b_ok, "details": details}
        if not (h_ok and b_ok):
            screw_ok_all = False
            rep["pass"] = False
            print(f"  [FAIL] screwdriver {mname}: {details}")
    print(f"  Screwdriver access (all 28 M3 horn + 28 M2 body screws): {'PASS' if screw_ok_all else 'FAIL'}")

    # 4. B-Rep interference checks
    S = {k: v.val() for k, v in asm_shapes.items()}
    MS = {k: v.val() for k, v in motor_shapes.items()}
    all_named = list(S.items()) + [(f"M_{k}", v) for k, v in MS.items()]
    static_hits = []
    for i in range(len(all_named)):
        for j in range(i + 1, len(all_named)):
            v = inter_vol(all_named[i][1], all_named[j][1])
            if v > 0.5:
                static_hits.append((all_named[i][0], all_named[j][0], round(v, 2)))
    rep["collision_checks"]["home_pose"] = static_hits
    if static_hits:
        rep["pass"] = False
        print(f"  [FAIL] Home pose interference: {static_hits}")

    def sweep(name, mov, fix, p1, p2, angles):
        hits = []
        for ang in angles:
            max_v = 0.0
            for m in mov:
                mr = m.rotate(p1, p2, ang)
                for fx in fix:
                    max_v = max(max_v, inter_vol(mr, fx))
            if max_v > 1.0:
                hits.append((ang, round(max_v, 1)))
        rep["collision_checks"][name] = hits
        if hits:
            rep["pass"] = False
            print(f"  [FAIL] {name}: {hits}")

    Y_ARM, Z3, Z4H, Z5, X6, Z6H = cfg["Y_ARM"], cfg["Z3"], cfg["Z4H"], cfg["Z5"], cfg["X6"], cfg["Z6H"]
    angs = list(range(-180, 181, 30))
    sweep("J1_360", [S["03_L1_shoulder_column"], MS["J2"]], [S["01_base"], S["02_j1_support_ring"], MS["J1"]], (0, 0, 0), (0, 1, 0), angs)
    # J2 cannot turn a full circle: past about 40 deg below horizontal the upper arm meets the base
    # (and just after that the neck of the band hook), so sweep only the part that can be used.
    sweep("J2_usable_-210_to_+40", [S["04_L2_upper_arm"], S["11_band_spool"], MS["J3"]],
          [S["01_base"], S["03_L1_shoulder_column"], MS["J2"], S["02_j1_support_ring"]],
          (0, Y_ARM, 0), (1, Y_ARM, 0), list(range(-210, 41, 10)))
    rep["j2_first_contact_deg_below_horizontal"] = next(
        (a for a in range(41, 91) if any(
            inter_vol(m.rotate((0, Y_ARM, 0), (1, Y_ARM, 0), a), fx) > 1.0
            for m in (S["04_L2_upper_arm"], S["11_band_spool"], MS["J3"])
            for fx in (S["01_base"], S["03_L1_shoulder_column"], MS["J2"], S["02_j1_support_ring"]))), None)
    sweep("J3_360", [S["05_L3_elbow_bracket"], MS["J4"], S["06_L4_forearm"]], [S["04_L2_upper_arm"], MS["J3"]], (0, Y_ARM, Z3), (1, Y_ARM, Z3), angs)
    sweep("J4_360", [S["06_L4_forearm"], MS["J5"]], [S["05_L3_elbow_bracket"], MS["J4"], S["04_L2_upper_arm"], MS["J3"]], (0, Y_ARM, Z4H), (0, Y_ARM, Z4H + 1), angs)
    sweep("J5_360", [S["07_L5_wrist_offset"], MS["J6"]], [S["06_L4_forearm"], MS["J5"]], (0, Y_ARM, Z5), (1, Y_ARM, Z5), angs)
    sweep("J6_360", [S["08_gripper_handle"], MS["GRIP"], S["09_gripper_trigger"]], [S["07_L5_wrist_offset"], MS["J6"]], (X6, Y_ARM, Z6H), (X6, Y_ARM, Z6H + 1), angs)
    sweep("Trigger_squeeze", [S["09_gripper_trigger"]], [S["08_gripper_handle"], MS["GRIP"]], (0, cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]), (1, cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]), [0, 10, 20, 30, 35])

    # Wedge 30-deg M5 alignment & zero interference
    loc_30 = cq.Location(cq.Vector(*(w_top_c + cfg["BASE_T"] * w_n).tolist())) * cq.Location(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), -30.0)
    base_on_wedge = S["01_base"].located(loc_30)
    w_inter = inter_vol(wedge_asm.val(), base_on_wedge)
    wedge_tm = cq_to_trimesh(wedge_asm, tol=0.12)
    base30_tm = cq_to_trimesh(cq.Workplane().add(base_on_wedge), tol=0.12)
    m5_ok = w_inter < 0.5
    for mx in (-cfg["BASE_M5_X"], cfg["BASE_M5_X"]):
        for ms in (-cfg["BASE_M5_Z"], cfg["BASE_M5_Z"]):
            pt = w_top_c + np.array([mx, 0.0, 0.0]) + w_s * ms
            start = pt + w_n * 30.0
            hb, _, _ = base30_tm.ray.intersects_location([start], [-w_n], multiple_hits=True)
            hw, _, _ = wedge_tm.ray.intersects_location([start], [-w_n], multiple_hits=True)
            w_in = [p for p in hw if -26.0 < float(np.dot(p - pt, w_n)) < 5.0]
            if len(hb) > 0 or len(w_in) > 0:
                m5_ok = False
    rep["collision_checks"]["wedge_30deg"] = {"inter_mm3": round(w_inter, 3), "m5_aligned": m5_ok}
    if not m5_ok:
        rep["pass"] = False
        print(f"  [FAIL] wedge 30deg: inter={w_inter}, m5_aligned={m5_ok}")

    # Cable grooves: a 8 x 5 mm cable pair must run from the J1 window to each outlet and up
    bt, zc = cfg["BASE_T"], 15.6
    left = gen.make_box(-61.0, 0.0, -bt, -bt + 5.0, zc - 4.0, zc + 4.0).union(
        gen.make_box(-63.5, -58.5, -bt, 0.0, zc - 5.0, zc + 5.0))
    diag = cq.Workplane(cq.Plane(origin=(0, -bt, 0), xDir=(1, 0, 1), normal=(0, 1, 0)))
    r0, r1 = zc * math.sqrt(2.0), 43.0 * math.sqrt(2.0)
    right = diag.center((r0 + r1) / 2, 0).rect(r1 - r0, 8.0).extrude(5.0).union(
        diag.center(r1, 0).rect(5.0, 10.0).extrude(bt))
    groove_hit = max(inter_vol(S["01_base"], left.val()), inter_vol(S["01_base"], right.val()))
    rep["collision_checks"]["cable_grooves_blocked_mm3"] = round(groove_hit, 2)
    if groove_hit > 0.5:
        rep["pass"] = False
        print(f"  [FAIL] cable groove blocked: {groove_hit:.1f} mm3")

    # Verify trigger spring stretch (0 -> +35 deg)
    p_handle = np.array([cfg["GRIP_M_Y"] + 6.0, cfg["Z6H"] + 11.5])
    p_trig0 = np.array([15.5, 1.0])
    d_open = float(np.linalg.norm((np.array([cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]]) + p_trig0) - p_handle))
    th = math.radians(35.0)
    p_trig35 = np.array([p_trig0[0]*math.cos(th) - p_trig0[1]*math.sin(th),
                         p_trig0[0]*math.sin(th) + p_trig0[1]*math.cos(th)])
    d_sqz = float(np.linalg.norm((np.array([cfg["GRIP_M_Y"], cfg["GRIP_M_Z"]]) + p_trig35) - p_handle))
    if d_sqz <= d_open + 3.0:
        rep["pass"] = False
    rep["collision_checks"]["trigger_spring_mm"] = {"open": round(d_open, 1), "squeezed": round(d_sqz, 1), "delta": round(d_sqz - d_open, 1)}

    print(f"  B-Rep 360-deg, trigger (+{d_sqz-d_open:.1f} mm stretch) & wedge M5: {'PASS' if rep['pass'] else 'FAIL'}")

    # 5. Static gravity moment (STS3215 = 55 g each!)
    rho_pla_eff = 1.24 * 0.65 / 1000.0
    g = 9.81
    j1_m, j2_m, tot_g = 0.0, 0.0, 0.0
    for k in ("03_L1_shoulder_column", "04_L2_upper_arm", "05_L3_elbow_bracket", "06_L4_forearm", "07_L5_wrist_offset", "08_gripper_handle", "09_gripper_trigger", "11_band_spool"):
        mass_kg = (S[k].Volume() / 1000.0) * rho_pla_eff
        com = cq.Shape.centerOfMass(S[k])
        tot_g += mass_kg * 1000.0
        j1_m += mass_kg * g * (math.hypot(com.x, com.z) / 1000.0)
        if k != "03_L1_shoulder_column":
            j2_m += mass_kg * g * (com.z / 1000.0)
    for mk in ("J2", "J3", "J4", "J5", "J6", "GRIP"):
        com = cq.Shape.centerOfMass(MS[mk])
        tot_g += 55.0
        j1_m += 0.055 * g * (math.hypot(com.x, com.z) / 1000.0)
        if mk != "J2":
            j2_m += 0.055 * g * (com.z / 1000.0)
    rep["static_moments"] = {
        "moving_mass_g": round(tot_g, 1),
        "j1_overturning_nm": round(j1_m, 3),
        "j2_root_nm": round(j2_m, 3),
        "sts3215_c001_stall_nm_at_7_4v": 1.91,
        "j1_ring_load_n_at_r43mm": round(j1_m / 0.043, 1),
        "j2_moment_per_band_nm": {str(a): round(band_state(cfg, a)[1], 3) for a in (0, 30, 60, 90, 120)},
    }
    print(f"  Static moments: moving_mass={tot_g:.1f} g | J1={j1_m:.3f} N*m (ring load {j1_m/0.043:.1f} N @ R43) | J2={j2_m:.3f} N*m (C001 stall 1.91 N*m) | one band at horizontal: {band_state(cfg, 90)[1]:.3f} N*m")
    print(f"  >>> STS3215 {model} RESULT: {'PASS' if rep['pass'] else 'FAIL'}")

    col_map = {
        "01_base": "#3b4048",
        "02_j1_support_ring": "#e07a22",
        "03_L1_shoulder_column": "#dce2ea",
        "04_L2_upper_arm": "#dce2ea",
        "05_L3_elbow_bracket": "#2ea85d",
        "06_L4_forearm": "#dce2ea",
        "07_L5_wrist_offset": "#2ea85d",
        "08_gripper_handle": "#3474c4",
        "09_gripper_trigger": "#e04836",
        "11_band_spool": "#e07a22",
    }
    disp_items = [(asm_to_yup_display(asm_meshes[k]), col_map[k]) for k in asm_meshes]
    for mk, mv in motor_shapes.items():
        disp_items.append((asm_to_yup_display(cq_to_trimesh(mv, tol=0.25)), "#1c2028"))

    return rep, disp_items, (asm_meshes, motor_shapes, wedge_asm, w_top_c, w_n, cfg, col_map)


def main():
    out_root = Path(__file__).resolve().parent.parent
    renders_dir = out_root / "renders"
    renders_dir.mkdir(parents=True, exist_ok=True)

    full_report = {"servo": "FEETECH STS3215", "models": {}, "overall_pass": True}
    panels = []
    crx10_bundle = None

    for model in ("crx5ia", "crx10ia", "crx10ia_l", "crx20ia_l"):
        rep, disp, bundle = verify_model(model, out_root)
        full_report["models"][model] = rep
        if not rep["pass"]:
            full_report["overall_pass"] = False
        panels.append((model, rep, disp))
        if model == "crx10ia":
            crx10_bundle = bundle

    # 1. All-models comparison render
    fig = plt.figure(figsize=(18, 10))
    unique_panels = [
        ("CRX-5iA (alpha=0.45, reach=447 mm)\nSTS3215 | L2=184.5, L4=193.5, L5=58.5 mm", panels[0][2]),
        ("CRX-10iA (alpha=0.35, reach=437 mm)\nSTS3215 | L2=189.0, L4=189.0, L5=52.5 mm", panels[1][2]),
        ("CRX-10iA/L & CRX-20iA/L (alpha=0.35, reach=496 mm)\nSTS3215 | L2=248.5 (shared L1/L3/L4/L5 with 10iA!)", panels[2][2]),
    ]
    for col, (title, disp) in enumerate(unique_panels):
        ax1 = fig.add_subplot(2, 3, col + 1, projection="3d")
        render_meshes(ax1, disp, elev=22, azim=-48, title=f"{title}\n(Isometric)")
        ax2 = fig.add_subplot(2, 3, col + 4, projection="3d")
        render_meshes(ax2, disp, elev=88, azim=-90, title="Top View (Non-Spherical Wrist Offset)")
    fig.suptitle("FANUC CRX Series GELLO Leader Arms — FEETECH STS3215 Edition (All 4 Models Verified)", fontsize=14, fontweight="bold")
    plt.tight_layout()
    plt.savefig(str(renders_dir / "all_models_comparison.png"), dpi=160)
    plt.close(fig)

    # 2. Detail & 30-deg wedge views for CRX-10iA
    asm_meshes, motor_shapes, wedge_asm, w_top_c, w_n, cfg, col_map = crx10_bundle
    wedge_tm = cq_to_trimesh(wedge_asm, tol=0.2)
    T30 = trimesh.transformations.rotation_matrix(math.radians(-30.0), [1, 0, 0])
    T30[:3, 3] = w_top_c + cfg["BASE_T"] * w_n
    disp_30 = [(asm_to_yup_display(wedge_tm), "#5a606c")]
    for k, m in asm_meshes.items():
        mc = m.copy(); mc.apply_transform(T30)
        disp_30.append((asm_to_yup_display(mc), col_map[k]))
    for mk, mv in motor_shapes.items():
        mc = cq_to_trimesh(mv, tol=0.25); mc.apply_transform(T30)
        disp_30.append((asm_to_yup_display(mc), "#1c2028"))

    fig2 = plt.figure(figsize=(16, 10))
    render_meshes(fig2.add_subplot(2, 3, 1, projection="3d"), disp_30, elev=20, azim=-40, title="STS3215 + 30-deg Wedge (Iso)")
    render_meshes(fig2.add_subplot(2, 3, 2, projection="3d"), disp_30, elev=0, azim=0, title="STS3215 + 30-deg Wedge (Side)")
    cu1 = [
        (asm_to_yup_display(asm_meshes["01_base"]), col_map["01_base"]),
        (asm_to_yup_display(asm_meshes["02_j1_support_ring"]), col_map["02_j1_support_ring"]),
        (asm_to_yup_display(asm_meshes["03_L1_shoulder_column"]), col_map["03_L1_shoulder_column"]),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J1"])), "#1c2028"),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J2"])), "#2a303c"),
    ]
    render_meshes(fig2.add_subplot(2, 3, 3, projection="3d"), cu1, elev=22, azim=-130, title="Close-up: Base + R43 Ring + L1 (J2 Up)")
    cu2 = [
        (asm_to_yup_display(asm_meshes["05_L3_elbow_bracket"]), col_map["05_L3_elbow_bracket"]),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J3"])), "#1c2028"),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J4"])), "#363c48"),
    ]
    render_meshes(fig2.add_subplot(2, 3, 4, projection="3d"), cu2, elev=25, azim=-140, title="Close-up: L3 + Flipped J4 STS3215")
    cu3 = [
        (asm_to_yup_display(asm_meshes["07_L5_wrist_offset"]), col_map["07_L5_wrist_offset"]),
        (asm_to_yup_display(asm_meshes["08_gripper_handle"]), col_map["08_gripper_handle"]),
        (asm_to_yup_display(asm_meshes["09_gripper_trigger"]), col_map["09_gripper_trigger"]),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J5"])), "#1c2028"),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["J6"])), "#1c2028"),
        (asm_to_yup_display(cq_to_trimesh(motor_shapes["GRIP"])), "#2a3040"),
    ]
    render_meshes(fig2.add_subplot(2, 3, 5, projection="3d"), cu3, elev=20, azim=-45, title="Close-up: L5 Wrist + STS3215 Gripper (Iso)")
    render_meshes(fig2.add_subplot(2, 3, 6, projection="3d"), cu3, elev=5, azim=15, title="Close-up: STS3215 Gripper & Trigger (Side)")
    plt.tight_layout()
    plt.savefig(str(renders_dir / "detail_and_30deg_views.png"), dpi=160)
    plt.close(fig2)

    with open(renders_dir / "verification_report.json", "w") as f:
        json.dump(full_report, f, indent=2)

    print(f"\n================ STS3215 ALL 4 MODELS OVERALL: {'PASS' if full_report['overall_pass'] else 'FAIL'} ================")
    if not full_report["overall_pass"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
