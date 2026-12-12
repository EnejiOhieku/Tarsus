"""
Tarsus Hexapod Master Assembly Builder in SolidCraft (v8)
=========================================================
v7 plus a real coxa axis stack and servo horns:

- Every servo is placed by its SPLINE axis.  mg90s_servo_frame's spline is
  at frame (-3.72, 0), not the origin, so v7 left every servo 3.7 mm off
  its joint axis.
- Coxa: the servo stands on the chassis floor plate (Z 33.1) with its case
  centred in the bay, long side tangential; the spline sits 5.38 mm along
  the bay tangent.  The stretched yoke (hip_link_v2, 39.5 mm gap) wraps
  servo + floor: top arm on the horn, bottom arm under the floor.
- 18 horns (mg90s_horn.sc; mg90s_horn_short.sc on the coxa): rigid to the driven link, origin on the horn's
  top face.  Left legs mirror the right (spline offset flips with the side).
- Femur: femur_link holds BOTH the femur and the knee servo, hanging shaft
  down (femur -Y) between its side plates, case bottom against the top cap.
  The cap block is centred on the OUTBOARD spline (X -/+21.38 = 16 + 5.38):
  it is the idler boss.  Joint-to-joint length is 42.76 mm.  The femur pivots
  on its own proximal servo (horn on the hip pitch clevis +X tab, cap under
  the -X tab); the tibia fork pivots on the distal one.  hip_link_v3 and
  tibia_link_v2 open their 30 mm forks by 10 mm on the -X side to fit the
  MG90S stack (horn top to cap top + clearance = 39.8 mm).  The tabs sit
  1.8 mm below the bottom plate (MG90S vs the SG90 the part was drawn for).
- Stance: THETA_F sets the femur pitch (negative = raised); THETA_T is
  solved so the foot ball sits on Z = 0.
"""

import os
import math
import subprocess
import numpy as np

from build_tarsus_assembly_v7 import (
    CLI_BIN, SC_DIR, EXPORTS_DIR, COVER_SC, SERVO_SC, LEGS, R_UPRIGHT, R_COVER_FLIP,
    TIBIA_KNEE_LOC, Client, mlist)

CHASSIS_SC = os.path.join(SC_DIR, "chassis_body_v2.sc")   # MG90S tab pads, cable slots
FEMUR_SC = os.path.join(SC_DIR, "femur_link_v2.sc")       # MG90S tab pads
HIP_SC = os.path.join(SC_DIR, "hip_link_v4.sc")           # yoke +4.5, clevis +10
TIBIA_SC = os.path.join(SC_DIR, "tibia_link_v3.sc")       # fork +10, FSR402 foot, wiring
FOOT_CAP_SC = os.path.join(SC_DIR, "fsr_foot_cap.sc")
HORN_SC = os.path.join(SC_DIR, "mg90s_horn.sc")
# 7.5 mm arm: the yoke web starts ~10 mm from the yaw axis, so the 16 mm
# horn hits it (37.9 mm3); the short arm sits under the top-arm boss.
HORN_SHORT_SC = os.path.join(SC_DIR, "mg90s_horn_short.sc")
MASTER_SC = os.environ.get("TARSUS_MASTER_OUT", os.path.join(SC_DIR, "tarsus_hex60_v2.sc"))
RENDER_PREFIX = os.environ.get("TARSUS_RENDER_PREFIX", "v2")

T_CH = np.array([0.0, 0.0, 33.1])
FLOOR_TOP_Z = 33.1          # chassis floor plate: world Z 28.1 .. 33.1
FLOOR_BOTTOM_Z = 28.1

# mg90s_servo_frame, measured by slicing exports/step/mg90s_servo_frame.step
SPLINE_OFF = np.array([-3.72, 0.0, 0.0])   # spline axis in the servo frame
CASE_CENTRE_X = -9.10                       # case centre along frame X
SERVO_BOTTOM_Z = -31.961
HORN_TOP_Z = 1.72                           # spline tip 0.72 + 1.0 hub over it
TAB_UNDER_Z = -13.50                        # tab underside (case-bottom side), sliced

# Coxa bays: each is a tab frame with two posts 28 mm apart (tab tops at
# world Z 50.1, +1.48 mm MG90S pads).  rm/lm frames run radially, the
# diagonal ones fore-aft.  Part coords (x, z): case centre and the unit axis
# from the case centre toward the outboard post, where the spline sits.
COXA_BAYS = {
    "rm": ((44.0, 0.0), (1.0, 0.0)),    "lm": ((-44.0, 0.0), (-1.0, 0.0)),
    "rf": ((25.0, 37.25), (0.0, 1.0)),  "rr": ((25.0, -37.25), (0.0, -1.0)),
    "lf": ((-25.0, 37.25), (0.0, 1.0)), "lr": ((-25.0, -37.25), (0.0, -1.0)),
}
SPLINE_FROM_CENTRE = SPLINE_OFF[0] - CASE_CENTRE_X       # 5.38
TAB_PAD_TOP_Z = 50.1 + 1.48

# hip_link_v4, mounted UPSIDE DOWN (local Z = world -Z): the arm with the
# 2 mm horn groove (local Z -20..-15, groove floor -18) is on top; the horn
# lies in the groove with its hub in the 7 mm bore.  Yaw bore (0, -17.50)
# about Z, pitch bore (0, 17.51) about X; the other yaw arm (local 19.5..24.5
# after the +4.5 mm stretch) passes under the floor plate.
HIP_YAW_XY = np.array([0.0, -17.50, 0.0])
HIP_PITCH_LOC = np.array([0.0, 17.51, 0.0])
HIP_HORN_TOP = 19.8                          # horn top face at local Z -19.8
HIP_TOP_ARM_TOP = 20.0

# femur_link (raw STL, not the smoothing pass's invented +-27 mm pivots):
# servo pockets centred X -/+16, top cap underside Y 12 (x 16..28), cap top
# Y 17.5.  Servo frame Z = femur -Y; case bottom on the cap underside.
SPLINE_FEMUR_X = 21.38                      # |X| of each spline axis
CAP_UNDER_Y = 12.0
FEMUR_Y_AT_FRAME0 = CAP_UNDER_Y + SERVO_BOTTOM_Z   # femur Y of servo frame z 0
FORK_GAP_CLEAR = 0.3
FORK_TAB_IN = 15.0                          # horn-side (+X) fork tab inner face
HORN_FACE_Y = FEMUR_Y_AT_FRAME0 - HORN_TOP_Z - FORK_GAP_CLEAR
FORK_C = FORK_TAB_IN + HORN_FACE_Y          # part X = -femur Y + FORK_C

# tibia_link_v3 foot: the rubber cap's tread is a R26 dome whose centre sits
# on the shank axis at Z 47.5; the cap's origin is the puck face, Z 69.
FOOT_CAP_LOC = np.array([0.0, 10.0, 69.0])
FOOT_SPHERE_LOC = np.array([0.0, 10.0, 47.5])
FOOT_R = 26.0

THETA_T_DEG = float(os.environ.get("TARSUS_THETA_T", "28"))
L_FEMUR = 2 * SPLINE_FEMUR_X
L_TIBIA = float(np.linalg.norm(FOOT_SPHERE_LOC - TIBIA_KNEE_LOC))


def frame(x, z):
    """Right-handed rotation with columns X = x, Y = z cross x, Z = z."""
    x = x / np.linalg.norm(x)
    z = z / np.linalg.norm(z)
    R = np.column_stack([x, np.cross(z, x), z])
    assert abs(np.linalg.det(R) - 1.0) < 1e-9, R
    return R


def place(sc, path, name, R, T, color):
    assert abs(np.linalg.det(R) - 1.0) < 1e-6, f"{name}: mirror matrix"
    occ, comp = sc.ins(path)
    sc.cmd("component.rename", {"component": comp, "name": name})
    sc.cmd("occurrence.move", {"occurrence": occ, "matrix": mlist(R, T), "move_grounded": True})
    sc.cmd("appearance.assign", {"components": [comp], "color": color,
                                 "pbr": {"metallic": 0.4, "roughness": 0.4, "dielectric_ior": 1.5}})
    return occ


def at(p, z):
    return {"point": [float(v) for v in p], "z": [float(v) for v in z]}


def build():
    sc = Client()
    resume = os.environ.get("TARSUS_RESUME") == "1" and os.path.exists(MASTER_SC)
    done = set()
    chassis = None
    if resume:
        sc.tool("open", {"path": MASTER_SC})
        d = sc.tool("inspect_design", {"sketches": False, "measure": False, "joints": True})
        js = {j["name"]: j for j in (d.get("joints") or [])}
        done = {L["id"] for L in LEGS if f"joint_tibia_{L['id']}" in js}
        chassis = js["joint_cover_canopy"]["a"]["occurrence"]
        print(f"resuming: {len(done)} legs already built {sorted(done)}", flush=True)
    else:
        sc.tool("new_design", {})
        chassis = place(sc, CHASSIS_SC, "chassis_body", R_UPRIGHT, T_CH, "#263238")
        sc.cmd("occurrence.ground", {"occurrence": chassis, "grounded": True})
        # The canopy sits clear of the coxa stacks (yoke top arms reach Z 67);
        # its real seat (standoffs or a reshaped skirt) is still open.
        R_cov = R_UPRIGHT @ R_COVER_FLIP
        cover_z = TAB_PAD_TOP_Z - TAB_UNDER_Z + HORN_TOP_Z - HIP_HORN_TOP + HIP_TOP_ARM_TOP + 0.5 + 11.0
        cover = place(sc, COVER_SC, "body_cover", R_cov, np.array([0.0, 0.0, cover_z]), "#00B0FF")
        sc.cmd("joint.as_built", {"type": "rigid", "name": "joint_cover_canopy",
                                  "a": chassis, "b": cover})
        sc.tool("save", {"path": MASTER_SC})
        print("checkpoint: chassis + cover saved", flush=True)

    up = np.array([0.0, 0.0, 1.0])
    O_z = TAB_PAD_TOP_Z - TAB_UNDER_Z                  # coxa servo frame origin, world Z
    hip_z0 = O_z + HORN_TOP_Z - HIP_HORN_TOP           # hip local Z 0 (= pitch axis), world
    th_t = math.radians(THETA_T_DEG)
    th_f = math.asin((hip_z0 - FOOT_R - L_TIBIA * math.cos(th_t)) / L_FEMUR)
    print(f"stance: theta_t {THETA_T_DEG:.1f} deg, solved theta_f {math.degrees(th_f):.1f} deg; "
          f"pitch axis Z {hip_z0:.2f}", flush=True)

    for leg in LEGS:
        lid = leg["id"]
        if lid in done:
            continue
        (cx, cz), (ax, az) = COXA_BAYS[lid]
        a_hat = R_UPRIGHT @ np.array([ax, 0.0, az])          # case centre -> spline
        centre = R_UPRIGHT @ np.array([cx, 0.0, cz])
        A = centre + SPLINE_FROM_CENTRE * a_hat               # yaw axis (xy)
        u_rad = np.array([A[0], A[1], 0.0]) / math.hypot(A[0], A[1])
        u_pitch = np.cross(u_rad, up)

        # --- coxa servo: tabs on the padded posts, case bottom on the floor
        R_sc = frame(a_hat, up)
        O_sc = np.array([A[0], A[1], O_z]) - R_sc @ SPLINE_OFF
        A = O_sc + R_sc @ SPLINE_OFF
        sc_occ = place(sc, SERVO_SC, f"servo_coxa_{lid}", R_sc, O_sc, "#1E88E5")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_coxa_servo_{lid}",
                                  "a": chassis, "b": sc_occ, "at": at(A, up)})

        # --- coxa yoke, upside down: grooved arm on top over the horn
        R_hip = np.column_stack([-u_pitch, u_rad, -up])
        T_hip = np.array([A[0], A[1], hip_z0]) - R_hip @ HIP_YAW_XY
        hx = R_hip[:, 0]                                      # pitch-clevis horn side
        hip = place(sc, HIP_SC, f"hip_{lid}", R_hip, T_hip, "#37474F")
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_coxa_{lid}",
                                  "a": chassis, "b": hip, "at": at(A, up),
                                  "limits": [[-45.0, 45.0]]})

        # coxa horn: in the top arm's groove (along u_rad), hub in the bore
        H = O_sc + R_sc @ np.array([SPLINE_OFF[0], 0.0, HORN_TOP_Z])
        horn = place(sc, HORN_SHORT_SC, f"horn_coxa_{lid}", frame(u_rad, up), H, "#ECEFF1")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_horn_coxa_{lid}",
                                  "a": hip, "b": horn, "at": at(H, up)})

        # --- femur link: pivots on its own proximal servo's spline, which lies
        # on the hip pitch axis.  femur -Y = hip +X = hx (the horn side).
        v_len = math.cos(th_f) * u_rad - math.sin(th_f) * up
        R_femur = np.column_stack([v_len, -hx, np.cross(v_len, -hx)])
        assert abs(np.linalg.det(R_femur) - 1.0) < 1e-9
        P_pitch = R_hip @ HIP_PITCH_LOC + T_hip            # hip pitch axis at hip X 0
        T_femur = P_pitch - R_femur @ np.array([-SPLINE_FEMUR_X, FORK_C, 0.0])
        P_knee = R_femur @ np.array([SPLINE_FEMUR_X, FORK_C, 0.0]) + T_femur
        femur = place(sc, FEMUR_SC, f"femur_{lid}", R_femur, T_femur, "#546E7A")
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_femur_{lid}",
                                  "a": hip, "b": femur, "at": at(P_pitch, hx),
                                  "limits": [[-60.0, 60.0]]})

        # femur servo (proximal pocket): frame X = femur -X, Z = femur -Y
        R_sf = R_femur @ np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]])
        O_sf = R_femur @ np.array([-SPLINE_FEMUR_X + SPLINE_OFF[0], FEMUR_Y_AT_FRAME0, 0.0]) + T_femur
        sf_occ = place(sc, SERVO_SC, f"servo_femur_{lid}", R_sf, O_sf, "#1976D2")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_femur_servo_{lid}",
                                  "a": femur, "b": sf_occ, "at": at(P_pitch, hx)})
        # its horn is screwed to the hip clevis +X tab, arm along the tab (-u_rad)
        Hf = O_sf + R_sf @ np.array([SPLINE_OFF[0], 0.0, HORN_TOP_Z])
        horn_f = place(sc, HORN_SHORT_SC, f"horn_femur_{lid}", frame(-u_rad, hx), Hf, "#ECEFF1")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_horn_femur_{lid}",
                                  "a": hip, "b": horn_f, "at": at(Hf, hx)})

        # knee servo (distal pocket): frame X = femur +X, Z = femur -Y
        R_st = R_femur @ np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
        O_st = R_femur @ np.array([SPLINE_FEMUR_X - SPLINE_OFF[0], FEMUR_Y_AT_FRAME0, 0.0]) + T_femur
        st_occ = place(sc, SERVO_SC, f"servo_tibia_{lid}", R_st, O_st, "#1565C0")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_tibia_servo_{lid}",
                                  "a": femur, "b": st_occ, "at": at(P_knee, hx)})

        # --- tibia: fork on the knee servo, tibia +X = hip +X, shank = +Z
        v_tib_len = math.sin(th_t) * u_rad - math.cos(th_t) * up
        R_tibia = frame(hx, v_tib_len)
        T_tibia = P_knee - R_tibia @ np.array([0.0, TIBIA_KNEE_LOC[1], TIBIA_KNEE_LOC[2]])
        P_foot = R_tibia @ FOOT_SPHERE_LOC + T_tibia - FOOT_R * up      # tread contact
        tibia = place(sc, TIBIA_SC, f"tibia_{lid}", R_tibia, T_tibia, "#90A4AE")
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_tibia_{lid}",
                                  "a": femur, "b": tibia, "at": at(P_knee, hx),
                                  "limits": [[-90.0, 30.0]]})
        Ht = O_st + R_st @ np.array([SPLINE_OFF[0], 0.0, HORN_TOP_Z])
        horn_t = place(sc, HORN_SHORT_SC, f"horn_tibia_{lid}", frame(v_tib_len, hx), Ht, "#ECEFF1")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_horn_tibia_{lid}",
                                  "a": tibia, "b": horn_t, "at": at(Ht, hx)})

        # rubber cap over the FSR402 puck, notch on the calf side with the tail
        cap = place(sc, FOOT_CAP_SC, f"foot_cap_{lid}", R_tibia, R_tibia @ FOOT_CAP_LOC + T_tibia, "#212121")
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_foot_cap_{lid}",
                                  "a": tibia, "b": cap, "at": at(R_tibia @ FOOT_CAP_LOC + T_tibia, v_tib_len)})

        print(f"  leg {lid}: axis {np.round(A, 2)}  foot {np.round(P_foot, 2)}  "
              f"r_foot {math.hypot(P_foot[0], P_foot[1]):.1f}", flush=True)
        sc.tool("save", {"path": MASTER_SC})
        print(f"checkpoint: leg {lid} saved", flush=True)

    jl = sc.cmd("joint.list", {})
    print(f"joints={len(jl.get('joints', []))} conflicts={len(jl.get('conflicts', []))} "
          f"errors={len(jl.get('errors', []))}")
    sc.tool("save", {"path": MASTER_SC})
    sc.close()

    for view in ("iso", "top", "front"):
        out = os.path.join(EXPORTS_DIR, f"{RENDER_PREFIX}_{view}.png")
        subprocess.run([CLI_BIN, "snapshot", MASTER_SC, "--out", out, "--view", view,
                        "--width", "1600", "--height", "1200"], check=False)
        print("render:", out)


if __name__ == "__main__":
    build()
