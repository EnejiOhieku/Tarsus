"""
Tarsus Hexapod Master Assembly Builder in SolidCraft (v7)
=========================================================
Builds the full 18-DOF hexapod from the cleaned B-Rep link parts:

- Realistic MG90S servo geometry (spline baked to the part origin, +Z).
- 18 servos: 6 coxa yaw (chassis bays), 6 femur pitch (coxa clevis),
  6 tibia knee (femur distal cheek) -- one per DOF.
- Top cover flipped 180 deg about X so the dome sits open-side down.
- No placeholder joint pins: the stray pin solids were stripped from the
  link STEPs before this build.
- 31 kinematic joints: 1 rigid canopy + 12 rigid servo mounts + 18 revolute.

Local hole coordinates are carried over from the measured STL geometry.
"""

import os
import math
import subprocess
import json
import select
import sys
import numpy as np

CLI_BIN = "/home/peacemaker/.local/bin/solidcraft-cli"
BASE_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics"
SC_DIR = os.path.join(BASE_DIR, "solidcraft")
EXPORTS_DIR = os.path.join(BASE_DIR, "exports")

CHASSIS_SC = os.path.join(SC_DIR, "chassis_body.sc")
COVER_SC = os.path.join(SC_DIR, "body_cover.sc")
HIP_SC = os.path.join(SC_DIR, "hip_link.sc")
FEMUR_SC = os.path.join(SC_DIR, "femur_link.sc")
TIBIA_SC = os.path.join(SC_DIR, "tibia_link.sc")
SERVO_SC = os.path.join(SC_DIR, "mg90s_servo_frame.sc")
MASTER_SC = os.environ.get(
    "TARSUS_MASTER_OUT", os.path.join(SC_DIR, "tarsus_master_assembly.sc"))
RENDER_PREFIX = os.environ.get("TARSUS_RENDER_PREFIX", "tarsus_v7")

# The chassis is a 60 deg hexagon, not 45.  Verified two ways on
# chassis_body.stl: the outer-rim angular histogram peaks at
# 0, +-62, +-118, 180 deg, and the footprint is 120.0 x 106.6 mm
# (a 60 deg six-arm layout gives Z = X * sin60 = 103.9; 45 deg would
# give 120 x 120).
#
# mount_stl reproduces a solved bay centre in chassis part coordinates:
# the assembly maps part (x,y,z) -> world (x, -z, y), so a bay at world
# horizontal (bx, by) is mount_stl = [bx, 5.1, -by].  World angle = -yaw.
# Bay centres come from exports/analysis/frames_chassis_body.json.
LEGS = [
    {"id": "rf", "yaw_deg": 59.1, "mount_stl": [20.81, 5.1, 34.83]},
    {"id": "rm", "yaw_deg": 0.0, "mount_stl": [44.0, 5.1, 0.0]},
    {"id": "rr", "yaw_deg": -59.1, "mount_stl": [20.81, 5.1, -34.83]},
    {"id": "lf", "yaw_deg": 120.9, "mount_stl": [-20.81, 5.1, 34.83]},
    {"id": "lm", "yaw_deg": 180.0, "mount_stl": [-44.0, 5.1, 0.0]},
    {"id": "lr", "yaw_deg": -120.9, "mount_stl": [-20.81, 5.1, -34.83]},
]

R_UPRIGHT = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
R_COVER_FLIP = np.array([[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]])

HIP_YAW_LOC = np.array([0.0, -18.024, -5.019])
HIP_FEMUR_LOC = np.array([5.019, 18.024, 0.0])
FEMUR_PROX_LOC = np.array([-27.15, 5.93, 0.0])
DECK_TOP_DZ = 11.9
FEMUR_DIST_LOC = np.array([27.04, 5.93, 0.0])
# Measured on tibia_link.stl: the knee pin is a through bore r=3.5 about X
# at local (0, 10, -7.92).  Both the old builder and smooth_brep_parts.py
# used -5.95, which left the tibia ~2 mm displaced about its own knee joint.
TIBIA_KNEE_LOC = np.array([0.0, 10.0, -7.92])
TIBIA_FOOT_LOC = np.array([0.0, 10.0, 68.55])

# Femur (pitch) servo spline sits on the coxa's clevis pin axis.
SERVO_FEMUR_SPLINE_HIP = np.array([12.5, 17.509, 0.0])

THETA_F_DEG = 12.0
THETA_T_DEG = 55.0


def mlist(R, T):
    return [float(R[0, 0]), float(R[0, 1]), float(R[0, 2]), float(T[0]),
            float(R[1, 0]), float(R[1, 1]), float(R[1, 2]), float(T[1]),
            float(R[2, 0]), float(R[2, 1]), float(R[2, 2]), float(T[2])]


class Client:
    def __init__(self):
        self.proc = subprocess.Popen(
            [CLI_BIN, "mcp", "--allow-any-path"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.mid = 1
        self.send({"jsonrpc": "2.0", "id": self._next(), "method": "initialize",
                   "params": {"protocolVersion": "2024-11-05", "capabilities": {},
                              "clientInfo": {"name": "tarsus_v7", "version": "7.0"}}})

    def _next(self):
        v = self.mid
        self.mid += 1
        return v

    def send(self, obj):
        self.proc.stdin.write(json.dumps(obj) + "\n")
        self.proc.stdin.flush()
        ready, _, _ = select.select([self.proc.stdout], [], [], 240)
        if not ready:
            raise RuntimeError(f"MCP timeout on {obj.get('params', {}).get('name') or obj.get('method')}")
        raw = self.proc.stdout.readline()
        if not raw:
            raise RuntimeError("MCP server closed connection")
        return json.loads(raw)

    def tool(self, name, args):
        res = self.send({"jsonrpc": "2.0", "id": self._next(), "method": "tools/call",
                         "params": {"name": name, "arguments": args}})
        if "error" in res:
            raise RuntimeError(f"{name}: {res['error']}")
        content = res.get("result", {}).get("content", [])
        if content:
            txt = content[0].get("text", "")
            try:
                return json.loads(txt)
            except Exception:
                return txt
        return res.get("result", {})

    def cmd(self, command, params):
        print(f"    . {command}", flush=True)
        return self.tool("execute", {"command": command, "params": params})

    def ins(self, path):
        r = self.cmd("component.insert_design", {"path": path})
        if not isinstance(r, dict):
            raise RuntimeError(f"insert_design({path}) -> {r!r}")
        return r["occurrence"], r["component"]

    def close(self):
        try:
            self.proc.terminate()
            self.proc.wait(timeout=3)
        except Exception:
            pass


def build():
    sc = Client()

    # The backend intermittently quits on component.insert_design (two crash
    # reports on this assembly).  TARSUS_RESUME=1 reopens the partial file and
    # skips the legs already finished, so a crash costs one leg, not the run.
    resume = os.environ.get("TARSUS_RESUME") == "1" and os.path.exists(MASTER_SC)
    done = set()
    chassis = None
    if resume:
        sc.tool("open", {"path": MASTER_SC})
        d = sc.tool("inspect_design", {"sketches": False, "measure": False,
                                       "joints": True})
        js = {j["name"]: j for j in (d.get("joints") or [])}
        done = {L["id"] for L in LEGS if f"joint_tibia_{L['id']}" in js}
        if "joint_cover_canopy" in js:
            chassis = js["joint_cover_canopy"]["a"]["occurrence"]
        print(f"resuming: {len(done)} legs already built {sorted(done)}", flush=True)

    if not resume:
        sc.tool("new_design", {})

        # --- chassis ---------------------------------------------------
        r = sc.cmd("component.insert_design", {"path": CHASSIS_SC})
        chassis, chassis_c = r["occurrence"], r["component"]
        sc.cmd("component.rename", {"component": chassis_c, "name": "chassis_body"})
        T_CH = np.array([0.0, 0.0, 33.1])
        sc.cmd("occurrence.move", {"occurrence": chassis, "matrix": mlist(R_UPRIGHT, T_CH),
                                   "move_grounded": True})
        sc.cmd("occurrence.ground", {"occurrence": chassis, "grounded": True})
        sc.cmd("appearance.assign", {"components": [chassis_c], "color": "#263238",
                                     "pbr": {"metallic": 0.2, "roughness": 0.6,
                                             "dielectric_ior": 1.5}})

        # --- top cover, flipped 180 deg about X -------------------------
        r = sc.cmd("component.insert_design", {"path": COVER_SC})
        cover, cover_c = r["occurrence"], r["component"]
        sc.cmd("component.rename", {"component": cover_c, "name": "body_cover"})
        R_cov = R_UPRIGHT @ R_COVER_FLIP
        sc.cmd("occurrence.move", {"occurrence": cover, "matrix": mlist(R_cov, T_CH + np.array([0.0, 0.0, 17.0])),
                                   "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [cover_c], "color": "#00B0FF",
                                     "pbr": {"metallic": 0.8, "roughness": 0.2,
                                             "dielectric_ior": 1.5}})
        sc.cmd("joint.as_built", {"type": "rigid", "name": "joint_cover_canopy",
                                  "a": chassis, "b": cover})
        sc.tool("save", {"path": MASTER_SC})
        print("checkpoint: chassis + cover saved", flush=True)

    th_f, th_t = math.radians(THETA_F_DEG), math.radians(THETA_T_DEG)

    for leg in LEGS:
        lid = leg["id"]
        if lid in done:
            continue
        yaw = math.radians(leg["yaw_deg"])
        M_bay = R_UPRIGHT @ np.array(leg["mount_stl"]) + T_CH
        # yaw clamp = deck top: servo horn lies flush on the deck, body drops into the bay
        M = M_bay + np.array([0.0, 0.0, DECK_TOP_DZ])

        u_rad_stl = np.array([math.cos(yaw), 0.0, math.sin(yaw)])
        u_up_stl = np.array([0.0, 1.0, 0.0])
        u_pitch_stl = np.array([-math.sin(yaw), 0.0, math.cos(yaw)])

        u_rad = R_UPRIGHT @ u_rad_stl
        u_up = R_UPRIGHT @ u_up_stl
        u_pitch = R_UPRIGHT @ u_pitch_stl

        # coxa yaw servo: spline on the yaw axis, body down into the bay.
        # [u_rad, u_pitch, u_up] is a MIRROR (u_rad x u_pitch = -u_up, det = -1)
        # and occurrence.move refuses it, which left all six servos at the part
        # origin. Y = -u_pitch keeps X radial and Z up with det +1.
        R_sc = np.column_stack([u_rad, -u_pitch, u_up])
        sc_occ, sc_c = sc.ins(SERVO_SC)
        sc.cmd("component.rename", {"component": sc_c, "name": f"servo_coxa_{lid}"})
        sc.cmd("occurrence.move", {"occurrence": sc_occ, "matrix": mlist(R_sc, M), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [sc_c], "color": "#1E88E5", "pbr": {"metallic": 0.5, "roughness": 0.3, "dielectric_ior": 1.5}})
        # `at` is required: a rigid as-built joint defaults to b's origin, which
        # recorded all six mounts at the world origin instead of the bay frame.
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_coxa_servo_{lid}",
                                  "a": chassis, "b": sc_occ,
                                  "at": {"point": [float(M[0]), float(M[1]), float(M[2])],
                                         "z": [float(u_up[0]), float(u_up[1]), float(u_up[2])]}})

        # coxa link
        R_hip = R_UPRIGHT @ np.column_stack([u_pitch_stl, u_rad_stl, u_up_stl])
        T_hip = M - R_hip @ HIP_YAW_LOC
        P_femur = R_hip @ HIP_FEMUR_LOC + T_hip

        r = sc.cmd("component.insert_design", {"path": HIP_SC})
        hip, hip_c = r["occurrence"], r["component"]
        sc.cmd("component.rename", {"component": hip_c, "name": f"hip_{lid}"})
        sc.cmd("occurrence.move", {"occurrence": hip, "matrix": mlist(R_hip, T_hip), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [hip_c], "color": "#37474F"})
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_coxa_{lid}",
                                  "a": chassis, "b": hip,
                                  "at": {"point": [float(M[0]), float(M[1]), float(M[2])],
                                         "z": [float(u_up[0]), float(u_up[1]), float(u_up[2])]},
                                  "limits": [[-45.0, 45.0]]})

        # femur pitch servo: mounted on the coxa, spline on its clevis pin
        R_sf_in_hip = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])
        # roll 90 deg about the shaft so the servo's 12.3 mm thickness is vertical,
        # not its 32 mm tab width (which made it tower above the deck)
        R_ROLL = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        R_sf = R_hip @ R_sf_in_hip @ R_ROLL
        P_sf = R_hip @ SERVO_FEMUR_SPLINE_HIP + T_hip

        sf_occ, sf_c = sc.ins(SERVO_SC)
        sc.cmd("component.rename", {"component": sf_c, "name": f"servo_femur_{lid}"})
        sc.cmd("occurrence.move", {"occurrence": sf_occ, "matrix": mlist(R_sf, P_sf), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [sf_c], "color": "#1976D2", "pbr": {"metallic": 0.5, "roughness": 0.3, "dielectric_ior": 1.5}})
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_femur_servo_{lid}",
                                  "a": hip, "b": sf_occ})

        # femur link
        v_len = math.cos(th_f) * u_rad - math.sin(th_f) * u_up
        v_up = math.sin(th_f) * u_rad + math.cos(th_f) * u_up
        R_femur = np.column_stack([v_len, v_up, u_pitch])
        T_femur = P_femur - R_femur @ FEMUR_PROX_LOC
        P_knee = R_femur @ FEMUR_DIST_LOC + T_femur

        r = sc.cmd("component.insert_design", {"path": FEMUR_SC})
        femur, femur_c = r["occurrence"], r["component"]
        sc.cmd("component.rename", {"component": femur_c, "name": f"femur_{lid}"})
        sc.cmd("occurrence.move", {"occurrence": femur, "matrix": mlist(R_femur, T_femur), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [femur_c], "color": "#546E7A"})
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_femur_{lid}",
                                  "a": hip, "b": femur,
                                  "at": {"point": [float(P_femur[0]), float(P_femur[1]), float(P_femur[2])],
                                         "z": [float(u_pitch[0]), float(u_pitch[1]), float(u_pitch[2])]},
                                  "limits": [[-60.0, 60.0]]})

        # tibia knee servo: mounted on the femur, spline on the knee axis
        st_occ, st_c = sc.ins(SERVO_SC)
        sc.cmd("component.rename", {"component": st_c, "name": f"servo_tibia_{lid}"})
        side = 1.0  # 180-degree symmetry comes from u_pitch flipping
        R_st = np.column_stack([v_len, v_up, side * u_pitch])
        sc.cmd("occurrence.move", {"occurrence": st_occ, "matrix": mlist(R_st, P_knee), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [st_c], "color": "#1565C0", "pbr": {"metallic": 0.5, "roughness": 0.3, "dielectric_ior": 1.5}})
        sc.cmd("joint.as_built", {"type": "rigid", "name": f"joint_mount_tibia_servo_{lid}",
                                  "a": femur, "b": st_occ})

        # tibia link
        v_tib_len = math.sin(th_t) * u_rad - math.cos(th_t) * u_up
        v_tib_y = math.cos(th_t) * u_rad + math.sin(th_t) * u_up
        R_tibia = np.column_stack([-u_pitch, v_tib_y, v_tib_len])
        T_tibia = P_knee - R_tibia @ TIBIA_KNEE_LOC
        P_foot = R_tibia @ TIBIA_FOOT_LOC + T_tibia

        tibia, tibia_c = sc.ins(TIBIA_SC)
        sc.cmd("component.rename", {"component": tibia_c, "name": f"tibia_{lid}"})
        sc.cmd("occurrence.move", {"occurrence": tibia, "matrix": mlist(R_tibia, T_tibia), "move_grounded": True})
        sc.cmd("appearance.assign", {"components": [tibia_c], "color": "#90A4AE"})
        sc.cmd("joint.as_built", {"type": "revolute", "name": f"joint_tibia_{lid}",
                                  "a": femur, "b": tibia,
                                  "at": {"point": [float(P_knee[0]), float(P_knee[1]), float(P_knee[2])],
                                         "z": [float(u_pitch[0]), float(u_pitch[1]), float(u_pitch[2])]},
                                  "limits": [[-90.0, 30.0]]})
        print(f"  leg {lid}: foot at {np.round(P_foot,1)}")
        sc.tool("save", {"path": MASTER_SC})
        print(f"checkpoint: leg {lid} saved", flush=True)

    jl = sc.cmd("joint.list", {})
    print(f"joints={len(jl.get('joints', []))} conflicts={len(jl.get('conflicts', []))} errors={len(jl.get('errors', []))}")

    sc.tool("save", {"path": MASTER_SC})
    sc.close()

    for view in ("iso", "top", "front"):
        out = os.path.join(EXPORTS_DIR, f"{RENDER_PREFIX}_{view}.png")
        subprocess.run([CLI_BIN, "snapshot", MASTER_SC, "--out", out, "--view", view,
                        "--width", "1600", "--height", "1200"], check=False)
        print("render:", out)


if __name__ == "__main__":
    build()
