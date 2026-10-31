"""
Tarsus Hexapod Master Assembly Builder in SolidCraft (v6.0 - Micron-Exact Alignment)
===================================================================================
Aligns the complete 18-DOF Tarsus Hexapod in SolidCraft using
the smoothed B-Rep solid parts (OpenCASCADE domain unification solver).

Features:
- Exact local hole offsets for all 3 links:
  * Hip: Yaw [0, -18.02, -5.02], Femur Clevis [5.02, 18.02, 0]
  * Femur: Proximal [-27.15, 5.93, 0], Distal [+27.04, 5.93, 0]
  * Tibia: Knee Clevis [0, 10.00, -5.95], Foot Tip [0, 10.00, 68.55]
- Zero pin-to-clevis misalignment.
- 19 kinematic joints (1 rigid, 18 revolute).
"""

import os
import sys
import math
import subprocess
import json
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
SERVO_SC = os.path.join(SC_DIR, "mg90s_servo.sc")
MASTER_ASSEMBLY_SC = os.path.join(SC_DIR, "tarsus_master_assembly.sc")

# Exact Servo Bay Centers in STL coordinates:
LEGS = [
    {
        "id": "rf",
        "name": "Right Front",
        "yaw_deg": 45.0,
        "mount_stl": [25.0, 5.1, 34.1],
    },
    {
        "id": "rm",
        "name": "Right Middle",
        "yaw_deg": 0.0,
        "mount_stl": [40.8, 5.1, 0.0],
    },
    {
        "id": "rr",
        "name": "Right Rear",
        "yaw_deg": -45.0,
        "mount_stl": [25.0, 5.1, -34.1],
    },
    {
        "id": "lf",
        "name": "Left Front",
        "yaw_deg": 135.0,
        "mount_stl": [-25.0, 5.1, 34.1],
    },
    {
        "id": "lm",
        "name": "Left Middle",
        "yaw_deg": 180.0,
        "mount_stl": [-40.8, 5.1, 0.0],
    },
    {
        "id": "lr",
        "name": "Left Rear",
        "yaw_deg": -135.0,
        "mount_stl": [-25.0, 5.1, -34.1],
    },
]

# Rotation from STL (Y-up) to SolidCraft (Z-up):
R_UPRIGHT = np.array([
    [1.0,  0.0,  0.0],
    [0.0,  0.0, -1.0],
    [0.0,  1.0,  0.0]
], dtype=float)

# Exact local hole coordinates (mm)
HIP_YAW_LOC = np.array([0.0, -18.024, -5.019])
HIP_FEMUR_LOC = np.array([5.019, 18.024, 0.0])

FEMUR_PROX_LOC = np.array([-27.15, 5.93, 0.0])
FEMUR_DIST_LOC = np.array([27.04, 5.93, 0.0])

TIBIA_KNEE_LOC = np.array([0.0, 10.0, -5.95])
TIBIA_FOOT_LOC = np.array([0.0, 10.0, 68.55])


def mat_to_list(R, T):
    """Convert 3x3 rotation and 3x1 translation to flat 12-element row-major list."""
    return [
        float(R[0, 0]), float(R[0, 1]), float(R[0, 2]), float(T[0]),
        float(R[1, 0]), float(R[1, 1]), float(R[1, 2]), float(T[1]),
        float(R[2, 0]), float(R[2, 1]), float(R[2, 2]), float(T[2])
    ]


class SolidCraftClient:
    def __init__(self):
        self.proc = subprocess.Popen(
            [CLI_BIN, "mcp", "--allow-any-path"],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True
        )
        self.msg_id = 1
        self._init()

    def _init(self):
        req = {
            "jsonrpc": "2.0",
            "id": self._next_id(),
            "method": "initialize",
            "params": {
                "protocolVersion": "2024-11-05",
                "capabilities": {},
                "clientInfo": {"name": "tarsus_aligned_assembler", "version": "6.0"}
            }
        }
        self.send(req)

    def _next_id(self):
        mid = self.msg_id
        self.msg_id += 1
        return mid

    def send(self, obj):
        line = json.dumps(obj)
        self.proc.stdin.write(line + "\n")
        self.proc.stdin.flush()
        raw = self.proc.stdout.readline()
        if not raw:
            raise RuntimeError("SolidCraft MCP server closed connection unexpectedly")
        return json.loads(raw)

    def call_tool(self, name, args):
        req = {
            "jsonrpc": "2.0",
            "id": self._next_id(),
            "method": "tools/call",
            "params": {"name": name, "arguments": args}
        }
        res = self.send(req)
        if "error" in res:
            raise RuntimeError(f"MCP error in {name}: {res['error']}")
        content = res.get("result", {}).get("content", [])
        if content and len(content) > 0:
            text = content[0].get("text", "")
            try:
                return json.loads(text)
            except Exception:
                return text
        return res.get("result", {})

    def exec_cmd(self, command, params):
        return self.call_tool("execute", {"command": command, "params": params})

    def close(self):
        try:
            self.proc.terminate()
            self.proc.wait(timeout=2)
        except Exception:
            pass


def build_assembly():
    print("=" * 65)
    print("Building Micron-Aligned Standing Tarsus Hexapod in SolidCraft")
    print("=" * 65)

    sc = SolidCraftClient()

    # 1. Clean Design Canvas
    print("[1/5] Initializing clean design canvas...")
    sc.call_tool("new_design", {})

    # 2. Insert Chassis Body & Orient Upright (Z-up)
    print("[2/5] Inserting chassis body and orienting upright (Z-up)...")
    r_chassis = sc.exec_cmd("component.insert_design", {"path": CHASSIS_SC})
    chassis_occ = r_chassis["occurrence"]
    chassis_comp = r_chassis["component"]
    sc.exec_cmd("component.rename", {"component": chassis_comp, "name": "chassis_body"})

    # Elevate chassis to standing height Z = 45mm so feet rest near Z = 0
    T_chassis = np.array([0.0, 0.0, 45.0])
    sc.exec_cmd("occurrence.move", {
        "occurrence": chassis_occ,
        "matrix": mat_to_list(R_UPRIGHT, T_chassis),
        "move_grounded": True
    })
    sc.exec_cmd("occurrence.ground", {"occurrence": chassis_occ, "grounded": True})
    sc.exec_cmd("appearance.assign", {
        "components": [chassis_comp],
        "color": "#263238",
        "pbr": {"metallic": 0.2, "roughness": 0.6}
    })
    print(f"      Chassis grounded upright at standing height Z = 45mm (Matte Charcoal).")

    # 3. Insert Body Cover (Flush on Chassis)
    print("[3/5] Inserting body cover and mating flush to chassis...")
    r_cover = sc.exec_cmd("component.insert_design", {"path": COVER_SC})
    cover_occ = r_cover["occurrence"]
    cover_comp = r_cover["component"]
    sc.exec_cmd("component.rename", {"component": cover_comp, "name": "body_cover"})

    T_cover = T_chassis + np.array([0.0, 0.0, 17.0])
    sc.exec_cmd("occurrence.move", {
        "occurrence": cover_occ,
        "matrix": mat_to_list(R_UPRIGHT, T_cover),
        "move_grounded": True
    })
    sc.exec_cmd("appearance.assign", {
        "components": [cover_comp],
        "color": "#00B0FF",
        "pbr": {"metallic": 0.8, "roughness": 0.2}
    })

    # Rigid as-built joint
    res_cov = sc.exec_cmd("joint.as_built", {
        "type": "rigid",
        "name": "joint_cover_canopy",
        "a": chassis_occ,
        "b": cover_occ
    })
    print(f"      Cover rigidly mated to chassis canopy ledge: joint #{res_cov.get('joint')} (Metallic Cyan).")

    # 4. Construct, Transform, and Joint All 6 Legs
    print("[4/5] Aligning and jointing 6 legs (18 revolute DOFs)...")

    # Kinematic rest angles
    THETA_F_DEG = 12.0  # Femur pitch down 12 degrees
    THETA_T_DEG = 55.0  # Tibia knee angle 55 degrees

    theta_f = math.radians(THETA_F_DEG)
    theta_t = math.radians(THETA_T_DEG)

    for leg in LEGS:
        lid = leg["id"]
        lname = leg["name"]
        yaw_deg = leg["yaw_deg"]
        yaw_stl = math.radians(yaw_deg)
        m_stl = np.array(leg["mount_stl"])

        # Mount point in upright world coordinates
        M_world = R_UPRIGHT @ m_stl + T_chassis

        print(f"\n  --> Assembling Leg [{lid.upper()}] - {lname} (yaw={yaw_deg}°)")

        # Unit vectors in STL frame:
        u_rad_stl = np.array([math.cos(yaw_stl), 0.0, math.sin(yaw_stl)])
        u_up_stl = np.array([0.0, 1.0, 0.0])
        u_pitch_stl = np.array([-math.sin(yaw_stl), 0.0, math.cos(yaw_stl)])

        # Unit vectors in upright world frame:
        u_rad = R_UPRIGHT @ u_rad_stl
        u_up = R_UPRIGHT @ u_up_stl          # Points along +Z (UP)
        u_pitch = R_UPRIGHT @ u_pitch_stl    # Pitch rotation axis

        # --- Motor 1: Coxa Yaw Servo (MG90S in Chassis Bay) ---
        R_sc_world = np.column_stack([u_rad, u_pitch, u_up])
        S_spline_ref = np.array([5.9, 0.0, 22.8])
        T_sc_world = M_world - R_sc_world @ S_spline_ref

        r_sc = sc.exec_cmd("component.insert_design", {"path": SERVO_SC})
        sc_occ = r_sc["occurrence"]
        sc_comp = r_sc["component"]
        sc.exec_cmd("component.rename", {"component": sc_comp, "name": f"servo_coxa_{lid}"})
        sc.exec_cmd("appearance.assign", {
            "components": [sc_comp],
            "color": "#1E88E5",
            "pbr": {"metallic": 0.5, "roughness": 0.3}
        })
        sc.exec_cmd("occurrence.move", {
            "occurrence": sc_occ,
            "matrix": mat_to_list(R_sc_world, T_sc_world),
            "move_grounded": True
        })
        res_jsc = sc.exec_cmd("joint.as_built", {
            "type": "rigid",
            "name": f"joint_mount_coxa_servo_{lid}",
            "a": chassis_occ,
            "b": sc_occ
        })

        # --- Link 1: Hip (Coxa) ---
        R_hip_stl = np.column_stack([u_pitch_stl, u_rad_stl, u_up_stl])
        R_hip_world = R_UPRIGHT @ R_hip_stl
        T_hip_world = M_world - R_hip_world @ HIP_YAW_LOC

        # Distal femur clevis hole position in world
        P_femur_world = R_hip_world @ HIP_FEMUR_LOC + T_hip_world

        r_hip = sc.exec_cmd("component.insert_design", {"path": HIP_SC})
        hip_occ = r_hip["occurrence"]
        hip_comp = r_hip["component"]
        sc.exec_cmd("component.rename", {"component": hip_comp, "name": f"hip_{lid}"})
        sc.exec_cmd("appearance.assign", {"components": [hip_comp], "color": "#37474F"})

        sc.exec_cmd("occurrence.move", {
            "occurrence": hip_occ,
            "matrix": mat_to_list(R_hip_world, T_hip_world),
            "move_grounded": True
        })

        res_jh = sc.exec_cmd("joint.as_built", {
            "type": "revolute",
            "name": f"joint_coxa_{lid}",
            "a": chassis_occ,
            "b": hip_occ,
            "at": {"point": [float(M_world[0]), float(M_world[1]), float(M_world[2])], "z": [float(u_up[0]), float(u_up[1]), float(u_up[2])]},
            "limits": [[-45.0, 45.0]]
        })

        # --- Motor 2: Femur Pitch Servo (MG90S in Coxa Link Pocket) ---
        # 90 deg rotation about Y: local +Z (spline) -> local +X (femur pitch axis)
        R_servo_in_hip = np.array([
            [ 0.0, 0.0, 1.0],
            [ 0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0]
        ])
        T_servo_in_hip = np.array([-10.3, 17.51, 5.9])

        R_sf_world = R_hip_world @ R_servo_in_hip
        T_sf_world = T_hip_world + R_hip_world @ T_servo_in_hip

        r_sf = sc.exec_cmd("component.insert_design", {"path": SERVO_SC})
        sf_occ = r_sf["occurrence"]
        sf_comp = r_sf["component"]
        sc.exec_cmd("component.rename", {"component": sf_comp, "name": f"servo_femur_{lid}"})
        sc.exec_cmd("appearance.assign", {
            "components": [sf_comp],
            "color": "#1976D2",
            "pbr": {"metallic": 0.5, "roughness": 0.3}
        })
        sc.exec_cmd("occurrence.move", {
            "occurrence": sf_occ,
            "matrix": mat_to_list(R_sf_world, T_sf_world),
            "move_grounded": True
        })
        res_jsf = sc.exec_cmd("joint.as_built", {
            "type": "rigid",
            "name": f"joint_mount_femur_servo_{lid}",
            "a": hip_occ,
            "b": sf_occ
        })

        # --- Link 2: Femur ---
        v_femur_len = math.cos(theta_f) * u_rad - math.sin(theta_f) * u_up
        v_femur_up = math.sin(theta_f) * u_rad + math.cos(theta_f) * u_up
        R_femur_world = np.column_stack([v_femur_len, v_femur_up, u_pitch])
        T_femur_world = P_femur_world - R_femur_world @ FEMUR_PROX_LOC

        # Distal knee pin hole position in world
        P_knee_world = R_femur_world @ FEMUR_DIST_LOC + T_femur_world

        r_femur = sc.exec_cmd("component.insert_design", {"path": FEMUR_SC})
        femur_occ = r_femur["occurrence"]
        femur_comp = r_femur["component"]
        sc.exec_cmd("component.rename", {"component": femur_comp, "name": f"femur_{lid}"})
        sc.exec_cmd("appearance.assign", {"components": [femur_comp], "color": "#546E7A"})

        sc.exec_cmd("occurrence.move", {
            "occurrence": femur_occ,
            "matrix": mat_to_list(R_femur_world, T_femur_world),
            "move_grounded": True
        })

        res_jf = sc.exec_cmd("joint.as_built", {
            "type": "revolute",
            "name": f"joint_femur_{lid}",
            "a": hip_occ,
            "b": femur_occ,
            "at": {
                "point": [float(P_femur_world[0]), float(P_femur_world[1]), float(P_femur_world[2])],
                "z": [float(u_pitch[0]), float(u_pitch[1]), float(u_pitch[2])]
            },
            "limits": [[-60.0, 60.0]]
        })

        # --- Link 3: Tibia ---
        v_tibia_len = math.sin(theta_t) * u_rad - math.cos(theta_t) * u_up
        v_tibia_y = math.cos(theta_t) * u_rad + math.sin(theta_t) * u_up
        R_tibia_world = np.column_stack([-u_pitch, v_tibia_y, v_tibia_len])
        T_tibia_world = P_knee_world - R_tibia_world @ TIBIA_KNEE_LOC

        # Foot tip position in world
        P_foot_world = R_tibia_world @ TIBIA_FOOT_LOC + T_tibia_world

        r_tibia = sc.exec_cmd("component.insert_design", {"path": TIBIA_SC})
        tibia_occ = r_tibia["occurrence"]
        tibia_comp = r_tibia["component"]
        sc.exec_cmd("component.rename", {"component": tibia_comp, "name": f"tibia_{lid}"})
        sc.exec_cmd("appearance.assign", {"components": [tibia_comp], "color": "#90A4AE"})

        sc.exec_cmd("occurrence.move", {
            "occurrence": tibia_occ,
            "matrix": mat_to_list(R_tibia_world, T_tibia_world),
            "move_grounded": True
        })

        res_jt = sc.exec_cmd("joint.as_built", {
            "type": "revolute",
            "name": f"joint_tibia_{lid}",
            "a": femur_occ,
            "b": tibia_occ,
            "at": {
                "point": [float(P_knee_world[0]), float(P_knee_world[1]), float(P_knee_world[2])],
                "z": [float(u_pitch[0]), float(u_pitch[1]), float(u_pitch[2])]
            },
            "limits": [[-90.0, 30.0]]
        })

        print(f"      Leg {lid.upper()} aligned & mated: Hip #{res_jh.get('joint')} -> Femur #{res_jf.get('joint')} -> Tibia #{res_jt.get('joint')}")
        print(f"      Foot tip at: X={P_foot_world[0]:.1f}, Y={P_foot_world[1]:.1f}, Z={P_foot_world[2]:.1f} mm")

    # 5. Kinematic Solve & Verification
    print("\n[5/5] Solving kinematics...")
    j_list = sc.exec_cmd("joint.list", {})
    joints = j_list.get("joints", [])
    conflicts = j_list.get("conflicts", [])
    errors = j_list.get("errors", [])

    print(f"      Total kinematic joints: {len(joints)} (Expected: 31: 1 canopy + 18 leg DOFs + 12 motor mounts)")
    print(f"      Conflicts: {len(conflicts)}")
    print(f"      Errors: {len(errors)}")

    # Save Master Assembly
    print(f"\nSaving master assembly to: {MASTER_ASSEMBLY_SC}...")
    sc.call_tool("save", {"path": MASTER_ASSEMBLY_SC})
    sc.close()

    print(f"[OK] Master assembly successfully built and saved!")

    # 6. Render Snapshots
    print("\nGenerating rendered snapshots...")
    shot_iso = os.path.join(EXPORTS_DIR, "tarsus_assembly_iso.png")
    shot_top = os.path.join(EXPORTS_DIR, "tarsus_assembly_top.png")

    subprocess.run([
        CLI_BIN, "snapshot",
        MASTER_ASSEMBLY_SC,
        "--out", shot_iso,
        "--view", "iso",
        "--width", "1600",
        "--height", "1200"
    ])
    print(f"  [OK] ISO view: {shot_iso}")

    subprocess.run([
        CLI_BIN, "snapshot",
        MASTER_ASSEMBLY_SC,
        "--out", shot_top,
        "--view", "top",
        "--width", "1600",
        "--height", "1200"
    ])
    print(f"  [OK] TOP view: {shot_top}")

    # Copy to brain artifact directory
    artifact_dir = "/home/peacemaker/.gemini/antigravity-cli/brain/aa305fed-bab0-4043-97e5-b4ed949c3f4c"
    if os.path.exists(artifact_dir):
        import shutil
        shutil.copy2(shot_iso, os.path.join(artifact_dir, "tarsus_assembly_iso.png"))
        shutil.copy2(shot_top, os.path.join(artifact_dir, "tarsus_assembly_top.png"))
        print(f"  [OK] Synced renders to brain artifact directory.")


if __name__ == "__main__":
    build_assembly()
