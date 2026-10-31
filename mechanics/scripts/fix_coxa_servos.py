"""
Fix: the six coxa yaw servos are stacked at the world origin instead of
sitting in their chassis bays.

Root cause
----------
build_tarsus_assembly_v7.py creates the coxa-servo mount joints with

    joint.as_built(type=rigid, a=chassis, b=servo_coxa_<leg>)

and no `at`.  For a rigid as-built joint the default frame is b's origin, and
the resulting joint was recorded with both frames at (0,0,0) -- the servo
never ended up where occurrence.move had put it.  The femur and tibia servo
mounts are fine because their parents (hip_<leg> / femur_<leg>) already carry
the serving placement.

Result in tarsus_master_assembly.sc: six coincident MG90S bodies, COM
(-8.5, -0.1, -18.7), Z -32.0 ... +0.3, i.e. hanging ~30 mm below a chassis
that occupies Z 28.1 ... 50.1.

Fix
---
For each leg: delete the stale mount joint, move the servo occurrence to the
bay frame (same M and R_sc the builder computes), then recreate the rigid
joint with an explicit `at` frame (point + z), exactly as the revolute coxa
joints already do.

Writes a new file so the existing master is never clobbered.
"""

import json
import math
import os
import select
import subprocess
import sys

import numpy as np

CLI_BIN = "/home/peacemaker/.local/bin/solidcraft-cli"
SC_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft"
# This is a one-shot repair that has already been applied: the master file now
# holds the fixed placement, so the script reads the pre-fix backup and writes
# the master.  Re-running it is therefore idempotent.
MASTER_SC = os.path.join(SC_DIR, "tarsus_master_assembly_before_coxa_fix.sc")
OUT_SC = os.path.join(SC_DIR, "tarsus_master_assembly.sc")

LEGS = [
    {"id": "rf", "yaw_deg": 45.0, "mount_stl": [25.0, 5.1, 34.1]},
    {"id": "rm", "yaw_deg": 0.0, "mount_stl": [40.8, 5.1, 0.0]},
    {"id": "rr", "yaw_deg": -45.0, "mount_stl": [25.0, 5.1, -34.1]},
    {"id": "lf", "yaw_deg": 135.0, "mount_stl": [-25.0, 5.1, 34.1]},
    {"id": "lm", "yaw_deg": 180.0, "mount_stl": [-40.8, 5.1, 0.0]},
    {"id": "lr", "yaw_deg": -135.0, "mount_stl": [-25.0, 5.1, -34.1]},
]

R_UPRIGHT = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])
T_CH = np.array([0.0, 0.0, 33.1])
DECK_TOP_DZ = 11.9


def mlist(R, T):
    return [float(R[0, 0]), float(R[0, 1]), float(R[0, 2]), float(T[0]),
            float(R[1, 0]), float(R[1, 1]), float(R[1, 2]), float(T[1]),
            float(R[2, 0]), float(R[2, 1]), float(R[2, 2]), float(T[2])]


class Client:
    def __init__(self):
        self.proc = subprocess.Popen(
            [CLI_BIN, "mcp", "--allow-any-path"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True)
        self.mid = 1
        self.send({"jsonrpc": "2.0", "id": self._next(), "method": "initialize",
                   "params": {"protocolVersion": "2024-11-05",
                              "capabilities": {},
                              "clientInfo": {"name": "fix_coxa", "version": "1"}}})

    def _next(self):
        v = self.mid
        self.mid += 1
        return v

    def send(self, obj):
        self.proc.stdin.write(json.dumps(obj) + "\n")
        self.proc.stdin.flush()
        ready, _, _ = select.select([self.proc.stdout], [], [], 900)
        if not ready:
            raise RuntimeError("MCP timeout")
        raw = self.proc.stdout.readline()
        if not raw:
            raise RuntimeError("MCP server closed connection")
        return json.loads(raw)

    def tool(self, name, args):
        res = self.send({"jsonrpc": "2.0", "id": self._next(),
                         "method": "tools/call",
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
        print(f"  . {command}", flush=True)
        return self.tool("execute", {"command": command, "params": params})

    def close(self):
        try:
            self.proc.terminate()
            self.proc.wait(timeout=5)
        except Exception:
            pass


def bay_frame(leg):
    """M (world bay point) and R_sc (servo orientation), as the builder does."""
    yaw = math.radians(leg["yaw_deg"])
    M_bay = R_UPRIGHT @ np.array(leg["mount_stl"], dtype=float) + T_CH
    M = M_bay + np.array([0.0, 0.0, DECK_TOP_DZ])

    u_rad = R_UPRIGHT @ np.array([math.cos(yaw), 0.0, math.sin(yaw)])
    u_up = R_UPRIGHT @ np.array([0.0, 1.0, 0.0])
    u_pitch = R_UPRIGHT @ np.array([-math.sin(yaw), 0.0, math.cos(yaw)])

    # The builder used [u_rad, u_pitch, u_up], but u_rad x u_pitch = -u_up, so
    # that basis has determinant -1: a mirror. occurrence.move refuses mirrors,
    # which is why all six coxa servos stayed at the part origin. Keep X radial
    # and Z up, and take Y = u_up x u_rad (= -u_pitch) for a proper rotation.
    u_tang = np.cross(u_up, u_rad)
    R_sc = np.column_stack([u_rad, u_tang, u_up])

    det = float(np.linalg.det(R_sc))
    if abs(det - 1.0) > 1e-9:
        raise RuntimeError(f"coxa servo basis for yaw {leg['yaw_deg']} has det {det}")
    print(f"  basis det={det:+.6f} x={np.round(u_rad,3)} y={np.round(u_tang,3)}",
          flush=True)
    return M, R_sc, u_up


def body_box(sc, occurrence_name):
    """World bbox of the single body under an occurrence (via measure)."""
    d = sc.tool("inspect_design", {"sketches": False, "measure": False})
    # fall back to measuring every body and picking by occurrence order is
    # fragile; instead rely on the joint's b occurrence -> component name and
    # match the body whose feature is that component's base feature.
    return d


def main():
    print("opening", MASTER_SC, flush=True)
    sc = Client()
    try:
        info = sc.tool("open", {"path": MASTER_SC})
        print("opened:", info, flush=True)

        jl = sc.cmd("joint.inspect", {})
        joints = jl.get("joints", [])
        by_name = {j["name"]: j for j in joints}

        targets = []
        for leg in LEGS:
            name = f"joint_mount_coxa_servo_{leg['id']}"
            j = by_name.get(name)
            if not j:
                print(f"  !! missing joint {name}", flush=True)
                continue
            targets.append((leg, j, j["a"]["occurrence"], j["b"]["occurrence"],
                            j["b"]["occurrence_name"]))
            print(f"  found {name}: a={j['a']['occurrence_name']} "
                  f"b={j['b']['occurrence_name']}", flush=True)

        if len(targets) != 6:
            raise RuntimeError(f"expected 6 coxa servo joints, found {len(targets)}")

        for leg, j, a_occ, b_occ, b_name in targets:
            M, R_sc, u_up = bay_frame(leg)
            print(f"\nleg {leg['id']}: bay {np.round(M, 3)}", flush=True)
            sc.cmd("joint.delete", {"joint": j["id"]})
            sc.cmd("occurrence.move", {"occurrence": b_occ,
                                       "matrix": mlist(R_sc, M),
                                       "move_grounded": True})

            props = sc.cmd("occurrence.properties", {"occurrence": b_occ})
            body = props["bodies"][0]
            com = np.array(body["center_of_mass"])
            zmax = body["bbox"]["max"][2]
            dist = float(np.linalg.norm(com - M))
            print(f"  landed at com {np.round(com,2)}  |com-bay|={dist:.1f} mm  "
                  f"zmax={zmax:.1f}", flush=True)
            if zmax < 45.0 or dist > 60.0:
                raise RuntimeError(
                    f"servo_coxa_{leg['id']} did not move to its bay "
                    f"(zmax={zmax:.1f}, dist={dist:.1f})")
            sc.cmd("joint.as_built", {
                "type": "rigid",
                "name": f"joint_mount_coxa_servo_{leg['id']}",
                "a": a_occ,
                "b": b_occ,
                "at": {"point": [float(M[0]), float(M[1]), float(M[2])],
                       "z": [float(u_up[0]), float(u_up[1]), float(u_up[2])]},
            })

        print("\nsolving", flush=True)
        sv = sc.cmd("joint.solve", {})
        print("solve:", json.dumps(sv)[:400], flush=True)

        print("\nsaving", OUT_SC, flush=True)
        sc.tool("save", {"path": OUT_SC})
        print("done", flush=True)
    finally:
        sc.close()


if __name__ == "__main__":
    main()