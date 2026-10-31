"""Verify the 60-degree hexagon rebuild.

For each leg it reports:
  * the yaw pivot angle of `joint_coxa_<leg>` (should be 0, +-60, +-120, 180)
  * the coxa servo's world COM and whether it sits inside its chassis bay
  * the foot position / ground clearance
  * the tibia link's world bbox, to confirm the knee frame is no longer offset
"""

import json
import math
import os
import select
import subprocess

CLI = "/home/peacemaker/.local/bin/solidcraft-cli"
SC = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft"
TARGET = os.environ.get("TARSUS_CHECK", os.path.join(SC, "tarsus_hex60_rebuild.sc"))
LEGS = ["rf", "rm", "rr", "lf", "lm", "lr"]
BAYS = {  # world horizontal bay centre, from frames_chassis_body.json
    "rf": (20.81, -34.83), "rm": (44.0, 0.0), "rr": (20.81, 34.83),
    "lf": (-20.81, -34.83), "lm": (-44.0, 0.0), "lr": (-20.81, 34.83),
}


class C:
    def __init__(self):
        self.p = subprocess.Popen([CLI, "mcp", "--allow-any-path"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True)
        self.i = 1
        self._send({"jsonrpc": "2.0", "id": self._n(), "method": "initialize",
                    "params": {"protocolVersion": "2024-11-05", "capabilities": {},
                               "clientInfo": {"name": "v60", "version": "1"}}})

    def _n(self):
        v = self.i
        self.i += 1
        return v

    def _send(self, o):
        self.p.stdin.write(json.dumps(o) + "\n")
        self.p.stdin.flush()
        r, _, _ = select.select([self.p.stdout], [], [], 1800)
        if not r:
            raise RuntimeError("timeout")
        raw = self.p.stdout.readline()
        if not raw:
            raise RuntimeError("closed")
        return json.loads(raw)

    def tool(self, name, args):
        res = self._send({"jsonrpc": "2.0", "id": self._n(), "method": "tools/call",
                          "params": {"name": name, "arguments": args}})
        c = res.get("result", {}).get("content", [])
        t = c[0].get("text", "") if c else ""
        try:
            return json.loads(t)
        except Exception:
            return t

    def close(self):
        try:
            self.p.terminate()
            self.p.wait(timeout=5)
        except Exception:
            pass


def ang(x, y):
    return math.degrees(math.atan2(y, x))


def main():
    c = C()
    try:
        print("open", TARGET, flush=True)
        print(c.tool("open", {"path": TARGET}), flush=True)
        d = c.tool("inspect_design", {"sketches": False, "measure": False,
                                      "joints": True})
        js = {j["name"]: j for j in (d.get("joints") or [])}
        print(f"bodies={len(d.get('bodies') or [])} joints={len(js)}", flush=True)

        print(f"\n{'leg':>3} {'coxa yaw':>9} {'expect':>8} {'err':>6} "
              f"{'servo r':>8} {'bay r':>7} {'dr':>5} {'zmin':>7} {'zmax':>7}")
        for L in LEGS:
            j = js.get(f"joint_coxa_{L}")
            if not j:
                print(f"{L:>3}  joint missing")
                continue
            o = j["a"]["frame"]["origin"]
            yaw = ang(o[0], o[1])
            b = BAYS[L]
            expect = ang(b[0], b[1])
            err = (yaw - expect + 180) % 360 - 180

            sj = js.get(f"joint_mount_coxa_servo_{L}")
            occ = sj["b"]["occurrence"]
            pr = c.tool("occurrence.properties", {"occurrence": occ})
            body = pr["bodies"][0]
            com = body["center_of_mass"]
            sr = math.hypot(com[0], com[1])
            br = math.hypot(*b)
            bb = body["bbox"]
            print(f"{L:>3} {yaw:9.2f} {expect:8.2f} {err:6.2f} "
                  f"{sr:8.2f} {br:7.2f} {sr-br:5.2f} "
                  f"{bb['min'][2]:7.2f} {bb['max'][2]:7.2f}", flush=True)

        # feet
        print("\nfeet (lowest body per leg):")
        for L in LEGS:
            occ = js[f"joint_tibia_{L}"]["b"]["occurrence"]
            pr = c.tool("occurrence.properties", {"occurrence": occ})
            t = pr["total"]
            print(f"  {L:>3} bbox Z [{t['bbox']['min'][2]:7.2f}, "
                  f"{t['bbox']['max'][2]:7.2f}]  com "
                  f"{[round(v, 2) for v in t['center_of_mass']]}", flush=True)
    finally:
        c.close()


if __name__ == "__main__":
    main()