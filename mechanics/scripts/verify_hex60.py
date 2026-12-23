"""Verify the 60-degree hexagon rebuild using joint frames only.

`occurrence.properties` returns an empty response on this file, so every
placement is read from the joint frames instead:

  joint_coxa_<leg>   -> the yaw pivot (must sit on the solved chassis bay angle)
  joint_femur_<leg>  -> the hip clevis (femur pitch pivot)
  joint_tibia_<leg>  -> the knee pivot

Expected bay angles come from exports/analysis/frames_chassis_body.json:
0, +-59.1, +-120.9, 180 degrees.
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
BAY_ANGLE = {"rf": -59.1, "rm": 0.0, "rr": 59.1,
             "lf": -120.9, "lm": 180.0, "lr": 120.9}
BAY_R = {"rf": 40.57, "rm": 44.0, "rr": 40.57,
         "lf": 40.57, "lm": 44.0, "lr": 40.57}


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
        r, _, _ = select.select([self.p.stdout], [], [],
                                float(os.environ.get("TARSUS_RPC_TIMEOUT", "1800")))
        if not r:
            raise RuntimeError("timeout")
        raw = self.p.stdout.readline()
        if not raw:
            raise RuntimeError("closed")
        return json.loads(raw)

    def tool(self, n, a):
        res = self._send({"jsonrpc": "2.0", "id": self._n(), "method": "tools/call",
                          "params": {"name": n, "arguments": a}})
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

        hdr = (f"{'leg':>3} {'yaw':>8} {'bay':>8} {'err':>6} "
               f"{'hip r':>7} {'pitch r':>8} {'knee r':>8}")
        print("\n" + hdr)
        print("-" * len(hdr))
        worst = 0.0
        for L in LEGS:
            jc = js[f"joint_coxa_{L}"]["a"]["frame"]["origin"]
            jf = js[f"joint_femur_{L}"]["a"]["frame"]["origin"]
            jt = js[f"joint_tibia_{L}"]["a"]["frame"]["origin"]
            yaw = ang(jc[0], jc[1])
            err = (yaw - BAY_ANGLE[L] + 180) % 360 - 180
            worst = max(worst, abs(err))
            print(f"{L:>3} {yaw:8.2f} {BAY_ANGLE[L]:8.2f} {err:6.2f} "
                  f"{math.hypot(jc[0], jc[1]):7.2f} "
                  f"{math.hypot(jf[0], jf[1]):8.2f} "
                  f"{math.hypot(jt[0], jt[1]):8.2f}", flush=True)
        print(f"\nworst yaw error: {worst:.2f} deg")

        # symmetry: mirror pairs should match in radius and |angle|
        print("\nsymmetry (radius of knee pivot):")
        for a, b in (("rf", "rr"), ("lf", "lr"), ("rm", "lm")):
            ra = math.hypot(*js[f"joint_tibia_{a}"]["a"]["frame"]["origin"][:2])
            rb = math.hypot(*js[f"joint_tibia_{b}"]["a"]["frame"]["origin"][:2])
            print(f"  {a} {ra:.3f}  vs  {b} {rb:.3f}   d={abs(ra-rb):.3f} mm")

        errs = [j for j in js.values() if j.get("errors")]
        print(f"\njoints with errors: {len(errs)}")
    finally:
        c.close()


if __name__ == "__main__":
    main()