"""Verify the coxa-servo fix: world placement per occurrence + fresh renders."""
import json
import os
import select
import subprocess

CLI = "/home/peacemaker/.local/bin/solidcraft-cli"
SC_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft"
FIXED = os.path.join(SC_DIR, "tarsus_master_assembly.sc")
ORIG = os.path.join(SC_DIR, "tarsus_master_assembly_before_coxa_fix.sc")
LEGS = ["rf", "rm", "rr", "lf", "lm", "lr"]


class C:
    def __init__(self):
        self.p = subprocess.Popen([CLI, "mcp", "--allow-any-path"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, text=True)
        self.i = 1
        self.send({"jsonrpc": "2.0", "id": self.n(), "method": "initialize",
                   "params": {"protocolVersion": "2024-11-05", "capabilities": {},
                              "clientInfo": {"name": "verify", "version": "1"}}})

    def n(self):
        v = self.i
        self.i += 1
        return v

    def send(self, o):
        self.p.stdin.write(json.dumps(o) + "\n")
        self.p.stdin.flush()
        r, _, _ = select.select([self.p.stdout], [], [], 1200)
        if not r:
            raise RuntimeError("timeout")
        raw = self.p.stdout.readline()
        if not raw:
            raise RuntimeError("closed")
        return json.loads(raw)

    def tool(self, name, args):
        res = self.send({"jsonrpc": "2.0", "id": self.n(), "method": "tools/call",
                         "params": {"name": name, "arguments": args}})
        if "error" in res:
            raise RuntimeError(f"{name}: {res['error']}")
        c = res.get("result", {}).get("content", [])
        if c:
            t = c[0].get("text", "")
            try:
                return json.loads(t)
            except Exception:
                return t
        return res.get("result", {})

    def cmd(self, command, params):
        return self.tool("execute", {"command": command, "params": params})


def report(sc, label):
    d = sc.tool("inspect_design", {"sketches": False, "measure": False})
    joints = d.get("joints") or []
    names = {j["name"]: j for j in joints}
    print(f"\n== {label} ==", flush=True)
    for L in LEGS:
        j = names.get(f"joint_mount_coxa_servo_{L}")
        if not j:
            print(f"  {L}: joint missing", flush=True)
            continue
        occ = j["b"]["occurrence"]
        p = sc.cmd("occurrence.properties", {"occurrence": occ})
        try:
            com = [round(v, 2) for v in p["center_of_mass"]]
            vol = round(float(p["volume"]), 1)
            bb = p.get("bbox") or {}
            z = [round(bb["min"][2], 2), round(bb["max"][2], 2)] if bb else None
        except Exception:
            com, vol, z = p, None, None
        print(f"  {L:>2} occ={occ:<4} com={com} vol={vol} z={z}", flush=True)


def main():
    sc = C()
    sc.tool("open", {"path": ORIG})
    report(sc, "ORIGINAL tarsus_master_assembly.sc")
    sc.tool("open", {"path": FIXED})
    report(sc, "FIXED tarsus_master_assembly.sc")
    for view in ("iso", "top", "front"):
        out = f"/tmp/opencode/fixed_{view}.png"
        subprocess.run([CLI, "snapshot", FIXED, "--out", out, "--view", view,
                        "--width", "1400", "--height", "1000"], check=False)
        print("rendered", out, flush=True)


if __name__ == "__main__":
    main()