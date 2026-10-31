"""Quick structural check of the promoted master assembly (CLI subprocess)."""
import json
import select
import subprocess
import sys

CLI = "/home/peacemaker/.local/bin/solidcraft-cli"
MASTER = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft/tarsus_master_assembly.sc"


class Client:
    def __init__(self):
        self.p = subprocess.Popen([CLI, "mcp", "--allow-any-path"],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL, text=True)
        self.id = 1
        self._send({"jsonrpc": "2.0", "id": self._n(), "method": "initialize",
                    "params": {"protocolVersion": "2024-11-05", "capabilities": {},
                               "clientInfo": {"name": "chk", "version": "1"}}})

    def _n(self):
        v = self.id
        self.id += 1
        return v

    def _send(self, o):
        self.p.stdin.write(json.dumps(o) + "\n")
        self.p.stdin.flush()
        r, _, _ = select.select([self.p.stdout], [], [], 900)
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


def main():
    c = Client()
    try:
        o = c.tool("open", {"path": MASTER})
        print("OPEN", json.dumps(o))
        d = c.tool("inspect_design", {"sketches": False, "measure": False, "joints": True})
        js = d.get("joints") or []
        errs = sum(len(j.get("errors") or []) for j in js)
        print(f"bodies={len(d.get('bodies') or [])} joints={len(js)} joint_errors={errs}")
        for j in js:
            if j["name"].startswith("joint_mount_coxa_servo_"):
                f = j.get("b") or {}
                origin = (f.get("frame") or {}).get("origin")
                print(" ", j["name"],
                      "origin", [round(v, 1) for v in origin] if origin else origin)
    finally:
        c.close()


if __name__ == "__main__":
    main()