"""Exact collision check of cad/leg_assembly.sc through joint travel (SolidCraft 0.25.1 CLI, headless).

usage: check_leg.py CLI joint from to step [held_joint=value ...]
Prints one line per pose: overlaps, and the smallest gap between parts that move relative to each other.
"""
import json, pathlib, subprocess, sys
CAD = pathlib.Path(__file__).resolve().parents[1]
YAW = ['mg90s', 'idler_bush']                                   # stays with the body
COXA = ['coxa', 'horn', 'horn (2)']
FEMUR = ['femur', 'mg92b', 'mg90s (2)', 'idler_bush (2)', 'idler_bush (3)']  # mg92b lifts the femur, mg90s (2) drives the knee
TIBIA = ['tibia', 'horn (3)', 'foot_cap']
MOVING = {'coxa_yaw': COXA + FEMUR + TIBIA, 'femur_pitch': FEMUR + TIBIA, 'knee_pitch': TIBIA}

def main(cli, joint, a, b, step, *held):
    p = subprocess.Popen([cli, 'mcp', '--headless', '--allow-path', str(CAD)], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    n = 0
    def rpc(method, params):
        nonlocal n; n += 1
        p.stdin.write(json.dumps({'jsonrpc': '2.0', 'id': n, 'method': method, 'params': params}) + '\n'); p.stdin.flush()
        while True:
            m = json.loads(p.stdout.readline())
            if m.get('id') == n: return m
    def tool(name, **args):
        r = rpc('tools/call', {'name': name, 'arguments': args})['result']; t = r['content'][0]['text']
        if r.get('isError'): raise SystemExit(t)
        return json.loads(t)
    run = lambda c, **k: tool('execute', command=c, params=k)
    rpc('initialize', {'protocolVersion': '2025-03-26', 'capabilities': {}, 'clientInfo': {'name': 'check', 'version': '1'}})
    tool('open', path=str(CAD / 'leg_assembly.sc'))
    for h in held:
        k, v = h.split('='); run('joint.drive', joint=k, value=float(v))
    moving = MOVING[joint]; still = [x for x in YAW + COXA + FEMUR + TIBIA if x not in moving]
    v, b, step = float(a), float(b), float(step); bad = 0
    while (v <= b + 1e-9) if step > 0 else (v >= b - 1e-9):
        got = run('joint.drive', joint=joint, value=v)['values'][0]['value']
        assert abs(got - v) < 1e-6, (got, v)
        q = run('inspect.clearance', bodies=moving, against=still, clearance=3)
        o = [(x['a'], x['b'], round(x['volume_mm3'], 2)) for x in q['overlaps']]
        # joint-stack contacts (horn, spline, bush, pivot arm) are always close: report the rest
        near = min(((round(x['distance_mm'], 2), x['a'], x['b']) for x in q['near'] if x['distance_mm'] > 0.45), default=None)
        assert not q['unchecked'], q['unchecked']
        bad += bool(o); print(f'{joint} {v:+.0f} {" ".join(held)} overlaps={o} nearest={near}', flush=True); v += step
    print('RESULT', joint, a, sys.argv[4], *held, 'CLEAR' if not bad else f'{bad} poses overlap'); p.kill()
main(*sys.argv[1:])
