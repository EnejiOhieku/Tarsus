#!/usr/bin/env python3
"""Regenerate the link meshes and urdf/cad_properties.xacro from the CAD in cad/.

usage: python3 scripts/build_from_cad.py        (needs numpy only)

Part placement and joint limits come from cad/spider_assembly.sc, part shapes from cad/exports/*.stl, and colours from
each part's own .sc file. A URDF mesh has one colour, so every link gets one mesh per colour. A part whose bodies differ in
colour is exported body by body, as <part>_<body>.stl. The lid and the body shell are meshes of their own, so a viewer can
hide them.
The main board comes from cad/scripts/export_board.py.
Run it after the CAD changes, then regenerate urdf/tarsus.urdf (see the package README section in tarsus_ros).
"""
import json, pathlib, zipfile
import numpy as np

PKG = pathlib.Path(__file__).resolve().parents[1]
CAD = PKG.parents[3] / 'cad'
LEGS = {'fr': 'rf', 'mr': 'rm', 'rr': 'rr', 'fl': 'lf', 'ml': 'lm', 'rl': 'lr'}  # CAD name -> URDF name

# --- Masses. Only the servo masses are published figures; everything marked ASSUMED should be weighed. ---
PETG = 1.27e-3          # g/mm3, solid. ASSUMED 100 % fill, so printed parts are an upper bound
TPU = 1.21e-3           # g/mm3, solid. ASSUMED
MG90S, MG92B = 13.4, 13.8   # g, TowerPro listings
HORN = 0.4              # g, ASSUMED (with its screw)
PIVOT_HW = 1.3          # g, ASSUMED: M3x8 screw and nut in each idler bush
A010 = 8.0              # g, ASSUMED
BATTERY = 120.0         # g, ASSUMED: 2S 2200 mAh
BOARD = 40.0            # g, ASSUMED: assembled main board
WIRING = 18.0           # g, ASSUMED: body screws, nuts, leads, switch, spread over the body
CAMERA = 1.0            # g, ASSUMED: OV2640 module with its flex
ANTENNA = 8.0           # g each, ASSUMED: 108 mm 2.4 GHz stick antenna, bulkhead and lead
MQ4 = 6.0               # g, ASSUMED: gas sensor with its wires
LIGHT = 6.0             # g, ASSUMED: LED on its star board, heat sink and wires
BOXES = [  # name, mass, min corner, max corner (mm, body frame)
    ('main_board', BOARD, (-43, -34, -4), (43, 34, 0)),               # outline from the PCB, placed as in the assembly
    ('wiring', WIRING, (-45, -60, -36.2), (45, 60, 14.4)),
]
PART_MASS = {'mg90s_ref': MG90S, 'mg92b_ref': MG92B, 'horn_ref': HORN, 'a010_ref': A010,
             'camera_ref': CAMERA, 'antenna_ref': ANTENNA, 'battery_ref': BATTERY,
             'mq4_ref': MQ4, 'led_ref': LIGHT}
OPENS = {'lid': 'lid', 'lower_body': 'shell', 'upper_body': 'shell', 'battery_door': 'shell'}    # meshes a viewer can hide
BOARD_COLORS = {'green': (80, 124, 105), 'black': (34, 34, 36), 'grey': (125, 125, 125), 'silver': (205, 203, 190),
                'gold': (220, 182, 120), 'yellow': (255, 206, 129), 'white': (250, 250, 250)}     # main board meshes

LINK_PARTS = {'coxa': ['coxa', 'horn_yaw', 'horn_femur'],
              'femur': ['femur', 'servo_femur', 'servo_knee', 'bush_femur', 'bush_knee'],
              'tibia': ['tibia', 'horn_knee'], 'foot': ['foot']}
FRAME_PART = {'coxa': 'coxa', 'femur': 'femur', 'tibia': 'tibia', 'foot': 'foot'}


def load_stl(path):
    b = path.read_bytes(); n = int.from_bytes(b[80:84], 'little')
    rec = np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')])
    return np.frombuffer(b[84:], rec, n)['v'].astype(float)


def save_stl(path, tris):
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]); L = np.linalg.norm(n, axis=1)
    keep = L > 1e-9; tris, n = tris[keep], n[keep] / L[keep, None]
    out = np.zeros(len(tris), np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    out['n'], out['v'] = n, tris
    path.write_bytes(b'tarsus link mesh, mm'.ljust(80) + len(tris).to_bytes(4, 'little') + out.tobytes())


def part_shapes(part):
    """[(mesh name, colour, triangles)], one entry per colour"""
    looks = json.loads(zipfile.ZipFile(CAD / f'{part}.sc').read('document.json'))['appearances']['bodies']
    colors = {tuple(b['color']) for b in looks.values()}
    if len(colors) == 1: return [(part.replace('_ref', ''), colors.pop(), load_stl(CAD / 'exports' / f'{part}.stl'))]
    return [(name, tuple(b['color']), load_stl(CAD / 'exports' / f'{part}_{name}.stl')) for name, b in looks.items()]



def move(T, p): return p @ T[:3, :3].T + T[:3, 3]


def second_moment(tris):
    """volume, first moment and integral of x x^T of a closed mesh, by signed tetrahedra"""
    v = np.einsum('ij,ij->i', tris[:, 0], np.cross(tris[:, 1], tris[:, 2])) / 6
    s = tris.sum(1)
    return v.sum(), (v[:, None] * s).sum(0) / 4, \
        (np.einsum('n,ni,nj->ij', v, s, s) + np.einsum('n,nki,nkj->ij', v, tris, tris)) / 20


class Body:
    """Accumulates mass (g), first moment (g mm) and second moment (g mm2) about the link frame."""
    def __init__(s): s.m, s.p, s.C = 0.0, np.zeros(3), np.zeros((3, 3))
    def add(s, m, p, C): s.m += m; s.p = s.p + p; s.C = s.C + C
    def mesh(s, tris, mass=None, density=None):
        v, p, C = second_moment(tris); k = density if mass is None else mass / v
        s.add(v * k, p * k, C * k)
    def box(s, m, lo, hi):
        lo, hi = np.array(lo, float), np.array(hi, float); c = (lo + hi) / 2
        s.add(m, m * c, m * (np.outer(c, c) + np.diag((hi - lo) ** 2) / 12))
    def point(s, m, c): s.add(m, m * c, m * np.outer(c, c))
    def result(s):
        c = s.p / s.m; C = s.C - s.m * np.outer(c, c); I = np.trace(C) * np.eye(3) - C
        return s.m * 1e-3, c * 1e-3, I * 1e-9       # kg, m, kg m2


def main():
    doc = json.loads(zipfile.ZipFile(CAD / 'spider_assembly.sc').read('document.json'))
    path = {int(k): v['path'][:-3] for k, v in doc['links'].items()}
    occ = {o['name'].split(':')[0]: (path[o['component']], np.array(o['transform'], float).T) for o in doc['occurrences']}
    shapes = {p: part_shapes(p) for p in {p for p, _ in occ.values()} - {'main_board_ref'}}

    def build(parts, frame):
        inv, b, look = np.linalg.inv(frame), Body(), {}     # look: (colour, lid or shell) -> (part name, triangles)
        for name in parts:
            p, T = occ[name]; T = inv @ T; t = move(T, np.vstack([x for *_, x in shapes[p]]))
            assert np.linalg.det(T[:3, :3]) > 0.999, name
            if p in PART_MASS: b.mesh(t, mass=PART_MASS[p])
            else: b.mesh(t, density=TPU if p == 'foot_cap' else PETG)
            if p == 'idler_bush': b.point(PIVOT_HW, T[:3, 3])
            for n, rgb, x in shapes[p]: look.setdefault((rgb, OPENS.get(p)), (n, []))[1].append(move(T, x))
        return b, look

    vis = PKG / 'meshes' / 'visual'; props, visuals = {}, {}

    def save_look(link, look):
        """first colour goes to <link>_link.stl, the others are named after the first part that has them"""
        visuals[link] = []
        for i, ((rgb, _), (part, tris)) in enumerate(look.items()):
            name = f'{link}_link' + (f'_{part}' if i else ''); save_stl(vis / f'{name}.stl', np.vstack(tris))
            assert name not in [n for n, _ in visuals[link]], name
            visuals[link].append((name, rgb))

    base_parts = ['lower_body', 'upper_body', 'lid', 'battery_door', 'head', 'camera_plate', 'a010_ref', 'camera', 'camera_cover',
                  'antenna_r', 'antenna_l', 'battery', 'mq4', 'light'] + \
        [f'{l}_{k}' for l in LEGS for k in ('servo_yaw', 'bush_yaw')]
    b, look = build(base_parts, np.eye(4))
    for name, rgb in BOARD_COLORS.items():      # looks only, its mass is in BOXES
        look[rgb, 'board'] = (f'main_board_{name}', [move(occ['main_board'][1], load_stl(CAD / 'exports' / f'main_board_ref_{name}.stl'))])
    for _, m, lo, hi in BOXES: b.box(m, lo, hi)
    props['base'] = b.result()
    save_look('base', look)

    ref, hips = None, {}
    for cad, urdf in LEGS.items():
        F = {k: occ[f'{cad}_{v}'][1] for k, v in FRAME_PART.items()}
        rel = [np.linalg.inv(F[a]) @ F[c] for a, c in (('coxa', 'femur'), ('femur', 'tibia'), ('tibia', 'foot'))]
        got = {}
        for link, parts in LINK_PARTS.items():
            b, look = build([f'{cad}_{p}' for p in parts], F[link]); got[link] = b.result()
            if ref is None:
                props[link] = got[link]
                save_look(link, look)
        if ref is None: ref = (rel, got)
        # every leg must be the same leg: one macro describes all six
        assert all(np.allclose(a, c, atol=1e-6) for a, c in zip(rel, ref[0])), cad
        assert all(np.allclose(got[k][1], ref[1][k][1], atol=1e-8) for k in got), cad
        T = F['coxa']; assert abs(T[2, 2] - 1) < 1e-9
        hips[urdf] = (*(T[:3, 3] * 1e-3), np.arctan2(T[1, 0], T[0, 0]))
    for T in ref[0]: assert np.allclose(T[:3, :3], np.eye(3), atol=1e-6)     # zero pose: link axes are parallel

    lim = {}
    for j in doc['assembly']['joints']:
        if j['kind'] == 'revolute': lim.setdefault(j['name'].split('_')[1], set()).add(tuple(j['limits'][0]))
    assert all(len(v) == 1 for v in lim.values())

    f = lambda x: f'{x + 0.0:.6g}' if abs(x) > 1e-9 else '0'
    out = ['<?xml version="1.0"?>',
           '<!-- GENERATED by scripts/build_from_cad.py from cad/spider_assembly.sc. Do not edit: change the script or the CAD. -->',
           '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    for name, T in zip(('femur', 'tibia', 'foot'), ref[0]):
        out.append(f'  <xacro:property name="{name}_origin" value="{" ".join(f(round(x * 1e-3, 7)) for x in T[:3, 3])}"/>')
    for name, k in (('coxa', 'coxa'), ('femur', 'femur'), ('tibia', 'knee')):
        lo, hi = next(iter(lim[k]))
        out += [f'  <xacro:property name="{name}_min" value="{lo:.6f}"/>', f'  <xacro:property name="{name}_max" value="{hi:.6f}"/>']
    for k, (m, c, I) in props.items():
        assert m > 0 and (np.linalg.eigvalsh(I) > 0).all() and np.trace(I) >= 2 * np.linalg.eigvalsh(I)[-1]
        out += [f'  <xacro:macro name="{k}_inertial">', '    <inertial>',
                f'      <origin xyz="{" ".join(f(x) for x in c)}" rpy="0 0 0"/>', f'      <mass value="{m:.5f}"/>',
                '      <inertia ' + ' '.join(f'{n}="{I[i, j]:.6e}"' for n, i, j in
                                             (('ixx', 0, 0), ('ixy', 0, 1), ('ixz', 0, 2), ('iyy', 1, 1), ('iyz', 1, 2), ('izz', 2, 2))) + '/>',
                '    </inertial>', '  </xacro:macro>']
    hexc = lambda rgb: 'cad_%02x%02x%02x' % rgb
    for rgb in dict.fromkeys(c for v in visuals.values() for _, c in v):
        out.append(f'  <material name="{hexc(rgb)}"><color rgba="{" ".join(f"{x / 255:.4f}" for x in rgb)} 1"/></material>')
    for k, v in visuals.items():
        out += [f'  <xacro:macro name="{k}_visuals">'] + [f'    <xacro:mesh_visual file="{n}" material="{hexc(c)}"/>' for n, c in v] + ['  </xacro:macro>']
    out.append('  <xacro:macro name="all_legs">')
    for n, (x, y, z, a) in hips.items():
        out.append(f'    <xacro:tarsus_leg prefix="{n}" xyz="{f(x)} {f(y)} {f(z)}" yaw="{a:.6f}"/>')
    out += ['  </xacro:macro>', '</robot>', '']
    (PKG / 'urdf' / 'cad_properties.xacro').write_text('\n'.join(out))
    for k, (m, c, I) in props.items(): print(f'{k:6s} {m * 1e3:7.1f} g  com mm {np.round(c * 1e3, 1)}')
    print(f'total  {1e3 * (props["base"][0] + 6 * sum(props[k][0] for k in LINK_PARTS)):.0f} g')


if __name__ == '__main__': main()
