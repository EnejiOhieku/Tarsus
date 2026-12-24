#!/usr/bin/env python3
"""Export the main board with its components as light, coloured meshes for the URDF and the MuJoCo model.

usage: python3 cad/scripts/export_board.py [board.glb]      (needs kicad-cli, unless given a GLB, and numpy)
Writes cad/exports/main_board_ref_<colour>.stl in the frame of main_board_ref.sc. Run it when the board changes.
"""
import json, pathlib, subprocess, sys, tempfile
import numpy as np

CAD = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CAD.parent / 'software/tarsus_ros/src/tarsus_description/scripts'))
from build_from_cad import BOARD_COLORS, save_stl

PCB = CAD.parent / 'electronics/tarsus_main_board/tarsus_main_board.kicad_pcb'
GRID = 0.12     # mm, vertices closer than this are merged: far fewer triangles, same look at robot scale


def quat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_glb(path):
    """yields (linear rgb or None, triangles in metres, Y up) for every placed primitive"""
    b = path.read_bytes(); n = int.from_bytes(b[12:16], 'little'); g = json.loads(b[20:20 + n]); data = b[28 + n:]
    size = {'SCALAR': 1, 'VEC3': 3}; kind = {5121: '<u1', 5123: '<u2', 5125: '<u4', 5126: '<f4'}
    def array(i):
        a = g['accessors'][i]; v = g['bufferViews'][a['bufferView']]; t = np.dtype(kind[a['componentType']]); k = size[a['type']]
        at = v.get('byteOffset', 0) + a.get('byteOffset', 0); step = v.get('byteStride', 0) or t.itemsize * k
        return np.ndarray((a['count'], k), t, data, at, (step, t.itemsize))
    def walk(i, T):
        d = g['nodes'][i]; M = np.eye(4)
        if 'matrix' in d: M = np.array(d['matrix'], float).reshape(4, 4).T
        else:
            M[:3, :3] = quat(d.get('rotation', [0, 0, 0, 1])) * np.array(d.get('scale', [1, 1, 1])); M[:3, 3] = d.get('translation', [0, 0, 0])
        T = T @ M
        for p in g['meshes'][d['mesh']]['primitives'] if 'mesh' in d else ():
            assert p.get('mode', 4) == 4
            v = array(p['attributes']['POSITION']).astype(float) @ T[:3, :3].T + T[:3, 3]
            m = g['materials'][p['material']]['pbrMetallicRoughness'].get('baseColorFactor') if 'material' in p else None
            yield m and m[:3], v[array(p['indices'])[:, 0].astype(int).reshape(-1, 3)]
        for c in d.get('children', ()): yield from walk(c, T)
    for i in g['scenes'][g.get('scene', 0)]['nodes']: yield from walk(i, np.eye(4))


def main(glb):
    names, palette = list(BOARD_COLORS), np.array(list(BOARD_COLORS.values()), float); out = {n: [] for n in names}
    for rgb, t in read_glb(glb):
        c = np.array(BOARD_COLORS['silver'], float) if rgb is None else 255 * np.clip(rgb, 0, 1) ** (1 / 2.2)
        t = np.stack([t[..., 0], -t[..., 2], t[..., 1]], -1) * 1e3       # Y up metres to Z up millimetres
        out[names[np.linalg.norm(palette - c, axis=1).argmin()]].append(t)
    every = np.vstack([t for v in out.values() for t in v]).reshape(-1, 3); lo, hi = every.min(0), every.max(0)
    print('extent', lo.round(2), hi.round(2))
    assert np.allclose([lo[0], lo[1], hi[0], hi[1]], [0, -68, 86, 0], atol=0.3), 'board outline moved: check its placement in the CAD'
    for n, v in out.items():
        path = CAD / 'exports' / f'main_board_ref_{n}.stl'
        if not v: path.unlink(missing_ok=True); continue
        k = np.round(np.vstack(v) / GRID).astype(int)
        k = k[(k[:, 0] != k[:, 1]).any(1) & (k[:, 1] != k[:, 2]).any(1) & (k[:, 2] != k[:, 0]).any(1)]
        s = np.sort(k @ np.array([1 << 40, 1 << 20, 1]), axis=1); k = k[np.unique(s, axis=0, return_index=True)[1]]     # drop repeats
        save_stl(path, k * GRID); print(f'{n:7s} {sum(map(len, v)):7d} -> {len(k)} triangles')


if __name__ == '__main__':
    if len(sys.argv) > 1: main(pathlib.Path(sys.argv[1]))
    else:
        with tempfile.TemporaryDirectory() as d:
            glb = pathlib.Path(d) / 'board.glb'
            subprocess.run(['kicad-cli', 'pcb', 'export', 'glb', '--subst-models', '--no-dnp', '-f', '-o', str(glb), str(PCB)],
                           check=True, stdout=subprocess.DEVNULL)
            main(glb)
