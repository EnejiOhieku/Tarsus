"""UART link, depth sensor packets, parameters. Garbage must never crash them or stick."""
import random, struct
import pytest
from tarsus_core import C, ffi


def link(t, **kw):
    m = ffi.new('struct tc_link_message *', dict(type=t, seq=7))
    for k, v in kw.items(): setattr(getattr(m.u, {1: 'hello', 2: 'obstacle', 3: 'status', 4: 'gas', 5: 'posture'}[t]), k, v)
    b = ffi.new('uint8_t[]', 39); n = C.tc_link_encode(m, b); return bytes(b[0:n])


def decode(d, data):
    out = []; m = ffi.new('struct tc_link_message *')
    for x in data:
        if C.tc_link_decode(d, x, m): out.append((m.type, m.u.obstacle.seen, m.u.obstacle.clear, m.u.obstacle.mm) if m.type == 2 else (m.type, *(round(v, 4) for v in (m.u.posture.rx, m.u.posture.ry, m.u.posture.height))) if m.type == 5 else (m.type, m.u.hello.version) if m.type == 1 else (m.type, m.u.gas.state, m.u.gas.ppm) if m.type == 4 else (m.type, m.u.status.camera_ok, m.u.status.depth_ok, m.u.status.network_ok, m.u.status.camera_fps, m.u.status.depth_fps))
    return out


def test_link_round_trip_and_recovery():
    d = ffi.new('struct tc_link_decoder *'); rng = random.Random(1)
    a, b, h = link(2, seen=True, mm=300), link(3, camera_ok=True, network_ok=True, camera_fps=12, depth_fps=15), link(1, version=1); g = link(4, state=3, ppm=9999)
    assert decode(d, a + b + h + g) == [(2, True, False, 300), (3, True, False, True, 12, 15), (1, 1), (4, 3, 9999)]
    boot = b'ESP-ROM:esp32s3-20210327\r\nBuild:Mar 27 2021\r\n' * 5
    assert decode(d, boot + b'\0' + a) == [(2, True, False, 300)] and decode(d, boot + a + a) == [(2, True, False, 300)]
    for i in range(len(a) - 1):                 # every single-bit error is caught
        for k in range(8): e = bytearray(a); e[i] ^= 1 << k; assert (2, True, False, 300) not in decode(d, bytes(e) + b'\0')
    decode(d, rng.randbytes(200000))
    decode(d, b'\0'); assert decode(d, a) == [(2, True, False, 300)]


def test_link_carries_the_posture():
    d = ffi.new('struct tc_link_decoder *')
    for rx, ry, height in ((.1234, -.0567, .0662), (-3.1, 3.1, 0), (0, 0, .2)): assert decode(d, link(5, rx=rx, ry=ry, height=height)) == [(5, pytest.approx(rx), pytest.approx(ry), pytest.approx(height))]
    for bad in (dict(rx=float('nan')), dict(ry=float('inf')), dict(height=float('nan')), dict(rx=9.), dict(height=-.1), dict(height=8.)): assert link(5, **{**dict(rx=0, ry=0, height=.07), **bad}) == b'', bad
    assert decode(d, link(2, clear=True)) == [(2, False, True, 0)] and decode(d, link(2, seen=True, mm=9)) == [(2, True, False, 9)]
    for t, n in ((2, 6), (5, 3)):               # the right checksum but the wrong length for its kind
        f = bytes([t, 1, n]) + bytes(range(1, n + 1)); c = 0xffff
        for x in f:
            c ^= x << 8
            for _ in range(8): c = (c << 1 ^ 0x1021 if c & 0x8000 else c << 1) & 0xffff
        f += c.to_bytes(2, 'little'); assert 0 not in f and decode(d, bytes([len(f) + 1]) + f + b'\0') == []


def packet(px, rows=100, cols=100):
    b = bytes([0, 255]) + struct.pack('<H', len(px) + 16) + bytes([255, 0, 30, 30, 0, 0, 0, 0, 0, 0, rows, cols]) + struct.pack('<H', 5) + b'\1\xff' + px
    return b + bytes([sum(b) & 255, 0xdd])


def feed(a, data, chunk):
    out = []; f, used = ffi.new('struct tc_a010_frame *'), ffi.new('size_t *')
    for i in range(0, len(data), chunk):
        part = data[i:i + chunk]
        while part:
            if C.tc_a010_feed(a, part, len(part), used, f): out.append(bytes(ffi.buffer(f.pixels, f.rows * f.cols)))
            part = part[used[0]:]
    return out


@pytest.mark.parametrize('chunk', [1, 7, 120, 4096, 99999])
def test_depth_packets(chunk):
    rng = random.Random(2); buf = ffi.new('uint8_t[]', 10022); a = ffi.new('struct tc_a010 *', dict(buf=buf))
    p = [rng.randbytes(10000), bytes(10000), bytes([0, 255]) * 5000]; q = rng.randbytes(2500); s = [packet(x) for x in p]
    assert feed(a, b''.join(s) + packet(q, 50, 50), chunk) == p + [q]
    assert feed(a, b'OK\r\n' + s[0][:3000] + s[1] + s[0], chunk)[-1] == p[0]              # cut off, then good again
    broken = bytearray(s[0]); broken[5000] ^= 1; assert feed(a, bytes(broken) + s[2] + s[0], chunk)[-1] == p[0]
    n = 60000 if chunk > 7 else 6000
    feed(a, rng.randbytes(n) + b'\0\xff\0\0' * 500 + b'\0\xff\x20\x27' * 500, chunk); assert feed(a, s[0] * 3, chunk)[-1] == p[0]


class Params:
    def __init__(s, which='main'):
        T = f'struct tc_{which}_config *'; s.c, s.b, s.t = ffi.new(T), ffi.new(T), ffi.new('struct tc_param_table *'); getattr(C, f'tc_{which}_config_init')(s.t, s.c, s.b)
        s.names = [ffi.string(s.t.param[i].name).decode() for i in range(s.t.count)]

    def serve(s, kind, req, cap=16384):
        out, ch = ffi.new('uint8_t[]', cap), ffi.new('bool *'); n = C.tc_param_serve(s.t, kind, req, len(req), out, cap, ch); s.changed = ch[0]; return bytes(out[0:n])


def test_defaults_are_legal_and_storage_round_trips():
    for which in ('main', 'vision'):
        p, q = Params(which), Params(which); why = ffi.new('char const **'); assert p.t.check(p.c, why) and len(set(p.names)) == len(p.names)
        if which == 'main': p.c.robot.gait_type = C.TC_GAIT_CUSTOM; p.c.robot.max_forward = .1; p.c.robot.level.max_tilt = .1; p.c.net.router = b'10.0.0.2:7447'
        else: p.c.depth_fps = 9; p.c.camera_on = False
        def export(x, i): b = ffi.new('uint8_t[]', 256); return bytes(b[0:C.tc_param_export(x.t, i, b, 256)])
        assert any(export(p, i) != export(q, i) for i in range(p.t.count))
        for i, name in enumerate(p.names):
            e = export(p, i); assert e and C.tc_param_import(q.t, e, len(e)), name
            assert not C.tc_param_import(q.t, e, len(e) - 5)
        for i, name in enumerate(p.names): assert export(p, i) == export(q, i), name


def test_random_bytes_never_crash_decoders():
    rng = random.Random(3); p = Params(); before = bytes(ffi.buffer(p.c)); c = ffi.new('struct tc_command *')
    for k in range(20000):
        n = rng.choice([0, 1, 3, 4, 5, 20, 60, 120, 300]); d = bytes([0, 1, 0, 0])[:n] + bytes(rng.choice([0, 1, 2, 3, 8, 255, rng.randrange(256)]) for _ in range(max(0, n - 4)))
        p.serve(k % 6, d, rng.choice([0, 3, 40, 4096])); C.tc_msg_read_twist(d, len(d), c); C.tc_msg_read_body_command(d, len(d), c)
    assert bytes(ffi.buffer(p.c)) == before
