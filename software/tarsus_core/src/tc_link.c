#include "tarsus/tc_link.h"
#include <math.h>
#include <string.h>

static uint16_t crc16(const uint8_t *p, size_t n)       /* CCITT, start 0xffff */
{
    uint16_t c = 0xffff;
    while (n--) {
        c ^= (uint16_t)(*p++ << 8);
        for (int k = 0; k < 8; k++) c = (uint16_t)(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1);
    }
    return c;
}

static void put(uint8_t **p, int v) { *(*p)++ = (uint8_t)v; *(*p)++ = (uint8_t)(v >> 8); }
static int get(const uint8_t *p) { return (int16_t)(p[0] | p[1] << 8); }

size_t tc_link_encode(const struct tc_link_message *m, uint8_t out[TC_LINK_MAX_FRAME])
{
    uint8_t f[TC_LINK_MAX_PAYLOAD + 5] = {m->type, m->seq}, *p = f + 3;
    switch (m->type) {
    case TC_LINK_HELLO: *p++ = (uint8_t)m->u.hello.version; *p++ = (uint8_t)(m->u.hello.version >> 8); *p++ = m->u.hello.answer; break;
    case TC_LINK_OBSTACLE: *p++ = (uint8_t)(m->u.obstacle.seen | m->u.obstacle.clear << 1); *p++ = (uint8_t)m->u.obstacle.mm; *p++ = (uint8_t)(m->u.obstacle.mm >> 8); break;
    case TC_LINK_VISION_STATUS:
        *p++ = (uint8_t)(m->u.status.camera_ok | m->u.status.depth_ok << 1 | m->u.status.network_ok << 2);
        *p++ = m->u.status.camera_fps; *p++ = m->u.status.depth_fps;
        break;
    case TC_LINK_GAS: *p++ = m->u.gas.state; *p++ = (uint8_t)m->u.gas.ppm; *p++ = (uint8_t)(m->u.gas.ppm >> 8); break;
    case TC_LINK_POSTURE:       /* 0.1 mrad and 0.1 mm */
        if (!(fabsf(m->u.posture.rx) < 3.2f && fabsf(m->u.posture.ry) < 3.2f && m->u.posture.height >= 0 && m->u.posture.height < 3.2f)) return 0;
        put(&p, (int)lroundf(m->u.posture.rx * 1e4f)); put(&p, (int)lroundf(m->u.posture.ry * 1e4f)); put(&p, (int)lroundf(m->u.posture.height * 1e4f));
        break;
    default: return 0;
    }
    f[2] = (uint8_t)(p - f - 3);
    uint16_t c = crc16(f, (size_t)(p - f));
    *p++ = (uint8_t)c; *p++ = (uint8_t)(c >> 8);
    size_t n = (size_t)(p - f), code = 0, w = 1;        /* COBS; frames are far shorter than 254 bytes */
    for (size_t i = 0; i < n; i++) {
        if (f[i]) { out[w++] = f[i]; continue; }
        out[code] = (uint8_t)(w - code);
        code = w++;
    }
    out[code] = (uint8_t)(w - code);
    out[w++] = 0;
    return w;
}

static bool unpack(const uint8_t *in, size_t n, struct tc_link_message *m)
{
    uint8_t f[TC_LINK_MAX_FRAME];
    size_t w = 0;
    for (size_t i = 0; i < n;) {
        uint8_t code = in[i++];
        if (code == 0 || i + code - 1 > n) return false;
        for (int k = 1; k < code; k++) f[w++] = in[i++];
        if (i < n) f[w++] = 0;
    }
    if (w < 5 || f[2] != w - 5 || crc16(f, w - 2) != (uint16_t)(f[w - 2] | f[w - 1] << 8)) return false;
    const uint8_t *p = f + 3;
    memset(m, 0, sizeof *m);
    m->type = f[0]; m->seq = f[1];
    if (f[2] != (m->type == TC_LINK_POSTURE ? 6 : 3)) return false;
    switch (m->type) {
    case TC_LINK_HELLO: m->u.hello.version = (uint16_t)(p[0] | p[1] << 8); m->u.hello.answer = p[2] != 0; return true;
    case TC_LINK_OBSTACLE: m->u.obstacle.seen = p[0] & 1; m->u.obstacle.clear = p[0] >> 1 & 1; m->u.obstacle.mm = (uint16_t)(p[1] | p[2] << 8); return true;
    case TC_LINK_VISION_STATUS:
        m->u.status.camera_ok = p[0] & 1; m->u.status.depth_ok = p[0] >> 1 & 1; m->u.status.network_ok = p[0] >> 2 & 1;
        m->u.status.camera_fps = p[1]; m->u.status.depth_fps = p[2];
        return true;
    case TC_LINK_GAS: m->u.gas.state = p[0]; m->u.gas.ppm = (uint16_t)(p[1] | p[2] << 8); return true;
    case TC_LINK_POSTURE: m->u.posture.rx = (float)get(p) * 1e-4f; m->u.posture.ry = (float)get(p + 2) * 1e-4f; m->u.posture.height = (float)get(p + 4) * 1e-4f; return true;
    default: return false;
    }
}

bool tc_link_decode(struct tc_link_decoder *d, uint8_t byte, struct tc_link_message *out)
{
    if (byte) {
        if (d->len < sizeof d->buf) d->buf[d->len++] = byte; else d->overrun = true;
        return false;
    }
    bool ok = !d->overrun && d->len && unpack(d->buf, d->len, out);
    if (ok) d->good++; else if (d->len) d->bad++;
    d->len = 0; d->overrun = false;
    return ok;
}
