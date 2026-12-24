#include "tarsus/tc_a010.h"
#include <string.h>

/* After a bad packet, look for the next possible start inside what was already received. */
static void resync(struct tc_a010 *a)
{
    a->bad++;
    for (size_t i = 1; i < a->len; i++) {
        if (a->buf[i] == 0x00 && (i + 1 == a->len || a->buf[i + 1] == 0xff)) {
            a->len -= i;
            memmove(a->buf, a->buf + i, a->len);
            return;
        }
    }
    a->len = 0;
}

/* Total packet size, 0 if the header is impossible. Needs 20 bytes. */
static size_t packet_size(const uint8_t *b)
{
    size_t length = (size_t)(b[2] | b[3] << 8), rows = b[14], cols = b[15];
    if (length < 16 || length - 16 > TC_A010_MAX_PIXELS || rows == 0 || rows * cols != length - 16) return 0;
    return length + 4 + 2;
}

bool tc_a010_feed(struct tc_a010 *a, const uint8_t *data, size_t n, size_t *used, struct tc_a010_frame *out)
{
    *used = 0;
    for (;;) {
        size_t need = 2;
        if (a->len >= 1 && a->buf[0] != 0x00) { resync(a); a->bad--; continue; }
        if (a->len >= 2) {
            if (a->buf[1] != 0xff) { resync(a); a->bad--; continue; }
            need = TC_A010_HEAD;
        }
        if (a->len >= TC_A010_HEAD) {
            need = packet_size(a->buf);
            if (!need) { resync(a); continue; }
        }
        if (a->len >= need && need > TC_A010_HEAD) {
            uint8_t sum = 0;
            for (size_t i = 0; i < need - 2; i++) sum = (uint8_t)(sum + a->buf[i]);
            if (sum != a->buf[need - 2] || a->buf[need - 1] != 0xdd) { resync(a); continue; }
            *out = (struct tc_a010_frame){a->buf + TC_A010_HEAD, a->buf[14], a->buf[15], (uint16_t)(a->buf[16] | a->buf[17] << 8), a->buf[12]};
            a->good++;
            a->len = 0;
            return true;
        }
        size_t take = need - a->len;
        if (take > n - *used) take = n - *used;
        if (take == 0) return false;
        memcpy(a->buf + a->len, data + *used, take);
        a->len += take;
        *used += take;
    }
}

/* The front legs swing into the picture when the robot turns: at most 99 mm away, and never in the middle fifth
 * (SIMULATED, all gaits, body heights 50 to 100 mm). So closer than this, only the middle counts. */
#define LEG_MM 120
#define LEG_FREE_LEFT 40
#define LEG_FREE_RIGHT 58

bool tc_a010_nearest(const struct tc_a010_frame *f, const struct tc_region *r, int unit_mm, uint16_t *mm)
{
    uint16_t count[256] = {0};
    const int top = f->rows * r->top / 100, bottom = f->rows * r->bottom / 100, left = f->cols * r->left / 100, right = f->cols * r->right / 100;
    int need = r->min_pixels * f->rows * f->cols / TC_A010_MAX_PIXELS, seen = 0;
    if (need < 1) need = 1;
    for (int y = top; y < bottom; y++) for (int x = left; x < right; x++) {
        const uint8_t p = f->pixels[y * f->cols + x];
        const bool middle = x * 100 >= f->cols * LEG_FREE_LEFT && x * 100 < f->cols * LEG_FREE_RIGHT;
        if (middle || p * unit_mm >= LEG_MM) count[p]++;
    }
    for (int v = 1; v < 255; v++) {
        /* pixels within 8 steps of each other agree */
        seen += count[v];
        if (v > 8) seen -= count[v - 8];
        if (seen < need) continue;
        int near = v > 8 ? v - 7 : 1;       /* the closest pixel of the group */
        while (!count[near]) near++;
        *mm = (uint16_t)(near * unit_mm);
        return true;
    }
    return false;
}

int tc_a010_baud_code(int32_t baud)
{
    static const int32_t b[] = {9600, 57600, 115200, 230400, 460800, 921600, 1000000, 2000000, 3000000};
    for (int i = 0; i < 9; i++) if (b[i] == baud) return i;
    return -1;
}
