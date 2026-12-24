#include "tarsus/tc_cdr.h"
#include <string.h>

#define HEAD 4      /* encapsulation; alignment counts from after it */

static uint8_t *room(struct tc_writer *w, size_t n, size_t align)
{
    size_t pad = (align - (w->len - HEAD) % align) % align;
    if (!w->ok || pad + n > w->cap - w->len) { w->ok = false; return NULL; }
    memset(w->buf + w->len, 0, pad);
    uint8_t *p = w->buf + w->len + pad;
    w->len += pad + n;
    return p;
}

void tc_write_begin(struct tc_writer *w, uint8_t *buf, size_t cap)
{
    *w = (struct tc_writer){buf, cap, HEAD, cap >= HEAD};
    if (w->ok) { buf[0] = 0; buf[1] = 1; buf[2] = 0; buf[3] = 0; }
}

static void put(struct tc_writer *w, uint64_t v, size_t n)
{
    uint8_t *p = room(w, n, n);
    for (size_t i = 0; p && i < n; i++) p[i] = (uint8_t)(v >> (8 * i));
}

void tc_write_u8(struct tc_writer *w, uint8_t v) { put(w, v, 1); }
void tc_write_u16(struct tc_writer *w, uint16_t v) { put(w, v, 2); }
void tc_write_u32(struct tc_writer *w, uint32_t v) { put(w, v, 4); }
void tc_write_u64(struct tc_writer *w, uint64_t v) { put(w, v, 8); }
void tc_write_f32(struct tc_writer *w, float v) { uint32_t u; memcpy(&u, &v, 4); put(w, u, 4); }
void tc_write_f64(struct tc_writer *w, double v) { uint64_t u; memcpy(&u, &v, 8); put(w, u, 8); }
void tc_write_str(struct tc_writer *w, const char *s) { tc_write_strn(w, s, strlen(s)); }

void tc_write_strn(struct tc_writer *w, const char *s, size_t n)
{
    tc_write_u32(w, (uint32_t)n + 1);
    uint8_t *p = room(w, n + 1, 1);
    if (p) { memcpy(p, s, n); p[n] = 0; }
}

size_t tc_write_end(const struct tc_writer *w) { return w->ok ? w->len : 0; }

void tc_read_begin(struct tc_reader *r, const uint8_t *buf, size_t len)
{
    /* plain CDR, little-endian; options are ignored */
    *r = (struct tc_reader){buf, len, HEAD, len >= HEAD && buf[0] == 0 && buf[1] == 1};
}

static const uint8_t *take(struct tc_reader *r, size_t n, size_t align)
{
    if (!r->ok) return NULL;
    size_t pad = (align - (r->len - HEAD) % align) % align, left = r->cap - r->len;
    if (pad > left || n > left - pad) { r->ok = false; return NULL; }
    const uint8_t *p = r->buf + r->len + pad;
    r->len += pad + n;
    return p;
}

static uint64_t get(struct tc_reader *r, size_t n)
{
    const uint8_t *p = take(r, n, n);
    uint64_t v = 0;
    for (size_t i = 0; p && i < n; i++) v |= (uint64_t)p[i] << (8 * i);
    return v;
}

uint8_t tc_read_u8(struct tc_reader *r) { return (uint8_t)get(r, 1); }
uint32_t tc_read_u32(struct tc_reader *r) { return (uint32_t)get(r, 4); }
uint64_t tc_read_u64(struct tc_reader *r) { return get(r, 8); }
float tc_read_f32(struct tc_reader *r) { uint32_t u = (uint32_t)get(r, 4); float v; memcpy(&v, &u, 4); return v; }
double tc_read_f64(struct tc_reader *r) { uint64_t u = get(r, 8); double v; memcpy(&v, &u, 8); return v; }

const char *tc_read_str(struct tc_reader *r, size_t *n)
{
    uint32_t len = tc_read_u32(r);
    const char *p = (const char *)take(r, len, 1);
    *n = 0;
    if (!p) return "";
    if (len && p[len - 1] == 0) len--;
    *n = len;
    return p;
}

uint32_t tc_read_count(struct tc_reader *r, size_t element)
{
    uint32_t n = tc_read_u32(r);
    if (!r->ok || n > (r->cap - r->len) / element) { r->ok = false; return 0; }
    return n;
}

void tc_read_skip(struct tc_reader *r, size_t n, size_t align) { take(r, n, align); }
