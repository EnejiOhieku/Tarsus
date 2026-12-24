#include "tarsus/tc_params.h"
#include <math.h>
#include <string.h>

#define MAX_ARRAY 8

const char *const tc_param_service_names[TC_PARAM_SERVICES] = {"list_parameters", "get_parameters", "get_parameter_types", "describe_parameters", "set_parameters", "set_parameters_atomically"};
const char *const tc_param_service_types[TC_PARAM_SERVICES] = {"ListParameters", "GetParameters", "GetParameterTypes", "DescribeParameters", "SetParameters", "SetParametersAtomically"};

struct value { uint8_t type; bool b; int64_t i; double d; const char *s; size_t n; double a[MAX_ARRAY]; };

int tc_param_find(const struct tc_param_table *t, const char *name, size_t n)
{
    for (int i = 0; i < t->count; i++) if (strlen(t->param[i].name) == n && memcmp(t->param[i].name, name, n) == 0) return i;
    return -1;
}

static float unit(const struct tc_param *p) { return p->unit != 0 ? p->unit : 1; }
static void *place(const struct tc_param_table *t, const struct tc_param *p) { return (uint8_t *)t->config + p->offset; }

/* Single precision, shown without the noise of the conversion: 0.12, not 0.11999999731779099. */
static double tidy(float v)
{
    if (!isfinite(v) || v == 0) return (double)v;
    double scale = pow(10, 6 - floor(log10(fabs((double)v)))), r = round((double)v * scale) / scale;
    return r;
}

static void write_value(struct tc_writer *w, const struct tc_param_table *t, int i)
{
    const struct tc_param *p = i < 0 ? NULL : &t->param[i];
    const void *v = p ? place(t, p) : NULL;
    const uint8_t type = p ? p->type : TC_PARAM_NONE;
    tc_write_u8(w, type);
    tc_write_u8(w, type == TC_PARAM_BOOL ? *(const bool *)v : 0);
    tc_write_u64(w, type == TC_PARAM_INT ? (uint64_t)(int64_t)*(const int32_t *)v : 0);
    tc_write_f64(w, type == TC_PARAM_DOUBLE ? tidy(*(const float *)v / unit(p)) : 0);
    tc_write_str(w, type != TC_PARAM_STRING ? "" : p->choices ? p->choices[*(const int32_t *)v - p->first] : (const char *)v);
    tc_write_u32(w, 0);     /* bytes, bools, ints */
    tc_write_u32(w, 0);
    tc_write_u32(w, 0);
    tc_write_u32(w, type == TC_PARAM_DOUBLE_ARRAY ? p->count : 0);
    for (int k = 0; type == TC_PARAM_DOUBLE_ARRAY && k < p->count; k++) tc_write_f64(w, tidy(((const float *)v)[k] / unit(p)));
    tc_write_u32(w, 0);     /* strings */
}

static struct value read_value(struct tc_reader *r)
{
    struct value v = {0};
    v.type = tc_read_u8(r);
    v.b = tc_read_u8(r) != 0;
    v.i = (int64_t)tc_read_u64(r);
    v.d = tc_read_f64(r);
    v.s = tc_read_str(r, &v.n);
    tc_read_skip(r, tc_read_count(r, 1), 1);        /* bytes */
    tc_read_skip(r, tc_read_count(r, 1), 1);        /* bools */
    uint32_t count = tc_read_count(r, 8);
    for (uint32_t k = 0; k < count; k++) {          /* ints: accepted for a double array */
        int64_t x = (int64_t)tc_read_u64(r);
        if (v.type == 7 && k < MAX_ARRAY) v.a[k] = (double)x;
    }
    if (v.type == 7) v.n = count;
    count = tc_read_count(r, 8);
    for (uint32_t k = 0; k < count; k++) {
        double x = tc_read_f64(r);
        if (v.type == TC_PARAM_DOUBLE_ARRAY && k < MAX_ARRAY) v.a[k] = x;
    }
    if (v.type == TC_PARAM_DOUBLE_ARRAY) v.n = count;
    count = tc_read_count(r, 4);
    for (uint32_t k = 0; k < count && r->ok; k++) { size_t m; tc_read_str(r, &m); }
    if (v.type == 7) v.type = TC_PARAM_DOUBLE_ARRAY;
    return v;
}

static const char *store(struct tc_param_table *t, const struct tc_param *p, const struct value *v)
{
    void *to = place(t, p);
    switch (p->type) {
    case TC_PARAM_BOOL:
        if (v->type != TC_PARAM_BOOL) return "must be true or false";
        *(bool *)to = v->b;
        return NULL;
    case TC_PARAM_INT:
        if (v->type != TC_PARAM_INT) return "must be a whole number";
        if (v->i < (int64_t)p->min || v->i > (int64_t)p->max) return "outside the allowed range";
        *(int32_t *)to = (int32_t)v->i;
        return NULL;
    case TC_PARAM_DOUBLE: {
        double d = v->type == TC_PARAM_INT ? (double)v->i : v->d;       /* "ros2 param set ... 1" sends an integer */
        if (v->type != TC_PARAM_DOUBLE && v->type != TC_PARAM_INT) return "must be a number";
        float f = (float)d;
        if (!(f >= p->min && f <= p->max)) return "outside the allowed range";
        *(float *)to = f * unit(p);
        return NULL;
    }
    case TC_PARAM_DOUBLE_ARRAY: {
        if (v->type != TC_PARAM_DOUBLE_ARRAY || v->n != p->count) return "must be a list of numbers of the right length";
        for (int k = 0; k < p->count; k++) if (!((float)v->a[k] >= p->min && (float)v->a[k] <= p->max)) return "outside the allowed range";
        for (int k = 0; k < p->count; k++) ((float *)to)[k] = (float)v->a[k] * unit(p);
        return NULL;
    }
    case TC_PARAM_STRING:
        if (v->type != TC_PARAM_STRING) return "must be text";
        if (p->choices) {
            for (int k = 0; p->choices[k]; k++) {
                if (strlen(p->choices[k]) == v->n && memcmp(p->choices[k], v->s, v->n) == 0) { *(int32_t *)to = k + p->first; return NULL; }
            }
            return "not one of the choices";
        }
        if (v->n >= p->count) return "too long";
        for (size_t k = 0; k < v->n; k++) if ((unsigned char)v->s[k] < ' ') return "contains control characters";
        memset(to, 0, p->count);
        memcpy(to, v->s, v->n);
        return NULL;
    default:
        return "cannot be set";
    }
}

static const char *set_one(struct tc_param_table *t, struct tc_reader *r)
{
    size_t n;
    const char *name = tc_read_str(r, &n);
    struct value v = read_value(r);
    if (!r->ok) return "broken request";
    int i = tc_param_find(t, name, n);
    return i < 0 ? "no such parameter" : store(t, &t->param[i], &v);
}

static const char *check(struct tc_param_table *t)
{
    const char *why = "not possible with the other settings";
    return !t->check || t->check(t->config, &why) ? NULL : why;
}

static bool set(struct tc_param_table *t, struct tc_reader *r, struct tc_writer *w, bool together)
{
    uint32_t n = tc_read_count(r, 8);
    bool changed = false;
    const char *bad = NULL;
    if (!r->ok) return false;
    if (!together) tc_write_u32(w, n);
    memcpy(t->backup, t->config, t->size);
    for (uint32_t k = 0; k < n && r->ok; k++) {
        const char *why = set_one(t, r);
        if (together) { if (!bad) bad = why; continue; }
        if (!why) why = check(t);
        if (why) memcpy(t->config, t->backup, t->size);
        else { changed |= memcmp(t->config, t->backup, t->size) != 0; memcpy(t->backup, t->config, t->size); }
        tc_write_u8(w, !why);
        tc_write_str(w, why ? why : "");
    }
    if (together) {
        if (!bad) bad = check(t);
        if (bad || !r->ok) memcpy(t->config, t->backup, t->size);
        else changed = memcmp(t->config, t->backup, t->size) != 0;
        tc_write_u8(w, !bad);
        tc_write_str(w, bad ? bad : "");
    }
    return changed;
}

static void describe(struct tc_writer *w, const struct tc_param *p, const char *name, size_t n)
{
    char list[96] = "";
    tc_write_strn(w, name, n);
    tc_write_u8(w, p ? p->type : TC_PARAM_NONE);
    tc_write_str(w, p ? p->text : "");
    for (int k = 0; p && p->choices && p->choices[k]; k++) {
        if (strlen(list) + strlen(p->choices[k]) + 3 > sizeof list) break;
        if (k) strcat(list, ", ");
        strcat(list, p->choices[k]);
    }
    tc_write_str(w, list);
    tc_write_u8(w, 0);      /* not read only */
    tc_write_u8(w, 0);      /* fixed type */
    const bool real = p && (p->type == TC_PARAM_DOUBLE || p->type == TC_PARAM_DOUBLE_ARRAY), whole = p && p->type == TC_PARAM_INT;
    tc_write_u32(w, real);
    if (real) { tc_write_f64(w, tidy(p->min)); tc_write_f64(w, tidy(p->max)); tc_write_f64(w, 0); }
    tc_write_u32(w, whole);
    if (whole) { tc_write_u64(w, (uint64_t)(int64_t)p->min); tc_write_u64(w, (uint64_t)(int64_t)p->max); tc_write_u64(w, 1); }
}

static void list(struct tc_writer *w, const struct tc_param_table *t, struct tc_reader *r)
{
    /* Answers with the names under the asked prefixes. depth is ignored: the tree is two levels deep. */
    struct tc_reader again = *r;
    uint32_t prefixes = tc_read_count(r, 4), hits = 0;
    for (int pass = 0; pass < 2; pass++) {
        if (pass) tc_write_u32(w, hits);
        for (int i = 0; i < t->count; i++) {
            const char *name = t->param[i].name;
            bool in = prefixes == 0;
            *r = again;
            tc_read_count(r, 4);
            for (uint32_t k = 0; k < prefixes; k++) {
                size_t n;
                const char *p = tc_read_str(r, &n);
                in |= r->ok && strncmp(name, p, n) == 0 && (name[n] == 0 || name[n] == '.');
            }
            if (in && pass) tc_write_str(w, name);
            hits += in && !pass;
        }
    }
    tc_write_u32(w, 0);     /* prefixes */
}

size_t tc_param_serve(struct tc_param_table *t, enum tc_param_service s, const uint8_t *req, size_t len, uint8_t *resp, size_t cap, bool *changed)
{
    struct tc_reader r;
    struct tc_writer w;
    bool dirty = false;
    tc_read_begin(&r, req, len);
    tc_write_begin(&w, resp, cap);
    if (s == TC_PARAM_LIST) list(&w, t, &r);
    else if (s == TC_PARAM_SET || s == TC_PARAM_SET_ATOMICALLY) dirty = set(t, &r, &w, s == TC_PARAM_SET_ATOMICALLY);
    else {
        uint32_t n = tc_read_count(&r, 4);
        tc_write_u32(&w, n);
        for (uint32_t k = 0; k < n && r.ok && w.ok; k++) {
            size_t m;
            const char *name = tc_read_str(&r, &m);
            int i = tc_param_find(t, name, m);
            if (s == TC_PARAM_GET) write_value(&w, t, i);
            else if (s == TC_PARAM_GET_TYPES) tc_write_u8(&w, i < 0 ? TC_PARAM_NONE : t->param[i].type);
            else describe(&w, i < 0 ? NULL : &t->param[i], name, m);
        }
    }
    if (changed) *changed = dirty;
    return r.ok ? tc_write_end(&w) : 0;
}

size_t tc_param_export(const struct tc_param_table *t, int i, uint8_t *buf, size_t cap)
{
    struct tc_writer w;
    tc_write_begin(&w, buf, cap);
    tc_write_u32(&w, 1);
    tc_write_str(&w, t->param[i].name);
    write_value(&w, t, i);
    return tc_write_end(&w);
}

bool tc_param_import(struct tc_param_table *t, const uint8_t *buf, size_t len)
{
    uint8_t answer[128];
    size_t n = tc_param_serve(t, TC_PARAM_SET, buf, len, answer, sizeof answer, NULL);
    return n > 8 && answer[8] == 1;
}
