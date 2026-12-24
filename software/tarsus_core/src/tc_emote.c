#include "tarsus/tc_emote.h"
#include <math.h>
#include <string.h>

#define BEAT 0.5f       /* s, 120 beats a minute */
#define MM 0.001f
#define TAU (2 * TC_PI)

enum { RF, RM, RR, LF, LM, LR };
static const uint8_t clockwise[TC_LEGS] = {RF, RM, RR, LR, LM, LF};
static bool first_tripod(int leg) { return leg == RF || leg == RR || leg == LM; }

static float smooth(float x) { x = tc_clamp(x, 0, 1); return x * x * (3 - 2 * x); }
/* 0, up to 1, and back to 0 */
static float hold(float t, float start, float end, float ramp) { return smooth((t - start) / ramp) * smooth((end - t) / ramp); }
static float wave(float t, float period, float shift) { return sinf(TAU * (t / period - shift)); }
/* 0 to 1 and back, once a period */
static float bump(float t, float period) { return (1 - cosf(TAU * t / period)) / 2; }
static float beat(float t, float sign) { float s = fmaxf(0, sign * wave(t, 2 * BEAT, 0)); return s * s; }

/* mm and degrees, as in emotes.py */
static void body(struct tc_emote_pose *p, float up, float right, float forward, float yaw, float pitch, float roll)
{
    p->up = up * MM; p->right = right * MM; p->forward = forward * MM;
    p->yaw = yaw * TC_DEG; p->pitch = pitch * TC_DEG; p->roll = roll * TC_DEG;
}

static void leg(struct tc_emote_pose *p, int i, float share, float coxa, float femur, float tibia)
{
    p->share[i] = share;
    p->goal[i][0] = coxa * TC_DEG; p->goal[i][1] = femur * TC_DEG; p->goal[i][2] = tibia * TC_DEG;
}

/* lean back and wave the right front leg */
static void hello(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 4, 0.5f);
    body(p, 4 * k, -8 * k, -8 * k, 6 * k, 5 * k, -4 * k);
    leg(p, RF, hold(t, 0.3f, 3.7f, 0.6f), 20 * wave(t, 0.7f, 0), 65, 25 + 15 * wave(t, 0.7f, 0.25f));
}

static void bow(float t, struct tc_emote_pose *p) { float k = hold(t, 0, 3, 0.9f); body(p, -2 * k, 0, 0, 0, -13 * k, 0); }

/* nose down, tail up, and shake it */
static void wiggle(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 3.4f, 0.5f), s = hold(t, 0.4f, 3, 0.4f);
    body(p, 4 * k, 0, 0, 9 * s * wave(t, 0.5f, 0), -8 * k, 4 * s * wave(t, 0.5f, 0.25f));
}

static void pushups(float t, struct tc_emote_pose *p) { float k = hold(t, 0, 5, 0.5f); body(p, -16 * k * bump(t, 1), 0, 0, 0, -3 * k, 0); }

/* rear up on four legs and show the front two, like a spider */
static void threat(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 4.4f, 0.6f), up = hold(t, 0.5f, 3.9f, 0.5f), s = hold(t, 1.1f, 3.4f, 0.3f) * wave(t, 0.4f, 0);
    body(p, 4 * k, 0, -20 * k, 4 * hold(t, 1.1f, 3.4f, 0.3f) * wave(t, 0.8f, 0), 9 * k, 0);
    leg(p, RF, up, 12 * s, 70, 10 + 15 * s);
    leg(p, LF, up, 12 * s, 70, 10 - 15 * s);
}

/* a wave of lifted legs runs around the body, which leans away from the lifted one */
static void ripple(float t, struct tc_emote_pose *p)
{
    float k = 5 * hold(t, 0, 6, 0.5f), a = TAU * (t - 0.55f) / (6 * 0.28f) + TC_PI / 6;
    body(p, 0, -k * sinf(a), -k * cosf(a), 0, 0, 0);
    for (int i = 0; i < 18; i++) {
        float w = hold(t, 0.3f + 0.28f * (float)i, 0.8f + 0.28f * (float)i, 0.25f);
        if (w > 0) leg(p, clockwise[i % TC_LEGS], w, 0, 65, -20);
    }
}

/* the body circles while the feet stay put */
static void hula(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 5, 0.7f), c = k * cosf(TAU * t / 1.2f), s = k * sinf(TAU * t / 1.2f);
    body(p, 3 * k, 13 * c, 13 * s, 0, 5 * s, 5 * c);
}

static void twist(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 4, 0.5f);
    body(p, -8 * k * bump(t, BEAT), 0, 0, 14 * k * wave(t, 2 * BEAT, 0), 0, 5 * k * wave(t, 2 * BEAT, 0.25f));
}

/* three legs, then the other three, on the beat */
static void stomp(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 4, 0.5f);
    body(p, 3 * k, 0, 0, 0, 0, 0);
    for (int i = 0; i < TC_LEGS; i++) leg(p, i, 0.45f * k * beat(t, first_tripod(i) ? 1 : -1), 0, 65, -20);
}

/* the front legs tap in turn while the body nods */
static void drum(float t, struct tc_emote_pose *p)
{
    float k = hold(t, 0, 4, 0.5f);
    body(p, 0, -5 * k * wave(t, 2 * BEAT, 0), -14 * k, 0, -4 * k * bump(t, BEAT), 0);
    leg(p, RF, 0.6f * k * beat(t, 1), 0, 65, 10);
    leg(p, LF, 0.6f * k * beat(t, -1), 0, 65, 10);
}

typedef void (*move_fn)(float t, struct tc_emote_pose *p);
static const struct { move_fn move; float length; } routine[] = {{twist, 4}, {stomp, 4}, {hula, 5}, {drum, 4}, {ripple, 6}, {twist, 4}, {threat, 4.4f}, {bow, 3}};

static void dance(float t, struct tc_emote_pose *p)
{
    for (size_t i = 0; i < sizeof routine / sizeof *routine; t -= routine[i++].length) if (t < routine[i].length) { routine[i].move(t, p); return; }
}

static const struct { const char *name; move_fn move; float length; } emotes[TC_EMOTE_COUNT] = {
    [TC_EMOTE_NONE] = {"", NULL, 0}, [TC_EMOTE_HELLO] = {"hello", hello, 4}, [TC_EMOTE_BOW] = {"bow", bow, 3}, [TC_EMOTE_WIGGLE] = {"wiggle", wiggle, 3.4f},
    [TC_EMOTE_PUSHUPS] = {"pushups", pushups, 5}, [TC_EMOTE_THREAT] = {"threat", threat, 4.4f}, [TC_EMOTE_RIPPLE] = {"ripple", ripple, 6},
    [TC_EMOTE_HULA] = {"hula", hula, 5}, [TC_EMOTE_TWIST] = {"twist", twist, 4}, [TC_EMOTE_STOMP] = {"stomp", stomp, 4}, [TC_EMOTE_DANCE] = {"dance", dance, 34.4f},
};

const char *tc_emote_name(uint8_t id) { return id < TC_EMOTE_COUNT ? emotes[id].name : ""; }
float tc_emote_length(uint8_t id) { return id < TC_EMOTE_COUNT ? emotes[id].length : 0; }

uint8_t tc_emote_find(const char *name, size_t n)
{
    for (uint8_t i = 1; i < TC_EMOTE_COUNT; i++) if (strlen(emotes[i].name) == n && memcmp(emotes[i].name, name, n) == 0) return i;
    return TC_EMOTE_NONE;
}

void tc_emote_at(uint8_t id, float t, struct tc_emote_pose *out)
{
    memset(out, 0, sizeof *out);
    if (id > TC_EMOTE_NONE && id < TC_EMOTE_COUNT && t >= 0 && t < emotes[id].length) emotes[id].move(t, out);
}
