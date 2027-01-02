#include "tarsus/tc_gait.h"
#include <math.h>
#include <string.h>

#define PLAN_MARGIN 0.020f      /* m, a gait is refused below this */
#define LIFT_MARGIN 0.010f      /* m, a foot is not lifted below this */
#define MIN_SWING 0.12f         /* s */
#define MAX_SWING 0.40f         /* s: a stop has to wait for feet in the air */
#define HEIGHT_RATE 0.04f       /* m/s */
#define TILT_RATE (20 * TC_DEG) /* rad/s */
#define EDGE 0.035f            /* rad, how far a lean stays away from the end of the legs' reach. 3.5 mm of body height count the same */
#define GUARD_ACCEL 0.5f       /* m/s2, slowing down because a leg runs out of reach */
#define AIM_RATE 0.25f          /* m/s, change of a planned foothold while the foot is in the air */
#define LIFT_RATE 0.10f         /* m/s, change of step height */

const struct tc_gait_def tc_gait_presets[TC_GAIT_COUNT] = {
    [TC_GAIT_TRIPOD] = {0.8f, 0.55f, {0, 0.5f, 0, 0.5f, 0, 0.5f}},
    [TC_GAIT_RIPPLE] = {0.8f, 0.70f, {0, 3 / 6.f, 5 / 6.f, 2 / 6.f, 4 / 6.f, 1 / 6.f}},
    [TC_GAIT_WAVE] = {1.2f, 0.84f, {0, 5 / 6.f, 4 / 6.f, 1 / 6.f, 2 / 6.f, 3 / 6.f}},
};

static float ease(float u) { return u * u * (3 - 2 * u); }
static float fract(float a) { a -= floorf(a); return a >= 1 ? 0 : a; }

static void neutral(int leg, float reach, float p[2])
{
    p[0] = tc_hips[leg].x + reach * cosf(tc_hips[leg].heading);
    p[1] = tc_hips[leg].y + reach * sinf(tc_hips[leg].heading);
}

/* Where a point fixed to the floor is, seen from the body, after moving at v for t seconds. */
static void floor_move(const float v[3], float t, const float in[2], float out[2])
{
    float c = cosf(v[2] * t), s = sinf(v[2] * t), x = in[0], y = in[1];
    out[0] = c * x + s * y - v[0] * t;
    out[1] = -s * x + c * y - v[1] * t;
}

float tc_support_margin(const float (*xy)[2], unsigned mask)
{
    int order[TC_LEGS], n = 0;
    float angle[TC_LEGS];
    for (int i = 0; i < TC_LEGS; i++) {
        if (!(mask >> i & 1)) continue;
        float a = atan2f(xy[i][1], xy[i][0]);
        int j = n++;
        for (; j > 0 && angle[j - 1] > a; j--) { angle[j] = angle[j - 1]; order[j] = order[j - 1]; }
        angle[j] = a; order[j] = i;
    }
    if (n < 3) return -1;
    float margin = 1;
    for (int k = 0; k < n; k++) {
        const float *a = xy[order[k]], *b = xy[order[(k + 1) % n]];
        margin = fminf(margin, (a[0] * b[1] - a[1] * b[0]) / (hypotf(b[0] - a[0], b[1] - a[1]) + 1e-9f));
    }
    return margin;
}

bool tc_gait_check(const struct tc_gait_def *d, float reach)
{
    if (!(d->period >= 0.4f && d->period <= 2.0f && d->duty >= 0.5f && d->duty <= 0.95f)) return false;
    float swing = (1 - d->duty) * d->period, xy[TC_LEGS][2];
    if (swing < MIN_SWING - 1e-4f || swing > MAX_SWING + 1e-4f) return false;
    for (int i = 0; i < TC_LEGS; i++) {
        if (!(d->phase[i] >= 0 && d->phase[i] < 1)) return false;
        neutral(i, reach, xy[i]);
    }
    for (int k = 0; k < 120; k++) {
        unsigned down = 0;
        for (int i = 0; i < TC_LEGS; i++) down |= (unsigned)(fract(k / 120.f + d->phase[i]) < d->duty) << i;
        if (tc_support_margin(xy, down) < PLAN_MARGIN) return false;
    }
    return true;
}

struct pose { float height, rx, ry; };

/* Foot on the floor plane to the body frame: undo height, then the body's rotation Rx(rx) Ry(ry). */
static bool reach_ik(int leg, const struct pose *p, float x, float y, float lift, float q[3])
{
    float z = TC_FOOT_R + lift - p->height;
    float cx = cosf(p->rx), sx = sinf(p->rx), cy = cosf(p->ry), sy = sinf(p->ry);
    float y1 = cx * y + sx * z, z1 = -sx * y + cx * z;
    float b[3] = {cy * x - sy * z1, y1, sy * x + cy * z1};
    return tc_leg_ik(leg, b, q);
}

static bool pose_ok(const struct pose *p, float reach, float step)
{
    float q[3], n[2];
    for (int i = 0; i < TC_LEGS; i++) {
        neutral(i, reach, n);
        if (!reach_ik(i, p, n[0], n[1], 0, q) || !reach_ik(i, p, n[0], n[1], step, q)) return false;
    }
    return true;
}

bool tc_gait_pose_ok(const struct tc_motion *m, float reach)
{
    const struct pose p = {m->height, m->rx, m->ry};
    return pose_ok(&p, reach, m->step_height);
}

/* Can every foot follow its whole path at this speed? */
static bool speed_ok(const float v[3], const struct tc_gait_def *d, const struct pose *p, float reach, float step)
{
    static const float air[] = {0.12f, 0.3f, 0.5f, 0.7f, 0.88f};
    float stance = d->duty * d->period, swing = d->period - stance, q[3], n[2], f[2];
    for (int i = 0; i < TC_LEGS; i++) {
        neutral(i, reach, n);
        for (int k = 0; k < 2; k++) {
            floor_move(v, (k ? 0.5f : -0.5f) * stance, n, f);
            if (!reach_ik(i, p, f[0], f[1], 0, q)) return false;
        }
        for (int k = 0; k < 5; k++) {
            float u = air[k], s = sinf(TC_PI * u);
            floor_move(v, stance / 2 + u * swing - ease(u) * d->period, n, f);
            if (!reach_ik(i, p, f[0], f[1], step * s * s, q)) return false;
        }
    }
    return true;
}

/* The share of v that can be walked for ever, both in the present pose and in the one asked for. */
static float speed_scale(const struct tc_gait *g, const struct tc_gait_def *def, const struct pose *to, float step, const float v[3])
{
    const struct pose now = {g->height, g->rx, g->ry};
    float lo = 0, hi = 1, k = 1;
    for (int n = 0; n < 8; n++) {
        float w[3] = {1.03f * k * v[0], 1.03f * k * v[1], 1.03f * k * v[2]};
        bool ok = speed_ok(w, def, &now, g->cfg.reach, step) && speed_ok(w, def, to, g->cfg.reach, step);
        if (ok && n == 0) return 1;
        if (ok) lo = k; else hi = k;
        k = (lo + hi) / 2;
    }
    return lo;
}

bool tc_gait_reset(struct tc_gait *g, const struct tc_gait_config *cfg, const struct tc_motion *m)
{
    memset(g, 0, sizeof *g);
    g->cfg = *cfg; g->def = m->gait;
    g->height = m->height; g->rx = m->rx; g->ry = m->ry; g->step_height = m->step_height;
    struct pose p = {g->height, g->rx, g->ry};
    bool ok = true;
    for (int i = 0; i < TC_LEGS; i++) {
        float n[2]; neutral(i, cfg->reach, n);
        g->foot[i].x = n[0]; g->foot[i].y = n[1];
        ok &= reach_ik(i, &p, n[0], n[1], 0, &g->q[3 * i]);
    }
    return ok;
}

int tc_gait_feet_down(const struct tc_gait *g)
{
    int n = 0;
    for (int i = 0; i < TC_LEGS; i++) n += !g->foot[i].swing;
    return n;
}

bool tc_gait_still(const struct tc_gait *g)
{
    return g->v[0] == 0 && g->v[1] == 0 && g->v[2] == 0 && tc_gait_feet_down(g) == TC_LEGS;
}

static float off_centre(const struct tc_gait *g)
{
    float worst = 0, n[2];
    for (int i = 0; i < TC_LEGS; i++) {
        neutral(i, g->cfg.reach, n);
        worst = fmaxf(worst, hypotf(g->foot[i].x - n[0], g->foot[i].y - n[1]));
    }
    return worst;
}

bool tc_gait_centred(const struct tc_gait *g) { return off_centre(g) < 0.0045f; }      /* closer than recentring cares about */

bool tc_gait_lean(const struct tc_gait *g, const float m[6], float q[TC_JOINTS])
{
    const struct pose p = {g->height + m[2], g->rx + m[4], g->ry + m[5]};
    const float c = cosf(m[3]), s = sinf(m[3]);
    for (int i = 0; i < TC_LEGS; i++) {
        float x = g->foot[i].x - m[0], y = g->foot[i].y - m[1];
        if (!reach_ik(i, &p, c * x + s * y, -s * x + c * y, 0, &q[3 * i])) return false;
    }
    return true;
}

/* Will the other feet on the ground hold the body, now and until this foot is back? */
static bool may_lift(const struct tc_gait *g, int leg)
{
    float xy[TC_LEGS][2], later[TC_LEGS][2];
    unsigned mask = 0;
    for (int i = 0; i < TC_LEGS; i++) {
        xy[i][0] = g->foot[i].x; xy[i][1] = g->foot[i].y;
        floor_move(g->v, (1 - g->def.duty) * g->def.period, xy[i], later[i]);
        if (i != leg && !g->foot[i].swing) mask |= 1u << i;
    }
    return tc_support_margin(xy, mask) >= LIFT_MARGIN && tc_support_margin(later, mask) >= LIFT_MARGIN;
}

/* Where the next stance of this leg should begin. */
static void foothold(const struct tc_gait *g, int leg, float out[2])
{
    float n[2];
    neutral(leg, g->cfg.reach, n);
    floor_move(g->v, -g->foot[leg].next_stance / 2, n, out);
}

static void fly(struct tc_gait *g, int leg)
{
    struct tc_foot *f = &g->foot[leg];
    float u = f->air / f->air_total, end[2];
    if (u >= 1) {
        float late = f->air - f->air_total;
        floor_move(g->v, late, f->aim, end);
        f->x = end[0]; f->y = end[1];
        f->swing = false; f->lift = 0; f->phase = late / g->def.period;
        return;
    }
    float s = sinf(TC_PI * u);
    floor_move(g->v, f->air_total - f->air, f->base, end);      /* where the foot would be at landing had it stayed down */
    f->x = f->base[0] + ease(u) * (f->aim[0] - end[0]);
    f->y = f->base[1] + ease(u) * (f->aim[1] - end[1]);
    f->lift = g->step_height * s * s;
}

/* Moves every foot by one step. The floor moves at speed v; new footholds are always planned for g->v.
 * With lifting false, feet in the air land and none leaves the floor. */
static void step_feet(struct tc_gait *g, float dt, const float v[3], bool lifting)
{
    const float period = g->def.period, duty = g->def.duty;
    float rate[TC_LEGS];
    g->phase = fract(g->phase + dt / period);
    for (int i = 0; i < TC_LEGS; i++) {
        struct tc_foot *f = &g->foot[i];
        if (f->swing) {
            f->air += dt;
            floor_move(v, dt, f->base, f->base);
            float want[2];
            foothold(g, i, want);
            float dx = want[0] - f->aim[0], dy = want[1] - f->aim[1], far = hypotf(dx, dy), k = fminf(1, AIM_RATE * dt / (far + 1e-9f));
            f->aim[0] += k * dx; f->aim[1] += k * dy;
            fly(g, i);
            rate[i] = 1 / period;
            continue;
        }
        float here[2] = {f->x, f->y}, behind = fract(g->phase + g->def.phase[i] - f->phase - dt / period + 0.5f) - 0.5f;
        rate[i] = (fabsf(behind) < 1e-4f ? 1 : 1 + tc_clamp(4 * behind, -0.4f, 0.4f)) / period;
        f->phase += dt * rate[i];
        floor_move(v, dt, here, here);
        f->x = here[0]; f->y = here[1];
    }
    for (int i = 0; i < TC_LEGS; i++) {             /* after every landing of this step */
        struct tc_foot *f = &g->foot[i];
        if (f->swing || f->phase < duty) continue;
        if (!lifting || !may_lift(g, i)) {          /* not now: wait on the floor */
            f->phase = fminf(f->phase, 1 - 0.5f * (1 - duty));
            continue;
        }
        float late = (f->phase - duty) / rate[i], end[2];
        if (late > dt) late = 0;                    /* it had to wait: the step starts now */
        f->swing = true;
        f->air = late;
        f->air_total = (1 - f->phase) / rate[i] + late;
        f->next_stance = duty * period;
        f->base[0] = f->x; f->base[1] = f->y;
        foothold(g, i, f->aim);
        floor_move(g->v, f->air_total - late, f->base, end);
        /* slow enough for the servos, even when late or far. Steps above 35 mm get more time */
        f->air_total = fmaxf(fmaxf(f->air_total, MIN_SWING), fmaxf(1.9f * hypotf(f->aim[0] - end[0], f->aim[1] - end[1]), 6 * g->step_height + 4 * fmaxf(0, g->step_height - 0.035f)));
        fly(g, i);
    }
}

/* The share of v at which every foot now on the ground is still in reach when its turn to lift comes. */
static float stance_scale(const struct tc_gait *g, const float v[3])
{
    const struct pose p = {g->height, g->rx, g->ry};
    float lo = 0, hi = 1, k = 1, q[3];
    for (int n = 0; n < 7; n++) {
        bool ok = true;
        for (int i = 0; ok && i < TC_LEGS; i++) {
            const struct tc_foot *f = &g->foot[i];
            if (f->swing) continue;
            const float w[3] = {k * v[0], k * v[1], k * v[2]}, at[2] = {f->x, f->y};
            float left = fmaxf(g->def.duty - f->phase, 0.02f) * g->def.period, out[2];
            floor_move(w, left, at, out);
            ok = reach_ik(i, &p, out[0], out[1], 0, q);
        }
        if (ok && n == 0) return 1;
        if (ok) lo = k; else hi = k;
        k = (lo + hi) / 2;
    }
    return lo;
}

/* A foot in the air may cut a corner: move it towards neutral until the leg can hold it. */
static bool pull_in(const struct tc_gait *g, int leg, const struct pose *p, struct tc_foot *f, float q[3])
{
    float n[2], lo = 0, hi = 1, a[3];
    neutral(leg, g->cfg.reach, n);
    if (!reach_ik(leg, p, n[0], n[1], f->lift, q)) return false;
    for (int k = 0; k < 8; k++) {
        float m = (lo + hi) / 2;
        if (reach_ik(leg, p, n[0] + m * (f->x - n[0]), n[1] + m * (f->y - n[1]), f->lift, a)) { lo = m; memcpy(q, a, sizeof a); }
        else hi = m;
    }
    f->x = n[0] + lo * (f->x - n[0]); f->y = n[1] + lo * (f->y - n[1]);
    return true;
}

static bool solve(struct tc_gait *g, unsigned air)
{
    const struct pose p = {g->height, g->rx, g->ry};
    float q[TC_JOINTS];
    for (int i = 0; i < TC_LEGS; i++) {
        struct tc_foot *f = &g->foot[i];
        if (reach_ik(i, &p, f->x, f->y, f->lift, &q[3 * i])) continue;
        if (!(air >> i & 1) || !pull_in(g, i, &p, f, &q[3 * i])) return false;
    }
    memcpy(g->q, q, sizeof q);
    return true;
}

static void set_pose(struct tc_gait *g, const struct pose *p) { g->height = p->height; g->rx = p->rx; g->ry = p->ry; }

/* One step towards the pose. Only poses in which every neutral foothold is in reach are ever entered, so a foot in
 * the air always has somewhere to land. If the direct way is closed, move along whichever axes are open. */
static void approach_pose(struct tc_gait *g, float dt, const struct pose *to)
{
    const struct pose now = {g->height, g->rx, g->ry};
    struct pose p = now;
    tc_approach(&p.height, to->height, HEIGHT_RATE * dt);
    tc_approach(&p.rx, to->rx, TILT_RATE * dt);
    tc_approach(&p.ry, to->ry, TILT_RATE * dt);
    const struct pose way[] = {p, {p.height, now.rx, now.ry}, {now.height, p.rx, now.ry}, {now.height, now.rx, p.ry}};
    for (int i = 0; i < 4; i++) {
        if (pose_ok(&way[i], g->cfg.reach, g->step_height)) {
            set_pose(g, &way[i]);
            g->pose_held = i > 0;
            return;
        }
    }
    g->pose_held = true;
}

void tc_gait_tick(struct tc_gait *g, float dt, const struct tc_motion *want, bool fast_stop, bool recentre)
{
    const struct pose now = {g->height, g->rx, g->ry};
    struct pose to = {want->height, want->rx + g->level_rx, want->ry + g->level_ry};
    const float ask[3] = {want->vx, want->vy, want->wz}, old[3] = {g->v[0], g->v[1], g->v[2]};

    float step = g->step_height;
    tc_approach(&step, want->step_height, LIFT_RATE * dt);
    if (pose_ok(&now, g->cfg.reach, step)) g->step_height = step;
    step = fmaxf(want->step_height, g->step_height);
    bool pose_exists = pose_ok(&to, g->cfg.reach, step);
    if (!pose_exists) {         /* go that way as far as the legs reach */
        float lo = 0, hi = 1;
        for (int i = 0; i < 6; i++) {
            const float m = (lo + hi) / 2;
            const struct pose part = {now.height + m * (to.height - now.height), now.rx + m * (to.rx - now.rx), now.ry + m * (to.ry - now.ry)};
            if (pose_ok(&part, g->cfg.reach, step)) lo = m; else hi = m;
        }
        const float way = fabsf(to.rx - now.rx) + fabsf(to.ry - now.ry) + 10 * fabsf(to.height - now.height);
        lo = way > 0 ? fmaxf(0, lo - EDGE / way) : 0;
        to = (struct pose){now.height + lo * (to.height - now.height), now.rx + lo * (to.rx - now.rx), now.ry + lo * (to.ry - now.ry)};
    }

    float k = speed_scale(g, &want->gait, &to, step, ask), goal[3] = {k * ask[0], k * ask[1], k * ask[2]};
    g->limited = !pose_exists || k < 0.999f;
    /* a new gait waits until the robot is slow enough for it */
    if (memcmp(&g->def, &want->gait, sizeof g->def) != 0 && speed_scale(g, &want->gait, &to, step, g->v) >= 1) g->def = want->gait;

    const float a = fast_stop ? g->cfg.stop_accel : g->cfg.accel;
    tc_approach(&g->v[0], goal[0], a * dt);
    tc_approach(&g->v[1], goal[1], a * dt);
    tc_approach(&g->v[2], goal[2], g->cfg.turn_accel * dt);

    bool moving = false;
    for (int i = 0; i < 3; i++) moving |= g->v[i] != 0 || goal[i] != 0;
    bool stepping = moving || (recentre && off_centre(g) > (g->active ? 0.001f : 0.004f));
    if (stepping && !g->active) {
        g->phase = 0;
        for (int i = 0; i < TC_LEGS; i++) g->foot[i].phase = g->def.phase[i];
    }
    g->active = stepping || tc_gait_feet_down(g) < TC_LEGS;

    if (g->active && (k = stance_scale(g, g->v)) < 1) {     /* slow down in time instead of running out of leg */
        for (int i = 0; i < 3; i++) {
            float slower = k * g->v[i];
            g->v[i] = old[i];
            tc_approach(&g->v[i], slower, (i < 2 ? GUARD_ACCEL : g->cfg.turn_accel) * dt);
        }
    }

    /* Try the full step; if a leg on the ground cannot follow, give up the pose change, then the travel. */
    static const float still[3];
    const struct tc_gait before = *g;
    unsigned air = 0;       /* feet that were in the air, so that a foot landing now may still be moved */
    for (int i = 0; i < TC_LEGS; i++) air |= (unsigned)g->foot[i].swing << i;
    for (int attempt = 0; attempt < 3; attempt++) {
        *g = before;
        g->pose_held = attempt > 0;
        if (attempt == 0) approach_pose(g, dt, &to);
        g->pose_held |= !pose_exists;
        if (g->active) step_feet(g, dt, attempt < 2 ? g->v : still, stepping);
        if (solve(g, air)) {
            if (attempt == 2) { g->ik_errors++; for (int i = 0; i < 3; i++) g->v[i] *= 0.8f; }
            return;
        }
    }
    *g = before; g->pose_held = true; g->ik_errors++;
}
