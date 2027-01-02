#include "tarsus/tc_obstacle.h"
#include <math.h>
#include <string.h>

/* The front legs swing into the picture when the robot turns: at most 99 mm away, and never in the middle fifth
 * (SIMULATED, all gaits, body heights 50 to 100 mm). So closer than this, only the middle counts. */
#define LEG_MM 120
#define LEG_FREE_LEFT 40
#define LEG_FREE_RIGHT 58

#define TAN_X 0.70021f          /* of half the picture: 70 degrees wide, 60 high (Sipeed) */
#define TAN_Y 0.57735f
#define LENS_FORWARD 0.0546f    /* m from the middle of the body, from the CAD */
#define LENS_UP 0.0072f
#define TOP 0.14f               /* m, the top of the robot above the middle of its body: 128 mm in the CAD, and some room */

#define STRIPS 5                /* side by side, each follows its own ground */
#define PIECES 80               /* of ground, one behind the other. What is farther does not count */
#define PIECE 0.02f             /* m */
#define NEAR 0.24f              /* m: closer than this the floor may be out of sight, below the picture or too near for the sensor */
#define HIDDEN 5                /* pieces: so much ground out of sight may have gone on rising */
#define CLEAR_FROM 10           /* clear: every strip shows ground somewhere between these pieces, 0.20 to 0.50 m */
#define CLEAR_TO 25
#define STRIP_PIXELS (TC_A010_MAX_PIXELS / STRIPS + 255)
#define HIGHEST 32767

static bool own_leg(const struct tc_a010_frame *f, int x, int mm)
{
    return mm < LEG_MM && (x * 100 < f->cols * LEG_FREE_LEFT || x * 100 >= f->cols * LEG_FREE_RIGHT);
}

/* A number of pixels counted at 100 x 100, for this picture. */
static int share(const struct tc_a010_frame *f, int pixels)
{
    const int n = pixels * f->rows * f->cols / TC_A010_MAX_PIXELS;
    return n < 1 ? 1 : n;
}

/* The nearest distance that enough pixels agree on. count: how often each pixel value was seen. */
static struct tc_obstacle agree(const uint16_t count[256], int need, int unit_mm)
{
    int seen = 0;
    for (int v = 1; v < 255; v++) {
        /* pixels within 8 steps of each other agree */
        seen += count[v];
        if (v > 8) seen -= count[v - 8];
        if (seen < need) continue;
        int near = v > 8 ? v - 7 : 1;       /* the closest pixel of the group */
        while (!count[near]) near++;
        return (struct tc_obstacle){.seen = true, .mm = (uint16_t)(near * unit_mm)};
    }
    return (struct tc_obstacle){0};
}

struct tc_obstacle tc_obstacle_nearest(const struct tc_obstacle_config *c, const struct tc_a010_frame *f, int unit_mm)
{
    uint16_t count[256] = {0};
    const int top = f->rows * c->top / 100, bottom = f->rows * c->bottom / 100, left = f->cols * c->left / 100, right = f->cols * c->right / 100;
    for (int y = top; y < bottom; y++) for (int x = left; x < right; x++) {
        const uint8_t p = f->pixels[y * f->cols + x];
        if (!own_leg(f, x, p * unit_mm)) count[p]++;
    }
    return agree(count, share(f, c->min_pixels), unit_mm);
}

struct strip { int n; int16_t height[STRIP_PIXELS]; uint8_t piece[STRIP_PIXELS], pixel[STRIP_PIXELS]; };       /* heights in 0.1 mm */

/* The ground in each piece: a quarter of its pixels lie lower. Found by halving the range for all pieces at once. */
static void find_ground(const struct strip *s, const uint16_t count[PIECES], int16_t ground[PIECES])
{
    int16_t high[PIECES];
    for (int i = 0; i < PIECES; i++) { ground[i] = -HIGHEST; high[i] = HIGHEST; }
    for (int k = 0; k < 16; k++) {
        uint16_t below[PIECES] = {0};
        int16_t half[PIECES];
        for (int i = 0; i < PIECES; i++) half[i] = (int16_t)floorf((float)(ground[i] + high[i]) / 2);
        for (int i = 0; i < s->n; i++) below[s->piece[i]] += s->height[i] <= half[s->piece[i]];
        for (int i = 0; i < PIECES; i++) {
            if (ground[i] >= high[i]) continue;
            if (below[i] > count[i] / 4) high[i] = half[i]; else ground[i] = (int16_t)(half[i] + 1);
        }
    }
}

struct tc_obstacle tc_obstacle_find(const struct tc_obstacle_config *c, const struct tc_a010_frame *f, int unit_mm, const struct tc_posture *p)
{
    /* written so that a value that is not a number fails */
    const bool sane = p->known && fabsf(p->rx) < 0.8f && fabsf(p->ry) < 0.8f && p->height > 0 && p->height < 0.3f;
    if (!c->ground || !sane) return tc_obstacle_nearest(c, f, unit_mm);

    const float sx = sinf(p->rx), cx = cosf(p->rx), sy = sinf(p->ry), cy = cosf(p->ry);
    const float ahead0 = cx * LENS_FORWARD - sx * cy * LENS_UP - LENS_FORWARD, height0 = sx * LENS_FORWARD + cx * cy * LENS_UP + p->height;
    const float rise = tanf(c->slope), lean = tanf(fmaxf(p->rx, 0));
    const int left = f->cols * c->left / 100, right = f->cols * c->right / 100, enough = share(f, 3);
    uint16_t votes[256] = {0};
    bool clear = true;
    for (int k = 0; k < STRIPS; k++) {
        struct strip s = {.n = 0};
        uint16_t count[PIECES] = {0};
        for (int x = left + (right - left) * k / STRIPS; x < left + (right - left) * (k + 1) / STRIPS; x++) {
            const float tx = (2 * (float)x + 1 - f->cols) / f->cols * TAN_X;
            for (int y = 0; y < f->rows; y++) {
                const uint8_t v = f->pixels[y * f->cols + x];
                if (v == 0 || v == 255 || own_leg(f, x, v * unit_mm)) continue;
                const float ty = (2 * (float)y + 1 - f->rows) / f->rows * TAN_Y, z = (float)(v * unit_mm) * 1e-3f;
                const float ahead = z * (cx + sx * sy * tx + sx * cy * ty) + ahead0, height = z * (sx - cx * sy * tx - cx * cy * ty) + height0;
                if (ahead >= PIECE * PIECES) continue;
                const int i = ahead <= 0 ? 0 : (int)(ahead / PIECE);
                s.pixel[s.n] = v;
                s.piece[s.n] = (uint8_t)i;
                s.height[s.n++] = (int16_t)fmaxf(-HIGHEST, fminf(HIGHEST, height * 1e4f));
                count[i]++;
            }
        }
        int16_t ground[PIECES];
        find_ground(&s, count, ground);
        float limit[PIECES], top = 0;       /* what is higher than this does not count as ground */
        int last = -1;                      /* the last piece with ground */
        bool shown = false;
        for (int i = 0; i < PIECES; i++) {
            const bool seen = count[i] >= enough;
            if (last >= 0) limit[i] = top + rise * PIECE * (float)(i - last > HIDDEN ? HIDDEN : i - last);
            /* No ground seen yet. It begins under the robot and goes on as the robot stands. */
            else limit[i] = c->step + ((float)i * PIECE + LENS_FORWARD) * fmaxf(lean, (float)i * PIECE < NEAR ? rise : 0);
            if (!seen) continue;
            const float low = (float)ground[i] * 1e-4f;
            shown |= i >= CLEAR_FROM && i < CLEAR_TO && low <= limit[i];
            top = fminf(limit[i], low + c->step);
            last = i;
        }
        clear &= shown;
        for (int i = 0; i < s.n; i++) {
            const float over = (float)s.height[i] * 1e-4f - limit[s.piece[i]];
            if (over > 0 && over < p->height + TOP - c->step) votes[s.pixel[i]]++;
        }
    }
    struct tc_obstacle o = agree(votes, share(f, c->min_pixels), unit_mm);
    o.clear = clear && !o.seen;
    return o;
}
