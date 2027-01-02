#include "tarsus/tc_robot.h"
#include <math.h>
#include <string.h>

#define LEG_ON_TIME 0.12f       /* s between legs while arming */
#define RISE_TIME 1.2f
#define SIT_TIME 1.0f
#define SETTLE_LIMIT 1.5f       /* s, sit down anyway if the feet have not settled by then */
#define OBSTACLE_CLEAR 0.05f    /* m beyond the stop distance */
#define BACK_AWAY 0.10f         /* m to drive back after an obstacle vanished at close range */
#define CLEAR_TIME 0.5f         /* s the way must be clear before that is believed */
#define BELLY 0.0375f           /* m, the middle of the body above the floor when it sits. From the CAD */
#define EMOTE_FADE 0.5f         /* s */
#define EMOTE_WAIT 5.0f         /* s to reach the starting stance before giving up */
#define EMOTE_RATE 8.0f         /* rad/s, above what any emote asks for: only a safeguard */
#define DEG30 (30 * TC_DEG)

static const float seated[3] = {0, 75 * TC_DEG, -45 * TC_DEG};      /* belly on the floor, feet clear of it */

const char *tc_mode_name(uint8_t m)
{
    static const char *const n[] = {"disarmed", "seated", "rising", "standing", "walking", "sitting", "fault"};
    return m < sizeof n / sizeof *n ? n[m] : "?";
}

const char *tc_stop_reason_text(uint8_t s)
{
    static const char *const n[] = {"", "stopped by the operator", "commands lost", "no command for a while", "battery low", "the app took over", "fault"};
    return s < sizeof n / sizeof *n ? n[s] : "?";
}

struct tc_command tc_command_velocity(float vx, float vy, float wz)
{
    struct tc_command c = {vx, vy, wz, NAN, NAN, NAN, NAN, NAN, NAN, {NAN, NAN, NAN, NAN, NAN, NAN}, TC_GAIT_DEFAULT};
    return c;
}

static void set_mode(struct tc_robot *r, enum tc_mode m) { r->mode = m; r->mode_time = 0; }

static void seat_target(float q[TC_JOINTS]) { for (int i = 0; i < TC_JOINTS; i++) q[i] = seated[i % 3]; }

void tc_robot_init(struct tc_robot *r, const struct tc_robot_config *cfg)
{
    memset(r, 0, sizeof *r);
    r->cfg = *cfg;
    r->good_gait = tc_gait_presets[TC_GAIT_TRIPOD];
    r->cmd = tc_command_velocity(0, 0, 0);
    seat_target(r->q);
}

static void disarm(struct tc_robot *r)
{
    set_mode(r, TC_DISARMED);
    r->emote = r->emote_next = TC_EMOTE_NONE;
    r->owner = TC_NOBODY; r->legs_on = 0; r->outputs_on = false;
    r->stand_pending = r->halted = r->lost = r->disarm_after = r->obstacle_latched = false;
    r->cmd = tc_command_velocity(0, 0, 0);
    r->command_limited = r->gait_rejected = false;
    memset(&r->level, 0, sizeof r->level);
    seat_target(r->q);
}

static void sit(struct tc_robot *r, enum tc_stop_reason why, bool then_disarm)
{
    r->stop_reason = why;
    r->disarm_after |= then_disarm;
    r->stand_pending = false;
    if (r->mode == TC_SEATED || r->mode == TC_FAULT || r->mode == TC_DISARMED) {
        if (then_disarm && r->mode == TC_SEATED) disarm(r);
        return;
    }
    if (r->mode == TC_SITTING) return;
    r->sit_settled = r->mode == TC_RISING;
    if (r->sit_settled) { memcpy(r->from, r->q, sizeof r->from); r->move = 0; }
    set_mode(r, TC_SITTING);
}

static void fault(struct tc_robot *r, uint32_t bit)
{
    r->faults |= bit;
    if (r->mode == TC_FAULT) return;
    r->stop_reason = TC_STOP_FAULT;
    r->stand_pending = false;
    r->emote = r->emote_next = TC_EMOTE_NONE;
    set_mode(r, TC_FAULT);
}

bool tc_robot_request(struct tc_robot *r, enum tc_source from, enum tc_request what, uint32_t now, const char **why)
{
    const char *unused;
    if (!why) why = &unused;
    *why = "ok";
#define REFUSE(text) do { *why = text; return false; } while (0)
    if (what == TC_REQ_STOP) {              /* from anyone, always */
        r->cmd.vx = r->cmd.vy = r->cmd.wz = 0;
        r->halted = true;
        r->stand_pending = r->lost = false;
        if (r->mode == TC_STANDING || r->mode == TC_WALKING || r->mode == TC_RISING) r->stop_reason = TC_STOP_REQUEST;
        return true;
    }
    if (what == TC_REQ_ARM) {
        if (r->mode == TC_FAULT) REFUSE("in fault: clear it first");
        if (r->owner != TC_NOBODY && r->owner != from) {
            if (from != TC_APP) REFUSE("the app is in control");
            r->owner = from;                /* the app takes over, and the robot stops first */
            r->last_active_ms = r->last_command_ms = now;
            r->cmd = tc_command_velocity(0, 0, 0);
            r->halted = true; r->stand_pending = r->lost = false;
            r->stop_reason = TC_STOP_TAKEOVER;
            return true;
        }
        r->last_active_ms = now;
        if (r->mode != TC_DISARMED) return true;
        if (r->faults & TC_FAULT_BATTERY_CRITICAL) REFUSE("battery too low, or not connected");
        disarm(r);
        r->owner = from;
        r->arm_time = 0;
        r->outputs_on = true;
        r->last_command_ms = now;
        r->stop_reason = TC_STOP_NONE;
        r->servo_failures = 0;
        set_mode(r, TC_SEATED);
        return true;
    }
    if (what == TC_REQ_CLEAR_FAULT) {
        if (r->mode != TC_FAULT) return true;
        r->faults &= ~(uint32_t)(TC_FAULT_TILT | TC_FAULT_SERVO_BUS);
        r->tilt_time = 0; r->servo_failures = 0;
        disarm(r);
        return true;
    }
    if (r->owner == TC_NOBODY) REFUSE("not armed");
    if (r->owner != from) REFUSE(r->owner == TC_APP ? "the app is in control" : "ROS is in control");
    if (r->mode == TC_FAULT) REFUSE("in fault: clear it first");
    r->last_active_ms = r->last_command_ms = now;
    if (what == TC_REQ_STAND) {
        if (r->mode == TC_SITTING) REFUSE("sitting down: try again when seated");
        r->cmd = tc_command_velocity(0, 0, 0);
        r->halted = r->lost = false;
        r->stop_reason = TC_STOP_NONE;
        if (r->mode == TC_SEATED) r->stand_pending = true;
        return true;
    }
    if (r->mode == TC_SEATED) disarm(r);        /* already down: switch off and let go of control */
    else sit(r, TC_STOP_REQUEST, false);
    return true;
#undef REFUSE
}

bool tc_robot_emote(struct tc_robot *r, enum tc_source from, const char *name, size_t n, uint32_t now, const char **why)
{
    const char *unused;
    if (!why) why = &unused;
#define REFUSE(text) do { *why = text; return false; } while (0)
    if (r->owner == TC_NOBODY) REFUSE("not armed");
    if (r->owner != from) REFUSE(r->owner == TC_APP ? "the app is in control" : "ROS is in control");
    const uint8_t id = tc_emote_find(name, n);
    if (id == TC_EMOTE_NONE && n) REFUSE("no such emote. Try hello, bow, wiggle, pushups, threat, ripple, hula, twist, stomp or dance");
    if (id != TC_EMOTE_NONE) {
        if (r->mode == TC_WALKING) REFUSE("walking: stop first");
        if (r->mode != TC_STANDING) REFUSE("not standing");
        if (r->halted) REFUSE("stopped: ask to stand first");
        if (r->faults & TC_FAULT_IMU) REFUSE("the IMU does not answer");
        if (r->faults & (TC_FAULT_BATTERY_LOW | TC_FAULT_BATTERY_CRITICAL)) REFUSE("battery low");
    }
    *why = "ok";
    r->last_active_ms = now;
    r->emote_next = id; r->emote_wait = 0;
    if (r->emote) r->emote_fade = fminf(r->emote_fade, 0.999f);     /* below 1: fading out */
    return true;
#undef REFUSE
}

bool tc_robot_command(struct tc_robot *r, enum tc_source from, const struct tc_command *c, uint32_t now)
{
    if (from == TC_NOBODY || r->owner != from) return false;
    if (!isfinite(c->vx) || !isfinite(c->vy) || !isfinite(c->wz) || c->gait >= TC_GAIT_COUNT) return false;
    const float rest[] = {c->height, c->rx, c->ry, c->step_height, c->period, c->duty};
    for (unsigned i = 0; i < sizeof rest / sizeof *rest; i++) if (isinf(rest[i])) return false;
    for (int i = 0; i < TC_LEGS; i++) if (isinf(c->phase[i])) return false;
    r->cmd = *c;
    r->last_command_ms = r->last_active_ms = now;
    if (r->lost) { r->lost = false; r->stop_reason = TC_STOP_NONE; }       /* the owner is back: walk on */
    if (r->halted) r->cmd.vx = r->cmd.vy = r->cmd.wz = 0;
    return true;
}

static float pick(float asked, float otherwise) { return isnan(asked) ? otherwise : asked; }

static float limit(struct tc_robot *r, float v, float lo, float hi)
{
    float c = tc_clamp(v, lo, hi);
    r->command_limited |= c != v;
    return c;
}

/* The command with parameters filled in and every limit applied. */
static struct tc_motion resolve(struct tc_robot *r, bool may_walk)
{
    const struct tc_robot_config *p = &r->cfg;
    const struct tc_command *c = &r->cmd;
    struct tc_motion m = {0};
    r->command_limited = false;
    if (may_walk) {
        m.vx = limit(r, c->vx, -p->max_sideways, p->max_sideways);
        m.vy = limit(r, c->vy, -p->max_forward, p->max_forward);
        m.wz = limit(r, c->wz, -p->max_turn, p->max_turn);
    }
    if (r->forward_blocked && m.vy > 0) m.vy = 0;
    m.height = limit(r, pick(c->height, p->body_height), 0.050f, 0.100f);
    m.rx = limit(r, pick(c->rx, 0), -p->max_tilt_command, p->max_tilt_command);
    m.ry = limit(r, pick(c->ry, 0), -p->max_tilt_command, p->max_tilt_command);
    m.step_height = limit(r, pick(c->step_height, p->step_height), 0.010f, TC_STEP_MOST);
    while (m.step_height > 0.035f && !tc_gait_pose_ok(&m, p->reach)) { m.step_height -= 0.002f; r->command_limited = true; }     /* the legs are too short for this body height and step */

    int id = c->gait == TC_GAIT_DEFAULT ? p->gait_type : c->gait;
    struct tc_gait_def d = tc_gait_presets[id == TC_GAIT_CUSTOM ? TC_GAIT_TRIPOD : id];
    if (id == p->gait_type) {
        if (p->gait_period > 0) d.period = p->gait_period;
        if (p->gait_duty > 0) d.duty = p->gait_duty;
    }
    d.period = pick(c->period, d.period);
    d.duty = pick(c->duty, d.duty);
    if (id == TC_GAIT_CUSTOM) for (int i = 0; i < TC_LEGS; i++) d.phase[i] = pick(c->phase[i], p->gait_custom_phase[i]);
    if (memcmp(&d, &r->good_gait, sizeof d) == 0) r->gait_rejected = false;
    else if ((r->gait_rejected = !tc_gait_check(&d, p->reach)) == false) r->good_gait = d;
    m.gait = r->good_gait;
    return m;
}

static bool joint_move(struct tc_robot *r, float dt, float seconds)
{
    /* The joint limits form a convex set, so a straight line between two legal poses is legal. */
    r->move = fminf(1, r->move + dt / seconds);
    float u = r->move * r->move * (3 - 2 * r->move);
    for (int i = 0; i < TC_JOINTS; i++) r->q[i] = r->from[i] + u * (r->to[i] - r->from[i]);
    return r->move >= 1;
}

static void watch_battery(struct tc_robot *r, const struct tc_inputs *in, float dt)
{
    const float v = in->battery_ok ? in->battery : 0;
    r->warn_time = v < r->cfg.battery_warn ? r->warn_time + dt : 0;
    r->critical_time = v < r->cfg.battery_critical ? r->critical_time + dt : 0;
    if (r->warn_time >= 2) r->faults |= TC_FAULT_BATTERY_LOW;
    if (v > r->cfg.battery_warn + 0.2f) r->faults &= ~(uint32_t)TC_FAULT_BATTERY_LOW;
    if (r->critical_time >= 2) r->faults |= TC_FAULT_BATTERY_CRITICAL;
    if (v > r->cfg.battery_critical + 0.3f) r->faults &= ~(uint32_t)TC_FAULT_BATTERY_CRITICAL;
    if (r->faults & TC_FAULT_BATTERY_CRITICAL) {
        if (r->mode == TC_FAULT) { r->legs_on = 0; r->outputs_on = false; }     /* holding a pose would ruin the battery */
        else if (r->mode != TC_DISARMED) sit(r, TC_STOP_LOW_BATTERY, true);
    }
    r->buzzer = r->faults & (TC_FAULT_BATTERY_LOW | TC_FAULT_BATTERY_CRITICAL);
}

static void watch_obstacle(struct tc_robot *r, const struct tc_inputs *in, float dt)
{
    const float stop = r->cfg.obstacle_stop;
    if (in->vision_ok) r->faults &= ~(uint32_t)TC_FAULT_VISION; else r->faults |= TC_FAULT_VISION;
    r->clear_time = in->vision_ok && in->obstacle_clear && !in->obstacle_seen ? r->clear_time + dt : 0;
    if (in->vision_ok && in->obstacle_seen) {
        if (in->obstacle < stop) { r->obstacle_latched = true; r->backed = 0; }
        else if (in->obstacle > stop + OBSTACLE_CLEAR) r->obstacle_latched = false;
    } else if (r->obstacle_latched) {
        /* It may be closer than the sensor can see. Driving back proves there is room, and so does seeing the ground. */
        r->backed -= r->gait.v[1] * dt;
        if (r->backed > BACK_AWAY || r->clear_time >= CLEAR_TIME) r->obstacle_latched = false;
    }
    r->forward_blocked = r->obstacle_latched || (!in->vision_ok && r->cfg.require_vision);
}

static void walk(struct tc_robot *r, const struct tc_inputs *in, float dt, bool stopping)
{
    struct tc_motion m = resolve(r, !stopping && !r->halted && !r->lost && in->imu_ok);
    if (r->emote_next && !stopping) { m.vx = m.vy = m.wz = m.rx = m.ry = 0; m.height = TC_EMOTE_HEIGHT; }     /* get into the starting stance */
    if (stopping) { m.rx = r->gait.rx - r->gait.level_rx; m.ry = r->gait.ry - r->gait.level_ry; m.height = r->gait.height; }
    struct tc_level_config level = r->cfg.level;
    level.enabled = level.enabled && in->imu_ok && !stopping;
    tc_level_update(&r->level, &level, dt, m.rx, m.ry, in->rx, in->ry, r->gait.pose_held);
    r->gait.level_rx = r->level.rx; r->gait.level_ry = r->level.ry;
    r->gait.cfg = (struct tc_gait_config){r->cfg.reach, r->cfg.accel, r->cfg.turn_accel, r->cfg.stop_accel};
    tc_gait_tick(&r->gait, dt, &m, stopping || r->halted || r->lost, !stopping && !r->halted && !r->lost);
    r->command_limited |= r->gait.limited;
    memcpy(r->q, r->gait.q, sizeof r->q);
}

/* True while an emote sets the joints. The gait stands still underneath, so its stance is where every emote ends. */
static bool perform(struct tc_robot *r, float dt, bool leave)
{
    if (leave) { r->emote_next = TC_EMOTE_NONE; r->emote_fade = fminf(r->emote_fade, 0.999f); }
    if (!r->emote) {
        if (!r->emote_next) return false;
        bool ready = tc_gait_still(&r->gait) && !r->gait.active && tc_gait_centred(&r->gait) && fabsf(r->gait.height - TC_EMOTE_HEIGHT) < 1e-4f
            && fabsf(r->gait.rx - r->gait.level_rx) < 0.01f && fabsf(r->gait.ry - r->gait.level_ry) < 0.01f;
        if (!ready) {
            r->emote_wait += dt;
            if (r->emote_wait > EMOTE_WAIT) r->emote_next = TC_EMOTE_NONE;
            return false;
        }
        r->emote = r->emote_next; r->emote_next = TC_EMOTE_NONE;
        r->emote_time = 0; r->emote_fade = 1;
    }
    r->emote_time += dt;
    if (r->emote_fade < 1) r->emote_fade -= dt / EMOTE_FADE;
    const bool over = r->emote_fade <= 0 || r->emote_time >= tc_emote_length(r->emote);
    float q[TC_JOINTS], far = 0;
    if (over) memcpy(q, r->gait.q, sizeof q);
    else {
        struct tc_emote_pose p;
        tc_emote_at(r->emote, r->emote_time, &p);
        const float k = r->emote_fade * r->emote_fade * (3 - 2 * r->emote_fade);
        const float move[6] = {k * p.right, k * p.forward, k * p.up, k * p.yaw, k * p.pitch, k * p.roll};
        if (!tc_gait_lean(&r->gait, move, q)) { r->command_limited = true; return true; }        /* wait here for a moment that fits */
        /* The joint limits form a convex set, so a blend of two legal poses is legal. */
        for (int i = 0; i < TC_LEGS; i++) for (int j = 0; j < 3; j++) q[3 * i + j] += k * p.share[i] * (p.goal[i][j] - q[3 * i + j]);
    }
    for (int i = 0; i < TC_JOINTS; i++) far = fmaxf(far, fabsf(q[i] - r->q[i]));
    const float u = far > EMOTE_RATE * dt ? EMOTE_RATE * dt / far : 1;
    for (int i = 0; i < TC_JOINTS; i++) r->q[i] += u * (q[i] - r->q[i]);
    if (over && u >= 1) r->emote = TC_EMOTE_NONE;
    return true;
}

void tc_robot_tick(struct tc_robot *r, const struct tc_inputs *in, uint32_t now)
{
    const float dt = tc_clamp(in->dt, 0.001f, 0.05f);
    const bool on_legs = r->mode == TC_RISING || r->mode == TC_STANDING || r->mode == TC_WALKING || r->mode == TC_SITTING;
    r->mode_time += dt;

    if (in->imu_ok) r->faults &= ~(uint32_t)TC_FAULT_IMU; else r->faults |= TC_FAULT_IMU;
    bool tipped = in->imu_ok && on_legs && cosf(in->rx) * cosf(in->ry) < cosf(r->cfg.tilt_fault);
    r->tilt_time = tipped ? r->tilt_time + dt : 0;
    if (r->tilt_time >= 0.2f) fault(r, TC_FAULT_TILT);

    if (r->mode != TC_DISARMED) {
        r->servo_failures = in->servo_ok ? 0 : (uint8_t)(r->servo_failures + (r->servo_failures < 255));
        if (r->servo_failures >= 3) { fault(r, TC_FAULT_SERVO_BUS); r->legs_on = 0; r->outputs_on = false; }
    }
    watch_battery(r, in, dt);
    watch_obstacle(r, in, dt);
    r->gas_alarm = in->gas_alarm && r->cfg.gas_buzzer;

    if (r->emote || r->emote_next) r->last_active_ms = now;     /* the dance is longer than the idle limit */
    const float quiet = (float)(now - r->last_command_ms) * 1e-3f, idle = (float)(now - r->last_active_ms) * 1e-3f;
    const bool wants_motion = r->cmd.vx != 0 || r->cmd.vy != 0 || r->cmd.wz != 0;
    if ((r->mode == TC_WALKING || (r->mode == TC_STANDING && wants_motion)) && quiet > r->cfg.command_timeout && !r->halted && !r->lost) {
        r->lost = true;                     /* a gap in the radio link is common and short, so stop at once but keep standing */
        r->stop_reason = TC_STOP_COMMANDS_LOST;
        r->cmd.vx = r->cmd.vy = r->cmd.wz = 0;
    }
    if (r->mode != TC_WALKING && r->mode != TC_STANDING) r->lost = false;
    if (r->lost && quiet > r->cfg.lost_timeout) sit(r, TC_STOP_COMMANDS_LOST, true);
    if ((r->mode == TC_STANDING || r->mode == TC_SEATED || (r->mode == TC_WALKING && r->halted)) && idle > r->cfg.idle_timeout) sit(r, TC_STOP_IDLE, true);

    switch (r->mode) {
    case TC_DISARMED:
    case TC_FAULT:
        break;
    case TC_SEATED:
        r->arm_time += dt;
        if (r->legs_on != 0x3f) {
            for (int i = 0; i < TC_LEGS; i++) if (r->arm_time >= LEG_ON_TIME * (float)(i + 1)) r->legs_on |= (uint8_t)(1u << i);
        } else if (r->stand_pending) {
            r->stand_pending = false;
            struct tc_motion m = resolve(r, false);
            m.rx = m.ry = 0;
            const struct tc_gait_config g = {r->cfg.reach, r->cfg.accel, r->cfg.turn_accel, r->cfg.stop_accel};
            memset(&r->level, 0, sizeof r->level);
            if (tc_gait_reset(&r->gait, &g, &m)) {
                memcpy(r->from, r->q, sizeof r->from);
                memcpy(r->to, r->gait.q, sizeof r->to);
                r->move = 0;
                set_mode(r, TC_RISING);
            }
        }
        break;
    case TC_RISING:
        if (joint_move(r, dt, RISE_TIME)) set_mode(r, TC_STANDING);
        break;
    case TC_STANDING:
    case TC_WALKING: {
        if (perform(r, dt, wants_motion || r->halted || !in->imu_ok)) { if (r->mode != TC_STANDING) set_mode(r, TC_STANDING); break; }
        walk(r, in, dt, false);
        bool walking = r->gait.v[0] != 0 || r->gait.v[1] != 0 || r->gait.v[2] != 0;
        if (walking != (r->mode == TC_WALKING)) set_mode(r, walking ? TC_WALKING : TC_STANDING);
        break;
    }
    case TC_SITTING:
        if (!r->sit_settled) {              /* finish the stop first, so all six feet are down */
            if (perform(r, dt, true)) break;
            walk(r, in, dt, true);
            if (!tc_gait_still(&r->gait) && r->mode_time < SETTLE_LIMIT) break;
            r->sit_settled = true;
            memcpy(r->from, r->q, sizeof r->from);
            r->move = 0;
            break;
        }
        seat_target(r->to);
        if (joint_move(r, dt, SIT_TIME)) {
            if (r->disarm_after) disarm(r); else { set_mode(r, TC_SEATED); r->halted = false; }
        }
        break;
    }
}

bool tc_robot_beep(const struct tc_robot *r, uint32_t now)
{
    const uint32_t t = now % 1000;
    return r->gas_alarm ? t < 560 && t % 160 < 80 : r->buzzer && t < 100;
}

float tc_robot_height(const struct tc_robot *r)
{
    if (r->mode == TC_STANDING || r->mode == TC_WALKING || (r->mode == TC_SITTING && !r->sit_settled)) return r->gait.height;
    float down = 0;
    for (int i = 0; i < TC_LEGS; i++) {
        float foot[3];
        tc_leg_fk(i, r->q + 3 * i, foot);
        down -= foot[2] / TC_LEGS;
    }
    return fmaxf(BELLY, down + TC_FOOT_R);
}

bool tc_robot_may_save(const struct tc_robot *r) { return r->mode == TC_DISARMED; }

void tc_robot_config_defaults(struct tc_robot_config *c)
{
    *c = (struct tc_robot_config){
        .gait_type = TC_GAIT_TRIPOD, .gait_custom_phase = {0, 0.5f, 0, 0.5f, 0, 0.5f}, .step_height = 0.018f,
        .body_height = 0.066f, .reach = 0.075f,
        .max_forward = 0.12f, .max_sideways = 0.10f, .max_turn = 0.8f, .max_tilt_command = 15 * TC_DEG,
        .accel = 0.25f, .turn_accel = 3.0f, .stop_accel = 0.5f,
        .level = {true, 0.3f, 2.0f, 8 * TC_DEG},
        .command_timeout = 0.3f, .lost_timeout = 5, .idle_timeout = 30, .battery_warn = 7.0f, .battery_critical = 6.6f,
        .tilt_fault = DEG30, .obstacle_stop = 0.30f, .require_vision = true, .gas_buzzer = true,
    };
}
