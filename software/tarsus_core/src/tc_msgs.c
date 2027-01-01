#include "tarsus/tc_msgs.h"
#include <math.h>
#include <string.h>

#define BODY "base_forward"

const char *const tc_joint_names[TC_JOINTS] = {
    "joint_coxa_rf", "joint_femur_rf", "joint_tibia_rf", "joint_coxa_rm", "joint_femur_rm", "joint_tibia_rm",
    "joint_coxa_rr", "joint_femur_rr", "joint_tibia_rr", "joint_coxa_lf", "joint_femur_lf", "joint_tibia_lf",
    "joint_coxa_lm", "joint_femur_lm", "joint_tibia_lm", "joint_coxa_lr", "joint_femur_lr", "joint_tibia_lr",
};

static void header(struct tc_writer *w, uint8_t *buf, size_t cap, struct tc_stamp t, const char *frame)
{
    tc_write_begin(w, buf, cap);
    tc_write_u32(w, (uint32_t)t.sec);
    tc_write_u32(w, t.nanosec);
    tc_write_str(w, frame);
}

size_t tc_msg_joint_state(uint8_t *buf, size_t cap, struct tc_stamp t, const float q[TC_JOINTS])
{
    struct tc_writer w;
    header(&w, buf, cap, t, "");
    tc_write_u32(&w, TC_JOINTS);
    for (int i = 0; i < TC_JOINTS; i++) tc_write_str(&w, tc_joint_names[i]);
    tc_write_u32(&w, TC_JOINTS);
    for (int i = 0; i < TC_JOINTS; i++) tc_write_f64(&w, (double)q[i]);
    tc_write_u32(&w, 0);        /* velocity and effort are not known */
    tc_write_u32(&w, 0);
    return tc_write_end(&w);
}

static void vector(struct tc_writer *w, const float cad[3])
{
    tc_write_f64(w, (double)cad[1]);
    tc_write_f64(w, (double)-cad[0]);
    tc_write_f64(w, (double)cad[2]);
}

static void covariance(struct tc_writer *w, double x, double y, double z)
{
    const double d[9] = {x, 0, 0, 0, y, 0, 0, 0, z};
    for (int i = 0; i < 9; i++) tc_write_f64(w, d[i]);
}

size_t tc_msg_imu(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_telemetry *m)
{
    struct tc_writer w;
    header(&w, buf, cap, t, BODY);
    vector(&w, &m->quat[1]);    /* turning both frames by 90 degrees turns the axis and keeps the angle */
    tc_write_f64(&w, (double)m->quat[0]);
    covariance(&w, 1e-3, 1e-3, 1e3);    /* yaw drifts. All covariances are assumed, not measured */
    vector(&w, m->gyro);
    covariance(&w, 1e-4, 1e-4, 1e-4);
    vector(&w, m->accel);
    covariance(&w, 1e-1, 1e-1, 1e-1);
    return tc_write_end(&w);
}

size_t tc_msg_battery(uint8_t *buf, size_t cap, struct tc_stamp t, float volts)
{
    struct tc_writer w;
    header(&w, buf, cap, t, "");
    tc_write_f32(&w, volts);
    for (int i = 0; i < 6; i++) tc_write_f32(&w, NAN);  /* temperature, current, charge, capacity, design capacity, percentage */
    tc_write_u8(&w, 0);                                 /* status unknown */
    tc_write_u8(&w, 0);                                 /* health unknown */
    tc_write_u8(&w, 3);                                 /* LiPo */
    tc_write_u8(&w, isfinite(volts));                   /* present */
    tc_write_u32(&w, 0);
    tc_write_u32(&w, 0);
    tc_write_str(&w, "");
    tc_write_str(&w, "");
    return tc_write_end(&w);
}

size_t tc_msg_foot_loads(uint8_t *buf, size_t cap, struct tc_stamp t, const float load[TC_LEGS])
{
    struct tc_writer w;
    header(&w, buf, cap, t, "");
    for (int i = 0; i < TC_LEGS; i++) tc_write_f32(&w, load[i]);
    return tc_write_end(&w);
}

static uint8_t gait_id(const struct tc_robot *r)
{
    if (r->gait_rejected || r->cmd.gait == TC_GAIT_DEFAULT) return (uint8_t)r->cfg.gait_type;
    return r->cmd.gait;
}

size_t tc_msg_status(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_robot *r, const struct tc_telemetry *m)
{
    struct tc_writer w;
    float rx, ry;
    struct tc_attitude a = {.started = m->imu_ok};
    memcpy(a.q, m->quat, sizeof a.q);
    tc_attitude_tilt(&a, &rx, &ry);
    const bool up = r->mode == TC_STANDING || r->mode == TC_WALKING || r->mode == TC_SITTING;
    header(&w, buf, cap, t, BODY);
    tc_write_u8(&w, r->mode);
    tc_write_u8(&w, r->owner);
    tc_write_u32(&w, r->faults);
    tc_write_str(&w, tc_stop_reason_text(r->stop_reason));
    tc_write_u8(&w, gait_id(r));
    tc_write_f32(&w, up ? r->gait.v[1] : 0);
    tc_write_f32(&w, up ? -r->gait.v[0] : 0);
    tc_write_f32(&w, up ? r->gait.v[2] : 0);
    tc_write_f32(&w, up ? r->gait.height : 0);
    tc_write_f32(&w, ry);
    tc_write_f32(&w, -rx);
    tc_write_f32(&w, m->battery);
    tc_write_f32(&w, m->obstacle_seen ? m->obstacle : NAN);
    tc_write_u8(&w, r->command_limited);
    tc_write_u8(&w, r->gait_rejected);
    tc_write_u8(&w, r->forward_blocked);
    tc_write_u8(&w, r->cfg.level.enabled && m->imu_ok);
    tc_write_u8(&w, m->vision_ok);
    tc_write_u8(&w, m->clock_ok);
    tc_write_u32(&w, m->servo_errors);
    tc_write_u32(&w, r->gait.ik_errors);
    tc_write_str(&w, tc_emote_name(r->emote));
    return tc_write_end(&w);
}

size_t tc_msg_gas(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_gas *g, float alarm)
{
    struct tc_writer w;
    header(&w, buf, cap, t, "gas_link");
    tc_write_u8(&w, g->state);
    tc_write_f32(&w, g->volts);
    tc_write_f32(&w, g->state >= TC_GAS_CLEAR ? g->ratio : NAN);
    tc_write_f32(&w, g->state >= TC_GAS_CLEAR ? g->ppm : NAN);
    tc_write_f32(&w, alarm);
    return tc_write_end(&w);
}

size_t tc_msg_float(uint8_t *buf, size_t cap, float v)
{
    struct tc_writer w;
    tc_write_begin(&w, buf, cap);
    tc_write_f32(&w, v);
    return tc_write_end(&w);
}

size_t tc_msg_compressed_image_head(uint8_t *buf, size_t cap, struct tc_stamp t, const char *frame, uint32_t size)
{
    struct tc_writer w;
    header(&w, buf, cap, t, frame);
    tc_write_str(&w, "jpeg");
    tc_write_u32(&w, size);
    return tc_write_end(&w);
}

size_t tc_msg_depth_image_head(uint8_t *buf, size_t cap, struct tc_stamp t, const char *frame, uint32_t rows, uint32_t cols)
{
    struct tc_writer w;
    header(&w, buf, cap, t, frame);
    tc_write_u32(&w, rows);
    tc_write_u32(&w, cols);
    tc_write_str(&w, "8UC1");
    tc_write_u8(&w, 0);
    tc_write_u32(&w, cols);
    tc_write_u32(&w, rows * cols);
    return tc_write_end(&w);
}

size_t tc_msg_trigger_reply(uint8_t *buf, size_t cap, bool success, const char *message)
{
    struct tc_writer w;
    tc_write_begin(&w, buf, cap);
    tc_write_u8(&w, success);
    tc_write_str(&w, message);
    return tc_write_end(&w);
}

bool tc_msg_read_twist(const uint8_t *buf, size_t len, struct tc_command *out)
{
    struct tc_reader r;
    double v[6];
    tc_read_begin(&r, buf, len);
    for (int i = 0; i < 6; i++) v[i] = tc_read_f64(&r);
    if (!r.ok) return false;
    *out = tc_command_velocity((float)-v[1], (float)v[0], (float)v[5]);
    return true;
}

bool tc_msg_read_body_command(const uint8_t *buf, size_t len, struct tc_command *out)
{
    struct tc_reader r;
    float v[6];
    struct tc_command c;
    tc_read_begin(&r, buf, len);
    for (int i = 0; i < 6; i++) v[i] = tc_read_f32(&r);
    c.vx = -v[1]; c.vy = v[0]; c.wz = v[2];
    c.height = v[3]; c.ry = v[4]; c.rx = -v[5];
    c.gait = tc_read_u8(&r);
    c.step_height = tc_read_f32(&r);
    c.period = tc_read_f32(&r);
    c.duty = tc_read_f32(&r);
    for (int i = 0; i < TC_LEGS; i++) c.phase[i] = tc_read_f32(&r);
    if (!r.ok) return false;
    *out = c;
    return true;
}

const char *tc_msg_read_emote(const uint8_t *buf, size_t len, size_t *n)
{
    struct tc_reader r;
    tc_read_begin(&r, buf, len);
    const char *s = tc_read_str(&r, n);
    return r.ok ? s : NULL;
}

float tc_foot_load(float share)
{
    /* 10 k pull-up to the reference, sensor to ground: share = R / (R + 10k). 1 - share rises with load. */
    return isfinite(share) ? tc_clamp((0.98f - share) / 0.98f, 0, 1) : 0;
}
