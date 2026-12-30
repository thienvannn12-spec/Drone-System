#include "position_hold.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.017453292519943295f
#define RAD_TO_DEG 57.29577951308232f
#define GRAVITY 9.80665f

static float Limit(float value, float low, float high)
{
    return fmaxf(low, fminf(high, value));
}

static float Norm(float n, float e)
{
    return sqrtf(n * n + e * e);
}

static void LimitVector(float *n, float *e, float maximum)
{
    float length = Norm(*n, *e);
    if (length > maximum) {
        float scale = maximum / length;
        *n *= scale;
        *e *= scale;
    }
}

static float StickDeadband(float value, float deadband)
{
    value = Limit(value, -1.0f, 1.0f);
    if (fabsf(value) <= deadband)
        return 0.0f;
    return copysignf((fabsf(value) - deadband) / (1.0f - deadband), value);
}

PosHoldConfig_t PosHold_DefaultConfig(void)
{
    return (PosHoldConfig_t){
        .max_speed = 2.0f,
        .reference_accel = 0.7f,
        .max_accel = 1.5f,
        .max_tilt_deg = 10.0f,
        .position_p = 0.6f,
        .velocity_p = 1.2f,
        .velocity_i = 0.15f,
        .integral_limit = 0.5f,
        .max_target_lead = 3.0f,
        .stop_speed = 0.2f,
        .stick_deadband = 0.05f,
        .max_nav_age_ms = 500u,
        .max_yaw_age_ms = 100u
    };
}

static uint8_t ConfigValid(const PosHoldConfig_t *c)
{
    return isfinite(c->max_speed) && c->max_speed > 0.0f && c->max_speed <= 20.0f &&
        isfinite(c->reference_accel) && c->reference_accel > 0.0f &&
        c->reference_accel <= c->max_accel &&
        isfinite(c->max_accel) && c->max_accel > 0.0f && c->max_accel <= 20.0f &&
        isfinite(c->max_tilt_deg) && c->max_tilt_deg > 0.0f && c->max_tilt_deg <= 35.0f &&
        isfinite(c->position_p) && c->position_p > 0.0f && c->position_p <= 10.0f &&
        isfinite(c->velocity_p) && c->velocity_p > 0.0f && c->velocity_p <= 20.0f &&
        isfinite(c->velocity_i) && c->velocity_i >= 0.0f && c->velocity_i <= 10.0f &&
        isfinite(c->integral_limit) && c->integral_limit >= 0.0f && c->integral_limit <= 20.0f &&
        isfinite(c->max_target_lead) && c->max_target_lead > 0.0f && c->max_target_lead <= 100.0f &&
        isfinite(c->stop_speed) && c->stop_speed > 0.0f && c->stop_speed <= c->max_speed &&
        isfinite(c->stick_deadband) && c->stick_deadband >= 0.0f && c->stick_deadband < 0.5f &&
        c->max_nav_age_ms > 0u && c->max_nav_age_ms <= 1000u &&
        c->max_yaw_age_ms > 0u && c->max_yaw_age_ms <= 500u;
}

void PosHold_Reset(PosHold_t *s)
{
    if (s == NULL)
        return;
    s->output = (PosHoldOutput_t){0};
    s->target_north = s->target_east = 0.0f;
    s->reference_vn = s->reference_ve = 0.0f;
    s->integral_n = s->integral_e = 0.0f;
    s->acquired = 0u;
}

void PosHold_Init(PosHold_t *s, const PosHoldConfig_t *config)
{
    if (s == NULL)
        return;
    memset(s, 0, sizeof(*s));
    s->config = config != NULL ? *config : PosHold_DefaultConfig();
    s->config_valid = ConfigValid(&s->config);
}

static void Invalidate(PosHold_t *s, PosHoldReason_t reason)
{
    PosHold_Reset(s);
    s->output.reason = reason;
}

void PosHold_Update(PosHold_t *s, const PosHoldInput_t *in, float dt)
{
    if (s == NULL)
        return;
    if (!s->config_valid) {
        Invalidate(s, POS_HOLD_BAD_CONFIG);
        return;
    }
    if (in == NULL || !isfinite(dt) || dt <= 0.0f || dt > 0.05f) {
        Invalidate(s, POS_HOLD_BAD_INPUT);
        return;
    }
    if (!in->enabled || !in->armed) {
        Invalidate(s, POS_HOLD_DISABLED);
        return;
    }
    const PosHoldConfig_t *c = &s->config;
    if (!in->nav_valid ||
        (uint32_t)(in->now_ms - in->nav_tick_ms) > c->max_nav_age_ms) {
        Invalidate(s, POS_HOLD_NO_NAV);
        return;
    }
    if (!in->yaw_valid ||
        (uint32_t)(in->now_ms - in->yaw_tick_ms) > c->max_yaw_age_ms) {
        Invalidate(s, POS_HOLD_NO_YAW);
        return;
    }
    if (!isfinite(in->north) || !isfinite(in->east) ||
        fabsf(in->north) > 20000.0f || fabsf(in->east) > 20000.0f ||
        !isfinite(in->velocity_north) || !isfinite(in->velocity_east) ||
        fabsf(in->velocity_north) > 50.0f || fabsf(in->velocity_east) > 50.0f ||
        !isfinite(in->yaw_deg) || fabsf(in->yaw_deg) > 360.0f ||
        !isfinite(in->stick_forward) || !isfinite(in->stick_right) ||
        fabsf(in->stick_forward) > 1.0f || fabsf(in->stick_right) > 1.0f) {
        Invalidate(s, POS_HOLD_BAD_INPUT);
        return;
    }

    float forward = StickDeadband(in->stick_forward, c->stick_deadband);
    float right = StickDeadband(in->stick_right, c->stick_deadband);
    LimitVector(&forward, &right, 1.0f);
    uint8_t moving = forward != 0.0f || right != 0.0f;

    /* Never capture a target with a deflected stick after startup/data loss. */
    if (!s->acquired) {
        if (moving) {
            s->output = (PosHoldOutput_t){.mode = POS_HOLD_WAIT_CENTER};
            return;
        }
        s->target_north = in->north;
        s->target_east = in->east;
        s->acquired = 1u;
    }

    float yaw = in->yaw_deg * DEG_TO_RAD;
    float cy = cosf(yaw), sy = sinf(yaw);
    /* Recompute from CURRENT yaw: turning the nose turns the requested path. */
    float desired_n = c->max_speed * (cy * forward - sy * right);
    float desired_e = c->max_speed * (sy * forward + cy * right);
    float delta_n = desired_n - s->reference_vn;
    float delta_e = desired_e - s->reference_ve;
    LimitVector(&delta_n, &delta_e, c->reference_accel * dt);
    float old_vn = s->reference_vn, old_ve = s->reference_ve;
    s->reference_vn += delta_n;
    s->reference_ve += delta_e;
    s->target_north += 0.5f * (old_vn + s->reference_vn) * dt;
    s->target_east += 0.5f * (old_ve + s->reference_ve) * dt;

    float reference_speed = Norm(s->reference_vn, s->reference_ve);
    /* Prevent unreachable moving targets running far ahead. Only shorten
     * along-track lead; NEVER re-anchor the lateral target each GPS sample. */
    if (reference_speed > 0.001f) {
        float un = s->reference_vn / reference_speed;
        float ue = s->reference_ve / reference_speed;
        float lead = (s->target_north - in->north) * un +
                     (s->target_east - in->east) * ue;
        if (lead > c->max_target_lead) {
            s->target_north -= (lead - c->max_target_lead) * un;
            s->target_east -= (lead - c->max_target_lead) * ue;
        }
    }

    float target_vn = s->reference_vn + c->position_p * (s->target_north - in->north);
    float target_ve = s->reference_ve + c->position_p * (s->target_east - in->east);
    LimitVector(&target_vn, &target_ve, c->max_speed);
    float error_n = target_vn - in->velocity_north;
    float error_e = target_ve - in->velocity_east;
    float next_in = s->integral_n + c->velocity_i * error_n * dt;
    float next_ie = s->integral_e + c->velocity_i * error_e * dt;
    LimitVector(&next_in, &next_ie, c->integral_limit);

    float accel_n = delta_n / dt + c->velocity_p * error_n + next_in;
    float accel_e = delta_e / dt + c->velocity_p * error_e + next_ie;
    float accel_limit = fminf(c->max_accel, GRAVITY * tanf(c->max_tilt_deg * DEG_TO_RAD));
    /* Conditional integration with radial anti-windup. */
    if (Norm(accel_n, accel_e) <= accel_limit ||
        accel_n * error_n + accel_e * error_e < 0.0f) {
        s->integral_n = next_in;
        s->integral_e = next_ie;
    }
    accel_n = delta_n / dt + c->velocity_p * error_n + s->integral_n;
    accel_e = delta_e / dt + c->velocity_p * error_e + s->integral_e;
    LimitVector(&accel_n, &accel_e, accel_limit);

    float accel_forward = cy * accel_n + sy * accel_e;
    float accel_right = -sy * accel_n + cy * accel_e;
    /* FRD convention; exact coupled tilt for the desired horizontal thrust. */
    s->output = (PosHoldOutput_t){
        .roll_deg = atan2f(accel_right, sqrtf(GRAVITY * GRAVITY +
                                           accel_forward * accel_forward)) * RAD_TO_DEG,
        .pitch_deg = -atan2f(accel_forward, GRAVITY) * RAD_TO_DEG,
        .accel_north = accel_n,
        .accel_east = accel_e,
        .target_north = s->target_north,
        .target_east = s->target_east,
        .velocity_target_north = target_vn,
        .velocity_target_east = target_ve,
        .mode = moving ? POS_HOLD_MOVE :
            ((reference_speed > 0.01f ||
              Norm(in->velocity_north, in->velocity_east) > c->stop_speed) ?
             POS_HOLD_BRAKE : POS_HOLD_LOCK),
        .reason = POS_HOLD_OK,
        .active = 1u
    };
}

float PosHold_Stick(uint16_t pwm)
{
    return Limit(((float)pwm - 1500.0f) / 500.0f, -1.0f, 1.0f);
}

uint8_t PosHold_LocalNE(double lat, double lon, double origin_lat, double origin_lon,
                        float *north, float *east)
{
    const double rad = 0.017453292519943295;
    if (north == NULL || east == NULL || !isfinite(lat) || !isfinite(lon) ||
        !isfinite(origin_lat) || !isfinite(origin_lon) ||
        fabs(lat) >= 85.0 || fabs(origin_lat) >= 85.0 ||
        fabs(lon) > 180.0 || fabs(origin_lon) > 180.0)
        return 0u;
    double dlon = lon - origin_lon;
    if (dlon > 180.0) dlon -= 360.0;
    if (dlon < -180.0) dlon += 360.0;
    double n = (lat - origin_lat) * rad * 6378137.0;
    double e = dlon * rad * 6378137.0 * cos(origin_lat * rad);
    if (n * n + e * e > 20000.0 * 20000.0)
        return 0u;
    *north = (float)n;
    *east = (float)e;
    return 1u;
}
