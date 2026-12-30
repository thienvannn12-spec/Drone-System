#ifndef POSITION_HOLD_H
#define POSITION_HOLD_H

#include <stdint.h>

/* Independent horizontal controller. SI units throughout: m, m/s, m/s^2.
 * Navigation frame: north/east. Body frame: forward/right/down.
 * yaw: degrees clockwise from true north, roll: right wing down positive,
 * pitch: nose up positive. Board/RC polarity must be mapped by the caller.
 * Call from ONE task, using a coherent navigation/RC/attitude snapshot.
 * This module is not connected to the motors or to the altitude controller. */

typedef enum {
    POS_HOLD_OFF = 0,
    POS_HOLD_WAIT_CENTER,
    POS_HOLD_MOVE,
    POS_HOLD_BRAKE,
    POS_HOLD_LOCK
} PosHoldMode_t;

typedef enum {
    POS_HOLD_OK = 0,
    POS_HOLD_DISABLED,
    POS_HOLD_NO_NAV,
    POS_HOLD_NO_YAW,
    POS_HOLD_BAD_INPUT,
    POS_HOLD_BAD_CONFIG
} PosHoldReason_t;

typedef struct {
    float max_speed;             /* m/s, radial limit including diagonal RC */
    float reference_accel;       /* m/s^2, limits acceleration/braking of target */
    float max_accel;             /* m/s^2, horizontal acceleration vector limit */
    float max_tilt_deg;          /* degrees, total tilt limit */
    float position_p;            /* 1/s, position error -> velocity correction */
    float velocity_p;            /* 1/s, velocity error -> acceleration */
    float velocity_i;            /* 1/s^2, steady wind compensation */
    float integral_limit;        /* m/s^2, vector limit */
    float max_target_lead;       /* m, bounds moving target lead along motion */
    float stop_speed;            /* m/s, brake -> lock status threshold */
    float stick_deadband;        /* normalized, e.g. .05 = +/-25 RC units */
    uint32_t max_nav_age_ms;
    uint32_t max_yaw_age_ms;
} PosHoldConfig_t;

typedef struct {
    float north, east;
    float velocity_north, velocity_east;
    float yaw_deg;
    float stick_forward, stick_right; /* [-1,1], before deadband */
    uint32_t now_ms, nav_tick_ms, yaw_tick_ms;
    uint8_t nav_valid;            /* caller checks fix, accuracy and velocity */
    uint8_t yaw_valid;            /* independent yaw estimate, NOT GPS course */
    uint8_t enabled;
    uint8_t armed;
} PosHoldInput_t;

typedef struct {
    float roll_deg, pitch_deg;
    float accel_north, accel_east;
    float target_north, target_east;
    float velocity_target_north, velocity_target_east;
    PosHoldMode_t mode;
    PosHoldReason_t reason;
    uint8_t active;               /* only use angle outputs when active == 1 */
} PosHoldOutput_t;

typedef struct {
    PosHoldConfig_t config;
    PosHoldOutput_t output;
    float target_north, target_east;
    float reference_vn, reference_ve;
    float integral_n, integral_e;
    uint8_t acquired;
    uint8_t config_valid;
} PosHold_t;

/* Conservative starting values for simulation, NOT flight-tuned gains. */
PosHoldConfig_t PosHold_DefaultConfig(void);
void PosHold_Init(PosHold_t *state, const PosHoldConfig_t *config);
void PosHold_Reset(PosHold_t *state);
void PosHold_Update(PosHold_t *state, const PosHoldInput_t *input, float dt);

/* 1000 -> -1, 1500 -> 0, 2000 -> +1. Caller sets each RC polarity. */
float PosHold_Stick(uint16_t pwm);

/* Local tangent-plane conversion; use a FIXED origin near takeoff.
 * Lat/lon must retain double or integer E7 precision at the GPS parser.
 * Intended for local flights, away from poles; rejects range >20 km. */
uint8_t PosHold_LocalNE(double lat_deg, double lon_deg,
                        double origin_lat_deg, double origin_lon_deg,
                        float *north_m, float *east_m);

#endif
