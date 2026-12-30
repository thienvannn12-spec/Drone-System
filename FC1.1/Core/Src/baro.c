#include "baro.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define BARO_VEL_TAU       0.30f
#define THROTTLE_CUTOFF    1050.0f
#define ALT_CORRECTION     100.0f

#define ALT_SPEED_UP       50.0f
#define ALT_SPEED_DOWN    -30.0f
#define ALT_OFFSET_RATE    20.0f

#define KAL_Q              100.0f
#define KAL_R              1600.0f
#define KAL_BIAS_Q         0.01f

#define ALT_D_LPF_FC 5.0f

volatile BaroData_t baro_data = {0};

AltHold_t alt_hold = {
    .base_throttle = 1000.0f,
    .output_throttle = 1000.0f
};

float baro_p0 = 0.0f;
float alt_acc = 0.0f;

float kalman_height = 0.0f;
float kalman_velocity = 0.0f;
float kalman_acc_bias = 0.0f;
uint8_t kalman_ready = 0;

float h_Kp = 5.0f;
float v_Kp = 0.5f;
float v_Ki = 0.001f;
float v_Kd = 0.0f;

float alt_v_target = 0.0f;
float velocity_P = 0.0f;
float alt_I = 0.0f;
float velocity_D = 0.0f;

static float velocity_before = 0.0f;
static float velocity_D_filter = 0.0f;
static uint8_t velocity_D_ready = 0;

static uint8_t ref_started = 0;
static uint32_t ref_start_ms = 0;
static uint16_t ref_count = 0;
static double ref_sum = 0.0;

static uint8_t vel_started = 0;
static uint32_t vel_tick = 0;
static float vel_height = 0.0f;
static float vel_filtered = 0.0f;

static uint32_t kal_tick = 0;
static float P[3][3];


static float Limit(float x, float low, float high)
{
    if (x < low) return low;
    if (x > high) return high;
    return x;
}

static void PID_Reset(void)
{
    alt_v_target = 0.0f;
    velocity_P = 0.0f;
    alt_I = 0.0f;

    velocity_D = 0.0f;
    velocity_before = 0.0f;
    velocity_D_filter = 0.0f;
    velocity_D_ready = 0;
}

static void Kal_Reset(void)
{
    kalman_height = 0.0f;
    kalman_velocity = 0.0f;
    kalman_acc_bias = 0.0f;
    kalman_ready = 0;
    kal_tick = 0;

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            P[i][j] = 0.0f;

    P[0][0] = 10000.0f;
    P[1][1] = 10000.0f;
    P[2][2] = 2500.0f;
}

void Baro_Reset(void)
{
    baro_data = (BaroData_t){0};

    baro_p0 = 0.0f;
    alt_acc = 0.0f;

    ref_started = 0;
    ref_start_ms = 0;
    ref_count = 0;
    ref_sum = 0.0;

    vel_started = 0;
    vel_tick = 0;
    vel_height = 0.0f;
    vel_filtered = 0.0f;

    alt_hold = (AltHold_t){
        .base_throttle = 1000.0f,
        .output_throttle = 1000.0f
    };

    Kal_Reset();
    PID_Reset();
}


uint8_t Baro_Calibrate(float pressure, uint32_t now_ms)
{
    if (!isfinite(pressure) || pressure < 30000.0f ||
        pressure > 125000.0f)
        return 0;

    if (baro_p0 > 0.0f)
        return 1;

    if (!ref_started)
    {
        ref_started = 1;
        ref_start_ms = now_ms;
    }

    if ((uint32_t)(now_ms - ref_start_ms) < BARO_WARMUP_MS)
        return 0;

    ref_sum += pressure;
    ref_count++;

    if (ref_count < BARO_REFERENCE_SAMPLES)
        return 0;

    baro_p0 = (float)(ref_sum / ref_count);
    return 1;
}


// Task01: van toc tu hai mau do cao moi, chi dung de doi chieu.
float Baro_Vel(float height, uint32_t now_ms)
{
    if (!isfinite(height))
    {
        vel_started = 0;
        vel_filtered = 0.0f;
        return 0.0f;
    }

    uint32_t elapsed = (uint32_t)(now_ms - vel_tick);

    if (!vel_started || elapsed > BARO_MAX_AGE_MS)
    {
        vel_started = 1;
        vel_height = height;
        vel_tick = now_ms;
        vel_filtered = 0.0f;
        return 0.0f;
    }

    if (elapsed == 0u)
        return vel_filtered;

    float dt = elapsed * 0.001f;
    float velocity = (height - vel_height) / dt;
    float alpha = dt / (BARO_VEL_TAU + dt);

    vel_filtered += alpha * (velocity - vel_filtered);

    vel_height = height;
    vel_tick = now_ms;

    return vel_filtered;
}


// Task00: ax, ay, az theo g; roll/pitch theo do; dau ra m/s2.
void Alt_Acc(float ax, float ay, float az,
             float roll_deg, float pitch_deg)
{
    float r = roll_deg * 0.01745329252f;
    float p = pitch_deg * 0.01745329252f;

    float vertical_g = -ax * sinf(p)
                     + ay * sinf(r) * cosf(p)
                     + az * cosf(r) * cosf(p);

    alt_acc = (vertical_g - 1.0f) * 980.665f;
}


// Task00: du doan moi vong IMU; hieu chinh moi mau baro mot lan.
void Baro_Kal(float acceleration, float dt)
{
    BaroData_t sensor;

    taskENTER_CRITICAL();
    sensor = baro_data;
    taskEXIT_CRITICAL();

    if (!sensor.ready || !isfinite(sensor.height_raw) ||
        (uint32_t)(HAL_GetTick() - sensor.tick) > BARO_MAX_AGE_MS ||
        !isfinite(acceleration) || !isfinite(dt) ||
        dt <= 0.0f || dt > 0.02f)
    {
        kalman_ready = 0;
        return;
    }

    if (!kalman_ready)
    {
        Kal_Reset();

        kalman_height = sensor.height_raw;
        kal_tick = sensor.tick;
        kalman_ready = 1;
        return;
    }

    float dt2 = dt * dt;
    float dt3 = dt2 * dt;
    float acc = acceleration - kalman_acc_bias;

    kalman_height += kalman_velocity * dt + 0.5f * acc * dt2;
    kalman_velocity += acc * dt;

    float F[3][3] = {
        {1.0f, dt, -0.5f * dt2},
        {0.0f, 1.0f, -dt},
        {0.0f, 0.0f, 1.0f}
    };

    float temp[3][3] = {0};
    float predicted[3][3] = {0};

    // P du doan = F * P * F' + Q.
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                temp[i][j] += F[i][k] * P[k][j];

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            for (int k = 0; k < 3; k++)
                predicted[i][j] += temp[i][k] * F[j][k];

    predicted[0][0] += KAL_Q * dt3 / 3.0f;
    predicted[0][1] += KAL_Q * dt2 / 2.0f;
    predicted[1][0] += KAL_Q * dt2 / 2.0f;
    predicted[1][1] += KAL_Q * dt;
    predicted[2][2] += KAL_BIAS_Q * dt;

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            P[i][j] = predicted[i][j];

    if (sensor.tick != kal_tick)
    {
        float s = predicted[0][0] + KAL_R;

        if (!isfinite(s) || s <= 0.0f)
        {
            kalman_ready = 0;
            return;
        }

        float K[3] = {
            predicted[0][0] / s,
            predicted[1][0] / s,
            predicted[2][0] / s
        };

        float error = sensor.height_raw - kalman_height;

        kalman_height += K[0] * error;
        kalman_velocity += K[1] * error;
        kalman_acc_bias += K[2] * error;

        // Cap nhat P theo dang Joseph.
        float A[3][3] = {
            {1.0f - K[0], 0.0f, 0.0f},
            {-K[1], 1.0f, 0.0f},
            {-K[2], 0.0f, 1.0f}
        };

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                temp[i][j] = 0.0f;

                for (int k = 0; k < 3; k++)
                    temp[i][j] += A[i][k] * predicted[k][j];
            }

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                float value = K[i] * KAL_R * K[j];

                for (int k = 0; k < 3; k++)
                    value += temp[i][k] * A[j][k];

                P[i][j] = value;
            }

        kal_tick = sensor.tick;
    }

    if (!isfinite(kalman_height) || !isfinite(kalman_velocity) ||
        !isfinite(kalman_acc_bias))
        kalman_ready = 0;

    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            if (!isfinite(P[i][j]))
                kalman_ready = 0;
}


float Baro_PID(float target, float height, float velocity,
               float base, float dt)
{
    if (!isfinite(base))
    {
        PID_Reset();
        return 1000.0f;
    }

    base = Limit(base, 1000.0f, 2000.0f);

    if (!isfinite(target) || !isfinite(height) ||
        !isfinite(velocity) || !isfinite(dt) ||
        dt <= 0.0f || dt > BARO_MAX_AGE_MS * 0.001f)
    {
        PID_Reset();
        return base;
    }

    float height_error = target - height;

    alt_v_target = h_Kp * height_error;
    alt_v_target = Limit(alt_v_target,
                         ALT_SPEED_DOWN, ALT_SPEED_UP);

    float velocity_error = alt_v_target - velocity;

    // P
    velocity_P = v_Kp * velocity_error;

    if (!velocity_D_ready)
    {
        velocity_before = velocity;
        velocity_D_filter = 0.0f;
        velocity_D_ready = 1;
    }

    float raw_D = (velocity - velocity_before) / dt;
    velocity_before = velocity;

    float alpha_d = 6.2831853f * ALT_D_LPF_FC * dt;
    alpha_d = alpha_d / (1.0f + alpha_d);

    velocity_D_filter +=
        alpha_d * (raw_D - velocity_D_filter);

    velocity_D = -v_Kd * velocity_D_filter;

    // Gioi han bu ga theo ca BASE va bien 1000..2000.
    float low  = fmaxf(-ALT_CORRECTION, 1000.0f - base);
    float high = fminf( ALT_CORRECTION, 2000.0f - base);

    // I
    float next_I = alt_I + v_Ki * velocity_error * dt;
    next_I = Limit(next_I, -ALT_CORRECTION, ALT_CORRECTION);

    float candidate = velocity_P + next_I + velocity_D;

    if (!((candidate > high && velocity_error > 0.0f) ||
          (candidate < low  && velocity_error < 0.0f)))
    {
        alt_I = next_I;
    }

    float output = velocity_P + alt_I + velocity_D;

    return base + Limit(output, low, high);
}


// Task00: goi ca khi BT2 bat va tat.
float Baro_Throttle(float manual, uint8_t bt2,
                    uint8_t armed, float dt)
{
    if (!isfinite(manual))
        manual = 1000.0f;

    manual = Limit(manual, 1000.0f, 2000.0f);

    if (!isfinite(dt) || dt <= 0.0f || dt > 0.02f)
        dt = 0.0f;

    // Ga thap/disarm: tra ga tay ngay, khong reset P0 va Kalman.
    if (!armed || manual <= THROTTLE_CUTOFF)
    {
        PID_Reset();

        alt_hold.active = 0;
        alt_hold.offset = 0.0f;
        alt_hold.output_throttle = manual;

        return manual;
    }

    uint8_t usable = kalman_ready &&
        isfinite(kalman_height) && isfinite(kalman_velocity) &&
        (uint32_t)(HAL_GetTick() - kal_tick) <= BARO_MAX_AGE_MS;

    if (!bt2 || !usable)
    {
        PID_Reset();

        if (alt_hold.active)
        {
            alt_hold.offset = alt_hold.output_throttle - manual;
            alt_hold.active = 0;
        }
        else
        {
            float step = ALT_OFFSET_RATE * dt;

            if (alt_hold.offset > 0.0f)
                alt_hold.offset = fmaxf(0.0f, alt_hold.offset - step);
            else
                alt_hold.offset = fminf(0.0f, alt_hold.offset + step);
        }

        alt_hold.output_throttle =
            Limit(manual + alt_hold.offset, 1000.0f, 2000.0f);

        alt_hold.offset = alt_hold.output_throttle - manual;

        return alt_hold.output_throttle;
    }

    if (!alt_hold.active)
    {
        PID_Reset();

        alt_hold.h_target = kalman_height;
        alt_hold.base_throttle = alt_hold.output_throttle;
        alt_hold.offset = 0.0f;
        alt_hold.last_tick = kal_tick;
        alt_hold.active = 1;

        return alt_hold.output_throttle;
    }

    // PID chi cap nhat khi Kalman da nhan mau baro moi.
    if (kal_tick != alt_hold.last_tick)
    {
        float baro_dt =
            (uint32_t)(kal_tick - alt_hold.last_tick) * 0.001f;

        alt_hold.last_tick = kal_tick;

        alt_hold.output_throttle = Baro_PID(
            alt_hold.h_target,
            kalman_height,
            kalman_velocity,
            alt_hold.base_throttle,
            baro_dt);
    }

    return alt_hold.output_throttle;
}
