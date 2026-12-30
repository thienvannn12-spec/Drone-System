#include "gyro_notch.h"
#include <math.h>

#define NOTCH_Q             4.0f    /* 5.0 -> 4.0: rộng hơn để chịu lệch do sụt áp pin */
#define NOTCH_UPDATE_N      5u      /* cập nhật hệ số mỗi 5 mẫu (10 ms @500Hz) */
#define NOTCH_FREQ_ALPHA    0.25f   /* làm mượt tần số tâm giữa các lần cập nhật */
#define NOTCH_MAX_RATIO     0.45f   /* tần số tâm <= 0.45*fs, tránh sát Nyquist */
#define NOTCH_EXTRAP_SLOPE  0.168f  /* Hz / (1us throttle), fit đường thẳng 1250..1500 */
#define PI_F                3.14159265358979323846f

/* Bảng đo FFT của bạn (ga -> tần số rung). */
static const float thr_tbl[] = { 1250.0f, 1300.0f, 1350.0f, 1400.0f, 1450.0f, 1500.0f };
static const float hz_tbl[]  = {   74.0f,   78.0f,   94.0f,  101.0f,  110.0f,  116.0f };
#define TBL_N ((uint32_t)(sizeof(thr_tbl) / sizeof(thr_tbl[0])))

typedef struct
{
    float z1, z2;   /* Direct Form II transposed: ổn định hơn khi hệ số thay đổi */
} NotchState_t;

/* Hệ số dùng chung cho roll/pitch/yaw (cùng tần số rung của khung). */
static float b0 = 1.0f, b1 = 0.0f, b2 = 0.0f;
static float a1 = 0.0f, a2 = 0.0f;

static NotchState_t st_roll, st_pitch, st_yaw;

static float fs_hz = 500.0f;
static float freq_hz = 74.0f;
static uint8_t freq_init = 0u;
static uint8_t update_count = 0u;

static float Notch_TargetFrequency(uint16_t throttle)
{
    float t = (float)throttle;
    float f;

    if (t <= thr_tbl[0])
    {
        f = hz_tbl[0];
    }
    else if (t >= thr_tbl[TBL_N - 1u])
    {
        /* Trên 1500 rung vẫn tăng theo ga: ngoại suy thay vì giữ phẳng 116 Hz.
         * Cần kiểm chứng lại bằng FFT ở ga cao. */
        f = hz_tbl[TBL_N - 1u] + NOTCH_EXTRAP_SLOPE * (t - thr_tbl[TBL_N - 1u]);
    }
    else
    {
        uint32_t i = 1u;
        while (t > thr_tbl[i]) i++;
        f = hz_tbl[i - 1u] +
            (hz_tbl[i] - hz_tbl[i - 1u]) *
            (t - thr_tbl[i - 1u]) / (thr_tbl[i] - thr_tbl[i - 1u]);
    }

    float f_max = NOTCH_MAX_RATIO * fs_hz;
    if (f > f_max) f = f_max;
    return f;
}

static void Notch_UpdateCoefficients(float frequency_hz)
{
    float w0    = 2.0f * PI_F * frequency_hz / fs_hz;
    float c     = cosf(w0);
    float alpha = sinf(w0) / (2.0f * NOTCH_Q);
    float a0    = 1.0f + alpha;

    b0 = 1.0f / a0;
    b1 = -2.0f * c / a0;
    b2 = 1.0f / a0;
    a1 = -2.0f * c / a0;
    a2 = (1.0f - alpha) / a0;
}

static inline float Notch_Run(NotchState_t *s, float x)
{
    float y = b0 * x + s->z1;
    s->z1 = b1 * x - a1 * y + s->z2;
    s->z2 = b2 * x - a2 * y;
    return y;
}

void GyroNotch_Init(float sample_rate_hz)
{
    st_roll  = (NotchState_t){0};
    st_pitch = (NotchState_t){0};
    st_yaw   = (NotchState_t){0};

    fs_hz = sample_rate_hz;
    freq_init = 0u;
    update_count = NOTCH_UPDATE_N - 1u;   /* lần Update đầu tiên tính hệ số ngay */

    b0 = 1.0f; b1 = 0.0f; b2 = 0.0f;      /* pass-through cho tới khi có hệ số */
    a1 = 0.0f; a2 = 0.0f;
}

void GyroNotch_Update(uint16_t throttle)
{
    if (++update_count < NOTCH_UPDATE_N) return;
    update_count = 0u;

    float target = Notch_TargetFrequency(throttle);

    if (!freq_init)
    {
        freq_hz = target;
        freq_init = 1u;
    }
    else
    {
        freq_hz += NOTCH_FREQ_ALPHA * (target - freq_hz);
    }

    Notch_UpdateCoefficients(freq_hz);
}

float GyroNotch_ApplyRoll(float input)  { return Notch_Run(&st_roll,  input); }
float GyroNotch_ApplyPitch(float input) { return Notch_Run(&st_pitch, input); }
float GyroNotch_ApplyYaw(float input)   { return Notch_Run(&st_yaw,   input); }
