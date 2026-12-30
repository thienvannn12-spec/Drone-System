#ifndef BARO_H
#define BARO_H

#include <stdint.h>

#define BARO_WARMUP_MS         10000u
#define BARO_REFERENCE_SAMPLES   200u
#define BARO_MAX_AGE_MS           200u

typedef struct
{
    float height_raw;   // m, do cao baro chua loc phan mem
    float velocity;     // m/s, van toc baro chi de doi chieu
    uint32_t tick;      // HAL_GetTick(), ms
    uint8_t ready;      // Mau hop le; tuoi mau duoc kiem tra rieng
} BaroData_t;

typedef struct
{
    float h_target;
    float base_throttle;
    float output_throttle;
    float offset;
    uint32_t last_tick;
    uint8_t active;
} AltHold_t;

extern volatile BaroData_t baro_data;
extern AltHold_t alt_hold;

extern float baro_p0;
extern float alt_acc;

extern float kalman_height;
extern float kalman_velocity;
extern float kalman_acc_bias;
extern uint8_t kalman_ready;

extern float h_Kp, v_Kp, v_Ki, v_Kd;
extern float alt_v_target, velocity_P, velocity_D, alt_I;

void Baro_Reset(void);

uint8_t Baro_Calibrate(float pressure, uint32_t now_ms);

float Baro_Vel(float height, uint32_t now_ms);

void Alt_Acc(float ax, float ay, float az,
             float roll_deg, float pitch_deg);

void Baro_Kal(float acceleration, float dt);

float Baro_PID(float target, float height, float velocity,
               float base, float dt);

float Baro_Throttle(float manual, uint8_t bt2,
                    uint8_t armed, float dt);

#endif
