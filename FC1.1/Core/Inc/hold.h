#ifndef HOLD_H
#define HOLD_H

#include <stdint.h>

typedef enum
{
    HOLD_OFF = 0,
    HOLD_WAIT_GPS,
    HOLD_WAIT_YAW,
    HOLD_WAIT_CENTER,
    HOLD_MOVE,
    HOLD_BRAKE,
    HOLD_LOCK,
    HOLD_BAD_INPUT
} HoldMode_t;

typedef struct
{
    double origin_lat;
    double origin_lon;

    float north;
    float east;

    float velocity_north;
    float velocity_east;

    float target_north;
    float target_east;

    float roll_deg;
    float pitch_deg;

    uint32_t gps_tick;

    uint8_t ready;
    uint8_t active;

    HoldMode_t mode;
} HoldStatus_t;

/* Dung de quan sat bang debugger.
   Cac task khac khong tu sua bien nay. */
extern HoldStatus_t pos_hold;

/* Goi MOT LAN, truoc khi chay scheduler. */
void Hold_Reset(void);

/* Nhan toa do tu thu vien doc GPS.
   Goi tu MOT task.

   sample_tick: timestamp nhan cau GGA.
   Khong thay timestamp mau cu bang HAL_GetTick() moi. */
void Hold_UpdateGPS(double latitude,
                    double longitude,
                    uint32_t sample_tick,
                    uint8_t valid);

/* Yaw tinh bang do:
   0 do = Bac that.
   Chieu duong quay theo chieu kim dong ho.

   tick_ms la thoi diem mau yaw.
   Khong dung GZ_rate, yaw_target hay GPS course thay yaw. */
void Hold_SetYaw(float yaw_deg,
                 uint8_t valid,
                 uint32_t tick_ms);

/* Goi trong task dieu khien nhanh, truoc PID_control().

   roll_deg/pitch_deg:
   - Dau vao: goc yeu cau tu tay dieu khien.
   - Dau ra: goc cua bo giu vi tri neu active == 1.
   - Khi khong active: giu nguyen gia tri dau vao.

   dt tinh bang giay. */
void Hold_Control(uint8_t enabled,
                  uint8_t armed,
                  float dt,
                  float *roll_deg,
                  float *pitch_deg);

#endif
