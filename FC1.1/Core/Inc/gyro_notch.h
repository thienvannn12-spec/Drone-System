#ifndef GYRO_NOTCH_H
#define GYRO_NOTCH_H

#include <stdint.h>

/* sample_rate_hz: tần số vòng lặp điều khiển (hiện tại 500 Hz).
 * Nếu đổi loop sang 1 kHz thì gọi lại Init với 1000.0f. */
void  GyroNotch_Init(float sample_rate_hz);

/* Gọi 1 lần mỗi vòng lặp, TRƯỚC các hàm Apply. Tính lại hệ số dùng chung. */
void  GyroNotch_Update(uint16_t throttle);

float GyroNotch_ApplyRoll(float input);
float GyroNotch_ApplyPitch(float input);
float GyroNotch_ApplyYaw(float input);   /* tùy chọn */

#endif
