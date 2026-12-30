#ifndef DSHOT_H
#define DSHOT_H

#include "main.h"

#define DSHOT_MIN_THROTTLE   48
#define DSHOT_MAX_THROTTLE   2047
#define DSHOT_IDLE   100
#define DSHOT_FRAME_LEN      18   // 16 bit + 2 phần tử 0 để kéo chân về thấp

typedef struct
{
    TIM_HandleTypeDef *htim;
    uint16_t bit0;                          // độ rộng xung bit 0 (tick timer)
    uint16_t bit1;                          // độ rộng xung bit 1
    uint16_t buf[4][DSHOT_FRAME_LEN];       // buffer DMA cho 4 kênh
    uint32_t err_cnt;                       // đếm số lần Start_DMA lỗi
} DShot_t;

void     DShot_Init(DShot_t *d, TIM_HandleTypeDef *htim);
void     DShot_Send(DShot_t *d, uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4);
void     DShot_SendCommand(DShot_t *d, uint16_t cmd, uint16_t repeats);
void     DShot_Arm(DShot_t *d, uint32_t ms);
uint16_t DShot_FromUs(float us);            // 1000..2000 -> 48..2047

#endif
