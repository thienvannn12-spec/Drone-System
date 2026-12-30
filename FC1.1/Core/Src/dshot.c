#include "dshot.h"

static uint16_t make_packet(uint16_t value, uint8_t telemetry)
{
    if (value > DSHOT_MAX_THROTTLE) value = DSHOT_MAX_THROTTLE;

    uint16_t packet = (value << 1) | (telemetry & 1);
    uint16_t crc = (packet ^ (packet >> 4) ^ (packet >> 8)) & 0x0F;
    return (packet << 4) | crc;
}

static void fill(DShot_t *d, uint16_t *buf, uint16_t value, uint8_t telemetry)
{
    uint16_t packet = make_packet(value, telemetry);

    for (int i = 0; i < 16; i++)
        buf[i] = (packet & (0x8000 >> i)) ? d->bit1 : d->bit0;

    buf[16] = 0;
    buf[17] = 0;
}

static void start_all(DShot_t *d)
{
    static const uint32_t ch[4] = {TIM_CHANNEL_1, TIM_CHANNEL_2,
                                   TIM_CHANNEL_3, TIM_CHANNEL_4};
    for (int i = 0; i < 4; i++)
    {
        if (HAL_TIM_PWM_Start_DMA(d->htim, ch[i],
                                  (uint32_t *)d->buf[i], DSHOT_FRAME_LEN) != HAL_OK)
            d->err_cnt++;
    }
}

void DShot_Init(DShot_t *d, TIM_HandleTypeDef *htim)
{
    d->htim    = htim;
    d->err_cnt = 0;

    // Tự suy ra từ ARR: bit1 = 75%, bit0 = 37.5% chu kỳ
    uint32_t period = htim->Init.Period + 1;
    d->bit1 = (period * 3) / 4;
    d->bit0 = (period * 3) / 8;

    for (int i = 0; i < 4; i++)
        fill(d, d->buf[i], 0, 0);
}

void DShot_Send(DShot_t *d, uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4)
{
    fill(d, d->buf[0], m1, 0);
    fill(d, d->buf[1], m2, 0);
    fill(d, d->buf[2], m3, 0);
    fill(d, d->buf[3], m4, 0);
    start_all(d);
}

// Special command (1..47): telemetry bit = 1, thường phải gửi lặp nhiều lần
void DShot_SendCommand(DShot_t *d, uint16_t cmd, uint16_t repeats)
{
    for (uint16_t n = 0; n < repeats; n++)
    {
        for (int i = 0; i < 4; i++)
            fill(d, d->buf[i], cmd, 1);
        start_all(d);
        HAL_Delay(2);
    }
}

// Chỉ dùng trước khi chạy scheduler (HAL_Delay blocking)
void DShot_Arm(DShot_t *d, uint32_t ms)
{
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < ms)
    {
        DShot_Send(d, 0, 0, 0, 0);
        HAL_Delay(2);
    }
}

uint16_t DShot_FromUs(float us)
{
    if (us < 1000.0f) us = 1000.0f;
    if (us > 2000.0f) us = 2000.0f;
    return (uint16_t)(DSHOT_IDLE + 0.5f +
           (us - 1000.0f) * ((float)(DSHOT_MAX_THROTTLE - DSHOT_IDLE) / 1000.0f));
}

// Ghi đè hàm weak của HAL: tắt request DMA của kênh vừa gửi xong
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM1) return;

    switch (htim->Channel)
    {
        case HAL_TIM_ACTIVE_CHANNEL_1: __HAL_TIM_DISABLE_DMA(htim, TIM_DMA_CC1); break;
        case HAL_TIM_ACTIVE_CHANNEL_2: __HAL_TIM_DISABLE_DMA(htim, TIM_DMA_CC2); break;
        case HAL_TIM_ACTIVE_CHANNEL_3: __HAL_TIM_DISABLE_DMA(htim, TIM_DMA_CC3); break;
        case HAL_TIM_ACTIVE_CHANNEL_4: __HAL_TIM_DISABLE_DMA(htim, TIM_DMA_CC4); break;
        default: break;
    }
}
