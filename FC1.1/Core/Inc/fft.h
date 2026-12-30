#ifndef FFT_TELEMETRY_H
#define FFT_TELEMETRY_H

#include "main.h"
#include <stdint.h>

/* Initialize once after DWT and USART2 have been initialized, before RTOS tasks. */
void FFT_Telemetry_Init(UART_HandleTypeDef *huart);

/* Call once per fresh MPU6500 sample from the control task. Never blocks on UART. */
void FFT_Telemetry_Push(uint32_t imu_cycle,
                        float gx_raw_dps,
                        float gy_raw_dps,
                        float gx_filtered_dps,
                        float gy_filtered_dps,
                        uint16_t throttle_cmd);

/* Call repeatedly from a low-priority telemetry task. */
void FFT_Telemetry_Process(void);

/* Forward the existing HAL_UART_TxCpltCallback here. */
void FFT_Telemetry_TxCpltCallback(UART_HandleTypeDef *huart);

uint32_t FFT_Telemetry_Dropped(void);

#endif
