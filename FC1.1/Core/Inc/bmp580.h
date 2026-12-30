#ifndef BMP580_H
#define BMP580_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define BMP580_ADDR_7BIT          0x47u
#define BMP580_ADDR               (BMP580_ADDR_7BIT << 1)
#define BMP580_CHIP_ID            0x50u
#define BMP580_REG_ID             0x01u
#define BMP580_REG_INT_SOURCE     0x15u
#define BMP580_REG_TEMP_XLSB      0x1Du
#define BMP580_REG_INT_STATUS     0x27u
#define BMP580_REG_STATUS         0x28u
#define BMP580_REG_DSP_CONFIG     0x30u
#define BMP580_REG_DSP_IIR        0x31u
#define BMP580_REG_OSR_CONFIG     0x36u
#define BMP580_REG_ODR_CONFIG     0x37u
#define BMP580_REG_OSR_EFF        0x38u
#define BMP580_REG_CMD            0x7Eu

#define BMP580_OSR_VALUE          0x60u
#define BMP580_ODR_STANDBY        0xBCu
#define BMP580_ODR_NORMAL         0xBDu

#define BMP580_READ_ERROR         0u
#define BMP580_READ_NEW           1u
#define BMP580_READ_WAIT          2u

extern uint8_t bmp_chip_id;
extern uint8_t bmp_initialized;

extern uint8_t bmp_init_error;
extern uint32_t bmp_raw_press;
extern int32_t bmp_raw_temp;
extern float bmp_temp;
extern float bmp_pre;
extern float bmp_alt;

uint8_t BMP580_Read(uint8_t reg, uint8_t *buf, uint8_t len);
uint8_t BMP580_Write(uint8_t reg, uint8_t data);
uint8_t BMP580_Init(void);

uint8_t BMP580_ReadData(void);
float BMP580_GetTemp(void);
float BMP580_GetPre(void);
float BMP580_GetAlt(float seaP);

#ifdef __cplusplus
}
#endif
#endif
