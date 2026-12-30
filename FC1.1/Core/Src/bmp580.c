#include "bmp580.h"
#include <math.h>

extern I2C_HandleTypeDef hi2c1;

uint8_t bmp_chip_id = 0;
uint8_t bmp_initialized = 0;
uint8_t bmp_init_error = 0;
uint32_t bmp_raw_press = 0;
int32_t bmp_raw_temp = 0;
float bmp_temp = 0.0f;
float bmp_pre = 0.0f;
float bmp_alt = 0.0f;
static uint8_t sample_pending = 0;

uint8_t BMP580_Read(uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (buf == NULL || len == 0u)
        return 0;
    return HAL_I2C_Mem_Read(&hi2c1, BMP580_ADDR, reg,
                           1u, buf, len, 20) == HAL_OK;
}
uint8_t BMP580_Write(uint8_t reg, uint8_t data)
{
    return HAL_I2C_Mem_Write(&hi2c1, BMP580_ADDR, reg,
                            1u, &data, 1, 20) == HAL_OK;
}
static uint8_t WriteAndCheck(uint8_t reg, uint8_t value)
{
    uint8_t check = 0;
    if (!BMP580_Write(reg, value))
        return 0;
    if (!BMP580_Read(reg, &check, 1))
        return 0;
    return check == value;
}

uint8_t BMP580_Init(void)
{
    uint8_t status = 0;
    uint8_t interrupts = 0;
    uint8_t dsp = 0;
    uint8_t effective = 0;

    bmp_initialized = 0;
    bmp_init_error = 1;
    sample_pending = 0;
    bmp_chip_id = 0;
    bmp_raw_temp = 0;
    bmp_raw_press = 0;
    bmp_temp = 0.0f;
    bmp_pre = 0.0f;
    bmp_alt = 0.0f;

    HAL_Delay(10);
    if (!BMP580_Read(BMP580_REG_ID, &bmp_chip_id, 1))
        return 0;
    if (bmp_chip_id != BMP580_CHIP_ID)
        return 0;
    bmp_init_error = 2;
    if (!BMP580_Write(BMP580_REG_CMD, 0xB6u))
        return 0;
    HAL_Delay(10);

    bmp_init_error = 3;
    if (!BMP580_Read(BMP580_REG_STATUS, &status, 1))
        return 0;
    if ((status & 0x02u) == 0u || (status & 0x04u) != 0u)
        return 0;
    if (!BMP580_Read(BMP580_REG_INT_STATUS, &interrupts, 1))
        return 0;
    if ((interrupts & 0x10u) == 0u)
        return 0;
    bmp_init_error = 4;
    if (!BMP580_Write(BMP580_REG_ODR_CONFIG, BMP580_ODR_STANDBY))
        return 0;
    HAL_Delay(3);
    if (!BMP580_Read(BMP580_REG_ODR_CONFIG, &status, 1))
        return 0;
    if (status != BMP580_ODR_STANDBY)
        return 0;
    if (!WriteAndCheck(BMP580_REG_OSR_CONFIG, BMP580_OSR_VALUE))
        return 0;
    if (!WriteAndCheck(BMP580_REG_DSP_IIR, 0x00u))
        return 0;
    if (!BMP580_Read(BMP580_REG_DSP_CONFIG, &dsp, 1))
        return 0;
    dsp = dsp & 0xD7u; /* clear shdw_sel_iir_t (bit3), shdw_sel_iir_p (bit5) */
    if (!WriteAndCheck(BMP580_REG_DSP_CONFIG, dsp))
        return 0;
    if (!WriteAndCheck(BMP580_REG_INT_SOURCE, 0x01u))
        return 0;
    if (!WriteAndCheck(BMP580_REG_ODR_CONFIG, BMP580_ODR_NORMAL))
        return 0;
    HAL_Delay(30);
    bmp_init_error = 5;
    if (!BMP580_Read(BMP580_REG_OSR_EFF, &effective, 1))
        return 0;
    if ((effective & 0x80u) == 0u || (effective & 0x3Fu) != 0x20u)
        return 0;

    bmp_init_error = 0;
    bmp_initialized = 1;
    return 1;
}

uint8_t BMP580_ReadData(void)
{
    uint8_t status = 0;
    uint8_t buf[6];
    uint32_t temp_bits;
    int32_t raw_temp;
    uint32_t raw_press;
    float temp;
    float pre;

    if (!bmp_initialized)
        return BMP580_READ_ERROR;

    if (!sample_pending)
    {
        if (!BMP580_Read(BMP580_REG_INT_STATUS, &status, 1))
            return BMP580_READ_ERROR;
        if ((status & 0x10u) != 0u)
        {
            bmp_initialized = 0;
            return BMP580_READ_ERROR;
        }
        if ((status & 0x01u) == 0u)
            return BMP580_READ_WAIT;
        sample_pending = 1;
    }
    if (!BMP580_Read(BMP580_REG_TEMP_XLSB, buf, 6))
        return BMP580_READ_ERROR;
    sample_pending = 0;
    temp_bits = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16);
    raw_temp = (int32_t)temp_bits;
    if ((temp_bits & 0x800000u) != 0u)
        raw_temp -= 16777216;
    raw_press = (uint32_t)buf[3] | ((uint32_t)buf[4] << 8) | ((uint32_t)buf[5] << 16);
    temp = (float)raw_temp / 65536.0f;
    pre  = (float)raw_press / 64.0f;
    if (!isfinite(temp) || !isfinite(pre)
    		|| temp < -40.0f || temp > 85.0f
			|| pre < 30000.0f || pre> 125000.0f)
        return BMP580_READ_ERROR;

    bmp_raw_temp = raw_temp;
    bmp_raw_press = raw_press;
    bmp_temp = temp;
    bmp_pre = pre;
    return BMP580_READ_NEW;
}

float BMP580_GetTemp(void)
{
    return bmp_temp;
}

float BMP580_GetPre(void)
{
    return bmp_pre;
}

float BMP580_GetAlt(float seaP)
{
    if (!isfinite(seaP) || seaP <= 0.0f
        || !isfinite(bmp_pre) || bmp_pre <= 0.0f)
        return NAN;
    bmp_alt= 4433000.0f * (1.0f - powf(bmp_pre/ seaP, 0.1903f));
    return bmp_alt;
}
