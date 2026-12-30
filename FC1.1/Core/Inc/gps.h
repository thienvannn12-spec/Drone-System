#ifndef GPS_H
#define GPS_H

#include <stdint.h>

/* Cau hinh buffer va timeout */
#define GPS_RX_SIZE             256u
#define GPS_LINE_SIZE           128u

#define GPS_DATA_TIMEOUT_MS    1000u
#define GPS_RX_TIMEOUT_MS      2000u
#define GPS_RETRY_MS            100u

/* Loai fix doc tu GSA */
#define GPS_FIX_UNKNOWN           0u
#define GPS_FIX_NONE              1u
#define GPS_FIX_2D                2u
#define GPS_FIX_3D                3u

typedef struct
{
    double latitude;       /* Vi do, decimal degrees */
    double longitude;      /* Kinh do, decimal degrees */

    float altitude;        /* Met, so voi muc nuoc bien */
    float speed;           /* km/h */
    float course;          /* Huong di chuyen, do */

    uint8_t satellites;    /* So ve tinh DUOC SU DUNG */
    uint8_t fix;           /* 0: khong hop le, 1: hop le */
    uint8_t fix_type;      /* UNKNOWN / NONE / 2D / 3D */

    uint8_t hour;
    uint8_t minute;
    uint8_t second;
} GPS_t;

extern GPS_t gps;

/* Goi sau khoi tao UART/DMA, truoc khi chay scheduler */
void GPS_Init(void);

/* Goi tu callback HAL cua UART6 */
void GPS_UART_Callback(uint16_t Size);
void GPS_UART_ErrorCallback(void);

/* Goi tu MOT task, moi 20..100 ms */
void GPS_Process(void);

/* Dung trong task, khong goi tu ngat */
void GPS_GetData(GPS_t *out);

uint8_t GPS_IsReceiving(void);
uint8_t GPS_IsFix(void);
uint8_t GPS_Is3DFix(void);
uint8_t GPS_GetFixType(void);

double GPS_GetLatitude(void);
double GPS_GetLongitude(void);

float GPS_GetAltitude(void);
float GPS_GetSpeed(void);
float GPS_GetCourse(void);

uint8_t GPS_GetSatellite(void);

uint8_t GPS_GetPositionSample(GPS_t *out,
                              uint32_t *gga_tick_ms);

#endif
