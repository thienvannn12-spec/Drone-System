#include "gps.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#include <string.h>
#include <math.h>

extern UART_HandleTypeDef huart6;

GPS_t gps;

enum
{
    MSG_GGA = 0,
    MSG_RMC,
    MSG_GSA,
    MSG_UTC
};

#define MSG_BIT(i)  (1u << (i))
#define FIELD_MAX   20u

/* Buffer trao doi giua ngat va task */
typedef struct
{
    char text[GPS_LINE_SIZE];
    uint32_t tick;
    volatile uint8_t ready;
} GPS_Mailbox_t;

/* Thong tin quan ly noi bo cua thu vien */
typedef struct
{
    GPS_t data;
    uint32_t tick[4];
    uint8_t seen;
} GPS_State_t;

static GPS_State_t state;
static GPS_Mailbox_t mailbox[3];

static uint8_t rx_buffer[GPS_RX_SIZE];
static char assembly[GPS_LINE_SIZE];

static uint16_t dma_pos;
static uint16_t assembly_len;
static uint8_t assembling;

static volatile uint8_t restart_requested;
static volatile uint8_t rx_started;
static volatile uint8_t rx_seen;
static volatile uint32_t last_rx_tick;

static uint32_t last_attempt;


/* ============================================================
 * Kiem tra tuoi du lieu
 * ============================================================ */

static uint8_t fresh(uint32_t now,
                     uint32_t tick,
                     uint32_t limit)
{
    return (uint32_t)(now - tick) <= limit;
}

static void invalidate(GPS_State_t *s)
{
    s->data.fix = 0;
    s->data.fix_type = GPS_FIX_UNKNOWN;
    s->data.satellites = 0;

    s->data.altitude = 0.0f;
    s->data.speed = 0.0f;
    s->data.course = 0.0f;

    s->data.hour = 0;
    s->data.minute = 0;
    s->data.second = 0;

    s->seen = 0;
}

static void expire(GPS_State_t *s, uint32_t now)
{
    if (!(s->seen & MSG_BIT(MSG_GGA)) ||
        !fresh(now, s->tick[MSG_GGA], GPS_DATA_TIMEOUT_MS))
    {
        s->data.fix = 0;
        s->data.satellites = 0;
        s->data.altitude = 0.0f;

        s->seen &= (uint8_t)~MSG_BIT(MSG_GGA);
    }

    if (!(s->seen & MSG_BIT(MSG_RMC)) ||
        !fresh(now, s->tick[MSG_RMC], GPS_DATA_TIMEOUT_MS))
    {
        s->data.speed = 0.0f;
        s->data.course = 0.0f;

        s->seen &= (uint8_t)~MSG_BIT(MSG_RMC);
    }

    if (!(s->seen & MSG_BIT(MSG_GSA)) ||
        !fresh(now, s->tick[MSG_GSA], GPS_DATA_TIMEOUT_MS))
    {
        s->data.fix_type = GPS_FIX_UNKNOWN;

        s->seen &= (uint8_t)~MSG_BIT(MSG_GSA);
    }

    if (!(s->seen & MSG_BIT(MSG_UTC)) ||
        !fresh(now, s->tick[MSG_UTC], GPS_DATA_TIMEOUT_MS))
    {
        s->data.hour = 0;
        s->data.minute = 0;
        s->data.second = 0;

        s->seen &= (uint8_t)~MSG_BIT(MSG_UTC);
    }
}


/* ============================================================
 * UART / DMA Circular
 * ============================================================ */

static void start_rx(void)
{
    dma_pos = 0;
    assembly_len = 0;
    assembling = 0;

    rx_started = 0;
    rx_seen = 0;

    memset(mailbox, 0, sizeof(mailbox));

    restart_requested = 0;
    last_rx_tick = HAL_GetTick();

    if (huart6.hdmarx == NULL ||
        huart6.hdmarx->Init.Mode != DMA_CIRCULAR)
    {
        restart_requested = 1;
        return;
    }

    __HAL_UART_CLEAR_OREFLAG(&huart6);

    if (HAL_UARTEx_ReceiveToIdle_DMA(
            &huart6,
            rx_buffer,
            GPS_RX_SIZE) != HAL_OK)
    {
        restart_requested = 1;
        return;
    }

    rx_started = 1;

    /* Khong tat ngat Half Transfer. */
}

void GPS_Init(void)
{
    memset(&state, 0, sizeof(state));
    gps = state.data;

    restart_requested = 1;
    rx_started = 0;
    rx_seen = 0;

    last_attempt = HAL_GetTick();

    if (HAL_UART_AbortReceive(&huart6) == HAL_OK)
    {
        start_rx();
    }
}

static void push_byte(uint8_t c)
{
    if (c == '$')
    {
        assembly_len = 0;
        assembling = 1;
    }

    if (!assembling)
        return;

    /* Huy cau co ky tu loi hoac qua dai */
    if ((c < 0x20u && c != '\r' && c != '\n') ||
        c > 0x7Eu ||
        assembly_len >= GPS_LINE_SIZE - 1u)
    {
        assembling = 0;
        assembly_len = 0;
        return;
    }

    assembly[assembly_len++] = (char)c;

    if (c != '\n')
        return;

    assembly[assembly_len] = '\0';

    if (assembly_len >= 7u && assembly[6] == ',')
    {
        int slot = -1;

        if (memcmp(assembly + 3, "GGA", 3) == 0)
            slot = MSG_GGA;
        else if (memcmp(assembly + 3, "RMC", 3) == 0)
            slot = MSG_RMC;
        else if (memcmp(assembly + 3, "GSA", 3) == 0)
            slot = MSG_GSA;

        if (slot >= 0)
        {
            memcpy(mailbox[slot].text,
                   assembly,
                   assembly_len + 1u);

            mailbox[slot].tick = HAL_GetTick();
            mailbox[slot].ready = 1;
        }
    }

    assembling = 0;
    assembly_len = 0;
}

void GPS_UART_Callback(uint16_t Size)
{
    if (restart_requested ||
        Size == 0u ||
        Size > GPS_RX_SIZE ||
        Size == dma_pos)
    {
        return;
    }

    last_rx_tick = HAL_GetTick();
    rx_seen = 1;

    if (Size > dma_pos)
    {
        for (uint16_t i = dma_pos; i < Size; i++)
        {
            push_byte(rx_buffer[i]);
        }
    }
    else
    {
        /* DMA quay vong ve dau buffer */
        for (uint16_t i = dma_pos; i < GPS_RX_SIZE; i++)
        {
            push_byte(rx_buffer[i]);
        }

        for (uint16_t i = 0; i < Size; i++)
        {
            push_byte(rx_buffer[i]);
        }
    }

    dma_pos = Size;
}

void GPS_UART_ErrorCallback(void)
{
    /* Chi bao loi.
       Task se thuc hien viec khoi dong lai bo nhan. */
    restart_requested = 1;
}

static uint8_t take_line(unsigned slot,
                         char *line,
                         uint32_t *tick)
{
    uint8_t copied = 0;

    taskENTER_CRITICAL();

    if (mailbox[slot].ready)
    {
        memcpy(line, mailbox[slot].text, GPS_LINE_SIZE);

        *tick = mailbox[slot].tick;
        mailbox[slot].ready = 0;

        copied = 1;
    }

    taskEXIT_CRITICAL();

    return copied;
}


/* ============================================================
 * Checksum va tach truong NMEA
 * ============================================================ */

static int hex_value(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;

    return -1;
}

static unsigned split_line(char *line, char **f)
{
    size_t len = strlen(line);

    if (len < 10u ||
        line[0] != '$' ||
        line[6] != ',')
    {
        return 0;
    }

    char *star = strchr(line, '*');

    if (star == NULL ||
        (size_t)(star - line) + 3u > len)
    {
        return 0;
    }

    int hi = hex_value(star[1]);
    int lo = hex_value(star[2]);

    if (hi < 0 || lo < 0)
        return 0;

    char *end = star + 3;

    if (*end == '\r') end++;
    if (*end == '\n') end++;

    if (*end != '\0')
        return 0;

    uint8_t sum = 0;

    for (char *p = line + 1; p < star; p++)
    {
        if ((uint8_t)*p < 0x20u ||
            (uint8_t)*p > 0x7Eu)
        {
            return 0;
        }

        sum ^= (uint8_t)*p;
    }

    if (sum != (uint8_t)((hi << 4) | lo))
        return 0;

    *star = '\0';

    unsigned n = 1;
    f[0] = line + 1;

    /* Khong dung strtok: can giu cac truong rong */
    for (char *p = line + 1; *p; p++)
    {
        if (*p == ',')
        {
            *p = '\0';

            if (n >= FIELD_MAX)
                return 0;

            f[n++] = p + 1;
        }
    }

    return n;
}


/* ============================================================
 * Chuyen doi so / toa do / UTC
 * ============================================================ */

static uint8_t number(const char *s, double *out)
{
    double v = 0.0;
    double scale = 0.1;

    int sign = 1;
    uint8_t digits = 0;

    if (*s == '-' || *s == '+')
    {
        if (*s == '-')
            sign = -1;

        s++;
    }

    while (*s >= '0' && *s <= '9')
    {
        v = v * 10.0 + (*s++ - '0');
        digits = 1;
    }

    if (*s == '.')
    {
        s++;

        while (*s >= '0' && *s <= '9')
        {
            v += (*s++ - '0') * scale;
            scale *= 0.1;

            digits = 1;
        }
    }

    if (!digits || *s || !isfinite(v))
        return 0;

    *out = sign * v;
    return 1;
}

static uint8_t integer(const char *s,
                       unsigned max,
                       unsigned *out)
{
    unsigned v = 0;

    if (!*s)
        return 0;

    while (*s)
    {
        if (*s < '0' || *s > '9')
            return 0;

        v = v * 10u + (unsigned)(*s++ - '0');

        if (v > max)
            return 0;
    }

    *out = v;
    return 1;
}

static uint8_t coordinate(const char *s,
                          const char *hemi,
                          uint8_t latitude,
                          double *out)
{
    double v;
    double limit = latitude ? 90.0 : 180.0;

    const char *dot = strchr(s, '.');

    size_t whole =
        dot != NULL
        ? (size_t)(dot - s)
        : strlen(s);

    if (whole != (latitude ? 4u : 5u) ||
        !number(s, &v) ||
        v < 0.0 ||
        v > limit * 100.0 + 60.0)
    {
        return 0;
    }

    unsigned degree = (unsigned)(v / 100.0);
    double minute = v - degree * 100.0;

    if (minute >= 60.0 ||
        degree > limit ||
        (degree == limit && minute != 0.0) ||
        strlen(hemi) != 1u)
    {
        return 0;
    }

    char h = hemi[0];

    if (latitude
        ? (h != 'N' && h != 'S')
        : (h != 'E' && h != 'W'))
    {
        return 0;
    }

    *out = degree + minute / 60.0;

    if (h == 'S' || h == 'W')
        *out = -*out;

    return 1;
}

static void parse_utc(GPS_State_t *s,
                      const char *text,
                      uint32_t tick)
{
    size_t len = strlen(text);

    if (len < 6u)
        return;

    for (unsigned i = 0; i < 6u; i++)
    {
        if (text[i] < '0' || text[i] > '9')
            return;
    }

    if (len > 6u)
    {
        if (text[6] != '.' || len == 7u)
            return;

        for (size_t i = 7; i < len; i++)
        {
            if (text[i] < '0' || text[i] > '9')
                return;
        }
    }

    unsigned h =
        (text[0] - '0') * 10u + text[1] - '0';

    unsigned m =
        (text[2] - '0') * 10u + text[3] - '0';

    unsigned sec =
        (text[4] - '0') * 10u + text[5] - '0';

    if (h > 23u || m > 59u || sec > 60u)
        return;

    if ((s->seen & MSG_BIT(MSG_UTC)) &&
        (int32_t)(tick - s->tick[MSG_UTC]) < 0)
    {
        return;
    }

    s->data.hour = h;
    s->data.minute = m;
    s->data.second = sec;

    s->tick[MSG_UTC] = tick;
    s->seen |= MSG_BIT(MSG_UTC);
}


/* ============================================================
 * Parser GGA / RMC / GSA
 * ============================================================ */

static void parse_gga(GPS_State_t *s,
                      char **f,
                      unsigned n,
                      uint32_t tick)
{
    unsigned quality;
    unsigned satellites;

    double lat = 0.0;
    double lon = 0.0;
    double alt = 0.0;

    if (n != 15u ||
        !integer(f[6], 8u, &quality) ||
        !integer(f[7], 99u, &satellites))
    {
        return;
    }

    uint8_t fix =
        quality == 1u ||
        quality == 2u ||
        quality == 4u ||
        quality == 5u;

    if (fix &&
        (!coordinate(f[2], f[3], 1, &lat) ||
         !coordinate(f[4], f[5], 0, &lon)))
    {
        return;
    }

    if (*f[9] &&
        (!number(f[9], &alt) ||
         !isfinite((float)alt) ||
         strcmp(f[10], "M") != 0))
    {
        return;
    }

    if (fix)
    {
        s->data.latitude = lat;
        s->data.longitude = lon;
    }

    s->data.fix = fix;
    s->data.satellites = satellites;
    s->data.altitude = fix ? (float)alt : 0.0f;

    s->tick[MSG_GGA] = tick;
    s->seen |= MSG_BIT(MSG_GGA);

    parse_utc(s, f[1], tick);
}

static void parse_rmc(GPS_State_t *s,
                      char **f,
                      unsigned n,
                      uint32_t tick)
{
    if (n < 12u ||
        n > 14u ||
        strlen(f[2]) != 1u ||
        (f[2][0] != 'A' && f[2][0] != 'V'))
    {
        return;
    }

    double speed = 0.0;
    double course = 0.0;
    double lat;
    double lon;

    uint8_t active = f[2][0] == 'A';

    if (active)
    {
        if (!coordinate(f[3], f[4], 1, &lat) ||
            !coordinate(f[5], f[6], 0, &lon) ||
            !number(f[7], &speed) ||
            speed < 0.0 ||
            !isfinite((float)(speed * 1.852)))
        {
            return;
        }

        if (*f[8] &&
            (!number(f[8], &course) ||
             course < 0.0 ||
             course > 360.0))
        {
            return;
        }

        if (course == 360.0)
            course = 0.0;
    }

    s->data.speed =
        active ? (float)(speed * 1.852) : 0.0f;

    s->data.course =
        active ? (float)course : 0.0f;

    s->tick[MSG_RMC] = tick;
    s->seen |= MSG_BIT(MSG_RMC);

    parse_utc(s, f[1], tick);
}

static void parse_gsa(GPS_State_t *s,
                      char **f,
                      unsigned n,
                      uint32_t tick)
{
    unsigned type;

    if ((n != 18u && n != 19u) ||
        strlen(f[1]) != 1u ||
        (f[1][0] != 'A' && f[1][0] != 'M') ||
        !integer(f[2], 3u, &type) ||
        type < 1u)
    {
        return;
    }

    s->data.fix_type = type;

    s->tick[MSG_GSA] = tick;
    s->seen |= MSG_BIT(MSG_GSA);
}


/* ============================================================
 * Xu ly trong task
 * ============================================================ */

static void publish(GPS_State_t *s)
{
    taskENTER_CRITICAL();

    if (restart_requested)
        invalidate(s);

    state = *s;
    gps = s->data;

    taskEXIT_CRITICAL();
}

void GPS_Process(void)
{
    uint32_t now;
    uint32_t last;

    uint8_t fault;
    uint8_t started;

    taskENTER_CRITICAL();

    last = last_rx_tick;
    fault = restart_requested;
    started = rx_started;
    now = HAL_GetTick();

    taskEXIT_CRITICAL();

    GPS_State_t next = state;

    expire(&next, now);

    if (!fault &&
        started &&
        !fresh(now, last, GPS_RX_TIMEOUT_MS))
    {
        restart_requested = 1;
    }

    if (restart_requested)
    {
        invalidate(&next);

        if ((uint32_t)(now - last_attempt) >= GPS_RETRY_MS)
        {
            last_attempt = now;

            if (HAL_UART_AbortReceive(&huart6) == HAL_OK)
            {
                start_rx();
            }
        }

        publish(&next);
        return;
    }

    char line[GPS_LINE_SIZE];
    char *f[FIELD_MAX];
    uint32_t tick;

    for (unsigned slot = 0; slot < 3u; slot++)
    {
        if (!take_line(slot, line, &tick) ||
            !fresh(HAL_GetTick(),
                   tick,
                   GPS_DATA_TIMEOUT_MS))
        {
            continue;
        }

        unsigned n = split_line(line, f);

        if (!n)
            continue;

        if (slot == MSG_GGA)
        {
            parse_gga(&next, f, n, tick);
        }
        else if (slot == MSG_RMC)
        {
            parse_rmc(&next, f, n, tick);
        }
        else
        {
            parse_gsa(&next, f, n, tick);
        }
    }

    expire(&next, HAL_GetTick());
    publish(&next);
}


/* ============================================================
 * API lay du lieu
 * ============================================================ */

void GPS_GetData(GPS_t *out)
{
    if (out == NULL)
        return;

    GPS_State_t copy;
    uint8_t fault;

    taskENTER_CRITICAL();

    copy = state;
    fault = restart_requested;

    taskEXIT_CRITICAL();

    if (fault)
        invalidate(&copy);
    else
        expire(&copy, HAL_GetTick());

    *out = copy.data;
}

uint8_t GPS_IsReceiving(void)
{
    uint8_t valid;

    taskENTER_CRITICAL();

    valid =
        rx_seen &&
        !restart_requested &&
        fresh(HAL_GetTick(),
              last_rx_tick,
              GPS_RX_TIMEOUT_MS);

    taskEXIT_CRITICAL();

    return valid;
}

uint8_t GPS_IsFix(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.fix;
}

uint8_t GPS_Is3DFix(void)
{
    GPS_t d;
    GPS_GetData(&d);

    return d.fix && d.fix_type == GPS_FIX_3D;
}

uint8_t GPS_GetFixType(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.fix_type;
}

double GPS_GetLatitude(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.latitude;
}

double GPS_GetLongitude(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.longitude;
}

float GPS_GetAltitude(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.altitude;
}

float GPS_GetSpeed(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.speed;
}

float GPS_GetCourse(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.course;
}

uint8_t GPS_GetSatellite(void)
{
    GPS_t d;
    GPS_GetData(&d);
    return d.satellites;
}


uint8_t GPS_GetPositionSample(GPS_t *out,
                              uint32_t *gga_tick_ms)
{
    if (out == NULL || gga_tick_ms == NULL)
        return 0u;

    GPS_State_t copy;
    uint8_t fault;
    uint32_t now;

    taskENTER_CRITICAL();

    copy = state;
    fault = restart_requested;
    now = HAL_GetTick();

    taskEXIT_CRITICAL();

    if (fault)
        invalidate(&copy);
    else
        expire(&copy, now);

    *out = copy.data;
    *gga_tick_ms = copy.tick[MSG_GGA];

    return !fault &&
           (copy.seen & MSG_BIT(MSG_GGA)) &&
           copy.data.fix &&
           copy.data.fix_type == GPS_FIX_3D;
}
