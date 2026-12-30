#include "fft.h"

#define FFT_RING_SIZE 256u

/* On STM32F405 (little-endian), this matches Python struct '<2sHIhhhHB'. */
typedef struct __attribute__((packed))
{
    uint8_t sync0;          // 0xA5
    uint8_t sync1;          // 0x5A

    uint16_t seq;
    uint32_t time_us;

    int16_t gx_raw;         // deg/s * 100
    int16_t gy_raw;         // deg/s * 100

    int16_t gx_filtered;    // deg/s * 100
    int16_t gy_filtered;    // deg/s * 100

    uint16_t throttle;

    uint8_t checksum;
} FFT_Packet;

typedef char fft_packet_size_check[
    (sizeof(FFT_Packet) == 19) ? 1 : -1
];
typedef char fft_ring_power_of_two[((FFT_RING_SIZE & (FFT_RING_SIZE - 1u)) == 0) ? 1 : -1];

static UART_HandleTypeDef *fft_uart;
static FFT_Packet fft_ring[FFT_RING_SIZE];
static FFT_Packet fft_dma_packet;
static volatile uint16_t fft_head, fft_tail;
static volatile uint8_t fft_uart_busy;
static volatile uint32_t fft_dropped;
static uint16_t fft_sequence;
static uint32_t fft_prev_cycle;
static uint64_t fft_total_cycles;
static uint32_t fft_clock_mhz;

void FFT_Telemetry_Init(UART_HandleTypeDef *huart)
{
    fft_uart = huart;
    fft_head = 0;
    fft_tail = 0;
    fft_uart_busy = 0;
    fft_dropped = 0;
    fft_sequence = 0;
    fft_total_cycles = 0;
    fft_prev_cycle = DWT->CYCCNT;
    fft_clock_mhz = SystemCoreClock / 1000000u;
}

void FFT_Telemetry_Push(uint32_t imu_cycle,
                        float gx_raw_dps,
                        float gy_raw_dps,
                        float gx_filtered_dps,
                        float gy_filtered_dps,
                        uint16_t throttle_cmd)
{
    if (fft_uart == NULL || fft_clock_mhz == 0u) return;

    /* Unsigned subtraction handles the 32-bit CYCCNT wrap. */
    fft_total_cycles += (uint32_t)(imu_cycle - fft_prev_cycle);
    fft_prev_cycle = imu_cycle;

    FFT_Packet p;
    p.sync0 = 0xA5;
    p.sync1 = 0x5A;
    p.seq = fft_sequence++;
    p.time_us = (uint32_t)(fft_total_cycles / fft_clock_mhz);
    p.gx_raw =
        (int16_t)(gx_raw_dps * 100.0f);

    p.gy_raw =
        (int16_t)(gy_raw_dps * 100.0f);

    p.gx_filtered =
        (int16_t)(gx_filtered_dps * 100.0f);

    p.gy_filtered =
        (int16_t)(gy_filtered_dps * 100.0f);

    p.throttle = throttle_cmd;
    p.checksum = 0;

    const uint8_t *raw = (const uint8_t *)&p;
    for (uint32_t i = 0; i < sizeof(p) - 1u; i++) p.checksum ^= raw[i];

    uint16_t next = (uint16_t)((fft_head + 1u) & (FFT_RING_SIZE - 1u));
    if (next == fft_tail) {
        fft_dropped++;
        return;
    }

    fft_ring[fft_head] = p;
    __DMB();
    fft_head = next;
}

void FFT_Telemetry_Process(void)
{
    if (fft_uart == NULL || fft_uart_busy || fft_tail == fft_head) return;

    __DMB();
    fft_dma_packet = fft_ring[fft_tail];
    fft_uart_busy = 1;

    if (HAL_UART_Transmit_DMA(fft_uart, (uint8_t *)&fft_dma_packet,
                              (uint16_t)sizeof(fft_dma_packet)) == HAL_OK) {
        fft_tail = (uint16_t)((fft_tail + 1u) & (FFT_RING_SIZE - 1u));
    } else {
        fft_uart_busy = 0;
    }
}

void FFT_Telemetry_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (fft_uart != NULL && huart == fft_uart) fft_uart_busy = 0;
}

uint32_t FFT_Telemetry_Dropped(void)
{
    return fft_dropped;
}
