/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "math.h"
#include "string.h"
#include "Lora.h"
#include "bmp580.h"
#include "baro.h"
#include "hold.h"
#include "gps.h"
#include "dshot.h"
#include "fft.h"
#include "gyro_notch.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct __attribute__((packed))
{
    uint16_t ch1;
    uint16_t ch2;
    uint16_t ch3;
    uint16_t ch4;
    uint8_t bt1;
    uint8_t bt2;
} DroneControl_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//Bộ lọc
#define COMP_TAU    	3.0f
#define ACC_LPF_FC		5.0f //10.0f
#define RATE_LPF_FC 	90.0f//60.0f
#define DTERM_LPF   	35.0f//60.0f

//Giới hạn
#define TARGET_RATE_MAX 	100.0f//phản ứng ì tăng, rung thì giảm
#define RATE_MAX_I 			20.0f
#define ANGLE_MAX_I 		15.0f
#define CLAMP_OUTPUT 		300.0f
#define YAW_CLAMP_OUTPUT 	200.0f
#define YAW_RATE_MAX 		150.0f

#define FAILSAFE_COUNT_LIMIT 200
#define IMU_READY_FLAG 1U

//MPU6500
#define MPU6500_CS_LOW()  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_RESET)
#define MPU6500_CS_HIGH() HAL_GPIO_WritePin(GPIOD, GPIO_PIN_2, GPIO_PIN_SET)

// Register
#define MPU6500_WHO_AM_I     0x75
#define MPU6500_PWR_MGMT_1   0x6B
#define MPU6500_SMPLRT_DIV   0x19
#define MPU6500_GYRO_CONFIG  0x1B
#define MPU6500_ACCEL_CONFIG 0x1C
#define MPU6500_CONFIG       0x1A
#define MPU6500_ACCEL_XOUT_H 0x3B
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;
DMA_HandleTypeDef hdma_spi3_rx;
DMA_HandleTypeDef hdma_spi3_tx;

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;
DMA_HandleTypeDef hdma_tim1_ch2;
DMA_HandleTypeDef hdma_tim1_ch3;
DMA_HandleTypeDef hdma_tim1_ch4_trig_com;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_usart2_tx;
DMA_HandleTypeDef hdma_usart6_rx;
DMA_HandleTypeDef hdma_usart6_tx;

/* Definitions for myTask00 */
osThreadId_t myTask00Handle;
const osThreadAttr_t myTask00_attributes = {
  .name = "myTask00",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for myTask01 */
osThreadId_t myTask01Handle;
const osThreadAttr_t myTask01_attributes = {
  .name = "myTask01",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for myTask02 */
osThreadId_t myTask02Handle;
const osThreadAttr_t myTask02_attributes = {
  .name = "myTask02",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for myTask03 */
osThreadId_t myTask03Handle;
const osThreadAttr_t myTask03_attributes = {
  .name = "myTask03",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* USER CODE BEGIN PV */
DShot_t esc;
uint8_t arm=0;

uint8_t spi_tx[15];
uint8_t spi_rx[15];

int16_t ax,ay,az,gx,gy,gz;
float AX,AY,AZ,GX,GY,GZ;
float AX_f=0,AY_f=0,AZ_f=0;

float GX_rate=0;
float GY_rate=0;
float GZ_rate=0;

float GX_raw_rate = 0.0f;/////////////////////////
float GY_raw_rate = 0.0f;/////////////////////////

float GX_rate_1=0, GX_rate_2=0;
float GY_rate_1=0, GY_rate_2=0;
float GZ_rate_1=0, GZ_rate_2=0;

float GX_before = 0;
float GY_before = 0;
float GZ_before = 0;

float roll_angle_befor  = 0.0f;
float pitch_angle_befor = 0.0f;

float raw_D_roll = 0;
float raw_D_pitch = 0;
float raw_D_yaw = 0;

float D_roll_filter_1 = 0, D_roll_filter_2 = 0;
float D_pitch_filter_1 = 0, D_pitch_filter_2 = 0;
float D_yaw_filter_1 = 0, D_yaw_filter_2 = 0;

float throttle;
float roll=0;
float pitch=0;

float roll_angle=0;
float pitch_angle=0;

float roll_offset;
float pitch_offset;
//static const float roll_offset  = -0.1286f;
//static const float pitch_offset = -0.1595f;

float gx_bias;
float gy_bias;
float gz_bias;

float roll_real;
float pitch_real;

float roll_target=0;
float pitch_target=0;
float yaw_target=0;

float pitch_trim = 15.0f;
//angle
float ar_Kp=10.0f, ar_Ki=0.0f, ar_Kd=0.0f;
float ap_Kp=10.0f, ap_Ki=0.0f, ap_Kd=0.0f;
//rate
float rr_Kp=0.8f, rr_Ki=0.17f, rr_Kd=0.03f;
float pr_Kp=0.8f, pr_Ki=0.17f, pr_Kd=0.03f;
float yr_Kp=0.7f, yr_Ki=0.17f, yr_Kd=0.02;

float yaw_rate_P = 0;
float yaw_rate_D = 0;

float roll_angle_error,pitch_angle_error;
float roll_target_rate,pitch_target_rate;

float roll_rate_error,pitch_rate_error,yaw_rate_error;
float roll_rate_I,pitch_rate_I,yaw_rate_I;
float roll_angle_I,pitch_angle_I;

float roll_out,pitch_out,yaw_out;
float M1,M2,M3,M4;

uint8_t baro_initialized = 0;
uint8_t baro_ready = 0;

volatile DroneControl_t rx_data;
volatile uint8_t imu_ready = 0 ;

uint32_t last_time=0;
float dt=0.002f;//500hz

LoRa myLoRa;
uint8_t Lora_stat=0;
//interrrup lora
volatile uint8_t rx_flag = 0;

volatile uint8_t imu_ok = 0;
static volatile uint32_t fft_imu_cycle = 0;/* Moc mau cho log FFT sau nay. */
static volatile uint8_t imu_task_active = 0; /* Cho phep callback bao task. */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_SPI3_Init(void);
static void MX_I2C1_Init(void);
void StartTask00(void *argument);
void StartTask01(void *argument);
void StartTask02(void *argument);
void StartTask03(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void MPU6500_SPI_SetSpeed(uint32_t prescaler)
{
    __HAL_SPI_DISABLE(&hspi3);
    hspi3.Instance->CR1 &= ~SPI_CR1_BR_Msk;
    hspi3.Instance->CR1 |= prescaler;
    __HAL_SPI_ENABLE(&hspi3);
}
void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}
void MPU6500_Write(uint8_t reg, uint8_t data)
{
    uint8_t tx[2];
    tx[0] = reg & 0x7F;
    tx[1] = data;

    MPU6500_CS_LOW();
    HAL_SPI_Transmit(&hspi3, tx, 2, 100);
    MPU6500_CS_HIGH();
}
uint8_t MPU6500_Read(uint8_t reg)
{
    uint8_t tx = reg | 0x80;
    uint8_t rx;

    MPU6500_CS_LOW();
    HAL_SPI_Transmit(&hspi3, &tx, 1, 100);
    HAL_SPI_Receive(&hspi3, &rx, 1, 100);
    MPU6500_CS_HIGH();

    return rx;
}
uint8_t MPU6500_Init(void)//void MPU6500_Init(void)
{
    uint8_t check;

    MPU6500_CS_HIGH();
    HAL_Delay(10);

    check = MPU6500_Read(MPU6500_WHO_AM_I);

    if(check == 0x70)
    {
        MPU6500_Write(MPU6500_PWR_MGMT_1, 0x00);
        HAL_Delay(10);

        MPU6500_Write(MPU6500_SMPLRT_DIV, 0x00);//0x01
        MPU6500_Write(MPU6500_GYRO_CONFIG, 0x00);
        MPU6500_Write(MPU6500_ACCEL_CONFIG, 0x00);
        MPU6500_Write(MPU6500_CONFIG, 0x01);//0x05

        imu_ok = 1;
        return 1;
    }
    imu_ok = 0;
    return 0;
}
void MPU6500_Read_DMA(void)
{
    spi_tx[0] = MPU6500_ACCEL_XOUT_H | 0x80;
    MPU6500_CS_LOW();
    HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive_DMA(&hspi3, spi_tx, spi_rx, 15);

    if(ret == HAL_BUSY)
    {
        MPU6500_CS_HIGH();
    }
    if(ret == HAL_ERROR)
    {
        MPU6500_CS_HIGH();
    }
}
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if(hspi->Instance == SPI3)
    {
        MPU6500_CS_HIGH();

        ax = (int16_t)(spi_rx[1] << 8 | spi_rx[2]);
        ay = (int16_t)(spi_rx[3] << 8 | spi_rx[4]);
        az = (int16_t)(spi_rx[5] << 8 | spi_rx[6]);

        gx = (int16_t)(spi_rx[9] << 8 | spi_rx[10]);
        gy = (int16_t)(spi_rx[11] << 8 | spi_rx[12]);
        gz = (int16_t)(spi_rx[13] << 8 | spi_rx[14]);

        AX = ax / 16384.0f;
        AY = ay / 16384.0f;
        AZ = az / 16384.0f;

        GX = gx / 131.0f;
        GY = gy / 131.0f;
        GZ = gz / 131.0f;

        fft_imu_cycle = DWT->CYCCNT;

        imu_ready = 1;

        if (imu_task_active)
        {
            (void)osThreadFlagsSet(myTask00Handle,IMU_READY_FLAG);
        }
    }
}
void Giatoc(void)
{
	static uint8_t acc_seeded = 0;
	if (!acc_seeded)
	{
		AX_f = AX;  AY_f = AY;  AZ_f = AZ;
		acc_seeded = 1;
	}
	float alpha_a = (2.0f * M_PI * ACC_LPF_FC * dt) / (1.0f + 2.0f * M_PI * ACC_LPF_FC * dt);

	AX_f = AX_f+alpha_a*(AX-AX_f);
	AY_f = AY_f+alpha_a*(AY-AY_f);
	AZ_f = AZ_f+alpha_a*(AZ-AZ_f);

	roll_angle  = atan2(AY_f,AZ_f)*57.2958;
	pitch_angle = atan2(-AX_f,sqrt(AY_f*AY_f+AZ_f*AZ_f))*57.2958;
}
void MPU6500_Calibrate(void)
{
    roll_offset=0.0f;
    pitch_offset=0.0f;

    gx_bias=0.0f;
    gy_bias=0.0f;
    gz_bias=0.0f;

    HAL_Delay(500);

    for(int i=0;i<1000;i++)
    {
        imu_ready = 0;
        MPU6500_Read_DMA();

        while(!imu_ready);
        Giatoc();

        gx_bias+=GX;
        gy_bias+=GY;
        gz_bias+= GZ;

        roll_offset += roll_angle;
        pitch_offset += pitch_angle;

        HAL_Delay(2);
    }
    gx_bias/=1000;
    gy_bias/=1000;
    gz_bias/=1000;

    roll_offset /= 1000;
    pitch_offset /= 1000;
}
//void MPU6500_Calibrate(void)
//{
//    const int samples = 1000;
//
//    gx_bias = 0.0f;
//    gy_bias = 0.0f;
//    gz_bias = 0.0f;
//
//    HAL_Delay(500);
//
//    for (int i = 0; i < samples; i++)
//    {
//        imu_ready = 0;
//        MPU6500_Read_DMA();
//
//        while (!imu_ready)
//        {
//        }
//
//        gx_bias += GX;
//        gy_bias += GY;
//        gz_bias += GZ;
//
//        Giatoc();
//        HAL_Delay(2);
//    }
//
//    gx_bias /= samples;
//    gy_bias /= samples;
//    gz_bias /= samples;
//
//    roll  = roll_angle;
//    pitch = pitch_angle;
//}
//LPF (Low-Pass Filter)
void Loc(void)
{
	float GX_l=GX-gx_bias;
	float GY_l=GY-gy_bias;
	float GZ_l=GZ-gz_bias;

	GX_raw_rate = GX_l;
	GY_raw_rate = GY_l;

    GyroNotch_Update((uint16_t)throttle);

	GX_l = GyroNotch_ApplyRoll(GX_l);
	GY_l = GyroNotch_ApplyPitch(GY_l);
	GZ_l = GyroNotch_ApplyYaw(GZ_l);

	float alpha_rate=(2.0f * M_PI * dt * RATE_LPF_FC) / (1.0f + 2.0f * M_PI * dt * RATE_LPF_FC);

	GX_rate_1 += alpha_rate * (GX_l - GX_rate_1);
	GX_rate_2 += alpha_rate * (GX_rate_1 - GX_rate_2);
	GX_rate = GX_rate_2;

	GY_rate_1 += alpha_rate * (GY_l - GY_rate_1);
	GY_rate_2 += alpha_rate * (GY_rate_1 - GY_rate_2);
	GY_rate = GY_rate_2;

	GZ_rate_1 += alpha_rate * (GZ_l - GZ_rate_1);
	GZ_rate_2 += alpha_rate * (GZ_rate_1 - GZ_rate_2);
	GZ_rate = GZ_rate_2;

	float alpha_c = COMP_TAU / (COMP_TAU + dt);

    roll  = alpha_c * (roll  + GX_rate * dt) + (1.0f - alpha_c) * roll_angle;
    pitch = alpha_c * (pitch + GY_rate * dt) + (1.0f - alpha_c) * pitch_angle;

	roll_real=roll-roll_offset;
	pitch_real=pitch-pitch_offset;
}
float clamp(float x,float max)
{
	if(x > max) x = max;
	if(x < -max) x = -max;
	return x;
}
void PID_control(void)
{
	//ANGLE LOOP
	//error angle
	roll_angle_error  = roll_target  - roll_real;
	pitch_angle_error = pitch_target - pitch_real;
	//P
	float roll_angle_P  = ar_Kp * roll_angle_error;
	float pitch_angle_P = ap_Kp * pitch_angle_error;
	//D
	float roll_angle_D  = ar_Kd * (roll_angle_error  - roll_angle_befor)  / dt;
 	float pitch_angle_D = ap_Kd * (pitch_angle_error - pitch_angle_befor) / dt;
 	roll_angle_befor  = roll_angle_error;
 	pitch_angle_befor = pitch_angle_error;
 	//I
 	roll_angle_I   += ar_Ki * roll_angle_error  * dt;
 	pitch_angle_I  += ap_Ki * pitch_angle_error * dt;
 	roll_angle_I  = clamp(roll_angle_I,  ANGLE_MAX_I);
 	pitch_angle_I = clamp(pitch_angle_I, ANGLE_MAX_I);
 	//PID
 	roll_target_rate  = roll_angle_P  + roll_angle_I  + roll_angle_D;
 	pitch_target_rate = pitch_angle_P + pitch_angle_I + pitch_angle_D;
	//clamp angle
	roll_target_rate = clamp(roll_target_rate,TARGET_RATE_MAX);
	pitch_target_rate = clamp(pitch_target_rate,TARGET_RATE_MAX);

	//RATE LOOP
	//error rate
	roll_rate_error=roll_target_rate - GX_rate;
	pitch_rate_error=pitch_target_rate-GY_rate;
	//P
	float roll_rate_P=rr_Kp*roll_rate_error;
	float pitch_rate_P=pr_Kp*pitch_rate_error;
	//D
	raw_D_roll = (GX_rate-GX_before)/dt;
	raw_D_pitch = (GY_rate-GY_before)/dt;

	float alpha_d =(2.0f * M_PI * DTERM_LPF * dt) /(1.0f + 2.0f * M_PI * DTERM_LPF * dt);

	D_roll_filter_1 += alpha_d*(raw_D_roll - D_roll_filter_1);
	D_roll_filter_2 += alpha_d*(D_roll_filter_1 - D_roll_filter_2);

	D_pitch_filter_1 += alpha_d*(raw_D_pitch - D_pitch_filter_1);
	D_pitch_filter_2 += alpha_d*(D_pitch_filter_1 - D_pitch_filter_2);

	float roll_rate_D  = -rr_Kd * D_roll_filter_2;
	float pitch_rate_D = -pr_Kd * D_pitch_filter_2;

	GX_before=GX_rate;
	GY_before=GY_rate;
	//I
	roll_rate_I  += rr_Ki * roll_rate_error  * dt;
	pitch_rate_I += pr_Ki * pitch_rate_error * dt;
	//clamp
	roll_rate_I=clamp(roll_rate_I,RATE_MAX_I);
	pitch_rate_I=clamp(pitch_rate_I,RATE_MAX_I);
	//PID
	roll_out  = roll_rate_P  + roll_rate_D  + roll_rate_I;
	pitch_out = pitch_rate_P + pitch_rate_D + pitch_rate_I - pitch_trim;

	//Yaw
	yaw_rate_error = yaw_target - GZ_rate;
	yaw_rate_P = yr_Kp*yaw_rate_error;

	raw_D_yaw = (GZ_rate-GZ_before)/dt;

	D_yaw_filter_1 += alpha_d*(raw_D_yaw - D_yaw_filter_1);
	D_yaw_filter_2 += alpha_d*(D_yaw_filter_1 - D_yaw_filter_2);
	yaw_rate_D = -yr_Kd*D_yaw_filter_2;

	GZ_before = GZ_rate;

	yaw_rate_I += yr_Ki * yaw_rate_error*dt;
	yaw_rate_I = clamp(yaw_rate_I,RATE_MAX_I);
	yaw_out = yaw_rate_P + yaw_rate_D + yaw_rate_I;

}
void clamp_PID(void)
{
	roll_out  = clamp(roll_out ,CLAMP_OUTPUT);
	pitch_out = clamp(pitch_out,CLAMP_OUTPUT);
	yaw_out   = clamp(yaw_out  ,YAW_CLAMP_OUTPUT);
}
void reset(void)
{
	roll_angle_I  = 0;
	pitch_angle_I = 0;

	roll_rate_I  = 0;
	pitch_rate_I = 0;
	yaw_rate_I   = 0;

	D_roll_filter_1  = 0, D_roll_filter_2  = 0;
	D_pitch_filter_1 = 0, D_pitch_filter_2 = 0;
	D_yaw_filter_1   = 0, D_yaw_filter_2   = 0;

	GX_before = GX_rate;
	GY_before = GY_rate;
	GZ_before = GZ_rate;
}
void Motor_mix(void)
{
	M1=throttle - roll_out + pitch_out + yaw_out;
	M2=throttle + roll_out + pitch_out - yaw_out;
	M3=throttle + roll_out - pitch_out + yaw_out;
	M4=throttle - roll_out - pitch_out - yaw_out;
}
void Limit_PWM(void)
{
    if(M1 > 2000) M1 = 2000;
    if(M1 < 1000) M1 = 1000;

    if(M2 > 2000) M2 = 2000;
    if(M2 < 1000) M2 = 1000;

    if(M3 > 2000) M3 = 2000;
    if(M3 < 1000) M3 = 1000;

    if(M4 > 2000) M4 = 2000;
    if(M4 < 1000) M4 = 1000;
}
void Set_PWM_ESC(void)
{
	DShot_Send(&esc, DShot_FromUs(M1), DShot_FromUs(M2),
			DShot_FromUs(M3), DShot_FromUs(M4));
}

float map(uint16_t x,float max)
{
    return ((float)x - 1500.0f) / 500.0f * max; //giới hạn góc
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    FFT_Telemetry_TxCpltCallback(huart);
}
void XaGaMatSong(uint8_t lan_dau)
{
    static uint32_t bat_dau_ms;
    static uint16_t ga_bat_dau = 1000;

    // Chi chot ga va thoi gian o lan goi dau.
    if (lan_dau)
    {
        ga_bat_dau = rx_data.ch1;

        if (ga_bat_dau < 1000) ga_bat_dau = 1000;
        if (ga_bat_dau > 2000) ga_bat_dau = 2000;

        bat_dau_ms = HAL_GetTick();
    }

    uint32_t da_qua_ms =
        (uint32_t)(HAL_GetTick() - bat_dau_ms);

    DroneControl_t safe = {
        1000, 1500, 1500, 1500, 0, 0
    };

    if (arm == 1 && rx_data.bt1 == 1 &&
        da_qua_ms < 10000U)
    {
        // Giam tu ga ban dau ve 1000 trong 5 giay.
        safe.ch1 = ga_bat_dau -
            ((uint32_t)(ga_bat_dau - 1000) *
             da_qua_ms / 10000U);

        safe.bt1 = 1;  // Van cho motor chay khi dang xa ga.
    }

    taskENTER_CRITICAL();
    rx_data = safe;

    if (safe.bt1 == 0)
        arm = 0;      // Het 5 giay thi dung motor.

    taskEXIT_CRITICAL();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_USART6_UART_Init();
  MX_SPI3_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  DShot_Init(&esc, &htim1);
  DShot_Arm(&esc, 3000);

  DWT_Init();

  FFT_Telemetry_Init(&huart2);
  GyroNotch_Init(500.0f);

  MPU6500_Init();
  MPU6500_Calibrate();
  MPU6500_SPI_SetSpeed(SPI_BAUDRATEPRESCALER_4);

  baro_ready = BMP580_Init();
  if (baro_ready)
  {
	  baro_initialized = 1;
  }
  Baro_Reset();

  GPS_Init();
  Hold_Reset();

  last_time = DWT->CYCCNT;

  //lora
  myLoRa = newLoRa();

  myLoRa.CS_port         = NSS_GPIO_Port;
  myLoRa.CS_pin          = NSS_Pin;
  myLoRa.reset_port      = RST_GPIO_Port;
  myLoRa.reset_pin       = RST_Pin;
  myLoRa.DIO0_port       = DIO0_GPIO_Port;
  myLoRa.DIO0_pin        = DIO0_Pin;
  myLoRa.hSPIx           = &hspi1;

  myLoRa.frequency             = 433;             // default = 433 MHz
  myLoRa.spredingFactor        = SF_7;            // default = SF_7
  myLoRa.bandWidth             = BW_500KHz;       // default = BW_125KHz
  myLoRa.crcRate               = CR_4_5;          // default = CR_4_5
  myLoRa.power                 = POWER_20db;      // default = 20db
  myLoRa.overCurrentProtection = 180;             // default = 100 mA
  myLoRa.preamble              = 8;              // default = 8;

  if(LoRa_init(&myLoRa) == LORA_OK)
  {
	  Lora_stat=1;
	  HAL_UART_Transmit(&huart2,(uint8_t*)"INIT OK\r\n",9,100);
  	  LoRa_startReceiving(&myLoRa);
  }
  else
  {
	  HAL_UART_Transmit(&huart2,(uint8_t*)"INIT FAIL\r\n",11,100);
  }


  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of myTask00 */
  myTask00Handle = osThreadNew(StartTask00, NULL, &myTask00_attributes);

  /* creation of myTask01 */
  myTask01Handle = osThreadNew(StartTask01, NULL, &myTask01_attributes);

  /* creation of myTask02 */
  myTask02Handle = osThreadNew(StartTask02, NULL, &myTask02_attributes);

  /* creation of myTask03 */
  myTask03Handle = osThreadNew(StartTask03, NULL, &myTask03_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 279;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA1_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  /* DMA2_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
  /* DMA2_Stream4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream4_IRQn);
  /* DMA2_Stream6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream6_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, NSS_Pin|RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CS_GPIO_Port, CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : NSS_Pin RST_Pin */
  GPIO_InitStruct.Pin = NSS_Pin|RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO0_Pin */
  GPIO_InitStruct.Pin = DIO0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(DIO0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : CS_Pin */
  GPIO_InitStruct.Pin = CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == DIO0_Pin)
    {
        rx_flag = 1; // Có dữ liệu từ LoRa
    }
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart,
                                uint16_t Size)
{
	if (huart == &huart6)
	    {
	        GPS_UART_Callback(Size);
	    }
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart6)
    {
        GPS_UART_ErrorCallback();
    }
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartTask00 */
/**
  * @brief  Function implementing the myTask00 thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTask00 */
void StartTask00(void *argument)
{
  /* USER CODE BEGIN 5 */
	DroneControl_t local_rx;

//	MPU6500_Read_DMA();
//	uint32_t tick = osKernelGetTickCount();

	uint32_t tick = osKernelGetTickCount();
	imu_task_active = 1u;

  /* Infinite loop */
  for(;;)
  {
	  imu_ready = 0;
	  MPU6500_Read_DMA();

	  uint32_t imu_flags = osThreadFlagsWait(IMU_READY_FLAG,osFlagsWaitAny,osWaitForever);
	  if (((imu_flags & osFlagsError) == 0u) && imu_ready)
	  {
		  imu_ready = 0;

		  uint32_t now = DWT->CYCCNT;
		  dt = (now - last_time)/(float)SystemCoreClock;
		  last_time = now;

		  if (dt > 0.005f) dt = 0.005f;
		  if (dt < 0.001f) dt = 0.001f;

		  taskENTER_CRITICAL();
		  local_rx = rx_data;
		  taskEXIT_CRITICAL();

		  throttle = local_rx.ch1;
		  if(throttle > 2000) throttle = 2000;
		  if(throttle < 1000) throttle = 1000;

		  roll_target  = -map(local_rx.ch4,30.0f);//90.0  (90 đ)
		  pitch_target = -map(local_rx.ch3,50.0f);
		  yaw_target   = -map(local_rx.ch2,YAW_RATE_MAX);

		  Giatoc();
		  Loc();

		  Alt_Acc(AX_f, AY_f, AZ_f, roll, pitch);
		  Baro_Kal(alt_acc, dt);
		  throttle = Baro_Throttle(throttle, local_rx.bt2, (arm && local_rx.bt1), dt);

		  Hold_Control(1u,(arm && local_rx.bt1 && local_rx.ch1 > 1100u),dt,&roll_target,&pitch_target);
//		  FFT_Telemetry_Push(fft_imu_cycle,GX_raw_rate,GY_raw_rate,GX_rate,GY_rate,(uint16_t)throttle);

		  PID_control();
		  clamp_PID();

		  Motor_mix();
		  Limit_PWM();

		  if(local_rx.bt1==1 && arm==1)
		  {
			  if(throttle < 1050)
				  reset();
			  Set_PWM_ESC();
		  }
		  else
		  {
			  reset();
			  DShot_Send(&esc, 0, 0, 0, 0);
		  }
	  }
	  tick+=2;
	  osDelayUntil(tick);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask01 */
/**
* @brief Function implementing the myTask01 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask01 */
void StartTask01(void *argument)
{
  /* USER CODE BEGIN StartTask01 */
	uint32_t gps_poll_tick = HAL_GetTick();
  /* Infinite loop */
  for(;;)
  {
	  if (baro_initialized && baro_ready)
	  {
		  uint8_t result = BMP580_ReadData();
		  uint32_t now_ms = HAL_GetTick();

		  if (result == BMP580_READ_NEW)
		  {
			  if (Baro_Calibrate(BMP580_GetPre(), now_ms))
			  {
				  BaroData_t sample = {0};

				  sample.height_raw = BMP580_GetAlt(baro_p0);
				  sample.velocity = Baro_Vel(sample.height_raw, now_ms);

				  sample.tick = now_ms;

				  sample.ready = isfinite(sample.height_raw) &&isfinite(sample.velocity);

				  taskENTER_CRITICAL();
				  baro_data = sample;
				  taskEXIT_CRITICAL();
			  }
		  }
		  else if (result == BMP580_READ_ERROR)
		  {
			  taskENTER_CRITICAL();
			  baro_data.ready = 0;
			  taskEXIT_CRITICAL();
		  }
	  }
	  uint32_t gps_now = HAL_GetTick();

	  if ((uint32_t)(gps_now - gps_poll_tick) >= 20u)
	  {
		  gps_poll_tick = gps_now;

		  GPS_t gps_sample;
		  uint32_t sample_tick;

		  /* Thu vien doc cam bien. */
		  GPS_Process();

		  uint8_t gps_valid =
				  GPS_GetPositionSample(&gps_sample,&sample_tick);

		  /* Thu vien giu vi tri. */
	        Hold_UpdateGPS(gps_sample.latitude,gps_sample.longitude,sample_tick,gps_valid);
	  }
	  osDelay(5);
  }
  /* USER CODE END StartTask01 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the myTask02 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
	uint32_t couter=0;
  /* Infinite loop */
  for(;;)
  {
	  uint8_t got_valid_packet = 0;

	  if (rx_flag == 1)
	  {
		  DroneControl_t rx_ctrl;
		  if(LoRa_receive(&myLoRa, (uint8_t*)&rx_ctrl, sizeof(rx_ctrl)) == sizeof(rx_ctrl))
		  {
			  if(rx_ctrl.ch1 >= 1000 && rx_ctrl.ch1 <= 2000 &&
					  rx_ctrl.ch2 >= 1000 && rx_ctrl.ch2 <= 2000 &&
					  rx_ctrl.ch3 >= 1000 && rx_ctrl.ch3 <= 2000 &&
					  rx_ctrl.ch4 >= 1000 && rx_ctrl.ch4 <= 2000 &&
					  rx_ctrl.bt1 <= 1 && rx_ctrl.bt2 <= 1)
			  {
				  taskENTER_CRITICAL();
				  rx_data = rx_ctrl;
				  taskEXIT_CRITICAL();

				  got_valid_packet = 1; // chỉ set khi dữ liệu thực sự hợp lệ
				  if(rx_ctrl.bt1 == 0)
				         arm = (rx_ctrl.ch1 <= 1050);
			  }
		  }
		  LoRa_write(&myLoRa, 0x12, 0xFF);
		  rx_flag = 0;
	  }
	  if(got_valid_packet)
	  {
		  couter = 0;
	  }
	  else
	  {
		  couter++;
	  }
//	  if(couter >= FAILSAFE_COUNT_LIMIT)
//	  {
//		  DroneControl_t safe = {1000, 1500, 1500, 1500, 0};
//		  taskENTER_CRITICAL();
//		  rx_data = safe;
//		  taskEXIT_CRITICAL();
//
//		  arm = 0;
//
//		  couter = FAILSAFE_COUNT_LIMIT;
//	  }
	  if (couter >= FAILSAFE_COUNT_LIMIT)
	  {
	      XaGaMatSong(couter == FAILSAFE_COUNT_LIMIT);

	      couter = FAILSAFE_COUNT_LIMIT + 1U;
	  }
	  osDelay(1);
  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the myTask03 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void *argument)
{
  /* USER CODE BEGIN StartTask03 */
	char Buff[512];
  /* Infinite loop */
  for(;;)
  {
//	  	  sprintf(Buff,"RT %.1f PT %.1f | R %.1f P %.1f | Ra %.1f Pa %.1f | Rr %.1f Pr%.1f | Ro %.1f Po%.1f | GX %.1f GY %.1f | RI %.2f PI %.2f |M1: %.0f M2: %.0f M3: %.0f M4: %.0f \r\n",
//	  			  roll_target, pitch_target,roll,pitch,roll_angle, pitch_angle,roll_real,pitch_real,roll_out,pitch_out,GX_rate, GY_rate,roll_rate_I,
//	  			  pitch_rate_I,M1,M2,M3,M4);

//	  	  snprintf(Buff, sizeof(Buff),
//	  	      "YT %.1f GZ %.1f YE %.1f Yo %.2f YI %.2f | "
//	  	      "Rr %.1f Pr %.1f | "
//	  	      "M1 %.0f M2 %.0f M3 %.0f M4 %.0f\r\n",
//	  	      yaw_target, GZ_rate, yaw_rate_error,
//	  	      yaw_out, yaw_rate_I,
//	  	      roll_real, pitch_real,
//	  	      M1, M2, M3, M4);

//	  GPS_Process();
//
//	  sprintf(Buff,
//	          "FIX:%u SAT:%u LAT:%.6f LON:%.6f ALT:%.1f "
//	          "SPD:%.1f CRS:%.1f TIME:%02u:%02u:%02u\r\n",
//	          (unsigned int)gps.fix,
//	          (unsigned int)gps.satellites,
//	          gps.latitude,
//	          gps.longitude,
//	          gps.altitude,
//	          gps.speed,
//	          gps.course,
//	          (unsigned int)gps.hour,
//	          (unsigned int)gps.minute,
//	          (unsigned int)gps.second);

//	  FFT_Telemetry_Process();//coi rung tại tần số bao nhiêu cắt luôn


//	  uint32_t ms;
//	  uint8_t bt1, bt2, hold, baro_valid;
//	  uint16_t throttle_in;
//
//	  float throttle_out, m1;
//	  float temp, pre, alt, acc;
//	  float kal_h, kal_v, kal_bias;
//	  float h_target, base_throttle, v_target, vp;
//
//	  taskENTER_CRITICAL();
//
//	  ms   = HAL_GetTick();
//	  bt1  = rx_data.bt1;
//	  bt2  = rx_data.bt2;
//	  hold = alt_hold.active;
//
//	  throttle_in  = rx_data.ch1;
//	  throttle_out = alt_hold.output_throttle;
//	  m1 = M1;
//
//	  temp = bmp_temp;
//	  pre  = bmp_pre;
//
//	  baro_valid = baro_data.ready &&
//	      (uint32_t)(ms - baro_data.tick) <= BARO_MAX_AGE_MS;
//
//	  alt = baro_valid ? baro_data.height_raw : NAN;
//	  acc = alt_acc;
//
//	  kal_h    = kalman_ready ? kalman_height   : NAN;
//	  kal_v    = kalman_ready ? kalman_velocity : NAN;
//	  kal_bias = kalman_ready ? kalman_acc_bias : NAN;
//
//	  h_target      = alt_hold.h_target;
//	  base_throttle = alt_hold.base_throttle;
//	  v_target      = alt_v_target;
//	  vp            = velocity_P;
//
//	  taskEXIT_CRITICAL();
//
//	  snprintf(Buff, sizeof(Buff),
//	      "ms=%lu | bt1=%u bt2=%u hold=%u | "
//	      "throttle_in=%u throttle_out=%.0f | m1=%.0f | "
//	      "bmp_temp=%.2f bmp_pre=%.2f bmp_alt=%.3f | "
//	      "alt_acc=%.3f | "
//	      "kal_height=%.3f kal_velocity=%.3f kal_bias=%.3f | "
//	      "h_target=%.3f base_throttle=%.0f "
//	      "alt_v_target=%.3f velocity_P=%.3f\r\n",
//	      (unsigned long)ms,
//	      (unsigned int)bt1,
//	      (unsigned int)bt2,
//	      (unsigned int)hold,
//	      (unsigned int)throttle_in,
//	      throttle_out, m1,
//	      temp, pre, alt,
//	      acc,
//	      kal_h, kal_v, kal_bias,
//	      h_target, base_throttle, v_target, vp);
//
//	  HAL_UART_Transmit(
//	      &huart2, (uint8_t *)Buff, strlen(Buff), 100);
//
//	  osDelay(50);

//      GPS_Process();
//      snprintf(Buff, sizeof(Buff),
//          "GPSDBG | RX=%u DMA_LEFT=%lu UART_ERR=0x%08lX "
//              "GPS | FIX=%u TYPE=%u SAT=%u | "
//              "LAT=%.7f LON=%.7f | "
//              "SPD=%.2f km/h CRS=%.1f | "
//              "UTC=%02u:%02u:%02u\r\n",
//          (unsigned int)GPS_IsReceiving(),
//          (unsigned long)__HAL_DMA_GET_COUNTER(huart6.hdmarx),
//          (unsigned long)huart6.ErrorCode,
//          (unsigned int)gps.fix,
//		  (unsigned int)gps.fix_type,
//          (unsigned int)gps.satellites,
//          (double)gps.latitude,
//          (double)gps.longitude,
//          (double)gps.speed,
//          (double)gps.course,
//          (unsigned int)gps.hour,
//          (unsigned int)gps.minute,
//          (unsigned int)gps.second);
//
//      HAL_UART_Transmit(
//          &huart2,
//          (uint8_t *)Buff,
//          (uint16_t)strlen(Buff),
//          100);
//
	  osDelay(1);
  }
  /* USER CODE END StartTask03 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
