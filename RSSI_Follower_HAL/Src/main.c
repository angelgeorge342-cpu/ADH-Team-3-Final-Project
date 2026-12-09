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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define LEFT_ESP32_ADDR  (0x08 << 1)
#define RIGHT_ESP32_ADDR (0x09 << 1)
#define I2C_TIMEOUT 20      // ms; a 1-byte read takes <1 ms, so 20 is plenty
#define UPDATE_DELAY 100    // ms per loop (was 500; steering needs faster updates)

/* ---- Motors: Cytron MDD10A (PWMx = speed, DIRx = direction) ----
 * Left : PWM1 <- D3 (PB0, TIM3_CH3)   DIR1 <- D4 (PA3)
 * Right: PWM2 <- D6 (PB1, TIM3_CH4)   DIR2 <- D7 (PA4)
 * TIM3: 120 MHz / (0+1) / (5999+1) = 20 kHz PWM
 * (PB4/D5 avoided: it is a JTAG pin with a pull-up after reset -> motor
 *  would see PWM HIGH = full speed until TIM3 is configured)          */
#define PWM_PERIOD      (__HAL_TIM_GET_AUTORELOAD(&htim3) + 1U)  // follows CubeMX Period
#define LEFT_FWD        GPIO_PIN_SET  // flip to GPIO_PIN_RESET if left wheel spins backwards
#define RIGHT_FWD       GPIO_PIN_RESET  // flipped: right motor ran backwards on first test

/* ---- Common ---- */
#define RSSI_CLOSE      -50      // dBm: average stronger than this -> arrived, stop
#define RSSI_LOST       -120     // dBm: at/below this = "no data" (ESP32 sends -127)
#define ARM_DELAY_MS    3000     // wait after reset before motors may move

/* ---- Jump filter: ignore sudden spikes ---- */
#define JUMP_LIMIT_DB      20    // a change bigger than this vs. last good value is suspicious
#define JUMP_CONFIRM_LOOPS 5     // hold last good value this many loops (0.5 s); then accept

/* ---- Steering: left/right RSSI difference ---- */
/* Speed: fast when far, slow when close (#2, #5) */
#define MAX_SPEED       70       // % duty when beacon is far (100 overshot turns)
#define MIN_SPEED       35       // % duty just before stopping
#define RSSI_FAR        -70      // dBm: at/below this -> MAX_SPEED; ramps down to MIN at RSSI_CLOSE
#define CLOSE_HYST_DB   5        // stop at RSSI_CLOSE, resume only below RSSI_CLOSE-5 (#4)

/* Proportional steering (#1) */
#define DIFF_AVG_N      5        // average diff over 5 loops = 0.5 s (#3, was 1 s)
#define DIFF_DEADBAND   2        // |diff| <= 2 dB treated as 0 (noise)
#define KP_DIFF_PCT     3.0f     // no-gyro fallback: % track difference per dB of diff

/* Gyro (LSM6DSL on I2C2): diff -> target turn rate; gyro makes the robot hit that rate */
#define KP_TURN_DPS     4.0f     // target yaw rate (deg/s) per dB of diff  (diff +8 -> 32 deg/s left)
#define MAX_TURN_DPS    60.0f    // never ask for more than this turn rate
#define KFF_RATE        0.5f     // feed-forward: % track difference per deg/s target (open-loop guess)
#define KP_RATE         0.4f     // % per deg/s of rate error (correction from gyro)
#define KI_RATE         0.03f    // % per deg/s per loop (removes steady drift, e.g. one weaker track)
#define RATE_I_MAX      20.0f    // integral clamp (%)
#define GYRO_SIGN       1        // flip to -1 if turning LEFT by hand shows NEGATIVE yaw

/* ---- HC-SR04 ultrasonic: TRIG <- D8 (PB2), ECHO -> D2 (PD14) via 5V->3.3V divider ---- */
#define STOP_CM         30       // anything closer than this -> stop (target or obstacle)
#define RESUME_CM       40       // must be farther than this to drive again (hysteresis)
#define SLOW_CM         80       // closer than this -> speed ramps down toward MIN_SPEED
#define RSSI_NEAR       -60      // dBm: beacon this strong + something ahead = "ARRIVED" (else OBSTACLE)
#define US_TIMEOUT_US   25000    // no echo within 25 ms (> ~4 m) -> treat as "nothing ahead"
#define US_NONE_CM      999      // value used for "nothing in range"
#define RSSI_TRIM_DEFAULT -1     // dB added to (L-R). Measured with laptop beacon ADH3_BEACON
                                 // (20-30 ms adv), dead ahead, 540 samples: median raw L-R = +1.
                                 // (Old -11 came from the slow phone/laptop data - invalid.)
#define USE_AUTO_CAL    0        // 1 = re-measure trim during arming. Off: a 3 s window
                                 // landed in fades and was off by ~4 dB both times.
#define CAL_MIN_SAMPLES 10

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

DFSDM_Channel_HandleTypeDef hdfsdm1_channel2;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

OSPI_HandleTypeDef hospi1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

uint8_t leftData, rightData;
int8_t leftRSSI = -127, rightRSSI = -127;
HAL_StatusTypeDef leftStatus, rightStatus;
char uartBuffer[192];
int rssiTrim = RSSI_TRIM_DEFAULT;

/* Steering state */
int diffHist[DIFF_AVG_N];
uint8_t diffIdx = 0, diffCount = 0;
uint8_t arrived = 0;                // 1 = stopped at beacon (with hysteresis)

/* Ultrasonic state */
int usHist[3] = {US_NONE_CM, US_NONE_CM, US_NONE_CM};   // last 3 readings -> median
uint8_t usIdx = 0;
int distCm = US_NONE_CM;            // filtered distance ahead
uint8_t blocked = 0;                // 1 = something within STOP_CM (with hysteresis)

/* Gyro state */
uint8_t gyroAddr = 0;               // 8-bit I2C address that answered (0 = no gyro)
uint8_t gyroOk = 0, gyroFresh = 0;
float gyroBias = 0.0f;              // deg/s measured at rest during arming
float yawRate = 0.0f;               // deg/s, + = turning left (CCW from above)
float targetRate = 0.0f;            // deg/s the steering asked for
float rateI = 0.0f;                 // integral term (%)

typedef struct {
  int good;          // last accepted value (dBm)
  uint8_t pending;   // loops the current jump has persisted
  uint8_t valid;     // has 'good' been set yet?
} JumpFilter;
JumpFilter leftFilter = {0}, rightFilter = {0};
uint8_t leftHeld, rightHeld;        // 1 = this loop used the held value

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_DFSDM1_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_OCTOSPI1_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI3_Init(void);
static void MX_UART4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_USB_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Set one motor. speed: -100..100 (% duty), negative = reverse. */
static void Motor_Set(uint32_t channel, GPIO_TypeDef *dirPort, uint16_t dirPin,
                      GPIO_PinState fwd, int speed)
{
  if (speed > 100)  speed = 100;
  if (speed < -100) speed = -100;

  GPIO_PinState rev = (fwd == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
  HAL_GPIO_WritePin(dirPort, dirPin, (speed >= 0) ? fwd : rev);

  uint32_t duty = (uint32_t)(speed >= 0 ? speed : -speed);
  __HAL_TIM_SET_COMPARE(&htim3, channel, duty * PWM_PERIOD / 100);  // CCR = duty% of period
}

/* Immediate hard stop, safe to call from Error_Handler even before TIM3 init:
 * forces both PWM outputs LOW right now (OCxM = "force inactive" is not
 * preloaded, unlike CCR) and zeroes the compare values. */
void Motors_EmergencyStop(void)
{
  if (__HAL_RCC_TIM3_IS_CLK_ENABLED())
  {
    TIM3->CCMR2 = (TIM3->CCMR2 & ~(TIM_CCMR2_OC3M | TIM_CCMR2_OC4M))
                  | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC4M_2;   // 0100 = force inactive
    TIM3->CCR3 = 0;
    TIM3->CCR4 = 0;
  }
}

/* Read both ESP32s; a failed read is reported as -127 (same as "not found"). */
static void Read_RSSI(void)
{
  leftStatus  = HAL_I2C_Master_Receive(&hi2c1, LEFT_ESP32_ADDR,  &leftData,  1, I2C_TIMEOUT);
  rightStatus = HAL_I2C_Master_Receive(&hi2c1, RIGHT_ESP32_ADDR, &rightData, 1, I2C_TIMEOUT);
  leftRSSI  = (leftStatus  == HAL_OK) ? (int8_t)leftData  : -127;
  rightRSSI = (rightStatus == HAL_OK) ? (int8_t)rightData : -127;
}

/* Spike filter for one side. A reading that differs from the last good value by
 * more than JUMP_LIMIT_DB is ignored (last good value returned, *held = 1) until it
 * has persisted for JUMP_CONFIRM_LOOPS loops; then it is accepted as real. */
static int Filter_Jump(JumpFilter *f, int raw, uint8_t *held)
{
  *held = 0;
  if (!f->valid) { f->good = raw; f->valid = 1; return raw; }

  int delta = raw - f->good;
  if (delta < 0) delta = -delta;

  if (delta <= JUMP_LIMIT_DB) {            // normal change: accept
    f->good = raw;
    f->pending = 0;
    return raw;
  }
  if (++f->pending >= JUMP_CONFIRM_LOOPS) { // jump persisted: it's real
    f->good = raw;
    f->pending = 0;
    return raw;
  }
  *held = 1;                                // suspected glitch: keep old value
  return f->good;
}

static void Motors_Drive(int left, int right)
{
  Motor_Set(TIM_CHANNEL_3, ARD_D4_GPIO_Port, ARD_D4_Pin, LEFT_FWD,  left);
  Motor_Set(TIM_CHANNEL_4, ARD_D7_GPIO_Port, ARD_D7_Pin, RIGHT_FWD, right);
}

/* ================= Gyro: LSM6DSL on I2C2 (onboard) ================= */
#define LSM6DSL_WHO_AM_I  0x0F   // reads 0x6A
#define LSM6DSL_CTRL2_G   0x11
#define LSM6DSL_CTRL3_C   0x12
#define LSM6DSL_OUTZ_L_G  0x26
#define GYRO_DPS_PER_LSB  0.00875f   // 250 dps full scale: 8.75 mdps/LSB

static uint8_t Gyro_Init(void)
{
  const uint8_t addrs[2] = {0xD4, 0xD6};   // SA0 low / high (8-bit HAL addresses)
  for (int i = 0; i < 2; i++) {
    uint8_t who = 0;
    if (HAL_I2C_Mem_Read(&hi2c2, addrs[i], LSM6DSL_WHO_AM_I, I2C_MEMADD_SIZE_8BIT, &who, 1, 10) == HAL_OK
        && who == 0x6A) {
      gyroAddr = addrs[i];
      uint8_t ctrl3 = 0x44;   // BDU=1 (no torn reads), IF_INC=1 (auto-increment)
      uint8_t ctrl2 = 0x40;   // gyro ODR 104 Hz, 250 dps
      if (HAL_I2C_Mem_Write(&hi2c2, gyroAddr, LSM6DSL_CTRL3_C, I2C_MEMADD_SIZE_8BIT, &ctrl3, 1, 10) == HAL_OK &&
          HAL_I2C_Mem_Write(&hi2c2, gyroAddr, LSM6DSL_CTRL2_G, I2C_MEMADD_SIZE_8BIT, &ctrl2, 1, 10) == HAL_OK)
        return 1;
    }
  }
  return 0;
}

/* Raw yaw rate in deg/s (no bias removed). Returns 0 on I2C failure. */
static uint8_t Gyro_ReadZ(float *dps)
{
  uint8_t b[2];
  if (HAL_I2C_Mem_Read(&hi2c2, gyroAddr, LSM6DSL_OUTZ_L_G, I2C_MEMADD_SIZE_8BIT, b, 2, 5) != HAL_OK)
    return 0;
  int16_t raw = (int16_t)((b[1] << 8) | b[0]);
  *dps = GYRO_SIGN * raw * GYRO_DPS_PER_LSB;
  return 1;
}

/* ================= HC-SR04 ultrasonic ================= */
/* Microsecond timing from the CPU cycle counter (DWT): 120 MHz -> 120 cycles per us */
static void Us_TimerInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}
static inline uint32_t Us_Now(void) { return DWT->CYCCNT / (SystemCoreClock / 1000000U); }

/* One measurement: 10 us TRIG pulse, then time how long ECHO stays high.
 * Sound: ~58 us per cm round trip. Returns cm, or US_NONE_CM if no echo / out of range.
 * Blocks at most ~2 x US_TIMEOUT_US. */
static int Us_MeasureCm(void)
{
  HAL_GPIO_WritePin(ARD_D8_GPIO_Port, ARD_D8_Pin, GPIO_PIN_SET);
  uint32_t t0 = Us_Now();
  while (Us_Now() - t0 < 10) { }
  HAL_GPIO_WritePin(ARD_D8_GPIO_Port, ARD_D8_Pin, GPIO_PIN_RESET);

  t0 = Us_Now();                                            // wait for ECHO to go high
  while (HAL_GPIO_ReadPin(ARD_D2_GPIO_Port, ARD_D2_Pin) == GPIO_PIN_RESET)
    if (Us_Now() - t0 > US_TIMEOUT_US) return US_NONE_CM;   // sensor missing / not responding

  uint32_t start = Us_Now();                                // measure how long it stays high
  while (HAL_GPIO_ReadPin(ARD_D2_GPIO_Port, ARD_D2_Pin) == GPIO_PIN_SET)
    if (Us_Now() - start > US_TIMEOUT_US) return US_NONE_CM; // nothing in range
  return (int)((Us_Now() - start) / 58U);
}

/* Median of the last 3 readings: removes single bad echoes (HC-SR04 throws a few) */
static int Us_Filtered(int newCm)
{
  usHist[usIdx] = newCm;
  usIdx = (usIdx + 1) % 3;
  int a = usHist[0], b = usHist[1], c = usHist[2];
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

/* Distance ahead -> speed cap: MAX when clear, down to MIN_SPEED at STOP_CM */
static int SpeedForRange(int cm)
{
  if (cm >= SLOW_CM) return MAX_SPEED;
  if (cm <= STOP_CM) return MIN_SPEED;
  return MIN_SPEED + (MAX_SPEED - MIN_SPEED) * (cm - STOP_CM) / (SLOW_CM - STOP_CM);
}

/* ================= Steering ================= */
static void Steer_Reset(void) { diffIdx = 0; diffCount = 0; rateI = 0.0f; targetRate = 0.0f; }

/* Distance -> speed: MAX_SPEED when far (<= RSSI_FAR), ramps down to MIN_SPEED at RSSI_CLOSE */
static int SpeedForDistance(int avg)
{
  if (avg <= RSSI_FAR)   return MAX_SPEED;
  if (avg >= RSSI_CLOSE) return MIN_SPEED;
  return MIN_SPEED + (MAX_SPEED - MIN_SPEED) * (RSSI_CLOSE - avg) / (RSSI_CLOSE - RSSI_FAR);
}

static int Clamp(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* linkOk: both ESP32s answered and both heard the beacon. Returns averaged diff via *shown. */
static void Steer_Step(int linkOk, int avg, const char **action, int *lc, int *rc, int *shown)
{
  *lc = 0; *rc = 0; *shown = 0;
  // Safety first: something within STOP_CM -> stop, whatever the RSSI says (hysteresis to RESUME_CM)
  if (blocked) { if (distCm > RESUME_CM) blocked = 0; }
  else         { if (distCm < STOP_CM)   blocked = 1; }
  if (blocked) {
    *action = (linkOk && avg >= RSSI_NEAR) ? "STOP-ARRIVED" : "STOP-OBSTACLE";
    Steer_Reset();
    return;
  }

  if (!linkOk) { *action = "STOP-NODATA"; Steer_Reset(); return; }

  // Arrival with hysteresis: stop at RSSI_CLOSE, resume only below RSSI_CLOSE - CLOSE_HYST_DB
  if (arrived) { if (avg < RSSI_CLOSE - CLOSE_HYST_DB) arrived = 0; }
  else         { if (avg >= RSSI_CLOSE) arrived = 1; }
  if (arrived) { *action = "STOP-CLOSE"; Steer_Reset(); return; }

  // 0.5 s moving average of the bias-corrected difference (> 0: beacon to the left)
  diffHist[diffIdx] = leftRSSI - rightRSSI + rssiTrim;
  diffIdx = (diffIdx + 1) % DIFF_AVG_N;
  if (diffCount < DIFF_AVG_N) diffCount++;
  int sum = 0;
  for (uint8_t i = 0; i < diffCount; i++) sum += diffHist[i];
  int d = sum / diffCount;
  *shown = d;
  if (d >= -DIFF_DEADBAND && d <= DIFF_DEADBAND) d = 0;

  int base = SpeedForDistance(avg);               // slow down as the beacon gets close (RSSI)
  int capR = SpeedForRange(distCm);               // ...and as anything ahead gets close (ultrasonic)
  if (capR < base) base = capR;
  float corr;                                    // + = turn left (right track faster)
  if (gyroOk && gyroFresh) {
    // Outer loop: RSSI difference -> how fast we WANT to turn
    targetRate = KP_TURN_DPS * d;
    if (targetRate >  MAX_TURN_DPS) targetRate =  MAX_TURN_DPS;
    if (targetRate < -MAX_TURN_DPS) targetRate = -MAX_TURN_DPS;
    // Inner loop: gyro says how fast we ARE turning; push the tracks until they match
    float err = targetRate - yawRate;
    rateI += KI_RATE * err;
    if (rateI >  RATE_I_MAX) rateI =  RATE_I_MAX;
    if (rateI < -RATE_I_MAX) rateI = -RATE_I_MAX;
    corr = KFF_RATE * targetRate + KP_RATE * err + rateI;
  } else {
    targetRate = 0.0f;
    corr = KP_DIFF_PCT * d;                      // no gyro: plain proportional steering
  }

  int c = (int)corr;
  *lc = Clamp(base - c, 0, 100);                 // never reverse a track while following
  *rc = Clamp(base + c, 0, 100);
  *action = (c > 3) ? "LEFT" : (c < -3) ? "RIGHT" : "STRAIGHT";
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM3_Init();
  MX_ADC1_Init();
  MX_DFSDM1_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_OCTOSPI1_Init();
  MX_SPI1_Init();
  MX_SPI3_Init();
  MX_UART4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_USB_Init();
  /* USER CODE BEGIN 2 */

  const char startup[] = "RSSI Follower Initialized\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t *)startup, sizeof(startup) - 1, 100);

  // Start PWM on both channels at 0% so motors are stopped
  __HAL_DBGMCU_FREEZE_TIM3();   // PWM pauses when the debugger halts the core
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  Motors_Drive(0, 0);

#if USE_AUTO_CAL
  // Safety delay doubles as calibration: hold the beacon DEAD AHEAD during these 3 s.
  // Average (left - right) = this robot's antenna bias right now; trim cancels it.
  const char arming[] = "Calibrating 3 s - hold beacon straight ahead...\r\n";
  HAL_UART_Transmit(&huart1, (uint8_t *)arming, sizeof(arming) - 1, 100);

  int32_t calSum = 0;
  int calN = 0;
  for (uint32_t t = 0; t < ARM_DELAY_MS; t += UPDATE_DELAY)
  {
    Read_RSSI();
    if (leftStatus == HAL_OK && rightStatus == HAL_OK &&
        leftRSSI > RSSI_LOST && rightRSSI > RSSI_LOST)
    {
      calSum += leftRSSI - rightRSSI;
      calN++;
    }
    HAL_Delay(UPDATE_DELAY);
  }

  if (calN >= CAL_MIN_SAMPLES)
  {
    int bias = (int)((calSum >= 0 ? calSum + calN / 2 : calSum - calN / 2) / calN); // rounded mean
    rssiTrim = -bias;
    snprintf(uartBuffer, sizeof(uartBuffer), "Calibrated: bias %+d dB from %d samples -> trim %+d\r\n",
             bias, calN, rssiTrim);
  }
  else
  {
    snprintf(uartBuffer, sizeof(uartBuffer), "Calibration FAILED (%d samples) -> default trim %+d\r\n",
             calN, rssiTrim);
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)uartBuffer, (uint16_t)strlen(uartBuffer), 100);
#else
  snprintf(uartBuffer, sizeof(uartBuffer), "Motors arm in %d ms | trim %+d | keep robot STILL (gyro calibration)\r\n",
           ARM_DELAY_MS, rssiTrim);
  HAL_UART_Transmit(&huart1, (uint8_t *)uartBuffer, (uint16_t)strlen(uartBuffer), 100);

  Us_TimerInit();

  // Gyro: detect, then average its output while the robot is still -> bias (zero offset)
  gyroOk = Gyro_Init();
  float bsum = 0.0f; int bn = 0;
  for (uint32_t t = 0; t < ARM_DELAY_MS; t += 10) {
    float z;
    if (gyroOk && Gyro_ReadZ(&z)) { bsum += z; bn++; }
    HAL_Delay(10);
  }
  if (gyroOk && bn > 50) {
    gyroBias = bsum / bn;
    snprintf(uartBuffer, sizeof(uartBuffer), "Gyro OK at 0x%02X, bias %+d mdps (%d samples)\r\n",
             gyroAddr, (int)(gyroBias * 1000.0f), bn);   // nano printf has no %f
  } else {
    gyroOk = 0;
    snprintf(uartBuffer, sizeof(uartBuffer), "Gyro NOT found -> proportional steering without gyro\r\n");
  }
  HAL_UART_Transmit(&huart1, (uint8_t *)uartBuffer, (uint16_t)strlen(uartBuffer), 100);
#endif
  Steer_Reset();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Read_RSSI();
    leftRSSI  = (int8_t)Filter_Jump(&leftFilter,  leftRSSI,  &leftHeld);
    rightRSSI = (int8_t)Filter_Jump(&rightFilter, rightRSSI, &rightHeld);

    // Status LED (green LED2): solid = both ESP32s answered,
    // blinking = only one answered, off = neither answered
    if (leftStatus == HAL_OK && rightStatus == HAL_OK) {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_SET);
    } else if (leftStatus == HAL_OK || rightStatus == HAL_OK) {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    } else {
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
    }

    // ---- Gyro: current yaw rate ----
    gyroFresh = 0;
    if (gyroOk) {
      float z;
      if (Gyro_ReadZ(&z)) { yawRate = z - gyroBias; gyroFresh = 1; }
    }

    // ---- Ultrasonic: distance to whatever is ahead ----
    distCm = Us_Filtered(Us_MeasureCm());

    // ---- Steering ----
    int bothOk = (leftStatus == HAL_OK && rightStatus == HAL_OK);
    int linkOk = bothOk && leftRSSI > RSSI_LOST && rightRSSI > RSSI_LOST;  // -127 = no data
    int avg    = (leftRSSI + rightRSSI) / 2;
    int leftCmd = 0, rightCmd = 0, shownDiff = leftRSSI - rightRSSI + rssiTrim;
    const char *action = "STOP";

    if (!bothOk) {
      action = "STOP-I2C";                    // never drive on half the data
      Steer_Reset();
    } else {
      Steer_Step(linkOk, avg, &action, &leftCmd, &rightCmd, &shownDiff);
    }
    Motors_Drive(leftCmd, rightCmd);

    snprintf(uartBuffer, sizeof(uartBuffer),
             "Left: %d dBm [%s]%s | Right: %d dBm [%s]%s | diff %+d | %s L=%d%% R=%d%% | yaw %+d tgt %+d dps | dist %d cm\r\n",
             leftRSSI, leftStatus == HAL_OK ? "OK" : "ERROR", leftHeld ? " HOLD" : "",
             rightRSSI, rightStatus == HAL_OK ? "OK" : "ERROR", rightHeld ? " HOLD" : "",
             shownDiff, action, leftCmd, rightCmd, (int)yawRate, (int)targetRate, distCm);

    HAL_UART_Transmit(&huart1, (uint8_t *)uartBuffer,
                      (uint16_t)strlen(uartBuffer), 100);
    HAL_Delay(UPDATE_DELAY);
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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE|RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  HAL_RCCEx_EnableMSIPLLMode();
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB|RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCCLKSOURCE_PLLSAI1;
  PeriphClkInit.UsbClockSelection = RCC_USBCLKSOURCE_PLLSAI1;
  PeriphClkInit.PLLSAI1.PLLSAI1Source = RCC_PLLSOURCE_MSI;
  PeriphClkInit.PLLSAI1.PLLSAI1M = 1;
  PeriphClkInit.PLLSAI1.PLLSAI1N = 24;
  PeriphClkInit.PLLSAI1.PLLSAI1P = RCC_PLLP_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1Q = RCC_PLLQ_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1R = RCC_PLLR_DIV2;
  PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_48M2CLK|RCC_PLLSAI1_ADC1CLK;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief DFSDM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_DFSDM1_Init(void)
{

  /* USER CODE BEGIN DFSDM1_Init 0 */

  /* USER CODE END DFSDM1_Init 0 */

  /* USER CODE BEGIN DFSDM1_Init 1 */

  /* USER CODE END DFSDM1_Init 1 */
  hdfsdm1_channel2.Instance = DFSDM1_Channel2;
  hdfsdm1_channel2.Init.OutputClock.Activation = ENABLE;
  hdfsdm1_channel2.Init.OutputClock.Selection = DFSDM_CHANNEL_OUTPUT_CLOCK_SYSTEM;
  hdfsdm1_channel2.Init.OutputClock.Divider = 2;
  hdfsdm1_channel2.Init.Input.Multiplexer = DFSDM_CHANNEL_EXTERNAL_INPUTS;
  hdfsdm1_channel2.Init.Input.DataPacking = DFSDM_CHANNEL_STANDARD_MODE;
  hdfsdm1_channel2.Init.Input.Pins = DFSDM_CHANNEL_SAME_CHANNEL_PINS;
  hdfsdm1_channel2.Init.SerialInterface.Type = DFSDM_CHANNEL_SPI_RISING;
  hdfsdm1_channel2.Init.SerialInterface.SpiClock = DFSDM_CHANNEL_SPI_CLOCK_INTERNAL;
  hdfsdm1_channel2.Init.Awd.FilterOrder = DFSDM_CHANNEL_FASTSINC_ORDER;
  hdfsdm1_channel2.Init.Awd.Oversampling = 1;
  hdfsdm1_channel2.Init.Offset = 0;
  hdfsdm1_channel2.Init.RightBitShift = 0x00;
  if (HAL_DFSDM_ChannelInit(&hdfsdm1_channel2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DFSDM1_Init 2 */

  /* USER CODE END DFSDM1_Init 2 */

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
  hi2c1.Init.Timing = 0x30A175AB;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.Timing = 0x307075B1;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c2, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c2, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief OCTOSPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_OCTOSPI1_Init(void)
{

  /* USER CODE BEGIN OCTOSPI1_Init 0 */

  /* USER CODE END OCTOSPI1_Init 0 */

  OSPIM_CfgTypeDef OSPIM_Cfg_Struct = {0};

  /* USER CODE BEGIN OCTOSPI1_Init 1 */

  /* USER CODE END OCTOSPI1_Init 1 */
  /* OCTOSPI1 parameter configuration*/
  hospi1.Instance = OCTOSPI1;
  hospi1.Init.FifoThreshold = 1;
  hospi1.Init.DualQuad = HAL_OSPI_DUALQUAD_DISABLE;
  hospi1.Init.MemoryType = HAL_OSPI_MEMTYPE_MACRONIX;
  hospi1.Init.DeviceSize = 32;
  hospi1.Init.ChipSelectHighTime = 1;
  hospi1.Init.FreeRunningClock = HAL_OSPI_FREERUNCLK_DISABLE;
  hospi1.Init.ClockMode = HAL_OSPI_CLOCK_MODE_0;
  hospi1.Init.ClockPrescaler = 1;
  hospi1.Init.SampleShifting = HAL_OSPI_SAMPLE_SHIFTING_NONE;
  hospi1.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE;
  hospi1.Init.ChipSelectBoundary = 0;
  hospi1.Init.DelayBlockBypass = HAL_OSPI_DELAY_BLOCK_BYPASSED;
  if (HAL_OSPI_Init(&hospi1) != HAL_OK)
  {
    Error_Handler();
  }
  OSPIM_Cfg_Struct.ClkPort = 1;
  OSPIM_Cfg_Struct.NCSPort = 1;
  OSPIM_Cfg_Struct.IOLowPort = HAL_OSPIM_IOPORT_1_LOW;
  if (HAL_OSPIM_Config(&hospi1, &OSPIM_Cfg_Struct, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN OCTOSPI1_Init 2 */

  /* USER CODE END OCTOSPI1_Init 2 */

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
  hspi1.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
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
  hspi3.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  huart2.Init.HwFlowCtl = UART_HWCONTROL_RTS_CTS;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_USB_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 5999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, ST25DV04K_RF_DISABLE_Pin|ISM43362_RST_Pin|ISM43362_SPI3_CSN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ARD_D10_Pin|ARD_D4_Pin|ARD_D7_Pin|SPBTLE_RF_RST_Pin
                          |ARD_D9_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin|SPSGRF_915_SPI3_CSN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|PMOD_SPI2_SCK_Pin|STSAFE_A110_RESET_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : ST25DV04K_RF_DISABLE_Pin ISM43362_RST_Pin ISM43362_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ST25DV04K_RF_DISABLE_Pin|ISM43362_RST_Pin|ISM43362_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_OVRCR_EXTI3_Pin ST25DV04K_GPO_Pin SPSGRF_915_GPIO3_EXTI5_Pin SPBTLE_RF_IRQ_EXTI6_Pin
                           ISM43362_DRDY_EXTI1_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_OVRCR_EXTI3_Pin|ST25DV04K_GPO_Pin|SPSGRF_915_GPIO3_EXTI5_Pin|SPBTLE_RF_IRQ_EXTI6_Pin
                          |ISM43362_DRDY_EXTI1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : BUTTON_EXTI13_Pin VL53L0X_GPIO1_EXTI7_Pin LSM3MDL_DRDY_EXTI8_Pin */
  GPIO_InitStruct.Pin = BUTTON_EXTI13_Pin|VL53L0X_GPIO1_EXTI7_Pin|LSM3MDL_DRDY_EXTI8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D10_Pin ARD_D4_Pin ARD_D7_Pin SPBTLE_RF_RST_Pin
                           ARD_D9_Pin */
  GPIO_InitStruct.Pin = ARD_D10_Pin|ARD_D4_Pin|ARD_D7_Pin|SPBTLE_RF_RST_Pin
                          |ARD_D9_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ARD_D8_Pin ISM43362_BOOT0_Pin ISM43362_WAKEUP_Pin LED2_Pin
                           SPSGRF_915_SDN_Pin ARD_D5_Pin SPSGRF_915_SPI3_CSN_Pin */
  GPIO_InitStruct.Pin = ARD_D8_Pin|ISM43362_BOOT0_Pin|ISM43362_WAKEUP_Pin|LED2_Pin
                          |SPSGRF_915_SDN_Pin|ARD_D5_Pin|SPSGRF_915_SPI3_CSN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : LPS22HB_INT_DRDY_EXTI10_Pin LSM6DSL_INT1_EXTI11_Pin USB_OTG_FS_PWR_EN_Pin ARD_D2_Pin
                           HTS221_DRDY_EXTI15_Pin PMOD_IRQ_EXTI2_Pin */
  GPIO_InitStruct.Pin = LPS22HB_INT_DRDY_EXTI10_Pin|LSM6DSL_INT1_EXTI11_Pin|USB_OTG_FS_PWR_EN_Pin|ARD_D2_Pin
                          |HTS221_DRDY_EXTI15_Pin|PMOD_IRQ_EXTI2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : SPBTLE_RF_SPI3_CSN_Pin PMOD_RESET_Pin PMOD_SPI2_SCK_Pin STSAFE_A110_RESET_Pin */
  GPIO_InitStruct.Pin = SPBTLE_RF_SPI3_CSN_Pin|PMOD_RESET_Pin|PMOD_SPI2_SCK_Pin|STSAFE_A110_RESET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pins : VL53L0X_XSHUT_Pin LED3_WIFI__LED4_BLE_Pin */
  GPIO_InitStruct.Pin = VL53L0X_XSHUT_Pin|LED3_WIFI__LED4_BLE_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OTG_FS_VBUS_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_VBUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OTG_FS_VBUS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : USB_OTG_FS_ID_Pin USB_OTG_FS_DM_Pin USB_OTG_FS_DP_Pin */
  GPIO_InitStruct.Pin = USB_OTG_FS_ID_Pin|USB_OTG_FS_DM_Pin|USB_OTG_FS_DP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  Motors_EmergencyStop();   // TIM3 keeps generating PWM in hardware even if we hang here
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
