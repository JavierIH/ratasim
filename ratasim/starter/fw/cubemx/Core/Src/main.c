// An STM32CubeMX project on the starter robot: a left wall follower, cell by cell, as ../example is, on an STM32F405:
// a DRV8833 on TIM1, encoders on TIM2 and TIM4, four phototransistors scanned by the ADC's DMA, their emitters lit by
// turns, an MPU-6500 on SPI1, and its control in TIM6's 1 kHz interrupt. ../../wiring.h tells the simulator what is on
// each pin; the rest is as on the robot (its Drivers/, which CubeMX adds, is not here: ../../../cube/cube.py says where
// it looks).
//
//   ratasim starter --fw cubemx --maze stairs
#include "main.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define CELL_MM 180.0f
#define MM_PER_COUNT 0.06545f           // 2 pi 15 mm / 1440
#define SIDE_MM 71.0f                   // the walls' readings in the middle of a cell
#define FRONT_MM 55.0f
#define WALL_SIDE_MM 110.0f             // nearer: a wall
#define WALL_FRONT_MM 140.0f
#define CRUISE 420                      // of TIM1's 1000

ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim1, htim2, htim4, htim6;
UART_HandleTypeDef huart2;

enum { FL, SL, SR, FR };
static uint16_t adc[4];                 // its DMA's
static volatile float mm[4];            // each sensor's distance
static volatile int32_t count_l, count_r;
static volatile float heading, rate;    // deg, deg/s, positive to the left
static volatile uint32_t scans;
static float rate_zero, target;

// ---- 1 kHz: its encoders, its gyro, its sensors ----
static uint8_t imu(uint8_t reg, uint8_t value) {
  uint8_t tx[2] = {reg, value}, rx[2];
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
  HAL_SPI_TransmitReceive(&hspi1, tx, rx, 2, 10);
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  return rx[1];
}

static float distance(uint16_t counts) {        // reflected light: as the distance squared, 800 counts at 100 mm
  return counts < 60 + 41 ? 300.0f : 100.0f * sqrtf(800.0f / (float)(counts - 41));
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
  if (htim->Instance != TIM6) return;
  count_l += (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
  count_r -= (int16_t)__HAL_TIM_GET_COUNTER(&htim4);    // mounted the other way round
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim4, 0);
  const int16_t z = (int16_t)(imu(0x47 | 0x80, 0) << 8 | imu(0x48 | 0x80, 0));
  rate = (float)z / 16.4f - rate_zero;
  heading += rate * 0.001f;
  HAL_GPIO_WritePin(EMITTERS_GPIO_Port, EMITTERS_FRONT_Pin | EMITTERS_SIDE_Pin, GPIO_PIN_SET);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc, 4);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
  (void)hadc;
  EMITTERS_GPIO_Port->BSRR = (uint32_t)(EMITTERS_FRONT_Pin | EMITTERS_SIDE_Pin) << 16;
  for (int i = 0; i < 4; i++) mm[i] = distance(adc[i]);
  scans++;
}

// ---- Its moves ----
static void print(const char *text) { HAL_UART_Transmit(&huart2, (const uint8_t *)text, (uint16_t)strlen(text), 100); }

static void wheel(uint32_t forward, uint32_t backward, float duty) {
  const int32_t u = (int32_t)fminf(fabsf(duty), 1000.0f);
  __HAL_TIM_SET_COMPARE(&htim1, forward, duty > 0 ? u : 0);
  __HAL_TIM_SET_COMPARE(&htim1, backward, duty < 0 ? u : 0);
}
static void motors(float left, float right) {
  wheel(TIM_CHANNEL_1, TIM_CHANNEL_2, left);
  wheel(TIM_CHANNEL_3, TIM_CHANNEL_4, right);
}
static float travelled(void) { return 0.5f * (float)(count_l + count_r) * MM_PER_COUNT; }
static float front(void) { return 0.5f * (mm[FL] + mm[FR]); }
static void next_scan(void) {           // it waits for its interrupts
  const uint32_t last = scans;
  while (scans == last) {
  }
}

static void forward(float length) {
  const float from = travelled();
  float d;
  while ((d = travelled() - from) < length && front() > FRONT_MM) {
    float speed = CRUISE;
    if (d < 40.0f) speed = 150.0f + (CRUISE - 150.0f) * d / 40.0f;
    if (length - d < 50.0f) speed = 120.0f + (CRUISE - 120.0f) * (length - d) / 50.0f;
    float steer = 12.0f * (target - heading);
    if (mm[SL] < WALL_SIDE_MM && mm[SR] < WALL_SIDE_MM) steer += 2.0f * (mm[SL] - mm[SR]);
    else if (mm[SL] < WALL_SIDE_MM) steer += 4.0f * (mm[SL] - SIDE_MM);
    else if (mm[SR] < WALL_SIDE_MM) steer -= 4.0f * (mm[SR] - SIDE_MM);
    motors(speed - steer, speed + steer);
    next_scan();
  }
  motors(0, 0);
  HAL_Delay(150);
}

static void align_front(void) {
  for (int t = 0, still = 0; t < 600 && still < 40; t++) {
    const float error = front() - FRONT_MM, duty = fmaxf(-200.0f, fminf(200.0f, 8.0f * error));
    const float steer = 12.0f * (target - heading);
    still = fabsf(error) <= 1.0f ? still + 1 : 0;
    motors(duty - steer, duty + steer);
    next_scan();
  }
  motors(0, 0);
}

static void turn(float deg) {
  target += deg;
  for (int still = 0; still < 60;) {
    const float error = target - heading;
    float duty = fmaxf(-350.0f, fminf(350.0f, 18.0f * error));
    if (fabsf(duty) < 90.0f && fabsf(error) > 0.5f) duty = duty < 0 ? -90.0f : 90.0f;
    still = fabsf(error) < 1.0f && fabsf(rate) < 20.0f ? still + 1 : 0;
    motors(-duty, duty);
    next_scan();
  }
  motors(0, 0);
  HAL_Delay(100);
}

// ---- What CubeMX writes ----
static void SystemClock_Config(void) {          // 168 MHz of an 8 MHz crystal
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clk = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON;
  osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 4;
  osc.PLL.PLLN = 168;
  osc.PLL.PLLP = RCC_PLLP_DIV2;
  osc.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clk.APB1CLKDivider = RCC_HCLK_DIV4;
  clk.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef init = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);
  init.Mode = GPIO_MODE_OUTPUT_PP;
  init.Speed = GPIO_SPEED_FREQ_HIGH;
  init.Pin = IMU_CS_Pin;
  HAL_GPIO_Init(IMU_CS_GPIO_Port, &init);
  init.Pin = LED_Pin;
  HAL_GPIO_Init(LED_GPIO_Port, &init);
  init.Pin = EMITTERS_FRONT_Pin | EMITTERS_SIDE_Pin;
  HAL_GPIO_Init(EMITTERS_GPIO_Port, &init);
  init.Pin = BUTTON_Pin;
  init.Mode = GPIO_MODE_INPUT;
  init.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(BUTTON_GPIO_Port, &init);
}

static void MX_ADC1_Init(void) {
  static const uint32_t channels[4] = {ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13};
  __HAL_RCC_ADC1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  hdma_adc1.Instance = DMA2_Stream0;
  hdma_adc1.Init.Channel = DMA_CHANNEL_0;
  hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
  hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
  hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
  hdma_adc1.Init.Mode = DMA_NORMAL;
  if (HAL_DMA_Init(&hdma_adc1) != HAL_OK) Error_Handler();
  __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.NbrOfConversion = 4;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();
  for (int i = 0; i < 4; i++) {
    ADC_ChannelConfTypeDef channel = {0};
    channel.Channel = channels[i];
    channel.Rank = i + 1;
    channel.SamplingTime = ADC_SAMPLETIME_28CYCLES;
    if (HAL_ADC_ConfigChannel(&hadc1, &channel) != HAL_OK) Error_Handler();
  }
}

static void MX_SPI1_Init(void) {
  __HAL_RCC_SPI1_CLK_ENABLE();
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) Error_Handler();
}

static void encoder_init(TIM_HandleTypeDef *htim, TIM_TypeDef *tim, uint32_t period) {
  TIM_Encoder_InitTypeDef config = {0};
  htim->Instance = tim;
  htim->Init.Period = period;
  config.EncoderMode = TIM_ENCODERMODE_TI12;
  config.IC1Polarity = config.IC2Polarity = TIM_ICPOLARITY_RISING;
  config.IC1Selection = config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  if (HAL_TIM_Encoder_Init(htim, &config) != HAL_OK) Error_Handler();
}
static void MX_TIM_Init(void) {
  TIM_OC_InitTypeDef pwm = {0};
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM6_CLK_ENABLE();
  htim1.Instance = TIM1;                // 168 kHz
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000 - 1;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Error_Handler();
  pwm.OCMode = TIM_OCMODE_PWM1;
  pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
  for (uint32_t channel = TIM_CHANNEL_1; channel <= TIM_CHANNEL_4; channel += 4)
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &pwm, channel) != HAL_OK) Error_Handler();
  encoder_init(&htim2, TIM2, 0xFFFFFFFF);
  encoder_init(&htim4, TIM4, 0xFFFF);
  htim6.Instance = TIM6;                // 84 MHz / 84 / 1000
  htim6.Init.Prescaler = 84 - 1;
  htim6.Init.Period = 1000 - 1;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK) Error_Handler();
  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

static void MX_USART2_UART_Init(void) {
  __HAL_RCC_USART2_CLK_ENABLE();
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  if (HAL_UART_Init(&huart2) != HAL_OK) Error_Handler();
}

void Error_Handler(void) {
  __disable_irq();
  while (1) {
  }
}

int main(void) {
  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_SPI1_Init();
  MX_TIM_Init();
  MX_USART2_UART_Init();
  imu(0x6B, 0);                         // awake
  imu(0x1B, 0x18);                      // +-2000 deg/s
  char line[80];
  snprintf(line, sizeof line, "wall follower at %lu MHz, IMU 0x%02X: press its button\r\n",
           (unsigned long)(HAL_RCC_GetHCLKFreq() / 1000000), imu(0x75 | 0x80, 0));
  print(line);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  for (uint32_t channel = TIM_CHANNEL_1; channel <= TIM_CHANNEL_4; channel += 4) HAL_TIM_PWM_Start(&htim1, channel);
  HAL_TIM_Base_Start_IT(&htim6);
  while (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_SET) HAL_Delay(10);
  while (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_RESET) HAL_Delay(10);
  HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
  HAL_Delay(800);
  float sum = 0;
  for (int i = 0; i < 200; i++) next_scan(), sum += rate;
  rate_zero = sum / 200, heading = 0;
  print("go\r\n");
  for (int cells = 1;; cells++) {
    const int left = mm[SL] < WALL_SIDE_MM, right = mm[SR] < WALL_SIDE_MM, ahead = front() < WALL_FRONT_MM;
    snprintf(line, sizeof line, "%lu ms cell %d: %s\r\n", (unsigned long)HAL_GetTick(), cells,
             !left ? "left" : !ahead ? "ahead" : !right ? "right" : "back");
    print(line);
    if (ahead) align_front();
    if (!left) turn(90);
    else if (ahead && !right) turn(-90);
    else if (ahead) turn(180);
    forward(CELL_MM);
  }
}
