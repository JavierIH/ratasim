// Ocelli's STM32F405RG as its firmware sees it: the HAL of KOGUMA's simulated STM32F4 (its types, registers and
// functions: ratasim/koguma/fw/include), and what Ocelli's files use besides (TIM1 and TIM5, SPI2 in 16-bit words,
// its ADC channels and clock sources). ochip.c gives the functions and the time.
#ifndef OSIM_STM32F4XX_HAL_H
#define OSIM_STM32F4XX_HAL_H

#include "koguma/fw/include/stm32f4xx_hal.h"     // from ratasim's package (the Makefile's -I$(RATASIM))

#define TIM1 (&ksim_tim[1])
#define SPI2 (&ksim_spi[2])
#define TIM5_IRQn ((IRQn_Type)50)

#define ADC_CHANNEL_8 8U
#define ADC_CHANNEL_14 14U
#define ADC_CHANNEL_15 15U
#ifndef SPI_DATASIZE_16BIT
#define SPI_DATASIZE_16BIT 0x800U
#endif

#define __HAL_RCC_GPIOD_CLK_ENABLE() __KSIM_CLK(0)
#define __HAL_RCC_SPI2_CLK_ENABLE() __KSIM_CLK(0)
#define __HAL_RCC_SPI2_CLK_DISABLE() __KSIM_CLK(0)
#define __HAL_RCC_TIM1_CLK_ENABLE() __KSIM_CLK(0)
#define __HAL_RCC_TIM1_CLK_DISABLE() __KSIM_CLK(0)
#define __HAL_RCC_TIM5_CLK_ENABLE() __KSIM_CLK(0)
#define __HAL_RCC_TIM5_CLK_DISABLE() __KSIM_CLK(0)

HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *htim);

// its clocks from the HSI, its ADC, SPI2, its timers' clock sources, TIM1's break and dead time, its UART
#define RCC_OSCILLATORTYPE_HSI 0x2U
#define RCC_HSI_ON 0x1U
#define RCC_HSICALIBRATION_DEFAULT 0x10U
#define RCC_PLLSOURCE_HSI 0x0U
#define ADC_CLOCK_SYNC_PCLK_DIV4 0x10000U
#define ADC_EOC_SEQ_CONV 0x0U
#define DMA_CIRCULAR 0x100U
#define SPI_POLARITY_LOW 0x0U
#define GPIO_AF1_TIM1 0x1U
#define GPIO_AF5_SPI2 0x5U
#define UART_MODE_TX_RX 0xCU
typedef struct { uint32_t ClockSource, ClockPolarity, ClockPrescaler, ClockFilter; } TIM_ClockConfigTypeDef;
#define TIM_CLOCKSOURCE_INTERNAL 0x1000U
HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *htim, TIM_ClockConfigTypeDef *config);
typedef struct {
  uint32_t OffStateRunMode, OffStateIDLEMode, LockLevel, DeadTime, BreakState, BreakPolarity, BreakFilter,
      AutomaticOutput;
} TIM_BreakDeadTimeConfigTypeDef;
#define TIM_OSSR_DISABLE 0x0U
#define TIM_OSSI_DISABLE 0x0U
#define TIM_LOCKLEVEL_OFF 0x0U
#define TIM_BREAK_DISABLE 0x0U
#define TIM_BREAKPOLARITY_HIGH 0x2000U
#define TIM_AUTOMATICOUTPUT_DISABLE 0x0U
#define TIM_OCNPOLARITY_HIGH 0x0U
#define TIM_OCIDLESTATE_RESET 0x0U
#define TIM_OCNIDLESTATE_RESET 0x0U
HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *htim, TIM_BreakDeadTimeConfigTypeDef *config);

#endif
