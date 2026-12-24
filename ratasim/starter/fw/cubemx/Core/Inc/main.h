#ifndef MAIN_H
#define MAIN_H
#include "stm32f4xx_hal.h"

#define EMITTERS_FRONT_Pin GPIO_PIN_4
#define EMITTERS_SIDE_Pin GPIO_PIN_5
#define EMITTERS_GPIO_Port GPIOC
#define IMU_CS_Pin GPIO_PIN_4
#define IMU_CS_GPIO_Port GPIOA
#define BUTTON_Pin GPIO_PIN_13
#define BUTTON_GPIO_Port GPIOC
#define LED_Pin GPIO_PIN_12
#define LED_GPIO_Port GPIOB

extern ADC_HandleTypeDef hadc1;
extern DMA_HandleTypeDef hdma_adc1;
extern TIM_HandleTypeDef htim6;
void Error_Handler(void);
#endif
