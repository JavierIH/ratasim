// What the HAL has that does nothing in the simulator, and its callbacks and Msp functions for a project that has none:
// 0 is HAL_OK. By their names alone, with no headers: their arguments change from a family to another.
#define NOTHING(name) __attribute__((weak)) int HAL_##name(void) { return 0; }
#define NONE(name) __attribute__((weak)) void HAL_##name(void) {}

__attribute__((weak)) void SystemInit(void) {}
__attribute__((weak)) void SystemCoreClockUpdate(void) {}       // kept up to date (cube.cpp)
NONE(MspInit) NONE(MspDeInit) NOTHING(DeInit)
NOTHING(RCCEx_PeriphCLKConfig) NOTHING(RCC_GetOscConfig) NOTHING(RCC_GetClockConfig) NOTHING(RCC_DeInit)
NOTHING(RCC_MCOConfig)
NOTHING(RCC_EnableCSS) NOTHING(PWREx_EnableOverDrive) NOTHING(PWREx_ControlVoltageScaling) NOTHING(PWREx_ConfigSupply)
NOTHING(PWREx_DisableUCPDDeadBattery) NOTHING(PWREx_EnableVddUSB) NOTHING(PWR_EnableBkUpAccess)
NONE(NVIC_SetPriorityGrouping) NONE(SYSTICK_CLKSourceConfig)
NONE(MPU_Disable) NONE(MPU_Enable) NONE(MPU_ConfigRegion)

NOTHING(GPIOEx_EnableUnlockPB) NOTHING(GPIO_LockPin)
__attribute__((weak)) void HAL_GPIO_EXTI_Callback(void) {}
NONE(GPIO_EXTI_Rising_Callback) NONE(GPIO_EXTI_Falling_Callback)

NOTHING(DMA_Init) NOTHING(DMA_DeInit) NOTHING(DMA_IRQHandler) NOTHING(DMA_Abort) NOTHING(DMA_Abort_IT)
NOTHING(DMAEx_ConfigMuxSync)

NONE(TIM_Base_MspInit) NONE(TIM_Base_MspDeInit) NONE(TIM_PWM_MspInit) NONE(TIM_PWM_MspDeInit) NONE(TIM_OC_MspInit)
NONE(TIM_Encoder_MspInit) NONE(TIM_Encoder_MspDeInit) NONE(TIM_OnePulse_MspInit) NONE(TIM_IC_MspInit)
NOTHING(TIM_Base_DeInit) NOTHING(TIM_PWM_DeInit) NOTHING(TIM_ConfigClockSource) NOTHING(TIM_SlaveConfigSynchro)
NOTHING(TIMEx_MasterConfigSynchronization) NOTHING(TIMEx_ConfigBreakDeadTime) NOTHING(TIMEx_ConfigBreakInput)
NOTHING(TIMEx_RemapConfig) NOTHING(TIM_GenerateEvent)
NONE(TIM_PeriodElapsedCallback) NONE(TIM_OC_DelayElapsedCallback) NONE(TIM_PWM_PulseFinishedCallback)
NONE(TIM_IC_CaptureCallback) NONE(TIM_TriggerCallback)

NONE(ADC_MspInit) NONE(ADC_MspDeInit) NOTHING(ADC_DeInit) NOTHING(ADCEx_Calibration_Start)
NOTHING(ADCEx_MultiModeConfigChannel)
NOTHING(ADC_AnalogWDGConfig) NOTHING(ADCEx_InjectedStop) NOTHING(ADCEx_InjectedStop_IT)
NONE(ADC_ConvCpltCallback) NONE(ADC_ConvHalfCpltCallback) NONE(ADC_ErrorCallback) NONE(ADC_LevelOutOfWindowCallback)
NONE(ADCEx_InjectedConvCpltCallback)

NONE(SPI_MspInit) NONE(SPI_MspDeInit) NOTHING(SPI_DeInit) NOTHING(SPI_Abort) NOTHING(SPI_DMAStop)
NOTHING(SPI_IRQHandler)
NONE(SPI_TxCpltCallback) NONE(SPI_RxCpltCallback) NONE(SPI_TxRxCpltCallback) NONE(SPI_ErrorCallback)

NONE(I2C_MspInit) NONE(I2C_MspDeInit) NOTHING(I2C_DeInit) NOTHING(I2CEx_ConfigAnalogFilter)
NOTHING(I2CEx_ConfigDigitalFilter)
NOTHING(I2C_EV_IRQHandler) NOTHING(I2C_ER_IRQHandler) NOTHING(I2C_GetError) NOTHING(I2CEx_EnableFastModePlus)
NONE(I2C_MemRxCpltCallback) NONE(I2C_MemTxCpltCallback) NONE(I2C_MasterRxCpltCallback) NONE(I2C_MasterTxCpltCallback)
NONE(I2C_ErrorCallback)
NOTHING(I2C_EnableListen_IT) NOTHING(I2C_Slave_Transmit) NOTHING(I2C_Slave_Receive)      // a slave with no master

NONE(UART_MspInit) NONE(UART_MspDeInit) NOTHING(UART_DeInit) NOTHING(UART_IRQHandler) NOTHING(UART_DMAStop)
NOTHING(UART_Abort)
NOTHING(UART_AbortReceive) NOTHING(UART_GetError) NOTHING(UARTEx_SetTxFifoThreshold) NOTHING(UARTEx_SetRxFifoThreshold)
NOTHING(UARTEx_DisableFifoMode)
NONE(UART_TxCpltCallback) NONE(UART_RxCpltCallback) NONE(UART_TxHalfCpltCallback) NONE(UART_RxHalfCpltCallback)
NONE(UART_ErrorCallback) NONE(UARTEx_RxEventCallback)

NOTHING(FLASH_Unlock) NOTHING(FLASH_Lock) NOTHING(FLASH_GetError) NOTHING(FLASH_OB_Unlock) NOTHING(FLASH_OB_Lock)
NOTHING(IWDG_Init) NOTHING(IWDG_Refresh) NOTHING(CRC_Init) NOTHING(DAC_Init) NOTHING(DAC_ConfigChannel)
NOTHING(DAC_Start)
NOTHING(DAC_SetValue) NOTHING(DAC_IRQHandler) NONE(DAC_MspInit) NONE(DAC_MspDeInit)
