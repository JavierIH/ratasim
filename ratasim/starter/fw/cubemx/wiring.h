// What is on each pin of this project's STM32F405, for ratasim (../cube/wiring.h has every device there is).
motor(LEFT, pwm(TIM1, 1), pwm(TIM1, 2));        // a DRV8833: two PWM inputs a motor
motor(RIGHT, pwm(TIM1, 3), pwm(TIM1, 4));
encoder(LEFT, TIM2, 1440);                      // counts for a turn of its wheel
encoder(RIGHT, TIM4, -1440);                    // mounted the other way round: it counts back
reflective(FL, ADC1, 10, PC4);                  // a phototransistor, its emitter's pin
reflective(SL, ADC1, 11, PC5);
reflective(SR, ADC1, 12, PC5);
reflective(FR, ADC1, 13, PC4);
mpu6500(SPI1, PA4);
button(PC13);
led(PB12);
