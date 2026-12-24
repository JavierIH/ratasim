// What is on each pin of the robot's STM32, for ratasim: change them to yours, and put this file beside your project's
// .ioc. The project does not include it. LEFT, RIGHT; its distance sensors: FL and FR look forward, SL and SR to the
// sides (../../config.py: IR_SENSORS). Pins: PA0 ... PH15; a timer's channel: pwm(TIM3, 1).
//
// Its motors: a PWM input, and one each way (TB6612, L298N); its STBY pin: standby(PIN).
//   Two PWM inputs (DRV8833): motor(LEFT, pwm(TIM1, 1), pwm(TIM1, 2));
//   PWM and direction, here low to go forward: motor_dir(LEFT, pwm(TIM1, 1), PB4, LOW);
motor(LEFT, pwm(TIM3, 1), PB4, PB5);
motor(RIGHT, pwm(TIM3, 2), PB6, PB7);
// Its encoders: the counts for a turn of its wheel, as the timer counts them (x4); less than 0: back going forward.
//   On two EXTI pins: encoder(LEFT, PA0, PA1, 1440);
//   Magnetic, with its magnet's turns for one of the wheel: as5047(LEFT, SPI1, CS_PIN, 1); ma730(...)
encoder(LEFT, TIM2, 1440);
encoder(RIGHT, TIM4, -1440);
// Its distance sensors: a Sharp GP2Y0A51 on ADC1_IN1; the others: sharp(FL, ADC1, 1, GP2Y0A41), GP2Y0A21.
//   An IR LED and a phototransistor: reflective(FL, ADC1, 1, LED_PIN, COUNTS_AT_100_MM);
//   Low when there is a wall nearer than MM: digital_ir(FL, PIN, MM);
sharp(FL, ADC1, 1);
sharp(SL, ADC1, 4);
sharp(SR, ADC1, 8);
sharp(FR, ADC1, 9);
// Its IMU, on I2C: mpu6050, mpu6500, icm42688, lsm6dso. On SPI, with its chip select's pin: mpu6500(SPI1, PA4);
//   mpu9250, icm20602, icm20689, icm42688, lsm6dsr, lsm6dso, lsm6dsl.
//   A gyro of volts: analog_gyro(ADC1, 5, VOLTS_STILL, MV_PER_DPS);
mpu6050(I2C1);
button(PC13);               // low when pressed; high: button(PC13, HIGH)
battery(ADC1, 10, 0.33);    // through a divider: the volts at its pin for each volt of the battery's
led(PA5);                   // on when low: led(PC13, LOW)
// Its fan: fan(pwm(TIM1, 1));  its SYSCLK in MHz, if its SystemClock_Config does not say it: clock(168);
