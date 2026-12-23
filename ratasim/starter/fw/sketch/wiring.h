// What is on each pin of the robot's board, for ratasim: change them to yours. The sketch does not include this file.
// LEFT, RIGHT; its distance sensors: FL and FR look forward, SL and SR to the sides (../../config.py: IR_SENSORS).
motor(LEFT, 5, 7, 8);           // PWM, forward, backward (TB6612, L298N); its STBY pin: standby(PIN)
motor(RIGHT, 6, 9, 10);         //   two PWM inputs (DRV8833): motor(LEFT, IN1, IN2); PWM and direction: motor_dir(LEFT, PWM, DIR)
encoder(LEFT, 2, 4);            // its channels: A leads B going forward (it runs away: one counts back, swap its pins)
encoder(RIGHT, 3, 11);
sharp(FL, A0);                  // a Sharp GP2Y0A51 (2-15 cm); the others: sharp(FL, A0, GP2Y0A41), GP2Y0A21
sharp(SL, A1);                  //   an IR LED and a phototransistor: reflective(FL, A0, LED_PIN, COUNTS_AT_100_MM)
sharp(SR, A2);                  //   LOW when a wall is near: digital_ir(FL, PIN, MM)
sharp(FR, A3);                  //   an HC-SR04, by pulseIn: ultrasonic(FL, TRIG, ECHO)
mpu6050();                      // on the I2C pins
button(12);                     // to ground; HIGH when pressed: button(12, HIGH)
battery(A6, 0.33);              // through a divider: its volts at the pin for each volt of the battery's
// led(PIN) if it is not LED_BUILTIN; fan(PIN)
// board(3.3, 12): a 32-bit board, its volts and its analogRead's bits (without it: an Uno or a Nano, 5 V, 10 bits and
//   an int of 16)
