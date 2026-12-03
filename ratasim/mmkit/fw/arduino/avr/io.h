// The ATmega32U4's registers that the PORTed firmware touches, simulated (mchip.cpp): each one an object whose reads
// and writes the chip sees (its ports, its timers 1 and 3, its ADC), so the firmware's register code (its stepper
// pulses' Timer1, its systick's Timer3, digitalwritefast.h's port writes) runs unchanged. UKMARSBOT's (an ATmega328P)
// with the 32U4's ports E and F, Timer1's compare B and its 16-bit registers, and Timer3.
#pragma once
#include <stdint.h>

enum SimReg {
  SIM_PORTB, SIM_PORTC, SIM_PORTD, SIM_PORTE, SIM_PORTF,
  SIM_PINB, SIM_PINC, SIM_PIND, SIM_PINE, SIM_PINF,
  SIM_DDRB, SIM_DDRC, SIM_DDRD, SIM_DDRE, SIM_DDRF,
  SIM_TCCR1A, SIM_TCCR1B, SIM_TIMSK1, SIM_TCCR3A, SIM_TCCR3B, SIM_TIMSK3,
  SIM_ADCSRA, SIM_ADCSRB, SIM_ADMUX, SIM_SREG, SIM_REGS
};
enum SimReg16 { SIM_TCNT1, SIM_OCR1A, SIM_OCR1B, SIM_TCNT3, SIM_OCR3A, SIM_REGS16 };
uint8_t sim_reg_read(int reg);
void sim_reg_write(int reg, uint8_t value);
uint16_t sim_reg16_read(int reg);
void sim_reg16_write(int reg, uint16_t value);
uint16_t sim_adc_read(void);

struct SimReg8 {
  int id;
  operator uint8_t() const { return sim_reg_read(id); }
  SimReg8 &operator=(unsigned long v) { sim_reg_write(id, (uint8_t)v); return *this; }
  SimReg8 &operator=(const SimReg8 &o) { sim_reg_write(id, (uint8_t)o); return *this; }
  SimReg8 &operator|=(unsigned long v) { sim_reg_write(id, (uint8_t)(sim_reg_read(id) | v)); return *this; }
  SimReg8 &operator&=(unsigned long v) { sim_reg_write(id, (uint8_t)(sim_reg_read(id) & v)); return *this; }
  SimReg8 &operator^=(unsigned long v) { sim_reg_write(id, (uint8_t)(sim_reg_read(id) ^ v)); return *this; }
};
struct SimWord {
  int id;
  operator uint16_t() const { return sim_reg16_read(id); }
  SimWord &operator=(unsigned long v) { sim_reg16_write(id, (uint16_t)v); return *this; }
  SimWord &operator+=(unsigned long v) { sim_reg16_write(id, (uint16_t)(sim_reg16_read(id) + v)); return *this; }
};
struct SimAdc16 {
  operator uint16_t() const { return sim_adc_read(); }
};
extern SimReg8 sim_regs[SIM_REGS];
extern SimWord sim_regs16[SIM_REGS16];
extern SimAdc16 sim_adc16;

#define PORTB sim_regs[SIM_PORTB]
#define PORTC sim_regs[SIM_PORTC]
#define PORTD sim_regs[SIM_PORTD]
#define PORTE sim_regs[SIM_PORTE]
#define PORTF sim_regs[SIM_PORTF]
#define PINB sim_regs[SIM_PINB]
#define PINC sim_regs[SIM_PINC]
#define PIND sim_regs[SIM_PIND]
#define PINE sim_regs[SIM_PINE]
#define PINF sim_regs[SIM_PINF]
#define DDRB sim_regs[SIM_DDRB]
#define DDRC sim_regs[SIM_DDRC]
#define DDRD sim_regs[SIM_DDRD]
#define DDRE sim_regs[SIM_DDRE]
#define DDRF sim_regs[SIM_DDRF]
#define TCCR1A sim_regs[SIM_TCCR1A]
#define TCCR1B sim_regs[SIM_TCCR1B]
#define TIMSK1 sim_regs[SIM_TIMSK1]
#define TCCR3A sim_regs[SIM_TCCR3A]
#define TCCR3B sim_regs[SIM_TCCR3B]
#define TIMSK3 sim_regs[SIM_TIMSK3]
#define TCNT1 sim_regs16[SIM_TCNT1]
#define OCR1A sim_regs16[SIM_OCR1A]
#define OCR1B sim_regs16[SIM_OCR1B]
#define TCNT3 sim_regs16[SIM_TCNT3]
#define OCR3A sim_regs16[SIM_OCR3A]
#define ADCSRA sim_regs[SIM_ADCSRA]
#define ADCSRB sim_regs[SIM_ADCSRB]
#define ADMUX sim_regs[SIM_ADMUX]
#define SREG sim_regs[SIM_SREG]
#define ADC sim_adc16
#define SP ((unsigned int)(uintptr_t)__builtin_frame_address(0))   // its stack pointer: the host's (getFreeRam's sum)

// bits (ATmega32U4 datasheet)
#define CS10 0
#define CS11 1
#define CS12 2
#define OCIE1A 1
#define OCIE1B 2
#define OCIE3A 1
#define ADPS0 0
#define ADPS1 1
#define ADPS2 2
#define ADIE 3
#define ADIF 4
#define ADATE 5
#define ADSC 6
#define ADEN 7
#define REFS0 6
#define REFS1 7
#define SREG_I 7
#define _BV(bit) (1 << (bit))
