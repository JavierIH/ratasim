// The ATmega328P's registers that sketches touch (wired.cpp): its ports, its timers, its external and pin change
// interrupts, its ADC. Each one an object whose reads and writes the chip sees.
#pragma once
#include <stdint.h>

enum SimReg {
  SIM_PORTB, SIM_PORTC, SIM_PORTD, SIM_PINB, SIM_PINC, SIM_PIND, SIM_DDRB, SIM_DDRC, SIM_DDRD,
  SIM_TCCR0A, SIM_TCCR0B, SIM_TCNT0, SIM_OCR0A, SIM_OCR0B, SIM_TIMSK0, SIM_TIFR0,
  SIM_TCCR1A, SIM_TCCR1B, SIM_TCCR1C, SIM_TCNT1, SIM_OCR1A, SIM_OCR1B, SIM_ICR1, SIM_TIMSK1, SIM_TIFR1,
  SIM_TCCR2A, SIM_TCCR2B, SIM_TCNT2, SIM_OCR2A, SIM_OCR2B, SIM_TIMSK2, SIM_TIFR2,
  SIM_EICRA, SIM_EIMSK, SIM_EIFR, SIM_PCICR, SIM_PCMSK0, SIM_PCMSK1, SIM_PCMSK2, SIM_PCIFR,
  SIM_ADCSRA, SIM_ADCSRB, SIM_ADMUX, SIM_ADC, SIM_ADCL, SIM_ADCH, SIM_SREG, SIM_REGS
};
uint16_t sim_reg_read(int reg);
void sim_reg_write(int reg, uint16_t value);

template <typename T, int ID>
struct SimRegister {
  operator T() const { return (T)sim_reg_read(ID); }
  T operator=(unsigned long v) { return sim_reg_write(ID, (T)v), (T)v; }
  T operator=(const SimRegister &o) { return *this = (unsigned long)(T)o; }
  T operator|=(unsigned long v) { return *this = sim_reg_read(ID) | v; }
  T operator&=(unsigned long v) { return *this = sim_reg_read(ID) & v; }
  T operator^=(unsigned long v) { return *this = sim_reg_read(ID) ^ v; }
  T operator+=(unsigned long v) { return *this = sim_reg_read(ID) + v; }
  T operator-=(unsigned long v) { return *this = sim_reg_read(ID) - v; }
};
#define SIM_R8(name) inline SimRegister<uint8_t, SIM_##name> name
#define SIM_R16(name) inline SimRegister<uint16_t, SIM_##name> name
SIM_R8(PORTB); SIM_R8(PORTC); SIM_R8(PORTD); SIM_R8(PINB); SIM_R8(PINC); SIM_R8(PIND); SIM_R8(DDRB); SIM_R8(DDRC);
SIM_R8(TCCR0A); SIM_R8(TCCR0B); SIM_R8(TCNT0); SIM_R8(OCR0A); SIM_R8(OCR0B); SIM_R8(TIMSK0); SIM_R8(TIFR0);
SIM_R8(DDRD); SIM_R8(TCCR1A); SIM_R8(TCCR1B); SIM_R8(TCCR1C); SIM_R16(TCNT1); SIM_R16(OCR1A); SIM_R16(OCR1B);
SIM_R16(ICR1); SIM_R8(TIMSK1); SIM_R8(TIFR1); SIM_R8(TCCR2A); SIM_R8(TCCR2B); SIM_R8(TCNT2); SIM_R8(OCR2A);
SIM_R8(OCR2B); SIM_R8(TIMSK2); SIM_R8(TIFR2); SIM_R8(EICRA); SIM_R8(EIMSK); SIM_R8(EIFR); SIM_R8(PCICR);
SIM_R8(PCMSK0); SIM_R8(PCMSK1); SIM_R8(PCMSK2); SIM_R8(PCIFR); SIM_R8(ADCSRA); SIM_R8(ADCSRB); SIM_R8(ADMUX);
SIM_R16(ADC); SIM_R8(ADCL); SIM_R8(ADCH); SIM_R8(SREG);

// bits (ATmega328P datasheet)
#define SIM_BIT(name, n) enum { name = n }
SIM_BIT(CS00, 0); SIM_BIT(CS01, 1); SIM_BIT(CS02, 2); SIM_BIT(WGM00, 0); SIM_BIT(WGM01, 1); SIM_BIT(WGM02, 3);
SIM_BIT(COM0A0, 6); SIM_BIT(COM0A1, 7); SIM_BIT(COM0B0, 4); SIM_BIT(COM0B1, 5); SIM_BIT(TOIE0, 0); SIM_BIT(OCIE0A, 1);
SIM_BIT(OCIE0B, 2); SIM_BIT(OCF0A, 1); SIM_BIT(TOV0, 0);
SIM_BIT(CS10, 0); SIM_BIT(CS11, 1); SIM_BIT(CS12, 2); SIM_BIT(WGM10, 0); SIM_BIT(WGM11, 1); SIM_BIT(WGM12, 3);
SIM_BIT(WGM13, 4); SIM_BIT(COM1A0, 6); SIM_BIT(COM1A1, 7); SIM_BIT(COM1B0, 4); SIM_BIT(COM1B1, 5); SIM_BIT(TOIE1, 0);
SIM_BIT(OCIE1A, 1); SIM_BIT(OCIE1B, 2); SIM_BIT(OCF1A, 1); SIM_BIT(TOV1, 0);
SIM_BIT(CS20, 0); SIM_BIT(CS21, 1); SIM_BIT(CS22, 2); SIM_BIT(WGM20, 0); SIM_BIT(WGM21, 1); SIM_BIT(WGM22, 3);
SIM_BIT(COM2A0, 6); SIM_BIT(COM2A1, 7); SIM_BIT(COM2B0, 4); SIM_BIT(COM2B1, 5); SIM_BIT(TOIE2, 0); SIM_BIT(OCIE2A, 1);
SIM_BIT(OCIE2B, 2); SIM_BIT(OCF2A, 1); SIM_BIT(TOV2, 0);
SIM_BIT(ISC00, 0); SIM_BIT(ISC01, 1); SIM_BIT(ISC10, 2); SIM_BIT(ISC11, 3); SIM_BIT(INT0, 0); SIM_BIT(INT1, 1);
SIM_BIT(PCIE0, 0); SIM_BIT(PCIE1, 1); SIM_BIT(PCIE2, 2);
SIM_BIT(ADPS0, 0); SIM_BIT(ADPS1, 1); SIM_BIT(ADPS2, 2); SIM_BIT(ADIE, 3); SIM_BIT(ADIF, 4); SIM_BIT(ADATE, 5);
SIM_BIT(ADSC, 6); SIM_BIT(ADEN, 7); SIM_BIT(ADLAR, 5); SIM_BIT(REFS0, 6); SIM_BIT(REFS1, 7); SIM_BIT(SREG_I, 7);
enum { PB0, PB1, PB2, PB3, PB4, PB5, PB6, PB7 };
enum { PC0, PC1, PC2, PC3, PC4, PC5, PC6 };
enum { PD0, PD1, PD2, PD3, PD4, PD5, PD6, PD7 };
enum { PCINT0, PCINT1, PCINT2, PCINT3, PCINT4, PCINT5 };
enum { PCINT8, PCINT9, PCINT10, PCINT11, PCINT12, PCINT13 };
enum { PCINT16, PCINT17, PCINT18, PCINT19, PCINT20, PCINT21, PCINT22, PCINT23 };
#define _BV(bit) (1 << (bit))
#define bit_is_set(reg, b) ((reg) & _BV(b))
#define bit_is_clear(reg, b) (!((reg) & _BV(b)))
