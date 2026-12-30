// Calibration helper: with the programmer attached, stores what the ADC sees of
// the 1.1 V reference. VREF_MV = VCC_mV (multimeter, pins 1 and 14) * sum / 65536.
// EEPROM: 0..1 = sum of 64 readings (little endian), 2 = 0xA5 when done.
#include <avr/io.h>
#include <avr/eeprom.h>
#include <util/delay.h>

int main() {
  PORTA = 0;
  DDRA = _BV(PA7) | _BV(PA5);                        // white and red light off
  _delay_ms(500);
  ADMUX = 0x21;                                      // ref = VCC, input = 1.1 V bandgap
  ADCSRA = _BV(ADEN) | _BV(ADPS1) | _BV(ADPS0);
  _delay_ms(10);
  uint16_t sum = 0;
  for (uint8_t i = 0; i < 72; i++) {
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {}
    if (i >= 8) sum += ADC;
  }
  eeprom_update_word((uint16_t *)0, sum);
  eeprom_update_byte((uint8_t *)2, 0xA5);
  for (;;) {}
}
