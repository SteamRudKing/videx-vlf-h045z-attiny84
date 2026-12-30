// Records the bursts of ANOTHER flashlight's hand-wave emitter through our own
// receiver. Our emitter stays off. Left button starts; D14 lit = listening,
// D14 + D13 lit = saved. Stops after 200 edges or about 10 s.
// EEPROM: 0 = 0xA5 when done, 1 = number of intervals, 2.. = uint16 little endian,
// units of 8 us, alternating "burst seen", "silence"; 0xFFFF = longer than 0.5 s.
#include <avr/io.h>
#include <avr/eeprom.h>
#include <util/delay.h>

static uint16_t iv[200];

int main() {
  PORTA = 0;
  DDRA = _BV(PA7) | _BV(PA5);                        // white and red light off
  PORTA |= _BV(PA4) | _BV(PA6);                      // emitter off, D13 off
  DDRA |= _BV(PA4) | _BV(PA2);                       // PA2 low = receiver on
  PORTB = _BV(PB0) | _BV(PB1) | _BV(PB2);
  TCCR1B = _BV(CS11);                                // 8 us per count at 1 MHz
  for (;;) {
    while (PINB & _BV(PB0)) {}
    DDRA &= ~_BV(PA6); PORTA |= _BV(PA6);            // D13 off
    PORTB &= ~_BV(PB2); DDRB |= _BV(PB2);            // D14 on
    eeprom_update_byte((uint8_t *)0, 0);
    _delay_ms(300);

    uint8_t n = 0, over = 0;
    bool seen = false, sat = false, started = false;
    TCNT1 = 0; TIFR1 = _BV(TOV1);
    while (n < 200 && over < 20) {                   // one overflow = 0.52 s
      bool s = !(PINA & _BV(PA3));
      if (TIFR1 & _BV(TOV1)) { TIFR1 = _BV(TOV1); over++; sat = true; }
      if (s == seen) continue;
      uint16_t t = TCNT1;
      TCNT1 = 0;
      seen = s;
      if (started) iv[n++] = sat ? 0xFFFF : t;
      started = true;
      sat = false;
    }
    for (uint8_t i = 0; i < n; i++) eeprom_update_word((uint16_t *)(2 + 2 * (uint16_t)i), iv[i]);
    eeprom_update_byte((uint8_t *)1, n);
    eeprom_update_byte((uint8_t *)0, 0xA5);
    PORTA &= ~_BV(PA6); DDRA |= _BV(PA6);            // D13 on: saved
    while (!(PINB & _BV(PB0))) {}
    _delay_ms(50);
  }
}
