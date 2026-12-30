// VIDEX VLF-H045Z, replacement firmware for ATtiny84 (internal clock, 4 MHz).
// Version 4: continuous-carrier wave sensor, like the factory one. Light modes, charge indicator, charging display, hand-wave sensor.
// Right button: hold = show the charge, short press = sensor:
//   personal: switches only the sensor, the light stays as it is;
//   factory (as observed on an original): switches the sensor on, and the light too if
//   it was off; pressed again, switches both off. The left button leaves the sensor
//   mode: sensor off, light on in its current mode.
// Two builds: PERSONAL 1 = fast strobe, no red flash; PERSONAL 0 = like the factory
// firmware (blink rate matched side by side with an original).
//
// Chip pin -> port -> board
//  2 PB0  D11 (100%) cathode + left (power) button to ground
//  3 PB1  D12 (80%)  cathode + right (sensor) button to ground
//  5 PB2  D14 (40%)  cathode
//  6 PA7  Q1, main white LED, PWM on OC0B           (active high)
//  7 PA6  D13 (60%)  cathode
//  8 PA5  red LED transistor through 1k             (active high)
//  9 PA4  D16 (sensor emitter) cathode, anode to BAT+ through 200R  (low = lit)
// 10 PA3  IR receiver output                        (low = 38 kHz light seen)
// 11 PA2  IR receiver ground                        (low = receiver on)
// 12 PA1  USB present, through a 57k/100k divider
// 13 PA0  TC4056A CHRG, pin 7 (open drain, low = charging) + D15 (20%), active low
//
// Rule: PB2, PA6 and PA0 are only ever "output low" or "input with pull-up"; output high
// on PA0 would be shorted by the charger chip. PB0 and PB1 also go high while their button
// is held, see the main loop.

#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>
#include <avr/eeprom.h>
#include <util/atomic.h>

// ---- Settings ----
#ifndef PERSONAL
#define PERSONAL       1
#endif
#ifndef VREF_MV
#define VREF_MV        1030   // measured with videx_calib; differs per chip: my two chips gave 1030 and 1069
#endif
#define PWM_LOW        40     // brightness of Low, 0..255
#if PERSONAL
#define STROBE_HALF_MS 50     // 10 Hz
#else
#ifndef STROBE_HALF_MS
#define STROBE_HALF_MS 170    // original: 3.07 Hz (video). This chip runs 4 % fast, so 170 here = 163 ms real
#endif
#endif
#if PERSONAL
#define FLASH_HALF_MS  200    // not used: no red flash in this build
#else
#define FLASH_HALF_MS  170    // red flash: same rate as the strobe on the original
#endif
// Switch off below these for CUTOFF_MS. Measured on an original in each mode, battery
// voltage with the light off; our light is blanked while measuring, so they compare.
#define CUTOFF_HIGH_MV   2950
#define CUTOFF_LOW_MV    2750
#define CUTOFF_STROBE_MV 2820
#define CUTOFF_RED_MV    3030
#define CUTOFF_FLASH_MV  2890   // red flash: chosen, not measured
#define CUTOFF_MS      3000
#define RESTART_ABOVE  100    // refuse to switch on below the switch-off voltage + this
#define MODE_WINDOW_MS 5000   // presses within this time change mode, later ones switch off
#define SHOW_MS        2000   // how long the charge is shown
#define SHOW_WHILE_ON  1      // 1 = the charge stays visible while the light is on
#define LEVEL_HYST_MV  40     // keeps the top segment from flickering between two levels
#if PERSONAL
#define BOOT_SHOW_MS   SHOW_MS
#else
#define BOOT_SHOW_MS   0
// Left button in the sensor mode, timed on a 30 fps video of an original. The sensor goes
// off at once. Short press: the light blinks off for a moment, the charge LEDs return a
// bit later. Longer hold: on release the charge LEDs go off, and the light follows
// LEAVE_OFF_MS after the PRESS (at once if the button was held longer than that).
#define MODE_BLANK_MS  80      // the light goes dark this long between two modes (video)
#define HOLD_TAIL_MS   500     // right button held: the charge goes off this long after release (video)
#define LEAVE_BLINK_AT_MS 130  // blink: not sooner than this after the press
#define LEAVE_BLINK_MS    130
#define LEAVE_BAR_MS      450
#define LEAVE_LONG_MS     500  // assumed; the video only shows it is between 130 and 600
#define LEAVE_OFF_MS      2100
#endif
#define LIGHT_ON_USB   PERSONAL // 1 = light and sensor also work while charging
#define HOLD_MS        500
#define FULL_MV        3800   // believe the charger's "full" signal only above this
// While charging, the charge current through U2 adds up to 0.4 V (2N7002K) to the measured
// voltage. How much is learned when USB is plugged in: the jump from the last reading on
// battery. With High on, the light takes about all of the charger's current (0.24 A of
// 0.25 A) and the chip sees the cell itself: the drop is then learned again.
// The light is never switched on just to measure.
#define PROBE_US       60     // High on: settling time before the measurement
#define PROBE_DROP_MV  0      // still left over U2 with High on: 0 for a jumper or XB3303A, 45 for a 2N7002K
#define USB_SETTLE_MS  300    // USB plugged in: the charge LEDs wait this long
#define DROP_UNKNOWN   60     // battery connected with USB already in: 60 for a jumper or XB3303A, 360 for a 2N7002K
#define DROP_MAX       900
#define TICK_MS        10
// Hand-wave sensor. The emitter runs a continuous 38 kHz carrier; the receiver gets
// used to a steady signal and stays silent until something moves in front of it.
// (Found by recording a factory flashlight with videx_ir_sniffer.)
#define WAVE_LOW       12     // half-ms samples of "seen" that make a wave
#define WAVE_HOLD_MS   400    // ignored after a wave or a light change...
#define WAVE_QUIET_MS  100    // ...and until the receiver was silent this long
#define STROBE_SKIP_MS 20     // factory build, strobe: ignored after every light edge
// Personal build, strobe: every flash makes a false "seen" pulse that ends before the
// next edge. Only a signal that lasts longer than one flash half counts as a wave.
#define STROBE_RUN     8      // ticks of 10 ms, must be more than STROBE_HALF_MS / 10
#define STROBE_FULL    14     // half-ms samples out of about 20 that make a "seen" tick

// The clock is 4 MHz, set in main(); do not use the core's F_CPU based delays.
#define delayUs(us)    __builtin_avr_delay_cycles(4UL * (us))
#define delayMs(ms)    delayUs(1000UL * (ms))

#if PERSONAL
enum { M_HIGH, M_LOW, M_STROBE, M_RED, M_COUNT };
#else
enum { M_HIGH, M_LOW, M_STROBE, M_RED, M_RED_FLASH, M_COUNT };
#endif

static uint8_t EEMEM eeMode;
static volatile uint16_t msTicks;

static volatile uint8_t irLow;

// Every 512 us: clock, and sampling of the receiver.
ISR(TIM0_OVF_vect) {
  static uint16_t us;
  us += 512;
  if (us >= 1000) { us -= 1000; msTicks++; }
  if (!(PINA & _BV(PA3))) irLow++;
}
// 38 kHz carrier: toggles the emitter pin, touches no registers.
ISR(TIM1_COMPA_vect, ISR_NAKED) {
  asm volatile("sbi %0, %1\n\treti" :: "I"(_SFR_IO_ADDR(PINA)), "I"(PA4));
}
EMPTY_INTERRUPT(PCINT0_vect);
EMPTY_INTERRUPT(PCINT1_vect);

static uint16_t now() {
  uint16_t t;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t = msTicks; }
  return t;
}

// ---- Indicator LEDs. The write order avoids "output high" at every moment. ----
static void sinkOn(volatile uint8_t &ddr, volatile uint8_t &port, uint8_t m)  { port &= ~m; ddr |= m; }
static void sinkOff(volatile uint8_t &ddr, volatile uint8_t &port, uint8_t m) { ddr &= ~m; port |= m; }

static uint8_t barNow;   // bit 0 = D15 (20%) ... bit 4 = D11 (100%)

static void setBar(uint8_t b) {
  barNow = b;
  if (b & 0x01) sinkOn(DDRA, PORTA, _BV(PA0)); else sinkOff(DDRA, PORTA, _BV(PA0));
  if (b & 0x02) sinkOn(DDRB, PORTB, _BV(PB2)); else sinkOff(DDRB, PORTB, _BV(PB2));
  if (b & 0x04) sinkOn(DDRA, PORTA, _BV(PA6)); else sinkOff(DDRA, PORTA, _BV(PA6));
  if (b & 0x08) sinkOn(DDRB, PORTB, _BV(PB1)); else sinkOff(DDRB, PORTB, _BV(PB1));
  if (b & 0x10) sinkOn(DDRB, PORTB, _BV(PB0)); else sinkOff(DDRB, PORTB, _BV(PB0));
}

// ---- Light outputs ----
static void setMain(uint8_t level) {
  if (level == 0 || level == 255) {
    TCCR0A &= ~_BV(COM0B1);
    if (level) PORTA |= _BV(PA7); else PORTA &= ~_BV(PA7);
  } else {
    OCR0B = level;
    TCCR0A |= _BV(COM0B1);
  }
}

static void setRed(bool on) { if (on) PORTA |= _BV(PA5); else PORTA &= ~_BV(PA5); }

// ---- Inputs ----
static bool leftRaw, rightRaw, usb;

static void readInputs() {
  uint8_t saved = barNow;
  // Release the pins shared with LEDs, let them settle, sample, restore.
  setBar(saved & 0x06);
  delayUs(50);
  uint8_t b = PINB, a = PINA;
  leftRaw  = !(b & _BV(PB0));
  rightRaw = !(b & _BV(PB1));
  setBar(saved);
  usb      = a & _BV(PA1);
}

// CHRG shares its wire with D15, which holds it low while lit. Release it long enough
// for the weak pull-up to raise the wire before looking. The charger itself keeps D15 lit
// for as long as it is charging.
static bool chargerBusy() {
  uint8_t saved = barNow;
  setBar(saved & 0x1E);
  delayMs(2);
  bool low = !(PINA & _BV(PA0));
  setBar(saved);
  return low;
}

// ---- Battery: measure the 1.1 V reference against the supply ----
static uint16_t adcOnce() {
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  return ADC;
}

// probe = on USB with High on: measure with the light on instead of off.
static uint16_t readBatteryMv(bool probe = false) {
  ADMUX = 0x21;                                      // ref = VCC, input = 1.1 V bandgap
  ADCSRA = _BV(ADEN) | _BV(ADPS2);                   // 250 kHz
  delayMs(2);                                        // reference settles, light unchanged
  adcOnce(); adcOnce();                              // dropped
  // The light current drops up to 0.6 V in the ground path (U2), so the light goes
  // dark for the measurement: about 0.2 ms, and back on at once, or the eye sees it.
  uint8_t lights = PORTA & (_BV(PA7) | _BV(PA5)), pwm = TCCR0A;
  setMain(0); setRed(false);
  if (probe) {
#ifndef BENCH
    setMain(255);
#endif
    delayUs(PROBE_US);
  } else delayUs(100);
  uint16_t sum;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {                // no interrupt may stretch the pulse
    sum = adcOnce();
    if (probe) sum *= 2; else sum += adcOnce();      // probe: one conversion, 52 us
    setMain(0);
  }
  TCCR0A = pwm;
  if (lights & _BV(PA7)) PORTA |= _BV(PA7);
  if (lights & _BV(PA5)) PORTA |= _BV(PA5);
  ADCSRA = 0;
  if (sum == 0) return 0;
  return (uint32_t)VREF_MV * 1024UL * 2UL / sum;
}

// Thresholds measured on an original with a lab supply.
static uint8_t levelOf(uint16_t mv) {
  if (mv >= 4070) return 5;
  if (mv >= 3970) return 4;
  if (mv >= 3800) return 3;
  if (mv >= 3650) return 2;
  return 1;
}

static uint16_t cutoffOf(uint8_t mode) {
  switch (mode) {
    case M_HIGH:   return CUTOFF_HIGH_MV;
    case M_LOW:    return CUTOFF_LOW_MV;
    case M_STROBE: return CUTOFF_STROBE_MV;
#if !PERSONAL
    case M_RED_FLASH: return CUTOFF_FLASH_MV;
#endif
    default:       return CUTOFF_RED_MV;
  }
}

static void deepSleep() {
  setMain(0); setRed(false); setBar(0);
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  PCMSK1 = _BV(PCINT8) | _BV(PCINT9);                // both buttons
  PCMSK0 = _BV(PCINT1);                              // USB
  cli();
  GIFR = _BV(PCIF0) | _BV(PCIF1);
  GIMSK = _BV(PCIE0) | _BV(PCIE1);
  // Recheck with interrupts off, so an event just before sleeping is not lost.
  if ((PINB & (_BV(PB0) | _BV(PB1))) == (_BV(PB0) | _BV(PB1)) && !(PINA & _BV(PA1))) {
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
  }
  sei();
  GIMSK = 0;
  set_sleep_mode(SLEEP_MODE_IDLE);
}

// ---- Hand-wave sensor ----
static bool sensor;
static uint8_t wvLow;
static uint16_t wvHold, wvQuiet;

static uint8_t takeLow() {
  uint8_t n;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { n = irLow; irLow = 0; }
  return n;
}

static void sensorHold() { wvHold = WAVE_HOLD_MS; wvQuiet = WAVE_QUIET_MS; wvLow = 0; }

static void sensorSet(bool on) {
  sensor = on;
  if (on) {
    DIDR0 &= ~_BV(ADC3D);
    PORTA |= _BV(PA4); DDRA |= _BV(PA4);
    PORTA &= ~_BV(PA2); DDRA |= _BV(PA2);            // receiver on
    TCNT1 = 0;
    TIFR1 = _BV(OCF1A);
    TIMSK1 = _BV(OCIE1A);                            // carrier on
    sensorHold();
  } else {
    TIMSK1 = 0;
    DDRA &= ~(_BV(PA2) | _BV(PA4));
    PORTA &= ~(_BV(PA2) | _BV(PA4));
    DIDR0 |= _BV(ADC3D);
  }
}

// Once per tick. Returns true when a wave is recognised.
static bool sensorStep(bool strobe, bool skip) {
  uint8_t low = takeLow();
#if PERSONAL
  if (strobe) {
    wvQuiet = 0;                                     // it is never quiet in strobe
    if (wvHold) { wvHold -= TICK_MS; return false; }
    if (low < STROBE_FULL) { wvLow = 0; return false; }
    if (++wvLow < STROBE_RUN) return false;
    sensorHold();
    return true;
  }
#endif
  if (wvHold || wvQuiet) {
    if (wvHold) wvHold -= TICK_MS;
    if (low) wvQuiet = WAVE_QUIET_MS; else if (wvQuiet) wvQuiet -= TICK_MS;
    return false;
  }
  if (strobe && skip) return false;
  if (!low) { wvLow = 0; return false; }
  wvLow += low;
  if (wvLow < WAVE_LOW) return false;
  sensorHold();
  return true;
}

int main() {
  cli();
  CLKPR = _BV(CLKPCE);
  CLKPR = _BV(CLKPS0);                               // 8 MHz / 2: safe at low battery
  // PA7 and PA5 low first. PA1..PA4 stay inputs without pull-ups until the sensor is on.
  PORTA = 0;
  DDRA = _BV(PA7) | _BV(PA5);
  DIDR0 = _BV(ADC2D) | _BV(ADC3D) | _BV(ADC4D);      // no input buffers on PA2..PA4
  setBar(0);

  TCCR0A = _BV(WGM01) | _BV(WGM00);                  // fast PWM, 1.95 kHz
  TCCR0B = _BV(CS01);
  TIMSK0 = _BV(TOIE0);
  OCR1A = 51;                                        // toggles every 52 cycles = 38.5 kHz
  TCCR1B = _BV(WGM12) | _BV(CS10);
  set_sleep_mode(SLEEP_MODE_IDLE);
  sei();

#if !PERSONAL
  // Battery connected: like the original (30 fps video, five connections), all five LEDs
  // for about 0.03 s, then D17 (receiver ground low) for about 0.18 s, whatever the charge.
  setBar(0x1F);
  delayMs(31);
  setBar(0);
  DDRA |= _BV(PA2);
  delayMs(187);                                      // this chip runs 4 % fast
  DDRA &= ~_BV(PA2);
#endif

  uint8_t mode = eeprom_read_byte(&eeMode);
  if (mode >= M_COUNT) mode = M_HIGH;

  bool on = false, wasUsb = false, left = false, right = false, holdDone = false;
  uint8_t leftCnt = 0, rightCnt = 0, usbCnt = 0, fullCnt = 0, battDiv = 0;
  uint16_t sincePress = 0, holdMs = 0, lowMs = 0, idleMs = 0;
  uint16_t showMs = BOOT_SHOW_MS;                    // battery connected: show the charge once
  uint16_t phase = 0;
  bool wave = false, wasOn = false;
  uint16_t firstMs = 0;                              // USB just plugged in: counts down
  uint16_t raw8 = 0, drop = 0;                       // on USB: reading x 8 (smoothed), drop over U2
  uint8_t lastMode = mode, lastWhite = 0, edgeMs = 0, lastLit = 0xFF;
  uint16_t blinkMs = 0;                              // time within the current blink half
  bool blinkOff = false;
#if !PERSONAL
  uint16_t blankMs = 0, barBlankMs = 0, leaveMs = 0;
  bool leaving = false, leaveReleased = false, leaveLong = false;
#endif
  // The first readings after connecting the battery are too high: let it settle, average.
  delayMs(50);
  readBatteryMv();
  uint16_t mv = 0;
  for (uint8_t i = 0; i < 8; i++) mv += readBatteryMv();
  mv /= 8;
  bool bootShow = BOOT_SHOW_MS > 0;                  // the level does not change while shown
  bool known = !(PINA & _BV(PA1));                   // mv was read without the charger
  uint8_t lvl = levelOf(mv);
  uint16_t last = now();

  for (;;) {
    while ((uint16_t)(now() - last) < TICK_MS) sleep_mode();
    last += TICK_MS;
    phase += TICK_MS;
    if (phase >= 1000) phase = 0;

    readInputs();

    // Debounce: 3 equal samples (30 ms).
    bool leftPressed = false, rightTap = false;
    if (leftRaw == left) leftCnt = 0;
    else if (++leftCnt >= 3) { left = leftRaw; leftCnt = 0; leftPressed = left; idleMs = 0; }
    if (rightRaw == right) rightCnt = 0;
    else if (++rightCnt >= 3) { right = rightRaw; rightCnt = 0; rightTap = !right && !holdDone; holdMs = 0; holdDone = false; idleMs = 0; }
    if (usb == wasUsb) usbCnt = 0;
    else if (++usbCnt >= 5) {
      wasUsb = usb; usbCnt = 0; fullCnt = 0; idleMs = 0;
      if (wasUsb) { firstMs = USB_SETTLE_MS; battDiv = 0; }
      else { mv = readBatteryMv(); lvl = levelOf(mv); known = true; } // the voltage jumps: no smoothing here
    }

    if (++battDiv >= 100) {                          // once a second, smoothed
      battDiv = 0;
      if (!wasUsb) {
        if (!usb) mv = (uint16_t)(((uint32_t)mv + readBatteryMv()) / 2);
      } else if (!firstMs) {
        raw8 += readBatteryMv() - raw8 / 8;
        uint16_t raw = raw8 / 8;
        if (on && mode == M_HIGH && chargerBusy()) {
          uint16_t cell = readBatteryMv(true) - PROBE_DROP_MV;
          uint16_t d = raw > cell ? raw - cell : 0;
          drop = (3 * drop + d) / 4;                 // one conversion is coarse: smooth it
        }
        mv = raw - drop;
      }
    }
    if (!wasUsb) firstMs = 0;
    if (firstMs) {
      firstMs -= TICK_MS;
      if (!firstMs) {
        raw8 = 0;
        for (uint8_t i = 0; i < 8; i++) raw8 += readBatteryMv();
        uint16_t raw = raw8 / 8;
        // Do not ask the charger here: it may not have started yet. A full battery makes
        // only a small jump, so the drop comes out small by itself.
        if (!known) drop = DROP_UNKNOWN;
        else drop = raw > mv ? raw - mv : 0;
        if (drop > DROP_MAX) drop = DROP_MAX;
        mv = raw - drop;
        lvl = levelOf(mv);
        phase = 0;                                   // the top segment starts lit
      }
    }
    // While charging with the light off the level only goes up, so it needs no hysteresis.
    if (on || wasUsb || !showMs) bootShow = false;
    if (bootShow) {}
    else if (levelOf(mv) < lvl) { if (!wasUsb || on) lvl = levelOf(mv); }
    else if (wasUsb && !on) lvl = levelOf(mv);
    else if (levelOf(mv - LEVEL_HYST_MV) > lvl) lvl = levelOf(mv - LEVEL_HYST_MV);
    uint8_t bar = 0;

    if (wasUsb && !LIGHT_ON_USB) {                   // charging: the light is locked
      if (on) { on = false; eeprom_update_byte(&eeMode, mode); }
      if (sensor) sensorSet(false);
      showMs = 0;
    } else {
#if PERSONAL
      if (rightTap) sensorSet(!sensor);
#else
      if (rightTap) {
        if (sensor) {
          sensorSet(false);
          if (on) { on = false; eeprom_update_byte(&eeMode, mode); }
        } else if (mv >= cutoffOf(mode) + RESTART_ABOVE) {
          sensorSet(true);
          if (!on) { on = true; sincePress = MODE_WINDOW_MS; lowMs = 0; }
        }
        wave = false;
      }
      if (leftPressed || rightTap || !on) leaving = false;
      if (leftPressed && sensor) {
        sensorSet(false);
        leaving = on;
        leaveReleased = false;
        leaveMs = 0;
        if (!on && mv >= cutoffOf(mode) + RESTART_ABOVE) { on = true; sincePress = 0; lowMs = 0; }
        leftPressed = wave = false;
      }
      if (leaving) {
        if (leaveMs < 60000) leaveMs += TICK_MS;
        if (!left && !leaveReleased) { leaveReleased = true; leaveLong = leaveMs >= LEAVE_LONG_MS; }
        if (leaveReleased && !leaveLong && leaveMs >= LEAVE_BLINK_AT_MS) {
          leaving = false;
          blankMs = LEAVE_BLINK_MS;
          barBlankMs = LEAVE_BAR_MS;
        }
        if (leaveReleased && leaveLong && leaveMs >= LEAVE_OFF_MS) {
          leaving = false;
          on = false;
          eeprom_update_byte(&eeMode, mode);
        }
      }
#endif
      if (wave) {                                    // a wave only switches on and off
        if (on) { on = false; eeprom_update_byte(&eeMode, mode); }
        else if (mv >= cutoffOf(mode) + RESTART_ABOVE) { on = true; sincePress = MODE_WINDOW_MS; lowMs = 0; }
      }
      if (leftPressed) {
        if (!on) {
          if (mv >= cutoffOf(mode) + RESTART_ABOVE) { on = true; sincePress = 0; lowMs = 0; }
          showMs = SHOW_MS;
        } else if (sincePress < MODE_WINDOW_MS) {
          sincePress = 0;
          if (++mode >= M_COUNT) {                   // after the last mode: off
            mode = M_HIGH;
            on = false;
            eeprom_update_byte(&eeMode, mode);
          }
#if !PERSONAL
          else blankMs = MODE_BLANK_MS;
#endif
        } else {
          on = false;
          eeprom_update_byte(&eeMode, mode);
        }
      }
      if (on && sincePress < MODE_WINDOW_MS) sincePress += TICK_MS;

      if (right && !holdDone) {
        holdMs += TICK_MS;
        if (holdMs >= HOLD_MS) { holdDone = true; showMs = SHOW_MS; }
      }
#if !PERSONAL
      if (right && holdDone) showMs = HOLD_TAIL_MS;  // shown for as long as the button is held
#endif

      if ((on || sensor) && mv < cutoffOf(on ? mode : M_HIGH)) {
        lowMs += TICK_MS;
        if (lowMs >= CUTOFF_MS) {
          if (on) { on = false; eeprom_update_byte(&eeMode, mode); }
          sensorSet(false);
        }
      } else lowMs = 0;

      if (showMs || (on && SHOW_WHILE_ON)) bar = (1 << lvl) - 1;
      if (showMs) showMs -= TICK_MS;
      if ((on || showMs) && lvl == 1) bar = (phase < 500) ? 0x01 : 0;   // nearly empty
    }
    if (wasUsb) {                                    // the charge LEDs show the charging
      if (battDiv % 50 == 0) {                       // twice a second
        if (!firstMs && mv + drop >= FULL_MV && !chargerBusy()) { if (fullCnt < 4) fullCnt++; } else fullCnt = 0;
      }
      if (fullCnt >= 4) bar = 0x1F;                  // charger idle for 2 s: full
      else {
        bar = (1 << lvl) - 1;
        if (phase >= 500) bar >>= 1;                 // top segment blinks
      }
      if (firstMs) bar = 0;
      idleMs = 0;
    }

    uint8_t white = 0;
    bool red = false;
    uint8_t lit = on ? mode : 0xFF;
    if (lit != lastLit) { 
#if PERSONAL
      blinkOff = false;                              // start with a flash
#else
      blinkOff = lit == M_STROBE && lastLit != 0xFF; // coming from another mode: dark half first
#endif
      lastLit = lit; blinkMs = 0;
    }
    if (on) {
      switch (mode) {
        case M_HIGH:      white = 255; break;
        case M_LOW:       white = PWM_LOW; break;
        case M_STROBE:    white = blinkOff ? 0 : 255; break;
        case M_RED:       red = true; break;
#if !PERSONAL
        case M_RED_FLASH: red = !blinkOff; break;
#endif
      }
      idleMs = 0;
      blinkMs += TICK_MS;
      if (blinkMs >= (mode == M_STROBE ? STROBE_HALF_MS : FLASH_HALF_MS)) { blinkMs = 0; blinkOff = !blinkOff; }
    }
#if !PERSONAL
    if (!on || wasUsb) { leaving = false; blankMs = barBlankMs = 0; }
    if (blankMs) { blankMs -= TICK_MS; white = 0; red = false; }
    if (barBlankMs) { barBlankMs -= TICK_MS; bar = 0; }
    if (leaving && leaveReleased && leaveLong) bar = 0;
#endif
#ifdef BENCH
    // Bench build, powered with 5 V from the programmer: the light stays off. D11 and D12
    // show what the light would do, the other three what the charge LEDs would do.
    if (on) bar = (bar ? 0x07 : 0) | ((white || red) ? 0x18 : 0);
    white = 0; red = false;
#endif
    setMain(white);
    setRed(red);
    setBar(bar);
    // A pressed button lights D11 or D12 through its 470R. Driving the pin high between two
    // samples (about 8 mA into the button) leaves only a faint glow, like on the original.
    if (leftRaw && !(bar & 0x10))  { PORTB |= _BV(PB0); DDRB |= _BV(PB0); }
    if (rightRaw && !(bar & 0x08)) { PORTB |= _BV(PB1); DDRB |= _BV(PB1); }

    // Sensor. The light pulls the supply down and so changes the signal.
    wave = false;
    if (sensor) {
      if (on != wasOn || mode != lastMode) sensorHold();
      if (white != lastWhite) edgeMs = STROBE_SKIP_MS; else if (edgeMs) edgeMs -= TICK_MS;
      wave = sensorStep(on && mode == M_STROBE, edgeMs);
    }
    lastWhite = white;
    wasOn = on;
    lastMode = mode;

    if (!on && !sensor && !showMs && !wasUsb && !left && !right) {
      idleMs += TICK_MS;
      if (idleMs >= 300) {
        idleMs = 0;
        deepSleep();
        // Woken by USB: the charger already lifts the voltage, so keep the old level.
        if (!(PINA & _BV(PA1))) {
          readBatteryMv();
          mv = readBatteryMv();
          lvl = levelOf(mv);
        }
        last = now();
      }
    }
  }
}
