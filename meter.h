// LCD symbols, analog readings, S-meter and squelch
#pragma once

void __attribute__((noinline)) lcd_blanks(){ lcd.print(F("        ")); }

#define N_FONTS  8
const byte fonts[N_FONTS][8] PROGMEM = {
{ 0b01000,  // 1; logo
  0b00100,
  0b01010,
  0b00101,
  0b01010,
  0b00100,
  0b01000,
  0b00000 },
{ 0b00000,  // 2; s-meter, 0 bars
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000 },
{ 0b10000,  // 3; s-meter, 1 bars
  0b10000,
  0b10000,
  0b10000,
  0b10000,
  0b10000,
  0b10000,
  0b10000 },
{ 0b10000,  // 4; s-meter, 2 bars
  0b10000,
  0b10100,
  0b10100,
  0b10100,
  0b10100,
  0b10100,
  0b10100 },
{ 0b10000,  // 5; s-meter, 3 bars
  0b10000,
  0b10101,
  0b10101,
  0b10101,
  0b10101,
  0b10101,
  0b10101 },
{ 0b01100,  // 6; vfo-a
  0b10010,
  0b11110,
  0b10010,
  0b10010,
  0b00000,
  0b00000,
  0b00000 },
{ 0b11100,  // 7; vfo-b
  0b10010,
  0b11100,
  0b10010,
  0b11100,
  0b00000,
  0b00000,
  0b00000 },
{ 0b00000,  // 8; TBD
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000,
  0b00000 }
};

#ifndef VSS_METER
int analogSafeRead(uint8_t pin, bool ref1v1 = false){  // performs classical analogRead with default Arduino sample-rate and analog reference setting; restores previous settings
  noInterrupts();
  for(;!(ADCSRA & (1 << ADIF)););  // wait until (a potential previous) ADC conversion is completed
  uint8_t adcsra = ADCSRA;
  uint8_t admux = ADMUX;
  ADCSRA &= ~(1 << ADIE);  // disable interrupts when measurement complete
  ADCSRA |= (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);    // 128 prescaler for 9.6kHz
  if(ref1v1) ADMUX &= ~(1 << REFS0);  // restore reference voltage AREF (1V1)
  else ADMUX = (1 << REFS0);  // restore reference voltage AREF (5V)
  delay(1);  // settle
  int val = analogRead(pin);
  ADCSRA = adcsra;
  ADMUX = admux;
  interrupts();
  return val;
}
#else //VSS_METER
uint16_t analogSafeRead(uint8_t adcpin, bool ref1v1 = false){
   noInterrupts();
   uint8_t oldmux = ADMUX;
   ADMUX = (3 & 0x0f) | ((ref1v1) ? (1 << REFS1) : 0) | (1 << REFS0);  // set MUX for next conversion   note: hardcoded for BUTTONS adcpin
   for(;!(ADCSRA & (1 << ADIF)););  // wait until (a potential previous) ADC conversion is completed
   delayMicroseconds(16);  // settle
   ADCSRA |= (1 << ADSC);    // start next ADC conversion
   for(;!(ADCSRA & (1 << ADIF)););  // wait until ADC conversion is completed
   ADMUX = oldmux;
   uint16_t adc = ADC;
   interrupts();
   return adc;
}
#endif

uint16_t analogSampleMic()
{
  uint16_t adc;
  noInterrupts();
  ADCSRA = (1 << ADEN) | (((uint8_t)log2((uint8_t)(F_CPU / 13 / (192307/1)))) & 0x07);  // hack: faster conversion rate necessary for VOX

  if((dsp_cap == SDR) && (vox_thresh >= 32)) digitalWrite(RX, LOW);  // disable RF input, only for SDR mod and with low VOX threshold
  uint8_t oldmux = ADMUX;
  for(;!(ADCSRA & (1 << ADIF)););  // wait until (a potential previous) ADC conversion is completed
  ADMUX = admux[2];  // set MUX for next conversion
  ADCSRA |= (1 << ADSC);    // start next ADC conversion
  for(;!(ADCSRA & (1 << ADIF)););  // wait until ADC conversion is completed
  ADMUX = oldmux;
  if((dsp_cap == SDR) && (vox_thresh >= 32)) digitalWrite(RX, HIGH);  // enable RF input, only for SDR mod and with low VOX threshold
  adc = ADC;
  interrupts();
  return adc;
}

volatile bool change = true;
volatile int32_t freq = 14000000;
static int32_t vfo[] = { 7074000, 14074000 };
static uint8_t vfomode[] = { USB, USB };
enum vfo_t { VFOA=0, VFOB=1, SPLIT=2 };
volatile uint8_t vfosel = VFOA;
volatile int16_t rit = 0;

// We measure the average amplitude of the signal (see slow_dsp()) but the S-meter should be based on RMS value.
// So we multiply by 0.707/0.639 in an attempt to roughly compensate, although that only really works if the input
// is a sine wave
uint8_t smode = 1;
uint32_t max_absavg256 = 0;
int16_t dbm;

static uint32_t smeter_t = 0;
uint8_t squelch_level = 0;

int16_t calc_dbm(uint32_t avg)  // avg must not be 0
{
  // SDR: rmsV = ADC value * AREF / [ADC DR * processing gain * receiver gain * "RMS compensation"]    = -98.8dB  1 rx gain stage
  // dBm = 20 * log10(avg / 7.63e9) + 13 = 6.02 * log2(avg) - 197.65 + 13; integer calculation (error < 0.1dB), this saves the floating point library
  uint8_t e = 31;
  while(!(avg & 0x80000000)){ avg <<= 1; e--; }
  uint8_t f = avg >> 23;                                                                   // log2(1 + f) = f + 0.34 * f * (1 - f)
  uint16_t l = ((uint16_t)e << 8) + f + (((uint16_t)(f * (uint8_t)~f) >> 8) * 88 >> 8);    // log2(avg) * 256
  return (int16_t)(((uint32_t)l * 1541 + 22938) >> 16) - 197 + 13 + 6 * ((mode == FM) ? fm_att2 : att2) + ((auto_att) ? 20 : 0);  // from rmsV to dBm at 50R
}
int16_t smeter(int16_t ref = 0)
{
  noInterrupts(); uint32_t avg = _absavg256; interrupts();  // atomic read, value is updated by RX interrupt
  max_absavg256 = max(avg, max_absavg256); // peak

  if(smode && ((uint32_t)(millis() - smeter_t) > 150)){   // slowed down display slightly
    smeter_t = millis();
    dbm = calc_dbm(max_absavg256 + 1) - ref;
    lcd.noCursor();
    if(smode == 1){ // dBm meter
      lcd.setCursor(9, 0); lcd.print((int16_t)dbm); lcd.print(F("dBm "));
    }
    if(smode == 2){ // S-meter
      uint8_t s = (dbm < -127) ? 0 : (dbm < -63) ? ((dbm - -127) / 6) : (((uint8_t)(dbm - -73)) / 10) * 10;  // dBm to S (modified to work correctly above S9); below S0 the display showed "25"(5)
      lcd.setCursor(14, 0); if(s < 10){ lcd.print('S'); } lcd.print(s);
    }
    if(smode == 3){ // S-bar
      int8_t s = (dbm < -63) ? ((dbm - -127) / 6) : (((uint8_t)(dbm - -73)) / 10) * 10;  // dBm to S (modified to work correctly above S9)
      char tmp[5];
      for(uint8_t i = 0; i != 4; i++){ tmp[i] = max(2, min(5, s + 1)); s = s - 3; } tmp[4] = 0;
      lcd.setCursor(12, 0); lcd.print(tmp);
    }
#ifdef S_CUSTOM
    if(smode == 6){ // s_custom (currently AGC value)
#ifdef FM_OFFSET_METER
      if(mode == FM){ noInterrupts(); int16_t off = fm_off; uint16_t lev = fm_level; interrupts(); lcd.setCursor(0, 0); lcd.print(lev); lcd.print(F("      ")); lcd.setCursor(10, 0); lcd.print(' '); lcd.print(-off / 2); lcd.print(F("   ")); lcd.setCursor(15, 0); lcd.print(auto_att); } else  // signal level (attenuator switches on above 14000, off below 600), carrier position in Hz, attenuator on
#endif
      { lcd.setCursor(12, 0); lcd.print((int16_t)centiGain); lcd.print(F("  ")); }
    }
#endif
#ifdef CW_DECODER
    if(smode == 4){ // wpm-indicator
      lcd.setCursor(14, 0); if(mode == CW) lcd.print(wpm); lcd.print(F("  "));
    }
#endif  //CW_DECODER
#ifdef VSS_METER
    if(smode == 5){ // Supply-voltage indicator; add resistor of value R_VSS (see below) between 12V supply input and pin 26 (PC3)   Contribution by Jeff WB4LCG: https://groups.io/g/ucx/message/4470
#define R_VSS   92 // for 1000kOhm from VSS to PC3 (and 10kOhm to GND). Correct this value until VSS is matching
      uint8_t vss10 = (uint32_t)analogSafeRead(BUTTONS, false) * (R_VSS + 10) * 50 / (10 * 1024);  // use for a 5V ADC range VSS measurement (use for 100k value of R_VSS)
      lcd.setCursor(10, 0); lcd.print(vss10/10); lcd.print('.'); lcd.print(vss10%10); lcd.print(F("V "));
    }
#endif //VSS_METER
#ifdef CLOCK
    if(smode == 6){ // clock-indicator
      uint32_t _s = (millis() * 16000000ULL / F_MCU) / 1000;
      uint8_t h = (_s / 3600) % 24;
      uint8_t m = (_s / 60) % 60;
      uint8_t s = (_s) % 60;
      lcd.setCursor(8, 0); lcd.print(h / 10); lcd.print(h % 10); lcd.print(':'); lcd.print(m / 10); lcd.print(m % 10); lcd.print(':'); lcd.print(s / 10); lcd.print(s % 10); lcd.print(F("  "));
    }
#endif //CLOCK
    stepsize_showcursor();
    max_absavg256 /= 2;  // Implement peak hold/decay for all meter types
  }
  return dbm;
}

void process_squelch() {  // every 33ms: opens immediately, closes after a short hang time
  static uint32_t t; static uint8_t hang;
  if(!squelch_level){ squelch_open = true; return; }
  if((uint32_t)(millis() - t) < 33) return;
  t = millis();
  noInterrupts(); uint32_t avg = _absavg256; interrupts();
  int16_t d = calc_dbm(avg + 1);
  uint8_t s = (d < -127) ? 0 : (d < -63) ? ((d + 127) / 6) : 10;
  if(s >= squelch_level){ squelch_open = true; hang = (mode >= FM) ? 4 : 30; }  // AM, FM: carrier; SSB, CW: do not close between words
  else if(hang) hang--;
  else squelch_open = false;
}

#ifdef SWR_METER
uint16_t volt100(uint16_t v){ return ((uint32_t)v * 690 + 4092) / 8184; }   // V * 100
uint16_t watt100(uint16_t v){ return ((uint32_t)v * v + 7034) / 14068; }     // V * V * 100
void print100(uint16_t x)  // prints x / 100 with two decimals
{
  lcd.print(x / 100); lcd.print('.');
  uint8_t r = x % 100;
  lcd.print(r / 10); lcd.print(r % 10);
}
void readSWR()
// reads FWD / REF values from A6 and A7 and computes SWR
// credit Duwayne, KV4QB
{
  uint16_t v_FWD = 0;  // sum of 8 samples; 8184 = ref_V = 6.0 * 1.15 = 6.9V
  uint16_t v_REF = 0;
  for (uint8_t i = 0; i <= 7; i++) {
    v_FWD += analogRead(PIN_FWD);
    v_REF += analogRead(PIN_REF);
    delay(5);
  }
  uint16_t VSWR = 999;  // all values are 100 times enlarged
  if(v_FWD > v_REF) VSWR = min((uint32_t)(v_FWD + v_REF) * 100 / (v_FWD - v_REF), 999);

  static uint16_t FWD, SWR;
  if (v_FWD != FWD || VSWR != SWR) {
      FWD = v_FWD;
      SWR = VSWR;
      lcd.noCursor();
      lcd.setCursor(0,0);
      lcd.print((swrmeter == 1) ? F(" ") : F(" F:"));
      if(swrmeter == 3){
          print100(volt100(v_FWD)); lcd.print(F("V R:")); print100(volt100(v_REF)); lcd.print('V');
      } else {
          print100(watt100(v_FWD));
          if(swrmeter == 1){ lcd.print(F("W  SWR:")); print100(VSWR); }
          else { lcd.print(F("W R:")); print100(watt100(v_REF)); lcd.print('W'); }
      }
  }
}
#endif
