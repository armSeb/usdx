// RX/TX switching, attenuator and power-down
#pragma once

// LO shift during RX with respect to dial frequency: RIT and low-IF for AM/FM
int16_t fm_afc = 0;  // correction of the LO in Hz (FM)
inline int16_t rx_shift()
{
  int16_t df = 0;
#ifdef RIT_ENABLE
  df = rit;
#endif
#ifdef RX_LOW_IF
  if(mode == AM) df -= RX_IF_AM;
  if(mode == FM) df += fm_afc - RX_IF_FM;
#endif
  return df;
}

void start_rx()
{
  _init = 1;
  set_step(sdr_rx_00);  //enable RX DSP/SDR
  adc_start(2, true, F_ADC_CONV*4); admux[2] = ADMUX;  // Note that conversion-rate for TX is factors more
  if(dsp_cap == SDR){
//#define SWAP_RX_IQ 1    // Swap I/Q ADC inputs, flips RX sideband
#ifdef SWAP_RX_IQ
    adc_start(1, !(EFF_ATT & 0x01)/*true*/, F_ADC_CONV); admux[0] = ADMUX;
    adc_start(0, !(EFF_ATT & 0x01)/*true*/, F_ADC_CONV); admux[1] = ADMUX;
#else
    adc_start(0, !(EFF_ATT & 0x01)/*true*/, F_ADC_CONV); admux[0] = ADMUX;
    adc_start(1, !(EFF_ATT & 0x01)/*true*/, F_ADC_CONV); admux[1] = ADMUX;
#endif //SWAP_RX_IQ
  } else { // ANALOG, DSP
    adc_start(0, false, F_ADC_CONV); admux[0] = ADMUX; admux[1] = ADMUX;
  }
  timer1_start(F_SAMP_PWM);
  timer2_start(F_SAMP_RX);
  TCCR1A &= ~(1 << COM1B1); digitalWrite(KEY_OUT, LOW); // disable KEY_OUT PWM
}

void set_att()
{
  uint8_t a = EFF_ATT;
  if(dsp_cap == SDR){
    noInterrupts();
#ifdef SWAP_RX_IQ
    adc_start(1, !(a & 0x01)/*true*/, F_ADC_CONV); admux[0] = ADMUX;
    adc_start(0, !(a & 0x01)/*true*/, F_ADC_CONV); admux[1] = ADMUX;
#else
    adc_start(0, !(a & 0x01)/*true*/, F_ADC_CONV); admux[0] = ADMUX;
    adc_start(1, !(a & 0x01)/*true*/, F_ADC_CONV); admux[1] = ADMUX;
#endif //SWAP_RX_IQ
    interrupts();
  }
  digitalWrite(RX, !(a & 0x02)); // att bit 1 ON: attenuate -20dB by disabling RX line, switching Q5 (antenna input switch) into 100k resistence
  pinMode(AUDIO1, (a & 0x04) ? OUTPUT : INPUT); // att bit 2 ON: attenuate -40dB by terminating ADC inputs with 10R
  pinMode(AUDIO2, (a & 0x04) ? OUTPUT : INPUT);
}

#ifdef FM_AUTO_ATT
volatile uint8_t fm_autoatt = 1;  // 0 = off, 1 = on
void auto_att_poll()
{
  static uint16_t t0; static uint8_t low, wait = 1;
  if(tx) return;
  uint8_t a = 0;
  if((mode == FM) && fm_autoatt){
    if(fm_mute || ((uint16_t)((uint16_t)millis() - t0) < 20)) return;  // previous change is settling
    t0 = millis();
    noInterrupts(); uint16_t level = fm_level; interrupts();
    a = auto_att;
    if(level > 14000){        // about 5dB below clipping: attenuate immediately
      if(!a){
        if(fm_hold >= FM_SETTLE){ fm_mute = 4; return; }               // not in the first 0.2s: switching the attenuator off gives a pulse itself
        if(!fm_hold) wait = 1; else if(wait < 4) wait++;       // was needed again within 0.5s: next time wait longer, maximum 2s
      }
      a = 1; low = 0;
    } else if(a){             // signal weak or without carrier for 0.5s: less attenuation. Short peaks only delay this. With the antenna switch open the receiver hears its own audio: it stayed attenuated on this
      if((level <= 600) || !fm_open) low += 2; else if(low) low--;
      if(low > (uint8_t)(50 * wait)){ a = 0; low = 0; }
    }
  }
  if(a != auto_att){ auto_att = a; fm_mute = 10; fm_hold = 125; set_att(); }  // audio is muted for 40ms, so that switching is not audible
}
#endif //FM_AUTO_ATT

#ifdef FM_AFC
void afc_poll()  // FM: moves the LO when a station is off frequency, distortion is lowest with the carrier close to RX_IF_FM
{
  static uint16_t t0;
  if(tx || rit || (mode != FM)) return;
  if(!fm_open || fm_mute || (fm_hold >= FM_SETTLE)){ t0 = millis(); return; }
  if((uint16_t)((uint16_t)millis() - t0) < 300) return;  // carrier present for 0.3s
  t0 = millis();
  noInterrupts(); int16_t err = fm_off; interrupts();
  err = -(err >> 1) - RX_IF_FM;
  if(abs(err) < 80) return;
  fm_afc = min(max(fm_afc + err / 2, -1200), 1200);
  si5351.freq_calc_fast(rx_shift()); si5351.SendPLLRegisterBulk();
}
#endif //FM_AFC

#ifdef FM_IQ_BAL
static int16_t iq_lim(int32_t x, int16_t lim){ return min(max(x, -lim), lim); }
void iq_poll()  // FM: corrects the difference between I and Q, measured on a carrier during 0.26s; separately with and without attenuator
{
  static int16_t s[4];   // gain, phase; with attenuator: gain, phase; unit 1/8192
  static uint8_t n[2];   // number of measurements
  if(tx || (mode != FM)) return;
  uint8_t* ee = (uint8_t*)E2END - 11;  // the result is kept in the EEPROM
  uint8_t a = (auto_att) ? 1 : 0;
  int16_t* c = &s[2 * a];
  if(!n[0]){ for(uint8_t k = 0; k != 4; k++) s[k] = (int8_t)eeprom_read_byte(ee + k) * 16; n[0] = n[1] = 4; }
  iq_gain = (c[0] + 8) >> 4;
  iq_phase = (c[1] + 8) >> 4;
  bool ok = fm_open && !fm_mute && (fm_level > 300);
  if(ok && !(iq_n & 1024)) return;
  noInterrupts(); int32_t g = iq_sg, p = iq_sp; uint16_t m = fm_mean; int16_t f = fm_off; iq_sg = iq_sp = 0; iq_n = 0; interrupts();
  if(!ok || (abs(f) < 100)) return;  // not when the carrier is nearly on the LO (50Hz): I and Q do not rotate there
  uint8_t d = min(n[a], 16);         // first fast, then slow: modulation disturbs the measurement a bit
  c[0] = iq_lim(c[0] + iq_lim(g * 16 / m, 800) / d, 2000);
  c[1] = iq_lim(c[1] - iq_lim(p * 16 / m, 800) / d, 2000);
  if(n[a] < 80){ if(++n[a] == 80){ eeprom_update_byte(ee + 2 * a, iq_gain); eeprom_update_byte(ee + 2 * a + 1, iq_phase); } }  // once after 20s of reception
}
#endif //FM_IQ_BAL

int16_t _centiGain = 0;

uint8_t txdelay = 0;
uint8_t semi_qsk = false;
uint32_t semi_qsk_timeout = 0;

void switch_rxtx(uint8_t tx_enable){
  TIMSK2 &= ~(1 << OCIE2A);  // disable timer compare interrupt
  delayMicroseconds(20); // wait until potential RX interrupt is finalized
  noInterrupts();
#ifdef TX_DELAY
#ifdef SEMI_QSK
  if(!(semi_qsk_timeout))
#endif
    if((txdelay) && (tx_enable) && (!(tx)) && (!(practice))){  // key-up TX relay in advance before actual transmission
      digitalWrite(RX, LOW); // TX (disable RX)
#ifdef NTX
      digitalWrite(NTX, LOW);  // TX (enable TX)
#endif //NTX
#ifdef PTX
      digitalWrite(PTX, HIGH);  // TX (enable TX)
#endif //PTX
      lcd.setCursor(15, 1); lcd.print('D');  // note that this enables interrupts again.
      interrupts();    //hack.. to allow delay()
      delay(F_MCU / 16000000 * txdelay);
      noInterrupts();  //end of hack
    }
#endif //TX_DELAY
  tx = tx_enable;
  memset(rev, 0, sizeof(rev));  // TX: no tail of the previous transmission in the reverb; RX: the receive filters use the same memory
  if(tx_enable){  // tx
    _centiGain = centiGain;  // backup AGC setting
#ifdef SEMI_QSK
    semi_qsk_timeout = 0;
#endif
    switch(mode){
      case USB:
      case LSB: set_dsp(dsp_tx); break;
      case CW:  set_dsp(dsp_tx_cw); break;
      case AM:  set_dsp(dsp_tx_am); break;
      case FM:  set_dsp(dsp_tx_fm); break;
    }
  } else {  // rx
    if((mode == CW) && (!(semi_qsk_timeout))){
#ifdef SEMI_QSK
#ifdef KEYER
      semi_qsk_timeout = millis() + ditTime * 8;
#else
      semi_qsk_timeout = millis() + 8 * 8;  // no keyer? assume dit-time of 20 WPM
#endif //KEYER
#endif //SEMI_QSK
      if(semi_qsk) set_dsp(dummy); else set_step(sdr_rx_00);
    } else {
      centiGain = _centiGain;  // restore AGC setting
#ifdef SEMI_QSK
      semi_qsk_timeout = 0;
#endif
      set_step(sdr_rx_00);
    }
  }
  if((!dsp_cap) && (!tx_enable) && vox) set_dsp(dummy); //hack: for SSB mode, disable dsp_rx during vox mode enabled as it slows down the vox loop too much!
  interrupts();
  ADCSRA &= ~((1 << ADEN) | (1 << ADATE));  // stops the ADC
  if(tx_enable){ ADMUX = admux[2]; ADCSRA |= (1 << ADEN) | ((mode == CW) ? 0 : (1 << ADATE) | (1 << ADSC)); }  // the ADC converts the microphone signal continuously
  else _init = 1;
#ifdef CW_DECODER
  if((cwdec) && (mode == CW)){ filteredstate = tx_enable; dec2(); }
#endif  //CW_DECODER

  if(tx_enable){ // tx
    if(practice){
      digitalWrite(RX, LOW); // TX (disable RX)
      lcd.setCursor(15, 1); lcd.print('P');
      si5351.SendRegister(SI_CLK_OE, TX0RX0);
      // Do not enable PWM (KEY_OUT), do not enble CLK2
    } else
    {
      digitalWrite(RX, LOW); // TX (disable RX)
      pinMode(AUDIO1, OUTPUT); pinMode(AUDIO2, OUTPUT);  // LOW: the op-amps of the receiver stay on, their noise must not get into AREF and the microphone signal
#ifdef NTX
      digitalWrite(NTX, LOW);  // TX (enable TX)
#endif //NTX
#ifdef PTX
      digitalWrite(PTX, HIGH);  // TX (enable TX)
#endif //PTX
      lcd.setCursor(15, 1); lcd.print('T');
      if(mode == CW){ si5351.freq_calc_fast(-cw_offset); si5351.SendPLLRegisterBulk(); } // for CW, TX at freq
      else if(rx_shift()){ si5351.freq_calc_fast(0); si5351.SendPLLRegisterBulk(); }  // for others, undo RIT and low-IF shift
      si5351.SendRegister(SI_CLK_OE, TX1RX0);
      OCR1AL = 0x80; // make sure SIDETONE is set at 2.5V
      if((!mox) && (mode != CW)) TCCR1A &= ~(1 << COM1A1); // disable SIDETONE, prevent interference during SSB TX
      TCCR1A |= (1 << COM1B1);  // enable KEY_OUT PWM
#ifdef _SERIAL
      if(cat_active){ DDRC &= ~(1<<2); } // disable PC2, so that ADC2 can be used as mic input
#endif
    }
  } else {  // rx
      pinMode(AUDIO1, INPUT); pinMode(AUDIO2, INPUT);
#ifdef KEY_CLICK
      if(OCR1BL != 0) {
       for(uint16_t i = 0; i != 31; i++) {   // ramp down of amplitude: soft falling edge to prevent key clicks
         uint8_t a = lut[pgm_read_byte_near(&ramp[i])];
         if(a < OCR1BL) OCR1BL = a;           // start at the present amplitude: a burst at full power otherwise (AM, SSB)
         delayMicroseconds(60);
       }
      }
#endif //KEY_CLICK
      TCCR1A |= (1 << COM1A1);  // enable SIDETONE (was disabled to prevent interference during ssb tx)
      TCCR1A &= ~(1 << COM1B1); digitalWrite(KEY_OUT, LOW); // disable KEY_OUT PWM, prevents interference during RX
      OCR1BL = 0; // make sure PWM (KEY_OUT) is set to 0%
      si5351.SendRegister(SI_CLK_OE, TX0RX1);
#ifdef SEMI_QSK
      if((!semi_qsk_timeout) || (!semi_qsk))   // enable RX when no longer in semi-qsk phase; so RX and NTX/PTX outputs are switching only when in RX mode
#endif //SEMI_QSK
      {
        digitalWrite(RX, !(EFF_ATT & 0x02)); // RX (enable RX when attenuator not on)
        fm_hold = 125;
#ifdef NTX
        digitalWrite(NTX, HIGH);  // RX (disable TX)
#endif //NTX
#ifdef PTX
        digitalWrite(PTX, LOW);   // TX (disable TX)
#endif //PTX
      }
      si5351.freq_calc_fast(rx_shift()); si5351.SendPLLRegisterBulk();  // restore original PLL RX frequency
#ifdef SWR_METER
      if(swrmeter > 0) { show_banner(); lcd.print(F("                ")); }
#endif
      lcd.setCursor(15, 1); lcd.print((vox) ? 'V' : 'R');
#ifdef _SERIAL
      if(!vox) if(cat_active){ DDRC |= (1<<2); } // enable PC2, so that ADC2 is pulled-down so that CAT TX is not disrupted via mic input
#endif
  }
  if(!tx_enable){ ADMUX = admux[0]; ADCSRA |= (1 << ADEN) | (1 << ADSC); delayMicroseconds(21); }  // the receiver starts with a new result
  OCR2A = ((F_CPU / 64) / ((!tx_enable) ? F_SAMP_RX : (mode == CW) ? F_SAMP_TX_CW : F_SAMP_TX)) - 1;
  TIMSK2 |= (1 << OCIE2A);  // enable timer compare interrupt TIMER2_COMPA_vect
}

uint8_t rx_ph_q = 90;

#ifdef QCX
#define CAL_IQ 1
#ifdef CAL_IQ
int16_t cal_iq_dummy = 0;
// RX I/Q calibration procedure: terminate with 50 ohm, enable CW filter, adjust R27, R24, R17 subsequently to its minimum side-band rejection value in dB
void calibrate_iq()
{
  smode = 1;
  lcd.setCursor(0, 0); lcd_blanks(); lcd_blanks();
  digitalWrite(SIG_OUT, true); // loopback on
  si5351.freq(freq, 0, 90);  // RX in USB
  si5351.SendRegister(SI_CLK_OE, TX1RX1);
  float dbc;
  si5351.freqb(freq+700); delay(100);
  dbc = smeter();
  si5351.freqb(freq-700); delay(100);
  lcd.setCursor(0, 1); lcd.print(F("I-Q bal. 700Hz")); lcd_blanks();
  for(; !_digitalRead(BUTTONS);){ wdt_reset(); smeter(dbc); } for(; _digitalRead(BUTTONS);) wdt_reset();
  si5351.freqb(freq+600); delay(100);
  dbc = smeter();
  si5351.freqb(freq-600); delay(100);
  lcd.setCursor(0, 1); lcd.print(F("Phase Lo 600Hz")); lcd_blanks();
  for(; !_digitalRead(BUTTONS);){ wdt_reset(); smeter(dbc); } for(; _digitalRead(BUTTONS);) wdt_reset();
  si5351.freqb(freq+800); delay(100);
  dbc = smeter();
  si5351.freqb(freq-800); delay(100);
  lcd.setCursor(0, 1); lcd.print(F("Phase Hi 800Hz")); lcd_blanks();
  for(; !_digitalRead(BUTTONS);){ wdt_reset(); smeter(dbc); } for(; _digitalRead(BUTTONS);) wdt_reset();

  lcd.setCursor(9, 0); lcd_blanks();  // cleanup dbmeter
  digitalWrite(SIG_OUT, false); // loopback off
  si5351.SendRegister(SI_CLK_OE, TX0RX1);
  change = true;  //restore original frequency setting
}
#endif
#endif //QCX
