//  QCX-SSB.ino - https://github.com/threeme3/QCX-SSB
//
//  Copyright 2019, 2020, 2021   Guido PE1NNZ <pe1nnz@amsat.org>
//
//  Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to the following conditions: The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software. THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

// The parts are included in this order, because each part uses the previous ones.
#include "config.h"        // Configuration: features, hardware variant and pins
#include "keyer.h"         // CW keyer: paddle state and timing
#include "display.h"       // LCD/OLED drivers
#include "encoder.h"       // Rotary encoder
#include "si5351.h"        // I2C bus and SI5351 synthesizer
#include "lpf.h"           // Low-pass filter bank switching (relays on I2C port expanders)
#include "tx.h"            // Transmitter DSP: SSB, AM, FM, CW, reverb and roger beep
#include "cw.h"            // CW messages and CW decoder
#include "rx.h"            // Receiver DSP: AGC, noise reduction, filters, AM/FM detector, SDR sampling
#include "adc_timer.h"     // ADC and timer setup
#include "meter.h"         // LCD symbols, analog readings, S-meter and squelch
#include "radio.h"         // RX/TX switching, attenuator and power-down
#include "menu.h"          // Bands, tuning steps, display of frequency, menu and settings in EEPROM
#include "menu_edit.h"     // Use of the menu with the encoder, effect of a changed value
#include "buttons.h"       // Push buttons and their actions
#include "transmit.h"      // VOX, CW keyer, PTT
#include "pins.h"          // Pin setup
#include "cat.h"           // CAT interface (TS-480 commands)
#include "diagnostics.h"   // Error message and start-up checks

#ifdef ROGER_BEEP
void welcome_beep()  // two tones in the loudspeaker while the version is shown; the transmitter is off: KEY_OUT is a low output, no SI5351 clocks
{
  TIMSK2 &= ~(1 << OCIE2A);  // the receiver starts after the beep
  for(uint16_t i = 0; i != 2000; i++){
    beep = (i < 900) ? 1 : 2;
    OCR1AL = (beep_sample() >> (16 - volume)) + 128;  // same level as the CW sidetone
    delayMicroseconds(120);
  }
  beep = 0;
  TIMSK2 |= (1 << OCIE2A);
}
#endif

void setup()
{
  digitalWrite(KEY_OUT, LOW);  // for safety: to prevent exploding PA MOSFETs, in case there was something still biasing them.
  pinMode(KEY_OUT, OUTPUT);
  si5351.powerDown();  // disable all CLK outputs (especially needed for si5351 variants that has CLK2 enabled by default, such as Si5351A-B04486-GT)

  MCUSR = 0;
  wdt_enable(WDTO_4S);  // Enable watchdog
#ifdef DEBUG
  uint32_t t0, t1;
  // Benchmark dsp_tx() ISR (this needs to be done in beginning of setup() otherwise when VERSION containts 5 chars, mis-alignment impact performance by a few percent)
  func_ptr = dsp_tx;
  t0 = micros();
  TIMER2_COMPA_vect();
  t1 = micros();
  uint16_t load_tx = (float)(t1 - t0) * (float)F_SAMP_TX * 100.0 / 1000000.0 * 16000000.0/(float)F_CPU;
  // benchmark sdr_rx_00() ISR
  func_ptr = sdr_rx_00;
  rx_state = 0;
  uint16_t load_rx[8];
  uint16_t load_rx_avg = 0;
  uint16_t i;
  for(i = 0; i != 8; i++){
    rx_state = i;
    t0 = micros();
    TIMER2_COMPA_vect();
    t1 = micros();
    load_rx[i] = (float)(t1 - t0) * (float)F_SAMP_RX * 100.0 / 1000000.0 * 16000000.0/(float)F_CPU;
    load_rx_avg += load_rx[i];
  }
  load_rx_avg /= 8;
#endif //DEBUG
  ADMUX = (1 << REFS0);  // restore reference voltage AREF (5V)

  // disable external interrupts
  PCICR = 0;
  PCMSK0 = 0;
  PCMSK1 = 0;
  PCMSK2 = 0;

  encoder_setup();

  initPins();

  delay(300);           // at least 40ms after power rises above 2.7V before sending commands; extra time for a slowly rising supply
  si5351.powerDown();   // again, now that the supply is certainly stable
  lcd.begin(16, 4);     // Init LCD
#ifndef OLED
  for(uint8_t i = 0; i != N_FONTS; i++){  // Init fonts
    pgm_cache_item(fonts[i], 8);
    lcd.createChar(0x01 + i, _item);
  }
#endif

  show_banner();
  lcd.setCursor(7, 0); lcd.print(F(RELEASE)); lcd_blanks();
  lcd.setCursor(0, 1); lcd.print(F("Bonjour !"));

#ifdef QCX
  detect_qcx_capabilities();
#endif

#ifdef DEBUG
  // Measure CPU loads
  if(!(load_tx <= 100)){
    fatal(F("CPU_tx"), load_tx, '%');
  }

  if(!(load_rx_avg <= 100)){
      fatal(F("CPU_rx"), load_rx_avg, '%');
  }
#endif

#ifdef DIAG
  self_test();
#endif

  drive = 4;  // Init settings
#ifdef QCX
  if(!ssb_cap){ vfomode[0] = CW; vfomode[1] = CW; filt = 4; stepsize = STEP_500; }
  if(dsp_cap != SDR) pwm_max = 255; // implies that key-shaping circuit is probably present, so use full-scale
  if(dsp_cap == DSP) volume = 10;
  if(!dsp_cap) cw_tone = 2;   // use internal 700Hz QCX filter, so use same offset and keyer tone
#endif //QCX
  cw_offset = tones[cw_tone];

  // Load parameters from EEPROM, reset to factory defaults when stored values are from a different version
  paramAction(LOAD, VERS);
  if((eeprom_version != get_version_id()) || _digitalRead(BUTTONS)){  // EEPROM clean: if rotary-key pressed or version signature in EEPROM does NOT corresponds with this firmware
    eeprom_version = get_version_id();
    paramAction(SAVE);  // save default parameter values
    lcd.setCursor(0, 1); lcd.print(F("Reset settings.."));
    delay(500); wdt_reset();
  } else {
    paramAction(LOAD);  // load all parameters
  }
  si5351.iqmsa = 0;  // enforce PLL reset
  change = true;
  prev_bandval = bandval;
  vox = false;  // disable VOX
  nr = 0; // disable NR
  rit = false;  // disable RIT
  freq = vfo[vfosel%2];
  mode = vfomode[vfosel%2];
  if(mode == CW){ if(filt < 4) filt = 4; } else if(filt > 3) filt = 0;  // filter from EEPROM must fit to mode

#ifdef TX_ENABLE
  build_lut();
#endif


  start_rx();
#ifdef ROGER_BEEP
  welcome_beep();
  delay(600);     // time to read the welcome message
#endif
  show_banner();  // remove release number
  set_att();  // apply attenuator setting from EEPROM

#if defined(CAT) || defined(TESTBENCH)
#ifdef CAT_STREAMING
  #define BAUD   115200           //Baudrate used for serial communications
#else
  #define BAUD   38400            //38400 //115200 //4800 //Baudrate used for serial communications (CAT, TESTBENCH)
#endif
  Serial.begin((uint64_t)f_core * BAUD / F_MCU); // corrected when the Arduino core was built for another clock
  Command_IF();
#if !defined(OLED) && defined(TESTBENCH)
   smode = 0;  // In case of LCD, turn of smeter
#endif
#endif //CAT TESTBENCH

#ifdef KEYER
  keyerState = IDLE;
  keyerControl = (keyer_mode) ? IAMBICB : IAMBICA;  // as set in the menu
  loadWPM(keyer_speed);        // Fix speed at 15 WPM
#endif //KEYER

  for(; !_digitalRead(DIT) || ((mode == CW && keyer_mode != SINGLE) && (!_digitalRead(DAH)));){ fatal(F("Check PTT/key")); }// wait until DIH/DAH/PTT is released to prevent TX on startup
}

uint8_t band_of(uint8_t f)  // band number of a frequency in MHz
{
  static const uint8_t limits[] PROGMEM = { 2, 4, 6, 8, 12, 16, 20, 22, 25, 27, 32 };
  uint8_t b = 0;
  while((b != sizeof(limits)) && (f > pgm_read_byte(&limits[b]))) b++;
  return b;
}

void update_frequency()  // after a change of frequency, band, mode or display: updates display, low-pass filter and SI5351
{
  change = false;
  fm_afc = 0;
  if(prev_bandval != bandval){ freq = band[bandval]; prev_bandval = bandval; }
  vfo[vfosel%2] = freq;
  save_event_time = millis() + 1000;  // schedule time to save freq (no save while tuning, hence no EEPROM wear out)

  if(menumode == 0){
    display_vfo(freq);
    stepsize_showcursor();
  }

  uint8_t f = freq / 1000000UL;
  set_lpf(f);
  bandval = band_of(f);  prev_bandval = bandval; // align bandval with freq

  if(mode == CW){
    si5351.freq(freq + cw_offset, rx_ph_q, 0/*90, 0*/);  // RX in CW-R (=LSB), correct for CW-tone offset
  } else
  if(mode == LSB)
    si5351.freq(freq, rx_ph_q, 0/*90, 0*/);  // RX in LSB
  else
    si5351.freq(freq, 0, rx_ph_q/*0, 90*/);  // RX in USB, ...

  if(rx_shift()){ si5351.freq_calc_fast(rx_shift()); si5351.SendPLLRegisterBulk(); }
}

#ifdef CW_DECODER
void show_decoded_cw()
{
  uint8_t offset = (uint8_t[]){ 0, 7, 3, 5, 3, 7, 8 }[smode]; // depending on smeter more/less cw-text
  lcd.noCursor();
#ifdef OLED
  uint8_t i = cw_event - 1; if(15 - offset - i + 1){ lcd.setCursor(15 - offset - i, 0); lcd.print(out[15 - i]); cw_event++; } else cw_event = false;  // since an oled string write would hold-up reliable decoding/keying, write only a single char each time and continue
#else
  cw_event = false;
  lcd.setCursor(0, 0); lcd.print(out + offset);
#endif
  stepsize_showcursor();
}
#endif  //CW_DECODER

void loop()
{
#ifdef FM_AUTO_ATT
  auto_att_poll();
#endif
#ifdef FM_AFC
  afc_poll();
#endif
#ifdef FM_IQ_BAL
  iq_poll();
#endif
#ifdef VOX_ENABLE
  vox_poll();
#endif
#ifdef CW_DECODER
  if((mode == CW) && cwdec && ((!tx) && (!semi_qsk_timeout))) cw_decode();  // CW decoder only active during RX
#endif

  if(menumode == 0){ // main screen
#ifdef CW_DECODER
    if(cw_event) show_decoded_cw(); else
#endif
    if((!semi_qsk_timeout) && (!vox_tx)) smeter();
  }
  if((!semi_qsk_timeout) && (!vox_tx)) process_squelch();  // also in the menu, so that a new level can be heard

#ifdef KEYER
  if(mode == CW && keyer_mode != SINGLE) keyer_poll(); else
#endif
  {
#ifdef TX_ENABLE
    ptt_poll();
#endif
  }
#ifdef SEMI_QSK
  if((semi_qsk_timeout) && (millis() > semi_qsk_timeout)){ switch_rxtx(0); }  // delayed QSK RX
#endif

  buttons_poll();
  menu_poll();
  if((menumode == 0) && encoder_val){  // main screen: encoder tunes
    process_encoder_tuning_step(encoder_val);
    encoder_val = 0;
  }
  if((change) && (!tx) && (!vox_tx)) update_frequency();  // only if TX is OFF, prevent simultaneous I2C bus access

  if((save_event_time) && (millis() > save_event_time)){  // save freq when time has reached schedule
    paramAction(SAVE, (vfosel%2) ? FREQB : FREQA);  // save vfoa/b changes
    save_event_time = 0;
  }

#ifdef CW_MESSAGE
  if((mode == CW) && (cw_msg_event) && (millis() > cw_msg_event)){  // if it is time to send a CW message
    if((cw_tx(cw_msg[cw_msg_id]) == 0) && ((cw_msg[cw_msg_id][0] == 'C') && (cw_msg[cw_msg_id][1] == 'Q')) && cw_msg_interval) cw_msg_event = millis() + 1000 * cw_msg_interval; else cw_msg_event = 0;  // then send message, if not interrupted and its a CQ msg and there is an interval set, then schedule new event
  }
#endif //CW_MESSAGE

  wdt_reset();
}
