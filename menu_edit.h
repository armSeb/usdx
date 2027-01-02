// Use of the menu with the encoder: navigation, change of a value and what has to be done after a change
#pragma once

// Output amplitude of the PA at 17 values of the PA bias (0, 16 .. 240, 255; at most PA Bias max), measured with the SWR meter
#define EE_PA  ((uint8_t*)E2END - 40)
static int16_t pa_t[17];
uint16_t pa_curve(uint8_t p){ int16_t* t = &pa_t[p >> 4]; return t[0] * 16 + (t[1] - t[0]) * (p & 15); }

// PWM value of the PA bias for every amplitude 0..255: straight line, moved by 25, 50 or 75% towards the values that make the output
// proportional. A full correction would also send the noise of the microphone in the pauses; with a part of it the PA stays off there.
void build_lut()
{
  uint8_t cal = pa_linear & 3;
  int16_t* t = &pa_t[17];
  for(uint8_t k = 17; k--; ){
    uint8_t v = eeprom_read_byte(EE_PA + k);
    if(v == 255 && !k) cal = 0;          // never measured
    int16_t y = v + 16;                  // the detector diode of the SWR meter loses some voltage, assumed 0.3V
    if(v < 14 && k < 15){ y = 2 * t[0] - t[1]; if(y < 0) y = 0; }  // the meter sees nothing yet: straight line
    *--t = y;
  }
  uint8_t p = pwm_min;
  uint16_t a0 = pa_curve(p), a1 = pa_curve(pwm_max) - a0;
  for(uint16_t i = 0; i != 256; i++){
    uint16_t x = (uint32_t)a1 * i / 255 + a0;
    while((p < pwm_max) && (pa_curve(p) < x)) p++;
    uint8_t l = (i * (pwm_max - pwm_min)) / 255 + pwm_min;
    lut[i] = l + ((int16_t)p - l) * cal / 4;
  }
}

void calibrate_pa()  // transmits a carrier with increasing PA bias; use a dummy load
{
  switch_rxtx(255);
  set_dsp(dummy);
  ADCSRA &= ~(1 << ADATE);               // analogRead() waits for the end of a single conversion
  uint8_t v = 0;
  for(uint16_t k = 0; k != 17; k++){
    OCR1BL = min(k * 16, pwm_max);
    delay(50); wdt_reset();
    uint16_t s = 0;
    for(uint8_t i = 0; i != 8; i++) s += analogRead(PIN_FWD);
    if(s > 32) s += 96;                // the detector diode loses some voltage
    v = max(v, min(s >> 4, 255));
    eeprom_update_byte(EE_PA + k, v);
  }
  switch_rxtx(0);
  pa_linear = (v > 20) ? 1 : 0;        // start with 25%; no power measured: off
  paramAction(SAVE, PA_LINEAR);
  build_lut();
  menu = PA_LINEAR; menumode = 1;      // show the result
  paramAction(UPDATE_MENU, menu);
  while(!_digitalRead(DIT)) wdt_reset();  // until PTT is released
}

void reset_mode_settings()  // default tuning step and filter for the current mode
{
  if(mode != CW) stepsize = STEP_1k; else stepsize = STEP_500;
  if(mode == CW) { filt = 4; nr = 0; } else filt = 0;
  paramAction(SAVE, FILTER);  // otherwise the previous filter (possibly a narrow CW filter) returns after power-on
}

void recall_vfo()  // makes frequency and mode of the selected VFO active
{
  freq = vfo[vfosel%2];
  mode = vfomode[vfosel%2];
  reset_mode_settings();
}

void save_vfo_mode()  // stores the mode in the selected VFO
{
  vfomode[vfosel%2] = mode;
  paramAction(SAVE, (vfosel%2) ? MODEB : MODEA);
  si5351.iqmsa = 0;  // enforce PLL reset
}

void apply_menu_value()  // called after the value of the current menu item has changed
{
  if(menu == MODE){ // post-handling Mode parameter
    save_vfo_mode();
    reset_mode_settings();
    change = true;
  }
  if((menu == BAND) || (menu == SIFXTAL) || (menu == IQ_ADJ)) change = true;
  if(menu == VFOSEL){
    recall_vfo();
    change = true;
  }
#ifdef RIT_ENABLE
  if(menu == RIT){
    stepsize = (rit) ?  STEP_10 : STEP_500;
    change = true;
  }
#endif
  if(menu == ATT) set_att(); // post-handling ATT parameter
#ifdef TX_ENABLE
  if((menu == PWM_MIN) || (menu == PWM_MAX) || (menu == PA_LINEAR)){
    build_lut();
  }
#endif
  if(menu == CWTONE){
    if(dsp_cap){ cw_offset = (cw_tone == 0) ? tones[0] : tones[1]; paramAction(SAVE, CWOFF); }
  }
#ifdef CAL_IQ
  if(menu == CALIB){
    if(dsp_cap != SDR) calibrate_iq(); menu = 0;
  }
#endif
#ifdef KEYER
  if(menu == KEY_WPM){
    loadWPM(keyer_speed);
  }
  if(menu == KEY_MODE){
    if(keyer_mode == 0){ keyerControl = IAMBICA; }
    if(keyer_mode == 1){ keyerControl = IAMBICB; }
    if(keyer_mode == 2){ keyerControl = SINGLE; }
  }
#endif //KEYER
#ifdef TX_DELAY
  if(menu == TXDELAY){
    semi_qsk = (txdelay > 0);
  }
#endif //TX_DELAY
}

#ifdef DEBUG
void show_measurements()  // menu items that measure something instead of being a setting
{
  if(menu == SR){          // measure sample-rate
    numSamples = 0;
    delay(F_MCU * 500UL / 16000000);   // delay 0.5s (in reality because F_CPU=20M instead of 16M, delay() is running 1.25x faster therefore we need to multiply with 1.25)
    sr = numSamples * 2;   // samples per second
    paramAction(UPDATE_MENU, menu); // refresh
  }
  if(menu == CPULOAD){     // measure CPU-load
    uint32_t i = 0;
    uint32_t prev_time = millis();
    for(i = 0; i != 300000; i++) wdt_reset(); // fixed CPU-load 132052*1.25us delay under 0% load condition; is 132052*1.25 * 20M = 3301300 CPU cycles fixed load
    cpu_load = 100 - 132 * 100 / (millis() - prev_time);
    paramAction(UPDATE_MENU, menu); // refresh
  }
  if((menu == PARAM_A) || (menu == PARAM_B) || (menu == PARAM_C)){
    delay(300);
    paramAction(UPDATE_MENU, menu); // refresh
  }
}
#endif

void menu_poll()  // shows parameter and value, handles the encoder in the menu
{
  if((!menumode) && (prev_menumode == menumode)) return;
  int8_t encoder_change = encoder_val;
  if((menumode == 1) && encoder_change){
    menu += encoder_val;   // Navigate through menu
#ifdef ONEBUTTON
    menu = max(0, min(menu, N_PARAMS));
#else
    menu = max(1 /* 0 */, min(menu, N_PARAMS));
#endif
    menu = paramAction(NEXT_MENU, menu);  // auto probe next menu item (gaps may exist)
    encoder_val = 0;
  }
  if(encoder_change || (prev_menumode != menumode)) paramAction(UPDATE_MENU, (menumode) ? menu : 0);  // update param with encoder change and display
  prev_menumode = menumode;
  if(menumode == 2){
    if(encoder_change){
      lcd.setCursor(0, 1); lcd.cursor();  // edits menu item value; make cursor visible
      apply_menu_value();
    }
#ifdef DEBUG
    show_measurements();
#endif
  }
}
