// Bands, tuning steps, display of frequency, menu and settings in EEPROM
#pragma once

uint8_t prev_bandval = 3;
uint8_t bandval = 3;
#define N_BANDS 12

#ifdef CW_FREQS_QRP
uint32_t band[N_BANDS] = { /*472000,*/ 1810000, 3560000, 5351500, 7030000, 10106000, 14060000, 18096000, 21060000, 24906000, 27555000, 28060000, 50096000/*, 70160000, 144060000*/ };  // CW QRP freqs
#else
#ifdef CW_FREQS_FISTS
uint32_t band[N_BANDS] = { /*472000,*/ 1818000, 3558000, 5351500, 7028000, 10118000, 14058000, 18085000, 21058000, 24908000, 27555000, 28058000, 50058000/*, 70158000, 144058000*/ };  // CW FISTS freqs
#else
uint32_t band[N_BANDS] = { /*472000,*/ 1840000, 3573000, 5357000, 7074000, 10136000, 14074000, 18100000, 21074000, 24915000, 27555000, 28074000, 50313000/*, 70101000, 144125000*/ };  // FT8 freqs
#endif
#endif

enum step_t { STEP_10M, STEP_1M, STEP_500k, STEP_100k, STEP_10k, STEP_1k, STEP_500, STEP_100, STEP_10, STEP_1 };
uint32_t stepsizes[10] = { 10000000, 1000000, 500000, 100000, 10000, 1000, 500, 100, 10, 1 };
volatile uint8_t stepsize = STEP_1k;
uint8_t prev_stepsize[] = { STEP_1k, STEP_500 }; //default stepsize for resp. SSB, CW

void process_encoder_tuning_step(int8_t steps)
{
  int32_t stepval = stepsizes[stepsize];
  if(rit){
    int32_t r = rit + steps * stepval;  // 32 bits: large steps do not fit in rit
    rit = max(-9999, min(9999, r));
  } else {
    freq += steps * stepval;
    freq = max(1, min(999999999, freq));
  }
  change = true;
}

void stepsize_showcursor()
{
  lcd.setCursor(stepsize+1, 1);  // display stepsize with cursor
  lcd.cursor();
}

void stepsize_change(int8_t val)
{
  stepsize += val;
  if(stepsize < STEP_1M) stepsize = STEP_10;
  if(stepsize > STEP_10) stepsize = STEP_1M;
  if(stepsize == STEP_10k || stepsize == STEP_500k) stepsize += val;
  stepsize_showcursor();
}

void powerDown()
{ // Reduces power from 110mA to 70mA (back-light on) or 30mA (back-light off), remaining current is probably opamp quiescent current
  lcd.setCursor(0, 1); lcd.print(F("Power-off 73 :-)")); lcd_blanks();

  MCUSR = ~(1<<WDRF);  // MSY be done before wdt_disable()
  wdt_disable();   // WDTON Fuse High bit need to be 1 (0xD1), if NOT it will override and set WDE=1; WDIE=0, meaning MCU will reset when watchdog timer is zero, and this seems to happen when wdt_disable() is called

  timer2_stop();
  timer1_stop();
  adc_stop();

  si5351.powerDown();

  delay(1500);

  // Disable external interrupts INT0, INT1, Pin Change
  PCICR = 0;
  PCMSK0 = 0;
  PCMSK1 = 0;
  PCMSK2 = 0;
  // Disable internal interrupts
  TIMSK0 = 0;
  TIMSK1 = 0;
  TIMSK2 = 0;
  WDTCSR = 0;
  // Enable BUTTON Pin Change interrupt
  *digitalPinToPCMSK(BUTTONS) |= (1<<digitalPinToPCMSKbit(BUTTONS));
  *digitalPinToPCICR(BUTTONS) |= (1<<digitalPinToPCICRbit(BUTTONS));

  // Power-down sub-systems
  PRR = 0xff;

  lcd.noDisplay();
  PORTD &= ~0x08; // disable backlight

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
  interrupts();
  sleep_bod_disable();
  sleep_cpu();  // go to sleep mode, wake-up by either INT0, INT1, Pin Change, TWI Addr Match, WDT, BOD
  sleep_disable();

  do { wdt_enable(WDTO_15MS); for(;;); } while(0);  // soft reset by trigger watchdog timeout
}

// Lists of labels are one string in flash, separated by '|'; this saves 300 bytes of RAM compared with arrays of strings
constexpr uint8_t _NL(const char* s){ return (*s) ? _NL(s + 1) + (*s == '|') : 1; }  // number of labels
void print_label(const char* s, uint8_t i)  // prints label i
{
  for(char c; (c = pgm_read_byte(s++)); ){
    if(c == '|'){ if(!i--) return; }
    else if(!i) lcd.print(c);
  }
}

void show_banner(){
  lcd.setCursor(0, 0);
#ifdef QCX
  lcd.print(F("QCX"));
  static constexpr char cap_label[] PROGMEM = "SSB|DSP|SDR";
  if(ssb_cap || dsp_cap){ lcd.print('-'); print_label(cap_label, dsp_cap); }
#else
  lcd.print(F("uSDX"));
#endif //QCX
  lcd.print('\x01'); lcd_blanks(); lcd_blanks();
}

constexpr char vfosel_label[] PROGMEM = "A|B";
constexpr char mode_label[] PROGMEM = "LSB|USB|CW |FM |AM ";

inline void display_vfo(int32_t f){
  lcd.setCursor(0, 1);
  lcd.print((rit) ? ' ' : ((vfosel%2)|((vfosel==SPLIT) & tx)) ? '\x07' : '\x06');  // RIT, VFO A/B

  int32_t scale=10e6;
  if(rit){
    f = rit;
    scale=1e3;  // RIT frequency
    lcd.print(F("RIT ")); lcd.print(rit < 0 ? '-' : '+');
  } else {
    if(f/scale == 0){ lcd.print(' '); scale/=10; }  // Initial space instead of zero
  }
  for(; scale!=1; f%=scale, scale/=10){
    lcd.print(abs(f/scale));
    if(scale == (int32_t)1e3 || scale == (int32_t)1e6) lcd.print(',');  // Thousands separator
  }

  lcd.print(' '); print_label(mode_label, mode); lcd.print(' ');
  lcd.setCursor(15, 1); lcd.print((vox) ? 'V' : 'R');
}

volatile uint8_t event;
volatile uint8_t prev_menumode = 0;
volatile int8_t menu = 0;  // current parameter id selected in menu

#define pgm_cache_item(addr, sz) byte _item[sz]; memcpy_P(_item, addr, sz);  // copy array item from PROGMEM to SRAM
#define get_version_id() ((VERSION[0]-'1') * 2048 + ((VERSION[2]-'0')*10 + (VERSION[3]-'0')) * 32 +  ((VERSION[4]) ? (VERSION[4] - 'a' + 1) : 0) * 1)  // converts VERSION string with (fixed) format "9.99z" into uint16_t (max. values shown here, z may be removed)

uint8_t eeprom_version;
#define EEPROM_OFFSET 0x150  // avoid collision with QCX settings, overwrites text settings though
int eeprom_addr;

// Support functions for parameter and menu handling
enum action_t { UPDATE, UPDATE_MENU, NEXT_MENU, LOAD, SAVE, SKIP, NEXT_CH };

// output menuid in x.y format
void printmenuid(uint8_t menuid){
  static const char seperator[] = {'.', ' '};
  uint8_t ids[] = {(uint8_t)(menuid >> 4), (uint8_t)(menuid & 0xF)};
  for(int i = 0; i < 2; i++){
    uint8_t id = ids[i];
    if(id >= 10){
      id -= 10;
      lcd.print('1');
    }
    lcd.print(char('0' + id));
    lcd.print(seperator[i]);
  }
}

void printlabel(uint8_t action, uint8_t menuid, const __FlashStringHelper* label){
  if(action == UPDATE_MENU){
    lcd.setCursor(0, 0);
    printmenuid(menuid);
    lcd.print(label); lcd_blanks(); lcd_blanks();
    lcd.setCursor(0, 1); // value on next line
    if(menumode >= 2) lcd.print('>');
  } else { // UPDATE (not in menu)
    lcd.setCursor(0, 1); lcd.print(label); lcd.print(F(": "));
  }
}

void actionCommon(uint8_t action, uint8_t *ptr, uint8_t size){
  switch(action){
    case LOAD:
      eeprom_read_block((void *)ptr, (const void *)eeprom_addr, size);
      break;
    case SAVE:
      eeprom_update_block((const void *)ptr, (void *)eeprom_addr, size);
      break;
    case SKIP:
      break;
  }
  eeprom_addr += size;
}

// changes a value with the encoder and displays it; returns the new value. One function for all types of values, this saves flash
int32_t paramUpdate(uint8_t action, int32_t value, uint8_t menuid, const __FlashStringHelper* label, const char* enumArray, int32_t _min, int32_t _max, bool continuous){
  value += encoder_val;
  encoder_val = 0;
  if(value < _min) value = (continuous) ? _max : _min;
  else if(value > _max) value = (continuous) ? _min : _max;

  lcd.noCursor();
  printlabel(action, menuid, label);  // print normal/menu label
  if(enumArray == NULL){  // print value
    if((_min < 0) && (value >= 0)) lcd.print('+');  // add + sign for positive values, in case negative values are supported
    lcd.print(value);
  } else {
    print_label(enumArray, value);
  }
  lcd_blanks(); lcd_blanks(); //lcd.setCursor(0, 1);
  return value;
}

template<typename T> inline void paramAction(uint8_t action, volatile T& value, uint8_t menuid, const __FlashStringHelper* label, const char* enumArray, int32_t _min, int32_t _max, bool continuous){
  if((action == UPDATE) || (action == UPDATE_MENU)) value = paramUpdate(action, value, menuid, label, enumArray, _min, _max, continuous);
  else actionCommon(action, (uint8_t *)&value, sizeof(value));
}

#ifdef MENU_STR
static uint8_t pos = 0;
void paramAction(uint8_t action, char* value, uint8_t menuid, const __FlashStringHelper* label, uint8_t size){
  const uint8_t _min = ' '; const uint8_t _max = 'Z';
  switch(action){
    case NEXT_CH:
      if(pos < size) pos++;  // allow to go to next character when string size allows and when current character is not string end
      action = UPDATE_MENU; //fall-through next case
    case UPDATE:
    case UPDATE_MENU:
      if(menumode != 3) pos = 0;
      if(menumode == 2) menumode = 3; // hack: for strings enter in edit mode
      if(((value[pos] + encoder_val) < _min) || ((value[pos] + encoder_val) == 0)) value[pos] = _min;
      else if((value[pos] + encoder_val) > _max) value[pos] = _max;
      else value[pos] = value[pos] + encoder_val;
      encoder_val = 0;

      printlabel(action, menuid, label);  // print normal/menu label
      for(int i = 0; i != 13; i++){ char ch = value[(pos / 8) * 8 + i]; if(ch) lcd.print(ch); else break; } // print value
      lcd.print('\x01');  // print terminator
      lcd_blanks();
      lcd.setCursor((pos % 8) + (menumode >= 2), 1); lcd.cursor();
      break;
    case SAVE:
      for(uint8_t i = size; i > 0; i--){
        if((value[i-1] == ' ') || (value[i-1] == 0)) value[i-1] = 0;  // remove trailing spaces
        else break; // stop once content found
      }
      //fall-through next case
    default:
      actionCommon(action, (uint8_t *)value, size);
      break;
  }
}
#endif //MENU_STR

static uint32_t save_event_time = 0;
static uint8_t vox_tx = 0;
static uint8_t vox_sample = 0;
static uint16_t vox_adc = 0;

static uint8_t pwm_min = 0;    // PWM value for which PA reaches its minimum: 29 when C31 installed;   0 when C31 removed;   0 for biasing BS170 directly
#ifdef QCX
static uint8_t pwm_max = 255;  // PWM value for which PA reaches its maximum: 96 when C31 installed; 255 when C31 removed;
#else
static uint8_t pwm_max = 128;  // PWM value for which PA reaches its maximum:                                              128 for biasing BS170 directly
#endif

constexpr char offon_label[] PROGMEM = "OFF|ON";
constexpr char pa_label[] PROGMEM = "OFF|1|2|3|CAL: PTT";
static uint8_t ssb_comp = 2;   // SSB speech compressor: 0 = off .. 6 = 12dB
static uint8_t pa_linear = 0;  // 1..3 = gentle..full correction with the PA curve measured by calibrate_pa(), 4 = measures at the next PTT
#if(F_MCU > 16000000)
constexpr char filt_label[] PROGMEM = "Full|3000|2400|1800|500|200|100|50";
#else
constexpr char filt_label[] PROGMEM = "Full|2400|2000|1500|500|200|100|50";
#endif
constexpr char band_label[] PROGMEM = "160m|80m|60m|40m|30m|20m|17m|15m|12m|11m|10m|6m";
constexpr char stepsize_label[] PROGMEM = "10M|1M|0.5M|100k|10k|1k|0.5k|100|10|1";
constexpr char att_label[] PROGMEM = "0dB|-13dB|-20dB|-33dB|-40dB|-53dB|-60dB|-73dB";
#ifdef CLOCK
constexpr char smode_label[] PROGMEM = "OFF|dBm|S|S-bar|wpm|Vss|time";
#else
#ifdef S_CUSTOM
constexpr char smode_label[] PROGMEM = "OFF|dBm|S|S-bar|wpm|Vss|Custom";
#else
#ifdef VSS_METER
constexpr char smode_label[] PROGMEM = "OFF|dBm|S|S-bar|wpm|Vss";
#else
constexpr char smode_label[] PROGMEM = "OFF|dBm|S|S-bar|wpm";
#endif
#endif
#endif
#ifdef SWR_METER
constexpr char swr_label[] PROGMEM = "OFF|FWD-SWR|FWD-REF|VFWD-VREF";
#endif
constexpr char cw_tone_label[] PROGMEM = "700|600";
#ifdef KEYER
constexpr char keyer_mode_label[] PROGMEM = "Iambic A|Iambic B|Straight";
#endif
constexpr char agc_label[] PROGMEM = "OFF|Fast|Slow";

#define _N(a) sizeof(a)/sizeof(a[0])

#define N_PARAMS 57  // number of (visible) parameters

#define N_ALL_PARAMS (N_PARAMS+5)  // number of parameters

enum params_t {_NULL, VOLUME, SQUELCH, MODE, FILTER, BAND, STEP, VFOSEL, RIT, AGC, NR, ATT, ATT2, SMETER, SWRMETER, CWDEC, CWTONE, CWOFF, SEMIQSK, KEY_WPM, KEY_MODE, KEY_PIN, KEY_TX, VOX, VOXGAIN, DRIVE, TXDELAY, MOX, REVERB, FMGAIN, ROGER, FMTREB, FMATT, AMCARR, RXTREB, TXTREB, ECHO_LEVEL, SSBCOMP, TXBASS, CWINTERVAL, CWMSG1, CWMSG2, CWMSG3, CWMSG4, CWMSG5, CWMSG6, PWM_MIN, PWM_MAX, SIFXTAL, IQ_ADJ, PA_LINEAR, CALIB, SR, CPULOAD, PARAM_A, PARAM_B, PARAM_C, BACKL, FREQA, FREQB, MODEA, MODEB, VERS, ALL=0xff};

// 8-bit parameter with values 0.._max; the shorter list of arguments saves flash
void param8(uint8_t action, volatile uint8_t& value, uint8_t menuid, const __FlashStringHelper* label, const char* enumArray, uint8_t _max)
{
  paramAction(action, value, menuid, label, enumArray, 0, _max, false);
}

// parameters stored at the end of the EEPROM, so that all other settings keep their position (no reset of settings)
void extraParam(uint8_t action, volatile uint8_t& value, uint8_t pos, uint8_t menuid, const __FlashStringHelper* label, const char* enumArray, uint8_t _max, uint8_t _default)
{
  uint8_t* p = (uint8_t*)E2END - pos;
  if(action == SAVE) eeprom_update_byte(p, value);
  else if(action == LOAD){ value = eeprom_read_byte(p); if(value > _max) value = _default; }
  else if(action != SKIP) paramAction(action, value, menuid, label, enumArray, 0, _max, false);
}

int8_t paramAction(uint8_t action, uint8_t id = ALL)  // list of parameters
{
  if((action == SAVE) || (action == LOAD)){
    eeprom_addr = EEPROM_OFFSET;
    for(uint8_t _id = 1; _id < id; _id++) paramAction(SKIP, _id);
  }
  if(id == ALL) for(id = 1; id != N_ALL_PARAMS+1; id++) paramAction(action, id);  // for all parameters

  switch(id){    // Visible parameters
    case VOLUME:  paramAction(action, volume, 0x11, F("Volume"), NULL, -1, 16, false); break;
    case SQUELCH: param8(action, squelch_level, 0x12, F("SQL Level"), NULL, 10); break;
    case MODE:    param8(action, mode, 0x13, F("Mode"), mode_label, _NL(mode_label) - 1); break;
    case FILTER:  param8(action, filt, 0x14, F("Filter BW"), filt_label, _NL(filt_label) - 1); break;
    case BAND:    param8(action, bandval, 0x15, F("Band"), band_label, _NL(band_label) - 1); break;
    case STEP:    param8(action, stepsize, 0x16, F("Tune Rate"), stepsize_label, _NL(stepsize_label) - 1); break;
    case VFOSEL:  param8(action, vfosel, 0x17, F("VFO Mode"), vfosel_label, _NL(vfosel_label) - 1); break;
#ifdef RIT_ENABLE
    case RIT:     paramAction(action, rit, 0x18, F("RIT"), offon_label, 0, 1, false); break;
#endif
#ifdef FAST_AGC
    case AGC:     param8(action, agc, 0x19, F("AGC"), agc_label, _NL(agc_label) - 1); break;
#else
    case AGC:     param8(action, agc, 0x19, F("AGC"), offon_label, 1); break;
#endif // FAST_AGC
    case NR:      param8(action, nr, 0x1A, F("NR"), NULL, 8); break;
    case ATT:     param8(action, att, 0x1B, F("ATT"), att_label, 7); break;
    case ATT2:    param8(action, att2, 0x1C, F("ATT2"), NULL, 16); break;
    case SMETER:  param8(action, smode, 0x1D, F("S-meter"), smode_label, _NL(smode_label) - 1); break;
#ifdef SWR_METER
    case SWRMETER:  param8(action, swrmeter, 0x1E, F("SWR Meter"), swr_label, _NL(swr_label) - 1); break;
#endif
#ifdef CW_DECODER
    case CWDEC:   param8(action, cwdec, 0x21, F("CW Decoder"), offon_label, 1); break;
#endif
#ifdef QCX
    case CWOFF:   paramAction(action, cw_offset, 0x23, F("CW Offset"), NULL, 300, 2000, false); break;
#endif
#ifdef SEMI_QSK
    case SEMIQSK: param8(action, semi_qsk,  0x24, F("Semi QSK"), offon_label, 1); break;
#endif
#if defined(KEYER) || defined(CW_MESSAGE)
    case KEY_WPM:  paramAction(action, keyer_speed, 0x25, F("Keyer Speed"), NULL, 1, 60, false); break;
#endif
#ifdef KEYER
    case KEY_MODE: param8(action, keyer_mode,  0x26, F("Keyer Mode"), keyer_mode_label, 2); break;
    case KEY_PIN:  param8(action, keyer_swap,  0x27, F("Keyer Swap"), offon_label, 1); break;
#endif
    case KEY_TX:   param8(action, practice,    0x28, F("Practice"), offon_label, 1); break;
#ifdef VOX_ENABLE
    case VOX:     param8(action, vox,        0x31, F("VOX"), offon_label, 1); break;
    case VOXGAIN: param8(action, vox_thresh, 0x32, F("Noise Gate"), NULL, 255); break;
#endif
    case DRIVE:   param8(action, drive,   0x33, F("TX Drive"), NULL, 8); break;
#ifdef TX_DELAY
    case TXDELAY: paramAction(action, txdelay, 0x34, F("TX Delay"), NULL, 0, 255, false); break;
#endif
#ifdef MOX_ENABLE
    case MOX:     paramAction(action, mox, 0x35, F("MOX"), NULL, 0, 2, false); break;
#endif
#ifdef TX_REVERB
    case REVERB:  extraParam(action, reverb, 0, 0x36, F("Reverb"), NULL, 15, 0); break;
#endif
    case FMGAIN:  extraParam(action, fm_gain, 1, 0x37, F("FM Mic Gain"), NULL, 8, 3); break;
#ifdef ROGER_BEEP
    case ROGER:   extraParam(action, roger, 2, 0x38, F("Roger Beep"), offon_label, 1, 0); break;
#endif
    case FMTREB:  extraParam(action, fm_treble, 3, 0x39, F("FM RX Treble"), NULL, 7, 4); break;
#ifdef FM_AUTO_ATT
    case FMATT:   extraParam(action, fm_autoatt, 4, 0x3A, F("FM Auto ATT"), offon_label, 1, 1); break;
#endif
    case AMCARR:  extraParam(action, am_carrier, 5, 0x3B, F("AM Carrier"), NULL, 15, 8); break;
    case RXTREB:  extraParam(action, rx_treble, 6, 0x3C, F("SSB/AM Treble"), NULL, 7, 4); break;
    case TXTREB:  extraParam(action, tx_treble, 7, 0x3D, F("TX Treble"), NULL, 7, 4); break;
#ifdef TX_REVERB
    case ECHO_LEVEL: extraParam(action, echo, 12, 0x3E, F("Echo"), NULL, 15, 0); break;
#endif
    case SSBCOMP: extraParam(action, ssb_comp, 13, 0x34, F("SSB Comp"), NULL, 6, 2); break;
    case TXBASS:  extraParam(action, tx_bass, 14, 0x35, F("TX Bass"), NULL, 7, 3); break;
#ifdef CW_MESSAGE
    case CWINTERVAL: paramAction(action, cw_msg_interval, 0x41, F("CQ Interval"), NULL, 0, 60, false); break;
    case CWMSG1:    paramAction(action, cw_msg[0],   0x42, F("CQ Message"), sizeof(cw_msg)); break;
#ifdef CW_MESSAGE_EXT
    case CWMSG2:    paramAction(action, cw_msg[1],   0x43, F("CW Message 2"), sizeof(cw_msg)); break;
    case CWMSG3:    paramAction(action, cw_msg[2],   0x44, F("CW Message 3"), sizeof(cw_msg)); break;
    case CWMSG4:    paramAction(action, cw_msg[3],   0x45, F("CW Message 4"), sizeof(cw_msg)); break;
    case CWMSG5:    paramAction(action, cw_msg[4],   0x46, F("CW Message 5"), sizeof(cw_msg)); break;
    case CWMSG6:    paramAction(action, cw_msg[5],   0x47, F("CW Message 6"), sizeof(cw_msg)); break;
#endif
#endif
    case PWM_MIN: param8(action, pwm_min, 0x81, F("PA Bias min"), NULL, (pwm_max) ? pwm_max - 1 : 0); break;
    case PWM_MAX: paramAction(action, pwm_max, 0x82, F("PA Bias max"), NULL, pwm_min, 255, false); break;
    case SIFXTAL: paramAction(action, si5351.fxtal, 0x83, F("Ref freq"), NULL, 14000000, 28000000, false); break;
    case IQ_ADJ:  param8(action, rx_ph_q, 0x84, F("IQ Phase"), NULL, 180); break;
    case PA_LINEAR: extraParam(action, pa_linear, 15, 0x85, F("PA Linear"), pa_label, 4, 0); break;
#ifdef CAL_IQ
    case CALIB:   if(dsp_cap != SDR) paramAction(action, cal_iq_dummy, 0x85, F("IQ Test/Cal."), NULL, 0, 0, false); break;
#endif
#ifdef DEBUG
    case SR:      paramAction(action, sr, 0x91, F("Sample rate"), NULL, INT32_MIN, INT32_MAX, false); break;
    case CPULOAD: paramAction(action, cpu_load, 0x92, F("CPU load %"), NULL, INT32_MIN, INT32_MAX, false); break;
    case PARAM_A: paramAction(action, param_a, 0x93, F("Param A"), NULL, 0, UINT16_MAX, false); break;
    case PARAM_B: paramAction(action, param_b, 0x94, F("Param B"), NULL, INT16_MIN, INT16_MAX, false); break;
    case PARAM_C: paramAction(action, param_c, 0x95, F("Param C"), NULL, INT16_MIN, INT16_MAX, false); break;
#endif
    case BACKL:   param8(action, backlight, 0xA1, F("Backlight"), offon_label, 1); break;   // workaround for varying N_PARAM and not being able to overflowing default cases properly
    // Invisible parameters
    case FREQA:   paramAction(action, vfo[VFOA], 0, NULL, NULL, 0, 0, false); break;
    case FREQB:   paramAction(action, vfo[VFOB], 0, NULL, NULL, 0, 0, false); break;
    case MODEA:   param8(action, vfomode[VFOA], 0, NULL, NULL, 0); break;
    case MODEB:   param8(action, vfomode[VFOB], 0, NULL, NULL, 0); break;
    case VERS:    param8(action, eeprom_version, 0, NULL, NULL, 0); break;

    // Non-parameters
    case _NULL:   menumode = 0; show_banner(); change = true; break;
    default:      if((action == NEXT_MENU) && (id != N_PARAMS)) id = paramAction(action, max(1 /*0*/, min(N_PARAMS, id + ((encoder_val > 0) ? 1 : -1))) ); break;  // keep iterating util menu item found
  }
  return id;
}
