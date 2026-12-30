// Push buttons: detection of clicks, long pushes and push-and-turn, and the action for each of them
#pragma once

enum event_t { BL=0x10, BR=0x20, BE=0x30, SC=0x01, DC=0x02, PL=0x04, PLC=0x05, PT=0x0C }; // button-left, button-right and button-encoder; single-click, double-click, push-long, push-and-turn

void select_next_mode()  // LSB -> USB -> CW
{
  int8_t prev_mode = mode;
  change = true;
  if(rit){ rit = 0; stepsize = prev_stepsize[mode == CW]; return; }  // first press only leaves RIT
  mode += 1;
  if(mode > CW) mode = LSB;  // skip all other modes (only LSB, USB, CW)
  if(mode == CW) { nr  = 0; }
  prev_stepsize[prev_mode == CW] = stepsize; stepsize = prev_stepsize[mode == CW]; // backup stepsize setting for previous mode, restore previous stepsize setting for current selected mode; filter settings captured for either CQ or other modes.
  prev_filt[prev_mode == CW] = filt; filt = prev_filt[mode == CW];  // backup filter setting for previous mode, restore previous filter setting for current selected mode; filter settings captured for either CQ or other modes.
  save_vfo_mode();
  paramAction(SAVE, MODE);
  paramAction(SAVE, FILTER);
#ifdef CW_DECODER
  if((prev_mode == CW) && (cwdec)) show_banner();
#endif
}

void select_next_filter()
{
  filt++;
  _init = true;
  if(mode == CW && filt > N_FILT) filt = 4;
  if(mode == CW && filt == 4) stepsize = STEP_500; // reset stepsize for 500Hz filter
  if(mode == CW && (filt == 5 || filt == 6) && stepsize < STEP_100) stepsize = STEP_100; // for CW BW 200, 100      -> step = 100 Hz
  if(mode == CW && filt == 7 && stepsize < STEP_10) stepsize = STEP_10;                  // for CW BW 50 -> step = 10 Hz
  if(mode != CW && filt > 3) filt = 0;
  encoder_val = 0;
  paramAction(UPDATE, FILTER);
  paramAction(SAVE, FILTER);
  wdt_reset(); delay(1500); wdt_reset();
  change = true; // refresh display
}

#ifndef ONEBUTTON
void adjust_volume()  // push-and-turn
{
  for(; _digitalRead(BUTTONS);){ // process encoder changes until released
    wdt_reset();
    if(encoder_val){
      paramAction(UPDATE, VOLUME);
      if(volume < 0){ volume = 10; paramAction(SAVE, VOLUME); powerDown(); }  // powerDown when volume < 0
      paramAction(SAVE, VOLUME);
    }
  }
  change = true; // refresh display
}
#endif

void read_button_event()  // called while a button is pressed; result in event
{
  if(!((event & PL) || (event & PLC))){  // hack: if there was long-push before, then fast forward
    uint16_t v = analogSafeRead(BUTTONS);
#ifdef CAT_EXT
    if(cat_key){ v = (cat_key&0x04) ? 512 : (cat_key&0x01) ? 870 : (cat_key&0x02) ? 1024 : 0; }  // override analog value exercised by BUTTONS press
#endif //CAT_EXT
    event = SC;
    int32_t t0 = millis();
    for(; inv ^ _digitalRead(BUTTONS);){ // until released or long-press
      if((millis() - t0) > 300){ event = PL; break; }
      wdt_reset();
    }
    delay(10); //debounce
    for(; (event != PL) && ((millis() - t0) < 500);){ // until 2nd press or timeout
      if(inv ^ _digitalRead(BUTTONS)){ event = DC; break; }
      wdt_reset();
    }
    for(; inv ^ _digitalRead(BUTTONS);){ // until released, or encoder is turned while longpress
      if(encoder_val && event == PL){ event = PT; break; }
#ifdef ONEBUTTON
      if(event == PL) break;  // do not lock on longpress, so that L and R buttons can be used for tuning
#endif
      wdt_reset();
    }  // Max. voltages at ADC3 for buttons L,R,E: 3.76V;4.55V;5V, thresholds are in center
    event |= (v < (uint16_t)(4.2 * 1024.0 / 5.0)) ? BL : (v < (uint16_t)(4.9 * 1024.0 / 5.0)) ? BR : BE; // determine which button pressed based on threshold levels
  } else {  // hack: fast forward handling
    event = (event&0xf0) | ((encoder_val) ? PT : PLC/*PL*/);  // only alternate between push-long/turn when applicable
  }
}

void handle_button_event()
{
  switch(event){
#ifndef ONEBUTTON
    case BL|PL:  // Called when menu button pressed
    case BL|PLC: // or kept pressed
      menumode = 2;
      break;
    case BL|PT:
      menumode = 1;
      break;
    case BL|SC:
#ifdef CW_MESSAGE
      if((menumode == 1) && (menu >= CWMSG1) && (menu <= CWMSG6)){
        cw_msg_event = millis();
        cw_msg_id = menu - CWMSG1;
        menumode = 0;
        break;
      }
#endif //CW_MESSAGE
      int8_t _menumode;
      if(menumode == 0){ _menumode = 1; if(menu == 0) menu = 1; }  // short left-click while in default screen: enter menu mode
      if(menumode == 1){ _menumode = 2; }                          // short left-click while in menu: enter value selection screen
      if(menumode >= 2){ _menumode = 0; paramAction(SAVE, menu); } // short left-click while in value selection screen: save, and return to default screen
      menumode = _menumode;
      break;
    case BL|DC:
      break;
    case BR|SC:
      if(!menumode){
        select_next_mode();
      } else {
        if(menumode == 1){ menumode = 0; }  // short right-click while in menu: enter value selection screen
        if(menumode >= 2){ menumode = 1; change = true; paramAction(SAVE, menu); } // short right-click while in value selection screen: save, and return to menu screen
      }
      break;
    case BR|DC:
      select_next_filter();
      break;
    case BR|PL:
#ifdef RIT_ENABLE
      rit = !rit;
      stepsize = (rit) ?  STEP_10 : prev_stepsize[mode == CW];
      if(!rit){  // after RIT comes VFO A/B swap
#else
      {
#endif //RIT_ENABLE
        vfosel = !vfosel;
        recall_vfo();
      }
      change = true;
      break;
    case BE|SC:
      if(!menumode){
        stepsize_change(+1);
      } else {
        int8_t _menumode;
        if(menumode == 1){ _menumode = 2; }  // short encoder-click while in menu: enter value selection screen
        if(menumode == 2){ _menumode = 1; change = true; paramAction(SAVE, menu); } // short encoder-click while in value selection screen: save, and return to menu screen
#ifdef MENU_STR
        if(menumode == 3){ _menumode = 3; paramAction(NEXT_CH, menu); } // short encoder-click while in string edit mode: change position to next character
#endif
        menumode = _menumode;
      }
      break;
    case BE|DC:
      bandval++;
      if(bandval >= (N_BANDS-1)) bandval = 1;  // excludes 6m, 160m
      stepsize = STEP_1k;
      change = true;
      break;
    case BE|PL: stepsize_change(-1); break;
    case BE|PT:
      adjust_volume();
      break;
#else //ONEBUTTON
    case BE|SC:
      int8_t _menumode;
      if(menumode == 0){ _menumode = 1; if(menu == 0) menu = 1; }  // short enc-click while in default screen: enter menu mode
      if(menumode == 1){ _menumode = 2; }                          // short enc-click while in menu: enter value selection screen
      if(menumode == 2){ _menumode = 0; paramAction(SAVE, menu); } // short enc-click while in value selection screen: save, and return to default screen
#ifdef MENU_STR
      if(menumode == 3){ _menumode = 3; paramAction(NEXT_CH, menu); } // short encoder-click while in string edit mode: change position to next character
#endif
      menumode = _menumode;
      break;
    case BE|DC:
      if(!menumode){
        select_next_mode();
      } else {
        if(menumode == 1){ menumode = 0; }  // short right-click while in menu: enter value selection screen
        if(menumode >= 2){ menumode = 1; change = true; paramAction(SAVE, menu); } // short right-click while in value selection screen: save, and return to menu screen
      }
      break;
    case BE|PL:
      stepsize += 1;
      if(stepsize < STEP_1k) stepsize = STEP_10;
      if(stepsize > STEP_10) stepsize = STEP_1k;
      stepsize_showcursor();
      break;
    case BE|PLC: // or kept pressed
      menumode = 2;
      break;
    case BE|PT:
      menumode = 1;
      break;
    case BL|SC:
    case BL|DC:
    case BL|PL:
    case BL|PLC:
      encoder_val++;
      break;
    case BR|SC:
    case BR|DC:
    case BR|PL:
    case BR|PLC:
      encoder_val--;
      break;
#endif //ONEBUTTON
  }
}

void buttons_poll()
{
  if(inv ^ _digitalRead(BUTTONS)){  // Left-/Right-/Rotary-button
    read_button_event();
    handle_button_event();
  } else event = 0;  // no button pressed: reset event
}
