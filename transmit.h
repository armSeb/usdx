// Ways to key the transmitter: VOX, CW paddle (iambic keyer) and PTT / straight key
#pragma once

#ifdef VOX_ENABLE
void vox_poll()  // takes mic samples and feeds the ssb processing function to derive the amplitude; the result (threshold crossed or not) is in tx
{
  if(!(vox && ((mode == LSB) || (mode == USB)))) return;
  if(!vox_tx){ // VOX not active
    vox_adc += analogSampleMic();
    if(vox_sample++ == 16){  // take N sample, then process
      ssb((int16_t)(vox_adc / 4) - 2048);   // sampling mic
      vox_sample = 0;
      vox_adc = 0;
    }
    if(tx){  // TX triggered by audio -> TX
      vox_tx = 1;
      switch_rxtx(255);
    }
  } else if(!tx){  // VOX activated, no audio detected -> RX
    switch_rxtx(0);
    vox_tx = 0;
    delay(32); //delay(10);
  }
}
#endif //VOX_ENABLE

#ifdef KEYER
void keyer_poll()  // Iambic keyer A and B: state machine, timed with millis()
{
  switch(keyerState){ // Basic Iambic Keyer, keyerControl contains processing flags and keyer mode bits, Supports Iambic A and B, State machine based, uses calls to millis() for timing.
  case IDLE: // Wait for direct or latched paddle press
      if((_digitalRead(DAH) == LOW) ||
          (_digitalRead(DIT) == LOW) ||
          (keyerControl & 0x03))
      {
#ifdef CW_MESSAGE
          cw_msg_event = 0;  // clear cw message event
#endif //CW_MESSAGE
          update_PaddleLatch();
          keyerState = CHK_DIT;
      }
      break;
  case CHK_DIT: // See if the dit paddle was pressed
      if(keyerControl & DIT_L) {
          keyerControl |= DIT_PROC;
          ktimer = ditTime;
          keyerState = KEYED_PREP;
      } else {
          keyerState = CHK_DAH;
      }
      break;
  case CHK_DAH: // See if dah paddle was pressed
      if(keyerControl & DAH_L) {
          ktimer = ditTime*3;
          keyerState = KEYED_PREP;
      } else {
          keyerState = IDLE;
      }
      break;
  case KEYED_PREP: // Assert key down, start timing, state shared for dit or dah
      Key_state = HIGH;
      switch_rxtx(Key_state);
      ktimer += millis();                 // set ktimer to interval end time
      keyerControl &= ~(DIT_L + DAH_L);   // clear both paddle latch bits
      keyerState = KEYED;                 // next state
      break;
  case KEYED: // Wait for timer to expire
      if(millis() > ktimer) {            // are we at end of key down ?
          Key_state = LOW;
          switch_rxtx(Key_state);
          ktimer = millis() + ditTime;    // inter-element time
          keyerState = INTER_ELEMENT;     // next state
      } else if(keyerControl & IAMBICB) {
          update_PaddleLatch();           // early paddle latch in Iambic B mode
      }
      break;
  case INTER_ELEMENT:
      // Insert time between dits/dahs
      update_PaddleLatch();               // latch paddle state
      if(millis() > ktimer) {            // are we at end of inter-space ?
          if(keyerControl & DIT_PROC) {             // was it a dit or dah ?
              keyerControl &= ~(DIT_L + DIT_PROC);   // clear two bits
              keyerState = CHK_DAH;                  // dit done, check for dah
          } else {
              keyerControl &= ~(DAH_L);              // clear dah latch
              keyerState = IDLE;                     // go idle
          }
      }
      break;
  }
}
#endif //KEYER

#ifdef TX_ENABLE
void ptt_poll()  // transmits as long as PTT (or the straight key) is pressed
{
  uint8_t pin = ((mode == CW) && (keyer_swap)) ? DAH : DIT;
  if(vox_tx || _digitalRead(pin)) return;  // not pressed; ignored when VOX is active (prevents RFI feedback through EMI on DIT or DAH line)
#ifdef CW_MESSAGE
  cw_msg_event = 0;  // clear cw message event
#endif //CW_MESSAGE
#ifdef SWR_METER
  if(pa_linear == 2){ calibrate_pa(); return; }
  stimer = millis() + 300;  // the SWR measurement takes 40ms: not during CW elements, these would get longer
#endif
  switch_rxtx((mode <= USB) ? 2 : 1);  // SSB: 2 lets the noise gate switch the carrier off at the first sample without voice
  do {
    wdt_reset();
    delay((mode == CW) ? 10 : 100);  // keep the tx keyed for a while before sensing (helps against RFI issues on DAH/DAH line)
#ifdef SWR_METER
    if(swrmeter > 0 && mode == CW && millis() >= stimer) { readSWR(); stimer = millis() + 500; }
#endif
    if(inv ^ _digitalRead(BUTTONS)) break;  // break if button is pressed (to prevent potential lock-up)
  } while(!_digitalRead(pin)); // until released
  // PTT released
#ifdef ROGER_BEEP
  if(roger && (mode != CW)){ beep = 1; delay(90); beep = 2; delay(110); beep = 0; }
#endif

  switch_rxtx(0);
}
#endif //TX_ENABLE
