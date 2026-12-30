// Transmitter DSP: SSB, AM, FM, CW, reverb and roger beep
#pragma once

#ifdef DEBUG
static uint32_t sr = 0;
static uint32_t cpu_load = 0;
volatile uint16_t param_a = 0;  // registers for debugging, testing and experimental purposes
volatile int16_t param_b = 0;
volatile int16_t param_c = 0;
#endif

enum dsp_cap_t { ANALOG, DSP, SDR };
#ifdef QCX
uint8_t dsp_cap = 0;
uint8_t ssb_cap = 0;
#else
 // force SSB and SDR capability
const uint8_t ssb_cap = 1;
const uint8_t dsp_cap = SDR;
#endif

enum mode_t { LSB, USB, CW, FM, AM };
volatile uint8_t mode = USB;
volatile uint16_t numSamples = 0;

volatile uint8_t tx = 0;
volatile uint8_t filt = 0;

inline void _vox(bool trigger)
{
  if(trigger){
    tx = (tx) ? 254 : 255; // hangtime = 255 / 4402 = 58ms (the time that TX at least stays on when not triggered again). tx == 255 when triggered first, 254 follows for subsequent triggers, until tx is off.
  } else {
    if(tx) tx--;
  }
}

// The faster the microphone is sampled, the less high notes fold back as false ("metallic") tones. SSB is limited by the CPU (about 85% load).
#define F_SAMP_TX_CW 4800   // sidetone only
#define F_SAMP_TX_FM 7800   // FM and AM: 7812Hz in practice
#define F_SAMP_TX 6000 //4810 //4805 // 4402 // (Design) ADC sample-rate; is best a multiple of _UA and fits exactly in OCR2A = ((F_CPU / 64) / F_SAMP_TX) - 1 , should not exceed CPU utilization
#if(F_MCU != 20000000)
const int16_t _F_SAMP_TX = (F_MCU * (int64_t)F_SAMP_TX / 20000000);  // Actual ADC sample-rate; used for phase calculations
#else
#define _F_SAMP_TX  F_SAMP_TX
#endif
#define _UA  600 //=(_FSAMP_TX)/10 //(_F_SAMP_TX)      //360  // unit angle; integer representation of one full circle turn or 2pi radials or 360 degrees, should be a integer divider of F_SAMP_TX and maximized to have higest precision
#define MAX_DP  ((filt == 0) ? _UA : (filt == 3) ? _UA/4 : _UA/2)     //(_UA/2) // the occupied SSB bandwidth can be further reduced by restricting the maximum phase change (set MAX_DP to _UA/2).
#define CARRIER_COMPLETELY_OFF_ON_LOW  1    // disable oscillator on low amplitudes, to prevent potential unwanted biasing/leakage through PA circuit

#define magn(i, q) (abs(i) > abs(q) ? abs(i) + abs(q) / 4 : abs(q) + abs(i) / 4) // approximation of: magnitude = sqrt(i*i + q*q); error 0.95dB

uint8_t lut[256];
volatile uint8_t amp;
volatile uint8_t vox_thresh = (1 << 2);
volatile uint8_t drive = 2;   // hmm.. drive>2 impacts cpu load..why?

inline int16_t ssb(int16_t in)
{
  static int16_t dc, z1;

  int16_t i, q;
  uint8_t j;
  static int16_t v[16];
  #define _SH(k) v[k] = v[k + 1];
  _SH(0) _SH(1) _SH(2) _SH(3) _SH(4) _SH(5) _SH(6) _SH(7) _SH(8) _SH(9) _SH(10) _SH(11) _SH(12) _SH(13) _SH(14)  // unrolled to save CPU time
  int16_t ac = in * 2;             //   6dB gain (justified since lpf/hpf is losing -3dB)
  ac = ac + z1;                    // lpf
  z1 = (in - (2) * z1) / (2 + 1);  // lpf: notch at Fs/2 (alias rejecting)
  dc = (ac + (2) * dc) / (2 + 1);  // hpf: slow average
  v[15] = (ac - dc);               // hpf (dc decoupling)
  i = v[7] * 2;  // 6dB gain for i, q  (to prevent quanitization issues in hilbert transformer and phase calculation, corrected for magnitude calc)
  { int16_t c = v[4] - v[10], d = v[6] - v[8];  // same Hilbert transform as below, re-arranged to prevent overflow
  q = (((v[0] - v[14]) + (v[2] - v[12]) * 4) >> 5) + ((c + d) >> 2) + ((c * 5) >> 6) + d; }
  uint16_t ph = 0;  // 65536 = 360 degrees
  { int16_t x = i, y = q;
    if(x < 0){ x = -x; y = -y; ph = 32768; }
    if((x < 1024) && (abs(y) < 1024)){ x <<= 3; y <<= 3; j = 3; } else { x <<= 1; y <<= 1; j = 1; }  // more resolution
    #define _ROT(k, a)  { int16_t t = x; if(y >= 0){ x += y >> k; y -= t >> k; ph += a; } else { x -= y >> k; y += t >> k; ph -= a; } }
    _ROT(0, 8192); _ROT(1, 4836); _ROT(2, 2555); _ROT(3, 1297); _ROT(4, 651); _ROT(5, 326); _ROT(6, 163);
    i = (j == 3) ? x >> 3 : x >> 1; }
  uint16_t _amp = (i >> 2) + (i >> 4);  // compensates CORDIC gain (1.647) and -6dB gain (correction)

#ifdef CARRIER_COMPLETELY_OFF_ON_LOW
  _vox(_amp > vox_thresh);
#else
  if(vox) _vox(_amp > vox_thresh);
#endif

  static uint8_t alc = 255;   // gain = alc / 256; can only reduce the gain set by TX Drive, so does not raise background noise
  static uint8_t alc_cnt;
  if(drive < 8){
    _amp = min(_amp, 0xffffU >> drive) << drive;  // prevents overflow
    _amp = ((uint32_t)_amp * alc) >> 8;
    if(_amp > ALC_LEVEL){ if(alc > 8) alc -= (alc >> 3) + 1; alc_cnt = 0; }       // fast attack
    else if(++alc_cnt == 60){ alc_cnt = 0; if(alc < 255) alc += (alc >> 5) + 1; if(alc < 8) alc = 255; }  // slow decay
  }
  _amp = ((_amp > 255) || (drive == 8)) ? 255 : _amp; // clip or when drive=8 use max output
  amp = (tx) ? lut[_amp] : 0;

  static int16_t prev_phase;
  int16_t phase = ((uint32_t)ph * _UA) >> 16;  // 0.._UA-1

  int16_t dp = phase - prev_phase;  // phase difference and restriction
  prev_phase = phase;
  if(dp >= _UA) dp -= _UA;

  if(dp < TX_NEG_DP) dp = dp + _UA; // make negative phase shifts positive: prevents negative frequencies and will reduce spurs on other sideband

  if(dp > MAX_DP){ // dp should be less than half unit-angle in order to keep frequencies below F_SAMP_TX/2
    prev_phase = phase - (dp - MAX_DP);  // substract restdp
    dp = MAX_DP;
  }
  if(mode == USB)
    return dp * ( _F_SAMP_TX / _UA); // calculate frequency-difference based on phase-difference
  else
    return dp * (-_F_SAMP_TX / _UA);
}

#define MIC_ATTEN  0  // 0*6dB attenuation (note that the LSB bits are quite noisy)
volatile int8_t mox = 0;
volatile int8_t volume = 12;
bool squelch_open = true;

// This is the ADC ISR, issued with sample-rate via timer1 compb interrupt.
// It performs in real-time the ADC sampling, calculation of SSB phase-differences, calculation of SI5351 frequency registers and send the registers to SI5351 over I2C.
static int16_t _adc;

#ifdef TX_REVERB
volatile uint8_t reverb = 0;           // 0 = off, 1..4 = reverb level
#define REV_N1 145                     // two comb filters with different delays (37ms, 29ms in FM and AM; 48ms, 38ms in SSB)
#define REV_N2 113
static int8_t rev1[REV_N1], rev2[REV_N2];
inline int8_t rev_comb(int8_t* p, int16_t x)  // returns delayed sample, stores input + 5/8 of the delayed sample
{
  int8_t c = *p;
  x += c * 5 / 8;                      // division rounds to zero, so that the tail always fades out
  *p = min(max(x, -127), 127);
  return c;
}
inline int16_t mic_reverb(int16_t in)  // in: sum of 4 ADC samples (0..4092)
{
  if(!reverb) return in;
  static int16_t dc, x1, wet, wet1; static uint8_t n1, n2; static bool odd;
  odd = !odd;
  if(odd){                             // the echo runs at half the sample-rate, this saves RAM and CPU time
    x1 = in; wet1 = wet;
  } else {
    int16_t x = ((in + x1) >> 1) - 2048 - (dc >> 4); dc += x;  // high-pass
    x >>= 2;
    wet = rev_comb(&rev1[n1], x) - rev_comb(&rev2[n2], x);
    if(++n1 == REV_N1) n1 = 0;
    if(++n2 == REV_N2) n2 = 0;
    wet1 = (wet1 + wet) >> 1;          // interpolate
  }
  in += (wet1 * reverb) >> 1;
  return min(max(in, 0), 4092);
}
#else
#define mic_reverb(x)  (x)
#endif //TX_REVERB

volatile uint8_t roger = 0;            // roger beep enabled
volatile uint8_t beep = 0;             // 0 = microphone, 1 = 800Hz, 2 = 1200Hz
int8_t beep_sample()
{
  static int8_t p;                     // phase, 256 = 360 degrees
  uint8_t d = (mode >= FM) ? 256L * 800 / F_SAMP_TX_FM : 256L * 800 / F_SAMP_TX;
  p += (beep == 1) ? d : d + (d >> 1);
  return (p * (128 - abs(p))) / 41;    // sine wave approximation, amplitude 100
}
inline int16_t mic_fx(int16_t in)
{
#ifdef ROGER_BEEP
  if(beep) return 2048 + beep_sample() * 4;
#endif
  return mic_reverb(in);
}

void dsp_tx()
{ // jitter dependent things first
  int16_t adc;                         // current ADC sample 10-bits analog input, NOTE: first ADCL, then ADCH
  adc = ADC;
  ADCSRA |= (1 << ADSC);
  si5351.SendPLLRegisterBulk();       // submit frequency registers to SI5351 over 731kbit/s I2C (transfer takes 64/731 = 88us, then PLL-loopfilter probably needs 50us to stabalize)
  OCR1BL = amp;                      // submit amplitude to PWM register (takes about 1/32125 = 31us+/-31us to propagate) -> amplitude-phase-alignment error is about 30-50us
  adc += ADC;
ADCSRA |= (1 << ADSC);  // causes RFI on QCX-SSB units (not on units with direct biasing); ENABLE this line when using direct biasing!!
  int16_t df = ssb(_adc >> MIC_ATTEN); // convert analog input into phase-shifts (carrier out by periodic frequency shifts)
  adc += ADC;
  ADCSRA |= (1 << ADSC);
  si5351.freq_calc_fast(df);           // calculate SI5351 registers based on frequency shift and carrier frequency
  adc += ADC;
  ADCSRA |= (1 << ADSC);
#define AF_BIAS   32
  _adc = (mic_fx(adc)/4 - (512 - AF_BIAS));        // now make sure that we keep a postive bias offset (to prevent the phase swapping 180 degrees and potentially causing negative feedback (RFI)

#ifdef CARRIER_COMPLETELY_OFF_ON_LOW
  if(tx == 1){ OCR1BL = 0; si5351.SendRegister(SI_CLK_OE, TX0RX0); }   // disable carrier
  if(tx == 255){ si5351.SendRegister(SI_CLK_OE, TX1RX0); } // enable carrier
#endif

#ifdef MOX_ENABLE
  if(!mox) return;
  OCR1AL = (adc << (mox-1)) + 128;  // TX audio monitoring
#endif
}

volatile uint32_t cw_offset;
volatile uint8_t cw_tone = 1;
const uint32_t tones[] = { F_MCU * 700ULL / 20000000, F_MCU * 600ULL / 20000000, F_MCU * 700ULL / 20000000};

volatile int8_t p_sin = 0;     // initialized with A*sin(0) = 0
volatile int8_t n_cos = 448/4; // initialized with A*cos(t) = A
inline void process_minsky() // Minsky circle sample [source: https://www.cl.cam.ac.uk/~am21/hakmemc.html, ITEM 149]: p_sin+=n_cos*2*PI*f/fs; n_cos-=p_sin*2*PI*f/fs;
{
  int8_t alpha127 = tones[cw_tone]/*cw_offset*/ * 798 / (F_MCU / 1000 * F_SAMP_TX_CW / 20000);  // alpha = f_tone * 2 * pi / fs
  p_sin += alpha127 * n_cos / 127;
  n_cos -= alpha127 * p_sin / 127;
}

// CW Key-click shaping, ramping up/down amplitude with sample-interval of 60us. Tnx: Yves HB9EWY https://groups.io/g/ucx/message/5107
const uint8_t ramp[] PROGMEM = { 255, 254, 252, 249, 245, 239, 233, 226, 217, 208, 198, 187, 176, 164, 152, 139, 127, 115, 102, 90, 78, 67, 56, 46, 37, 28, 21, 15, 9, 5, 2 }; // raised-cosine(i) = 255 * sq(cos(HALF_PI * i/32))

void dummy()
{
}

void dsp_tx_cw()
{ // jitter dependent things first
#ifdef KEY_CLICK
  if(OCR1BL < lut[255]) { //check if already ramped up: ramp up of amplitude
     for(uint16_t i = 31; i != 0; i--) {   // soft rising slope against key-clicks
        OCR1BL = lut[pgm_read_byte_near(&ramp[i-1])];
        delayMicroseconds(60);
     }
  }
#endif // KEY_CLICK
  OCR1BL = lut[255];

  process_minsky();
  OCR1AL = (p_sin >> (16 - volume)) + 128;
}

void dsp_tx_am()
{ // jitter dependent things first
  ADCSRA |= (1 << ADSC);    // start next ADC conversion (trigger ADC interrupt if ADIE flag is set)
  OCR1BL = amp;                        // submit amplitude to PWM register (actually this is done in advance (about 140us) of phase-change, so that phase-delays in key-shaping circuit filter can settle)
  int16_t adc = mic_fx(ADC * 4) / 4 - 512; // current ADC sample 10-bits analog input, NOTE: first ADCL, then ADCH
  int16_t in = (adc >> MIC_ATTEN);
  in = in << (drive-4);
  #define AM_BASE 32
  in=max(0, min(255, (in + AM_BASE)));
  amp=in;// lut[in];
}

volatile uint8_t fm_gain = 3;         // microphone gain for FM (6dB steps), independent of TX Drive
inline int16_t FAST fm_mod(int16_t in)  // in: microphone sample (12 bits), returns frequency deviation in Hz
{
  static int16_t dc, z1, lp;
  dc += (in * 4 - dc) >> 4;            // remove DC (78Hz high-pass), otherwise microphone bias shifts the carrier
  in -= dc >> 2;
  int16_t ac = in + (int16_t)((in - z1) * 7) / 2; z1 = in; // pre-emphasis: +3dB at 300Hz, +10dB at 1kHz, +15dB at 2kHz
  lp += ((ac - lp) >> 1) + ((ac - lp) >> 3); ac = lp;  // low-pass: takes the hiss of "s" sounds down
  static uint8_t g = 64, cnt, hold; static int16_t pk;  // automatic gain: full deviation on normal speech, without crushing loud speech
  int32_t y = (int32_t)ac * g;
  uint8_t sh = fm_gain + 2;
  y = (sh < 8) ? y >> (8 - sh) : y << (sh - 8);
  int16_t df = min(max(y, -FM_DEV), FM_DEV);  // deviation limiter
  if(df != y){ if(g > 8) g -= (g >> 5) + 1; cnt = 0; }          // fast attack (few ms)
  else {
    pk = max(pk, abs(df));
    if(++cnt == 52){ cnt = 0;            // slow release (0.4s) while speaking; in pauses the gain is (almost) kept, otherwise the background noise comes up
      if((pk > FM_DEV / 6) || (++hold == 32)){ hold = 0; g = min(g + (g >> 5) + 1, 255); }
      pk = 0; }
  }
  return df;
}

void dsp_tx_fm()
{ // jitter dependent things first
  int16_t adc = ADC;                   // sum of 4 ADC samples, as in dsp_tx()
  ADCSRA |= (1 << ADSC);
  OCR1BL = lut[255];                   // submit amplitude to PWM register (actually this is done in advance (about 140us) of phase-change, so that phase-delays in key-shaping circuit filter can settle)
  si5351.SendPLLRegisterBulk();       // submit frequency registers to SI5351 over 731kbit/s I2C (transfer takes 64/731 = 88us, then PLL-loopfilter probably needs 50us to stabalize)
  adc += ADC;
  ADCSRA |= (1 << ADSC);
#ifdef ROGER_BEEP
  int16_t df = (beep) ? beep_sample() * 20 : fm_mod(_adc);  // beep with 2kHz deviation
#else
  int16_t df = fm_mod(_adc);
#endif
  adc += ADC;
  ADCSRA |= (1 << ADSC);
  si5351.freq_calc_fast(df);           // calculate SI5351 registers based on frequency shift and carrier frequency
  adc += ADC;
  ADCSRA |= (1 << ADSC);
  _adc = mic_reverb(adc) - 4 * 512;
}

#define EA(y, x, one_over_alpha)  (y) = (y) + ((x) - (y)) / (one_over_alpha); // exponental averaging [Lyons 13.33.1]

#ifdef SWR_METER
volatile uint8_t swrmeter = 1;
#endif
