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
    tx = (tx > 1) ? 254 : 255; // at tx == 1 dsp_tx() has just switched the carrier off, so it must be switched on again (255). hangtime = 255 / 4402 = 58ms (the time that TX at least stays on when not triggered again). tx == 255 when triggered first, 254 follows for subsequent triggers, until tx is off.
  } else {
    if(tx) tx--;
  }
}

static inline __attribute__((always_inline)) int16_t mul8(int16_t x, uint8_t m)  // returns (x * m) >> 8, 9 cycles; also used as fast shift
{
  int16_t y;
  asm volatile("mul %A1, %2 \n\t mov %A0, r1 \n\t mulsu %B1, %2 \n\t clr %B0 \n\t add %A0, r0 \n\t adc %B0, r1 \n\t clr r1" : "=&r" (y) : "a" (x), "a" (m) : "r0");
  return y;
}
static inline __attribute__((always_inline)) int16_t mul8r(int16_t x, uint8_t m)  // same, rounded
{
  int16_t y;
  asm volatile("mul %A1, %2 \n\t lsl r0 \n\t mov %A0, r1 \n\t clr %B0 \n\t adc %A0, %B0 \n\t mulsu %B1, %2 \n\t add %A0, r0 \n\t adc %B0, r1 \n\t clr r1" : "=&r" (y) : "a" (x), "a" (m) : "r0");
  return y;
}
static inline __attribute__((always_inline)) int16_t mul8s(int16_t x, int8_t m)  // returns (x * m) >> 8 with signed m
{
  int16_t y;
  asm volatile("mulsu %2, %A1 \n\t mov %A0, r1 \n\t clr %B0 \n\t sbrc %A0, 7 \n\t dec %B0 \n\t muls %B1, %2 \n\t add %A0, r0 \n\t adc %B0, r1 \n\t clr r1" : "=&r" (y) : "a" (x), "a" (m) : "r0");
  return y;
}
#define _SHR(x, k)  (((k) > 2) ? mul8(x, 256 >> (k)) : (x) >> (k))
#define _CORDIC(k, a)  { int16_t t = i; if(q >= 0){ i += _SHR(q, k); q -= _SHR(t, k); ph += a; } else { i -= _SHR(q, k); q += _SHR(t, k); ph -= a; } }

// The faster the microphone is sampled, the less high notes fold back as false ("metallic") tones.
#define F_SAMP_TX_CW 4800   // sidetone only
#define F_SAMP_TX 7800      // SSB, FM and AM: 7812.5Hz in practice

uint8_t lut[256];
volatile uint8_t amp;
volatile uint8_t vox_thresh = (1 << 2);
volatile uint8_t drive = 2;   // hmm.. drive>2 impacts cpu load..why?

#define FAST_ENTRY  asm volatile("" ::: "r5")  // in a function that uses many registers: these are saved directly, 2us faster than with the shared routine of -mcall-prologues

// SSB is sent as a polar signal: the amplitude goes to the PA bias (PWM) and the frequency to the SI5351. The PA bias passes a
// filter (2x 10k/10nF on the schematic, probably faster on the radio), hence the amplitude is sent early, but not exaggerated.

#define magn(i, q) (abs(i) > abs(q) ? abs(i) + abs(q) / 4 : abs(q) + abs(i) / 4)  // approximation of sqrt(i*i + q*q)
#define CARRIER_COMPLETELY_OFF_ON_LOW  1    // noise gate: switches the carrier off when the microphone signal is weak, also when transmitting with PTT
#define TX_BIAS  48    // SSB: residual carrier, -27dB
inline uint16_t ssb(int16_t in)  // in: microphone sample (12 bits); returns the phase step + TX_NEG, sets amp
{
  FAST_ENTRY;
  static int16_t dc, z1, lp, i1;
  static int16_t s[2][6];
  static uint8_t odd;
  int16_t x = in * 2 - (dc >> 2); dc += x >> 2;                            // high-pass 78Hz
  int16_t f = x + z1; z1 = x; f = mul8(f, 208) - mul8(lp, 160); lp = f;  // low-pass 3.4kHz, notch at Fs/2

  // Fixed microphone gain in steps of 4..5dB, no automatic gain. It has to be here: the frequency does not depend on the level of the
  // signal, and as the PA is never completely off, noise would be heard whatever its amplitude.
  static const uint8_t gain[] = { 20, 36, 64, 104, 164, 65, 102, 163, 164 };
  if((drive > 4) && (drive < 8)) f = min(max(f, -1250), 1250) << 2;
  f = mul8(f << 2, gain[drive]);
  f = min(max(f, -5000), 5000);           // prevents overflow; 14dB above the maximum output

  // Two all-pass filters with a phase difference of 90 degrees at 0.2..3.7kHz (other sideband: -39dB). Every section:
  // y[n] = a * (x[n] + y[n-2]) - x[n-2], hence even and odd samples have their own states p: input and outputs two samples ago.
  int16_t* p = s[odd ^= 1];
  int16_t a = mul8r(f + p[1], 42) - p[0];   p[0] = f;
  int16_t i = mul8r(a + p[2], 206) - p[1];  p[1] = a; p[2] = i;
  int16_t b = mul8r(f + p[4], 128) - p[3];  p[3] = f;
  int16_t c = mul8r(b + p[5], 247) - p[4];  p[4] = b; p[5] = c;
  int16_t q = i1; i1 = c;

  bool voice = mul8(magn(i, q), 17) > vox_thresh;  // noise gate
  i += TX_BIAS;    // small carrier on the dial frequency, cannot be heard. Without voice the frequency stays there instead of following the noise

  uint16_t ph = 0;
  bool weak = false;
  if(i < 0){ i = -i; q = -q; ph = 32768; }
  if((i < 1024) && (abs(q) < 1024)){ i <<= 3; q <<= 3; weak = true; }      // more resolution
  _CORDIC(0, 8192); _CORDIC(1, 4836); _CORDIC(2, 2555); _CORDIC(3, 1297); _CORDIC(4, 651); _CORDIC(5, 326); _CORDIC(6, 163);
  uint16_t _amp = mul8(i, (weak) ? 5 : 39);

#ifdef CARRIER_COMPLETELY_OFF_ON_LOW
  _vox(voice);
#else
  if(vox) _vox(voice);
#endif

  if(_amp > 192) _amp = 192 + min((_amp - 192) >> 2, 63);  // the loudest peaks are limited smoothly
  uint8_t am = (drive == 8) ? 255 : _amp;                  // drive = 8: always maximum output
  amp = (tx) ? lut[am] : 0;

  static uint16_t ph1;
  uint16_t dp = ph - ph1 + TX_NEG;                       // phase step, range -108..+252 degrees
  ph1 = ph;
  return dp;                                             // always the full bandwidth, the RX filter has no effect on TX
}

#define MIC_ATTEN  0  // 0*6dB attenuation (note that the LSB bits are quite noisy)
volatile int8_t mox = 0;
volatile int8_t volume = 12;
bool squelch_open = true;

// This is the ADC ISR, issued with sample-rate via timer1 compb interrupt.
// It performs in real-time the ADC sampling, calculation of SSB phase-differences, calculation of SI5351 frequency registers and send the registers to SI5351 over I2C.
static int16_t _adc;

#ifdef TX_REVERB
volatile uint8_t reverb = 0;           // 0 = off, 1..15 = reverb level
volatile uint8_t echo = 0;             // 0 = off, 1..15 = echo level; takes the place of the reverb
const uint8_t fx_level[] PROGMEM = { 4, 5, 7, 10, 13, 18, 24, 32, 43, 58, 78, 105, 141, 190, 255 };  // -36..0dB in steps of 2.6dB

#define REV_N1 145                     // reverb: two comb filters with different delays (37ms, 29ms)
#define REV_N2 113
typedef struct { int16_t p, s; } adpcm_t;  // previous sample, step
typedef struct {                       // memory of the effects, they run at half the sample-rate to save RAM and CPU time
  int16_t ap1[4], ap2[4];              // all-pass filters
  int16_t dc, w, e, y;                 // high-pass, input and output of the effect, previous output
  uint8_t odd;
  uint8_t n1, n2;                      // reverb: positions in the delay lines
  adpcm_t enc, dec;                    // echo: 1536 samples of 3 bits (ADPCM) = 393ms
  uint8_t ein, eout;                   // peak level of microphone and echo
  uint8_t g;                           // 0..252, fades the echo in and out
  uint8_t b2, b1;                      // the two bytes in use
  uint8_t n; uint16_t i;               // position in the byte, position in the ring buffer
  uint8_t size[384], sign[192];        // ring buffer: size of the step (2 bits), sign (1 bit)
} fx_mem_t;
static uint8_t rev[sizeof(fx_mem_t)];  // cleared at the start of a transmission; during RX it is used by the receive filters (rx_mem)
#define rev1  ((int8_t*)r->size)
#define rev2  ((int8_t*)&r->size[REV_N1])
int8_t __attribute__((noinline)) rev_comb(int8_t* p, int16_t x)  // returns delayed sample, stores input + 5/8 of the delayed sample
{
  int8_t c = *p;
  x += c * 5 / 8;                      // division rounds to zero, so that the tail always fades out
  *p = min(max(x, -127), 127);
  return c;
}
int16_t __attribute__((naked, noinline)) allpass2(int16_t* p, int16_t x, int16_t y, uint8_t a)
{ // two all-pass filters: p[1] = (x - p[1]) * a / 256 + p[0]; p[0] = x; the same for p[2], p[3] and y; returns the last result
  asm volatile(
    "movw r30, r24        \n\t"
    "movw r24, r20        \n\t"   // y
    "set                  \n\t"
    "1:                   \n\t"
    "ld   r20, Z          \n\t"
    "ldd  r21, Z+1        \n\t"
    "st   Z, r22          \n\t"
    "std  Z+1, r23        \n\t"
    "ldd  r0, Z+2         \n\t"
    "sub  r22, r0         \n\t"
    "ldd  r0, Z+3         \n\t"
    "sbc  r23, r0         \n\t"
    "mul  r22, r18        \n\t"
    "add  r20, r1         \n\t"
    "ldi  r19, 0          \n\t"
    "adc  r21, r19        \n\t"
    "mulsu r23, r18       \n\t"
    "add  r20, r0         \n\t"
    "adc  r21, r1         \n\t"
    "std  Z+2, r20        \n\t"
    "std  Z+3, r21        \n\t"
    "adiw r30, 4          \n\t"
    "movw r22, r24        \n\t"
    "brtc 2f              \n\t"
    "clt                  \n\t"
    "rjmp 1b              \n\t"
    "2:                   \n\t"
    "movw r24, r20        \n\t"
    "clr  r1              \n\t"
    "ret                  \n\t");
}
int16_t __attribute__((noinline)) adpcm(adpcm_t* a, uint8_t m, uint8_t sign)  // returns the change of the signal, adapts the step; same for encoder and decoder
{
  int16_t s = a->s, e = s >> 1;
  if(!m) s -= _SHR(s, 3);              // ends at 7 in every pause, this synchronises the decoder
  else {
    int16_t d = (s >> 2) + 1;
    e += s;
    if(m != 1){
      e += s;
      if(m != 2){ e += s; s += d; }
      s += d;
    }
  }
  if(s > 1023) s = 1023;
  a->s = s;
  return (sign) ? -e : e;
}
// Echo: what was said last is repeated once, and only when the microphone is silent (12dB below the sound in the memory), so it
// never covers the voice. The step of the ADPCM is the measure of the level. The work is divided over two calls, SSB has little CPU time left.
static inline __attribute__((always_inline)) int16_t echo_get(fx_mem_t* r)
{
  if(!r->n){
    uint16_t i = r->i;
    r->b2 = r->size[i];
    if(!(i & 1)) r->b1 = r->sign[i >> 1];
    if(!(i & 7)){ r->ein -= (r->ein + 7) >> 3; r->eout -= (r->eout + 7) >> 3; }  // falls to a quarter in 90ms
  }
  int16_t p = r->dec.p;
  p += adpcm(&r->dec, r->b2 & 3, r->b1 & 1) - _SHR(p, 3);
  r->dec.p = p;
  uint8_t a = r->enc.s >> 2, b = r->dec.s >> 2;
  if(a > r->ein) r->ein = a;
  if(b > r->eout) r->eout = b;
  uint8_t g = r->g;
  if(r->ein < (r->eout >> 2)){ if(g != 63) g++; } else g -= (uint8_t)(g + 3) >> 2;
  r->g = g;
  return mul8(p, g << 2);
}
static inline __attribute__((always_inline)) void echo_put(fx_mem_t* r, int16_t x)
{
  int16_t s = r->enc.s, p = r->enc.p;
  p -= _SHR(p, 3);
  x -= p;
  uint8_t m = 0, sign = 0;
  if(x < 0){ x = -x; sign = 0x80; }
  while((m != 3) && (x >= s)){ x -= s; m++; }
  r->enc.p = p + adpcm(&r->enc, m, sign);
  r->b2 = (r->b2 >> 2) | (m << 6);
  r->b1 = (r->b1 >> 1) | sign;
  if(++r->n == 4){
    r->n = 0;
    uint16_t i = r->i;
    r->size[i] = r->b2;
    if(i & 1) r->sign[i >> 1] = r->b1;
    if(++i == sizeof(r->size)) i = 0;
    r->i = i;
  }
}
int16_t __attribute__((noinline)) mic_reverb(int16_t in)  // in: -2048..2047; returns the reverb or echo only
{
  FAST_ENTRY;
  fx_mem_t* r = (fx_mem_t*)rev; asm("" : "+b" (r));  // hides the address from the compiler: access with a pointer saves flash
  // The sample-rate is halved and doubled with half-band filters of two all-pass filters each: flat up to 1.8kHz, -24dB from 2.4kHz
  if(r->odd ^= 1){
    if(echo) echo_put(r, r->w);
    return allpass2(r->ap1, in, r->y, 160);
  }
  int16_t y = r->y = r->e, w = r->ap1[1];
  y = allpass2(r->ap2, in, y, 41);
  w += r->ap2[1];
  w -= _SHR(r->dc, 3); r->dc += w;     // high-pass 80Hz
  r->w = w;
  if(echo) w = mul8(echo_get(r) >> 1, pgm_read_byte(&fx_level[echo - 1]));
  else {
    w >>= 3;
    w = rev_comb(&rev1[r->n1], w) - rev_comb(&rev2[r->n2], w);
    if(++r->n1 == REV_N1) r->n1 = 0;
    if(++r->n2 == REV_N2) r->n2 = 0;
    w = mul8(w << 1, pgm_read_byte(&fx_level[reverb - 1]));
  }
  r->e = w;
  return y;
}
#else
static int8_t rev[184];                // memory of the receive filters (rx_mem)
#endif //TX_REVERB

volatile uint8_t tx_treble = 4;        // TX treble: 0 = off .. 7 = +12dB at 3kHz; for a dull microphone
int16_t mic_proc(int16_t in)           // in: 0..4092; returns the signal without offset, limited to the range of the ADC
{
  static int16_t x1;
  in -= 2048;
  int16_t d = in - x1; x1 = in;
  in += (int16_t)(d * tx_treble) >> 2;
  in = min(max(in, -2048), 2047);
#ifdef TX_REVERB
  if(!(reverb | echo)) return in;
  in += mic_reverb(in);                // the effects get the same treble as the voice
  in = min(max(in, -2048), 2047);
#endif
  return in;
}

volatile uint8_t roger = 0;            // roger beep enabled
volatile uint8_t beep = 0;             // 0 = microphone, 1 = 800Hz, 2 = 1200Hz
int8_t beep_sample()
{
  static int8_t p;                     // phase, 256 = 360 degrees
  const uint8_t d = 256L * 800 / F_SAMP_TX;
  p += (beep == 1) ? d : d + (d >> 1);
  return (p * (128 - abs(p))) / 41;    // sine wave approximation, amplitude 100
}
inline int16_t mic_fx(int16_t in)
{
#ifdef ROGER_BEEP
  if(beep) return beep_sample() * 4;
#endif
  return mic_proc(in);
}

void dsp_tx()
{ // jitter dependent things first. After a change check that this function has no jump to __prologue_saves__, otherwise use FAST_ENTRY
  int16_t adc;                         // current ADC sample 10-bits analog input, NOTE: first ADCL, then ADCH
  adc = ADC;
  uint8_t start = ADCSRA | (1 << ADSC);  // starts the next conversion
  ADCSRA = start;
  static uint8_t amp1;                 // the amplitude goes in three steps to its new value
  uint8_t d = ((uint16_t)amp1 + amp) >> 1;
  OCR1BL = d;                          // 2nd step
  si5351.SendPLLRegisterBulk();        // submit frequency registers to SI5351 over 731kbit/s I2C (takes 54us)
  OCR1BL = amp1 = amp;                 // 3rd step
  adc += ADC;
ADCSRA = start;  // causes RFI on QCX-SSB units (not on units with direct biasing); ENABLE this line when using direct biasing!!
  uint16_t dp = ssb(_adc >> MIC_ATTEN); // convert analog input into amplitude and phase steps
  OCR1BL = amp1 + (((int16_t)amp - amp1) >> 2);  // 1st step
  adc += ADC;
  ADCSRA = start;
  si5351.phase_calc_fast(dp, mode != USB);  // calculate SI5351 registers
  adc += ADC;
  ADCSRA = start;
  _adc = mic_fx(adc);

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

volatile uint8_t am_carrier = 8;      // AM carrier level in steps of 1/16 of the maximum amplitude; 8 = half amplitude, leaves room for 100% modulation
void dsp_tx_am()
{ // jitter dependent things first
  ADCSRA |= (1 << ADSC);    // start next ADC conversion (trigger ADC interrupt if ADIE flag is set)
  OCR1BL = amp;                        // submit amplitude to PWM register (actually this is done in advance (about 140us) of phase-change, so that phase-delays in key-shaping circuit filter can settle)
  int16_t adc = mic_fx(ADC * 4) >> 2; // current ADC sample 10-bits analog input, NOTE: first ADCL, then ADCH
  int16_t in = (adc >> MIC_ATTEN);
  in = in << (drive-4);
  in = max(0, min(255, in + am_carrier * 16));
  amp = lut[in];                       // stays between PA Bias min and max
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
  _adc = mic_proc(adc);
}

#define EA(y, x, one_over_alpha)  (y) = (y) + ((x) - (y)) / (one_over_alpha); // exponental averaging [Lyons 13.33.1]

#ifdef SWR_METER
volatile uint8_t swrmeter = 1;
#endif
