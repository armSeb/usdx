// Receiver DSP: AGC, noise reduction, filters, AM/FM detector, SDR sampling
#pragma once

#define F_SAMP_PWM (78125/1)
//#define F_SAMP_RX 78125  // overrun, do not use
#define F_SAMP_RX 62500
//#define F_SAMP_RX 52083
//#define F_SAMP_RX 44643
//#define F_SAMP_RX 39062
//#define F_SAMP_RX 34722
//#define F_SAMP_RX 31250
//#define F_SAMP_RX 28409
#define F_ADC_CONV (192307/2)  //was 192307/1, but as noted this produces clicks in audio stream. Slower ADC clock cures this (but is a problem for VOX when sampling mic-input simulatanously).

#ifdef FAST_AGC
volatile uint8_t agc = 2;
#else
volatile uint8_t agc = 1;
#endif
volatile uint8_t nr = 0;
volatile uint8_t att = 0;
uint8_t auto_att = 0;  // automatic attenuator (FM): 0 = off, 1 = -20dB. More is not useful: with -33dB the signal gets too small for the ADC
#define EFF_ATT  (att | ((auto_att) ? 2 : 0))
volatile uint8_t att2 = 2;  // Minimum att2 increased, to prevent numeric overflow on strong signals
static uint8_t fm_att2 = 0;  // replaces att2 in FM: 0 on weak signals (they get smaller than one step otherwise: no hiss, deaf), 2 on strong signals (the detector overflows otherwise: loud noise)
volatile uint8_t _init = 0;

// Old AGC algorithm which only increases gain, but does not decrease it for very strong signals.
// Maximum possible gain is x32 (in practice, x31) so AGC range is x1 to x31 = 30dB approx.
// Decay time is fine (about 1s) but attack time is much slower than I like.
// For weak/medium signals it aims to keep the sample value between 1024 and 2048.
static int16_t gain = 1024;
inline int16_t process_agc_fast(int16_t in)
{
  int16_t out = in;
  if(gain >= 1024){
    int32_t l = (int32_t)(gain >> 10) * in;
    out = (l > INT16_MAX) ? INT16_MAX : (l < -INT16_MAX) ? -INT16_MAX : l;  // saturate instead of wrap-around on sudden strong signals
  }
  int16_t accum = (1 - abs(out >> 10));
  if((INT16_MAX - gain) > accum) gain = gain + accum;
  if(gain < 1) gain = 1;
  return out;
}

// Contribution by Alan, M0PUB: Experimental new AGC algorithm.
// ASSUMES: Input sample values are constrained to a maximum of +/-4096 to avoid integer overflow in earlier
// calculations.
//
// This algorithm aims to keep signals between a peak sample value of 1024 - 1536, with fast attack but slow
// decay.
//
// The variable centiGain actually represents the applied gain x 128 - i.e. the numeric gain applied is centiGain/128
//
// Since the largest valid input sample has a value of +/- 4096, centiGain should never be less than 32 (i.e.
// a 'gain' of 0.25). The maximum value for centiGain is 32767, and hence a gain of 255. So the AGC range
// is 0.25:255, or approx. 60dB.
//
// Variable 'slowdown' allows the decay time to be slowed down so that it is not directly related to the value
// of centiCount.

static int16_t centiGain = 128;
#define DECAY_FACTOR 400      // AGC decay occurs <DECAY_FACTOR> slower than attack.
static uint16_t decayCount = DECAY_FACTOR;
#define HI(x)  ((x) >> 8)
#define LO(x)  ((x) & 0xFF)

inline int16_t process_agc(int16_t in)
{
  static bool small = true;
  int16_t out;

  if(centiGain >= 128){
    int32_t l = (int32_t)(centiGain >> 5) * in;         // net gain >= 1
    out = (l > INT16_MAX) ? INT16_MAX : (l < -INT16_MAX) ? -INT16_MAX : l;  // saturate instead of wrap-around on sudden strong signals
  } else
    { int32_t l = (int32_t)(centiGain >> 2) * (in >> 3);  // net gain < 1
    out = (l > INT16_MAX) ? INT16_MAX : (l < -INT16_MAX) ? -INT16_MAX : l; }
  out >>= 2;

  if(HI(abs(out)) > HI(1536) && centiGain > 16){
    centiGain -= (centiGain >> 4);       // Fast attack time when big signal encountered (relies on CentiGain >= 16)
  } else {
    if(HI(abs(out)) > HI(1024))
      small = false;
    if(--decayCount == 0){               // But slow ramp up of gain when signal disappears
      if(small){                         // 400 samples below lower threshold - increase gain
        if(centiGain < (INT16_MAX-(INT16_MAX >> 4)))
          centiGain += (centiGain >> 4);
        else
          centiGain = INT16_MAX;
      }
      decayCount = DECAY_FACTOR;
      small = true;
    }
  }
  return out;
}

inline int16_t process_nr(int16_t in)
{


  static int16_t ea1;
  ea1 += (in - ea1) >> (nr-1);

  return ea1;
}

#define N_FILT 7
uint8_t prev_filt[] = { 0 , 4 }; // default filter for modes resp. CW, SSB

// Audio filters: sections of 2nd order in series, y = (b0 * (x + x2) + b1 * x1 + a1 * y1 + a2 * y2) / 64, 24-bit arithmetic with rounding. 96 cycles per section
#define MAC8x16(l, h)  /* r16:r23:r22 += r20 * h:l, r20 = next coefficient; r21 = 0 */ \
    "lpm  r20, Z+          \n\t" \
    "mulsu r20, " #l "     \n\t" \
    "sbc  r16, r21         \n\t"   /* sign extension: carry = bit 15 of the product */ \
    "add  r22, r0          \n\t" \
    "adc  r23, r1          \n\t" \
    "adc  r16, r21         \n\t" \
    "muls r20, " #h "      \n\t" \
    "add  r23, r0          \n\t" \
    "adc  r16, r1          \n\t"
extern "C" void __attribute__((naked, used, noinline)) iir_core()  // in, out: r25:r24, Z = coefficients, X = state (4 bytes per section + 4), r17 = number of sections
{
  asm volatile(
    "push r28              \n\t"
    "push r29              \n\t"
    "movw r28, r26         \n\t"
    "clr  r21              \n\t"
    "1: ldd r26, Y+0       \n\t"   // x1
    "ldd  r27, Y+1         \n\t"
    "ldd  r18, Y+2         \n\t"   // x2
    "ldd  r19, Y+3         \n\t"
    "std  Y+0, r24         \n\t"
    "std  Y+1, r25         \n\t"
    "std  Y+2, r26         \n\t"
    "std  Y+3, r27         \n\t"
    "add  r18, r24         \n\t"
    "adc  r19, r25         \n\t"
    "ldi  r22, 32          \n\t"
    "clr  r23              \n\t"
    "clr  r16              \n\t"
    MAC8x16(r18, r19)
    "movw r18, r26         \n\t"
    MAC8x16(r18, r19)
    "ldd  r18, Y+4         \n\t"   // y1, y2: state of the next section
    "ldd  r19, Y+5         \n\t"
    MAC8x16(r18, r19)
    "ldd  r18, Y+6         \n\t"
    "ldd  r19, Y+7         \n\t"
    MAC8x16(r18, r19)
    "lsl  r22              \n\t"
    "rol  r23              \n\t"
    "rol  r16              \n\t"
    "lsl  r22              \n\t"
    "rol  r23              \n\t"
    "rol  r16              \n\t"
    "mov  r24, r23         \n\t"
    "mov  r25, r16         \n\t"
    "adiw r28, 4           \n\t"
    "dec  r17              \n\t"
    "breq 2f               \n\t"
    "rjmp 1b               \n\t"
    "2: ldd r22, Y+0       \n\t"
    "ldd  r23, Y+1         \n\t"
    "std  Y+2, r22         \n\t"
    "std  Y+3, r23         \n\t"
    "std  Y+0, r24         \n\t"
    "std  Y+1, r25         \n\t"
    "clr  r1               \n\t"
    "pop  r29              \n\t"
    "pop  r28              \n\t"
    "ret                   \n\t");
}

const int8_t iir_ssb[3][16] PROGMEM = {  // b0, b1, a1, a2: 300Hz high-pass and elliptic low-pass of 6th order, -55dB
  { 56, -112, 111, -49,  27, 53, -15,  -9,  41, 73, -62, -43,  52, 82, -85, -60 },   // 0-2900Hz; -46dB from 3200Hz
  { 56, -112, 111, -48,  23, 34,  18,  -5,  26, 50, -18, -37,  42, 52, -43, -57 },   // 0-2400Hz; -42dB from 2700Hz
  { 57, -114, 110, -48,  11, 19,  54, -17,  23, 18,  31, -40,  34, 14,  14, -58 },   // 0-1800Hz; -50dB from 2100Hz
};
const int8_t iir_cw[4][8] PROGMEM = {    // resonators (SR=4465Hz design); the gain of 8 is removed afterwards
  { 0, 64, 114, -57,  64, -128,  95, -52 },   // 600Hz+-250Hz
  { 0, 64, 113, -60,  16,  -32, 106, -59 },   // 600Hz+-100Hz
  { 0, 64, 110, -62,   4,   -8, 113, -62 },   // 600Hz+-50Hz
  { 0, 64, 110, -61,   2,   -4, 112, -62 },   // 600Hz+-18Hz
};
inline int16_t filt_var(int16_t x)
{
  static int16_t state[10];
  const int8_t* c; uint8_t n = 2;
  if(filt < 4){ c = iir_ssb[filt - 1]; n = 4; x <<= 4; }  // more resolution, the input is limited to +/-290 by slow_dsp
  else c = iir_cw[filt - 4];
  register int16_t y asm("r24") = x; register uint8_t cnt asm("r17") = n; int16_t* st = state;
  asm volatile("call iir_core" : "+r" (y), "+r" (cnt), "+x" (st), "+z" (c) :: "r0", "r16", "r18", "r19", "r20", "r21", "r22", "r23");
  return (y + 8) >> ((n == 4) ? 4 : 3);
}

static uint32_t absavg256 = 0;
volatile uint32_t _absavg256 = 0;
volatile int16_t i, q;

// AM/FM detector on the complex signal (i, q). The carrier is expected at RX_IF_AM/RX_IF_FM, hence is not affected by the AC-coupling of the ADC inputs.
// CORDIC (vectoring) is used to obtain magnitude (AM) and phase (FM) with shifts and additions only.
static int16_t rx_level;
volatile uint8_t fm_treble = 3;    // FM RX treble: 0 = dark .. 7 = +8dB at 3kHz
volatile int16_t fm_off = 0;       // measured carrier position; unit 0.477Hz, negative when above the LO
static int32_t fm_dc;              // sum of the frequency, for fm_off
volatile uint16_t fm_level = 0;    // average carrier magnitude (unattenuated by att2); about 25000 when the ADC just clips
volatile uint8_t fm_mute = 0;      // mutes the audio for this number of blocks (4ms)
volatile uint8_t fm_hold = 0;      // number of blocks (4ms) since the antenna switch has been operated, counts down from 125 (0.5s)
#define FM_SETTLE  75              // above this (0.2s) the op-amps are settling: this pulse is no ADC offset and no strong station
static uint8_t fm_gain_rx = 255;   // audio gain of the limiter
static int16_t fm_lim = 1000;      // maximum audio level that does not clip at the current volume
static uint16_t fm_mean;           // average magnitude of previous block
static __uint24 fm_summ, fm_sumd;  // sum of magnitude, sum of deviation from average magnitude
static uint8_t fm_cnt;
static __int24 fm_sumi, fm_sumq;   // sum of i, q
static int16_t fm_di, fm_dq;       // DC offset of the ADC, whole part
static uint8_t fm_ri, fm_rq;  // rest, 1/64 (+ 32 for rounding); the equaliser amplifies an error 17 times, this gives a whistle on stations that are off frequency
volatile uint8_t fm_open = 0;      // carrier detected (for AFC)
#ifdef FM_IQ_BAL
// Small differences between the I and Q channel (capacitors, resistors) give a mirror image of the carrier, which is heard as a faint
// whistle at twice the distance between carrier and LO. On a clean carrier the average of |i|-|q| and of sign(i)*q must be zero.
volatile int8_t iq_gain = 0, iq_phase = 0;  // correction of q, unit 1/512
volatile int32_t iq_sg, iq_sp;              // sum of |i|-|q|, sum of sign(i)*q
volatile uint16_t iq_n;                     // number of samples in the sums, maximum 1024
#endif

// Slow part of the FM detector, called every second sample; each value is updated once per 32 samples (4ms).
// This is done in small steps: the calculation of a sample must be ready before the next one (128us), otherwise process() gets
// interrupted by itself and mixes up the samples, which distorts the audio.
static inline void fm_step(uint8_t step)
{
  static __int24 di, dq, e;  // ADC offset, low-pass with 0.25s time constant; unit 1/1024, independent of fm_att2
  static __int24 dev; static uint8_t hold, n;
  static bool upd, slow;     // measure the offset in this block, slowly
  const __int24 lim = 16 * 64;  // two ADC steps
  switch(step){
    // After the first second: 8 times slower with a strong signal (the carrier disturbs the measurement, this gave a faint tone, and the hiss was gone
    // for a while when the station stopped) or with the attenuator on (then the receiver hears its own audio when there is no station). Not at all when the ADC clips
    case 0: if(fm_hold) fm_hold--; upd = (fm_hold < FM_SETTLE) && (fm_level < 14000); slow = (n == 255) && (fm_att2 || auto_att); if(upd && (n < 255)) n++; break;
    case 1: { uint8_t s = (fm_level > ((fm_att2) ? 1500 : 3000)) ? 2 : 0; if(s != fm_att2){ fm_att2 = s; fm_mute = 3; upd = false; } break; }  // the offset follows in steps 4 and 7
    case 2: if(fm_att2) fm_sumi <<= 2; e = fm_sumi - (di >> 6); fm_sumi = 0; break;
    case 3: if(slow) e >>= 3; else if(n == 255){ if(e > lim) e = lim; if(e < -lim) e = -lim; } if(upd && (fm_hold < FM_SETTLE)) di += e; break;  // the limit keeps interference and the start of a station out of the measurement
    case 4: { __int24 x = di >> 2; if(fm_att2) x >>= 2; fm_di = x >> 8; fm_ri = 32 + ((uint8_t)x >> 2); break; }
    case 5: if(fm_att2) fm_sumq <<= 2; e = fm_sumq - (dq >> 6); fm_sumq = 0; break;
    case 6: if(slow) e >>= 3; else if(n == 255){ if(e > lim) e = lim; if(e < -lim) e = -lim; } if(upd && (fm_hold < FM_SETTLE)) dq += e; break;
    case 7: { __int24 x = dq >> 2; if(fm_att2) x >>= 2; fm_dq = x >> 8; fm_rq = 32 + ((uint8_t)x >> 2); break; }
    case 8: dev += ((__int24)fm_sumd - dev) >> 3; fm_sumd = 0; break;
    case 9: fm_mean = fm_summ >> 4; fm_summ = 0; break;
    // carrier detector: a carrier has a constant magnitude, noise has not (average deviation about 40%)
    case 10: fm_open = (fm_level > 150) && (abs(fm_off) > 4) && ((dev * 2 < (__int24)fm_mean * 11) || (fm_level > 6000)); break;  // deviation < 34% (11/32), or strong signal. Without signal a rest of the ADC offset looks like a carrier: the AFC ran away. It has a frequency of 0Hz
    case 11: fm_level = (fm_att2) ? min(fm_mean, 0x3fff) << 2 : fm_mean; break;
    case 12: if(abs(fm_off) > 5500) fm_dc = 0;  // more than 2.6kHz is not possible: the detector has locked on the wrong side (phase jumps), start again
      fm_lim = (volume > 10) ? 1000 >> (volume - 10) : 1000; break;
    case 13: if((fm_gain_rx < 255) && !(++hold & 7)) fm_gain_rx++; if(fm_mute) fm_mute--; break;  // recovers slowly (0.1 in 0.8s), otherwise the level is pumping
  }
}
static inline __attribute__((always_inline)) int16_t demod_am_fm(int16_t i, int16_t q, const uint8_t mode)  // AM: i, q have one additional bit of resolution. Called with a constant mode, this saves CPU time
{
  if(mode == AM) rx_level = (abs(i) + abs(q)) >> 1;  // carrier level for S-meter/squelch; average is 1.27 * magnitude, as for SSB
  static uint8_t odd;
  if(mode == FM){
    odd = ~odd;             // for the measurements half of the samples is sufficient, saves CPU time
#ifdef RX_AC_EQ
    if(odd){ fm_sumi += i; fm_sumq += q; }
    static int16_t si, sq;  // leaky integrators: y = x + 2*pi*318/7812 * sum(x), moves the 318Hz high-pass corner to 20Hz
    // clipped strong signals close to the LO charge the integrators beyond 16 bits, so saturate (a wrap-around gives loud noise)
    i -= fm_di; q -= fm_dq;
    rx_level = abs(i) + abs(q);  // without the ADC offset: one ADC step of it reads as S4
    si += i - _SHR(si + fm_ri, 6); si = min(max(si, -24000), 24000); i += si >> 2;
    sq += q - _SHR(sq + fm_rq, 6); sq = min(max(sq, -24000), 24000); q += sq >> 2;
#else
    rx_level = abs(i) + abs(q);
#endif
    if(!filt){  // compensates (with FIR_FM) the loss and the phase shift in the op-amps (82k, 1nF: 1.9kHz low-pass)
      static int16_t i1, q1;
      int16_t d = i - i1; i1 = i; i += d >> 2;
      d = q - q1; q1 = q; q += d >> 2;
    }
#ifdef FM_IQ_BAL
    q += (mul8s(q, iq_gain) + mul8s(i, iq_phase)) >> 1;
#endif
  }
#ifdef RX_AC_EQ
  if(mode == AM){  // the same correction for AM: one side-band crosses the LO, where the high-pass turns its phase, which distorts the envelope
    static int16_t si, sq;
    si += i - _SHR(si, 6); si = min(max(si, -24000), 24000); i += si >> 2;
    sq += q - _SHR(sq, 6); sq = min(max(sq, -24000), 24000); q += sq >> 2;
  }
#endif
  uint16_t ph = 0;  // 65536 = 360 degrees
  uint8_t weak = 0;
  if(mode == AM){
    i = abs(i); q = abs(q);
  } else {
    if(i < 0){ i = -i; q = -q; ph = 32768; }
#ifdef FM_IQ_BAL
    if(!odd && !(iq_n & 1024)){  // not in the same sample as the other measurements, CPU time is limited
      iq_n++; iq_sg += i - abs(q); iq_sp += q;
    }
#endif
    if((i < 512) && (abs(q) < 512)){ i <<= 3; q <<= 3; weak = 1; }  // preserve phase resolution on weak signals
  }
  _CORDIC(0, 8192); _CORDIC(1, 4836); _CORDIC(2, 2555); _CORDIC(3, 1297);
  static int32_t dc;
  int16_t ac;
  if(mode == AM){
    ac = i;     // = 1.64 * magnitude
    ac -= (int16_t)(dc >> 5); dc += ac;  // remove carrier (39Hz high-pass)
  } else {
    _CORDIC(4, 651); _CORDIC(5, 326); _CORDIC(6, 163);
    static uint16_t ph1;
    int16_t o = fm_dc >> 8;
    // Frequency = phase difference, minus IF and tuning offset. A phase difference is only known within +/-180 degrees (+/-3.9kHz), so
    // the range is centred on half of the previous frequency: this follows peaks of the modulation up to about +/-5kHz.
    static int16_t ac1;
    int16_t c = ac1 >> 1;
    ac = ((int16_t)(ph - ph1 - ((o + c) << 2)) >> 2) + c;
    ac1 = ac;
    ph1 = ph;
    fm_dc += ac;  // 5Hz high-pass
    if(odd){
      uint16_t m = i; if(weak) m >>= 3;  // = 1.64 * magnitude
      fm_summ += m;
      m -= fm_mean; if((int16_t)m < 0) m = -m;
      fm_sumd += m;
      fm_cnt = (fm_cnt + 1) & 15; if(!fm_cnt) fm_off = o;
    } else fm_step(fm_cnt);
    static int16_t lp;
    lp += (ac - lp) >> FM_DEEMPH;  // de-emphasis
    static int16_t l1;
    int16_t d = lp - l1; l1 = lp;
    ac = lp;                       // treble lift (maximum +7dB at 2kHz, +9dB at 3kHz), compensates the loss in the output filter
    uint8_t tr = fm_treble;
    if(tr & 4) ac += d >> 1;
    if(tr & 2) ac += d >> 2;
    if(tr & 1) ac += d >> 3;
    if(filt){                      // FM has no CPU time left for the IIR filters: first order low-pass instead
      static int16_t l2;
      l2 += (ac - l2) >> ((filt > 2) ? 2 : 1);
      ac = l2;
    }
    ac = mul8(ac, (FM_DEEMPH > 1) ? 32 : 16);
    ac = (fm_mute) ? 0 : mul8(ac, fm_gain_rx);
    if(abs(ac) > fm_lim) fm_gain_rx -= (fm_gain_rx >> 4) + 1;  // limiter: strong modulation or a high volume would clip in the PWM output
  }
  return ac;
}

volatile uint8_t rx_treble = 4;     // SSB/AM RX treble: 0 = -7dB .. 7 = +7dB at 3kHz; 2 = flat, above compensates the loss in the op-amps
static inline __attribute__((always_inline)) int16_t slow_dsp(int16_t ac, const uint8_t mode)
{
  static uint8_t absavg256cnt;
  if(!(absavg256cnt--)){ _absavg256 = absavg256; absavg256 = 0; } else absavg256 += (mode >= FM) ? rx_level : abs(ac);


  // With AGC, volume is applied after NR and filter, otherwise these would operate on 6..7 bits only (rounding noise).
  uint8_t sr = 3;  // headroom for NR/filter
  if(mode == FM) { sr = 4; } else  // +6dB, constant level, no AGC needed
#ifdef FAST_AGC
  if(agc == 2) {
    ac = process_agc(ac) >> 3;
  } else if(agc == 1){
    ac = process_agc_fast(ac) >> 4; sr = 4;  // this AGC does not attenuate, hence needs more headroom
#else
  if(agc == 1){
    ac = process_agc_fast(ac) >> 4; sr = 4;  // this AGC does not attenuate, hence needs more headroom
#endif //!FAST_AGC
  } else {
    if(volume <= 13)    // if no AGC allow volume control to boost weak signals
      ac = ac >> (13-volume);
    else
      ac = ac << (volume-13);
  }
  if(mode != FM) ac = min(max(ac, -290), 290);  // filter stages have a worst-case gain of 3.5 and wrap around above 1023
  if(nr) ac = process_nr(ac);

  if(filt && (mode != FM)) ac = filt_var(ac);
  if((mode != FM) && (mode != CW)){
    static int16_t l1;
    int16_t d = ac - l1; l1 = ac;
    ac += (int16_t)(d * (int8_t)((uint8_t)(rx_treble * 5) / 2 - 6)) >> 4;  // the decimation and output filters are flat since version 33; same tone as before for every value of rx_treble (-0.38 .. 0.69)
  }
  // from here the audio has 2 additional bits of resolution, these are used by the noise-shaper in the output stage
  if(agc || mode == FM){
    int8_t sh = 14 - sr - volume;
    if(sh > 0) ac = (ac + (1 << (sh - 1))) >> sh; else ac = min(max(ac, -(2000 >> -sh)), 2000 >> -sh) << -sh;
  } else ac = min(max(ac, -500), 500) << 2;
#ifdef CW_DECODER
  if(mode == CW) if(!(absavg256cnt % 64)){ _amp32 = amp32; amp32 = 0; } else amp32 += abs(ac) >> 2;
#endif  //CW_DECODER


  ac = min(max(ac, -2000), 2000);  // output stage has a gain of 16
#ifdef QCX
  if(!dsp_cap) return 0;  // in QCX-SSB mode (no DSP), slow_dsp() should return 0 (in order to prevent upsampling filter to generate audio)
#endif

  // Return audio only if squelch is open
  if (squelch_open)
    return ac;
  else
    return 0;

}

#ifdef TESTBENCH
// Sine table with 72 entries results in 868Hz sine wave at effective sampling rate of 31250 SPS
// for each of I and Q, since thay are sampled alternately, and hence I (for example) only
// gets 36 samples from this table before looping.
const int8_t sine[] = {
  11, 22, 33, 43, 54, 64, 73, 82, 90, 97, 104, 110, 115, 119, 123, 125, 127, 127, 127, 125, 123, 119, 115, 110, 104, 97, 90, 82, 73, 64, 54, 43, 33, 22, 11, 0, -11, -22, -33, -43, -54, -64, -73, -82, -90, -97, -104, -110, -115, -119, -123, -125, -127, -127, -127, -125, -123, -119, -115, -110, -104, -97, -90, -82, -73, -64, -54, -43, -33, -22, -11, 0
};

// Short Sine table with 36 entries results in 1736Hz sine wave at effective sampling rate of 62500 SPS.

uint8_t ncoIdx = 0;
int16_t NCO_Q()
{
  ncoIdx++;
  if(ncoIdx >= sizeof(sine))
    ncoIdx = 0;
  return (int16_t(sine[ncoIdx])) << 2;
}

int16_t NCO_I()
{
  uint8_t i;

  ncoIdx++;
  if(ncoIdx >= sizeof(sine))
    ncoIdx = 0;

  i = ncoIdx + (sizeof(sine) / 4);  // Advance by 90 degrees
  if(i >= sizeof(sine))
    i -= sizeof(sine);
  return (int16_t(sine[i])) << 2;
}
#endif // TESTBENCH

volatile uint8_t cat_streaming = 0;
volatile uint8_t _cat_streaming = 0;

typedef void (*func_t)(void);
volatile func_t tx_ptr;  // function called by the sampling interrupt during TX
void dsp_step();
inline void set_step(func_t f){ GPIOR0 = (uint8_t)(uint16_t)f; }   // what the next sampling interrupt does: sdr_rx_00 (RX) or dsp_step (TX)
inline void set_dsp(func_t f){ tx_ptr = f; set_step(dsp_step); }
#undef  R  // Decimating 2nd Order CIC filter
#define R 4  // Rate change from 62500/2 kSPS to 7812.5SPS, providing 12dB gain
volatile uint8_t admux[3];

#pragma GCC push_options
#pragma GCC optimize ("Ofast")  // compiler-optimization for speed

// Non-recursive CIC Filter (M=2, R=4) implementation, so two-stages of (followed by down-sampling with factor 2):
// H1(z) = (1 + z^-1)^2 = 1 + 2*z^-1 + z^-2 = (1 + z^-2) + (2) * z^-1 = FA(z) + FB(z) * z^-1;
// with down-sampling before stage translates into poly-phase components: FA(z) = 1 + z^-1, FB(z) = 2
// Non-recursive CIC Filter (M=4) implementation (for second-stage only):
// H1(z) = (1 + z^-1)^4 = 1 + 4*z^-1 + 6*z^-2 + 4*z^-3 + z^-4 = 1 + 6*z^-2 + z^-4 + (4 + 4*z^-2) * z^-1 = FA(z) + FB(z) * z^-1;
// with down-sampling before stage translates into poly-phase components: FA(z) = 1 + 6*z^-1 + z^-2, FB(z) = 4 + 4*z^-1
// M=3 FA(z) = 1 + 3*z^-1, FB(z) = 3 + z^-1
// source: Lyons Understanding Digital Signal Processing 3rd edition 13.24.1

/* Basicdsp simulation:
# M=2 FA(z) = 1 + z^-1, FB(z) = 2
# M=3 FA(z) = 1 + 3*z^-1, FB(z) = 3 + z^-1
# M=4 FA(z) = 1 + 6*z^-1 + z^-2, FB(z) = 4 + 4*z^-1
samplerate=28000
x=x+1
clk1=mod1(x/2)*2
y=y+clk1
clk2=mod1(y/2)*2
#s1=clk1*fir(in, 1, 2, 1, 0)/16
#s2=clk2*fir(s1, 1, 0, 2, 0, 1, 0, 0)/16
#s1=clk1*fir(in, 1, 3, 3, 1, 0)/16
#s2=clk2*fir(s1, 1, 0, 3, 0, 3, 0, 1, 0, 0)/16
s1=clk1*fir(in, 1, 4, 6, 4, 1, 0)/16
s2=clk2*fir(s1, 1, 0, 4, 0, 6, 0, 4, 0, 1, 0, 0)/16
out=s2
 */

// Sampling: every 16us one interrupt, alternately for Q (odd steps) and I (even steps). These steps only move data: read the ADC, start
// the next conversion, and (even steps) put a ready-made value in the PWM output. All calculations are done in one go in process(), which is
// started by step 0. In assembler, because saving the registers took more time than the work itself in C: 36..40 instead of 116..211 cycles.
// Instructions that change the flags (SREG) are not allowed in the steps. GPIOR0: address of the next step (the steps are located directly
// behind the interrupt vectors, so the high byte of the address is 0), GPIOR1, GPIOR2: backup of r30, r31.
#define ADC_GO  ((1 << ADEN) | (1 << ADSC) | (1 << ADIF) | (((uint8_t)log2((uint8_t)(F_CPU / 13 / F_ADC_CONV))) & 0x07))
#define RX_STEP_BEGIN(n, mux) \
void __attribute__((naked, used, section(".vectors"))) sdr_rx_0##n(){ asm volatile( \
  "lds r30, %[mx]   \n\t" \
  "sts %[admux], r30\n\t"   /* channel of the conversion that starts now */ \
  "ldi r30, %[go]   \n\t" \
  "sts %[adcsra], r30\n\t" \
  "lds r30, %[adcl] \n\t"   /* result of the previous conversion */ \
  "lds r31, %[adch] \n\t" \
  "sts %[s], r30    \n\t" \
  "sts %[s]+1, r31  \n\t" \
  :: [mx] "i" (&admux[mux]), [admux] "n" (_SFR_MEM_ADDR(ADMUX)), [go] "M" (ADC_GO), [adcsra] "n" (_SFR_MEM_ADDR(ADCSRA)), \
     [adcl] "n" (_SFR_MEM_ADDR(ADCL)), [adch] "n" (_SFR_MEM_ADDR(ADCH)), [s] "i" (&smp[n]));
#define RX_STEP_PWM(k)  asm volatile("lds r30, %0 \n\t sts %1, r30" :: "i" (&pwm[k]), "n" (_SFR_MEM_ADDR(OCR1AL)));
#define RX_STEP_END(next) asm volatile( \
  "ldi r30, lo8(gs(%x0)) \n\t" \
  "out %1, r30 \n\t" \
  "in  r30, %2 \n\t" \
  "in  r31, %3 \n\t" \
  :: "i" (next), "I" (_SFR_IO_ADDR(GPIOR0)), "I" (_SFR_IO_ADDR(GPIOR1)), "I" (_SFR_IO_ADDR(GPIOR2)));

static volatile uint16_t smp[8];   // ADC samples, index = step: I on even steps, Q on odd steps
static volatile uint8_t pwm[4];    // next PWM values for steps 2, 4, 6, 0

extern "C" void __attribute__((signal, used)) process();
extern "C" void __attribute__((signal, used)) tx_isr()
{
  tx_ptr();
#ifdef DEBUG
  numSamples++;
#endif
}

// Receive filters, in the memory of the transmit reverb
struct rx_mem_t {
  int16_t h[2][32];   // [0] = I, [1] = Q: last 16 ADC samples (FM). Circular: every sample is stored twice at a distance of 16, so the last 16 samples are always available in one piece
  int16_t s[8];       // I (4), Q (3): previous ADC samples for the first decimation filter
  int16_t a[3][6];    // I, Q, audio: state of the half-band filters
};
#define rxm  (*(rx_mem_t*)rev)
static_assert(sizeof(rx_mem_t) <= sizeof(rev), "rx_mem_t");
#define PUT(p, v)  { int16_t v_ = (v); (p)[0] = v_; (p)[16] = v_; }

// Half-band filter 0..3400Hz, -47dB from 4400Hz (elliptic, 9th order), made of two chains of two all-pass sections:
// y[n] = x[n-1] + c * (x[n] - y[n-1]). 110 cycles; a FIR filter needs more than twice as much.
// a = chain(a), b = chain(b). Decimation: a = newest, b = previous sample, the output is a + b (gain 2). Interpolation: a = b = input, the outputs are a, then b.
#define AP_SECTION(x, off, c) \
    "ldd  r16, Z+" #off "      \n\t" \
    "ldd  r17, Z+" #off "+1    \n\t" \
    "movw r18, " #x "          \n\t" \
    "sub  r18, r16             \n\t" \
    "sbc  r19, r17             \n\t" \
    "ldi  r20, " #c "          \n\t" \
    "mul  r18, r20             \n\t" \
    "mov  r18, r1              \n\t" \
    "mulsu r19, r20            \n\t" \
    "add  r0, r18              \n\t" \
    "adc  r1, r21              \n\t" \
    "add  r0, r26              \n\t" \
    "adc  r1, r27              \n\t" \
    "movw " #x ", r0           \n\t" \
    "std  Z+" #off ", r0       \n\t" \
    "std  Z+" #off "+1, r1     \n\t"
#define AP_INPUT(xl, xh, off) \
    "ldd  r26, Z+" #off "      \n\t" \
    "ldd  r27, Z+" #off "+1    \n\t" \
    "std  Z+" #off ", " #xl "  \n\t" \
    "std  Z+" #off "+1, " #xh " \n\t"
extern "C" void __attribute__((naked, used, noinline)) ap_core()
{
  asm volatile(
    "clr  r21 \n\t"
    AP_INPUT(r24, r25, 0)  AP_SECTION(r24, 2, 36)   "movw r26, r16 \n\t"  AP_SECTION(r24, 4, 187)
    AP_INPUT(r22, r23, 6)  AP_SECTION(r22, 8, 114)  "movw r26, r16 \n\t"  AP_SECTION(r22, 10, 237)
    "clr  r1  \n\t"
    "ret      \n\t");
}
static inline __attribute__((always_inline)) void halfband(int16_t& a, int16_t& b, int16_t* state)
{
  register int16_t ra asm("r24") = a; register int16_t rb asm("r22") = b;
  asm volatile("call ap_core" : "+r" (ra), "+r" (rb) : "z" (state) : "r0", "r16", "r17", "r18", "r19", "r20", "r21", "r26", "r27");
  a = ra; b = rb;
}

// Symmetrical FIR filter: acc + sum(c[k] * (x[k] + y[-1 - k])), 26 cycles per pair of taps
extern "C" void __attribute__((naked, used, noinline)) fir_core()
{
  asm volatile(
    "push r28             \n\t"
    "push r29             \n\t"
    "movw r28, r18        \n\t"
    "clr  r21             \n\t"
    "1: ld r18, X+        \n\t"
    "ld   r19, X+         \n\t"
    "ld   r1, -Y          \n\t"
    "ld   r0, -Y          \n\t"
    "add  r18, r0         \n\t"
    "adc  r19, r1         \n\t"
    "lpm  r20, Z+         \n\t"
    "mulsu r20, r18       \n\t"
    "sbc  r24, r21        \n\t"   // sign extension: carry = bit 15 of the product
    "add  r22, r0         \n\t"
    "adc  r23, r1         \n\t"
    "adc  r24, r21        \n\t"
    "muls r20, r19        \n\t"
    "add  r23, r0         \n\t"
    "adc  r24, r1         \n\t"
    "dec  r25             \n\t"
    "brne 1b              \n\t"
    "clr  r1              \n\t"
    "pop  r29             \n\t"
    "pop  r28             \n\t"
    "ret                  \n\t");
}
static inline __attribute__((always_inline)) __int24 fir(const int16_t* px, const int16_t* py, const int8_t* pc, uint8_t pairs, __int24 acc0)
{
  register __int24 acc asm("r22") = acc0;
  register uint8_t n asm("r25") = pairs;
  register const int16_t* y asm("r18") = py;
  asm volatile("call fir_core" : "+r" (acc), "+r" (n), "+r" (y), "+x" (px), "+z" (pc) :: "r0", "r20", "r21");
  return acc;
}

// Decimation in FM with filter 'Full': 31250 -> 7812.5Hz in one step. With the op-amps: -3dB at 3kHz, -7dB at 4kHz, about -50dB for a station on the
// next channel (10kHz). A narrower filter rejects that station better, but wide stations (4kHz deviation) get noisy from S7 down.
// I and Q are sampled alternately: an even number of taps for I (16) and an odd number for Q (15) gives both the same delay.
const int8_t fir_fm_i[] PROGMEM = { 2, 0, -3, -5, -1, 11, 25, 35 };    // outer to inner pair, sum = 64
const int8_t fir_fm_q[] PROGMEM = { 1, -2, -4, -3, 5, 18, 31 };        // centre = 36
#define FIR_FM_Q0  36
static uint8_t tc = 0;
#define FM_WIDE  ((mode == FM) && !filt)

void process()
{
  static int16_t ac3, y1;  // previous audio sample, previous output of the interpolation filter
  static uint8_t m, ne;    // position in the delay line, rounding error of the PWM
#ifdef CAT_STREAMING
  //while (!( UCSR0A & (1<<UDRE0)));  // wait for empty buffer
  if(cat_streaming){ uint8_t out = (ac3 >> 2) + 128; if(out == ';') out++; Serial.write(out); }  //UDR0 = (uint8_t)(ac3 + 128);   // from:  https://www.xanthium.in/how-to-avr-atmega328p-microcontroller-usart-uart-embedded-programming-avrgcc
#endif // CAT_STREAMING
#ifdef DEBUG
  numSamples += 8;
#endif
  if(_init){ ac3 = 0; for(uint8_t k = 0; k != 8; k++) rxm.s[k] = 511; _init = 0; }  // no pulse at the start
  uint16_t smp1 = smp[1], smp2 = smp[2];  // the next steps (after 16us, 32us) overwrite these before they are used below
  if(tc++ == 0) interrupts();    // the calculation takes longer than one step: allow the next steps during it, tc prevents recursion
  // Output: 7812.5 -> 15625Hz with a half-band filter, -> 31250Hz with the average of two samples; first order noise-shaping: the rounding
  // error of the 8-bit PWM is carried to the next sample
  {
    int16_t y[4];
    y[1] = y[3] = ac3 << 2;
    halfband(y[1], y[3], rxm.a[2]);
    y[0] = (y1 + y[1]) >> 1;
    y[2] = (y[1] + y[3]) >> 1;
    y1 = y[3];
    for(uint8_t k = 0; k != 4; k++){
      int16_t o = y[k] + ne;
      ne = o & 0x1f;
      pwm[k] = min(max((o >> 5) + 128, 0), 255);
    }
  }
  m = (m + 1) & 15;
  int16_t i_ac2, q_ac2;
  if(FM_WIDE){
    uint8_t k = (m & 3) * 4;
    int16_t* p = &rxm.h[1][k];
    PUT(p + 0, smp1 - 511); PUT(p + 1, smp[3] - 511); PUT(p + 2, smp[5] - 511); PUT(p + 3, smp[7] - 511);
    p = &rxm.h[0][k];
    PUT(p + 0, smp2 - 511); PUT(p + 1, smp[4] - 511); PUT(p + 2, smp[6] - 511); PUT(p + 3, smp[0] - 511);
    __int24 a = fir(p + 4, p + 20, fir_fm_i, 8, 0);
    i_ac2 = a >> ((fm_att2) ? 4 : 2);
    p = &rxm.h[1][k];
    a = fir(p + 5, p + 20, fir_fm_q, 7, (__int24)p[12] * FIR_FM_Q0);
    q_ac2 = a >> ((fm_att2) ? 4 : 2);
  } else {
    // First decimation filter, 31250 -> 15625Hz: -41dB from 12.2kHz, I and Q equal within -59dB
    int16_t* s = &rxm.s[4];
    uint16_t a = smp1, b = smp[3], c = smp[5], d = smp[7];
    int16_t u = ((int16_t)((((uint16_t)s[0] + b) << 2) + ((uint16_t)s[1] + a) * 15 + (uint16_t)s[2] * 22 - 511 * 60U)) >> 2;
    int16_t v = ((int16_t)((((uint16_t)s[2] + d) << 2) + (a + c) * 15 + b * 22 - 511 * 60U)) >> 2;
    s[0] = b; s[1] = c; s[2] = d;
    halfband(v, u, rxm.a[1]);
    q_ac2 = u + v;
    s = rxm.s;
    a = smp2, b = smp[4], c = smp[6], d = smp[0];
    u = ((int16_t)(((uint16_t)s[0] + b) + ((uint16_t)s[1] + a) * 9 + ((uint16_t)s[2] + (uint16_t)s[3]) * 20 - 511 * 60U)) >> 2;
    v = ((int16_t)(((uint16_t)s[2] + d) + ((uint16_t)s[3] + c) * 9 + (a + b) * 20 - 511 * 60U)) >> 2;
    s[0] = a; s[1] = b; s[2] = c; s[3] = d;
    halfband(v, u, rxm.a[0]);
    i_ac2 = u + v;
  }
  int16_t ac;
  if(mode == FM){  // FM, AM: no side-band rejection needed, so skip Hilbert transform
    if(fm_att2 && !FM_WIDE){ i_ac2 >>= 2; q_ac2 >>= 2; }
    ac3 = slow_dsp(demod_am_fm(i_ac2, q_ac2, FM), FM);
    tc--;
    return;
  }
  {  // remove the offset of the ADC (5Hz high-pass): it gives a whistle of 800Hz on weak AM stations, and the AGC would see it as a signal
    static __int24 di, dq;
    i_ac2 -= (int16_t)(di >> 8); di += i_ac2;
    q_ac2 -= (int16_t)(dq >> 8); dq += q_ac2;
  }
  if(mode == AM){
    uint8_t sr = att2; if(sr) sr--;
    ac = demod_am_fm(i_ac2 >> sr, q_ac2 >> sr, AM);
  } else {
    // Hilbert transform: the same all-pass chains as in the half-band filter, shifted by a quarter of the sample frequency (z^2 -> -z^2, so every
    // second pair of samples is inverted). Rejection of the other side-band 47dB from 250 to 3650Hz (a FIR filter of the same length: from 650Hz)
    static int16_t state[2][6], q1; static uint8_t n;
    uint8_t sr = att2; if(!sr) sr = 1;  // digital gain control; att2 = 0 is done afterwards, strong signals would not fit in the filter
    i_ac2 >>= sr; q_ac2 >>= sr;
    int16_t x = i_ac2, y = q1; q1 = q_ac2;
    if(++n & 2){ x = -x; y = -y; }
    halfband(x, y, state[n & 1]);
    ac = x + y;
    if(!(n & 2)) ac = -ac;
    if(!att2) ac = min(max(ac, -16000), 16000) << 1;
  }
  ac3 = slow_dsp(ac, mode);  //inverting I and Q helps dampening a feedback-loop between PWM out and ADC inputs

  tc--;
}

RX_STEP_BEGIN(1, 0)                 RX_STEP_END(sdr_rx_02) asm volatile("reti"); }
RX_STEP_BEGIN(2, 1) RX_STEP_PWM(0)  RX_STEP_END(sdr_rx_03) asm volatile("reti"); }
RX_STEP_BEGIN(3, 0)                 RX_STEP_END(sdr_rx_04) asm volatile("reti"); }
RX_STEP_BEGIN(4, 1) RX_STEP_PWM(1)  RX_STEP_END(sdr_rx_05) asm volatile("reti"); }
RX_STEP_BEGIN(5, 0)                 RX_STEP_END(sdr_rx_06) asm volatile("reti"); }
RX_STEP_BEGIN(6, 1) RX_STEP_PWM(2)  RX_STEP_END(sdr_rx_07) asm volatile("reti"); }
RX_STEP_BEGIN(7, 0)                 RX_STEP_END(sdr_rx_00) asm volatile("reti"); }
RX_STEP_BEGIN(0, 1) RX_STEP_PWM(3)  RX_STEP_END(sdr_rx_01) asm volatile("jmp process"); }
void __attribute__((naked, used, section(".vectors"))) dsp_step()  // for the transmitter: calls tx_ptr()
{
  asm volatile("in r30, %0 \n\t in r31, %1 \n\t jmp tx_isr" :: "I" (_SFR_IO_ADDR(GPIOR1)), "I" (_SFR_IO_ADDR(GPIOR2)));
}

ISR(TIMER2_COMPA_vect, ISR_NAKED)  // Timer2 COMPA interrupt
{
  asm volatile("out %1, r30 \n\t out %2, r31 \n\t in r30, %0 \n\t ldi r31, 0 \n\t ijmp"
    :: "I" (_SFR_IO_ADDR(GPIOR0)), "I" (_SFR_IO_ADDR(GPIOR1)), "I" (_SFR_IO_ADDR(GPIOR2)));
}

#pragma GCC pop_options  // end of DSP section
