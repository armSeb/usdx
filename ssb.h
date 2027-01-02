// SSB transmitter: microphone sample -> amplitude and phase, in assembler
#pragma once

// SSB is sent as a polar signal: the amplitude goes to the PA bias (PWM) and the frequency to the SI5351.
struct ssb_t {
  int16_t dc;                // 0: high-pass
  int16_t x1, x2, ya, y1, y2;  // 2, 4, 6, 8, 10: low-pass
  int16_t i1;                // 12: Q one sample ago
  uint16_t ph1;              // 14: previous phase
  uint8_t odd;               // 16
  uint8_t gain;              // 17: microphone gain / 256, set by ssb_level()
  uint8_t amp;               // 18: amplitude, 128 = full output, before compressor and PA curve
  int16_t p[2][5];           // 19: all-pass filters for even and odd samples
} ssb_s;

#define SSB_BIAS  96    // residual carrier, -27dB: without voice the frequency stays at the dial frequency instead of following the noise
#define SSB_CLIP  8000  // input limit, 12dB above full output (2032)

// Microphone gain for TX Drive 0..8 in steps of 4..5dB: number of doublings and factor / 256. Fixed gain, no automatic gain. It has to be here:
// the frequency does not depend on the level of the signal, and as the PA is never completely off, noise would be heard whatever its amplitude.
const uint8_t ssb_gain[] PROGMEM = { 0, 80,  0, 144,  1, 128,  1, 208,  2, 164,  3, 130,  3, 204,  4, 163,  2, 164 };

#define _S(x)  #x
#define S_(x)  _S(x)
// Multiplication h:l = (h:l * m) >> 8 without changing r27 = 0
#define MUL8_(h, l, m)  "mul " l ", " m " \n\t mov " l ", r1 \n\t mulsu " h ", " m " \n\t add " l ", r0 \n\t adc r1, r27 \n\t mov " h ", r1 \n\t"
#define LD_(h, l, a)    "ldd " l ", Z+" S_(a) " \n\t ldd " h ", Z+" S_(a) "+1 \n\t"
#define ST_(h, l, a)    "std Z+" S_(a) ", " l " \n\t std Z+" S_(a) "+1, " h " \n\t"
#define ADDM_(h, l, a)  "ldd r0, Z+" S_(a) " \n\t add " l ", r0 \n\t ldd r0, Z+" S_(a) "+1 \n\t adc " h ", r0 \n\t"
#define SUBM_(h, l, a)  "ldd r0, Z+" S_(a) " \n\t sub " l ", r0 \n\t ldd r0, Z+" S_(a) "+1 \n\t sbc " h ", r0 \n\t"
#define ASR_(h, l)      "asr " h " \n\t ror " l " \n\t"
#define LSL_(h, l)      "lsl " l " \n\t rol " h " \n\t"
#define NEG_(h, l)      "com " h " \n\t neg " l " \n\t sbci " h ", 255 \n\t"
// One step of the CORDIC: i r25:r24 (unsigned), q r23:r22, phase r21:r20; SI, SQ: shift of i (r19:r18) and q (r1:r0)
#define CORDIC_(SQ, SI, a) \
  "movw r18, r24 \n\t movw r0, r22 \n\t" SQ SI \
  "sbrc r23, 7 \n\t rjmp 1f \n\t" \
  "add r24, r0 \n\t adc r25, r1 \n\t sub r22, r18 \n\t sbc r23, r19 \n\t subi r20, lo8(-" S_(a) ") \n\t sbci r21, hi8(-" S_(a) ") \n\t rjmp 2f \n" \
  "1: sub r24, r0 \n\t sbc r25, r1 \n\t add r22, r18 \n\t adc r23, r19 \n\t subi r20, lo8(" S_(a) ") \n\t sbci r21, hi8(" S_(a) ") \n" \
  "2: \n\t"
#define SQ1_  "asr r1  \n\t ror r0  \n\t"
#define SI1_  "lsr r19 \n\t ror r18 \n\t"
#define DIV_  "lsl r22 \n\t rol r23 \n\t cp r22, r24 \n\t cpc r23, r25 \n\t brcs 1f \n\t sub r22, r24 \n\t sbc r23, r25 \n" "1: rol r18 \n\t"

uint16_t __attribute__((naked, noinline)) ssb(int16_t in)  // in: microphone sample (-2048..2047); returns the phase step + TX_NEG, sets ssb_s.amp and tx (noise gate)
{
  asm volatile(
    "ldi  r30, lo8(%[s])  \n\t"
    "ldi  r31, hi8(%[s])  \n\t"
    "clr  r27             \n\t"
    // high-pass 78Hz: x = 2 * in - dc / 4; dc += x / 4
    LD_("r21", "r20", 0)
    "movw r22, r20        \n\t"
    ASR_("r23", "r22") ASR_("r23", "r22")
    LSL_("r25", "r24")
    "sub  r24, r22        \n\t"
    "sbc  r25, r23        \n\t"
    "movw r22, r24        \n\t"
    ASR_("r23", "r22") ASR_("r23", "r22")
    "add  r20, r22        \n\t"
    "adc  r21, r23        \n\t"
    ST_("r21", "r20", 0)
    // elliptic low-pass 3.2kHz: two all-pass filters in parallel, ya = (x - ya1) * K1 + x1 and y = (x - y2) * K2 + (x1 - y1) * (1 + K3) + x2
    LD_("r23", "r22", 2)           // x1
    ST_("r25", "r24", 2)
    "movw r20, r24        \n\t"
    SUBM_("r21", "r20", 6)
    SUBM_("r25", "r24", 10)
    "ldi  r18, 125        \n\t"    // K1
    MUL8_("r21", "r20", "r18")
    "add  r20, r22        \n\t"
    "adc  r21, r23        \n\t"
    ST_("r21", "r20", 6)
    "movw r18, r24        \n\t"
    LD_("r25", "r24", 4)           // x2
    ST_("r23", "r22", 4)
    LD_("r21", "r20", 8)
    ST_("r21", "r20", 10)
    "sub  r22, r20        \n\t"
    "sbc  r23, r21        \n\t"
    "add  r24, r22        \n\t"
    "adc  r25, r23        \n\t"
    "ldi  r20, 200        \n\t"    // K2
    MUL8_("r19", "r18", "r20")
    "add  r24, r18        \n\t"
    "adc  r25, r19        \n\t"
    "ldi  r20, 142        \n\t"    // K3
    MUL8_("r23", "r22", "r20")
    "add  r24, r22        \n\t"
    "adc  r25, r23        \n\t"
    ST_("r25", "r24", 8)
    ADDM_("r25", "r24", 6)
    // gain
    "lds  r20, %[drive]   \n\t"
    "lsl  r20             \n\t"
    "ldi  r30, lo8(%[g])  \n\t"
    "ldi  r31, hi8(%[g])  \n\t"
    "add  r30, r20        \n\t"
    "adc  r31, r27        \n\t"
    "lpm  r19, Z+         \n\t"
    "lds  r18, %[s]+17    \n\t"
    "rjmp 2f              \n"
    "1: lsl r24           \n\t"
    "rol  r25             \n\t"
    "brvs 3f              \n"
    "2: dec r19           \n\t"
    "brpl 1b              \n\t"
    "rjmp 4f              \n"
    "3: ldi r25, 127      \n\t"    // overflow
    "brcc 4f              \n\t"
    "ldi  r25, 128        \n"
    "4: movw r20, r24     \n\t"
    MUL8_("r21", "r20", "r18")
    "movw r24, r20        \n\t"
    "ldi  r19, hi8(%[clip]) \n\t"
    "cpi  r24, lo8(%[clip]) \n\t"
    "cpc  r25, r19        \n\t"
    "brlt 1f              \n\t"
    "ldi  r24, lo8(%[clip]) \n\t"
    "ldi  r25, hi8(%[clip]) \n"
    "1: ldi r19, hi8(-(%[clip])) \n\t"
    "cpi  r24, lo8(-(%[clip])) \n\t"
    "cpc  r25, r19        \n\t"
    "brge 1f              \n\t"
    "ldi  r24, lo8(-(%[clip])) \n\t"
    "ldi  r25, hi8(-(%[clip])) \n"
    "1:                   \n\t"
    // Two all-pass filters with a phase difference of 90 degrees at 80..3000Hz (other sideband: -40dB). Every section:
    // y[n] = a * (x[n] + y[n-2]) - x[n-2], hence even and odd samples have their own states: input and outputs two samples ago.
    "ldi  r30, lo8(%[s]+19) \n\t"
    "ldi  r31, hi8(%[s]+19) \n\t"
    "lds  r19, %[s]+16    \n\t"
    "ldi  r20, 10         \n\t"
    "eor  r19, r20        \n\t"
    "sts  %[s]+16, r19    \n\t"
    "add  r30, r19        \n\t"
    "adc  r31, r27        \n\t"
    LD_("r21", "r20", 2)
    "movw r22, r20        \n\t"
    "add  r20, r24        \n\t"
    "adc  r21, r25        \n\t"
    "ldi  r18, 48         \n\t"
    MUL8_("r21", "r20", "r18")
    SUBM_("r21", "r20", 0)
    ST_("r21", "r20", 2)
    ADDM_("r21", "r20", 4)
    "ldi  r18, 202        \n\t"
    MUL8_("r21", "r20", "r18")
    "sub  r20, r22        \n\t"
    "sbc  r21, r23        \n\t"
    ST_("r21", "r20", 4)           // I
    LD_("r21", "r20", 6)
    "movw r22, r20        \n\t"
    "add  r20, r24        \n\t"
    "adc  r21, r25        \n\t"
    "ldi  r18, 136        \n\t"
    MUL8_("r21", "r20", "r18")
    SUBM_("r21", "r20", 0)
    ST_("r25", "r24", 0)
    ST_("r21", "r20", 6)
    ADDM_("r21", "r20", 8)
    "ldi  r18, 241        \n\t"
    MUL8_("r21", "r20", "r18")
    "sub  r20, r22        \n\t"
    "sbc  r21, r23        \n\t"
    ST_("r21", "r20", 8)
    LD_("r25", "r24", 4)
    "lds  r22, %[s]+12    \n\t"    // Q is one sample older
    "lds  r23, %[s]+13    \n\t"
    "sts  %[s]+12, r20    \n\t"
    "sts  %[s]+13, r21    \n\t"
    "subi r24, lo8(-(%[bias])) \n\t"
    "sbci r25, hi8(-(%[bias])) \n\t"
    // Angle and amplitude: half-plane, four steps of a CORDIC, the rest (below 7 degrees) is q / i
    "ldi  r20, 0          \n\t"
    "ldi  r21, 0          \n\t"
    "sbrs r25, 7          \n\t"
    "rjmp 1f              \n\t"
    NEG_("r25", "r24")
    NEG_("r23", "r22")
    "ldi  r21, 128        \n"
    "1:                   \n\t"
    // noise gate: i + |q| above the threshold?
    "movw r18, r22        \n\t"
    "sbrs r19, 7          \n\t"
    "rjmp 1f              \n\t"
    NEG_("r19", "r18")
    "1: add r18, r24      \n\t"
    "adc  r19, r25        \n\t"
    "subi r18, lo8(%[bias]) \n\t"
    "sbci r19, hi8(%[bias]) \n\t"
    "lds  r0, %[thr]      \n\t"
    "ldi  r26, 40         \n\t"
    "mul  r0, r26         \n\t"
    "lds  r26, %[tx]      \n\t"
    "cp   r18, r0         \n\t"
    "cpc  r19, r1         \n\t"
    "brlt 2f              \n\t"
    "cpi  r26, 2          \n\t"    // voice: at tx <= 1 the carrier is off, so it must be switched on again (255). Hangtime = 254 samples = 33ms
    "ldi  r26, 254        \n\t"
    "brsh 3f              \n\t"
    "ldi  r26, 255        \n\t"
    "rjmp 3f              \n"
    "2: tst r26           \n\t"
    "breq 3f              \n\t"
    "dec  r26             \n"
    "3: sts %[tx], r26    \n\t"
    // weak signals: more resolution
    "clt                  \n\t"
    "cpi  r25, 6          \n\t"
    "brsh 1f              \n\t"
    "mov  r19, r23        \n\t"
    "subi r19, -6         \n\t"
    "cpi  r19, 12         \n\t"
    "brsh 1f              \n\t"
    "set                  \n\t"
    LSL_("r25", "r24") LSL_("r25", "r24") LSL_("r25", "r24")
    LSL_("r23", "r22") LSL_("r23", "r22") LSL_("r23", "r22")
    "1:                   \n\t"
    CORDIC_("", "", 8192)
    CORDIC_(SQ1_, SI1_, 4836)
    CORDIC_(SQ1_ SQ1_, SI1_ SI1_, 2555)
    CORDIC_(SQ1_ SQ1_ SQ1_, SI1_ SI1_ SI1_, 1297)
    "mov  r26, r23        \n\t"
    "sbrs r23, 7          \n\t"
    "rjmp 1f              \n\t"
    NEG_("r23", "r22")
    "1:                   \n\t"
    LSL_("r23", "r22") LSL_("r23", "r22") LSL_("r23", "r22")
    "ldi  r18, 255        \n\t"
    DIV_ DIV_ DIV_ DIV_ DIV_ DIV_
    "com  r18             \n\t"    // 512 * q / i
    "ldi  r19, 41         \n\t"
    "mul  r18, r19        \n\t"
    "lsr  r1              \n\t"
    "ror  r0              \n\t"
    "sbrc r26, 7          \n\t"
    "rjmp 1f              \n\t"
    "add  r20, r0         \n\t"
    "adc  r21, r1         \n\t"
    "rjmp 2f              \n"
    "1: sub r20, r0       \n\t"
    "sbc  r21, r1         \n"
    "2:                   \n\t"
    // amplitude: i / 26
    "brts 2f              \n\t"
    "ldi  r18, 10         \n\t"
    "mul  r25, r18        \n\t"
    "mov  r19, r0         \n\t"
    "tst  r1              \n\t"
    "brne 1f              \n\t"
    "mul  r24, r18        \n\t"
    "add  r19, r1         \n\t"
    "brcc 3f              \n"
    "1: ldi r19, 255      \n\t"
    "rjmp 3f              \n"
    "2: ldi r18, 157      \n\t"
    "mul  r25, r18        \n\t"
    "lsl  r0              \n\t"
    "rol  r1              \n\t"
    "mov  r19, r1         \n"
    "3: sts %[s]+18, r19  \n\t"
    // phase step
    "movw r24, r20        \n\t"
    "lds  r18, %[s]+14    \n\t"
    "lds  r19, %[s]+15    \n\t"
    "sts  %[s]+14, r20    \n\t"
    "sts  %[s]+15, r21    \n\t"
    "subi r24, lo8(-(%[neg])) \n\t"
    "sbci r25, hi8(-(%[neg])) \n\t"
    "sub  r24, r18        \n\t"
    "sbc  r25, r19        \n\t"
    "clr  r1              \n\t"
    "ret                  \n\t"
    :: [s] "i" (&ssb_s), [drive] "i" (&drive), [g] "i" (ssb_gain), [clip] "n" (SSB_CLIP), [bias] "n" (SSB_BIAS), [thr] "i" (&vox_thresh), [tx] "i" (&tx), [neg] "n" (TX_NEG));
}
