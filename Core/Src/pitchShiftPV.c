/*
 * pitchShiftPV.c - octaver: FFT analysis + peak tracking + oscillator bank.
 *
 *   pvTask: per hop one 4096 analysis FFT (all past samples), peaks tracked by
 *   frequency into pvTrk[]; a long-window analysis splits close pairs.
 *   I2S ISR (pv_render): one sine oscillator per tracked partial and voice.
 *
 *   Design, measurements and tuning: docs/ARCHITECTURE.md section 7.
 */

#include "main.h"

#if PE_PV

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#define ARM_MATH_CM7
#include "arm_math.h"
#include "pitchShiftPV.h"

/* ---- parameters ---- */

/* Parameters: docs/ARCHITECTURE.md 7.3. */
#define PV_ANA           4096                  /* analysis FFT + window (1024 / 2048 / 4096) */
#define PV_HOP           128                   /* analysis period (power of two); must fit its cycle budget (pvDiag.lagMax 1) */

#define PV_ANA_BINS      (PV_ANA / 2 + 1)      /* 2049 @ 4096 */
#define PV_IRING         16384                 /* input ring, power of two: >> PV_ANA + task-burst slack */

#define PV_MAX_BACKLOG    3                    /* more hops behind -> skip ahead + resync (7.7) */

#define PV_TWO_PI        6.28318530717958648f
#define PV_EXP_ADV       (PV_TWO_PI * (float) PV_HOP / (float) PV_ANA)  /* phase a bin-centre sinusoid advances per hop: k * PV_EXP_ADV */

#define PV_PEAK_FLOOR_REL 0.01f              /* base peak threshold as a fraction of the frame max. The effective per-bin floor is PV_FLOOR_TILT below. */

/* Frequency-weighted relative floor, noise floor, birth hysteresis: 7.4. */
#define PV_FLOOR_TILT    1
#define PV_FLOOR_LO_HZ   50.0f    /* below: full-sensitivity factor */
#define PV_FLOOR_HI_HZ   2500.0f  /* above: full-strict factor */
#define PV_FLOOR_LO_MULT 0.01f    /* floor < LO_HZ = PV_PEAK_FLOOR_REL * this */
#define PV_FLOOR_HI_MULT 3.0f     /* floor > HI_HZ = PV_PEAK_FLOOR_REL * this */

#define PV_NOISE_REL     5.0f     /* peak must exceed the noise level (median of 64 bins) by this (amplitude) */
#define PV_ABS_FLOOR_AMP 0.0001f  /* absolute floor, partial amplitude (-80 dBFS) */
#define PV_BIRTH_HYST    2.0f     /* a new track needs this x the noise floor; continuing needs 1x */

/* Close pairs: long-window split with its gates, 7.5d. 0 = off. */
#define PV_HIRES_SPLIT    1
#define PV_HR_N           448        /* decimated samples per long window */
#define PV_HR_FFT         512
#define PV_HR_EVERY       16         /* refresh period in hops (~43 ms) */
#define PV_HR_PEAKS       24         /* max peaks per band */
#define PV_HR_REL         0.02f      /* long-window peak threshold relative to the band's strongest bin */
#define PV_HR_ABS_AMP     0.0002f    /* long-window peaks below this amplitude (-74 dBFS) are ignored */
#define PV_HR_WIN_BINS    2.0f       /* a 4096 lobe takes long-window peaks within this many 4096 bins */
#define PV_HR_YOUNG_RATIO 0.5f     /* young gate: no split below this long-window / lobe amplitude ratio */
#define PV_HR_MOVE_LO     1.1f       /* transition gate, band 0: peak new, rising or falling by more than this per refresh */
#define PV_HR_MOVE_HI     1.2f       /* transition gate, band 1: peak new or rising by more than this */
/* Motion gate: a strong long-window peak that moved in frequency since the last
 * refresh = bend / vibrato / slide. The ~300 ms window then still holds the old
 * pitch, its split / injection would add a partial at a stale or averaged pitch
 * next to the moving one (bursts, DI_BENDS reamp). -> the whole band neither
 * splits nor injects for PV_HR_MOTION_HOLD refreshes. */
#define PV_HR_MOTION_BINS 0.2f       /* frequency change per refresh (long-window bins) that counts as motion */
#define PV_HR_MOTION_REL  0.25f      /* only peaks above this x the band's strongest one decide */
#define PV_HR_MOTION_HOLD 8          /* refreshes (~340 ms, > the window) the band stays gated after motion */
#define PV_INJECT_LIMIT   1.5f       /* injected peak <= this x the local 4096 magnitude */
#define PV_STOP_RATIO     0.25f      /* stop state: strongest bin below this x its peak hold (-12 dB) */
#define PV_STOP_HOLD_DECAY 0.982f    /* per hop: ~150 ms peak hold */

/* Peak tracking (7.5). */
#define PV_MAX_TRK        64                  /* max simultaneously tracked partials */
#define PV_TRK_TOL_BINS   1.0f                /* steady-state frequency match tolerance (bins) */
#define PV_TRK_YOUNG_HOPS 16                  /* wider tolerance for this many hops after birth */
#define PV_TRK_YOUNG_TOL  3.0f                /* young-track match tolerance = PV_TRK_TOL_BINS * this */
#define PV_TRK_MISS       6                   /* processed hops without a match -> fade the track out (skipped/resync hops don't count) */
#define PV_TRK_KILL      (PV_TRK_MISS + 12)   /* processed hops without a match -> free the slot (amplitude is ~off by then) */

/* Oscillator bank in the ISR (7.5b). */
#define PV_OSC_MAX        64                  /* oscillators the ISR runs (the loudest tracks) - hard cap on ISR load.
                                               * = PV_MAX_TRK: every track keeps its oscillator. With 32, bends (new tracks
                                               * while the old ones fade) overflowed the shortlist: a dropped track stops dead,
                                               * a re-entering one restarts at full level with a wound-forward phase -> clicks
                                               * (DI_BENDS reamp, 3/s). The hybrid ISR (down voice only) has the headroom. */
#define PV_RENDER_MAX     16                  /* max samples per pv_render() call (I2S block) */
#define PV_SIN_N         2048                 /* sine LUT size (power of two). Bigger = less interpolation distortion, more DTCM. */
#define PV_AMP_SCALE     (4.0f / (float) PV_ANA)   /* analysis magnitude (~A*PV_ANA/4, lobe-corrected) -> oscillator amplitude A */
#define PV_OSC_NYQ       3.04f                /* upper frequency (rad/sample); a partial shifted past this is muted for that voice (alias guard) */
#define PV_AMP_K         0.1f                 /* per-sample one-pole amplitude ramp (~1 ms): within PV_AMP_FAST_HOPS of an attack */
/* Outside attacks every amplitude move is slow: partials born / dying mid-chord
 * (and short-lived junk tracks) fade instead of switching (crackle in chords and
 * power chords, DI_short reamps H1/H5 vs the Pitch Fork), level updates per hop
 * no longer step. */
#define PV_AMP_K_SLOW    0.004f               /* ~5 ms time constant */
#define PV_AMP_FAST_HOPS 24                   /* fast ramp for the first ~64 ms of a track born at an attack (attack detector, PV_AC_ONSET_*) */

#define PV_BIRTH_PHASE   1        /* new oscillators start at the partial's measured phase (0: phase 0), 7.5 */

/* Attack compensation (7.5): divide young partials by the window-fill curve. */
#define PV_ATTACK_COMP   1
#define PV_AC_G_MIN      1.15f    /* hop-to-hop magnitude ratio below which a new partial is not treated as window-filling */
#define PV_AC_MAX        10.0f    /* maximum boost (+20 dB) */
#define PV_AC_X_END      0.9f     /* stop compensating at ~90 % window fill */
/* Onset gate: only tracks born shortly after a real attack (strongest bin up by
 * PV_AC_ONSET_RISE within PV_AC_ONSET_LAG hops) get the boost. Partials re-born
 * mid-note (bends, vibrato) are no attack and would burst by up to +20 dB. */
#define PV_AC_ONSET_RISE 1.4f     /* +3 dB */
#define PV_AC_ONSET_LAG  4        /* hops (~11 ms) */
#define PV_AC_ONSET_HOPS 32       /* births up to ~85 ms after the onset count as attack */

/* ---- output ---- */
#define PV_OUT_GAIN      1.0f                 /* master gain, both voices (gain staging: section 9) */
#define PV_GAIN_DOWN     1.0f                 /* per-voice drive into the soft clipper */
#define PV_GAIN_UP       1.0f

/* Per-partial "formant" EQ (7.5c); control points in pv_init. */
#define PV_EQ            0
#define PV_EQ_N          32                   /* LUT points (log-frequency) */
#define PV_EQ_FLO_HZ     25.0f
#define PV_EQ_FHI_HZ     12000.0f

#define PV_TRIG_EXACT    0        /* 1 = libm atan2f instead of the polynomial (A/B test), 7.4 */

/* ---- state ---- */

/* Hot buffers in DTCM: 0 wait states, off the AXI bus, no cache-miss latency or
 * warm-up. .dtcm_bss is NOLOAD -> pv_init() memsets everything. */
#define PV_DTCM __attribute__((section(".dtcm_bss")))

/* PV_ANA 4096 doesn't leave room for everything in DTCM (128 KB):
 *   DTCM     - FFT scratch (strided butterflies) + the per-bin analysis arrays
 *              the peak/track code hits randomly.
 *   PV_BINBUF (D-cached AXI) - window + track / shortlist buffers that are only
 *              swept sequentially; the D-cache streams these fine. */
#define PV_BINBUF

static PV_DTCM arm_rfft_fast_instance_f32 pvFftA;   /* forward, PV_ANA */

static PV_BINBUF float anaWin[PV_ANA];

static float             pvInRing[PV_IRING];  /* AXI; sequential sweep per hop + ISR writes only */
static volatile uint32_t pvW        = 0;      /* input samples written (ISR) */
static volatile uint32_t pvHopReady = 0;      /* hop boundaries produced (ISR) */
static uint32_t          pvHopDone  = 0;      /* hops processed (task) */
static volatile uint8_t  pvSteady   = 0;      /* task has drained the startup burst -> the ISR may synthesise (no burst artefacts) */

/* Diagnostics (Live Expression pvDiag, 7.6). In DTCM: not D-cached, so the
 * debugger sees current values. "Recent" fields reset every PV_DIAG_WINDOW hops. */
#define PV_DIAG_WINDOW 1024
typedef struct {
	uint32_t hops;        /* full analysis hops since boot */
	uint32_t cycFft;      /* last full hop, wall-clock cycles (incl. ISR preemption): window + FFT ... */
	uint32_t cycPeaks;    /* ... |X|^2, noise level, peak list ... */
	uint32_t cycTrk;      /* ... matching, targets + EQ, shortlist */
	uint32_t skips;       /* backlog-cap skips since boot (1 at startup is normal; steady climb = analysis too slow) */
	uint32_t hopCyc;      /* cycles of the last full hop (budget PV_HOP * 480e6 / SAMPLERATE ~ 1.28 M) */
	uint32_t hopCycMax;   /* recent worst hop */
	uint32_t lagMax;      /* recent worst backlog in hops (1 = always in time) */
	uint32_t trkActive;   /* active tracks */
	uint32_t oscN;        /* oscillators the ISR runs (<= PV_OSC_MAX) */
	uint32_t oscDrop;     /* times a track fell out of the ISR shortlist since boot (churn -> buzz / jumping) */
	uint32_t births;      /* tracks born since boot (a held chord should add ~none) */
	uint32_t deaths;      /* tracks freed since boot */
	uint32_t jumps;       /* matched updates where a settled track moved > 0.5 bin in one hop (assignment swaps) */
	uint32_t hrN;         /* long-window peaks in the current list (both bands) */
	uint32_t splits;      /* 4096 lobes split into >= 2 partials, since boot */
	uint32_t injected;    /* long-window peaks added without a 4096 peak, since boot */
	uint32_t hrYoung;     /* lobes not split because the note is too new for the long window, since boot */
	uint32_t hrMoving;    /* lobes not split because a long-window peak in it is in transition, since boot */
	uint32_t hrMotion;    /* band refreshes gated by the motion gate (bend / vibrato / slide), since boot */
	uint32_t stopped;     /* 1 = in the "note stopping" state (no split / injection) */
	uint32_t peaks;       /* peaks found in the last hop */
	uint32_t peaksCapped; /* peaks in the last hop beyond the PV_MAX_TRK list (the highest ones are lost) */
	uint32_t noisePpm;    /* noise level (median bin) as partial amplitude, ppm of full scale */
	uint32_t isrLast;     /* cycles of the last I2S callback (budget: BUFFER_SIZE/4 frames x ~10 000, = 80 000 at 8 frames) */
	uint32_t isrMax;      /* recent worst callback */
	float    isrAvg;      /* average callback cycles (CPU share of the ISR = isrAvg / (BUFFER_SIZE/4 x ~10 000)) */
	float    clipInDn;    /* recent peak |x| into the down voice's soft clipper (> ~0.5: audible saturation) */
	float    clipInUp;    /* same, up voice */
	uint32_t clipCntDn;   /* recent samples with |x| > 1 into the down voice's clipper (hard saturation) */
	uint32_t clipCntUp;   /* same, up voice */
	float    inPeak;      /* recent peak |input| after the high-pass (1.0 = ADC full scale) */
	float    outPeak;     /* recent peak |mix| before the output limiter / clamp (> 1.0 = would clip at the DAC) */
	uint32_t adcClips;    /* recent input samples at ADC full scale (the converter clips: input level too hot, analog) */
	float    limGain;     /* recent lowest output-limiter gain (1.0 = never limiting; 0.5 = -6 dB) */
} PvDiag;
volatile PvDiag pvDiag __attribute__((section(".dtcm_bss")));

#define PV_CYC()  (DWT->CYCCNT)

/* FFT in/out: DTCM (the strided butterfly accesses benefit most). */
static PV_DTCM float   pvFrame[PV_ANA];       /* forward-FFT in (windowed frame) */
static PV_DTCM float   pvSpec[PV_ANA];        /* forward-FFT out (packed) */
static PV_DTCM float   pvPrevSpec[PV_ANA];    /* previous hop's spectrum: phase advance per bin from S * conj(Sprev) */

/* |X|^2 per bin: the peak search runs on it (same ordering as |X|, no sqrt);
 * sqrt and atan2 only for the peaks. */
static PV_DTCM  float   pvMag2[PV_ANA_BINS];
static PV_BINBUF float  pvBinFloor[PV_ANA_BINS];   /* per-bin threshold SQUARED: peak if |X|^2 > max|X|^2 * pvBinFloor[k] (built in pv_init) */
static float            pvAbsFloorMag2;            /* PV_ABS_FLOOR_AMP as |X|^2 */

/* One tracked partial. */
typedef struct {
	float   freq;      /* last input frequency (rad/sample) - the match key */
	float   amp;       /* partial amplitude (lobe-corrected analysis magnitude, ~ A*PV_ANA/4) */
	/* --- oscillator bank, per voice (time domain) --- */
	float   oPhDn, oPhUp;   /* running oscillator phase [0, 2pi) */
	float   oFrDn, oFrUp;   /* phase increment/sample = freq*ratio (0 = past Nyquist -> muted) */
	float   oAmDn, oAmUp;   /* current amplitude (output scale), ramped toward target each hop */
	float   oTgDn, oTgUp;   /* target amplitude */
	float   oK;             /* amplitude ramp coefficient per sample (PV_AMP_K while it is a fresh attack partial, PV_AMP_K_SLOW otherwise) */
	uint8_t active;
	uint8_t onsetBorn; /* born within PV_AC_ONSET_HOPS of an attack: fast ramp for its first PV_AMP_FAST_HOPS */
	uint8_t miss;      /* hops since the last match */
	uint8_t age;       /* hops since birth (for the wider young-track tolerance), saturates at 255 */
#if PV_ATTACK_COMP
	uint8_t acOn;      /* attack compensation running for this track */
	uint8_t acArm;     /* born last hop: estimate the window-fill position at the next match */
	float   acX;       /* estimated window-fill position of the current hop, 0..1 */
#endif
} PvTrack;
static PV_BINBUF PvTrack pvTrk[PV_MAX_TRK];
static PV_BINBUF float   pvPkFreq[PV_MAX_TRK];   /* this hop's peak list */
static int              pvPkN;
static PV_BINBUF float   pvPkAmp[PV_MAX_TRK];
static PV_BINBUF float   pvPkPh0[PV_MAX_TRK];   /* the partial's phase at the frame's first sample (rad) */
static PV_BINBUF uint8_t pvPkBirth[PV_MAX_TRK]; /* clear of the noise floor by PV_BIRTH_HYST: may start a track */
static uint32_t          pvPkDrop;               /* peaks this hop that did not fit the list */
static inline void pv_pk_add(float f, float amp, float ph0, uint8_t birth) {
	if (pvPkN >= PV_MAX_TRK) { pvPkDrop++; return; }
	pvPkFreq[pvPkN]  = f;
	pvPkAmp[pvPkN]   = amp;
	pvPkPh0[pvPkN]   = ph0;
	pvPkBirth[pvPkN] = birth;
	pvPkN++;
}

/* Sine LUT [0, 2pi], one extra cell for the linear interpolation. always_inline:
 * at -O0 a plain `static inline` is NOT inlined -> a real bl per track per sample
 * in the ISR -> ISR overrun. */
static PV_DTCM float pvSin[PV_SIN_N + 1];
__attribute__((always_inline)) static inline float pv_sin_lut(float ph) {   /* ph normally in [0, 2pi) */
	float f = ph * ((float) PV_SIN_N / PV_TWO_PI);
	int   i = (int) f;                                                /* ph >= 0 -> i >= 0 */
	if (i > PV_SIN_N - 1) i = PV_SIN_N - 1;                           /* ph rounding to 2pi */
	float t = f - (float) i;
	return pvSin[i] + t * (pvSin[i + 1] - pvSin[i]);
}

/* Soft clipper (tanh-Pade): unity slope at 0, asymptotic +-1, soft knee. */
__attribute__((always_inline)) static inline float pv_softclip(float x) {
	if (x >  3.0f) return  1.0f;
	if (x < -3.0f) return -1.0f;
	float x2 = x * x;
	return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

#if PV_ATTACK_COMP
/* pvAcG[j] = r(x_j + dx) / r(x_j): the hop-to-hop magnitude ratio of a window
 * fill at position x_j (decreasing in x). Built in pv_init. */
#define PV_AC_N     64
#define PV_AC_XMAX  0.6f
#define PV_AC_DX    ((float) PV_HOP / (float) PV_ANA)
static float pvAcX[PV_AC_N], pvAcG[PV_AC_N];
static inline float pv_ac_r(float x) { return x - sinf(PV_TWO_PI * x) / PV_TWO_PI; }
/* Ratio of two consecutive hops -> fill position at the later hop, or -1 if the
 * partial does not grow like a window fill. */
static float pv_ac_estimate(float g) {
	if (g < PV_AC_G_MIN) return -1.0f;
	for (int j = 0; j < PV_AC_N; j++)
		if (g >= pvAcG[j]) return pvAcX[j] + PV_AC_DX;
	return -1.0f;
}
#endif

#if PV_EQ
/* Per-partial EQ LUTs (gain over log-frequency, rad/sample), built in pv_init
 * from the control points. Applied in the task once per track per hop - one
 * logf/track is cheap enough. */
static PV_DTCM float pvEqDn[PV_EQ_N];
static PV_DTCM float pvEqUp[PV_EQ_N];
static float pvEqLo, pvEqRange;               /* log2(f_lo_rad), log2(f_hi/f_lo) */
/* log2 for the EQ index: exponent + cubic on the mantissa, |err| < 0.0014
 * octave (newlib-nano's log2f is slow; 2 calls per track per hop). x > 0. */
static inline float pv_fast_log2(float x) {
	union { float f; uint32_t u; } v = { x };
	float e = (float) ((int32_t) ((v.u >> 23) & 0xFFu) - 127);
	v.u = (v.u & 0x007FFFFFu) | 0x3F800000u;                          /* mantissa in [1, 2) */
	float m = v.f;
	return e + ((0.15391353f * m - 1.02949275f) * m + 3.01073029f) * m - 2.13381654f;
}
static inline float pv_eq_lut(const float *lut, float frad) {
	float x = (pv_fast_log2(frad) - pvEqLo) * ((float) (PV_EQ_N - 1) / pvEqRange);
	if (x <= 0.0f) return lut[0];
	if (x >= (float) (PV_EQ_N - 1)) return lut[PV_EQ_N - 1];
	int   i = (int) x;
	float t = x - (float) i;
	return lut[i] + t * (lut[i + 1] - lut[i]);
}
#endif

/* Lobe amplitude correction for the peak list: parabolic approximation of the
 * Hann window |H(d)| for |d| <= 0.5 (d = the peak's sub-bin offset). */
static inline float pv_hann_lobe(float x) {
	x = fabsf(x);
	return (x <= 0.5f) ? (1.0f - 0.72f * x * x) : 0.68f;   /* H(0.5) ~ 0.68 */
}

static float pvGainDn, pvGainUp;              /* PV_OUT_GAIN * PV_GAIN_{DOWN,UP} */

/* Shortlist of track indices the ISR synthesises (the PV_OSC_MAX loudest).
 * Filled by the task each hop -> ISR load hard-capped at PV_OSC_MAX*2 sines/sample. */
static PV_BINBUF uint8_t  pvOscList[PV_OSC_MAX];
static volatile uint8_t   pvOscN = 0;
static uint8_t            pvOscMember[PV_MAX_TRK];   /* task-only: was the track in the list last hop? (hysteresis) */
static uint32_t           pvTrkHop[PV_MAX_TRK];      /* task-only: hop in which the track's phase was last current */

static StaticTask_t pvTaskTCB;
static PV_BINBUF StackType_t pvTaskStack[1536];  /* 6 KB; D-cached AXI */
static TaskHandle_t pvTaskHandle;
static BaseType_t   pvWoken;                  /* ISR context only - not volatile (like wsWoken) */

static void pv_process_hop(uint32_t endSample, int resync);
static void StartPvTask(void *argument);

/* ---- trig ---- */

#if PV_TRIG_EXACT

static inline float pv_atan2f(float y, float x) { return atan2f(y, x); }

#else

/* atan2 via atan on [0, 1] (Abramowitz & Stegun 4.4.49, |err| < 2e-8 in exact
 * arithmetic, ~1e-7 rad in float). z = ay/ax or ax/ay, the denominator is
 * non-zero. */
static inline float pv_atan2f(float y, float x) {
	float ax = fabsf(x), ay = fabsf(y);
	if (ax == 0.0f && ay == 0.0f) return 0.0f;
	int swap = ay > ax;
	float z  = swap ? ax / ay : ay / ax;                   /* [0,1] */
	float z2 = z * z;
	float p  = 0.0028662257f;
	p = p * z2 - 0.0161657367f;
	p = p * z2 + 0.0429096138f;
	p = p * z2 - 0.0752896400f;
	p = p * z2 + 0.1065626393f;
	p = p * z2 - 0.1420889944f;
	p = p * z2 + 0.1999355085f;
	p = p * z2 - 0.3333314528f;
	float r = z + z * z2 * p;                              /* atan(z) */
	if (swap) r = 1.57079633f - r;
	if (x < 0.0f) r = 3.14159265f - r;
	if (y < 0.0f) r = -r;
	return r;
}

#endif  /* PV_TRIG_EXACT */

#if PV_HIRES_SPLIT
#define PV_HR_BANDS  2
#define PV_HR_RING   512                        /* decimated history per band, power of two, >= PV_HR_N */
#define PV_HR_MAXP   (PV_HR_BANDS * PV_HR_PEAKS)
typedef struct { int decim; float lpHz; float fminHz, fmaxHz; } PvHrBand;
static const PvHrBand pvHrBand[PV_HR_BANDS] = {
	{ 32,  500.0f,   0.0f, 450.0f },
	{ 16, 1000.0f, 450.0f, 900.0f },
};
static float    pvHrCoef[PV_HR_BANDS][2][5];    /* two biquads per band: b0 b1 b2 a1 a2 */
static float    pvHrSt[PV_HR_BANDS][2][2];      /* DF2T state */
static int      pvHrDecPh[PV_HR_BANDS];
static float    pvHrRing[PV_HR_BANDS][PV_HR_RING];
static uint32_t pvHrRw[PV_HR_BANDS];            /* decimated samples written per band */
static uint32_t pvHrPos;                        /* next input sample to filter */
static float    pvHrWin[PV_HR_N];
static PV_DTCM float pvHrBuf[PV_HR_FFT];
static PV_DTCM float pvHrSpec[PV_HR_FFT];
static arm_rfft_fast_instance_f32 pvHrFft;
static int      pvHrN;                          /* peaks in the current list */
static float    pvHrFreq[PV_HR_MAXP];           /* rad/sample at the input rate */
static float    pvHrAmp[PV_HR_MAXP];            /* linear full-scale amplitude */
static uint8_t  pvHrUsed[PV_HR_MAXP];           /* consumed by a split / claimed this hop */
static uint8_t  pvHrMove[PV_HR_MAXP];           /* in transition (new / rising / falling): don't split, don't inject */
static int      pvHrPrevN;                      /* the previous refresh's list, for the transition test */
static float    pvHrPrevFreq[PV_HR_MAXP], pvHrPrevAmp[PV_HR_MAXP];
static uint8_t  pvHrMotionHold[PV_HR_BANDS];    /* refreshes left in the motion gate, per band */
#endif
/* attack detector (onset gate of the attack compensation + the motion gate) */
static float    pvFmxHist[PV_AC_ONSET_LAG];     /* strongest-bin magnitude of the last hops */
static uint8_t  pvFmxPos;
static uint16_t pvOnsetAge = 0xFFFF;            /* hops since the last attack */
#if PV_HIRES_SPLIT
static uint8_t  pvHrPrevBand[PV_HR_MAXP];
static float    pvHrAmpScale;                   /* 2 / sum(window): long-window magnitude -> amplitude */
static float    pvHrMaxRad;                     /* top of band 1 (rad/sample) */
static float    pvHrSampleRate;
static uint32_t pvHrHops;
static float    pvFrameHold;                    /* ~150 ms peak hold of the strongest bin (magnitude) */
static uint8_t  pvStopped;

static void pv_hr_init(float sampleRate) {
	static const float q[2] = { 0.54119610f, 1.30656296f };   /* 4th-order Butterworth as two biquads */
	for (int b = 0; b < PV_HR_BANDS; b++) {
		const float w0 = PV_TWO_PI * pvHrBand[b].lpHz / sampleRate;
		const float cw = cosf(w0), sw = sinf(w0);
		for (int st = 0; st < 2; st++) {
			float alpha = sw / (2.0f * q[st]), a0 = 1.0f + alpha;
			pvHrCoef[b][st][0] = (1.0f - cw) * 0.5f / a0;
			pvHrCoef[b][st][1] = (1.0f - cw) / a0;
			pvHrCoef[b][st][2] = (1.0f - cw) * 0.5f / a0;
			pvHrCoef[b][st][3] = (-2.0f * cw) / a0;
			pvHrCoef[b][st][4] = (1.0f - alpha) / a0;
		}
	}
	memset(pvHrSt, 0, sizeof pvHrSt);
	memset(pvHrDecPh, 0, sizeof pvHrDecPh);
	memset(pvHrRing, 0, sizeof pvHrRing);
	memset(pvHrRw, 0, sizeof pvHrRw);
	memset(pvHrBuf, 0, sizeof pvHrBuf);
	memset(pvHrSpec, 0, sizeof pvHrSpec);
	memset(&pvHrFft, 0, sizeof pvHrFft);
	float wsum = 0.0f;
	for (int i = 0; i < PV_HR_N; i++) {
		pvHrWin[i] = 0.5f * (1.0f - cosf(PV_TWO_PI * (float) i / (float) PV_HR_N));
		wsum += pvHrWin[i];
	}
	pvHrAmpScale = 2.0f / wsum;
	pvHrMaxRad = PV_TWO_PI * pvHrBand[PV_HR_BANDS - 1].fmaxHz / sampleRate;
	pvHrSampleRate = sampleRate;
	arm_rfft_512_fast_init_f32(&pvHrFft);
	pvHrPos = 0; pvHrN = 0; pvHrHops = 0; pvHrPrevN = 0;
	pvFrameHold = 0.0f; pvStopped = 0;
}

/* Low-pass + decimate the input samples that arrived since the last call (task). */
static void pv_hr_feed(uint32_t endSample) {
	if (endSample - pvHrPos > 4096u) pvHrPos = endSample - 4096u;   /* after a long stall: recent history only */
	for (; pvHrPos != endSample; pvHrPos++) {
		float x0 = pvInRing[pvHrPos & (PV_IRING - 1)] + 1.0e-18f;     /* denormal guard */
		for (int b = 0; b < PV_HR_BANDS; b++) {
			float x = x0;
			for (int st = 0; st < 2; st++) {
				const float *c = pvHrCoef[b][st];
				float *z = pvHrSt[b][st];
				float y = c[0] * x + z[0];
				z[0] = c[1] * x - c[3] * y + z[1];
				z[1] = c[2] * x - c[4] * y;
				x = y;
			}
			if (++pvHrDecPh[b] >= pvHrBand[b].decim) {
				pvHrDecPh[b] = 0;
				pvHrRing[b][pvHrRw[b] & (PV_HR_RING - 1)] = x;
				pvHrRw[b]++;
			}
		}
	}
}

/* New long-window peak list for both bands (task, every PV_HR_EVERY hops). */
static void pv_hr_refresh(void) {
	/* keep the previous list for the transition test */
	pvHrPrevN = pvHrN;
	for (int i = 0; i < pvHrN; i++) pvHrPrevFreq[i] = pvHrFreq[i];
	for (int i = 0; i < pvHrN; i++) pvHrPrevAmp[i]  = pvHrAmp[i];
	int n = 0;
	int nb0 = 0;                                   /* index where band 1's peaks start */
	for (int b = 0; b < PV_HR_BANDS; b++) {
		if (pvHrRw[b] < PV_HR_N) continue;
		const uint32_t s0 = pvHrRw[b] - PV_HR_N;
		for (int i = 0; i < PV_HR_N; i++) pvHrBuf[i] = pvHrRing[b][(s0 + (uint32_t) i) & (PV_HR_RING - 1)] * pvHrWin[i];
		for (int i = PV_HR_N; i < PV_HR_FFT; i++) pvHrBuf[i] = 0.0f;
		arm_rfft_fast_f32(&pvHrFft, pvHrBuf, pvHrSpec, 0);
		const float binHz  = pvHrSampleRate / ((float) pvHrBand[b].decim * (float) PV_HR_FFT);
		const float binRad = PV_TWO_PI / ((float) pvHrBand[b].decim * (float) PV_HR_FFT);
		int kmin = (int) (pvHrBand[b].fminHz / binHz); if (kmin < 2) kmin = 2;
		int kmax = (int) (pvHrBand[b].fmaxHz / binHz); if (kmax > PV_HR_FFT / 2 - 3) kmax = PV_HR_FFT / 2 - 3;
		float *mag = pvHrBuf;                          /* reuse: |X| for bins 0 .. kmax + 2 */
		float mx = 0.0f;
		mag[0] = 0.0f;
		for (int k = 1; k <= kmax + 2; k++) {
			float re = pvHrSpec[2*k], im = pvHrSpec[2*k + 1];
			mag[k] = sqrtf(re*re + im*im);
			if (mag[k] > mx) mx = mag[k];
		}
		int nb = 0, motion = 0;
		const int nStart = n;                          /* this band's first entry */
		for (int k = kmin; k <= kmax && nb < PV_HR_PEAKS; k++) {
			float m = mag[k];
			if (!(m > PV_HR_REL * mx && m > mag[k-1] && m >= mag[k+1] && m > mag[k-2] && m >= mag[k+2])) continue;
			float a = m * pvHrAmpScale;
			if (a < PV_HR_ABS_AMP) continue;
			float dm = mag[k-1] - 2.0f * m + mag[k+1];
			float d  = (dm < 0.0f) ? 0.5f * (mag[k-1] - mag[k+1]) / dm : 0.0f;
			if (d < -0.5f) d = -0.5f; else if (d > 0.5f) d = 0.5f;
			pvHrFreq[n] = ((float) k + d) * binRad;
			pvHrAmp[n]  = a;
			/* transition test against the previous refresh's peaks of this band */
			{
				const float tol = 1.5f * binRad;
				float pa = -1.0f, pf = 0.0f;
				for (int j = 0; j < pvHrPrevN; j++)
					if (pvHrPrevBand[j] == (uint8_t) b && fabsf(pvHrPrevFreq[j] - pvHrFreq[n]) < tol && pvHrPrevAmp[j] > pa)
						{ pa = pvHrPrevAmp[j]; pf = pvHrPrevFreq[j]; }
				/* motion gate: a strong peak whose frequency moved (or a strong
				 * peak that moved out of the match tolerance altogether) */
				if (m > PV_HR_MOTION_REL * mx
				 && (pa <= 0.0f ? (pvHrPrevN > 0 && pvOnsetAge > PV_AC_ONSET_HOPS)   /* new without an attack = moved away */
				                : fabsf(pvHrFreq[n] - pf) > PV_HR_MOTION_BINS * binRad))
					motion = 1;
				uint8_t mv;
				if (pa <= 0.0f)  mv = 1;                                   /* new */
				else if (b == 0) mv = (a > PV_HR_MOVE_LO * pa || a * PV_HR_MOVE_LO < pa) ? 1 : 0;
				else             mv = (a > PV_HR_MOVE_HI * pa) ? 1 : 0;
				pvHrMove[n] = mv;
			}
			n++; nb++;
		}
		if (motion) pvHrMotionHold[b] = PV_HR_MOTION_HOLD;
		else if (pvHrMotionHold[b] > 0) pvHrMotionHold[b]--;
		if (pvHrMotionHold[b] > 0) {                   /* band gated: no split, no injection */
			for (int i = nStart; i < n; i++) pvHrMove[i] = 1;
			pvDiag.hrMotion++;
		}
		if (b == 0) nb0 = n;
	}
	/* band of each entry, for the next refresh's test */
	for (int i = 0; i < n; i++) pvHrPrevBand[i] = (i < nb0) ? 0 : 1;
	pvHrN = n;
	pvDiag.hrN = (uint32_t) n;
}
#endif

/* ============================================================================ */

void pv_init(float sampleRate) {
	if (sampleRate < 1.0f) sampleRate = 48000.0f;

	/* .dtcm_bss is NOLOAD -> not zeroed by startup. Clear everything here,
	 * before the FFT init writes into pvFftA. */
	memset(pvFrame, 0, sizeof pvFrame);
	memset(pvSpec, 0, sizeof pvSpec);
	memset(pvPrevSpec, 0, sizeof pvPrevSpec);
	memset(pvMag2, 0, sizeof pvMag2);
	memset((void *) &pvDiag, 0, sizeof pvDiag);
	pvDiag.limGain = 1.0f;
	memset(pvTrk, 0, sizeof pvTrk);
	memset(pvOscList, 0, sizeof pvOscList);
	memset(pvOscMember, 0, sizeof pvOscMember);
	memset(pvTrkHop, 0, sizeof pvTrkHop);
	pvOscN = 0;
	memset(anaWin, 0, sizeof anaWin);
	memset(pvInRing, 0, sizeof pvInRing);
	memset(&pvFftA, 0, sizeof pvFftA);
	for (int i = 0; i <= PV_SIN_N; i++)
		pvSin[i] = sinf(PV_TWO_PI * (float) i / (float) PV_SIN_N);

#if PV_EQ
	{
		/* {Hz, gain} control points - tune by ear. */
		static const float cpDn[][2] = {
			{30, 0.35f}, {55, 0.75f}, {90, 1.05f}, {160, 1.30f}, {320, 1.35f},
			{600, 1.15f}, {1200, 1.0f}, {2500, 0.8f}, {5000, 0.55f}, {10000, 0.4f}
		};
		static const float cpUp[][2] = {
			{80, 1.5f}, {150, 1.35f}, {300, 1.15f}, {600, 1.0f}, {1200, 0.95f},
			{2400, 0.8f}, {4000, 0.62f}, {7000, 0.5f}, {11000, 0.42f}
		};
		const float rad = PV_TWO_PI / sampleRate;                 /* Hz -> rad/sample */
		pvEqLo    = log2f(PV_EQ_FLO_HZ * rad);
		pvEqRange = log2f(PV_EQ_FHI_HZ / PV_EQ_FLO_HZ);
		for (int i = 0; i < PV_EQ_N; i++) {
			float lf = pvEqLo + pvEqRange * ((float) i / (float) (PV_EQ_N - 1));   /* log2(frad) */
			float hz = exp2f(lf) / rad;
			/* linear over log-Hz between the control points */
			for (int v = 0; v < 2; v++) {
				const float (*cp)[2] = v ? cpUp : cpDn;
				int nc = v ? (int)(sizeof cpUp / sizeof cpUp[0]) : (int)(sizeof cpDn / sizeof cpDn[0]);
				float g;
				if (hz <= cp[0][0])            g = cp[0][1];
				else if (hz >= cp[nc-1][0])    g = cp[nc-1][1];
				else {
					int j = 0; while (cp[j+1][0] < hz) j++;
					float u = (log2f(hz) - log2f(cp[j][0])) / (log2f(cp[j+1][0]) - log2f(cp[j][0]));
					g = cp[j][1] + u * (cp[j+1][1] - cp[j][1]);
				}
				(v ? pvEqUp : pvEqDn)[i] = g;
			}
		}
	}
#endif

	/* Length-specific init (not the generic arm_rfft_fast_init_f32, which pulls
	 * every twiddle table 32..4096 into .rodata, ~+28 KB flash). */
#if   PV_ANA == 1024
	arm_rfft_1024_fast_init_f32(&pvFftA);
#elif PV_ANA == 2048
	arm_rfft_2048_fast_init_f32(&pvFftA);
#elif PV_ANA == 4096
	arm_rfft_4096_fast_init_f32(&pvFftA);
#else
#error "PV_ANA: only 1024 / 2048 / 4096"
#endif
#if PV_HIRES_SPLIT
	pv_hr_init(sampleRate);
#endif

	for (int i = 0; i < PV_ANA; i++)
		anaWin[i] = 0.5f * (1.0f - cosf(PV_TWO_PI * (float) i / (float) PV_ANA));   /* periodic Hann */

	/* Frequency-weighted peak threshold (log-linear from LO_MULT@LO_HZ to HI_MULT@HI_HZ). */
#if PV_FLOOR_TILT
	{
		const float lLo = log2f(PV_FLOOR_LO_HZ), lHi = log2f(PV_FLOOR_HI_HZ);
		for (int k = 0; k < PV_ANA_BINS; k++) {
			float hz = (float) k * sampleRate / (float) PV_ANA;
			float g;
			if      (hz <= PV_FLOOR_LO_HZ) g = PV_FLOOR_LO_MULT;
			else if (hz >= PV_FLOOR_HI_HZ) g = PV_FLOOR_HI_MULT;
			else {
				float u = (log2f(hz) - lLo) / (lHi - lLo);
				g = PV_FLOOR_LO_MULT + u * (PV_FLOOR_HI_MULT - PV_FLOOR_LO_MULT);
			}
			pvBinFloor[k] = PV_PEAK_FLOOR_REL * g;
		}
	}
#else
	for (int k = 0; k < PV_ANA_BINS; k++) pvBinFloor[k] = PV_PEAK_FLOOR_REL;
#endif
	for (int k = 0; k < PV_ANA_BINS; k++) pvBinFloor[k] *= pvBinFloor[k];   /* compared against |X|^2 */
#if PV_ATTACK_COMP
	for (int j = 0; j < PV_AC_N; j++) {
		float x = (float) (j + 1) * (PV_AC_XMAX / (float) PV_AC_N);
		pvAcX[j] = x;
		pvAcG[j] = pv_ac_r(x + PV_AC_DX) / pv_ac_r(x);
	}
#endif
	{
		float am = PV_ABS_FLOOR_AMP / PV_AMP_SCALE;     /* partial amplitude -> analysis magnitude */
		pvAbsFloorMag2 = am * am;
	}

	pvW = 0; pvHopReady = 0; pvHopDone = 0; pvSteady = 0;

	pvGainDn = PV_OUT_GAIN * PV_GAIN_DOWN;
	pvGainUp = PV_OUT_GAIN * PV_GAIN_UP;
}

void pv_start_task(void) {
	pvTaskHandle = xTaskCreateStatic(StartPvTask, "pvTask", (uint32_t) (sizeof pvTaskStack / sizeof pvTaskStack[0]),
	                                 NULL, 16 /* ~ osPriorityBelowNormal */, pvTaskStack, &pvTaskTCB);
}

/* ---- ISR side ---- */

void pv_write(float in) {
	pvInRing[pvW & (PV_IRING - 1)] = in;
	pvW++;
	if ((pvW & (PV_HOP - 1)) == 0) {          /* hop boundary */
		__DMB();                              /* ring write visible before pvHopReady rises (release) */
		pvHopReady++;
		if (pvTaskHandle) vTaskNotifyGiveFromISR(pvTaskHandle, &pvWoken);
	}
}

/* One voice of one oscillator over a block of ns samples: amplitude one-pole
 * toward the target, phase advance + wrap to [0, 2pi), sine from the LUT, added
 * into out[]. State in registers for the whole block. */
__attribute__((always_inline)) static inline void pv_voice_block(float *pPh, float *pAm, float tg, float fr, float kAm,
                                                                 float *out, int ns) {
	float ph = *pPh, am = *pAm;
	for (int s = 0; s < ns; s++) {
		am += (tg - am) * kAm;
		ph += fr;
		if (ph >= PV_TWO_PI) ph -= PV_TWO_PI;
		out[s] += am * pv_sin_lut(ph);
	}
	*pPh = ph; *pAm = am;
}

/* The oscillator bank for one I2S callback: both voices, ns samples each.
 * Oscillator-outer / sample-inner, so each track's state is loaded and stored
 * once per callback instead of once per sample, and each voice has its own
 * branch-free loop body. Then gain, clipper statistics, soft clipper. */
void pv_render(float *dn, float *up, int ns) {
	float sd[PV_RENDER_MAX], su[PV_RENDER_MAX];
	if (ns > PV_RENDER_MAX) ns = PV_RENDER_MAX;
	for (int s = 0; s < ns; s++) sd[s] = su[s] = 0.0f;
	if (pvSteady) {
		uint32_t n = pvOscN;
		__DMB();                      /* pvOscList + track fields visible after reading pvOscN (acquire) */
		for (uint32_t i = 0; i < n; i++) {
			PvTrack *tr = &pvTrk[pvOscList[i]];
			if (!tr->active) continue;                     /* stale list entry */
			if (tr->oFrDn > 0.0f || tr->oAmDn > 1e-7f)     /* else muted for this voice */
				pv_voice_block(&tr->oPhDn, &tr->oAmDn, tr->oTgDn, tr->oFrDn, tr->oK, sd, ns);
			if (tr->oFrUp > 0.0f || tr->oAmUp > 1e-7f)
				pv_voice_block(&tr->oPhUp, &tr->oAmUp, tr->oTgUp, tr->oFrUp, tr->oK, su, ns);
		}
	}
	for (int s = 0; s < ns; s++) {
		float xd = sd[s] * pvGainDn, xu = su[s] * pvGainUp;
		float ad = fabsf(xd), au = fabsf(xu);
		if (ad > pvDiag.clipInDn) pvDiag.clipInDn = ad;
		if (au > pvDiag.clipInUp) pvDiag.clipInUp = au;
		if (ad > 1.0f) pvDiag.clipCntDn++;
		if (au > 1.0f) pvDiag.clipCntUp++;
		dn[s] = pv_softclip(xd);
		up[s] = pv_softclip(xu);
	}
}

void pv_io_peaks(float inPk, float outPk, uint32_t adcClips, float limGain) {   /* the I2S callback reports its block's levels */
	if (inPk  > pvDiag.inPeak)  pvDiag.inPeak  = inPk;
	if (outPk > pvDiag.outPeak) pvDiag.outPeak = outPk;
	pvDiag.adcClips += adcClips;
	if (limGain < pvDiag.limGain) pvDiag.limGain = limGain;
}

void pv_isr_cycles(uint32_t c) {                /* the I2S callback reports its own cost */
	pvDiag.isrLast = c;
	if (c > pvDiag.isrMax) pvDiag.isrMax = c;
	pvDiag.isrAvg += ((float) c - pvDiag.isrAvg) * (1.0f / 1024.0f);
}

BaseType_t pv_woken_take(void) {
	BaseType_t w = pvWoken;
	pvWoken = pdFALSE;
	return w;
}

/* ---- task side ---- */

static void StartPvTask(void *argument) {
	(void) argument;
#if (__FPU_PRESENT == 1)
	__set_FPSCR(__get_FPSCR() | (3UL << 24));      /* flush-to-zero + default-NaN */
#endif
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* DWT cycle counter on (profiling) */
	DWT->CYCCNT = 0;
	DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (pvHopDone != pvHopReady) {
			uint32_t ready = pvHopReady;             /* fresh each iteration (keeps rising) */
			uint32_t lag   = ready - pvHopDone;      /* measure before the hop -> true backlog */
			if (lag > pvDiag.lagMax) pvDiag.lagMax = lag;
			int resync = 0;
			if (lag > PV_MAX_BACKLOG) {              /* didn't finish the analysis in hop time */
				pvHopDone = ready - 1;               /* skip ahead: process only the newest hop */
				resync    = 1;                       /* skipped frames -> reseed the phase history */
				pvDiag.skips++;
			}
			pvHopDone++;
			pv_process_hop(pvHopDone * PV_HOP, resync);
		}
		pvSteady = 1;                                /* backlog empty -> the ISR may synthesise from here */
	}
}

static void pv_process_hop(uint32_t endSample, int resync) {
	uint32_t start = endSample - PV_ANA;
	uint32_t t0 = PV_CYC();
	__DMB();                          /* pvHopReady read -> only then pvInRing (acquire) */

	/* --- analysis (once, PV_ANA long, entirely in the past) --- */
	for (int i = 0; i < PV_ANA; i++)
		pvFrame[i] = pvInRing[(start + (uint32_t) i) & (PV_IRING - 1)] * anaWin[i];

	arm_rfft_fast_f32(&pvFftA, pvFrame, pvSpec, 0);   /* pvFrame is destroyed */
	uint32_t tFft = PV_CYC();

	/* |X|^2 for every bin (DC / Nyquist forced to 0); sqrt / atan2 follow for
	 * the peaks alone (7.4). */
	float maxMag2 = 0.0f;
	pvMag2[0] = pvMag2[PV_ANA_BINS-1] = 0.0f;
	for (int k = 1; k < PV_ANA_BINS - 1; k++) {
		float re = pvSpec[2*k], im = pvSpec[2*k + 1];
		float m2 = re*re + im*im;
		pvMag2[k] = m2;
		if (m2 > maxMag2) maxMag2 = m2;
	}

	/* attack detector: strongest bin up by PV_AC_ONSET_RISE within
	 * PV_AC_ONSET_LAG hops, clear of the absolute floor (not noise) */
	{
		float fmx = sqrtf(maxMag2), old = pvFmxHist[pvFmxPos];
		pvFmxHist[pvFmxPos] = fmx;
		if (++pvFmxPos >= PV_AC_ONSET_LAG) pvFmxPos = 0;
		if (fmx > PV_AC_ONSET_RISE * old && maxMag2 > 16.0f * pvAbsFloorMag2) pvOnsetAge = 0;
		else if (pvOnsetAge < 0xFFFF) pvOnsetAge++;
	}

	if (resync) {
		/* Analysis frames were skipped (backlog cap, StartPvTask) -> the inter-hop
		 * phase difference would be garbage. Just reseed the spectrum history and
		 * touch nothing else this hop: the oscillators keep their last parameters
		 * (perfect on a held note, ~1 hop stale otherwise). The next hop is normal
		 * again. hopCyc stays on the last *full* hop. */
		arm_copy_f32(pvSpec, pvPrevSpec, PV_ANA);
#if PV_ATTACK_COMP
		for (int t = 0; t < PV_MAX_TRK; t++) pvTrk[t].acOn = pvTrk[t].acArm = 0;   /* the fill position is lost over the skipped hops */
#endif
		return;
	}

#if PV_HIRES_SPLIT
	{
		float fmx = sqrtf(maxMag2);
		float dec = pvFrameHold * PV_STOP_HOLD_DECAY;
		pvFrameHold = (fmx > dec) ? fmx : dec;
		pvStopped = (fmx < PV_STOP_RATIO * pvFrameHold) ? 1 : 0;
		pvDiag.stopped = pvStopped;
	}
	pv_hr_feed(endSample);
	if (++pvHrHops % PV_HR_EVERY == 0) pv_hr_refresh();
	memset(pvHrUsed, 0, sizeof pvHrUsed);
#endif

	/* Noise level: median of 64 bins spread over the spectrum (insertion sort). */
	float noise2, noiseBirth2;
	{
		float tmp[64];
		for (int i = 0; i < 64; i++) tmp[i] = pvMag2[1 + i * 32];      /* bins 1, 33, ... 2017 */
		for (int i = 1; i < 64; i++) {
			float v = tmp[i];
			int j = i - 1;
			while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
			tmp[j + 1] = v;
		}
		noise2 = tmp[32];
		pvDiag.noisePpm = (uint32_t) (sqrtf(noise2) * PV_AMP_SCALE * 1e6f);
		noise2 *= PV_NOISE_REL * PV_NOISE_REL;
		if (noise2 < pvAbsFloorMag2) noise2 = pvAbsFloorMag2;
		noiseBirth2 = noise2 * (PV_BIRTH_HYST * PV_BIRTH_HYST);
	}

	/* --- peaks: local maximum over +/-2 bins, above the per-bin frequency-weighted
	 * relative floor and the noise floor. Parabolic sub-bin refine of the
	 * amplitude; the frequency comes from the phase advance of bin k over one hop,
	 * arg(S_k * conj(Sprev_k)) - exact, not bound to the bin grid. --- */
	pvPkN = 0;
	pvPkDrop = 0;
	for (int k = 2; k < PV_ANA_BINS - 2; k++) {
		float m = pvMag2[k];
		float thr = maxMag2 * pvBinFloor[k];
		if (thr < noise2) thr = noise2;
		if (!(m > thr
		   && m > pvMag2[k-1] && m >= pvMag2[k+1]
		   && m > pvMag2[k-2] && m >= pvMag2[k+2]))
			continue;
		float ml = sqrtf(pvMag2[k-1]), mc = sqrtf(m), mr = sqrtf(pvMag2[k+1]);
		float dm = ml - 2.0f * mc + mr;
		float d  = (dm < -1e-12f) ? 0.5f * (ml - mr) / dm : 0.0f;
		if (d < -0.5f) d = -0.5f; else if (d > 0.5f) d = 0.5f;
		float h = pv_hann_lobe(d); if (h < 0.3f) h = 0.3f;
		float re = pvSpec[2*k], im = pvSpec[2*k + 1];
		float pr = pvPrevSpec[2*k], pi = pvPrevSpec[2*k + 1];
		float dphi = pv_atan2f(im * pr - re * pi, re * pr + im * pi) - (float) k * PV_EXP_ADV;
		dphi -= PV_TWO_PI * floorf(dphi / PV_TWO_PI + 0.5f);          /* wrap to -pi .. pi */
		const float wk = (float) k * PV_TWO_PI / (float) PV_ANA;
		float fpk  = wk + dphi / (float) PV_HOP;
		float apk  = mc / h;                  /* true partial amplitude (~A*PV_ANA/4) */
		uint8_t birth = (m > noiseBirth2) ? 1 : 0;
		/* Phase at the frame's first sample: arg X_k = phi0 + (w - w_k) * PV_ANA/2
		 * for a window symmetric about PV_ANA/2 (main lobe -> no sign flip). */
		float argk = pv_atan2f(im, re);
#if PV_HIRES_SPLIT
		if (pvHrN > 0 && !pvStopped && fpk < pvHrMaxRad) {
			const float win = PV_HR_WIN_BINS * (PV_TWO_PI / (float) PV_ANA);
			int idx[3], nf = 0;
			for (int i = 0; i < pvHrN && nf < 3; i++)
				if (!pvHrUsed[i] && fabsf(pvHrFreq[i] - fpk) < win) idx[nf++] = i;
			if (nf > 0) {
				float wsum = 0.0f;
				for (int j = 0; j < nf; j++) wsum += pvHrAmp[idx[j]] * pvHrAmp[idx[j]];
				int moving = 0;
				for (int j = 0; j < nf; j++) moving |= pvHrMove[idx[j]];
				if (sqrtf(wsum) < PV_HR_YOUNG_RATIO * PV_AMP_SCALE * apk || moving) {
					/* a note that has just started / a note change in progress:
					 * plain 4096 peak; claim the long-window peaks so they are
					 * not injected either */
					for (int j = 0; j < nf; j++) pvHrUsed[idx[j]] = 1;
					if (moving) pvDiag.hrMoving++; else pvDiag.hrYoung++;
				} else if (nf >= 2) {
					for (int j = 0; j < nf; j++) {
						float fsub = pvHrFreq[idx[j]];
						pvHrUsed[idx[j]] = 1;
						pv_pk_add(fsub, apk * sqrtf(pvHrAmp[idx[j]] * pvHrAmp[idx[j]] / wsum),
						          argk - (fsub - wk) * (0.5f * (float) PV_ANA), birth);
					}
					pvDiag.splits++;
					continue;
				}
			}
		}
#endif
		pv_pk_add(fpk, apk, argk - (fpk - wk) * (0.5f * (float) PV_ANA), birth);
	}
#if PV_HIRES_SPLIT
	/* Long-window peaks no 4096 peak accounts for (the weaker partner of a pair
	 * is no local maximum over +-2 bins): add them, limited by the local 4096
	 * magnitude and subject to the relative and noise floors like any peak. */
	for (int i = 0; i < pvHrN && !pvStopped; i++) {
		if (pvHrUsed[i] || pvHrMove[i]) continue;
		int covered = 0;
		for (int j = 0; j < pvPkN; j++)
			if (fabsf(pvPkFreq[j] - pvHrFreq[i]) < 1.2f * (PV_TWO_PI / (float) PV_ANA)) { covered = 1; break; }
		if (covered) continue;
		const float binRad = PV_TWO_PI / (float) PV_ANA;
		int kk = (int) (pvHrFreq[i] / binRad + 0.5f);
		if (kk < 2) kk = 2; else if (kk > PV_ANA_BINS - 3) kk = PV_ANA_BINS - 3;
		float loc2 = pvMag2[kk];
		if (pvMag2[kk - 1] > loc2) loc2 = pvMag2[kk - 1];
		if (pvMag2[kk + 1] > loc2) loc2 = pvMag2[kk + 1];
		float a   = pvHrAmp[i] / PV_AMP_SCALE;
		float lim = PV_INJECT_LIMIT * sqrtf(loc2);
		if (a > lim) a = lim;
		float a2  = a * a;
		float thr = maxMag2 * pvBinFloor[kk];
		if (thr < noise2) thr = noise2;
		if (a2 <= thr) continue;
		float re = pvSpec[2*kk], im = pvSpec[2*kk + 1];
		pv_pk_add(pvHrFreq[i], a, pv_atan2f(im, re) - (pvHrFreq[i] - (float) kk * binRad) * (0.5f * (float) PV_ANA),
		          (a2 > noiseBirth2) ? 1 : 0);
		pvDiag.injected++;
	}
#endif
	pvDiag.peaks = (uint32_t) pvPkN + pvPkDrop;
	pvDiag.peaksCapped = pvPkDrop;
	arm_copy_f32(pvSpec, pvPrevSpec, PV_ANA);
	uint32_t tPeaks = PV_CYC();

	/* --- matching: each peak to the nearest active track (by frequency). Young
	 * tracks (age < PV_TRK_YOUNG_HOPS) get a wider tolerance because their
	 * frequency estimate is still settling; "closest wins" still prevents
	 * mismatches as long as a nearer peak exists. --- */
	const float trkTol   = PV_TRK_TOL_BINS * (PV_TWO_PI / (float) PV_ANA);
	const float youngTol = trkTol * PV_TRK_YOUNG_TOL;
	uint8_t pkUsed[PV_MAX_TRK] = {0};
	for (int t = 0; t < PV_MAX_TRK; t++) if (pvTrk[t].active) {
		pvTrk[t].miss++;
		if (pvTrk[t].age < 255) pvTrk[t].age++;
	}
	for (int pk = 0; pk < pvPkN; pk++) {
		float f = pvPkFreq[pk];
		int   best = -1;
		float bd = youngTol + 1.0f;   /* larger than any tolerance */
		for (int t = 0; t < PV_MAX_TRK; t++) {
			if (!pvTrk[t].active || pkUsed[t]) continue;
			float dd  = fabsf(pvTrk[t].freq - f);
			float tol = (pvTrk[t].age < PV_TRK_YOUNG_HOPS) ? youngTol : trkTol;
			if (dd < tol && dd < bd) { bd = dd; best = t; }
		}
		int isNew = 0;
		if (best < 0) {                       /* new track */
			if (!pvPkBirth[pk]) continue;     /* too close to the noise floor to start one */
			for (int t = 0; t < PV_MAX_TRK; t++) if (!pvTrk[t].active) { best = t; break; }
			if (best < 0) continue;           /* full -> drop the peak */
			isNew = 1;
			pvDiag.births++;
			/* Amplitude at 0 (the ramp fades it in). Phase: see PV_BIRTH_PHASE. */
#if PV_BIRTH_PHASE
			{
				/* input phase at the sample the ISR is about to play; the octave
				 * voices continue it as cos(ratio * theta) (the LUT is a sine) */
				float th = pvPkPh0[pk] + f * (float) (pvW - start);
				float pu = (float) PITCH_RATIO_UP   * th + 0.5f * 3.14159265f;
				float pd = (float) PITCH_RATIO_DOWN * th + 0.5f * 3.14159265f;
				pvTrk[best].oPhUp = pu - PV_TWO_PI * floorf(pu * (1.0f / PV_TWO_PI));
				pvTrk[best].oPhDn = pd - PV_TWO_PI * floorf(pd * (1.0f / PV_TWO_PI));
			}
#else
			pvTrk[best].oPhDn = pvTrk[best].oPhUp = 0.0f;
#endif
			pvTrk[best].oAmDn = pvTrk[best].oAmUp = 0.0f;
			pvTrk[best].oTgDn = pvTrk[best].oTgUp = 0.0f;
			pvTrk[best].oFrDn = pvTrk[best].oFrUp = 0.0f;
			pvTrk[best].age   = 0;
			pvTrk[best].onsetBorn = (pvOnsetAge <= PV_AC_ONSET_HOPS) ? 1 : 0;   /* fast fade-in only for attack partials */
#if PV_ATTACK_COMP
			pvTrk[best].acOn  = 0;
			pvTrk[best].acArm = (pvOnsetAge <= PV_AC_ONSET_HOPS) ? 1 : 0;   /* only partials of a fresh attack */
			pvTrk[best].acX   = 0.0f;
#endif
			pvOscMember[best] = 0;
			pvTrkHop[best]    = pvHopDone;     /* fresh -> no phase catch-up on list entry */
			__DMB();                          /* phase/amp visible before the ISR sees the track */
			pvTrk[best].active = 1;
		}
#if PV_ATTACK_COMP
		/* First match after birth, in the very next hop: the magnitude ratio of
		 * the two hops says where on the window-fill curve the partial is. */
		if (!isNew && pvTrk[best].acArm) {
			pvTrk[best].acArm = 0;
			float m1 = pvTrk[best].amp;
			if (pvTrk[best].miss == 1 && m1 > 1e-12f) {
				float x2 = pv_ac_estimate(pvPkAmp[pk] / m1);
				if (x2 > 0.0f) { pvTrk[best].acX = x2; pvTrk[best].acOn = 1; }
			}
		}
#else
		(void) isNew;
#endif
		if (!isNew && pvTrk[best].age >= PV_TRK_YOUNG_HOPS
		 && fabsf(f - pvTrk[best].freq) > 0.5f * (PV_TWO_PI / (float) PV_ANA)) pvDiag.jumps++;
		pvTrk[best].freq = f;
		pvTrk[best].amp  = pvPkAmp[pk];
		pvTrk[best].miss = 0;
		pkUsed[best] = 1;
	}

	/* --- set oscillator targets / fade dead tracks. Only the task writes
	 * oFrDn/oFrUp, oTgDn/oTgUp and active; the ISR owns oPh/oAm. --- */
	uint32_t nAct = 0;
	for (int t = 0; t < PV_MAX_TRK; t++) {
		if (!pvTrk[t].active) continue;
		/* per track, never switched globally: a global switch made every lagging
		 * oscillator jump at once when an attack was detected mid-note (clicks
		 * in fast palm mutes, H6 reamp) */
		pvTrk[t].oK = (pvTrk[t].onsetBorn && pvTrk[t].age < PV_AMP_FAST_HOPS) ? PV_AMP_K : PV_AMP_K_SLOW;
		if (pvTrk[t].miss > PV_TRK_MISS) {          /* no more matches -> target 0 (ISR rings it down) */
			pvTrk[t].oTgDn = pvTrk[t].oTgUp = 0.0f;
			if (pvTrk[t].miss >= PV_TRK_KILL) { pvTrk[t].active = 0; pvDiag.deaths++; }   /* one-pole is ~off by now */
			else nAct++;
			continue;
		}
		nAct++;
		float fdn = pvTrk[t].freq * (float) PITCH_RATIO_DOWN;
		float fup = pvTrk[t].freq * (float) PITCH_RATIO_UP;
		pvTrk[t].oFrDn = (fdn > 1e-4f && fdn < PV_OSC_NYQ) ? fdn : 0.0f;
		pvTrk[t].oFrUp = (PE_PV_UP && fup > 1e-4f && fup < PV_OSC_NYQ) ? fup : 0.0f;   /* hybrid: up voice comes from pitchShiftSTFT.c -> muted here (no oscillator work, shortlist ranks by the down voice) */
		float tg = pvTrk[t].amp * PV_AMP_SCALE;
#if PV_ATTACK_COMP
		if (pvTrk[t].acOn) {
			float r = pv_ac_r(pvTrk[t].acX);
			tg *= (r > 1.0f / PV_AC_MAX) ? 1.0f / r : PV_AC_MAX;
			pvTrk[t].acX += PV_AC_DX;
			if (pvTrk[t].acX >= PV_AC_X_END) pvTrk[t].acOn = 0;
		}
#endif
#if PV_EQ
		pvTrk[t].oTgDn = (pvTrk[t].oFrDn > 0.0f) ? tg * pv_eq_lut(pvEqDn, pvTrk[t].oFrDn) : 0.0f;
		pvTrk[t].oTgUp = (pvTrk[t].oFrUp > 0.0f) ? tg * pv_eq_lut(pvEqUp, pvTrk[t].oFrUp) : 0.0f;
#else
		pvTrk[t].oTgDn = (pvTrk[t].oFrDn > 0.0f) ? tg : 0.0f;
		pvTrk[t].oTgUp = (pvTrk[t].oFrUp > 0.0f) ? tg : 0.0f;
#endif
	}
	pvDiag.trkActive = nAct;

	/* --- shortlist for the ISR: the PV_OSC_MAX tracks with the highest
	 * "audibility" score = max(oTg*, oAm*). With HYSTERESIS (last hop's members
	 * get a score bonus) membership doesn't flicker hop-to-hop -> no click/buzz
	 * from constant on/off. If a track does drop out the ISR freezes its phase;
	 * on re-entry the task advances the phase over the missed hops (otherwise a
	 * phase jump clicks). --- */
	{
		float   lScore[PV_OSC_MAX];
		uint8_t lTrk[PV_OSC_MAX];
		int     n = 0;
		for (int t = 0; t < PV_MAX_TRK; t++) {
			if (!pvTrk[t].active) continue;
			float s = pvTrk[t].oTgDn;
			if (pvTrk[t].oTgUp > s) s = pvTrk[t].oTgUp;
			if (pvTrk[t].oAmDn > s) s = pvTrk[t].oAmDn;
			if (pvTrk[t].oAmUp > s) s = pvTrk[t].oAmUp;
			if (s <= 1e-7f) continue;                 /* completely silent */
			float sSel = pvOscMember[t] ? s * 1.6f : s;   /* hysteresis bonus for existing members */
			if (n < PV_OSC_MAX) {
				lTrk[n] = (uint8_t) t; lScore[n] = sSel; n++;
			} else {
				int mi = 0;
				for (int j = 1; j < PV_OSC_MAX; j++) if (lScore[j] < lScore[mi]) mi = j;
				if (sSel > lScore[mi]) { lTrk[mi] = (uint8_t) t; lScore[mi] = sSel; }
			}
		}
		/* determine the new membership + catch up the phase of re-entering tracks */
		uint8_t nowIn[PV_MAX_TRK];
		memset(nowIn, 0, sizeof nowIn);
		for (int i = 0; i < n; i++) nowIn[lTrk[i]] = 1;
		for (int t = 0; t < PV_MAX_TRK; t++) {
			if (!pvTrk[t].active) { pvOscMember[t] = 0; continue; }
			if (nowIn[t] && !pvOscMember[t]) {
				uint32_t gap = pvHopDone - pvTrkHop[t];
				if (gap > 1 && gap < 4096) {           /* was out >=1 hop -> wind the phase forward */
					float g = (float) gap * (float) PV_HOP;
					float pd = pvTrk[t].oPhDn + pvTrk[t].oFrDn * g;
					float pu = pvTrk[t].oPhUp + pvTrk[t].oFrUp * g;
					pvTrk[t].oPhDn = pd - PV_TWO_PI * floorf(pd * (1.0f / PV_TWO_PI));
					pvTrk[t].oPhUp = pu - PV_TWO_PI * floorf(pu * (1.0f / PV_TWO_PI));
				}
			}
			if (!nowIn[t] && pvOscMember[t]) pvDiag.oscDrop++;
			if (nowIn[t]) pvTrkHop[t] = pvHopDone;      /* phase counts as current for this hop */
			pvOscMember[t] = nowIn[t];
		}
		/* Publish list + count as one unit: the ISR preempting the copy would
		 * otherwise read the old count with a half-new list (a track rendered
		 * twice -> phase jump / click, or skipped). The I2S ISR sits at the
		 * syscall ceiling, so the critical section masks it (~100 cycles). */
		taskENTER_CRITICAL();
		memcpy((void *) pvOscList, lTrk, (size_t) n);
		pvOscN = (uint8_t) n;
		taskEXIT_CRITICAL();
		pvDiag.oscN = (uint32_t) n;
	}

	uint32_t hc = PV_CYC() - t0;
	pvDiag.hopCyc = hc;
	pvDiag.cycFft = tFft - t0;
	pvDiag.cycPeaks = tPeaks - tFft;
	pvDiag.cycTrk = hc - (tPeaks - t0);
	if (hc > pvDiag.hopCycMax) pvDiag.hopCycMax = hc;
	if (++pvDiag.hops % PV_DIAG_WINDOW == 0) {      /* start a new "recent" window */
		pvDiag.hopCycMax = hc;
		pvDiag.lagMax = 0;
		pvDiag.isrMax = 0;
		pvDiag.clipInDn = pvDiag.clipInUp = 0.0f;
		pvDiag.clipCntDn = pvDiag.clipCntUp = 0;
		pvDiag.inPeak = pvDiag.outPeak = 0.0f;
		pvDiag.adcClips = 0;
		pvDiag.limGain = 1.0f;
	}
}

#endif /* PE_PV */
