/*
 * pitchShiftPV.c - octaver: FFT analysis + peak tracking + oscillator bank.
 *
 *   Per hop: one analysis FFT (PV_ANA long, all past samples -> zero output
 *   latency). Spectral peaks are tracked across frames by frequency into pvTrk[],
 *   each carrying a continuous frequency / amplitude / phase per voice.
 *
 *   Synthesis is additive in the time domain, run *in the I2S ISR*
 *   (pv_read_down/up): one sin() per tracked partial per voice per sample. No
 *   synthesis window, no overlap-add -> latency is just the parameter age
 *   (~1 hop, ~0 on a held note). Per-partial EQ corrects the formant shift; a
 *   per-voice soft clipper lets the low octave be driven hot.
 *
 *   History (split analysis/synthesis size, STFT overlay/residual, bin locking):
 *   see git.
 */

#include "main.h"

#if PITCH_ENGINE == PITCH_ENGINE_PV

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#define ARM_MATH_CM7
#include "arm_math.h"
#include "pitchShiftPV.h"

/* ---- parameters ---- */

/* Analysis FFT + window (power of two, 1024/2048/4096). All past samples ->
 * costs no output latency. Bigger = better low-note separation (4096 ~12 Hz/bin
 * resolves drop-tuned harmonics), but a new note fills it slower -> softer
 * attack. Frequency comes from the inter-hop phase advance, not the bin grid, so
 * a smaller window only costs selectivity, not tuning. */
#define PV_ANA           4096
/* Analysis / track-update period. Power of two (pv_write tests pvW & (PV_HOP-1)).
 * Smaller = fresher parameters (faster attack / pitch tracking). The backlog cap
 * (below) lets PV_HOP sit below the compute budget: if the task can't analyse
 * every hop it skips ahead, so the analysis runs "as fast as the CPU allows" and
 * latency stays bounded to ~PV_MAX_BACKLOG hops. pvOverrunCnt then climbs
 * steadily (rate-limited, not a fault) - what matters is pvMaxLag ~
 * PV_MAX_BACKLOG and clean audio. */
#define PV_HOP           128

#define PV_ANA_BINS      (PV_ANA / 2 + 1)      /* 2049 @ 4096 */
#define PV_IRING         16384                 /* input ring, power of two: >> PV_ANA + task-burst slack */

/* Backlog cap. The ISR plays parameters from pvHopDone, so if the task falls
 * behind the perceived latency grows monotonically and never recovers. When
 * pvHopReady - pvHopDone exceeds this, the drain loop jumps pvHopDone to
 * pvHopReady - 1 and the next pv_process_hop runs a cheap resync (FFT +
 * magnitude/phase, reseed the phase history, return) instead of grinding through
 * stale frames. Latency stays bounded regardless of load. pvOverrunCnt counts
 * the skips. */
#define PV_MAX_BACKLOG    3

#define PV_TWO_PI        6.28318530717958648f
#define PV_EXP_ADV       (PV_TWO_PI * (float) PV_HOP / (float) PV_ANA)  /* phase a bin-centre sinusoid advances per hop: k * PV_EXP_ADV */

#define PV_PEAK_FLOOR_REL 0.01f              /* base peak threshold as a fraction of the frame max. The effective per-bin floor is PV_FLOOR_TILT below. */

/* Frequency-weighted peak threshold. During a pluck the harmonics build faster
 * than the fundamental and the broadband transient inflates maxMag, so a flat
 * relative floor lets the harmonics register first. For the down voice a missing
 * fundamental is audible: it halves only 2f0, 3f0 ... -> lowest synthesised
 * partial f0 -> sounds an octave high until f0 is finally tracked. So the floor
 * is sensitive low (catch f0 early) and strict high (kill churn):
 * pvBinFloor[k] = PV_PEAK_FLOOR_REL * factor, log-interpolated between LO_HZ and
 * HI_HZ. PV_FLOOR_TILT 0 = flat (old behaviour). */
#define PV_FLOOR_TILT    1
#define PV_FLOOR_LO_HZ   50.0f    /* below: full-sensitivity factor */
#define PV_FLOOR_HI_HZ   2500.0f  /* above: full-strict factor */
#define PV_FLOOR_LO_MULT 0.01f    /* floor < LO_HZ = PV_PEAK_FLOOR_REL * this */
#define PV_FLOOR_HI_MULT 3.0f     /* floor > HI_HZ = PV_PEAK_FLOOR_REL * this */

/* Peak tracking: partials followed across frames by frequency (not by bin), so
 * each track has a continuous frequency / amplitude / phase feeding the
 * oscillator bank. */
#define PV_MAX_TRK        64                  /* max simultaneously tracked partials */
#define PV_TRK_TOL_BINS   1.0f                /* steady-state frequency match tolerance (bins) */
#define PV_TRK_YOUNG_HOPS 16                  /* for this many hops after birth the match tolerance is wider: a fresh (esp. low) partial's frequency estimate jitters until the window fills, and a tight tolerance would lose the peak -> track dies, is reborn -> octave flickers. 0 = off. */
#define PV_TRK_YOUNG_TOL  3.0f                /* young-track match tolerance = PV_TRK_TOL_BINS * this */
#define PV_TRK_MISS       6                   /* processed hops without a match -> fade the track out (skipped/resync hops don't count) */
#define PV_TRK_KILL      (PV_TRK_MISS + 12)   /* processed hops without a match -> free the slot (amplitude is ~off by then) */

/* Only this many oscillators run in the ISR (the loudest tracks). Hard cap on
 * ISR load: ~PV_OSC_MAX*2 sines/sample. At -O0 the loop is ~3x more expensive
 * than at -Og -> 20 is the safe -O0 value, 32-40 with -Og. Overrun the I2S
 * callback and the audio hangs (repeats the last buffer). */
#define PV_OSC_MAX        32

/* ---- oscillator bank (time-domain synthesis, low latency) ----
 * Tracked partials run as sine oscillators directly in the ISR, one sin() per
 * track per voice per sample. No synthesis window, no overlap-add, no ring ->
 * latency = parameter age only (~1 hop; ~0 on a held note). */
#define PV_SIN_N         2048                 /* sine LUT size (power of two). Bigger = less interpolation distortion, more DTCM. */
#define PV_AMP_SCALE     (4.0f / (float) PV_ANA)   /* analysis magnitude (~A*PV_ANA/4, lobe-corrected) -> oscillator amplitude A */
#define PV_OSC_NYQ       3.04f                /* upper frequency (rad/sample); a partial shifted past this is muted for that voice (alias guard) */
#define PV_AMP_K         0.1f                 /* per-sample one-pole amplitude ramp toward target. 0.1 ~ 1 ms (near-instant, click-free thanks to the phase-0 birth); 0.02 ~ 5 ms softer. */

/* ---- output ---- */
#define PV_OUT_GAIN      2.0f                 /* master gain, both voices */
#define PV_GAIN_DOWN     1.0f                 /* per-voice drive into the soft clipper */
#define PV_GAIN_UP       1.0f

/* ---- per-partial "formant" EQ ----
 * The 0.5x/2x shift drags the guitar's body/pickup resonances with it. Since
 * each partial is synthesised on its own, a fixed gain-vs-frequency curve per
 * voice puts the timbre back: a LUT over log(frequency), built in pv_init from
 * the {Hz, gain} control points below, tuned by ear. Down: sub cut, low-mid
 * warmth, gentle HF roll-off. Up: strong low-mid boost, progressive HF tame
 * (anti-"chipmunk"). */
#define PV_EQ            1
#define PV_EQ_N          32                   /* LUT points (log-frequency) */
#define PV_EQ_FLO_HZ     25.0f
#define PV_EQ_FHI_HZ     12000.0f

/* 1 = exact libm atan2f in the analysis instead of the Rajan approximation (A/B test). */
#define PV_TRIG_EXACT    0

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

/* Diagnostics (read in the debugger). Cheap, updated in the task. */
volatile uint32_t pvMaxLag    = 0;           /* peak (pvHopReady - pvHopDone) ever seen; should sit at ~PV_MAX_BACKLOG */
volatile uint32_t pvOverrunCnt = 0;          /* backlog-cap skips. 1 at startup is normal; a steady climb just means PV_HOP is below the compute budget (intentional at hop 128) as long as pvMaxLag ~ PV_MAX_BACKLOG and the audio is clean. */
volatile uint32_t pvHopCyc    = 0;           /* cycles for the last *full* hop (budget = PV_HOP*480e6/SAMPLERATE) */
volatile uint32_t pvHopCycMax = 0;

#define PV_CYC()  (DWT->CYCCNT)

/* FFT in/out: DTCM (the strided butterfly accesses benefit most). */
static PV_DTCM float   pvFrame[PV_ANA];       /* forward-FFT in (windowed frame) */
static PV_DTCM float   pvSpec[PV_ANA];        /* forward-FFT out (packed) */

/* Per-bin analysis arrays (PV_ANA_BINS): random access in the peak/track code -> DTCM. */
static PV_DTCM  float   pvMag[PV_ANA_BINS];
static PV_DTCM  float   pvPhase[PV_ANA_BINS];
static PV_DTCM  float   pvPrevPhase[PV_ANA_BINS];
static PV_DTCM  float   pvFreq[PV_ANA_BINS];  /* instantaneous frequency per analysis bin (rad/sample) */
static PV_BINBUF uint8_t pvBinPeak[PV_ANA_BINS];
static PV_BINBUF float   pvBinFloor[PV_ANA_BINS];   /* per-bin threshold = maxMag * pvBinFloor[k] (built in pv_init) */

/* One tracked partial. */
typedef struct {
	float   freq;      /* last input frequency (rad/sample) - the match key */
	float   amp;       /* partial amplitude (lobe-corrected analysis magnitude, ~ A*PV_ANA/4) */
	/* --- oscillator bank, per voice (time domain) --- */
	float   oPhDn, oPhUp;   /* running oscillator phase [0, 2pi) */
	float   oFrDn, oFrUp;   /* phase increment/sample = freq*ratio (0 = past Nyquist -> muted) */
	float   oAmDn, oAmUp;   /* current amplitude (output scale), ramped toward target each hop */
	float   oTgDn, oTgUp;   /* target amplitude */
	uint8_t active;
	uint8_t miss;      /* hops since the last match */
	uint8_t age;       /* hops since birth (for the wider young-track tolerance), saturates at 255 */
} PvTrack;
static PV_BINBUF PvTrack pvTrk[PV_MAX_TRK];
static PV_BINBUF float   pvPkFreq[PV_MAX_TRK];   /* this hop's peak list */
static PV_BINBUF float   pvPkAmp[PV_MAX_TRK];
static int              pvPkN;

/* Sine LUT [0, 2pi], one extra cell for the linear interpolation. always_inline:
 * at -O0 a plain `static inline` is NOT inlined -> a real bl per track per sample
 * in the ISR -> ISR overrun. */
static PV_DTCM float pvSin[PV_SIN_N + 1];
__attribute__((always_inline)) static inline float pv_sin_lut(float ph) {   /* ph normally in [0, 2pi) */
	float f = ph * ((float) PV_SIN_N / PV_TWO_PI);
	int   i = (int) f;
	if (i < 0) i = 0; else if (i > PV_SIN_N - 1) i = PV_SIN_N - 1;   /* hard OOB guard */
	float t = f - (float) i;
	return pvSin[i] + t * (pvSin[i + 1] - pvSin[i]);
}

/* Soft clipper (tanh-Pade): unity slope at 0, asymptotic +-1, soft knee. Lets
 * the low octave be driven hot (peaks from the phase-aligned births) without
 * hard clipping, adding a little guitar-ish saturation. Per sample per voice in
 * the ISR. */
__attribute__((always_inline)) static inline float pv_softclip(float x) {
	if (x >  3.0f) return  1.0f;
	if (x < -3.0f) return -1.0f;
	float x2 = x * x;
	return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

#if PV_EQ
/* Per-partial EQ LUTs (gain over log-frequency, rad/sample), built in pv_init
 * from the control points. Applied in the task once per track per hop - one
 * logf/track is cheap enough. */
static PV_DTCM float pvEqDn[PV_EQ_N];
static PV_DTCM float pvEqUp[PV_EQ_N];
static float pvEqLo, pvEqRange;               /* log2(f_lo_rad), log2(f_hi/f_lo) */
static inline float pv_eq_lut(const float *lut, float frad) {
	float x = (log2f(frad) - pvEqLo) * ((float) (PV_EQ_N - 1) / pvEqRange);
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
volatile uint32_t pvTrkActive = 0;            /* diagnostic: active tracks (updated in the task) */

/* Shortlist of track indices the ISR synthesises (the PV_OSC_MAX loudest).
 * Filled by the task each hop -> ISR load hard-capped at PV_OSC_MAX*2 sines/sample. */
static PV_BINBUF uint8_t  pvOscList[PV_OSC_MAX];
static volatile uint8_t   pvOscN = 0;
static uint8_t            pvOscMember[PV_MAX_TRK];   /* task-only: was the track in the list last hop? (hysteresis) */
static uint32_t           pvTrkHop[PV_MAX_TRK];      /* task-only: hop in which the track's phase was last current */
volatile uint32_t         pvOscDrop = 0;             /* diagnostic: times a track fell out of the list (churn -> buzz) */

static StaticTask_t pvTaskTCB;
static PV_BINBUF StackType_t pvTaskStack[1536];  /* 6 KB; D-cached AXI */
static TaskHandle_t pvTaskHandle;
static BaseType_t   pvWoken;                  /* ISR context only - not volatile (like wsWoken) */

static void pv_process_hop(uint32_t endSample, int resync);
static void StartPvTask(void *argument);

/* ---- trig ---- newlib-nano atan2f goes through the double path and is ~10x too
 * slow for the hop rate, hence the Rajan approximation. PV_TRIG_EXACT switches to
 * exact libm atan2f for A/B testing. */

#if PV_TRIG_EXACT

static inline float pv_atan2f(float y, float x) { return atan2f(y, x); }

#else

/* Rajan atan2 approximation, max error ~0.0015 rad. z = ay/ax or ax/ay, the
 * denominator is guaranteed non-zero. */
static inline float pv_atan2f(float y, float x) {
	float ax = fabsf(x), ay = fabsf(y);
	if (ax == 0.0f && ay == 0.0f) return 0.0f;
	float r;
	if (ax >= ay) {
		float z = ay / ax;                                  /* [0,1] */
		r = 0.78539816f * z - z * (z - 1.0f) * (0.2447f + 0.0663f * z);
	} else {
		float z = ax / ay;
		r = 1.57079633f - (0.78539816f * z - z * (z - 1.0f) * (0.2447f + 0.0663f * z));
	}
	if (x < 0.0f) r = 3.14159265f - r;
	if (y < 0.0f) r = -r;
	return r;
}

#endif  /* PV_TRIG_EXACT */

/* ============================================================================ */

void pv_init(float sampleRate) {
	if (sampleRate < 1.0f) sampleRate = 48000.0f;

	/* .dtcm_bss is NOLOAD -> not zeroed by startup. Clear everything here,
	 * before the FFT init writes into pvFftA. */
	memset(pvFrame, 0, sizeof pvFrame);
	memset(pvSpec, 0, sizeof pvSpec);
	memset(pvMag, 0, sizeof pvMag);
	memset(pvPhase, 0, sizeof pvPhase);
	memset(pvPrevPhase, 0, sizeof pvPrevPhase);
	memset(pvFreq, 0, sizeof pvFreq);
	memset(pvBinPeak, 0, sizeof pvBinPeak);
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

/* One oscillator-bank voice: per active track, smooth amplitude toward target
 * (one-pole), advance and wrap phase to [0,2pi), sum sin(). Call exactly once per
 * sample. `dn` picks the down (1) or up (0) registers. */
static inline float pv_osc_tick(int dn) {
	if (!pvSteady) return 0.0f;
	uint32_t n = pvOscN;
	__DMB();                          /* pvOscList + track fields visible after reading pvOscN (acquire) */
	float sum = 0.0f;
	for (uint32_t i = 0; i < n; i++) {
		int t = pvOscList[i];
		if (!pvTrk[t].active) continue;                   /* stale list entry */
		float fr = dn ? pvTrk[t].oFrDn : pvTrk[t].oFrUp;
		float am = dn ? pvTrk[t].oAmDn : pvTrk[t].oAmUp;
		if (fr <= 0.0f && am <= 1e-7f) continue;          /* muted for this voice */
		float tg = dn ? pvTrk[t].oTgDn : pvTrk[t].oTgUp;
		float ph = dn ? pvTrk[t].oPhDn : pvTrk[t].oPhUp;
		am += (tg - am) * PV_AMP_K;
		ph += fr;
		if (ph >= PV_TWO_PI) ph -= PV_TWO_PI;
		sum += am * pv_sin_lut(ph);
		if (dn) { pvTrk[t].oAmDn = am; pvTrk[t].oPhDn = ph; }
		else    { pvTrk[t].oAmUp = am; pvTrk[t].oPhUp = ph; }
	}
	return sum;
}

float pv_read_down(void) {
	return pv_softclip(pv_osc_tick(1) * pvGainDn);
}
float pv_read_up(void) {
	return pv_softclip(pv_osc_tick(0) * pvGainUp);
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
			if (lag > pvMaxLag) pvMaxLag = lag;
			int resync = 0;
			if (lag > PV_MAX_BACKLOG) {              /* didn't finish the analysis in hop time */
				pvHopDone = ready - 1;               /* skip ahead: process only the newest hop */
				resync    = 1;                       /* skipped frames -> reseed the phase history */
				pvOverrunCnt++;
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

	/* DC (bin 0) and Nyquist (bin PV_ANA_BINS-1) are forced to zero - musically
	 * meaningless on guitar, and it avoids the special-casing of the purely real
	 * bins. */
	float maxMag = 0.0f;
	pvMag[0] = pvMag[PV_ANA_BINS-1] = 0.0f;
	pvPhase[0] = pvPhase[PV_ANA_BINS-1] = 0.0f;
	for (int k = 1; k < PV_ANA_BINS - 1; k++) {
		float re = pvSpec[2*k], im = pvSpec[2*k + 1];
		float mg = sqrtf(re*re + im*im);
		pvMag[k]   = mg;
		pvPhase[k] = pv_atan2f(im, re);
		if (mg > maxMag) maxMag = mg;
	}

	if (resync) {
		/* Analysis frames were skipped (backlog cap, StartPvTask) -> the inter-hop
		 * phase difference would be garbage. Just reseed the phase history and
		 * touch nothing else this hop: the oscillators keep their last parameters
		 * (perfect on a held note, ~1 hop stale otherwise). The next hop is normal
		 * again. pvHopCyc stays on the last *full* hop (a resync hop is cheaper
		 * and would mislead). */
		for (int k = 1; k < PV_ANA_BINS - 1; k++)
			pvPrevPhase[k] = pvPhase[k];
		return;
	}

	pvFreq[0] = pvFreq[PV_ANA_BINS-1] = 0.0f;
	for (int k = 1; k < PV_ANA_BINS - 1; k++) {
		float dphi = pvPhase[k] - pvPrevPhase[k] - (float) k * PV_EXP_ADV;
		dphi -= PV_TWO_PI * floorf(dphi / PV_TWO_PI + 0.5f);          /* wrap to -pi .. pi */
		pvFreq[k] = ((float) k * PV_TWO_PI / (float) PV_ANA) + dphi / (float) PV_HOP;
		pvPrevPhase[k] = pvPhase[k];
	}

	/* peaks: local maximum over +/-2 bins, above the per-bin frequency-weighted threshold */
	memset(pvBinPeak, 0, sizeof pvBinPeak);
	for (int k = 2; k < PV_ANA_BINS - 2; k++) {
		float m = pvMag[k];
		if (m > maxMag * pvBinFloor[k]
		 && m > pvMag[k-1] && m >= pvMag[k+1]
		 && m > pvMag[k-2] && m >= pvMag[k+2])
			pvBinPeak[k] = 1;
	}

	/* --- peak list (parabolic sub-bin refine of frequency + amplitude) --- */
	pvPkN = 0;
	for (int k = 2; k < PV_ANA_BINS - 2 && pvPkN < PV_MAX_TRK; k++) {
		if (!pvBinPeak[k]) continue;
		float dm = pvMag[k-1] - 2.0f * pvMag[k] + pvMag[k+1];
		float d  = (dm < -1e-12f) ? 0.5f * (pvMag[k-1] - pvMag[k+1]) / dm : 0.0f;
		if (d < -0.5f) d = -0.5f; else if (d > 0.5f) d = 0.5f;
		float h = pv_hann_lobe(d); if (h < 0.3f) h = 0.3f;
		pvPkFreq[pvPkN] = pvFreq[k];          /* instantaneous frequency: sub-bin exact */
		pvPkAmp[pvPkN]  = pvMag[k] / h;       /* true partial amplitude (~A*PV_ANA/4) */
		pvPkN++;
	}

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
		if (best < 0) {                       /* new track */
			for (int t = 0; t < PV_MAX_TRK; t++) if (!pvTrk[t].active) { best = t; break; }
			if (best < 0) continue;           /* full -> drop the peak */
			/* Amplitude at 0 (the ramp fades it in), phase = 0: the sine starts
			 * exactly at a zero crossing -> no click, however fast PV_AMP_K is.
			 * All partials born the same hop at phase 0 = a sharp t=0 impulse that
			 * disperses -> a pluck-like attack. */
			pvTrk[best].oPhDn = pvTrk[best].oPhUp = 0.0f;
			pvTrk[best].oAmDn = pvTrk[best].oAmUp = 0.0f;
			pvTrk[best].oTgDn = pvTrk[best].oTgUp = 0.0f;
			pvTrk[best].oFrDn = pvTrk[best].oFrUp = 0.0f;
			pvTrk[best].age   = 0;
			pvOscMember[best] = 0;
			pvTrkHop[best]    = pvHopDone;     /* fresh -> no phase catch-up on list entry */
			__DMB();                          /* phase/amp visible before the ISR sees the track */
			pvTrk[best].active = 1;
		}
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
		if (pvTrk[t].miss > PV_TRK_MISS) {          /* no more matches -> target 0 (ISR rings it down) */
			pvTrk[t].oTgDn = pvTrk[t].oTgUp = 0.0f;
			if (pvTrk[t].miss >= PV_TRK_KILL) pvTrk[t].active = 0;   /* one-pole is ~off by now */
			else nAct++;
			continue;
		}
		nAct++;
		float fdn = pvTrk[t].freq * (float) PITCH_RATIO_DOWN;
		float fup = pvTrk[t].freq * (float) PITCH_RATIO_UP;
		pvTrk[t].oFrDn = (fdn > 1e-4f && fdn < PV_OSC_NYQ) ? fdn : 0.0f;
		pvTrk[t].oFrUp = (fup > 1e-4f && fup < PV_OSC_NYQ) ? fup : 0.0f;
		float tg = pvTrk[t].amp * PV_AMP_SCALE;
#if PV_EQ
		pvTrk[t].oTgDn = (pvTrk[t].oFrDn > 0.0f) ? tg * pv_eq_lut(pvEqDn, pvTrk[t].oFrDn) : 0.0f;
		pvTrk[t].oTgUp = (pvTrk[t].oFrUp > 0.0f) ? tg * pv_eq_lut(pvEqUp, pvTrk[t].oFrUp) : 0.0f;
#else
		pvTrk[t].oTgDn = (pvTrk[t].oFrDn > 0.0f) ? tg : 0.0f;
		pvTrk[t].oTgUp = (pvTrk[t].oFrUp > 0.0f) ? tg : 0.0f;
#endif
	}
	pvTrkActive = nAct;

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
			if (!nowIn[t] && pvOscMember[t]) pvOscDrop++;
			if (nowIn[t]) pvTrkHop[t] = pvHopDone;      /* phase counts as current for this hop */
			pvOscMember[t] = nowIn[t];
		}
		memcpy((void *) pvOscList, lTrk, (size_t) n);
		__DMB();                                        /* list visible before pvOscN rises */
		pvOscN = (uint8_t) n;
	}

	uint32_t hc = PV_CYC() - t0;
	pvHopCyc = hc;
	if (hc > pvHopCycMax) pvHopCycMax = hc;
}

#endif /* PITCH_ENGINE == PITCH_ENGINE_PV */
