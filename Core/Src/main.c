/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdlib.h"
#include "string.h"
#include "codecSetup.h"
#define ARM_MATH_CM7
#include "arm_math.h"          /* M_PI / sinf / cosf; the PV engine also uses arm_rfft_fast_f32 */
#include "FreeRTOS.h"
#include "task.h"
#include "pitchShiftPV.h"     /* phase-vocoder engine (selected by PITCH_ENGINE in main.h) */
#include "pitchShiftSTFT.h"   /* STFT phase-vocoder octave up (PITCH_ENGINE_HYBRID) */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ============================================================================
 * Purgatory - polyphonic octaver pedal, granular / delay-line engine
 *
 * Two independent voices read a shared delay line, each with two read heads half
 * a grain apart (sin^2/cos^2 crossfade):
 *   down voice (octave down)  grainVoice()   - reads at 0.5x, grain jumps
 *                                              FORWARD on the phase wrap
 *   up voice   (octave up)    grainVoiceUp() - reads at 2x from an anti-alias
 *                                              filtered copy, grain jumps BACK
 * On every grain change a WSOLA cross-correlation search aligns the newly
 * starting head in phase with its partner head (kills warble). The search runs
 * in wsolaTask, not the I2S ISR -> BUFFER_SIZE can be tiny.
 *
 * Mix in the I2S ISR:  out = dry*leftIn + down*downOut*PITCH_MAKEUP_DOWN + up*upOut*PITCH_MAKEUP_UP
 *   dry passes at unity; makeup applies to the wet voices only. The three levels
 *   ramp per sample -> smooth preset changes.
 * Latency per voice ~= (GRAIN_BASE + GRAIN_SIZE/2) / fs   (~19-25 ms).
 * PITCH_ENGINE_HYBRID (main.h): only the up voice runs here, the down voice
 * comes from the phase vocoder (PE_GRAIN_UP / PE_GRAIN_DOWN / PE_PV).
 * I/D caches are on; the DMA buffers sit in an MPU non-cacheable region.
 * ============================================================================ */

#define BUFFER_SIZE        32            /* I2S DMA block (int16 words, stereo, double-buffered): 8 frames per callback.
                                          * Was 8 (2 frames): per-callback costs (ISR entry, HAL, oscillator state
                                          * load/store) every 2 frames ate ~46 % CPU with 50 oscillators; now ~25-28 %
                                          * (pvDiag.isrAvg ~20-23 k of 80 k). +~0.25 ms latency. */
#define SAMPLERATE         47991          /* actual I2S rate (for the filter coefficients) */

/* 1 = codec input copied straight to the output (both channels, bit-exact): no
 * high-pass, no pitch engine (its task is never woken), no mix, no limiter.
 * For checking the analog path / codec on their own. */
#define AUDIO_PASSTHROUGH  0

/* Input high-pass (2nd-order Butterworth) on leftIn - before the pitch engine
 * AND the dry. Removes DC / subsonic rumble / handling thump before the tracker
 * can lock onto it. 30 Hz is drop-tuning-neutral (2nd order @ 30 Hz is ~-0.7 dB
 * at 62 Hz drop-B, ~-0.3 dB at 82 Hz low E). Only ~4-6 dB on mains hum
 * (50/60 Hz); toward 45-55 Hz for more, at the cost of drop-B/C fundamental
 * level. 0 = bypass. */
#define INPUT_HP_HZ        30.0f

/* Output limiter on the final mix before the int16 clamp (instant attack,
 * exponential release); docs/ARCHITECTURE.md section 9. 0 = clamp only. */
#define OUT_LIMITER        1
#define OUT_LIM_THRESH     0.95f          /* full-scale fraction where limiting starts */
#define OUT_LIM_REL_MS     100.0f         /* release time constant */

/* PITCH_RATIO_DOWN / PITCH_RATIO_UP + PITCH_ENGINE live in main.h (both engines
 * share them). */

/* --- delay line / crossfade (both voices) --- */
#define GRAIN_BUF_SIZE     8192           /* delay-line length, MUST be a power of two (wrap via &-mask) */
#define GRAIN_ENV_SIZE     512            /* sin^2 crossfade LUT, power of two */

/* --- down voice (octave down) ---
 * Plays forward at 0.5x; the grain jumps forward on the wrap (restart at
 * ~grainWrite - GRAIN_BASE_DELAY). */
#define GRAIN_SIZE_DOWN    1400.0f        /* grain length (samples) */
#define GRAIN_BASE_DELAY   1000            /* min read distance behind the write pointer */

/* --- up voice (octave up), two bands ---
 * Each band plays forward at 2x; the grain jumps BACK on the wrap (restart at
 * ~grainWrite - base - grain -> its own WSOLA base).
 * A 4th-order Butterworth low-pass precedes the 2x read, else source content
 * above fs/4 folds back. Then a Linkwitz-Riley crossover (4th order, the two
 * bands sum flat) splits it at UP_XOVER_HZ into two delay lines. Each band has
 * its own read heads (sin windows, equally spaced) and its own WSOLA search on
 * its OWN signal, LPC-whitened (every partial counts, not just the loudest note
 * -> less "notes fighting" on chords): on chords each search only has to line
 * up its band's partials, and each new head is aligned against the mix of the
 * other heads. Crossfade: correlation-adaptive (good match -> amplitude-
 * complementary, poor match -> equal power, no dip). Low band: long grains,
 * 2 heads (smooth on chords). High band: shorter grains (the pick attack lives
 * there: ~13 ms instead of ~18), 4 heads (each grain change swaps 1/4 of the
 * sound). Tuned offline on the reamp DI with testdata/analysis/gran_model.py +
 * gran_eval.py (variant H2: C4 + 4 heads high + adaptive + whitened search). */
#define GRAIN_UP_LP_HZ     1500.0f        /* anti-alias cutoff (brightness / aliasing trade-off); octave flat to ~3 kHz */
#define UP_XOVER_HZ        500.0f         /* band split (input frequency) */
#define UPLO_GRAIN         1700           /* low band grain (samples). Larger = less warble, more latency. */
#define UPLO_BASE          1000           /* low band min read distance. MUST be > UPLO_SEARCH + 16. */
#define UPLO_SEARCH        900            /* low band +/- search range >= lowest period (drop B ~778) */
#define UPLO_WIN           1536           /* low band correlation window */
#define UPHI_GRAIN         1000           /* high band grain */
#define UPHI_BASE          500            /* high band min read distance. MUST be > UPHI_SEARCH + 16. */
#define UPHI_SEARCH        450            /* high band +/- search range */
#define UPHI_WIN           768            /* high band correlation window */
#define UPLO_HEADS         2              /* read heads per band, equally spaced (2..UP_MAX_HEADS) */
#define UPHI_HEADS         4
#define UP_MAX_HEADS       4
#define UP_LPC_ORDER       12             /* whitening filter of the WSOLA search signal */
#define UP_LPC_BLOCK       1024           /* its analysis window (Hann), samples */
#define UP_LPC_HOP         512            /* coefficient update period, samples (power of two) */

/* --- WSOLA (jump correction on grain change) ---
 * Cross-correlates the newly starting grain against the partner head's current
 * position and picks the jump distance with the best match -> phase-aligned
 * crossfade, even on sustained notes.
 * The ISR kicks the search WSOLA_TASK_LEAD*grain BEFORE the wrap (projecting the
 * anchor positions to the post-wrap state); wsolaTask computes it and stores the
 * result in offXn, which the ISR adopts at the wrap. */
#define WSOLA_TASK_LEAD    0.22f          /* lead as a grain fraction (~4.7-5.5 ms for the task) */

#define WSOLA_SEARCH       900            /* down: +/- search range (samples), < GRAIN_BASE_DELAY - 8 */
#define WSOLA_STEP         24             /* down: coarse search stride (parabola refines sub-sample) */
#define WSOLA_WIN          768            /* down: correlation window >= lowest period (~585 for E2) */
#define WSOLA_WIN_STEP     24              /* down: window stride */

#define WSOLA_COARSE_UP    28             /* up (both bands): coarse search stride (2-stage search) */
#define WSOLA_FINE_UP      4              /* up: fine search stride around the coarse maximum */
#define WSOLA_WIN_STEP_UP  24              /* up: window stride */

/* --- search-signal low-pass (down voice only) ---
 * For the cross-correlation ONLY, not grain playback. Strips the high harmonics
 * so on chords the correlation locks onto the low fundamentals (bass string)
 * instead of jumping between notes - playback stays full-bandwidth. 2nd-order
 * Butterworth. Chosen for guitar: the fundamentals of all
 * chord bass notes (drop-D ~73 Hz to high barre chords ~165 Hz) pass cleanly,
 * the harmonic collision zone above is attenuated. Lower = more chord stability,
 * worse high single-note tracking. */
#define WSOLA_SEARCH_LP_HZ 160.0f

#if (WSOLA_SEARCH + 8 > GRAIN_BASE_DELAY)
#error "WSOLA_SEARCH too large for GRAIN_BASE_DELAY"
#endif
#if (UPLO_SEARCH + 16 > UPLO_BASE) || (UPHI_SEARCH + 16 > UPHI_BASE)
#error "up voice: search range too large for its base delay"
#endif
#if (2 * (UPLO_BASE + UPLO_GRAIN) + UPLO_WIN + UPLO_SEARCH > GRAIN_BUF_SIZE) || \
    (2 * (UPHI_BASE + UPHI_GRAIN) + UPHI_WIN + UPHI_SEARCH > GRAIN_BUF_SIZE)
#error "GRAIN_BUF_SIZE too small for the up voice"
#endif

/* Preset indices into controlData[] (3 foot-switch presets x up/dry/down) */
#define upRedIndex 0
#define dryRedIndex 2
#define downRedIndex 1
#define upBlueIndex 3
#define dryBlueIndex 5
#define downBlueIndex 4
#define upGreenIndex 6
#define dryGreenIndex 8
#define downGreenIndex 7
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define INT16_TO_FLOAT (1.0f / 32768.0f)
#define FLOAT_TO_INT16 32768.0f
#define CONTROL_SETTING_ALPHA 0.0f        /* EMA smoothing of the pot values (0 = off) */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c4;

I2S_HandleTypeDef hi2s2;
DMA_HandleTypeDef hdma_spi2_tx;
DMA_HandleTypeDef hdma_spi2_rx;

TIM_HandleTypeDef htim3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
HAL_StatusTypeDef dmaStatus;
uint8_t codecStatus;

/* DMA targets: own 256-byte-aligned MPU non-cacheable region (.dma_buffer, see
 * the linker script + MPU_Config). D-cache is on -> without this region the CPU
 * would see stale codec samples / the codec stale DAC values. */
__attribute__((section(".dma_buffer"))) int16_t  adcData[BUFFER_SIZE];
__attribute__((section(".dma_buffer"))) int16_t  dacData[BUFFER_SIZE];
__attribute__((section(".dma_buffer"))) uint16_t potData[9];

static volatile int16_t *inBufPtr;
static volatile int16_t *outBufPtr = &dacData[0];

uint8_t dataReadyFlag = 0;

float controlData[9] = {2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};

/* accumulated per processData() call, portYIELD_FROM_ISR at the end (both engines) */
static BaseType_t wsWoken;

/* Input high-pass (both engines): one RBJ high-pass biquad @ INPUT_HP_HZ,
 * Q = 1/sqrt(2), DF2T. Coefficients built in audioEngineInit. */
static float inpHpB0, inpHpB1, inpHpB2, inpHpA1, inpHpA2, inpHpS1, inpHpS2;
#if OUT_LIMITER
static float outLimRel;                             /* output limiter release coefficient per sample (audioEngineInit) */
#endif

#if PE_GRAIN_UP
/* ================= granular engine - state ================= */

/* Delay lines (dry history), all written at grainWrite. The down voice reads
 * grains from grainBuf directly and runs its WSOLA search on grainBufCorr
 * (heavily low-passed - alignment only, not playback). The up voice reads its
 * two bands from grainBufLo / grainBufHi (anti-alias filtered, then split) and
 * searches each band on its whitened copy grainWhLo / grainWhHi. */
#if PE_GRAIN_DOWN
static float   grainBuf[GRAIN_BUF_SIZE];
static float   grainBufCorr[GRAIN_BUF_SIZE];
#endif
static float   grainBufLo[GRAIN_BUF_SIZE];
static float   grainBufHi[GRAIN_BUF_SIZE];
static float   grainWhLo[GRAIN_BUF_SIZE];
static float   grainWhHi[GRAIN_BUF_SIZE];
static int32_t grainWrite = 0;               /* write index, runs mod GRAIN_BUF_SIZE */
static float   grainEnv[GRAIN_ENV_SIZE];     /* sin^2 crossfade window (built in audioEngineInit) */
static float   grainSin[GRAIN_ENV_SIZE];     /* sin(pi*ph) = sqrt of grainEnv: up-voice head gains */
static float   lpcWin[UP_LPC_BLOCK];         /* Hann window of the whitening analysis */

/* Anti-alias low-pass for the up voice: 4th-order Butterworth = two cascaded
 * biquads (transposed direct form II). Coefficients in audioEngineInit (Q1/Q2 =
 * Butterworth pole Q for n = 4). */
static float grLp1B0, grLp1B1, grLp1B2, grLp1A1, grLp1A2, grLp1S1, grLp1S2;
static float grLp2B0, grLp2B1, grLp2B2, grLp2A1, grLp2A2, grLp2S1, grLp2S2;

/* One biquad, DF2T (crossover). */
typedef struct { float b0, b1, b2, a1, a2, s1, s2; } Biquad;
static inline float biquadRun(Biquad *q, float x) {
	float y = q->b0 * x + q->s1;
	q->s1 = q->b1 * x - q->a1 * y + q->s2;
	q->s2 = q->b2 * x - q->a2 * y;
	return y;
}
/* Up-voice crossover: Linkwitz-Riley 4th order = two cascaded 2nd-order
 * Butterworth low-passes / high-passes at UP_XOVER_HZ (LP + HP sum flat). */
static Biquad xoLp[2], xoHp[2];

#if PE_GRAIN_DOWN
/* Search-signal low-pass for grainBufCorr: 2nd-order Butterworth (one RBJ
 * low-pass biquad, Q = 1/sqrt(2)), DF2T. Coefficients in audioEngineInit. */
static float grScB0, grScB1, grScB2, grScA1, grScA2, grScS1, grScS2;
#endif

/* State of one voice: two read heads half a grain apart.
 *   phX   - grain phase 0..1 (down: counts up, up: counts down)
 *   offX  - active WSOLA jump correction (within the running grain)
 *   offXn - precomputed by wsolaTask; adopted into offX at the grain change ->
 *           no offset jump mid-grain (= click)
 *   armX  - 1: the search for the coming grain still needs to be kicked off */
typedef struct {
	float   phA, phB;
	float   offA, offB;
	float   offAn, offBn;
	uint8_t armA, armB;
} GrainVoiceState;
#if PE_GRAIN_DOWN
static GrainVoiceState gvsDown = { 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };
#endif

/* One band of the up voice: delay line + whitened search copy, grain geometry,
 * the heads (phase counts down 1 -> 0, equally spaced), their WSOLA requests
 * and the whitening coefficients.
 *   off[k]  - active WSOLA jump correction of head k (within its running grain)
 *   offn[k] - precomputed by wsolaTask, adopted at head k's grain change
 *   r[k], rn[k] - match quality (normalized correlation, 0..1) of the running /
 *             coming grain: drives the adaptive crossfade
 *   arm[k]  - 1: the search for head k's coming grain still needs kicking off
 * Request of head k (written by the ISR, read by wsolaTask under a critical
 * section): its landing anchor qSelf, and the anchors + window weights of the
 * other heads at the grain change (the reference = their mix). */
typedef struct {
	float           *buf, *wh;
	float            gsize, rate;          /* grain length, phase step per sample (negative) */
	int32_t          base, search, win, heads;
	float            ph0;                  /* master phase; head k = frac(ph0 + k/heads) -> exact spacing, no float drift between heads */
	float            ph[UP_MAX_HEADS], off[UP_MAX_HEADS], offn[UP_MAX_HEADS];
	float            r[UP_MAX_HEADS], rn[UP_MAX_HEADS];
	uint8_t          arm[UP_MAX_HEADS];
	volatile int32_t qSelf[UP_MAX_HEADS];
	volatile int32_t qPos[UP_MAX_HEADS][UP_MAX_HEADS - 1];
	volatile float   qW[UP_MAX_HEADS][UP_MAX_HEADS - 1];
	volatile uint8_t pend[UP_MAX_HEADS];
	float            lpc[2][UP_LPC_ORDER + 1];   /* double-buffered: the task writes the inactive set, then flips */
	volatile uint8_t lpcSel;
} UpBand;
static UpBand upLo, upHi;
static volatile int32_t upLpcEnd;            /* grainWrite at the last whitening update request */
static volatile uint8_t upLpcPend;

static void upBandInit(UpBand *u, float *buf, float *wh, int32_t grain, int32_t base, int32_t search,
                       int32_t win, int32_t heads) {
	memset(u, 0, sizeof *u);
	u->buf = buf; u->wh = wh;
	u->gsize = (float) grain; u->rate = (1.0f - PITCH_RATIO_UP) / (float) grain;
	u->base = base; u->search = search; u->win = win; u->heads = heads;
	for (int k = 0; k < heads; k++) {
		u->ph[k] = (float) k / (float) heads;
		u->r[k] = u->rn[k] = 1.0f;
		u->arm[k] = 1;
	}
	u->lpc[0][0] = u->lpc[1][0] = 1.0f;          /* identity until the first update */
}

/* WSOLA search task: the ISR stores each head's anchor positions and sets the
 * pend flag; the task computes the cross-correlation (burst load out of the I2S
 * callback). rSelf/rRef are absolute buffer indices into long-written history
 * samples -> race-free against the write pointer. */
static StaticTask_t wsolaTaskTCB;
static uint32_t     wsolaTaskStack[768];     /* 3 KB - the searches (reference window on the stack) + whitening update; big buffers are static */
osThreadId_t        wsolaTaskHandle;
const osThreadAttr_t wsolaTask_attributes = {
	.name = "wsolaTask", .cb_mem = &wsolaTaskTCB, .cb_size = sizeof(wsolaTaskTCB),
	.stack_mem = wsolaTaskStack, .stack_size = sizeof(wsolaTaskStack),
	/* hybrid: one above pvTask (BelowNormal) - the search is short but must land
	 * before the grain change, not wait behind a 2 ms analysis hop */
	.priority = (osPriority_t) (PE_PV ? osPriorityBelowNormal1 : osPriorityBelowNormal),
};
#if PE_GRAIN_DOWN
static volatile int32_t wsDnA_rSelf, wsDnA_rRef, wsDnB_rSelf, wsDnB_rRef;   /* down voice, head A / B */
static volatile uint8_t wsDnA_pend, wsDnB_pend;
#endif
void StartWsolaTask(void *argument);
#endif /* PE_GRAIN_UP - state */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C4_Init(void);
static void MX_I2S2_Init(void);
static void MX_TIM3_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
/* StartWsolaTask is declared above (USER CODE PV). */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* I2S full-duplex DMA, double-buffered: half callback -> first half, complete
 * callback -> second half. Both run in the DMA IRQ (NVIC priority 5). */
void HAL_I2SEx_TxRxHalfCpltCallback(I2S_HandleTypeDef *hi2s) {
	inBufPtr  = &adcData[0];
	outBufPtr = &dacData[0];
	processData();
}

void HAL_I2SEx_TxRxCpltCallback(I2S_HandleTypeDef *hi2s) {
	inBufPtr  = &adcData[BUFFER_SIZE / 2];
	outBufPtr = &dacData[BUFFER_SIZE / 2];
	processData();
}

/* One-time pitch-engine init (before osKernelStart). */
void audioEngineInit(void) {

	/* Input high-pass (2nd-order Butterworth, RBJ high-pass, both engines).
	 * INPUT_HP_HZ 0 -> passthrough coefficients (the compiler drops the dead
	 * branch since INPUT_HP_HZ is constant). */
	if (INPUT_HP_HZ > 0.0f) {
		const float w0 = 2.0f * (float) M_PI * INPUT_HP_HZ / (float) SAMPLERATE;
		const float cw = cosf(w0), sw = sinf(w0);
		const float alpha = sw / (2.0f * 0.70710678f);
		const float a0 = 1.0f + alpha;
		inpHpB0 = (1.0f + cw) * 0.5f / a0;
		inpHpB1 = -(1.0f + cw) / a0;
		inpHpB2 = inpHpB0;
		inpHpA1 = (-2.0f * cw) / a0;
		inpHpA2 = (1.0f - alpha) / a0;
	} else {
		inpHpB0 = 1.0f; inpHpB1 = inpHpB2 = inpHpA1 = inpHpA2 = 0.0f;
	}
	inpHpS1 = inpHpS2 = 0.0f;
#if OUT_LIMITER
	outLimRel = 1.0f - expf(-1.0f / (OUT_LIM_REL_MS * 0.001f * (float) SAMPLERATE));
#endif

#if PE_PV
	pv_init((float) SAMPLERATE);
#endif
#if PE_STFT_UP
	stft_init((float) SAMPLERATE);
#endif
#if PE_GRAIN_UP
	for (uint32_t i = 0; i < GRAIN_BUF_SIZE; i++) {
#if PE_GRAIN_DOWN
		grainBuf[i] = 0.0f; grainBufCorr[i] = 0.0f;
#endif
		grainBufLo[i] = 0.0f; grainBufHi[i] = 0.0f; grainWhLo[i] = 0.0f; grainWhHi[i] = 0.0f;
	}
	for (uint32_t i = 0; i < GRAIN_ENV_SIZE; i++)
		grainSin[i] = sinf((float) M_PI * (float) i / (float) GRAIN_ENV_SIZE);
	for (uint32_t i = 0; i < UP_LPC_BLOCK; i++)          /* symmetric Hann */
		lpcWin[i] = 0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) i / (float) (UP_LPC_BLOCK - 1));

	/* sin^2 crossfade window (Hann): eB = 1 - eA -> the two heads sum to 1 */
	for (uint32_t i = 0; i < GRAIN_ENV_SIZE; i++) {
		float s = sinf((float) M_PI * (float) i / (float) GRAIN_ENV_SIZE);
		grainEnv[i] = s * s;
	}

	grainWrite = 0;
#if PE_GRAIN_DOWN
	gvsDown = (GrainVoiceState){ 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };
	wsDnA_pend = wsDnB_pend = 0;
#endif
	upBandInit(&upLo, grainBufLo, grainWhLo, UPLO_GRAIN, UPLO_BASE, UPLO_SEARCH, UPLO_WIN, UPLO_HEADS);
	upBandInit(&upHi, grainBufHi, grainWhHi, UPHI_GRAIN, UPHI_BASE, UPHI_SEARCH, UPHI_WIN, UPHI_HEADS);
	upLpcPend = 0;

	/* Up-voice crossover: LR4 = 2x RBJ 2nd-order Butterworth (Q = 1/sqrt(2))
	 * low-pass / high-pass at UP_XOVER_HZ. */
	{
		const float w0 = 2.0f * (float) M_PI * UP_XOVER_HZ / (float) SAMPLERATE;
		const float cw = cosf(w0), sw = sinf(w0);
		const float alpha = sw / (2.0f * 0.70710678f);
		const float a0 = 1.0f + alpha;
		for (int s = 0; s < 2; s++) {
			xoLp[s] = (Biquad){ (1.0f - cw) * 0.5f / a0, (1.0f - cw) / a0, (1.0f - cw) * 0.5f / a0,
			                    (-2.0f * cw) / a0, (1.0f - alpha) / a0, 0.0f, 0.0f };
			xoHp[s] = (Biquad){ (1.0f + cw) * 0.5f / a0, -(1.0f + cw) / a0, (1.0f + cw) * 0.5f / a0,
			                    (-2.0f * cw) / a0, (1.0f - alpha) / a0, 0.0f, 0.0f };
		}
	}

	/* Anti-alias LP for the up voice: 4th-order Butterworth @ GRAIN_UP_LP_HZ,
	 * two cascaded RBJ low-pass biquads (Butterworth pole Q for n = 4). */
	{
		const float w0 = 2.0f * (float) M_PI * GRAIN_UP_LP_HZ / (float) SAMPLERATE;
		const float cw = cosf(w0), sw = sinf(w0);
		const float qs[2] = { 0.54119610f, 1.30656296f };
		float *dst[2][5] = {
			{ &grLp1B0, &grLp1B1, &grLp1B2, &grLp1A1, &grLp1A2 },
			{ &grLp2B0, &grLp2B1, &grLp2B2, &grLp2A1, &grLp2A2 },
		};
		for (int s = 0; s < 2; s++) {
			float alpha = sw / (2.0f * qs[s]);
			float a0 = 1.0f + alpha;
			*dst[s][0] = (1.0f - cw) * 0.5f / a0;   /* b0 */
			*dst[s][1] = (1.0f - cw) / a0;          /* b1 */
			*dst[s][2] = *dst[s][0];                /* b2 */
			*dst[s][3] = (-2.0f * cw) / a0;         /* a1 */
			*dst[s][4] = (1.0f - alpha) / a0;       /* a2 */
		}
		grLp1S1 = grLp1S2 = grLp2S1 = grLp2S2 = 0.0f;
	}

#if PE_GRAIN_DOWN
	/* Search-signal low-pass (down voice): one RBJ low-pass biquad @ WSOLA_SEARCH_LP_HZ,
	 * Q = 1/sqrt(2) (2nd-order Butterworth). */
	{
		const float w0 = 2.0f * (float) M_PI * WSOLA_SEARCH_LP_HZ / (float) SAMPLERATE;
		const float cw = cosf(w0), sw = sinf(w0);
		const float alpha = sw / (2.0f * 0.70710678f);
		const float a0 = 1.0f + alpha;
		grScB0 = (1.0f - cw) * 0.5f / a0;
		grScB1 = (1.0f - cw) / a0;
		grScB2 = grScB0;
		grScA1 = (-2.0f * cw) / a0;
		grScA2 = (1.0f - alpha) / a0;
		grScS1 = grScS2 = 0.0f;
	}
#endif /* PE_GRAIN_DOWN */
#endif /* PE_GRAIN_UP */

	/* dataReadyFlag is set in StartDefaultTask (only after osKernelStart) */
}

#if PE_GRAIN_UP
/* ============================================================================
 * Granular engine - processing (in the I2S ISR, except the WSOLA search)
 * ============================================================================ */

/* Interpolated (Catmull-Rom) read of 'buf' at fractional position 'rp'.
 * GRAIN_BUF_SIZE MUST be a power of two (wrap via &-mask). */
static inline float grainReadAt(const float *buf, float rp) {
	if (rp < 0.0f) rp += (float) GRAIN_BUF_SIZE;
	int32_t m  = GRAIN_BUF_SIZE - 1;
	int32_t i1 = (int32_t) rp;                 /* rp >= 0 -> truncation == floor */
	float   x  = rp - (float) i1;

	float y0 = buf[(i1 - 1) & m];
	float y1 = buf[ i1       & m];
	float y2 = buf[(i1 + 1) & m];
	float y3 = buf[(i1 + 2) & m];
	float c1 = 0.5f * (y2 - y0);
	float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
	float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
	return ((c3 * x + c2) * x + c1) * x + y1;
}

#if PE_GRAIN_DOWN
/* --- WSOLA search, down voice --- */

/* NORMALIZED cross-correlation of 'buf' at position a against position b,
 * windowed backwards (never reads past the write pointer):
 *   sum(a*b) / sqrt(sum(a*a) * sum(b*b))   -> result in [-1, 1].
 * Level-independent: the search locks onto the best waveform SIMILARITY, not
 * the loudest spot. 'buf' is grainBufCorr (search low-pass), i.e. without the
 * high harmonics -> on chords the correlation has fewer competing side peaks
 * and locks stably onto the bass periodicity.
 * Silence (almost no energy) -> -2 (never chosen). */
static float grainCorr(const float *buf, int32_t a, int32_t b) {
	int32_t m = GRAIN_BUF_SIZE - 1;
	float ab = 0.0f, aa = 0.0f, bb = 0.0f;
	for (int k = 0; k < WSOLA_WIN; k += WSOLA_WIN_STEP) {
		float x = buf[(a - k) & m];
		float y = buf[(b - k) & m];
		ab += x * y;  aa += x * x;  bb += y * y;
	}
	if (aa < 1.0e-12f || bb < 1.0e-12f) return -2.0f;
	return ab / sqrtf(aa * bb);
}

/* Jump correction (samples, fractional): coarse search around rBase, then
 * parabolic refinement -> sub-sample. rBase = landing position of the new grain
 * (head position with off=0), rRef = current position of the partner head. */
static float grainWsolaSearch(const float *buf, int32_t rBase, int32_t rRef) {
	float bestS = -1.0e30f;
	int   bestO = 0;
	for (int o = -WSOLA_SEARCH; o <= WSOLA_SEARCH; o += WSOLA_STEP) {
		float s = grainCorr(buf, rBase + o, rRef);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	if (bestS < 1.0e-9f) return 0.0f;                                  /* silence -> neutral */
	if (bestO <= -WSOLA_SEARCH || bestO >= WSOLA_SEARCH)               /* at the edge -> don't refine */
		return (float) bestO;

	float sm  = grainCorr(buf, rBase + bestO - WSOLA_STEP, rRef);
	float sp  = grainCorr(buf, rBase + bestO + WSOLA_STEP, rRef);
	float den = sm - 2.0f * bestS + sp;
	float fr  = (den < -1.0e-9f) ? (0.5f * (sm - sp) / den) : 0.0f;
	if (fr > 1.0f) fr = 1.0f; else if (fr < -1.0f) fr = -1.0f;
	return (float) bestO + fr * (float) WSOLA_STEP;
}
#endif /* PE_GRAIN_DOWN */

/* --- WSOLA search, up voice (per band): whitened copy, mix reference, 2-stage --- */

#define UP_WIN_N_MAX ((UPLO_WIN > UPHI_WIN ? UPLO_WIN : UPHI_WIN) / WSOLA_WIN_STEP_UP)

/* Normalized correlation of the window ending at 'a' (backwards, stride
 * WSOLA_WIN_STEP_UP) against the reference ref[0..n-1] (energy rr). */
static float grainCorrRef(const float *buf, int32_t a, const float *ref, float rr, int32_t n) {
	int32_t m = GRAIN_BUF_SIZE - 1;
	float ab = 0.0f, aa = 0.0f;
	for (int32_t j = 0; j < n; j++) {
		float x = buf[(a - j * WSOLA_WIN_STEP_UP) & m];
		ab += x * ref[j];  aa += x * x;
	}
	if (aa < 1.0e-12f || rr < 1.0e-12f) return -2.0f;
	return ab / sqrtf(aa * rr);
}

/* Search for one head's coming grain. Reference = the other heads' windows at
 * the grain change, mixed with their crossfade weights (2 heads: just the
 * partner). Coarse over the whole range, fine around the maximum, parabola.
 * Returns the jump correction; *quality = best normalized correlation (0..1,
 * drives the adaptive crossfade; 0 on silence). */
static float grainWsolaSearchUp(const UpBand *u, int32_t rSelf, const int32_t *pos, const float *w, float *quality) {
	const float  *buf = u->wh;
	const int32_t S = u->search, n = u->win / WSOLA_WIN_STEP_UP, m = GRAIN_BUF_SIZE - 1;
	float ref[UP_WIN_N_MAX], rr = 0.0f;
	for (int32_t j = 0; j < n; j++) {
		float v = 0.0f;
		for (int32_t q = 0; q < u->heads - 1; q++) v += w[q] * buf[(pos[q] - j * WSOLA_WIN_STEP_UP) & m];
		ref[j] = v;  rr += v * v;
	}
	float bestS = -1.0e30f;
	int   bestO = 0;
	for (int o = -S; o <= S; o += WSOLA_COARSE_UP) {
		float s = grainCorrRef(buf, rSelf + o, ref, rr, n);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	if (bestS < 1.0e-9f) { *quality = 0.0f; return 0.0f; }        /* silence -> neutral */

	int lo = bestO - WSOLA_COARSE_UP, hi = bestO + WSOLA_COARSE_UP;
	if (lo < -S) lo = -S;
	if (hi >  S) hi =  S;
	for (int o = lo; o <= hi; o += WSOLA_FINE_UP) {
		float s = grainCorrRef(buf, rSelf + o, ref, rr, n);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	*quality = (bestS > 1.0f) ? 1.0f : bestS;
	if (bestO <= -S || bestO >= S)
		return (float) bestO;

	float sm  = grainCorrRef(buf, rSelf + bestO - WSOLA_FINE_UP, ref, rr, n);
	float sp  = grainCorrRef(buf, rSelf + bestO + WSOLA_FINE_UP, ref, rr, n);
	float den = sm - 2.0f * bestS + sp;
	float fr  = (den < -1.0e-9f) ? (0.5f * (sm - sp) / den) : 0.0f;
	if (fr > 1.0f) fr = 1.0f; else if (fr < -1.0f) fr = -1.0f;
	return (float) bestO + fr * (float) WSOLA_FINE_UP;
}

/* Whitening coefficients of one band from the last UP_LPC_BLOCK samples before
 * 'end' (Hann window, autocorrelation method, 0.1 % white-noise correction,
 * Levinson). Written into the inactive set, then flipped (ISR reads lpcSel). */
static float lpcSeg[UP_LPC_BLOCK];
static void upLpcUpdate(UpBand *u, int32_t end) {
	const int32_t m = GRAIN_BUF_SIZE - 1;
	for (int32_t j = 0; j < UP_LPC_BLOCK; j++) lpcSeg[j] = u->buf[(end - UP_LPC_BLOCK + j) & m] * lpcWin[j];
	float r[UP_LPC_ORDER + 1];
	for (int i = 0; i <= UP_LPC_ORDER; i++) {
		float s = 0.0f;
		for (int32_t j = 0; j < UP_LPC_BLOCK - i; j++) s += lpcSeg[j] * lpcSeg[j + i];
		r[i] = s;
	}
	if (r[0] <= 1.0e-12f) return;                                  /* silence: keep the old filter */
	r[0] *= 1.001f;
	float a[UP_LPC_ORDER + 1] = { 1.0f }, t[UP_LPC_ORDER + 1], e = r[0];
	for (int i = 1; i <= UP_LPC_ORDER; i++) {
		float acc = r[i];
		for (int j = 1; j < i; j++) acc += a[j] * r[i - j];
		float k = -acc / e;
		for (int j = 1; j < i; j++) t[j] = a[j] + k * a[i - j];
		for (int j = 1; j < i; j++) a[j] = t[j];
		a[i] = k;
		e *= (1.0f - k * k);
		if (e <= 0.0f) break;
	}
	uint8_t sel = u->lpcSel ^ 1u;
	for (int i = 0; i <= UP_LPC_ORDER; i++) u->lpc[sel][i] = a[i];
	__DMB();
	u->lpcSel = sel;
}

/* --- WSOLA task hookup --- */

/* Called from the ISR: WSOLA_TASK_LEAD*grain BEFORE the grain change, kicks off
 * the search for this head. Anchors rSelf/rRef are projected to the state AFTER
 * the wrap - the own head is then at 'selfPh' (up: 1, down: 0), the partner head
 * always at phase 0.5 (both heads run at the same speed, half a grain apart).
 * Since rA-rB is thus constant over the whole grain, the alignment holds no
 * matter when the task runs. */
static inline void wsolaArm(uint8_t *arm, float dToWrap, float selfPh, float partnerOff,
                            int32_t baseDelay, float gsize,
                            volatile int32_t *rSelf, volatile int32_t *rRef, volatile uint8_t *pend) {
	if (!*arm || dToWrap >= WSOLA_TASK_LEAD) return;
	*arm = 0;
	int32_t Gw = grainWrite + (int32_t) (dToWrap * gsize);         /* grainWrite at the wrap */
	*rSelf = Gw - baseDelay - (int32_t) (selfPh * gsize);
	*rRef  = Gw - baseDelay - (int32_t) (0.5f   * gsize) + (int32_t) partnerOff;
	*pend  = 1;
	if (wsolaTaskHandle) vTaskNotifyGiveFromISR((TaskHandle_t) wsolaTaskHandle, &wsWoken);
}

/* --- The two voices (each two sin^2/cos^2 crossfaded read heads) --- */

#if PE_GRAIN_DOWN
/* Down voice: two read heads half a grain apart, sin^2/cos^2 crossfaded. Phase
 * counts up (rate > 0), wraps at 1. On the wrap the jump correction offXn
 * precomputed by wsolaTask is adopted. */
static inline float grainVoice(const float *buf, GrainVoiceState *v, float rate, float gsize) {
	float gw = (float) grainWrite;
	float rA = gw - ((float) GRAIN_BASE_DELAY + v->phA * gsize) + v->offA;
	float rB = gw - ((float) GRAIN_BASE_DELAY + v->phB * gsize) + v->offB;

	uint32_t idx = (uint32_t) (v->phA * (float) GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE - 1);
	float eA = grainEnv[idx];
	float out = eA * grainReadAt(buf, rA) + (1.0f - eA) * grainReadAt(buf, rB);

	/* Kick off the search for the next grain in time (selfPh after wrap = 0) */
	wsolaArm(&v->armA, 1.0f - v->phA, 0.0f, v->offB, GRAIN_BASE_DELAY, gsize,
	         &wsDnA_rSelf, &wsDnA_rRef, &wsDnA_pend);
	wsolaArm(&v->armB, 1.0f - v->phB, 0.0f, v->offA, GRAIN_BASE_DELAY, gsize,
	         &wsDnB_rSelf, &wsDnB_rRef, &wsDnB_pend);

	v->phA += rate;
	if (v->phA >= 1.0f) { v->phA -= 1.0f; v->offA = v->offAn; v->armA = 1; }
	v->phB += rate;
	if (v->phB >= 1.0f) { v->phB -= 1.0f; v->offB = v->offBn; v->armB = 1; }
	return out;
}
#endif /* PE_GRAIN_DOWN */

/* Up voice: request the search for head k's coming grain, WSOLA_TASK_LEAD*grain
 * before its wrap. All anchors are projected to the moment of the wrap (head k
 * then at phase 1 -> lands at Gw - base - grain; head q at its phase then).
 * Since all heads run at the same speed, the alignment holds no matter when the
 * task runs. */
static inline void upArm(UpBand *u, int k) {
	u->arm[k] = 0;
	const float   d  = u->ph[k];                                    /* grain fraction left to the wrap */
	const int32_t Gw = grainWrite + (int32_t) (d * u->gsize);       /* grainWrite at the wrap */
	u->qSelf[k] = Gw - u->base - (int32_t) u->gsize;
	int j = 0;
	for (int q = 0; q < u->heads; q++) {
		if (q == k) continue;
		float p = u->ph[q] - d;
		if (p < 0.0f) p += 1.0f;
		u->qPos[k][j] = Gw - u->base - (int32_t) (p * u->gsize) + (int32_t) u->off[q];
		u->qW[k][j]   = grainEnv[(uint32_t) (p * (float) GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE - 1)];
		j++;
	}
	u->pend[k] = 1;
	if (wsolaTaskHandle) vTaskNotifyGiveFromISR((TaskHandle_t) wsolaTaskHandle, &wsWoken);
}

/* Up voice, one band, one sample: 'heads' read heads, equally spaced, phase
 * counting down 1 -> 0 (each grain plays forward at 2x and jumps back on the
 * wrap). Correlation-adaptive crossfade: head gains g_k = sin(pi ph_k) / sqrt(W)
 * (equal power, W = sum sin^2 = heads/2), overall 1/sqrt(1 + r (S^2 - 1)),
 * S = sum g_k, r = match quality (2 heads: of the newer head's grain, more:
 * weight-averaged). r = 1 -> amplitude-normalized, r = 0 -> equal power: a
 * poorly matching grain change no longer dips. */
static inline float grainVoiceUp(UpBand *u) {
	const float gw = (float) grainWrite;
	const int   H  = u->heads;
	float acc = 0.0f, S = 0.0f, rw = 0.0f;
	for (int k = 0; k < H; k++) {
		const float ph = u->ph[k];
		const float g  = grainSin[(uint32_t) (ph * (float) GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE - 1)];
		acc += g * grainReadAt(u->buf, gw - ((float) u->base + ph * u->gsize) + u->off[k]);
		S   += g;
		rw  += g * g * u->r[k];
		if (u->arm[k] && ph < WSOLA_TASK_LEAD) upArm(u, k);
	}
	const float invW = 2.0f / (float) H;
	const float rbar = (H == 2) ? ((u->ph[0] > 0.5f) ? u->r[0] : u->r[1]) : rw * invW;
	const float S2   = S * S * invW;                                /* (sum of the normalized gains)^2 >= 1 */
	const float out  = acc * sqrtf(invW) / sqrtf(1.0f + rbar * (S2 - 1.0f));

	/* advance the master phase; a head whose phase jumped up has wrapped ->
	 * adopt its precomputed jump correction + match quality, re-arm */
	u->ph0 += u->rate;
	if (u->ph0 < 0.0f) u->ph0 += 1.0f;
	for (int k = 0; k < H; k++) {
		float p = u->ph0 + (float) k / (float) H;
		if (p >= 1.0f) p -= 1.0f;
		if (p > u->ph[k] + 0.5f) { u->off[k] = u->offn[k]; u->r[k] = u->rn[k]; u->arm[k] = 1; }
		u->ph[k] = p;
	}
	return out;
}

/* Whitened sample of one band at write index w (inverse LPC filter on the
 * band's own history) -> the band's search copy. */
static inline float upWhiten(const UpBand *u, int32_t w) {
	const float  *a = u->lpc[u->lpcSel];
	const int32_t m = GRAIN_BUF_SIZE - 1;
	float y = u->buf[w];
	for (int i = 1; i <= UP_LPC_ORDER; i++) y += a[i] * u->buf[(w - i) & m];
	return y;
}

/* --- WSOLA search task --- */

/* Consistent snapshot of a search request. The ISR writes the anchors first,
 * then 'pend'; taskENTER_CRITICAL masks the I2S IRQ (priority 5). */
static inline uint8_t wsTake(volatile uint8_t *pend, volatile int32_t *pS, volatile int32_t *pR,
                             int32_t *s, int32_t *r) {
	uint8_t go;
	taskENTER_CRITICAL();
	go = *pend;
	if (go) { *s = *pS; *r = *pR; *pend = 0; }
	taskEXIT_CRITICAL();
	return go;
}

/* Up voice: take head k's request (consistent snapshot, see wsTake), search,
 * store the result for the ISR to adopt at the wrap. */
static void upSearchAll(UpBand *u) {
	for (int k = 0; k < u->heads; k++) {
		int32_t self, pos[UP_MAX_HEADS - 1];
		float   w[UP_MAX_HEADS - 1];
		uint8_t go;
		taskENTER_CRITICAL();
		go = u->pend[k];
		if (go) {
			self = u->qSelf[k];
			for (int j = 0; j < u->heads - 1; j++) { pos[j] = u->qPos[k][j]; w[j] = u->qW[k][j]; }
			u->pend[k] = 0;
		}
		taskEXIT_CRITICAL();
		if (!go) continue;
		float q;
		u->offn[k] = grainWsolaSearchUp(u, self, pos, w, &q);
		u->rn[k]   = q;
	}
}

/* Runs the cross-correlation searches requested by the ISR. The anchors are
 * absolute buffer indices into long-written history samples -> the running
 * write pointer does not interfere. Result -> gvsX.offXn / upX.offn[]. */
void StartWsolaTask(void *argument) {
	(void) argument;
#if (__FPU_PRESENT == 1)
	__set_FPSCR(__get_FPSCR() | (3UL << 24));      /* flush-to-zero + default-NaN */
#endif
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#if PE_GRAIN_DOWN
		int32_t s, r;
		/* Down voice: correlates on grainBufCorr (search low-pass), not on the
		 * full-bandwidth playback delay line -> more stable alignment on chords
		 * (locks onto the bass fundamentals). */
		if (wsTake(&wsDnA_pend, &wsDnA_rSelf, &wsDnA_rRef, &s, &r))
			gvsDown.offAn = grainWsolaSearch(grainBufCorr, s, r);
		if (wsTake(&wsDnB_pend, &wsDnB_rSelf, &wsDnB_rRef, &s, &r))
			gvsDown.offBn = grainWsolaSearch(grainBufCorr, s, r);
#endif
		/* Up voice: each band on its whitened copy. High band first: its grains
		 * are short, so its lead time is too. Then the whitening update (not
		 * time-critical: the old coefficients stay valid meanwhile). */
		upSearchAll(&upHi);
		upSearchAll(&upLo);
		if (upLpcPend) {
			int32_t e;
			taskENTER_CRITICAL();
			e = upLpcEnd;  upLpcPend = 0;
			taskEXIT_CRITICAL();
			upLpcUpdate(&upHi, e + 1);
			upLpcUpdate(&upLo, e + 1);
		}
	}
}
#endif /* PE_GRAIN_UP - functions */

/* ============================================================================
 * I2S DMA ISR: sample-by-sample mix of dry + both octave voices.
 * The octave voices come either from the granular / WSOLA engine (in this file)
 * or from the phase vocoder (pitchShiftPV.c) - selected by PITCH_ENGINE.
 * ============================================================================ */
/* One input sample: int16 -> float, clamp, input high-pass (removes DC /
 * subsonic, BEFORE engine + dry). DF2T. */
static uint32_t adcClipCnt;                         /* this block's input samples at ADC full scale */
static inline float inputSample(int16_t raw) {
	if (raw >= 32767 || raw <= -32767) adcClipCnt++;
	float leftIn = INT16_TO_FLOAT * raw;
	if (leftIn > 1.0f)       leftIn = 1.0f;
	else if (leftIn < -1.0f) leftIn = -1.0f;
	float xh = leftIn + 1.0e-18f;                       /* denormal guard */
	float yh = inpHpB0 * xh + inpHpS1;
	inpHpS1  = inpHpB1 * xh - inpHpA1 * yh + inpHpS2;
	inpHpS2  = inpHpB2 * xh - inpHpA2 * yh;
	return yh;
}

void processData(void) {
#if AUDIO_PASSTHROUGH
	for (uint16_t n = 0; n < BUFFER_SIZE / 2; n++) outBufPtr[n] = inBufPtr[n];
	return;
#endif
	if (!dataReadyFlag) return;
#if PE_PV
	const uint32_t isrC0 = DWT->CYCCNT;   /* callback cost probe (pvDiag.isrLast / isrMax) */
#endif

	/* Pick the preset once per block (SW_1 -> Blue, SW_2 -> Green, else Red).
	 * dryT/downT/upT = target; the actual mix levels dryS/downS/upS ramp toward
	 * it per sample -> smooth transition instead of a jump on preset change
	 * (also smooths pot turning). */
	float dryT, downT, upT;
	if (HAL_GPIO_ReadPin(GPIOD, SW_1_Pin)) {
		dryT = controlData[dryBlueIndex];  downT = controlData[downBlueIndex];  upT = controlData[upBlueIndex];
	} else if (HAL_GPIO_ReadPin(GPIOD, SW_2_Pin)) {
		dryT = controlData[dryGreenIndex]; downT = controlData[downGreenIndex]; upT = controlData[upGreenIndex];
	} else {
		dryT = controlData[dryRedIndex];   downT = controlData[downRedIndex];   upT = controlData[upRedIndex];
	}
	static float dryS = 0.0f, downS = 0.0f, upS = 0.0f;
	const float presetRampK = 0.0005f;   /* one-pole/sample, ~17 ms transition. Larger = faster. */

#if PE_GRAIN_DOWN
	const float rateDown = (1.0f - PITCH_RATIO_DOWN) / GRAIN_SIZE_DOWN;
#endif
	wsWoken = pdFALSE;

#if PE_PV
	/* Feed the whole input block first, then render both voices for the block in
	 * one pass (each oscillator's state is touched once per callback, not once
	 * per sample). Same result: the oscillators don't depend on this block's
	 * input. */
	enum { NS = BUFFER_SIZE / 4 };                      /* left samples per callback */
	float pvIn[NS], pvDn[NS], pvUp[NS];
#if PE_STFT_UP
	float stUp[NS];                                     /* STFT up voice (pvUp stays silent: PE_PV_UP 0) */
#endif
	for (int j = 0; j < NS; j++) {
		pvIn[j] = inputSample(inBufPtr[2 * j]);
		pv_write(pvIn[j]);
#if PE_STFT_UP
		stUp[j] = stft_process(pvIn[j]);
#endif
	}
	pv_render(pvDn, pvUp, NS);
	float inPk = 0.0f, outPk = 0.0f;                    /* level meters (pvDiag.inPeak / outPeak) */
#endif
#if OUT_LIMITER
	static float limG = 1.0f;                           /* current limiter gain */
	float limMin = 1.0f;
#endif

	for (uint16_t n = 0; n < (BUFFER_SIZE / 2) - 1; n += 2) {
#if PE_PV
		float leftIn  = pvIn[n / 2];
		float downOut = pvDn[n / 2];
#if PE_PV_UP
		float upOut   = pvUp[n / 2];
#elif PE_STFT_UP
		float upOut   = stUp[n / 2];
#endif
#else
		float leftIn = inputSample(inBufPtr[n]);

		grainBuf[grainWrite] = leftIn;
		float downOut = grainVoice(grainBuf, &gvsDown, rateDown, GRAIN_SIZE_DOWN);
#endif

#if PE_GRAIN_UP
		/* Anti-alias low-pass (4th order), then the LR4 crossover -> the two band
		 * delay lines for the 2x read. The denormal guard goes in before every
		 * high-pass stage (it removes the guard's DC, its state would decay). */
		float x1 = leftIn + 1.0e-18f;                    /* denormal guard */
		float y1 = grLp1B0 * x1 + grLp1S1;
		grLp1S1  = grLp1B1 * x1 - grLp1A1 * y1 + grLp1S2;
		grLp1S2  = grLp1B2 * x1 - grLp1A2 * y1;
		float y2 = grLp2B0 * y1 + grLp2S1;
		grLp2S1  = grLp2B1 * y1 - grLp2A1 * y2 + grLp2S2;
		grLp2S2  = grLp2B2 * y1 - grLp2A2 * y2;
		grainBufLo[grainWrite] = biquadRun(&xoLp[1], biquadRun(&xoLp[0], y2));
		grainBufHi[grainWrite] = biquadRun(&xoHp[1], biquadRun(&xoHp[0], y2 + 1.0e-18f) + 1.0e-18f);
		grainWhLo[grainWrite]  = upWhiten(&upLo, grainWrite);           /* search copies */
		grainWhHi[grainWrite]  = upWhiten(&upHi, grainWrite);
		if ((grainWrite & (UP_LPC_HOP - 1)) == 0) {                     /* whitening update request */
			upLpcEnd = grainWrite;  upLpcPend = 1;
			if (wsolaTaskHandle) vTaskNotifyGiveFromISR((TaskHandle_t) wsolaTaskHandle, &wsWoken);
		}
		float upOut = grainVoiceUp(&upLo) + grainVoiceUp(&upHi);

#if PE_GRAIN_DOWN
		/* Search low-pass (2nd order) -> filtered copy for the down voice's WSOLA search only */
		float xs = leftIn + 1.0e-18f;                    /* denormal guard */
		float ys = grScB0 * xs + grScS1;
		grScS1   = grScB1 * xs - grScA1 * ys + grScS2;
		grScS2   = grScB2 * xs - grScA2 * ys;
		grainBufCorr[grainWrite] = ys;
#endif

		if (++grainWrite >= GRAIN_BUF_SIZE) grainWrite = 0;
#endif

		/* NaN/Inf-safe: otherwise a single outlier poisons the dry signal too
		 * via (NaN * 0) (a level at 0 does not protect against NaN). */
		downOut = (downOut > -4.0f && downOut < 4.0f) ? downOut : 0.0f;
		upOut   = (upOut   > -4.0f && upOut   < 4.0f) ? upOut   : 0.0f;

		/* Preset / pot ramp */
		dryS  += (dryT  - dryS)  * presetRampK;
		downS += (downT - downS) * presetRampK;
		upS   += (upT   - upS)   * presetRampK;

		/* Dry passes at unity (level pot = level, max = 0 dB); the makeup
		 * (PITCH_MAKEUP_DOWN/UP, 2x for the quiet granular grains, 1x for PV)
		 * applies to the wet voices ONLY. */
		float leftOut = leftIn * 2.0f * dryS
		              + downOut * downS * PITCH_MAKEUP_DOWN + upOut * upS * PITCH_MAKEUP_UP;
#if PE_PV
		if (fabsf(leftIn)  > inPk)  inPk  = fabsf(leftIn);
		if (fabsf(leftOut) > outPk) outPk = fabsf(leftOut);
#endif
#if OUT_LIMITER
		{
			float a = fabsf(leftOut);
			limG += (1.0f - limG) * outLimRel;              /* release toward unity */
			if (a * limG > OUT_LIM_THRESH) limG = OUT_LIM_THRESH / a;   /* instant attack */
			if (limG < limMin) limMin = limG;
			leftOut *= limG;
		}
#endif
		if (leftOut > 1.0f)       leftOut = 1.0f;
		else if (leftOut < -1.0f) leftOut = -1.0f;
		outBufPtr[n]     = (int16_t) (FLOAT_TO_INT16 * leftOut);
		outBufPtr[n + 1] = 0;                            /* right channel muted */
	}

#if PE_PV
	if (pv_woken_take()) wsWoken = pdTRUE;    /* keep a wake-up of another task from this block */
#endif
#if PE_STFT_UP
	if (stft_woken_take()) wsWoken = pdTRUE;
#endif
#if PE_PV
#if OUT_LIMITER
	pv_io_peaks(inPk, outPk, adcClipCnt, limMin);
#else
	pv_io_peaks(inPk, outPk, adcClipCnt, 1.0f);
#endif
	adcClipCnt = 0;
	pv_isr_cycles(DWT->CYCCNT - isrC0);
#endif
	portYIELD_FROM_ISR(wsWoken);
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* USER CODE: caches ON - after the MPU (Region 1 makes the .dma_buffer region
   * non-cacheable). I-cache: instructions, never DMA -> risk-free. D-cache: all
   * DMA targets live in the non-cacheable .dma_buffer region, no other coherence
   * question. Together they keep the phase-vocoder task real-time and leave
   * headroom for a larger FFT / formant correction. */
  SCB_EnableICache();
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
#if (__FPU_PRESENT == 1)
  /* Flush denormals (flush-to-zero) + default-NaN - for all contexts before the
   * scheduler; the tasks set it themselves as well. */
  __set_FPSCR(__get_FPSCR() | (3UL << 24));
#endif
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C4_Init();
  MX_I2S2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

  /* .dma_buffer is NOLOAD -> zero it ourselves before the DMA runs */
  memset(adcData, 0, sizeof adcData);
  memset(dacData, 0, sizeof dacData);
  memset(potData, 0, sizeof potData);

  codecStatus = Codec_Init();

  dmaStatus = HAL_I2SEx_TransmitReceive_DMA(&hi2s2, (uint16_t *) dacData , (uint16_t *) adcData, BUFFER_SIZE);

  HAL_ADC_Start_DMA(&hadc1, (uint32_t *) potData, 9);
  HAL_TIM_Base_Start(&htim3);

  audioEngineInit();
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
#if PE_PV
  pv_start_task();
#endif
#if PE_STFT_UP
  stft_start_task();
#endif
#if PE_GRAIN_UP
  wsolaTaskHandle = osThreadNew(StartWsolaTask, NULL, &wsolaTask_attributes);
#endif
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* Unreachable after osKernelStart() - the work lives in the I2S ISR
     * (processData), the pitch-engine task(s) (wsolaTask and/or pvTask, see
     * PITCH_ENGINE), and defaultTask (pots). */
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 120;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 1;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_10B;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 9;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.LeftBitShift = ADC_LEFTBITSHIFT_NONE;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.Oversampling.Ratio = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_18;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  sConfig.OffsetSignedSaturation = DISABLE;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_19;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_8;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_9;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C4_Init(void)
{

  /* USER CODE BEGIN I2C4_Init 0 */

  /* USER CODE END I2C4_Init 0 */

  /* USER CODE BEGIN I2C4_Init 1 */

  /* USER CODE END I2C4_Init 1 */
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x307075B1;
  hi2c4.Init.OwnAddress1 = 0;
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c4.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c4.Init.OwnAddress2 = 0;
  hi2c4.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c4.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c4.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c4, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C4_Init 2 */

  /* USER CODE END I2C4_Init 2 */

}

/**
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_FULLDUPLEX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_16B;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_ENABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_48K;
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.FirstBit = I2S_FIRSTBIT_MSB;
  hi2s2.Init.WSInversion = I2S_WS_INVERSION_DISABLE;
  hi2s2.Init.Data24BitAlignment = I2S_DATA_24BIT_ALIGNMENT_RIGHT;
  hi2s2.Init.MasterKeepIOState = I2S_MASTER_KEEP_IO_STATE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 30000-1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 10-1;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(Codec_RST_GPIO_Port, Codec_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : Codec_RST_Pin */
  GPIO_InitStruct.Pin = Codec_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(Codec_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SW_2_Pin SW_1_Pin */
  GPIO_InitStruct.Pin = SW_2_Pin|SW_1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
#if (__FPU_PRESENT == 1)
  __set_FPSCR(__get_FPSCR() | (3UL << 24));   /* flush-to-zero + default-NaN */
#endif
  dataReadyFlag = 1;   /* release audio only once the scheduler runs (Notify/PendSV) */

  /* Control task: periodically smooths the pot values (the ADC runs free via
   * circular DMA -> potData is always current). */
  uint32_t lastWake = osKernelGetTickCount();
  for(;;)
  {
    float newSettings[9];
    for (uint8_t i = 0; i < 9; i++)
    {
      float raw = (float) potData[i] / 1024.0f;
      newSettings[i] = CONTROL_SETTING_ALPHA * controlData[i] + (1.0f - CONTROL_SETTING_ALPHA) * raw;
      if (newSettings[i] < 0.055f)
      {
        newSettings[i] = 0.0f;
      }
    }

    /* short critical section against the reading I2S ISR */
    taskENTER_CRITICAL();
    for (uint8_t i = 0; i < 9; i++)
    {
      controlData[i] = newSettings[i];
    }
    taskEXIT_CRITICAL();

    lastWake += 5;                 /* 5 ms period */
    osDelayUntil(lastWake);
  }
  /* USER CODE END 5 */
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* USER CODE: Region 1 - the 256-byte .dma_buffer region as normal,
   * NON-cacheable (TEX=1,C=0,B=0), so adcData/dacData/potData stay coherent
   * with DMA/codec while the D-cache is on. */
  extern uint32_t _sdma_buffer;
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress      = (uint32_t) &_sdma_buffer;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_256B;
  MPU_InitStruct.SubRegionDisable = 0x00;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
