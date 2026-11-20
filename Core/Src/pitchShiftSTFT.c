/*
 * pitchShiftSTFT.c - octave up as an STFT phase vocoder with identity phase
 * locking (Laroche/Dolson-style region shifting), low-delay asymmetric
 * windows, computed at a quarter of the sample rate.
 *
 *   The up voice is low-passed at a few kHz anyway, so input above ~2.75 kHz
 *   can't contribute: the ISR decimates the input by 4 (FIR), the task runs
 *   the vocoder at fs/4 (same frequency resolution and window lengths as 8192
 *   points at fs, a quarter of the work), the ISR interpolates the result back
 *   up by 4 (polyphase FIR). The output band ends at ~5.5 kHz.
 *
 *   Per frame (every STFT_HOP decimated samples, stftTask):
 *     1. the last STFT_N samples x analysis window (long rising part, short
 *        falling part), rotated to the window peak -> 2048-point real FFT
 *     2. peaks (local maxima over +-1 bin); every bin belongs to the region of
 *        its nearest peak; the region is moved by round(2 * peak) - peak bins
 *     3. phase: for an exact octave a partial's new phase is twice its measured
 *        phase; identity locking keeps the lobe's relative phases ->
 *        Y[k + d] += X[k] * X[p] / |X[p]|  (no atan2, no phase tracking);
 *        HP / LP / band limit as a gain on the target bin
 *     4. inverse FFT, synthesis window (only the last 2M samples are non-zero)
 *        -> overlap-add into the output ring
 *   ISR: decimate -> input ring; output ring read STFT_DELAY decimated samples
 *   late (2M synthesis support + task slack) -> interpolate.
 *
 *   Prototype: testdata/analysis/stft_pv.py (variant Q6h: 8192 / 512 / hop 256
 *   at fs = 2048 / 128 / 64 here); M and hop then tuned on hardware (192 / 32).
 *   Design, measurements and tuning: docs/ARCHITECTURE.md section 7b.
 */

#include "main.h"

#if PE_STFT_UP

#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#define ARM_MATH_CM7
#include "arm_math.h"
#include "pitchShiftSTFT.h"

/* ---- parameters (vocoder ones in decimated samples, fs/4 ~ 12 kHz) ---- */
#define STFT_DEC      4                    /* decimation factor */
#define STFT_N        2048                 /* analysis length: 171 ms, 5.9 Hz bins (B3/C4 12.6 Hz apart resolved) */
#define STFT_M        192                  /* short window part: synthesis support 2M = 32 ms. 128 -> 192 removed the
                                            * "fighting" high notes in chords (A / G of DI_CHORDS); costs ~+10.7 ms
                                            * latency (up voice to 50 %: ~37 ms vs ~27 ms Pitch Fork, F_UP reamp) */
#define STFT_HOP      32                   /* frame period 2.7 ms (<= M; power of two). 16 overloads the CPU together
                                            * with the PV down voice (pvDiag.lagMax > 1, skips) */
#define STFT_SLACK    24                   /* output delay beyond 2M: time the task has to finish a frame (2 ms; 64 was blind-tested: no better) */
#define STFT_DELAY    (2 * STFT_M + STFT_SLACK)
#define STFT_RING     4096                 /* input ring, power of two, >= STFT_N + slack */
#define STFT_ORING    1024                 /* output (overlap-add) ring, power of two, > STFT_DELAY + STFT_HOP */
#define STFT_BINS     (STFT_N / 2 + 1)
#define STFT_REF      (STFT_N - STFT_M)    /* phase reference = peak of the analysis window */
#define STFT_FLOOR    2.5e-5f              /* |X|^2 below this is no peak: ~ -100 dB re a full-scale sine (as in the prototype) */

/* decimation / interpolation FIRs (Blackman-windowed sinc, designed in stft_init) */
#define DEC_TAPS      48                   /* flat to ~2.7 kHz, stop >= ~8.3 kHz (aliases there land beyond the octave's Nyquist) */
#define DEC_FC        5500.0f
#define INT_TAPS      160                  /* multiple of STFT_DEC: flat to ~5 kHz, stop >= ~6.7 kHz (images of the 4x upsampling) */
#define INT_FC        5900.0f
#define INT_PH        (INT_TAPS / STFT_DEC)
#define BAND_TOP_HZ   5500.0f              /* output band limit (gain -> 0 at the top, raised-cosine over BAND_TAPER_HZ) */
#define BAND_TAPER_HZ 1000.0f

/* HP / LP on the up octave (output frequencies), Butterworth magnitude curves
 * applied to the output bins. Order 0 = off. */
#define UP_HP_HZ      100.0f
#define UP_HP_ORDER   2
#define UP_LP_HZ      5500.0f
#define UP_LP_ORDER   2

#if (STFT_HOP > STFT_M) || (STFT_ORING <= STFT_DELAY + STFT_HOP) || (INT_TAPS % STFT_DEC)
#error "STFT: hop / output ring / interpolator taps"
#endif
#if ((2 * STFT_M) % STFT_HOP) || (STFT_HOP & (STFT_HOP - 1))
#error "STFT: 2*STFT_M must be a multiple of STFT_HOP (else the synthesis windows don't sum flat -> ripple at the frame rate), STFT_HOP a power of two"
#endif

/* ---- state ---- */
#define STFT_DTCM __attribute__((section(".dtcm_bss")))   /* 0 wait states; NOLOAD -> stft_init writes them */

static float             stftIn[STFT_RING];      /* decimated input ring (ISR writes) */
static float             stftOut[STFT_ORING];    /* overlap-add ring (task adds, ISR reads + clears) */
static volatile uint32_t stftW = 0;              /* decimated samples written */
static volatile uint32_t stftHopReady = 0;       /* hop boundaries (ISR) */
static uint32_t          stftHopDone = 0;        /* hops processed (task) */
static BaseType_t        stftWoken = pdFALSE;

static STFT_DTCM float wa[STFT_N];               /* analysis window */
static STFT_DTCM float fbuf[STFT_N];             /* FFT time-domain in / out (CMSIS destroys its input) */
static STFT_DTCM float spec[STFT_N];             /* X, CMSIS packed: [0] = Re X0, [1] = Re X[N/2], then re/im */
static STFT_DTCM float Y[STFT_N];                /* output spectrum, same packing */
static float wsT[2 * STFT_M];                    /* synthesis window, last 2M samples (x OLA gain) */
static float gainT[STFT_BINS];                   /* HP x LP x band limit per output bin */
static int16_t pkK[STFT_BINS / 2 + 1], pkD[STFT_BINS / 2 + 1];
static float   pkUr[STFT_BINS / 2 + 1], pkUi[STFT_BINS / 2 + 1];

static float decH[DEC_TAPS], decHist[2 * DEC_TAPS];   /* history doubled -> contiguous dot product */
static int   decPos = 0, decPh = 0;
static float intH[INT_TAPS], intHist[2 * INT_PH];
static int   intPos = 0, intPh = 0;

static STFT_DTCM arm_rfft_fast_instance_f32 fftS;   /* 2048-point real FFT */
/* DTCM copies of its tables: complex-FFT twiddles (1024), bit-reversal table,
 * real-stage twiddles (2048); stft_init copies and repoints the instance.
 * Measured gain is small (the ~190 k cycle FFTs were mostly ISR preemption,
 * fixed by BUFFER_SIZE 32 in main.c: now ~130 k), but it keeps the FFT off
 * the cache / flash path. */
#define STFT_TW_C   2048                         /* twiddleCoef_1024[] */
#define STFT_BR     1800                         /* ARMBITREVINDEXTABLE_1024_TABLE_LENGTH */
#define STFT_TW_R   2048                         /* twiddleCoef_rfft_2048[] */
static STFT_DTCM float    fftTwC[STFT_TW_C];
static STFT_DTCM uint16_t fftBr[STFT_BR];
static STFT_DTCM float    fftTwR[STFT_TW_R];

static StaticTask_t stftTaskTCB;
static StackType_t  stftTaskStack[512];          /* 2 KB: all buffers are static */
static TaskHandle_t stftTaskHandle;
static void StartStftTask(void *argument);

/* Diagnostics (Live Expression stftDiag). In DTCM: not D-cached. */
typedef struct {
	uint32_t frames;     /* frames computed */
	uint32_t late;       /* frames finished after their output was due (raise STFT_SLACK) */
	uint32_t skips;      /* hops skipped (task fell more than one hop behind) */
	uint32_t overload;   /* times the task was still behind after a frame -> it yielded 1 tick to pvTask */
	uint32_t peaks;      /* peaks in the last frame */
	uint32_t cycLast;    /* cycles of the last frame */
	uint32_t cycMax;     /* worst frame */
	uint32_t cycFwd;     /* last frame, by stage: window + forward FFT ... */
	uint32_t cycPeak;    /* ... peak search ... */
	uint32_t cycShift;   /* ... region shift (memset + loop) ... */
	uint32_t cycInv;     /* ... inverse FFT ... */
	uint32_t cycOla;     /* ... synthesis window + overlap-add */
} StftDiag;
volatile StftDiag stftDiag __attribute__((section(".dtcm_bss")));

/* Blackman-windowed sinc low-pass, cutoff fc (Hz) at rate fs, unity DC gain */
static void fir_design(float *h, int n, float fc, float fs) {
	float sum = 0.0f;
	for (int i = 0; i < n; i++) {
		float m = (float) i - 0.5f * (float) (n - 1);
		float x = 2.0f * fc / fs * m;
		float s = (fabsf(x) < 1e-6f) ? 1.0f : sinf((float) M_PI * x) / ((float) M_PI * x);
		float w = 0.42f - 0.5f * cosf(2.0f * (float) M_PI * (float) i / (float) (n - 1))
		                + 0.08f * cosf(4.0f * (float) M_PI * (float) i / (float) (n - 1));
		h[i] = s * w;  sum += h[i];
	}
	for (int i = 0; i < n; i++) h[i] /= sum;
}

/* ---- init ---- */
void stft_init(float sampleRate) {
	const float fsd = sampleRate / (float) STFT_DEC;
	memset((void *) &stftDiag, 0, sizeof stftDiag);
	memset(stftIn, 0, sizeof stftIn);
	memset(stftOut, 0, sizeof stftOut);
	memset(decHist, 0, sizeof decHist);
	memset(intHist, 0, sizeof intHist);
	stftW = stftHopReady = stftHopDone = 0;
	decPos = decPh = intPos = intPh = 0;

	/* windows (Mauler/Martin-style low delay): analysis = rising half of a
	 * Hann(2L) over L = N - M samples, then the falling half of a Hann(2M);
	 * synthesis = non-zero only on the last 2M samples so that wa * ws =
	 * Hann(2M) there. */
	const int L = STFT_N - STFT_M;
	for (int n = 0; n < L; n++)
		wa[n] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) n / (float) (2 * L)));
	for (int n = 0; n < STFT_M; n++)
		wa[L + n] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) (STFT_M + n) / (float) (2 * STFT_M)));
	float s = 0.0f;
	for (int n = 0; n < 2 * STFT_M; n++) {
		float hs = 0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) n / (float) (2 * STFT_M));
		int   j  = STFT_N - 2 * STFT_M + n;
		wsT[n] = (wa[j] > 1.0e-9f) ? hs / wa[j] : 0.0f;
		s += hs;
	}
	const float g = (float) STFT_HOP / s;            /* overlap-add gain: Hann(2M) summed over hops */
	for (int n = 0; n < 2 * STFT_M; n++) wsT[n] *= g;

	for (int k = 0; k < STFT_BINS; k++) {
		float f = (float) k * fsd / (float) STFT_N, gk = 1.0f;
		if (UP_HP_ORDER > 0) gk *= (f > 0.0f) ? 1.0f / sqrtf(1.0f + powf(UP_HP_HZ / f, 2.0f * UP_HP_ORDER)) : 0.0f;
		if (UP_LP_ORDER > 0) gk *= 1.0f / sqrtf(1.0f + powf(f / UP_LP_HZ, 2.0f * UP_LP_ORDER));
		if (f >= BAND_TOP_HZ) gk = 0.0f;
		else if (f > BAND_TOP_HZ - BAND_TAPER_HZ) {
			float u = (BAND_TOP_HZ - f) / BAND_TAPER_HZ;     /* 1 -> 0 */
			gk *= 0.5f - 0.5f * cosf((float) M_PI * u);
		}
		gainT[k] = gk;
	}
	fir_design(decH, DEC_TAPS, DEC_FC, sampleRate);
	fir_design(intH, INT_TAPS, INT_FC, sampleRate);
	for (int i = 0; i < INT_TAPS; i++) intH[i] *= (float) STFT_DEC;   /* zero-stuffing gain */

	memset(&fftS, 0, sizeof fftS);                 /* DTCM is NOLOAD */
	arm_rfft_2048_fast_init_f32(&fftS);
	if (fftS.Sint.bitRevLength <= STFT_BR) {       /* tables -> DTCM, instance points at the copies */
		memcpy(fftTwC, fftS.Sint.pTwiddle, sizeof fftTwC);
		memcpy(fftBr, fftS.Sint.pBitRevTable, fftS.Sint.bitRevLength * sizeof(uint16_t));
		memcpy(fftTwR, fftS.pTwiddleRFFT, sizeof fftTwR);
		fftS.Sint.pTwiddle     = fftTwC;
		fftS.Sint.pBitRevTable = fftBr;
		fftS.pTwiddleRFFT      = fftTwR;
	}
}

void stft_start_task(void) {
	/* one above pvTask (16): a frame must land within STFT_SLACK, the PV
	 * analysis can absorb a short delay (backlog) */
	stftTaskHandle = xTaskCreateStatic(StartStftTask, "stftTask", (uint32_t) (sizeof stftTaskStack / sizeof stftTaskStack[0]),
	                                   NULL, 17, stftTaskStack, &stftTaskTCB);
}

/* ---- ISR side ---- */
float stft_process(float in) {
	/* decimator input history */
	decHist[decPos] = decHist[decPos + DEC_TAPS] = in;
	if (++decPos == DEC_TAPS) decPos = 0;

	if (++decPh == STFT_DEC) {                         /* one decimated sample */
		decPh = 0;
		const float *h = decHist + decPos;             /* oldest .. newest = decHist[decPos .. decPos+TAPS-1] */
		float xd = 0.0f;
		for (int k = 0; k < DEC_TAPS; k++) xd += decH[k] * h[k];   /* symmetric FIR: order irrelevant */

		const uint32_t n = stftW;
		stftIn[n & (STFT_RING - 1)] = xd;
		const uint32_t r = (n - STFT_DELAY) & (STFT_ORING - 1);
		const float yd = stftOut[r];
		stftOut[r] = 0.0f;                             /* slot free for the next round */
		intHist[intPos] = intHist[intPos + INT_PH] = yd;
		if (++intPos == INT_PH) intPos = 0;
		intPh = 0;
		stftW = n + 1;
		if (((n + 1) & (STFT_HOP - 1)) == 0) {
			__DMB();                                   /* ring write visible before the hop count rises */
			stftHopReady++;
			if (stftTaskHandle) vTaskNotifyGiveFromISR(stftTaskHandle, &stftWoken);
		}
	}

	/* polyphase interpolation: out = sum_m h[ph + DEC m] * yd[newest - m] */
	const float *y = intHist + intPos;                 /* oldest .. newest = intHist[intPos .. intPos+INT_PH-1] */
	float out = 0.0f;
	for (int m = 0; m < INT_PH; m++) out += intH[intPh + STFT_DEC * m] * y[INT_PH - 1 - m];
	if (intPh < STFT_DEC - 1) intPh++;
	return out;
}

BaseType_t stft_woken_take(void) {
	BaseType_t w = stftWoken;
	stftWoken = pdFALSE;
	return w;
}

/* ---- task side ---- */

/* fast log2 for the sub-bin peak position (only decides the rounding) */
static inline float fast_log2(float x) {
	union { float f; uint32_t i; } v = { x };
	float e = (float) ((int32_t) ((v.i >> 23) & 0xFF) - 127);
	v.i = (v.i & 0x007FFFFF) | 0x3F800000;     /* mantissa in [1, 2) */
	float m = v.f;
	return e + (-0.34484843f * m + 2.02466578f) * m - 0.67487759f;
}

/* |X[k]|^2 from the CMSIS packing (k = 1 .. N/2-1) */
static inline float pk_mag2(int k) { return spec[2 * k] * spec[2 * k] + spec[2 * k + 1] * spec[2 * k + 1]; }

/* Frame ending at decimated sample count t (samples t-N .. t-1). */
static void stft_frame(uint32_t t) {
	const uint32_t t0 = t - STFT_N, msk = STFT_RING - 1;
	uint32_t c0 = DWT->CYCCNT, c1, c2, c3, c4;

	/* 1. window, rotate by -REF (rotated i = j - REF for j >= REF, j + M below) */
	float *d = fbuf;
	for (int j = STFT_REF; j < STFT_N; j++) *d++ = stftIn[(t0 + (uint32_t) j) & msk] * wa[j];
	for (int j = 0; j < STFT_REF; j++)      *d++ = stftIn[(t0 + (uint32_t) j) & msk] * wa[j];
	arm_rfft_fast_f32(&fftS, fbuf, spec, 0);
	c1 = DWT->CYCCNT;

	/* 2. peaks: local maxima over +-1 bin (k = 2 .. N/2-2, |X|^2 sliding) */
	int np = 0;
	float mp = pk_mag2(1), mc = pk_mag2(2);
	for (int k = 2; k < STFT_BINS - 2; k++) {
		float mn = pk_mag2(k + 1);
		if (mc > mp && mc >= mn && mc > STFT_FLOOR) {
			float a = fast_log2(mp + 1e-30f), b = fast_log2(mc), cc = fast_log2(mn + 1e-30f);
			float den = a - 2.0f * b + cc, dd = (den < -1e-9f) ? 0.5f * (a - cc) / den : 0.0f;
			if (dd > 0.5f) dd = 0.5f; else if (dd < -0.5f) dd = -0.5f;
			int tgt = (int) floorf(2.0f * ((float) k + dd) + 0.5f);
			float inv = 1.0f / sqrtf(mc);
			pkK[np] = (int16_t) k;  pkD[np] = (int16_t) (tgt - k);
			pkUr[np] = spec[2 * k] * inv;  pkUi[np] = spec[2 * k + 1] * inv;
			np++;
		}
		mp = mc;  mc = mn;
	}
	stftDiag.peaks = (uint32_t) np;
	c2 = DWT->CYCCNT;

	/* 3. move each region, gain at the target bin: Y[k + d] += X[k] u_p g[k + d]
	 * (bins 0 and N/2 only carry a real part in the packing) */
	memset(Y, 0, sizeof Y);
	if (np > 0) {
		int i = 0;
		for (int k = 1; k < STFT_BINS - 1; k++) {
			while (i < np - 1 && 2 * k > pkK[i] + pkK[i + 1]) i++;   /* past the midpoint -> next peak */
			int kp = k + pkD[i];
			if (kp <= 0 || kp >= STFT_BINS) continue;
			float gk = gainT[kp];
			float xr = spec[2 * k] * gk, xi = spec[2 * k + 1] * gk, ur = pkUr[i], ui = pkUi[i];
			float yr = xr * ur - xi * ui, yi = xr * ui + xi * ur;
			if (kp == STFT_BINS - 1) Y[1] += yr;       /* Nyquist: real part only */
			else { Y[2 * kp] += yr;  Y[2 * kp + 1] += yi; }
		}
	}
	c3 = DWT->CYCCNT;
	arm_rfft_fast_f32(&fftS, Y, fbuf, 1);              /* Y is destroyed */
	c4 = DWT->CYCCNT;

	/* 4. synthesis window on the last 2M frame samples j = N-2M+n: rotated
	 * i = j - REF + N = N-M+n (n < M), j - REF = n-M (n >= M); overlap-add */
	const uint32_t o0 = t0 + (uint32_t) (STFT_N - 2 * STFT_M), om = STFT_ORING - 1;
	for (int n = 0; n < STFT_M; n++)
		stftOut[(o0 + (uint32_t) n) & om] += fbuf[STFT_N - STFT_M + n] * wsT[n];
	for (int n = STFT_M; n < 2 * STFT_M; n++)
		stftOut[(o0 + (uint32_t) n) & om] += fbuf[n - STFT_M] * wsT[n];

	/* profile of this frame (wall-clock cycles incl. ISR preemption) */
	uint32_t c5 = DWT->CYCCNT;
	stftDiag.cycFwd = c1 - c0;  stftDiag.cycPeak = c2 - c1;  stftDiag.cycShift = c3 - c2;
	stftDiag.cycInv = c4 - c3;  stftDiag.cycOla  = c5 - c4;
}

static void StartStftTask(void *argument) {
	(void) argument;
#if (__FPU_PRESENT == 1)
	__set_FPSCR(__get_FPSCR() | (3UL << 24));      /* flush-to-zero + default-NaN */
#endif
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (stftHopDone != stftHopReady) {
			uint32_t ready = stftHopReady;
			if (ready - stftHopDone > 1) {           /* fell behind: newest frame only (its output slots are still ahead) */
				stftDiag.skips += ready - stftHopDone - 1;
				stftHopDone = ready - 1;
			}
			stftHopDone++;
			uint32_t c0 = DWT->CYCCNT;
			uint32_t t  = stftHopDone * STFT_HOP;
			stft_frame(t);
			uint32_t c = DWT->CYCCNT - c0;
			stftDiag.cycLast = c;
			if (c > stftDiag.cycMax) stftDiag.cycMax = c;
			stftDiag.frames++;
			/* the frame's first output slot (t - 2M) is read when stftW = t - 2M + STFT_DELAY = t + SLACK */
			if ((int32_t) (stftW - (t + STFT_SLACK)) > 0) stftDiag.late++;
			/* still behind: this task runs above pvTask and would starve it
			 * (no down voice) -> give it one tick; the up voice skips instead */
			if (stftHopReady - stftHopDone > 1) { stftDiag.overload++; vTaskDelay(1); }
		}
	}
}

#endif /* PE_STFT_UP */
