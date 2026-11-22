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
 *        (phase per peak smoothed across frames: STFT_PHASE_SMOOTH)
 *     4. two speeds: regions whose octave lies below STFT_XOVER_HZ go to the low
 *        band, the rest to the high band; per band an inverse FFT, its synthesis
 *        window (non-zero on the last 2M_LO / 2M_HI samples) -> overlap-add into
 *        its own output ring
 *   ISR: decimate -> input ring; low ring read 2M_LO + slack, high ring 2M_HI +
 *   slack decimated samples late, summed -> interpolate (minimum-phase FIRs).
 *
 *   Prototype: testdata/analysis/stft_pv.py (variant Q6h: 8192 / 512 / hop 256
 *   at fs = 2048 / 128 / 64 here); M and hop then tuned on hardware (192 / 32),
 *   then two-speed synthesis 192 / 96 (testdata/analysis/stft_2speed.py).
 *   Design, measurements and tuning: docs/ARCHITECTURE.md section 7b.
 */

#include "main.h"

#if PE_STFT_UP

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#define ARM_MATH_CM7
#include "arm_math.h"
#include "pitchShiftSTFT.h"

/* ---- parameters (vocoder ones in decimated samples, fs/4 ~ 12 kHz) ---- */
#define STFT_DEC      4                    /* decimation factor */
#define STFT_N        2048                 /* analysis length: 171 ms, 5.9 Hz bins (B3/C4 12.6 Hz apart resolved) */
/* Two-speed synthesis (testdata/analysis/stft_2speed.py, eval_2speed.py). One analysis
 * per frame (window falling over STFT_F); every peak's region goes, by its octave
 * frequency, to the LOW band (output < STFT_XOVER_HZ: long synthesis 2*M_LO, clean on
 * chords - short windows smear energy between the harmonics: offline -25 dB at M 128 vs
 * -30 dB at 192 = reference octaver) or the HIGH band (short synthesis 2*M_HI: fast
 * attack). Own inverse FFT, synthesis window and delay per band: the high band arrives
 * 2*(M_LO - M_HI) earlier. Each band needs M <= STFT_F <= 2M. M_LO = M_HI = F = M gives
 * the old single-speed engine. */
#define STFT_F        192                  /* analysis window falling edge (phase reference at its peak, N - F) */
#define STFT_M_LO     192                  /* low band: synthesis support 2M = 32 ms */
#define STFT_M_HI     96                   /* high band: 2M = 16 ms */
#define STFT_XOVER_HZ 800.0f               /* octave frequency of the split (800 offline: attack as fast as M 128,
                                            * single low notes carry enough energy above it; 1200 / 2000 lose the gain) */
#define STFT_HOP      32                   /* frame period 2.7 ms (<= M; power of two). 16 overloads the CPU together
                                            * with the PV down voice (pvDiag.lagMax > 1, skips) */
#define STFT_SLACK    24                   /* output delay beyond 2M: time the task has to finish a frame (2 ms). 16 (1.33 ms)
                                            * was tried with M 128 + phase smoothing: attack artefacts on hardware (suspected
                                            * late attack frames -> ghost guard drops their first samples); watch stftDiag.late */
#define STFT_DELAY_LO (2 * STFT_M_LO + STFT_SLACK)
#define STFT_DELAY_HI (2 * STFT_M_HI + STFT_SLACK)
#define STFT_RING     4096                 /* input ring, power of two, >= STFT_N + slack */
#define STFT_ORING    1024                 /* output (overlap-add) rings, power of two, > STFT_DELAY_LO + STFT_HOP */
#define STFT_BINS     (STFT_N / 2 + 1)
#define STFT_REF      (STFT_N - STFT_F)    /* phase reference = peak of the analysis window */
#define STFT_FLOOR    2.5e-8f              /* |X|^2 below this is no peak: ~ -120 dB re a full-scale sine. Was -100 dB: decaying
                                            * chord harmonics flickered in and out around it (octave chord: 3.8 dB wobble ->
                                            * 1.0 dB offline); the hiss is gated by STFT_NOISE_FLOOR (silence unchanged) */

/* Peak / region robustness (second-opinion review, docs/ARCHITECTURE.md 7b).
 * The analysis window has a wide skirt (energy outside +-6 bins only ~-27 dB):
 * a weak chord note can drop out of the peak set for a few frames, or a region
 * boundary can sit on a strong neighbour's skirt. */
#define STFT_REGION_MIN 1                  /* 1: region boundary at the magnitude minimum between two peaks (0: midpoint) */
#define STFT_PEAK_HOLD  0                  /* frames: a bin within +-1 of a recent strict peak stays a peak while it is still a
                                            * bump on the slope (|X|^2 > geometric mean of its neighbours). 0 = off (octave chord
                                            * calmer without it on hardware, UP-108) */
#define STFT_NOISE_FLOOR 0                 /* 1: peak must also exceed the noise level (median of passband bins) x STFT_NOISE_REL */
#define STFT_NOISE_REL  2.0f               /* amplitude factor (+6 dB). 4 (+12 dB) made weak high octave partials
                                            * drop in and out on chords (offline: dropouts 55 -> 34 with 2) */
#define STFT_NOISE_K0   8                  /* noise median over bins K0 + i*KS, i < 64 (47 Hz .. ~2.7 kHz at fs/4) */
#define STFT_NOISE_KS   7

/* Per-peak phase smoothing. Unresolved partial pairs (power chords: harmonics
 * 1-3 Hz apart) form one peak whose phase jitters from frame to frame; the
 * overlap-add of 2M/HOP frames with jittering phases deepens the pair's natural
 * beating (offline: 2x the input's modulation at M 128, ~1.7x at M 192; the
 * reference octaver stays at the input's). Each peak is matched to the previous
 * frame's (+-1 bin); its output phase advances by twice the smoothed input
 * advance and is pulled toward the exact doubled phase (pitch stays exact).
 * New peaks (attacks) start unsmoothed. testdata/analysis/stft_m_beat.py */
#define STFT_PHASE_SMOOTH 0                /* superseded by STFT_PHASE_CORR (offline: no extra gain with it, bends slightly worse) */
#define STFT_PS_KAPPA   0.15f              /* pull toward 2*phi per frame */
#define STFT_PS_BETA    0.2f               /* input-advance smoothing per frame */

/* Peak phase bias correction. The analysis window is asymmetric, so its spectrum is
 * complex: the phase measured at a peak bin carries a bias of about -1.9 * d rad
 * (d = sub-bin offset). When a partial sits near a half bin and the peak flips to
 * the neighbouring bin (beating pairs, vibrato, bends, attack pitch drift), d jumps
 * from -0.5 to +0.5 and the phase by ~1.9 rad; doubled, that was an audible pitch
 * spike (octave chord: 30-40 cents on the strongest octave line). The table bias(d)
 * is measured at init with synthetic sines through the same window, FFT and
 * sub-bin estimate (stays right if STFT_F changes); u = X_p/|X_p| * e^{-j bias(d)}.
 * Offline (testdata/analysis/stft_2speed.py, magw_test.py / pc_am_test.py): pitch
 * spikes halved, octave-chord wobble at the reference octaver's level, bends better. */
#define STFT_PHASE_CORR 1
#define PC_N            33                 /* table points over d = -0.5 .. 0.5 */

/* decimation / interpolation FIRs (Blackman-windowed sinc, designed in stft_init) */
#define DEC_TAPS      48                   /* flat to ~2.7 kHz, stop >= ~8.3 kHz (aliases there land beyond the octave's Nyquist) */
#define DEC_FC        5500.0f
#define INT_TAPS      160                  /* multiple of STFT_DEC: flat to ~5 kHz, stop >= ~6.7 kHz (images of the 4x upsampling) */
#define INT_FC        5900.0f
#define INT_PH        (INT_TAPS / STFT_DEC)
#define STFT_FIR_MINPHASE 1                /* 1: minimum-phase versions of both FIRs (same magnitude response; group delay
                                            * decimator 0.49 -> 0.15 ms, interpolator 1.66 -> 0.20 ms; designed offline by
                                            * testdata/analysis/stft_minphase.py from the Blackman sincs below). 0 = linear phase */
#define BAND_TOP_HZ   5500.0f              /* output band limit (gain -> 0 at the top, raised-cosine over BAND_TAPER_HZ) */
#define BAND_TAPER_HZ 1000.0f

/* HP / LP on the up octave (output frequencies), Butterworth magnitude curves
 * applied to the output bins. Order 0 = off. */
#define UP_HP_HZ      100.0f
#define UP_HP_ORDER   2
#define UP_LP_HZ      5500.0f
#define UP_LP_ORDER   2

#if (STFT_HOP > STFT_M_HI) || (STFT_ORING <= STFT_DELAY_LO + STFT_HOP) || (INT_TAPS % STFT_DEC) || (STFT_M_HI > STFT_M_LO)
#error "STFT: hop / output ring / interpolator taps"
#endif
#if ((2 * STFT_M_LO) % STFT_HOP) || ((2 * STFT_M_HI) % STFT_HOP) || (STFT_HOP & (STFT_HOP - 1))
#error "STFT: 2*M of each band must be a multiple of STFT_HOP (else the synthesis windows don't sum flat -> ripple at the frame rate), STFT_HOP a power of two"
#endif
#if (STFT_F < STFT_M_LO) || (STFT_F > 2 * STFT_M_LO) || (STFT_F < STFT_M_HI) || (STFT_F > 2 * STFT_M_HI)
#error "STFT: each band needs M <= STFT_F <= 2M (the synthesis window Hann(2M) / wa must stay bounded)"
#endif

#if STFT_FIR_MINPHASE
/* generated by testdata/analysis/stft_minphase.py (homomorphic, full magnitude);
 * intHmin already includes the x4 zero-stuffing gain */
static const float decHmin[48] = {
	3.231785690e-04f, 2.262162472e-03f, 8.580887650e-03f, 2.326725190e-02f, 5.000530843e-02f, 8.954072070e-02f,
	1.371025103e-01f, 1.816664864e-01f, 2.084367651e-01f, 2.043702444e-01f, 1.645901915e-01f, 9.637255892e-02f,
	1.802746338e-02f, -4.759801593e-02f, -8.232198768e-02f, -8.011926646e-02f, -4.912345650e-02f, -7.152653956e-03f,
	2.684224748e-02f, 4.098298869e-02f, 3.436648062e-02f, 1.528533119e-02f, -4.528390398e-03f, -1.612052153e-02f,
	-1.681052712e-02f, -9.783156022e-03f, -8.814831387e-04f, 5.055960670e-03f, 6.285480401e-03f, 4.013963819e-03f,
	7.585275484e-04f, -1.436109320e-03f, -1.898877808e-03f, -1.154043829e-03f, -1.505765431e-04f, 4.408385821e-04f,
	4.850243888e-04f, 2.238392611e-04f, -3.352966339e-05f, -1.264943942e-04f, -7.783837226e-05f, 4.850586654e-07f,
	2.665907009e-05f, 7.032765929e-06f, -4.025216704e-06f, 3.644989975e-07f, 3.423549233e-10f, -3.249037089e-10f,
};
static const float intHmin[160] = {
	1.232853131e-04f, 1.016507051e-03f, 4.603829217e-03f, 1.502028923e-02f, 3.918108330e-02f, 8.616945678e-02f,
	1.647377098e-01f, 2.788933937e-01f, 4.226901213e-01f, 5.764851133e-01f, 7.073613525e-01f, 7.755457208e-01f,
	7.464168393e-01f, 6.047857609e-01f, 3.658769133e-01f, 7.724116924e-02f, -1.915877042e-01f, -3.700870120e-01f,
	-4.116326706e-01f, -3.124872564e-01f, -1.160821546e-01f, 1.009655194e-01f, 2.570103313e-01f, 2.969049966e-01f,
	2.136468984e-01f, 5.035618343e-02f, -1.189354914e-01f, -2.216984025e-01f, -2.182562952e-01f, -1.179680838e-01f,
	2.705002457e-02f, 1.475179167e-01f, 1.896696435e-01f, 1.395082444e-01f, 2.735057615e-02f, -8.892766130e-02f,
	-1.531558953e-01f, -1.379544374e-01f, -5.645222160e-02f, 4.651202686e-02f, 1.184419548e-01f, 1.257743084e-01f,
	6.952512682e-02f, -1.737087563e-02f, -8.873819233e-02f, -1.094805515e-01f, -7.277656852e-02f, -1.706371019e-03f,
	6.463233836e-02f, 9.240607360e-02f, 7.021104083e-02f, 1.342433448e-02f, -4.572164327e-02f, -7.620733948e-02f,
	-6.439239554e-02f, -1.988374229e-02f, 3.128468980e-02f, 6.165296772e-02f, 5.696493914e-02f, 2.267177545e-02f,
	-2.054981983e-02f, -4.903585634e-02f, -4.898324120e-02f, -2.297719289e-02f, 1.279598574e-02f, 3.839084092e-02f,
	4.111617250e-02f, 2.168678309e-02f, -7.385683924e-03f, -2.961233900e-02f, -3.377367922e-02f, -1.945737353e-02f,
	3.771694838e-03f, 2.252045411e-02f, 2.718752479e-02f, 1.676790534e-02f, -1.494554688e-03f, -1.690025647e-02f,
	-2.146497988e-02f, -1.395755226e-02f, 1.771038212e-04f, 1.252669182e-02f, 1.662658824e-02f, 1.125481644e-02f,
	4.819172156e-04f, -9.181319680e-03f, -1.263461539e-02f, -8.801948884e-03f, -7.171292836e-04f, 6.659128338e-03f,
	9.406799852e-03f, 6.661679605e-03f, 6.846864015e-04f, -4.802517173e-03f, -6.866779850e-03f, -4.872028597e-03f,
	-5.084068342e-04f, 3.472967610e-03f, 4.936395365e-03f, 3.456613983e-03f, 3.029678075e-04f, -2.519442367e-03f,
	-3.497928501e-03f, -2.381278070e-03f, -1.257205408e-04f, 1.828410903e-03f, 2.440333233e-03f, 1.589613585e-03f,
	-4.007745783e-06f, -1.322367128e-03f, -1.672176819e-03f, -1.022992183e-03f, 8.634019790e-05f, 9.492685713e-04f,
	1.121456198e-03f, 6.286172898e-04f, -1.296364192e-04f, -6.735725409e-04f, -7.322783531e-04f, -3.621113944e-04f,
	1.444010250e-04f, 4.701282604e-04f, 4.615143028e-04f, 1.878641837e-04f, -1.402035912e-04f, -3.203808167e-04f,
	-2.761785758e-04f, -7.850819438e-05f, 1.243591998e-04f, 2.102211057e-04f, 1.515629156e-04f, 1.403935483e-05f,
	-1.017065293e-04f, -1.289768553e-04f, -6.993966199e-05f, 1.929518379e-05f, 7.516147021e-05f, 6.918091782e-05f,
	1.955392650e-05f, -3.044286801e-05f, -4.691813826e-05f, -2.678205699e-05f, 6.530379507e-06f, 2.562352011e-05f,
	2.021839906e-05f, 1.222346633e-06f, -1.256110073e-05f, -1.151539247e-05f, -1.160140800e-06f, 6.241925769e-06f,
	4.836436128e-06f, -7.307731466e-07f, -2.828734793e-06f, -5.106438318e-07f, 9.576810481e-07f, 1.364343568e-07f,
	-1.982853100e-07f, 3.636998461e-08f, -1.146379466e-09f, -2.304058930e-09f,
};
#endif

/* ---- state ---- */
#define STFT_DTCM __attribute__((section(".dtcm_bss")))   /* 0 wait states; NOLOAD -> stft_init writes them */

static float             stftIn[STFT_RING];      /* decimated input ring (ISR writes) */
static float             stftOutLo[STFT_ORING];  /* overlap-add rings, low / high band (task adds, ISR reads + clears) */
static float             stftOutHi[STFT_ORING];
static volatile uint32_t stftW = 0;              /* decimated samples written */
static volatile uint32_t stftHopReady = 0;       /* hop boundaries (ISR) */
static uint32_t          stftHopDone = 0;        /* hops processed (task) */
static BaseType_t        stftWoken = pdFALSE;

static STFT_DTCM float wa[STFT_N];               /* analysis window */
static STFT_DTCM float fbuf[STFT_N];             /* FFT time-domain in / out (CMSIS destroys its input) */
static STFT_DTCM float spec[STFT_N];             /* X, CMSIS packed: [0] = Re X0, [1] = Re X[N/2], then re/im */
static STFT_DTCM float Y[STFT_N];                /* output spectrum, same packing */
static float wsLo[2 * STFT_M_LO], wsHi[2 * STFT_M_HI];   /* synthesis windows, last 2M samples (x OLA gain) */
static float Yhi[STFT_N];                        /* high band output spectrum (AXI: DTCM is full) */
static int   stftKx;                             /* first output bin of the high band */
static float gainT[STFT_BINS];                   /* HP x LP x band limit per output bin */
static int16_t pkK[STFT_BINS / 2 + 1], pkD[STFT_BINS / 2 + 1], pkB[STFT_BINS / 2 + 1];   /* bin, shift, last bin of its region */
static float   pkUr[STFT_BINS / 2 + 1], pkUi[STFT_BINS / 2 + 1], pkM[STFT_BINS / 2 + 1];
#if STFT_PHASE_SMOOTH
static float   pkF[STFT_BINS / 2 + 1];           /* sub-bin peak position k + d */
static int16_t prvK[STFT_BINS / 2 + 1];          /* previous frame's peaks: bin, input phase, output phase, smoothed advance */
static float   prvPh[STFT_BINS / 2 + 1], prvTh[STFT_BINS / 2 + 1], prvW[STFT_BINS / 2 + 1];
static float   curPh[STFT_BINS / 2 + 1], curTh[STFT_BINS / 2 + 1], curW[STFT_BINS / 2 + 1];
static int     prvN = 0;
#endif
#if STFT_PEAK_HOLD
static uint8_t pkHold[STFT_BINS];                /* frames left in which bin k may be held as a peak */
#endif
#if STFT_PHASE_CORR
static float   pcD[PC_N], pcB[PC_N];             /* measured sub-bin estimate d -> phase bias (rad), d ascending */
static float   pkBias[STFT_BINS / 2 + 1];        /* bias of each peak this frame */
#endif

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
	uint32_t held;       /* peaks in the last frame that were kept by STFT_PEAK_HOLD */
	uint32_t noisePpm;   /* noise level (median passband bin) as |X|, ppm of a full-scale sine's peak bin */
	uint32_t ghostSkip;  /* output samples a late frame did NOT add (slot already played) */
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

static inline float fast_log2(float x);                /* defined with the task side below */
static inline float pk_mag2(int k);

/* synthesis window of a band: Hann(2M) / wa on the last 2M frame samples, x overlap-add gain */
static void stft_synth_window(float *ws, int M) {
	float s = 0.0f;
	for (int n = 0; n < 2 * M; n++) {
		float hs = 0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) n / (float) (2 * M));
		int   j  = STFT_N - 2 * M + n;
		ws[n] = (wa[j] > 1.0e-9f) ? hs / wa[j] : 0.0f;
		s += hs;
	}
	const float g = (float) STFT_HOP / s;
	for (int n = 0; n < 2 * M; n++) ws[n] *= g;
}

/* ---- init ---- */
void stft_init(float sampleRate) {
	const float fsd = sampleRate / (float) STFT_DEC;
	memset((void *) &stftDiag, 0, sizeof stftDiag);
	memset(stftIn, 0, sizeof stftIn);
	memset(stftOutLo, 0, sizeof stftOutLo);
	memset(stftOutHi, 0, sizeof stftOutHi);
	memset(decHist, 0, sizeof decHist);
	memset(intHist, 0, sizeof intHist);
	stftW = stftHopReady = stftHopDone = 0;
	decPos = decPh = intPos = intPh = 0;
#if STFT_PHASE_SMOOTH
	prvN = 0;
#endif

	/* windows (Mauler/Martin-style low delay): analysis = rising half of a
	 * Hann(2L) over L = N - M samples, then the falling half of a Hann(2M);
	 * synthesis = non-zero only on the last 2M samples so that wa * ws =
	 * Hann(2M) there. */
	const int L = STFT_N - STFT_F;
	for (int n = 0; n < L; n++)
		wa[n] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) n / (float) (2 * L)));
	for (int n = 0; n < STFT_F; n++)
		wa[L + n] = sqrtf(0.5f - 0.5f * cosf(2.0f * (float) M_PI * (float) (STFT_F + n) / (float) (2 * STFT_F)));
	stft_synth_window(wsLo, STFT_M_LO);
	stft_synth_window(wsHi, STFT_M_HI);
	stftKx = (int) ceilf(STFT_XOVER_HZ / fsd * (float) STFT_N);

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
#if STFT_FIR_MINPHASE
	(void) fir_design;
	for (int i = 0; i < DEC_TAPS; i++) decH[i] = decHmin[DEC_TAPS - 1 - i];  /* reversed: decH[k] meets the k-th oldest sample */
	for (int i = 0; i < INT_TAPS; i++) intH[i] = intHmin[i];
#else
	fir_design(decH, DEC_TAPS, DEC_FC, sampleRate);
	fir_design(intH, INT_TAPS, INT_FC, sampleRate);
	for (int i = 0; i < INT_TAPS; i++) intH[i] *= (float) STFT_DEC;   /* zero-stuffing gain */
#endif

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
#if STFT_PHASE_CORR
	/* bias table: a sine at bin 40 + delta with phase 0.7 at the window peak, through
	 * the analysis window, rotation, FFT and the runtime sub-bin estimate */
	for (int q = 0; q < PC_N; q++) {
		const float delta = -0.5f + (float) q / (float) (PC_N - 1);
		const float w0 = 2.0f * (float) M_PI * (40.0f + delta) / (float) STFT_N;
		for (int m = 0; m < STFT_N; m++) {
			int j = (m + STFT_REF) % STFT_N;                /* rotated index m <- original j */
			fbuf[m] = cosf(w0 * (float) (j - STFT_REF) + 0.7f) * wa[j];
		}
		arm_rfft_fast_f32(&fftS, fbuf, spec, 0);
		int kq = 2; float best = 0.0f;
		for (int k = 2; k < 80; k++) { float m2 = pk_mag2(k); if (m2 > best) { best = m2; kq = k; } }
		float a = fast_log2(pk_mag2(kq - 1) + 1e-30f), b = fast_log2(pk_mag2(kq)), c = fast_log2(pk_mag2(kq + 1) + 1e-30f);
		float den = a - 2.0f * b + c, d = (den < -1e-9f) ? 0.5f * (a - c) / den : 0.0f;
		if (d > 0.5f) d = 0.5f; else if (d < -0.5f) d = -0.5f;
		float bias = atan2f(spec[2 * kq + 1], spec[2 * kq]) - 0.7f;
		bias -= 2.0f * (float) M_PI * floorf((bias + (float) M_PI) / (2.0f * (float) M_PI));
		pcD[q] = d;  pcB[q] = bias;
	}
	for (int q = 1; q < PC_N; q++) {                       /* keep d ascending (insertion sort; normally a no-op) */
		float dq = pcD[q], bq = pcB[q]; int r = q - 1;
		while (r >= 0 && pcD[r] > dq) { pcD[r + 1] = pcD[r]; pcB[r + 1] = pcB[r]; r--; }
		pcD[r + 1] = dq;  pcB[r + 1] = bq;
	}
#endif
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
		for (int k = 0; k < DEC_TAPS; k++) xd += decH[k] * h[k];   /* decH stored time-reversed (oldest sample first) */

		const uint32_t n = stftW;
		stftIn[n & (STFT_RING - 1)] = xd;
		const uint32_t rl = (n - STFT_DELAY_LO) & (STFT_ORING - 1), rh = (n - STFT_DELAY_HI) & (STFT_ORING - 1);
		const float yd = stftOutLo[rl] + stftOutHi[rh];
		stftOutLo[rl] = 0.0f;  stftOutHi[rh] = 0.0f;   /* slots free for the next round */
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

#if STFT_PHASE_SMOOTH || STFT_PHASE_CORR
#define PS_PI     3.14159265f
#define PS_2PI    6.28318531f
#define PS_ADV    (PS_2PI * (float) STFT_HOP / (float) STFT_N)   /* expected phase advance per hop, per bin */
static inline float ps_wrap(float x) { return x - PS_2PI * floorf((x + PS_PI) * (1.0f / PS_2PI)); }
/* atan2, max error ~1e-4 rad (polynomial on [0, 1] + octant folding) */
static inline float ps_atan2(float y, float x) {
	float ax = fabsf(x), ay = fabsf(y), mx = (ax > ay) ? ax : ay, mn = (ax > ay) ? ay : ax;
	if (mx < 1e-30f) return 0.0f;
	float a = mn / mx, q = a * a;
	float r = ((-0.0464964749f * q + 0.15931422f) * q - 0.327622764f) * q * a + a;
	if (ay > ax) r = 1.57079633f - r;
	if (x < 0.0f) r = PS_PI - r;
	return (y < 0.0f) ? -r : r;
}
/* sin / cos for x in [-pi, pi]: fold to [-pi/2, pi/2], Taylor to x^9 / x^8 (< 3e-5) */
static inline void ps_sincos(float x, float *s, float *c) {
	float cs = 1.0f;
	if (x > 0.5f * PS_PI) { x = PS_PI - x; cs = -1.0f; }
	else if (x < -0.5f * PS_PI) { x = -PS_PI - x; cs = -1.0f; }
	float x2 = x * x;
	*s = x * (1.0f + x2 * (-1.0f / 6.0f + x2 * (1.0f / 120.0f + x2 * (-1.0f / 5040.0f + x2 * (1.0f / 362880.0f)))));
	*c = cs * (1.0f + x2 * (-0.5f + x2 * (1.0f / 24.0f + x2 * (-1.0f / 720.0f + x2 * (1.0f / 40320.0f)))));
}
#endif

#if STFT_PHASE_CORR
/* phase bias for a sub-bin estimate d (linear interpolation in the measured table) */
static inline float pc_bias(float d) {
	int q = (int) ((d + 0.5f) * (float) (PC_N - 1));
	if (q < 0) q = 0; else if (q > PC_N - 2) q = PC_N - 2;
	while (q > 0 && d < pcD[q]) q--;
	while (q < PC_N - 2 && d > pcD[q + 1]) q++;
	float den = pcD[q + 1] - pcD[q];
	float t = (den > 1e-9f) ? (d - pcD[q]) / den : 0.0f;
	if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
	return pcB[q] + t * (pcB[q + 1] - pcB[q]);
}
#endif

/* |X[k]|^2 from the CMSIS packing (k = 1 .. N/2-1) */
static inline float pk_mag2(int k) { return spec[2 * k] * spec[2 * k] + spec[2 * k + 1] * spec[2 * k + 1]; }

/* 4. synthesis window on the last 2M frame samples j = N-2M+n of one band, overlap-add
 * into its ring. Rotated index: j >= REF -> j - REF; j < REF -> j - REF + N.
 * Ghost guard: the ISR reads (and clears) slot s when it writes decimated sample
 * s + delay. A late frame must not add into slots already played: the content would
 * stay in the ring and play one lap (STFT_ORING) later. One sample of margin for an
 * ISR that runs during this loop. */
static void stft_ola(float *ring, const float *ws, int M, int delay, uint32_t t0) {
	const uint32_t o0 = t0 + (uint32_t) (STFT_N - 2 * M), om = STFT_ORING - 1;
	int n0 = (int32_t) (stftW + 1u - (uint32_t) delay - o0);
	if (n0 < 0) n0 = 0;
	if (n0 > 2 * M) n0 = 2 * M;
	stftDiag.ghostSkip += (uint32_t) n0;
	const int split = 2 * M - STFT_F;                  /* n < split: j < REF */
	for (int n = n0; n < split; n++)
		ring[(o0 + (uint32_t) n) & om] += fbuf[STFT_N - 2 * M + STFT_F + n] * ws[n];
	for (int n = (n0 > split) ? n0 : (split > 0 ? split : 0); n < 2 * M; n++)
		ring[(o0 + (uint32_t) n) & om] += fbuf[n - split] * ws[n];
}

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

	/* 2a. peak floor: absolute, or STFT_NOISE_REL above the noise level (median
	 * of 64 passband bins, insertion sort) - gates hiss-only frames, and keeps
	 * skirt ripples of a loud chord from counting as peaks */
	float floor2 = STFT_FLOOR;
#if STFT_NOISE_FLOOR
	{
		float tmp[64];
		for (int i = 0; i < 64; i++) tmp[i] = pk_mag2(STFT_NOISE_K0 + i * STFT_NOISE_KS);
		for (int i = 1; i < 64; i++) {
			float v = tmp[i]; int j = i - 1;
			while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
			tmp[j + 1] = v;
		}
		stftDiag.noisePpm = (uint32_t) (sqrtf(tmp[32]) / 500.0f * 1.0e6f);   /* 500 ~ |X| of a full-scale sine's peak bin */
		float nf = tmp[32] * (STFT_NOISE_REL * STFT_NOISE_REL);
		if (nf > floor2) floor2 = nf;
	}
#endif

	/* 2b. peaks: local maxima over +-1 bin (k = 2 .. N/2-2, |X|^2 sliding).
	 * STFT_PEAK_HOLD: a bin next to a recent strict peak also counts while it is
	 * a bump on the slope (mc^2 > mp*mn) - a weak note under a neighbour's skirt
	 * keeps its own region instead of being merged for a few frames. Held peaks
	 * never refresh the hold (no self-sustaining skirt peaks); two adjacent peaks
	 * -> the stronger one stays. */
	int np = 0, nh = 0;
	float mp = pk_mag2(1), mc = pk_mag2(2);
	for (int k = 2; k < STFT_BINS - 2; k++) {
		float mn = pk_mag2(k + 1);
		uint8_t strict = (mc > mp && mc >= mn && mc > floor2), held = 0;
#if STFT_PEAK_HOLD
		if (!strict && mc > floor2 && (pkHold[k - 1] | pkHold[k] | pkHold[k + 1]) && mc * mc > mp * mn) held = 1;
#endif
		if (strict || held) {
			if (np > 0 && pkK[np - 1] == k - 1) {    /* adjacent to the last peak: keep the stronger */
				if (mc <= fabsf(pkM[np - 1])) goto next;   /* pkM < 0 marks a held peak until the loop ends */
				np--;
			}
			float a = fast_log2(mp + 1e-30f), b = fast_log2(mc), cc = fast_log2(mn + 1e-30f);
			float den = a - 2.0f * b + cc, dd = (den < -1e-9f) ? 0.5f * (a - cc) / den : 0.0f;
			if (dd > 0.5f) dd = 0.5f; else if (dd < -0.5f) dd = -0.5f;
			int tgt = (int) floorf(2.0f * ((float) k + dd) + 0.5f);
			float inv = 1.0f / sqrtf(mc);
			pkK[np] = (int16_t) k;  pkD[np] = (int16_t) (tgt - k);  pkM[np] = held ? -mc : mc;
			pkUr[np] = spec[2 * k] * inv;  pkUi[np] = spec[2 * k + 1] * inv;
#if STFT_PHASE_SMOOTH
			pkF[np] = (float) k + dd;
#endif
#if STFT_PHASE_CORR
			pkBias[np] = pc_bias(dd);
#if !STFT_PHASE_SMOOTH
			{                                            /* u = X_p/|X_p| * e^{-j bias} */
				float sb, cb, ur = pkUr[np], ui = pkUi[np];
				ps_sincos(pkBias[np], &sb, &cb);
				pkUr[np] = ur * cb + ui * sb;  pkUi[np] = ui * cb - ur * sb;
			}
#endif
#endif
			np++;
		}
next:
		mp = mc;  mc = mn;
	}
	for (int i = 0; i < np; i++) if (pkM[i] < 0.0f) { pkM[i] = -pkM[i]; nh++; }
#if STFT_PEAK_HOLD
	for (int k = 0; k < STFT_BINS; k++) if (pkHold[k]) pkHold[k]--;
	for (int i = 0; i < np; i++) {               /* only strict peaks (re)arm the hold */
		int k = pkK[i];
		float l = pk_mag2(k - 1), r = pk_mag2(k + 1);
		if (pkM[i] > l && pkM[i] >= r) pkHold[k] = STFT_PEAK_HOLD;
	}
#endif

#if STFT_PHASE_SMOOTH
	/* 2c'. phase smoothing per peak (see STFT_PHASE_SMOOTH): u = e^{j(th - phi)} */
	{
		int j = 0;
		for (int i = 0; i < np; i++) {
			const int k = pkK[i];
			const float phir = ps_atan2(pkUi[i], pkUr[i]);
#if STFT_PHASE_CORR
			const float bias = pkBias[i];
#else
			const float bias = 0.0f;
#endif
			const float phi = phir - bias;               /* bias-free input phase */
			float th, w;
			while (j < prvN && prvK[j] < k - 1) j++;              /* both lists ascending */
			int jm = -1;
			if (j < prvN && prvK[j] <= k + 1) {
				jm = j;
				if (j + 1 < prvN && prvK[j + 1] <= k + 1 && abs(prvK[j + 1] - k) < abs(prvK[j] - k)) jm = j + 1;
			}
			if (jm >= 0) {
				const float ea  = (float) k * PS_ADV;
				const float dev = ps_wrap(phi - prvPh[jm] - ea);
				w = (1.0f - STFT_PS_BETA) * prvW[jm] + STFT_PS_BETA * (ea + dev);
				const float pred = prvTh[jm] + 2.0f * w;
				th = ps_wrap(pred + STFT_PS_KAPPA * ps_wrap(2.0f * phi - pred));
			} else {                                             /* new peak: exact doubling */
				th = ps_wrap(2.0f * phi);
				w  = pkF[i] * PS_ADV;
			}
			{                                                    /* the lobe peak gets th + bias: its sinusoid has phase th */
				float sn, cs;
				ps_sincos(ps_wrap(th + bias - phir), &sn, &cs);
				pkUr[i] = cs;  pkUi[i] = sn;
			}
			curPh[i] = phi;  curTh[i] = th;  curW[i] = w;
		}
		for (int i = 0; i < np; i++) { prvK[i] = pkK[i]; prvPh[i] = curPh[i]; prvTh[i] = curTh[i]; prvW[i] = curW[i]; }
		prvN = np;
	}
#endif

	/* 2c. region boundaries: last bin of peak i's region */
	for (int i = 0; i < np - 1; i++) {
#if STFT_REGION_MIN
		int b = pkK[i]; float bm = 3.4e38f;
		for (int k = pkK[i] + 1; k < pkK[i + 1]; k++) { float m = pk_mag2(k); if (m < bm) { bm = m; b = k; } }
		pkB[i] = (int16_t) b;                    /* the minimum bin itself goes to the lower peak */
#else
		pkB[i] = (int16_t) ((pkK[i] + pkK[i + 1]) / 2);
#endif
	}
	if (np > 0) pkB[np - 1] = (int16_t) STFT_BINS;
	stftDiag.peaks = (uint32_t) np;
	stftDiag.held  = (uint32_t) nh;
	c2 = DWT->CYCCNT;

	/* 3. move each region, gain at the target bin: Y[k + d] += X[k] u_p g[k + d]
	 * (bins 0 and N/2 only carry a real part in the packing) */
	memset(Y, 0, sizeof Y);
	memset(Yhi, 0, sizeof Yhi);
	if (np > 0) {
		int i = 0;
		for (int k = 1; k < STFT_BINS - 1; k++) {
			while (i < np - 1 && k > pkB[i]) i++;    /* past this region's last bin -> next peak */
			int kp = k + pkD[i];
			if (kp <= 0 || kp >= STFT_BINS) continue;
			float *Yb = (pkK[i] + pkD[i] >= stftKx) ? Yhi : Y;   /* band by the peak's octave bin: whole region together */
			float gk = gainT[kp];
			float xr = spec[2 * k] * gk, xi = spec[2 * k + 1] * gk, ur = pkUr[i], ui = pkUi[i];
			float yr = xr * ur - xi * ui, yi = xr * ui + xi * ur;
			if (kp == STFT_BINS - 1) Yb[1] += yr;      /* Nyquist: real part only */
			else { Yb[2 * kp] += yr;  Yb[2 * kp + 1] += yi; }
		}
	}
	c3 = DWT->CYCCNT;
	arm_rfft_fast_f32(&fftS, Y, fbuf, 1);              /* Y is destroyed */
	stft_ola(stftOutLo, wsLo, STFT_M_LO, STFT_DELAY_LO, t0);
	arm_rfft_fast_f32(&fftS, Yhi, fbuf, 1);
	stft_ola(stftOutHi, wsHi, STFT_M_HI, STFT_DELAY_HI, t0);
	c4 = DWT->CYCCNT;

	/* profile of this frame (wall-clock cycles incl. ISR preemption) */
	uint32_t c5 = DWT->CYCCNT;
	stftDiag.cycFwd = c1 - c0;  stftDiag.cycPeak = c2 - c1;  stftDiag.cycShift = c3 - c2;
	stftDiag.cycInv = c4 - c3;  stftDiag.cycOla  = c5 - c4;   /* cycInv: both inverse FFTs + both OLAs */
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
			/* a band's first output slot (t - 2M) is read when stftW = t - 2M + 2M + SLACK = t + SLACK (both bands) */
			if ((int32_t) (stftW - (t + STFT_SLACK)) > 0) stftDiag.late++;
			/* still behind: this task runs above pvTask and would starve it
			 * (no down voice) -> give it one tick; the up voice skips instead */
			if (stftHopReady - stftHopDone > 1) { stftDiag.overload++; vTaskDelay(1); }
		}
	}
}

#endif /* PE_STFT_UP */
