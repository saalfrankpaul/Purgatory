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
#include "arm_math.h"          /* M_PI / sinf / cosf; PV nutzt zusaetzlich arm_rfft_fast_f32 */
#include "FreeRTOS.h"
#include "task.h"
#include "pitchShiftPV.h"     /* Phasenvocoder-Engine (per PITCH_ENGINE in main.h) */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ============================================================================
 * Purgatory - polyphones Oktaver-Pedal, Granular-/Delayline-Engine
 *
 * Zwei unabhaengige Stimmen lesen eine gemeinsame Delayline mit je zwei um ein
 * halbes Korn versetzten Lesekoepfen (sin^2/cos^2-Ueberblendung):
 *   Tief-Stimme (Oktave runter)  grainVoice()    - liest mit 0.5x, Korn springt
 *                                                  beim Phasen-Wrap NACH VORNE
 *   Hoch-Stimme (Oktave hoch)    grainVoiceUp()  - liest mit 2x aus einer anti-
 *                                                  alias-gefilterten Kopie, Korn
 *                                                  springt ZURUECK
 * Bei jedem Kornwechsel richtet eine WSOLA-Kreuzkorrelationssuche den neu
 * startenden Kopf phasengleich zum Partnerkopf aus (verhindert Warble). Die
 * Suche laeuft im wsolaTask, nicht im I2S-ISR -> BUFFER_SIZE frei minimierbar.
 *
 * Mix im I2S-ISR:  out = dry*leftIn + (down*downOut + up*upOut)*PITCH_MIX_MAKEUP
 *   dry laeuft mit Unity durch; Makeup nur auf die Wet-Stimmen. Die drei Pegel
 *   rampen per Sample -> weicher Preset-Wechsel.
 * Latenz je Stimme ~= (GRAIN_BASE + GRAIN_SIZE/2) / fs   (~19-25 ms).
 * D-/I-Cache sind bewusst aus -> keine DMA-Kohaerenz-Behandlung noetig.
 * ============================================================================ */

#define BUFFER_SIZE        8             /* I2S-DMA-Block (Samples). Klein -> geringe I/O-Latenz. */
#define SAMPLERATE         47991          /* tatsaechliche I2S-Rate (fuer die Filter-Koeffizienten) */

/* PITCH_RATIO_DOWN / PITCH_RATIO_UP + PITCH_ENGINE stehen jetzt in main.h
 * (beide Engines teilen sie). */

/* --- Delayline / Ueberblendung (beide Stimmen) --- */
#define GRAIN_BUF_SIZE     8192           /* Delayline-Laenge, MUSS Zweierpotenz sein (Wrap per &-Maske) */
#define GRAIN_ENV_SIZE     512            /* sin^2-Ueberblend-LUT, Zweierpotenz */

/* --- Tief-Stimme (Oktave runter) ---
 * Spielt mit 0.5x langsam vorwaerts; Korn springt beim Wrap nach vorne
 * (Neustart bei ~grainWrite - GRAIN_BASE_DELAY). */
#define GRAIN_SIZE_DOWN    1400.0f        /* Kornlaenge (Samples) */
#define GRAIN_BASE_DELAY   1000            /* Mindest-Leseabstand zum Schreibzeiger */

/* --- Hoch-Stimme (Oktave hoch) ---
 * Spielt mit 2x vorwaerts; Korn springt beim Wrap ZURUECK (Neustart bei
 * ~grainWrite - GRAIN_BASE_UP - GRAIN_SIZE_UP -> eigene WSOLA-Basis noetig).
 * Vor dem 2x-Lesen ein 4.-Ordnung-Butterworth-Tiefpass, sonst faltet
 * Quellinhalt oberhalb fs/4 zurueck. */
#define GRAIN_SIZE_UP_I    1400           /* Kornlaenge (int). Groesser = weniger Warble, mehr Latenz. */
#define GRAIN_SIZE_UP      ((float) GRAIN_SIZE_UP_I)
#define GRAIN_BASE_UP      1000            /* Mindest-Leseabstand. MUSS > WSOLA_SEARCH_UP + 16. */
#define GRAIN_UP_LP_HZ     2000.0f        /* Anti-Alias-Grenzfrequenz (Kompromiss Helligkeit / Aliasing) */

/* --- WSOLA (Sprungkorrektur beim Kornwechsel) ---
 * Kreuzkorreliert das neu startende Korn gegen die aktuelle Position des
 * Partnerkopfes und waehlt die Sprungweite mit der besten Uebereinstimmung
 * -> phasengleiche Ueberblendung, auch bei Liegetoenen.
 * Der ISR stoesst die Suche WSOLA_TASK_LEAD*Korn VOR dem Wrap an (projiziert
 * die Ankerpositionen auf den Zustand nach dem Wrap); der wsolaTask rechnet
 * und legt das Ergebnis in offXn ab, der ISR uebernimmt es beim Wrap. */
#define WSOLA_TASK_LEAD    0.22f          /* Vorlauf als Kornbruchteil (~4.7-5.5 ms fuer den Task) */

#define WSOLA_SEARCH       900            /* Tief: +/- Suchbereich (Samples), < GRAIN_BASE_DELAY - 8 */
#define WSOLA_STEP         24             /* Tief: Grob-Suchraster (Parabel verfeinert sub-sample) */
#define WSOLA_WIN          768            /* Tief: Korrelationsfenster >= tiefste Periode (~585 fuer E2) */
#define WSOLA_WIN_STEP     24              /* Tief: Fensterschrittweite */

#define WSOLA_SEARCH_UP    900            /* Hoch: +/- Suchbereich >= tiefste Periode (E2 ~585, Drop-D ~654) */
#define WSOLA_COARSE_UP    28             /* Hoch: Grob-Suchraster (2-stufige Suche) */
#define WSOLA_FINE_UP      4              /* Hoch: Fein-Suchraster um das Grob-Maximum */
#define WSOLA_WIN_UP       768            /* Hoch: Korrelationsfenster */
#define WSOLA_WIN_STEP_UP  24              /* Hoch: Fensterschrittweite */

/* --- Suchsignal-Tiefpass ---
 * NUR fuer die Kreuzkorrelation, NICHT fuer die Kornwiedergabe. Streift die
 * hohen Harmonischen ab, damit die Korrelation bei Akkorden auf die tiefen
 * Grundtoene (Basssaite) einrastet statt zwischen den Toenen zu springen -
 * die Wiedergabe bleibt breitbandig. 2. Ordnung Butterworth, gemeinsam von
 * beiden Stimmen benutzt. Auf Gitarre gewaehlt: die Grundtoene aller
 * Akkord-Basstoene (Drop-D ~73 Hz bis hohe Barre-Akkorde ~165 Hz) laufen
 * verlustfrei durch, die Harmonischen-Kollisionszone daroben wird gedaempft.
 * Tiefer = stabiler bei Akkorden, aber hohe Einzelnoten tracken schlechter. */
#define WSOLA_SEARCH_LP_HZ 160.0f

#if (WSOLA_SEARCH + 8 > GRAIN_BASE_DELAY)
#error "WSOLA_SEARCH zu gross fuer GRAIN_BASE_DELAY"
#endif
#if (WSOLA_SEARCH_UP + 16 > GRAIN_BASE_UP)
#error "WSOLA_SEARCH_UP zu gross fuer GRAIN_BASE_UP"
#endif
#if (2 * (GRAIN_BASE_UP + GRAIN_SIZE_UP_I) + WSOLA_WIN_UP + WSOLA_SEARCH_UP > GRAIN_BUF_SIZE)
#error "GRAIN_BUF_SIZE zu klein fuer die Hoch-Stimme"
#endif

/* Preset-Indizes in controlData[] (3 Fussschalter-Presets je up/dry/down) */
#define upRedIndex 0
#define dryRedIndex 1
#define downRedIndex 2
#define upBlueIndex 3
#define dryBlueIndex 4
#define downBlueIndex 5
#define upGreenIndex 6
#define dryGreenIndex 7
#define downGreenIndex 8
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define INT16_TO_FLOAT (1.0f / 32768.0f)
#define FLOAT_TO_INT16 32768.0f
#define CONTROL_SETTING_ALPHA 0.0f        /* EMA-Glaettung der Poti-Werte (0 = aus) */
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

/* DMA-Ziele: eigene, 256-Byte-ausgerichtete, per MPU NICHT-cachebare Region
 * (.dma_buffer, s. Linker + MPU_Config). D-Cache ist an -> ohne diese Region
 * saehe die CPU stale Codec-Samples / der Codec stale DAC-Werte. */
__attribute__((section(".dma_buffer"))) int16_t  adcData[BUFFER_SIZE];
__attribute__((section(".dma_buffer"))) int16_t  dacData[BUFFER_SIZE];
__attribute__((section(".dma_buffer"))) uint16_t potData[9];

static volatile int16_t *inBufPtr;
static volatile int16_t *outBufPtr = &dacData[0];

uint8_t dataReadyFlag = 0;

float controlData[9] = {2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f,2.0f};

/* je processData()-Aufruf gesammelt, portYIELD_FROM_ISR am Ende (beide Engines) */
static BaseType_t wsWoken;

#if PITCH_ENGINE == PITCH_ENGINE_GRANULAR
/* ================= Granular-Engine - Zustand ================= */

/* Gemeinsame Delayline (Dry-Historie). Die Tief-Stimme liest die Koerner hier
 * direkt, die Hoch-Stimme aus der anti-alias-gefilterten Kopie grainBufUp.
 * Die WSOLA-SUCHE beider Stimmen korreliert dagegen auf grainBufCorr (stark
 * tiefpassgefiltert) - nur die Ausrichtung, nicht die Wiedergabe. */
static float   grainBuf[GRAIN_BUF_SIZE];
static float   grainBufUp[GRAIN_BUF_SIZE];
static float   grainBufCorr[GRAIN_BUF_SIZE];
static int32_t grainWrite = 0;               /* Schreibindex, laeuft mod GRAIN_BUF_SIZE */
static float   grainEnv[GRAIN_ENV_SIZE];     /* sin^2-Ueberblendfenster (in audioEngineInit) */

/* Anti-Alias-Tiefpass fuer grainBufUp: 4. Ordnung Butterworth = zwei
 * kaskadierte Biquads (Direct Form II transposed). Koeffizienten in
 * audioEngineInit (Q1/Q2 = Butterworth-Polguete fuer n = 4). */
static float grLp1B0, grLp1B1, grLp1B2, grLp1A1, grLp1A2, grLp1S1, grLp1S2;
static float grLp2B0, grLp2B1, grLp2B2, grLp2A1, grLp2A2, grLp2S1, grLp2S2;

/* Suchsignal-Tiefpass fuer grainBufCorr: 2. Ordnung Butterworth (ein RBJ-
 * Lowpass-Biquad, Q = 1/sqrt(2)), DF2T. Koeffizienten in audioEngineInit. */
static float grScB0, grScB1, grScB2, grScA1, grScA2, grScS1, grScS2;

/* Zustand einer Stimme: zwei um ein halbes Korn versetzte Lesekoepfe.
 *   phX   - Kornphase 0..1 (Tief: laeuft aufwaerts, Hoch: abwaerts)
 *   offX  - aktive WSOLA-Sprungkorrektur (im laufenden Korn)
 *   offXn - vom wsolaTask vorberechnet; wird beim Kornwechsel nach offX
 *           uebernommen -> kein Offset-Sprung mitten im Korn (= Klick)
 *   armX  - 1: die Suche fuer das kommende Korn ist noch anzustossen */
typedef struct {
	float   phA, phB;
	float   offA, offB;
	float   offAn, offBn;
	uint8_t armA, armB;
} GrainVoiceState;
static GrainVoiceState gvsDown = { 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };
static GrainVoiceState gvsUp   = { 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };

/* WSOLA-Suchtask: der ISR legt je Kopf die Ankerpositionen ab und setzt das
 * pend-Flag, der Task rechnet die Kreuzkorrelation (Burst-Last raus aus dem
 * I2S-Callback). rSelf/rRef sind absolute Bufferindizes auf laengst
 * geschriebene History-Samples -> race-frei zum Schreibzeiger. */
static StaticTask_t wsolaTaskTCB;
static uint32_t     wsolaTaskStack[512];     /* 2 KB - nur die Suche, alle Puffer sind static */
osThreadId_t        wsolaTaskHandle;
const osThreadAttr_t wsolaTask_attributes = {
	.name = "wsolaTask", .cb_mem = &wsolaTaskTCB, .cb_size = sizeof(wsolaTaskTCB),
	.stack_mem = wsolaTaskStack, .stack_size = sizeof(wsolaTaskStack),
	.priority = (osPriority_t) osPriorityBelowNormal,
};
static volatile int32_t wsDnA_rSelf, wsDnA_rRef, wsDnB_rSelf, wsDnB_rRef;   /* Tief-Stimme, Kopf A / B */
static volatile int32_t wsUpA_rSelf, wsUpA_rRef, wsUpB_rSelf, wsUpB_rRef;   /* Hoch-Stimme, Kopf A / B */
static volatile uint8_t wsDnA_pend, wsDnB_pend, wsUpA_pend, wsUpB_pend;
void StartWsolaTask(void *argument);
#endif /* PITCH_ENGINE_GRANULAR - Zustand */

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
/* StartWsolaTask ist oben (USER CODE PV) deklariert. */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* I2S full-duplex DMA, doppelt gepuffert: Half-Callback -> erste Haelfte,
 * Cplt-Callback -> zweite Haelfte. Beide laufen im DMA-IRQ (NVIC-Prio 5). */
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

/* Einmalige Initialisierung der Pitch-Engine (vor osKernelStart). */
void audioEngineInit(void) {
#if PITCH_ENGINE == PITCH_ENGINE_PV
	pv_init((float) SAMPLERATE);
#else
	for (uint32_t i = 0; i < GRAIN_BUF_SIZE; i++) {
		grainBuf[i] = 0.0f; grainBufUp[i] = 0.0f; grainBufCorr[i] = 0.0f;
	}

	/* sin^2-Ueberblendfenster (Hann): eB = 1 - eA -> Summe der beiden Koepfe = 1 */
	for (uint32_t i = 0; i < GRAIN_ENV_SIZE; i++) {
		float s = sinf((float) M_PI * (float) i / (float) GRAIN_ENV_SIZE);
		grainEnv[i] = s * s;
	}

	grainWrite = 0;
	gvsDown = (GrainVoiceState){ 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };
	gvsUp   = (GrainVoiceState){ 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, 1, 1 };
	wsDnA_pend = wsDnB_pend = wsUpA_pend = wsUpB_pend = 0;

	/* Anti-Alias-LP fuer grainBufUp: 4. Ordnung Butterworth @ GRAIN_UP_LP_HZ,
	 * zwei kaskadierte RBJ-Lowpass-Biquads (Butterworth-Polguete fuer n = 4). */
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

	/* Suchsignal-Tiefpass: ein RBJ-Lowpass-Biquad @ WSOLA_SEARCH_LP_HZ,
	 * Q = 1/sqrt(2) (Butterworth 2. Ordnung). */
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
#endif /* PITCH_ENGINE */

	/* dataReadyFlag wird in StartDefaultTask gesetzt (erst nach osKernelStart) */
}

#if PITCH_ENGINE == PITCH_ENGINE_GRANULAR
/* ============================================================================
 * Granular-Engine - Verarbeitung (im I2S-ISR, ausser der WSOLA-Suche)
 * ============================================================================ */

/* Interpolierter (Catmull-Rom) Lesezugriff auf 'buf' an fraktionaler Position
 * 'rp'. GRAIN_BUF_SIZE MUSS Zweierpotenz sein (Wrap per &-Maske). */
static inline float grainReadAt(const float *buf, float rp) {
	if (rp < 0.0f) rp += (float) GRAIN_BUF_SIZE;
	int32_t m  = GRAIN_BUF_SIZE - 1;
	int32_t i1 = (int32_t) rp;                 /* rp >= 0 -> Trunkierung == floor */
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

/* --- WSOLA-Suche, Tief-Stimme --- */

/* NORMIERTE Kreuzkorrelation von 'buf' bei Position a gegen Position b,
 * rueckwaerts gefenstert (liest nie ueber den Schreibzeiger hinaus):
 *   Sum(a*b) / sqrt(Sum(a*a) * Sum(b*b))   -> Ergebnis in [-1, 1].
 * Pegelunabhaengig: die Suche rastet auf die beste Wellenform-AEHNLICHKEIT,
 * nicht auf die lauteste Stelle. 'buf' ist grainBufCorr (Such-Tiefpass), also
 * ohne die hohen Harmonischen -> die Korrelation hat bei Akkorden weniger
 * konkurrierende Neben-Peaks und rastet stabil auf die Bass-Periodizitaet.
 * Stille (kaum Energie) -> -2 (wird nie gewaehlt). */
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

/* Sprungkorrektur (Samples, fraktional): um rBase grob suchen, dann Parabel-
 * Verfeinerung -> Sub-Sample. rBase = Landeposition des neuen Korns (Kopf-
 * position mit off=0), rRef = aktuelle Position des Partnerkopfes. */
static float grainWsolaSearch(const float *buf, int32_t rBase, int32_t rRef) {
	float bestS = -1.0e30f;
	int   bestO = 0;
	for (int o = -WSOLA_SEARCH; o <= WSOLA_SEARCH; o += WSOLA_STEP) {
		float s = grainCorr(buf, rBase + o, rRef);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	if (bestS < 1.0e-9f) return 0.0f;                                  /* Stille -> neutral */
	if (bestO <= -WSOLA_SEARCH || bestO >= WSOLA_SEARCH)               /* am Rand -> nicht verfeinern */
		return (float) bestO;

	float sm  = grainCorr(buf, rBase + bestO - WSOLA_STEP, rRef);
	float sp  = grainCorr(buf, rBase + bestO + WSOLA_STEP, rRef);
	float den = sm - 2.0f * bestS + sp;
	float fr  = (den < -1.0e-9f) ? (0.5f * (sm - sp) / den) : 0.0f;
	if (fr > 1.0f) fr = 1.0f; else if (fr < -1.0f) fr = -1.0f;
	return (float) bestO + fr * (float) WSOLA_STEP;
}

/* --- WSOLA-Suche, Hoch-Stimme: groesseres Fenster, 2-stufig --- */

/* Normiert wie grainCorr (s. o.), groesseres Fenster. */
static float grainCorrUp(const float *buf, int32_t a, int32_t b) {
	int32_t m = GRAIN_BUF_SIZE - 1;
	float ab = 0.0f, aa = 0.0f, bb = 0.0f;
	for (int k = 0; k < WSOLA_WIN_UP; k += WSOLA_WIN_STEP_UP) {
		float x = buf[(a - k) & m];
		float y = buf[(b - k) & m];
		ab += x * y;  aa += x * x;  bb += y * y;
	}
	if (aa < 1.0e-12f || bb < 1.0e-12f) return -2.0f;
	return ab / sqrtf(aa * bb);
}

/* Erst grob ueber den ganzen Bereich, dann fein um das Grob-Maximum, dann
 * Parabel (~66 statt ~137 Korrelationen). rBase/rRef wie bei grainWsolaSearch. */
static float grainWsolaSearchUp(const float *buf, int32_t rBase, int32_t rRef) {
	float bestS = -1.0e30f;
	int   bestO = 0;

	for (int o = -WSOLA_SEARCH_UP; o <= WSOLA_SEARCH_UP; o += WSOLA_COARSE_UP) {
		float s = grainCorrUp(buf, rBase + o, rRef);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	if (bestS < 1.0e-9f) return 0.0f;                              /* Stille -> neutral */

	int lo = bestO - WSOLA_COARSE_UP, hi = bestO + WSOLA_COARSE_UP;
	if (lo < -WSOLA_SEARCH_UP) lo = -WSOLA_SEARCH_UP;
	if (hi >  WSOLA_SEARCH_UP) hi =  WSOLA_SEARCH_UP;
	for (int o = lo; o <= hi; o += WSOLA_FINE_UP) {
		float s = grainCorrUp(buf, rBase + o, rRef);
		if (s > bestS) { bestS = s; bestO = o; }
	}
	if (bestO <= -WSOLA_SEARCH_UP || bestO >= WSOLA_SEARCH_UP)
		return (float) bestO;

	float sm  = grainCorrUp(buf, rBase + bestO - WSOLA_FINE_UP, rRef);
	float sp  = grainCorrUp(buf, rBase + bestO + WSOLA_FINE_UP, rRef);
	float den = sm - 2.0f * bestS + sp;
	float fr  = (den < -1.0e-9f) ? (0.5f * (sm - sp) / den) : 0.0f;
	if (fr > 1.0f) fr = 1.0f; else if (fr < -1.0f) fr = -1.0f;
	return (float) bestO + fr * (float) WSOLA_FINE_UP;
}

/* --- WSOLA-Task-Anbindung --- */

/* Im ISR aufgerufen: stoesst WSOLA_TASK_LEAD*Korn VOR dem Kornwechsel die Suche
 * fuer diesen Kopf an. Anker rSelf/rRef werden auf den Zustand NACH dem Wrap
 * projiziert - der eigene Kopf steht dann bei 'selfPh' (Hoch: 1, Tief: 0), der
 * Partnerkopf immer bei Phase 0.5 (beide Koepfe laufen gleich schnell, ein
 * halbes Korn versetzt). Da rA-rB damit ueber das ganze Korn konstant ist, gilt
 * die Ausrichtung, egal wann der Task rechnet. */
static inline void wsolaArm(uint8_t *arm, float dToWrap, float selfPh, float partnerOff,
                            int32_t baseDelay, float gsize,
                            volatile int32_t *rSelf, volatile int32_t *rRef, volatile uint8_t *pend) {
	if (!*arm || dToWrap >= WSOLA_TASK_LEAD) return;
	*arm = 0;
	int32_t Gw = grainWrite + (int32_t) (dToWrap * gsize);         /* grainWrite beim Wrap */
	*rSelf = Gw - baseDelay - (int32_t) (selfPh * gsize);
	*rRef  = Gw - baseDelay - (int32_t) (0.5f   * gsize) + (int32_t) partnerOff;
	*pend  = 1;
	if (wsolaTaskHandle) vTaskNotifyGiveFromISR((TaskHandle_t) wsolaTaskHandle, &wsWoken);
}

/* --- Die beiden Stimmen (je zwei sin^2/cos^2-ueberblendete Lesekoepfe) --- */

/* Tief-Stimme: zwei um ein halbes Korn versetzte Lesekoepfe, sin^2/cos^2-
 * ueberblendet. Phase laeuft aufwaerts (rate > 0), Wrap bei 1. Beim Wrap wird
 * die vom wsolaTask vorberechnete Sprungkorrektur offXn uebernommen. */
static inline float grainVoice(const float *buf, GrainVoiceState *v, float rate, float gsize) {
	float gw = (float) grainWrite;
	float rA = gw - ((float) GRAIN_BASE_DELAY + v->phA * gsize) + v->offA;
	float rB = gw - ((float) GRAIN_BASE_DELAY + v->phB * gsize) + v->offB;

	uint32_t idx = (uint32_t) (v->phA * (float) GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE - 1);
	float eA = grainEnv[idx];
	float out = eA * grainReadAt(buf, rA) + (1.0f - eA) * grainReadAt(buf, rB);

	/* Suche fuers naechste Korn rechtzeitig anstossen (selfPh nach Wrap = 0) */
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

/* Hoch-Stimme: wie grainVoice(), aber rate < 0 -> Phase laeuft abwaerts, Wrap
 * bei 0; das Korn spielt mit 2x-Rate vorwaerts und springt zurueck. Eigene
 * (groessere) WSOLA-Parameter, eigene Suchbasis (Landepunkt ~gw - GRAIN_BASE_UP
 * - GRAIN_SIZE_UP, weil phA nach dem Wrap ~1 ist). */
static inline float grainVoiceUp(const float *buf, GrainVoiceState *v) {
	const float gsize = GRAIN_SIZE_UP;
	const float rate  = (1.0f - PITCH_RATIO_UP) / gsize;           /* negativ */
	float gw = (float) grainWrite;
	float rA = gw - ((float) GRAIN_BASE_UP + v->phA * gsize) + v->offA;
	float rB = gw - ((float) GRAIN_BASE_UP + v->phB * gsize) + v->offB;

	uint32_t idx = (uint32_t) (v->phA * (float) GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE - 1);
	float eA = grainEnv[idx];
	float out = eA * grainReadAt(buf, rA) + (1.0f - eA) * grainReadAt(buf, rB);

	/* selfPh nach Wrap = 1 (Phase springt von ~0 auf ~1) */
	wsolaArm(&v->armA, v->phA, 1.0f, v->offB, GRAIN_BASE_UP, gsize,
	         &wsUpA_rSelf, &wsUpA_rRef, &wsUpA_pend);
	wsolaArm(&v->armB, v->phB, 1.0f, v->offA, GRAIN_BASE_UP, gsize,
	         &wsUpB_rSelf, &wsUpB_rRef, &wsUpB_pend);

	v->phA += rate;
	if (v->phA < 0.0f) { v->phA += 1.0f; v->offA = v->offAn; v->armA = 1; }
	v->phB += rate;
	if (v->phB < 0.0f) { v->phB += 1.0f; v->offB = v->offBn; v->armB = 1; }
	return out;
}

/* --- WSOLA-Suchtask --- */

/* Konsistenter Schnappschuss eines Such-Auftrags. Der ISR schreibt erst die
 * Anker, dann 'pend'; taskENTER_CRITICAL maskiert den I2S-IRQ (Prio 5). */
static inline uint8_t wsTake(volatile uint8_t *pend, volatile int32_t *pS, volatile int32_t *pR,
                             int32_t *s, int32_t *r) {
	uint8_t go;
	taskENTER_CRITICAL();
	go = *pend;
	if (go) { *s = *pS; *r = *pR; *pend = 0; }
	taskEXIT_CRITICAL();
	return go;
}

/* Rechnet die vom ISR angeforderten Kreuzkorrelationssuchen. Die Anker sind
 * absolute Bufferindizes auf laengst geschriebene History-Samples -> der
 * weiterlaufende Schreibzeiger stoert nicht. Ergebnis -> gvsX.offXn. */
void StartWsolaTask(void *argument) {
	(void) argument;
#if (__FPU_PRESENT == 1)
	__set_FPSCR(__get_FPSCR() | (3UL << 24));      /* Flush-to-Zero + Default-NaN */
#endif
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		int32_t s, r;
		/* Beide Suchen korrelieren auf grainBufCorr (Such-Tiefpass), nicht auf
		 * der breitbandigen Wiedergabe-Delayline -> stabilere Ausrichtung bei
		 * Akkorden (Einrasten auf die Bass-Grundtoene). */
		if (wsTake(&wsDnA_pend, &wsDnA_rSelf, &wsDnA_rRef, &s, &r))
			gvsDown.offAn = grainWsolaSearch(grainBufCorr, s, r);
		if (wsTake(&wsDnB_pend, &wsDnB_rSelf, &wsDnB_rRef, &s, &r))
			gvsDown.offBn = grainWsolaSearch(grainBufCorr, s, r);
		if (wsTake(&wsUpA_pend, &wsUpA_rSelf, &wsUpA_rRef, &s, &r))
			gvsUp.offAn = grainWsolaSearchUp(grainBufCorr, s, r);
		if (wsTake(&wsUpB_pend, &wsUpB_rSelf, &wsUpB_rRef, &s, &r))
			gvsUp.offBn = grainWsolaSearchUp(grainBufCorr, s, r);
	}
}
#endif /* PITCH_ENGINE_GRANULAR - Funktionen */

/* ============================================================================
 * I2S-DMA-ISR: Sample-fuer-Sample Mix aus Dry + beiden Oktav-Stimmen.
 * Die Oktav-Stimmen kommen entweder aus der Granular-/WSOLA-Engine (in diesem
 * File) oder aus dem Phasenvocoder (pitchShiftPV.c) - Auswahl per PITCH_ENGINE.
 * ============================================================================ */
void processData(void) {
	if (!dataReadyFlag) return;

	/* Preset einmal pro Block waehlen (SW_1 -> Blue, SW_2 -> Green, sonst Red).
	 * dryT/downT/upT = Ziel; die tatsaechlichen Mischpegel dryS/downS/upS rampen
	 * per Sample dahin -> beim Preset-Wechsel weicher Uebergang statt Sprung
	 * (glaettet nebenbei auch das Poti-Drehen). */
	float dryT, downT, upT;
	if (HAL_GPIO_ReadPin(GPIOD, SW_1_Pin)) {
		dryT = controlData[dryBlueIndex];  downT = controlData[downBlueIndex];  upT = controlData[upBlueIndex];
	} else if (HAL_GPIO_ReadPin(GPIOD, SW_2_Pin)) {
		dryT = controlData[dryGreenIndex]; downT = controlData[downGreenIndex]; upT = controlData[upGreenIndex];
	} else {
		dryT = controlData[dryRedIndex];   downT = controlData[downRedIndex];   upT = controlData[upRedIndex];
	}
	static float dryS = 0.0f, downS = 0.0f, upS = 0.0f;
	const float presetRampK = 0.0005f;   /* Ein-Pol/Sample, ~17 ms Uebergang. Groesser = schneller. */

#if PITCH_ENGINE == PITCH_ENGINE_GRANULAR
	const float rateDown = (1.0f - PITCH_RATIO_DOWN) / GRAIN_SIZE_DOWN;
#endif
	wsWoken = pdFALSE;

	for (uint16_t n = 0; n < (BUFFER_SIZE / 2) - 1; n += 2) {
		float leftIn = INT16_TO_FLOAT * inBufPtr[n];
		if (leftIn > 1.0f)       leftIn = 1.0f;
		else if (leftIn < -1.0f) leftIn = -1.0f;

#if PITCH_ENGINE == PITCH_ENGINE_PV
		pv_write(leftIn);
		float downOut = pv_read_down();
		float upOut   = pv_read_up();
#else
		grainBuf[grainWrite] = leftIn;
		float downOut = grainVoice(grainBuf, &gvsDown, rateDown, GRAIN_SIZE_DOWN);

		/* Anti-Alias-Tiefpass (4. Ordnung) -> gefilterte Delayline fuers 2x-Lesen */
		float x1 = leftIn + 1.0e-18f;                    /* Denormal-Schutz */
		float y1 = grLp1B0 * x1 + grLp1S1;
		grLp1S1  = grLp1B1 * x1 - grLp1A1 * y1 + grLp1S2;
		grLp1S2  = grLp1B2 * x1 - grLp1A2 * y1;
		float y2 = grLp2B0 * y1 + grLp2S1;
		grLp2S1  = grLp2B1 * y1 - grLp2A1 * y2 + grLp2S2;
		grLp2S2  = grLp2B2 * y1 - grLp2A2 * y2;
		grainBufUp[grainWrite] = y2;
		float upOut = grainVoiceUp(grainBufUp, &gvsUp);

		/* Such-Tiefpass (2. Ordnung) -> gefilterte Kopie nur fuer die WSOLA-Suche */
		float xs = leftIn + 1.0e-18f;                    /* Denormal-Schutz */
		float ys = grScB0 * xs + grScS1;
		grScS1   = grScB1 * xs - grScA1 * ys + grScS2;
		grScS2   = grScB2 * xs - grScA2 * ys;
		grainBufCorr[grainWrite] = ys;

		if (++grainWrite >= GRAIN_BUF_SIZE) grainWrite = 0;
#endif

		/* NaN/Inf-fest: sonst vergiftet ein einzelner Ausreisser via (NaN * 0)
		 * auch das Dry-Signal (Regler auf 0 schuetzt nicht vor NaN). */
		downOut = (downOut > -4.0f && downOut < 4.0f) ? downOut : 0.0f;
		upOut   = (upOut   > -4.0f && upOut   < 4.0f) ? upOut   : 0.0f;

		/* Preset-/Poti-Rampe */
		dryS  += (dryT  - dryS)  * presetRampK;
		downS += (downT - downS) * presetRampK;
		upS   += (upT   - upS)   * presetRampK;

		/* Dry laeuft mit Unity durch (Regler = Pegel, Max = 0 dB); das Makeup
		 * (PITCH_MIX_MAKEUP, 2x fuer die leisen Granular-Koerner, 1x fuer PV)
		 * gilt NUR fuer die Wet-Stimmen. */
		float leftOut = leftIn * 2.0f * dryS
		              + (downOut * downS + upOut * upS) * PITCH_MIX_MAKEUP;
		if (leftOut > 1.0f)       leftOut = 1.0f;
		else if (leftOut < -1.0f) leftOut = -1.0f;
		outBufPtr[n]     = (int16_t) (FLOAT_TO_INT16 * leftOut);
		outBufPtr[n + 1] = 0;                            /* rechter Kanal stumm */
	}

#if PITCH_ENGINE == PITCH_ENGINE_PV
	wsWoken = pv_woken_take();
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

  /* USER CODE: Caches AN - nach der MPU (Region 1 macht die .dma_buffer-Region
   * nicht-cachebar). I-Cache: Instruktionen, nie DMA -> risikofrei. D-Cache:
   * alle DMA-Ziele liegen in der nicht-cachebaren .dma_buffer-Region, sonst
   * keine Kohaerenz-Frage. Zusammen halten sie den Phasenvocoder-Task real-time
   * und geben Reserve fuer groessere FFT / Formantkorrektur. */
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
  /* Denormale flushen (Flush-to-Zero) + Default-NaN - fuer alle Kontexte vor
   * dem Scheduler; die Tasks setzen es zusaetzlich selbst. */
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

  /* .dma_buffer ist NOLOAD -> selbst nullen, bevor die DMA laeuft */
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
#if PITCH_ENGINE == PITCH_ENGINE_PV
  pv_start_task();
#else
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
    /* Nach osKernelStart() unerreichbar - die Arbeit liegt im I2S-ISR
     * (processData), im Pitch-Engine-Task (wsolaTask ODER pvTask, s. PITCH_ENGINE)
     * und in defaultTask (Potis). */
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
  __set_FPSCR(__get_FPSCR() | (3UL << 24));   /* Flush-to-Zero + Default-NaN */
#endif
  dataReadyFlag = 1;   /* Audio erst freigeben, wenn der Scheduler laeuft (Notify/PendSV) */

  /* Control-Task: glaettet periodisch die Poti-Werte (ADC laeuft per Circular-
   * DMA frei -> potData ist immer aktuell). */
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

    /* kurzer kritischer Abschnitt gegen den lesenden I2S-ISR */
    taskENTER_CRITICAL();
    for (uint8_t i = 0; i < 9; i++)
    {
      controlData[i] = newSettings[i];
    }
    taskEXIT_CRITICAL();

    lastWake += 5;                 /* 5 ms Periode */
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

  /* USER CODE: Region 1 - die 256-Byte .dma_buffer-Region als Normal,
   * NICHT-cachebar (TEX=1,C=0,B=0), damit adcData/dacData/potData bei
   * eingeschaltetem D-Cache kohaerent mit DMA/Codec bleiben. */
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
