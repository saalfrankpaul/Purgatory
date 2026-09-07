/*
 * pitchShiftPV.c  -  Oktaver: FFT-Analyse + Peak-Tracking + Oszillator-Bank.
 *
 *  Pro Hop: eine Analyse-FFT (PV_ANA lang, lange Apertur fuer Tiefton-
 *  Aufloesung, liegt komplett in der Vergangenheit -> keine Latenz). Daraus
 *  Peaks -> ueber Frames per Frequenz verfolgte Partialtoene (pvTrk[]), jeder
 *  mit kontinuierlicher Freq/Amp/Phase.
 *
 *  Synthese: die Partialtoene werden im ZEITBEREICH als Sinus-Oszillatoren
 *  synthetisiert - DIREKT IM ISR (pv_read_down/up), ein sin() je Track je
 *  Stimme je Sample. Kein Synthese-Fenster, kein OLA -> Latenz = nur das
 *  Parameter-Alter (~1 Hop; bei gehaltenen Toenen praktisch 0). Per-Partial-EQ
 *  gegen die Formant-Verschiebung, Soft-Clipper je Stimme.
 *
 *  Historie (getrennte Ana/Syn-Groesse, STFT-Overlay/-Residual, bin-Locking)
 *  siehe git.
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

/* ---- Parameter ---- */

/* PV_ANA - Analyse-FFT + Analyse-Fenster (Zweierpotenz, 1024/2048/4096). Liegt
 * komplett in der VERGANGENHEIT -> kostet KEINE Ausgangs-Latenz. Gross (4096,
 * ~12 Hz/Bin) loest die tiefen Drop-Toene sauber auf; kuerzer = ein neuer Ton
 * fuellt das Fenster schneller -> Peaks kreuzen die Schwelle frueher ->
 * schnellerer Anschlag / weniger gefuehlte Latenz. Die Frequenz kommt aus dem
 * Inter-Hop-Phasenvorschub (sub-Hz, fensterunabhaengig), nicht aus dem Bin-
 * Raster -> ein kleineres Fenster kostet nur Trennschaerfe, nicht Stimmung. */
#define PV_ANA           4096
/* PV_HOP - Analyse-/Track-Update-Rate. Zweierpotenz (pv_write testet
 * pvW & (PV_HOP-1)). 512 = Update alle ~10.7 ms. Kleiner = frischere Parameter
 * (weniger Latenz auf Tonhoehen-Aenderungen), aber mehr Analyse-FFTs/s. */
#define PV_HOP           512

#define PV_ANA_BINS      (PV_ANA / 2 + 1)      /* 2049 @ 4096 */
#define PV_IRING         16384                 /* Eingangs-Ring: >> PV_ANA + Burst-Slack, Zweierpotenz */

#define PV_TWO_PI        6.28318530717958648f
#define PV_EXP_ADV       (PV_TWO_PI * (float) PV_HOP / (float) PV_ANA)  /* erwarteter Phasenschritt Analyse-Bin k: k * PV_EXP_ADV */

#define PV_PEAK_FLOOR_REL 0.0001f              /* Peak > diesem Bruchteil des Frame-Maximums. Hoeher = weniger (spurioese) Tracks. ISR-Last ist eh per PV_OSC_MAX gedeckelt, also darf's fuer bessere/schnellere Erkennung tiefer. */

/* Peak-Tracking: Partialtoene ueber Frames per FREQUENZ verfolgen (nicht per Bin)
 * -> jeder Track hat eine kontinuierliche Freq/Amp/Phase -> speist die
 * Oszillator-Bank. */
#define PV_MAX_TRK        64                  /* max. gleichzeitig verfolgte Partialtoene */
#define PV_TRK_TOL_BINS   2.0f                /* Frequenz-Matching-Toleranz (Bins) fuer Vibrato/Bends */
#define PV_TRK_MISS       3                   /* nach so vielen Hops ohne Match: Spur ausblenden (bei Hop 512 = ~11 ms/Miss) */
#define PV_TRK_KILL      (PV_TRK_MISS + 8)    /* nach so vielen Hops ohne Match: Track ganz deaktivieren (Amp ist dann ~aus) */

/* NUR so viele Oszillatoren im ISR (die lautesten Tracks). Deckelt die ISR-Last
 * HART: ~PV_OSC_MAX*2 Sinus/Sample. Bei -O0 ist der ISR-Oszillator-Loop ~3x so
 * teuer wie bei -Og -> 20 ist der sichere -O0-Wert; mit -Og geht 32-40. Ueber-
 * laeuft der I2S-Callback (Audio "haengt", wiederholt den letzten Ton), runter. */
#define PV_OSC_MAX        28

/* ---- Oszillator-Bank (Zeitbereich-Synthese, niedrige Latenz) ----
 * Die getrackten Partialtoene laufen als Sinus-Oszillatoren direkt im ISR, ein
 * sin() je Track je Stimme je Sample. Kein Synthese-Fenster, kein OLA, kein Ring
 * -> Latenz = nur Parameter-Alter (Analyse ~1 Hop alt; bei gehaltenen Toenen
 * aendert sich nichts -> ~0). */
#define PV_SIN_N         2048                 /* Sinus-LUT-Groesse (Zweierpotenz). Groesser = weniger Interpolations-Klirren, mehr DTCM. */
#define PV_AMP_SCALE     (4.0f / (float) PV_ANA)   /* Analyse-Magnitude (~A*PV_ANA/4, keulenkorrigiert) -> Oszillator-Amplitude A */
#define PV_OSC_NYQ       3.04f                /* obere Freq-Grenze (rad/Sample); ein hoeher geschobener Partial wird stumm (Alias-Schutz) */
#define PV_AMP_K         0.1f                 /* Ein-Pol-Amplituden-Rampe/Sample Richtung Ziel. 0.1 ~ 1 ms (fast instant, klickfrei dank Phase-0-Seed). 0.02 ~ 5 ms weicher. */

/* ---- Ausgang ---- */
#define PV_OUT_GAIN      1.0f                 /* Master-Gain beider Stimmen */
#define PV_GAIN_DOWN     2.5f                 /* Oktave-runter: laut in den Soft-Clipper rein (tiefe Toene klingen leiser -> Gehoer) */
#define PV_GAIN_UP       4.0f                 /* Oktave-hoch */

/* ---- Per-Partial-EQ ("Formant"-Korrektur) ----
 * Beim Verschieben um 0.5x/2x wandert auch die Klangfarbe (Korpus-/Tonabnehmer-
 * Resonanzen). Da wir jeden Partialton einzeln synthetisieren, ist eine
 * frequenzabhaengige Verstaerkung pro Partialton trivial: eine feste EQ-Kurve je
 * Stimme, ueber log(Frequenz) als LUT interpoliert. Kontrollpunkte {Hz, Gain}
 * unten - nach Gehoer anpassen. Down: Sub raus, Low-Mids rein (Waerme + Lautheit),
 * Hoehen sanft weg. Up: Low-Mids kraeftig rein (die 2x-Verschiebung nimmt die
 * Waerme), Hoehen progressiv zaehmen (kein "Chipmunk"). */
#define PV_EQ            1
#define PV_EQ_N          32                   /* LUT-Stuetzstellen (log-Frequenz) */
#define PV_EQ_FLO_HZ     25.0f
#define PV_EQ_FHI_HZ     12000.0f

/* 1 = exakte libm-atan2f in der Analyse statt der Rajan-Naeherung (Gegentest). */
#define PV_TRIG_EXACT    0

/* ---- Zustand ---- */

/* Hot-Buffer in DTCM (0-Waitstate, nicht am AXI-Bus). .dtcm_bss ist NOLOAD ->
 * pv_init() memset't alles. D-Cache ist an (main.c) -> AXI-SRAM ist auch schnell,
 * aber DTCM hat keine Miss-Latenz und keinen Warm-up. */
#define PV_DTCM __attribute__((section(".dtcm_bss")))

/* PV_ANA 4096 sprengt die DTCM, wenn ALLES rein soll (128 KB). Aufteilung:
 *   DTCM      - FFT-Scratch (strided Butterflies) + die per-Bin-Analyse-Arrays,
 *               auf die Peak-/Track-/Interp-Code wahlfrei zugreift.
 *   PV_BINBUF (AXI, D-Cache) - Fenster + Track-/Kurzlisten-Puffer, die rein
 *               sequenziell gesweept werden. Der D-Cache streamt die problemlos. */
#define PV_BINBUF

static PV_DTCM arm_rfft_fast_instance_f32 pvFftA;   /* Vorwaerts, PV_ANA */

static PV_BINBUF float anaWin[PV_ANA];

static float             pvInRing[PV_IRING];  /* AXI; nur sequenzieller Sweep/Hop + ISR-Writes */
static volatile uint32_t pvW        = 0;      /* geschriebene Eingangssamples (ISR) */
static volatile uint32_t pvHopReady = 0;      /* fertige Hop-Grenzen (ISR) */
static uint32_t          pvHopDone  = 0;      /* vom Task verarbeitet */
static volatile uint8_t  pvSteady   = 0;      /* Task hat den Startup-Burst abgearbeitet (pvHopDone == pvHopReady). Erst dann synthetisiert der ISR -> keine Burst-Artefakte. */

/* Diagnose (Debugger auslesen). Billig, im Task aktualisiert - kann drin bleiben. */
volatile uint32_t pvMaxLag    = 0;           /* max. (pvHopReady - pvHopDone) - > 1 = Task haengt hinterher */
volatile uint32_t pvHopCyc    = 0;           /* Zyklen fuer den letzten Hop (Budget = PV_HOP*480e6/SAMPLERATE) */
volatile uint32_t pvHopCycMax = 0;

#define PV_CYC()  (DWT->CYCCNT)

/* FFT-Ein/Ausgabe: DTCM (die strided Butterfly-Zugriffe profitieren am meisten). */
static PV_DTCM float   pvFrame[PV_ANA];       /* Vorwaerts-FFT ein (gefensterter Frame) */
static PV_DTCM float   pvSpec[PV_ANA];        /* Vorwaerts-FFT aus (gepackt) */

/* Analyse-per-Bin-Arrays (PV_ANA_BINS): wahlfreier Zugriff im Peak-/Track-Code -> DTCM. */
static PV_DTCM  float   pvMag[PV_ANA_BINS];
static PV_DTCM  float   pvPhase[PV_ANA_BINS];
static PV_DTCM  float   pvPrevPhase[PV_ANA_BINS];
static PV_DTCM  float   pvFreq[PV_ANA_BINS];  /* Momentanfrequenz je Analyse-Bin (rad/Sample) */
static PV_BINBUF uint8_t pvBinPeak[PV_ANA_BINS];

/* Ein verfolgter Partialton. */
typedef struct {
	float   freq;      /* letzte Eingangsfrequenz (rad/Sample) - Matching-Schluessel */
	float   amp;       /* Partial-Amplitude (Analyse-Magnitude, keulenkorrigiert ~ A*PV_ANA/4) */
	/* --- Oszillator-Bank, je Stimme (Zeitbereich) --- */
	float   oPhDn, oPhUp;   /* laufende Oszillator-Phase [0, 2pi) */
	float   oFrDn, oFrUp;   /* Phaseninkrement/Sample = freq*ratio (0 = ausserhalb Nyquist -> stumm) */
	float   oAmDn, oAmUp;   /* aktuelle Amplitude (Ausgangsskala), je Hop Richtung Ziel gerampt */
	float   oTgDn, oTgUp;   /* Ziel-Amplitude */
	uint8_t active;
	uint8_t miss;      /* Frames seit letztem Match */
} PvTrack;
static PV_BINBUF PvTrack pvTrk[PV_MAX_TRK];
static PV_BINBUF float   pvPkFreq[PV_MAX_TRK];   /* Peak-Liste des aktuellen Hops */
static PV_BINBUF float   pvPkAmp[PV_MAX_TRK];
static int              pvPkN;

/* Sinus-LUT [0, 2pi], eine Extra-Zelle fuer die lineare Interpolation.
 * always_inline: bei -O0 wird `static inline` sonst NICHT geinlint -> ein echter
 * bl-Call je Track je Sample im ISR -> ISR-Ueberlauf. */
static PV_DTCM float pvSin[PV_SIN_N + 1];
__attribute__((always_inline)) static inline float pv_sin_lut(float ph) {   /* ph normal in [0, 2pi) */
	float f = ph * ((float) PV_SIN_N / PV_TWO_PI);
	int   i = (int) f;
	if (i < 0) i = 0; else if (i > PV_SIN_N - 1) i = PV_SIN_N - 1;   /* harte OOB-Absicherung */
	float t = f - (float) i;
	return pvSin[i] + t * (pvSin[i + 1] - pvSin[i]);
}

/* Soft-Clipper (tanh-Pade): unity-Slope bei 0, asymptotisch +-1, weiches Knie ->
 * die Oktave-runter darf laut reinfahren (Peaks der phasengleich geborenen
 * Partiale) ohne hartes Clipping; ergibt dabei etwas gitarren-typische Saettigung.
 * Je Sample je Stimme im ISR. */
__attribute__((always_inline)) static inline float pv_softclip(float x) {
	if (x >  3.0f) return  1.0f;
	if (x < -3.0f) return -1.0f;
	float x2 = x * x;
	return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

#if PV_EQ
/* Per-Partial-EQ-LUTs (Gain ueber log-Frequenz, rad/Sample). In pv_init aus den
 * Kontrollpunkten gebaut. Anwendung im Task (1x je Track je Hop) -> ein logf/Track
 * ist billig genug. */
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

/* Keulen-Amp-Korrektur der Peak-Liste: parabolische Naeherung von |H(d)| des
 * Hann-Fensters fuer |d| <= 0.5 (d = sub-bin-Offset des Peaks). */
static inline float pv_hann_lobe(float x) {
	x = fabsf(x);
	return (x <= 0.5f) ? (1.0f - 0.72f * x * x) : 0.68f;   /* H(0.5) ~ 0.68 */
}

static float pvGainDn, pvGainUp;              /* PV_OUT_GAIN * PV_GAIN_{DOWN,UP} */
volatile uint32_t pvTrkActive = 0;            /* Diagnose: aktive Tracks (im Task aktualisiert) */

/* Kurzliste der Track-Indizes, die der ISR synthetisiert (die PV_OSC_MAX lautesten).
 * Vom Task je Hop gefuellt -> ISR-Last hart auf PV_OSC_MAX*2 Sinus/Sample gedeckelt. */
static PV_BINBUF uint8_t  pvOscList[PV_OSC_MAX];
static volatile uint8_t   pvOscN = 0;
static uint8_t            pvOscMember[PV_MAX_TRK];   /* task-only: war Track letzten Hop in der Liste? (Hysterese) */
static uint32_t           pvTrkHop[PV_MAX_TRK];      /* task-only: Hop-Nr., in der die Phase des Tracks zuletzt aktuell war */
volatile uint32_t         pvOscDrop = 0;             /* Diagnose: wie oft ein Track aus der Liste gefallen ist (Churn -> Buzz) */

static StaticTask_t pvTaskTCB;
static PV_BINBUF StackType_t pvTaskStack[1536];  /* 6 KB; D-Cache-AXI */
static TaskHandle_t pvTaskHandle;
static BaseType_t   pvWoken;                  /* nur ISR-Kontext - kein volatile (wie wsWoken) */

static void pv_process_hop(uint32_t endSample);
static void StartPvTask(void *argument);

/* ---- Trig ---- newlib-nano atan2f geht ueber den double-Pfad und ist ~10x zu
 * langsam fuer den Hop-Takt, daher die Rajan-Naeherung. PV_TRIG_EXACT schaltet
 * zum Gegentest auf die exakte libm-atan2f. */

#if PV_TRIG_EXACT

static inline float pv_atan2f(float y, float x) { return atan2f(y, x); }

#else

/* atan2-Naeherung (Rajan), max. Fehler ~0.0015 rad. z = ay/ax bzw. ax/ay, Nenner
 * garantiert nicht null. */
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

	/* .dtcm_bss ist NOLOAD -> vom Startup NICHT genullt. Hier alles nullen,
	 * BEVOR die FFT-Init in pvFftA schreibt. */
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
		/* Kontrollpunkte {Hz, Gain} - nach Gehoer anpassen. */
		static const float cpDn[][2] = {
			{30, 0.35f}, {55, 0.75f}, {90, 1.05f}, {160, 1.30f}, {320, 1.35f},
			{600, 1.15f}, {1200, 1.0f}, {2500, 0.8f}, {5000, 0.55f}, {10000, 0.4f}
		};
		static const float cpUp[][2] = {
			{80, 1.5f}, {150, 1.35f}, {300, 1.15f}, {600, 1.0f}, {1200, 0.95f},
			{2400, 0.8f}, {4000, 0.62f}, {7000, 0.5f}, {11000, 0.42f}
		};
		const float rad = PV_TWO_PI / sampleRate;                 /* Hz -> rad/Sample */
		pvEqLo    = log2f(PV_EQ_FLO_HZ * rad);
		pvEqRange = log2f(PV_EQ_FHI_HZ / PV_EQ_FLO_HZ);
		for (int i = 0; i < PV_EQ_N; i++) {
			float lf = pvEqLo + pvEqRange * ((float) i / (float) (PV_EQ_N - 1));   /* log2(frad) */
			float hz = exp2f(lf) / rad;
			/* linear ueber log-Hz zwischen den Kontrollpunkten */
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

	/* Laengen-spezifischer Init (nicht das generische arm_rfft_fast_init_f32,
	 * das ALLE Twiddle-Tabellen 32..4096 ins .rodata zieht, ~+28 KB Flash). */
#if   PV_ANA == 1024
	arm_rfft_1024_fast_init_f32(&pvFftA);
#elif PV_ANA == 2048
	arm_rfft_2048_fast_init_f32(&pvFftA);
#elif PV_ANA == 4096
	arm_rfft_4096_fast_init_f32(&pvFftA);
#else
#error "PV_ANA: nur 1024 / 2048 / 4096"
#endif

	for (int i = 0; i < PV_ANA; i++)
		anaWin[i] = 0.5f * (1.0f - cosf(PV_TWO_PI * (float) i / (float) PV_ANA));   /* periodischer Hann */

	pvW = 0; pvHopReady = 0; pvHopDone = 0; pvSteady = 0;

	pvGainDn = PV_OUT_GAIN * PV_GAIN_DOWN;
	pvGainUp = PV_OUT_GAIN * PV_GAIN_UP;
}

void pv_start_task(void) {
	pvTaskHandle = xTaskCreateStatic(StartPvTask, "pvTask", (uint32_t) (sizeof pvTaskStack / sizeof pvTaskStack[0]),
	                                 NULL, 16 /* ~ osPriorityBelowNormal */, pvTaskStack, &pvTaskTCB);
}

/* ---- ISR-Seite ---- */

void pv_write(float in) {
	pvInRing[pvW & (PV_IRING - 1)] = in;
	pvW++;
	if ((pvW & (PV_HOP - 1)) == 0) {          /* Hop-Grenze */
		__DMB();                              /* Ring-Write sichtbar, BEVOR pvHopReady steigt (Release) */
		pvHopReady++;
		if (pvTaskHandle) vTaskNotifyGiveFromISR(pvTaskHandle, &pvWoken);
	}
}

/* Eine Oszillator-Bank-Stimme: je aktivem Track Amplitude Richtung Ziel glaetten
 * (Ein-Pol), Phase inkrementieren + auf [0,2pi) wrappen, sin() aufsummieren.
 * Genau 1x pro Sample aufrufen. `dn` waehlt die Down- (1) oder Up- (0) Register. */
static inline float pv_osc_tick(int dn) {
	if (!pvSteady) return 0.0f;
	uint32_t n = pvOscN;
	__DMB();                          /* pvOscList + Track-Felder sichtbar, NACHDEM pvOscN gelesen (Acquire) */
	float sum = 0.0f;
	for (uint32_t i = 0; i < n; i++) {
		int t = pvOscList[i];
		if (!pvTrk[t].active) continue;                   /* veralteter Listen-Eintrag */
		float fr = dn ? pvTrk[t].oFrDn : pvTrk[t].oFrUp;
		float am = dn ? pvTrk[t].oAmDn : pvTrk[t].oAmUp;
		if (fr <= 0.0f && am <= 1e-7f) continue;          /* fuer diese Stimme stumm */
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

/* ---- Task-Seite ---- */

static void StartPvTask(void *argument) {
	(void) argument;
#if (__FPU_PRESENT == 1)
	__set_FPSCR(__get_FPSCR() | (3UL << 24));      /* Flush-to-Zero + Default-NaN */
#endif
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;   /* DWT-Zyklenzaehler an (Profiling) */
	DWT->CYCCNT = 0;
	DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
	for (;;) {
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
		while (pvHopDone != pvHopReady) {
			uint32_t lag = pvHopReady - pvHopDone;   /* VOR jedem Hop messen -> faengt Burst-Rueckstand */
			if (lag > pvMaxLag) pvMaxLag = lag;
			pvHopDone++;
			pv_process_hop(pvHopDone * PV_HOP);
		}
		pvSteady = 1;                                /* Backlog leer -> ab jetzt synthetisiert der ISR */
	}
}

static void pv_process_hop(uint32_t endSample) {
	uint32_t start = endSample - PV_ANA;
	uint32_t t0 = PV_CYC();
	__DMB();                          /* pvHopReady gelesen -> erst dann pvInRing (Acquire) */

	/* --- Analyse (einmal, PV_ANA lang, komplett aus der Vergangenheit) --- */
	for (int i = 0; i < PV_ANA; i++)
		pvFrame[i] = pvInRing[(start + (uint32_t) i) & (PV_IRING - 1)] * anaWin[i];

	arm_rfft_fast_f32(&pvFftA, pvFrame, pvSpec, 0);   /* pvFrame wird zerstoert */

	/* DC (Bin 0) und Nyquist (Bin PV_ANA_BINS-1) werden im Ausgang genullt
	 * (musikalisch bedeutungslos bei Gitarre, spart die Sonderbehandlung
	 * der rein reellen Bins). */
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

	pvFreq[0] = pvFreq[PV_ANA_BINS-1] = 0.0f;
	for (int k = 1; k < PV_ANA_BINS - 1; k++) {
		float dphi = pvPhase[k] - pvPrevPhase[k] - (float) k * PV_EXP_ADV;
		dphi -= PV_TWO_PI * floorf(dphi / PV_TWO_PI + 0.5f);          /* auf -pi .. pi wrappen */
		pvFreq[k] = ((float) k * PV_TWO_PI / (float) PV_ANA) + dphi / (float) PV_HOP;
		pvPrevPhase[k] = pvPhase[k];
	}

	/* Peaks: lokales Maximum ueber +/-2 Bins, ueber relativer Schwelle */
	float floorMag = maxMag * PV_PEAK_FLOOR_REL;
	memset(pvBinPeak, 0, sizeof pvBinPeak);
	for (int k = 2; k < PV_ANA_BINS - 2; k++) {
		float m = pvMag[k];
		if (m > floorMag && m > pvMag[k-1] && m >= pvMag[k+1]
		                 && m > pvMag[k-2] && m >= pvMag[k+2])
			pvBinPeak[k] = 1;
	}

	/* --- Peak-Liste (parabolisch verfeinerte Frequenz + Amplitude) --- */
	pvPkN = 0;
	for (int k = 2; k < PV_ANA_BINS - 2 && pvPkN < PV_MAX_TRK; k++) {
		if (!pvBinPeak[k]) continue;
		float dm = pvMag[k-1] - 2.0f * pvMag[k] + pvMag[k+1];
		float d  = (dm < -1e-12f) ? 0.5f * (pvMag[k-1] - pvMag[k+1]) / dm : 0.0f;
		if (d < -0.5f) d = -0.5f; else if (d > 0.5f) d = 0.5f;
		float h = pv_hann_lobe(d); if (h < 0.3f) h = 0.3f;
		pvPkFreq[pvPkN] = pvFreq[k];          /* PV-Momentanfrequenz: sub-bin-genau */
		pvPkAmp[pvPkN]  = pvMag[k] / h;       /* echte Partial-Amplitude (~A*PV_ANA/4) */
		pvPkN++;
	}

	/* --- Matching: jeder Peak an die naechste aktive Spur (per Frequenz) --- */
	const float trkTol = PV_TRK_TOL_BINS * (PV_TWO_PI / (float) PV_ANA);
	uint8_t pkUsed[PV_MAX_TRK] = {0};
	for (int t = 0; t < PV_MAX_TRK; t++) if (pvTrk[t].active) pvTrk[t].miss++;
	for (int pk = 0; pk < pvPkN; pk++) {
		float f = pvPkFreq[pk];
		int   best = -1;
		float bd = trkTol;
		for (int t = 0; t < PV_MAX_TRK; t++) {
			if (!pvTrk[t].active || pkUsed[t]) continue;
			float dd = fabsf(pvTrk[t].freq - f);
			if (dd < bd) { bd = dd; best = t; }
		}
		if (best < 0) {                       /* neue Spur */
			for (int t = 0; t < PV_MAX_TRK; t++) if (!pvTrk[t].active) { best = t; break; }
			if (best < 0) continue;           /* voll -> Peak faellt weg */
			/* Amplitude bei 0 (Rampe blendet ein), Phase = 0: der Sinus startet
			 * exakt am Nulldurchgang -> KEIN Klick, egal wie schnell PV_AMP_K.
			 * Alle gleichzeitig geborenen Partiale bei Phase 0 = ein scharfer
			 * Impuls bei t=0, der auseinanderlaeuft -> pluck-artiger Anschlag. */
			pvTrk[best].oPhDn = pvTrk[best].oPhUp = 0.0f;
			pvTrk[best].oAmDn = pvTrk[best].oAmUp = 0.0f;
			pvTrk[best].oTgDn = pvTrk[best].oTgUp = 0.0f;
			pvTrk[best].oFrDn = pvTrk[best].oFrUp = 0.0f;
			pvOscMember[best] = 0;
			pvTrkHop[best]    = pvHopDone;     /* frisch -> kein Phasen-Nachhol beim Listen-Eintritt */
			__DMB();                          /* Phase/Amp sichtbar, BEVOR der ISR die Spur sieht */
			pvTrk[best].active = 1;
		}
		pvTrk[best].freq = f;
		pvTrk[best].amp  = pvPkAmp[pk];
		pvTrk[best].miss = 0;
		pkUsed[best] = 1;
	}

	/* --- Oszillator-Ziele setzen / tote Spuren ausblenden. Nur der Task schreibt
	 * oFrDn/oFrUp, oTgDn/oTgUp und active; der ISR besitzt oPh/oAm. --- */
	uint32_t nAct = 0;
	for (int t = 0; t < PV_MAX_TRK; t++) {
		if (!pvTrk[t].active) continue;
		if (pvTrk[t].miss > PV_TRK_MISS) {          /* kein Match mehr -> Ziel 0 (ISR rampt aus) */
			pvTrk[t].oTgDn = pvTrk[t].oTgUp = 0.0f;
			if (pvTrk[t].miss >= PV_TRK_KILL) pvTrk[t].active = 0;   /* Ein-Pol ist dann ~aus */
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

	/* --- Kurzliste fuer den ISR: die PV_OSC_MAX Tracks mit der groessten
	 * "Hoerbarkeit" score = max(oTg*, oAm*). Mit HYSTERESE (Listen-Mitglieder vom
	 * letzten Hop kriegen einen Score-Bonus) -> die Mitgliedschaft flackert nicht
	 * hop-zu-hop -> keine Klick-/Buzz-Artefakte durch staendiges Ein/Aus. Faellt
	 * ein Track doch raus, friert der ISR seine Phase ein; kommt er zurueck, holt
	 * der Task die verpasste Phase nach (sonst Phasensprung = Klick). --- */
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
			if (s <= 1e-7f) continue;                 /* voellig still */
			float sSel = pvOscMember[t] ? s * 1.6f : s;   /* Hysterese-Bonus fuer bisherige Mitglieder */
			if (n < PV_OSC_MAX) {
				lTrk[n] = (uint8_t) t; lScore[n] = sSel; n++;
			} else {
				int mi = 0;
				for (int j = 1; j < PV_OSC_MAX; j++) if (lScore[j] < lScore[mi]) mi = j;
				if (sSel > lScore[mi]) { lTrk[mi] = (uint8_t) t; lScore[mi] = sSel; }
			}
		}
		/* neue Mitgliedschaft bestimmen + Phase der Neu-Eintretenden nachholen */
		uint8_t nowIn[PV_MAX_TRK];
		memset(nowIn, 0, sizeof nowIn);
		for (int i = 0; i < n; i++) nowIn[lTrk[i]] = 1;
		for (int t = 0; t < PV_MAX_TRK; t++) {
			if (!pvTrk[t].active) { pvOscMember[t] = 0; continue; }
			if (nowIn[t] && !pvOscMember[t]) {
				uint32_t gap = pvHopDone - pvTrkHop[t];
				if (gap > 1 && gap < 4096) {           /* war >=1 Hop draussen -> Phase weiterdrehen */
					float g = (float) gap * (float) PV_HOP;
					float pd = pvTrk[t].oPhDn + pvTrk[t].oFrDn * g;
					float pu = pvTrk[t].oPhUp + pvTrk[t].oFrUp * g;
					pvTrk[t].oPhDn = pd - PV_TWO_PI * floorf(pd * (1.0f / PV_TWO_PI));
					pvTrk[t].oPhUp = pu - PV_TWO_PI * floorf(pu * (1.0f / PV_TWO_PI));
				}
			}
			if (!nowIn[t] && pvOscMember[t]) pvOscDrop++;
			if (nowIn[t]) pvTrkHop[t] = pvHopDone;      /* Phase gilt als aktuell fuer diesen Hop */
			pvOscMember[t] = nowIn[t];
		}
		memcpy((void *) pvOscList, lTrk, (size_t) n);
		__DMB();                                        /* Liste sichtbar, BEVOR pvOscN steigt */
		pvOscN = (uint8_t) n;
	}

	uint32_t hc = PV_CYC() - t0;
	pvHopCyc = hc;
	if (hc > pvHopCycMax) pvHopCycMax = hc;
}

#endif /* PITCH_ENGINE == PITCH_ENGINE_PV */
