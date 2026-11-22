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
#include "arm_math.h"          /* M_PI / sinf / cosf */
#include "FreeRTOS.h"
#include "task.h"
#include "pitchShiftPV.h"     /* down voice: phase vocoder + oscillator bank */
#include "pitchShiftSTFT.h"   /* up voice: STFT phase vocoder */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ============================================================================
 * Purgatory - polyphonic octaver pedal (STFT up voice + phase-vocoder down voice)
 *
 *   up voice   pitchShiftSTFT.c: STFT phase vocoder at fs/4, identity phase
 *              locking, peak phase bias correction, two-speed synthesis
 *   down voice pitchShiftPV.c:   analysis in pvTask, oscillator bank in the ISR
 *
 * Mix in the I2S ISR:  out = dry*2*leftIn + down*downOut*PITCH_MAKEUP_DOWN + up*upOut*PITCH_MAKEUP_UP
 *   makeup applies to the wet voices only; the three levels ramp per sample ->
 *   smooth preset changes. I/D caches are on; the DMA buffers sit in an MPU
 *   non-cacheable region. Design: README.md and docs/ARCHITECTURE.md.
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

	pv_init((float) SAMPLERATE);
	stft_init((float) SAMPLERATE);

	/* dataReadyFlag is set in StartDefaultTask (only after osKernelStart) */
}


/* ============================================================================
 * I2S DMA ISR: sample-by-sample mix of dry + both octave voices (up voice from
 * pitchShiftSTFT.c, down voice from pitchShiftPV.c).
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
	const uint32_t isrC0 = DWT->CYCCNT;   /* callback cost probe (pvDiag.isrLast / isrMax) */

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

	wsWoken = pdFALSE;

	/* Feed the whole input block first, then render both voices for the block in
	 * one pass (each oscillator's state is touched once per callback, not once
	 * per sample). Same result: the oscillators don't depend on this block's
	 * input. */
	enum { NS = BUFFER_SIZE / 4 };                      /* left samples per callback */
	float pvIn[NS], pvDn[NS];
	float stUp[NS];                                     /* STFT up voice */
	for (int j = 0; j < NS; j++) {
		pvIn[j] = inputSample(inBufPtr[2 * j]);
		pv_write(pvIn[j]);
		stUp[j] = stft_process(pvIn[j]);
	}
	pv_render(pvDn, NS);
	float inPk = 0.0f, outPk = 0.0f;                    /* level meters (pvDiag.inPeak / outPeak) */
#if OUT_LIMITER
	static float limG = 1.0f;                           /* current limiter gain */
	float limMin = 1.0f;
#endif

	for (uint16_t n = 0; n < (BUFFER_SIZE / 2) - 1; n += 2) {
		float leftIn  = pvIn[n / 2];
		float downOut = pvDn[n / 2];
		float upOut   = stUp[n / 2];

		/* NaN/Inf-safe: otherwise a single outlier poisons the dry signal too
		 * via (NaN * 0) (a level at 0 does not protect against NaN). */
		downOut = (downOut > -4.0f && downOut < 4.0f) ? downOut : 0.0f;
		upOut   = (upOut   > -4.0f && upOut   < 4.0f) ? upOut   : 0.0f;

		/* Preset / pot ramp */
		dryS  += (dryT  - dryS)  * presetRampK;
		downS += (downT - downS) * presetRampK;
		upS   += (upT   - upS)   * presetRampK;

		/* Dry passes at unity (level pot = level, max = 0 dB); the makeup
		 * (PITCH_MAKEUP_DOWN / UP, main.h) applies to the wet voices ONLY. */
		float leftOut = leftIn * 2.0f * dryS
		              + downOut * downS * PITCH_MAKEUP_DOWN + upOut * upS * PITCH_MAKEUP_UP;
		if (fabsf(leftIn)  > inPk)  inPk  = fabsf(leftIn);
		if (fabsf(leftOut) > outPk) outPk = fabsf(leftOut);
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

	if (pv_woken_take()) wsWoken = pdTRUE;    /* keep a wake-up of another task from this block */
	if (stft_woken_take()) wsWoken = pdTRUE;
#if OUT_LIMITER
	pv_io_peaks(inPk, outPk, adcClipCnt, limMin);
#else
	pv_io_peaks(inPk, outPk, adcClipCnt, 1.0f);
#endif
	adcClipCnt = 0;
	pv_isr_cycles(DWT->CYCCNT - isrC0);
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
  pv_start_task();
  stft_start_task();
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
     * (processData), pvTask (down-voice analysis), stftTask (up-voice frames)
     * and defaultTask (pots). */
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
