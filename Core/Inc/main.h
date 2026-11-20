/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void processData(void);       /* audio processing, called from the I2S DMA callbacks */
void audioEngineInit(void);   /* one-time pitch-engine init, before osKernelStart */
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define dryBlue_Pin GPIO_PIN_0
#define dryBlue_GPIO_Port GPIOC
#define dryRed_Pin GPIO_PIN_1
#define dryRed_GPIO_Port GPIOC
#define upRed_Pin GPIO_PIN_4
#define upRed_GPIO_Port GPIOA
#define upBlue_Pin GPIO_PIN_5
#define upBlue_GPIO_Port GPIOA
#define upGreen_Pin GPIO_PIN_6
#define upGreen_GPIO_Port GPIOA
#define dryGreen_Pin GPIO_PIN_7
#define dryGreen_GPIO_Port GPIOA
#define downRed_Pin GPIO_PIN_4
#define downRed_GPIO_Port GPIOC
#define downBlue_Pin GPIO_PIN_5
#define downBlue_GPIO_Port GPIOC
#define downGreen_Pin GPIO_PIN_0
#define downGreen_GPIO_Port GPIOB
#define Codec_RST_Pin GPIO_PIN_14
#define Codec_RST_GPIO_Port GPIOB
#define SW_2_Pin GPIO_PIN_0
#define SW_2_GPIO_Port GPIOD
#define SW_1_Pin GPIO_PIN_1
#define SW_1_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* Pitch engine selection (compile-time). GRANULAR = 2-head granular / WSOLA,
 * PV = phase vocoder with oscillator bank (pitchShiftPV.c), HYBRID = STFT
 * phase vocoder up voice (pitchShiftSTFT.c: natural, stable on chords) + PV
 * down voice. */
#define PITCH_ENGINE_GRANULAR 0
#define PITCH_ENGINE_PV       1
#define PITCH_ENGINE_HYBRID   2
#define PITCH_ENGINE          PITCH_ENGINE_HYBRID

/* Which engine renders which voice */
#define PE_GRAIN_DOWN  (PITCH_ENGINE == PITCH_ENGINE_GRANULAR)
#define PE_GRAIN_UP    (PITCH_ENGINE == PITCH_ENGINE_GRANULAR)
#define PE_STFT_UP     (PITCH_ENGINE == PITCH_ENGINE_HYBRID)
#define PE_PV          (PITCH_ENGINE == PITCH_ENGINE_PV || PITCH_ENGINE == PITCH_ENGINE_HYBRID)
#define PE_PV_UP       (PITCH_ENGINE == PITCH_ENGINE_PV)

#define PITCH_RATIO_DOWN   0.5f           /* one octave down */
#define PITCH_RATIO_UP     2.0f           /* one octave up   */

/* Makeup gain on the wet voices only (not dry), per voice. Granular voices come
 * out window-attenuated (~0.5-0.7x) -> 2x. The phase vocoder scales its
 * oscillators to unity itself and has its own per-voice gain + soft clipper -> 1x;
 * in the hybrid 2x as well (H1 reamp: PV down ~5 dB under the granular up voice,
 * "way too quiet"). Applied after the PV soft clipper -> level, not drive. */
#define PITCH_MAKEUP_DOWN  ((PE_GRAIN_DOWN || PITCH_ENGINE == PITCH_ENGINE_HYBRID) ? 2.0f : 1.0f)
/* STFT up voice comes out at ~input level (after its HP / LP / band limit);
 * 2x (+6 dB) set by ear on hardware -> F_UP reamp: up ~+1..2.5 dB over the
 * loopback, down ~+1..3 dB. */
#define PITCH_MAKEUP_UP    (PE_GRAIN_UP ? 2.0f : (PE_STFT_UP ? 2.0f : 1.0f))

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
