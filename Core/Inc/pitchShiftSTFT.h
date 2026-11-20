/*
 * pitchShiftSTFT.h
 *
 *   STFT phase-vocoder octave up for Purgatory (PITCH_ENGINE_HYBRID: up voice;
 *   the down voice stays on pitchShiftPV.c).
 *
 *   ISR side (from processData): stft_process() per input sample returns the
 *   up-voice sample. The FFT work runs in stftTask, which stft_start_task()
 *   creates and stft_process() wakes once per hop.
 */

#ifndef PITCHSHIFTSTFT_H
#define PITCHSHIFTSTFT_H

#include <stdint.h>
#include "FreeRTOS.h"

void       stft_init(float sampleRate);
void       stft_start_task(void);
float      stft_process(float in);   /* ISR: feed one input sample, get one up-voice sample */
BaseType_t stft_woken_take(void);    /* ISR: take + clear the accumulated xHigherPriorityTaskWoken */

#endif /* PITCHSHIFTSTFT_H */
