/*
 * pitchShiftSTFT.h
 *
 *   Purgatory up voice (octave up): STFT phase vocoder at fs/4 with identity
 *   phase locking, peak phase bias correction and two-speed synthesis. The down
 *   voice is pitchShiftPV.c.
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
