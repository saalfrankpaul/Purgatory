/*
 * pitchShiftPV.h
 *
 *   Purgatory down voice (octave down): phase-vocoder analysis + oscillator bank.
 *   The up voice is pitchShiftSTFT.c.
 *
 *   ISR side (from processData): pv_write() per input sample, then one
 *   pv_render() per I2S block. The FFT work runs in pvTask, which
 *   pv_start_task() creates and pv_write() wakes once per hop.
 */

#ifndef PITCHSHIFTPV_H
#define PITCHSHIFTPV_H

#include <stdint.h>

void  pv_init(float sampleRate);
void  pv_start_task(void);

void  pv_write(float in);        /* ISR: feed one input sample */
void  pv_render(float *dn, int ns);   /* ISR: ns (<= 16) samples of the down voice */
void  pv_isr_cycles(uint32_t c); /* ISR: report the cycles one I2S callback took (pvDiag.isrLast / isrMax) */
void  pv_io_peaks(float inPk, float outPk, uint32_t adcClips, float limGain);   /* ISR: the block's levels (pvDiag.inPeak / outPeak / adcClips / limGain) */

#include "FreeRTOS.h"
BaseType_t pv_woken_take(void);  /* ISR: take + clear the accumulated xHigherPriorityTaskWoken */

#endif /* PITCHSHIFTPV_H */
