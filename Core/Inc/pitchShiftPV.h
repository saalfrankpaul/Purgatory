/*
 * pitchShiftPV.h
 *
 *   Phase-vocoder octaver for Purgatory - alternative to the granular / WSOLA
 *   engine, selected by PITCH_ENGINE (main.h).
 *
 *   ISR side (from processData): pv_write() per input sample, then one
 *   pv_render() per I2S block for both voices. The FFT work runs in pvTask, which
 *   pv_start_task() creates and pv_write() wakes once per hop.
 */

#ifndef PITCHSHIFTPV_H
#define PITCHSHIFTPV_H

#include <stdint.h>

void  pv_init(float sampleRate);
void  pv_start_task(void);

void  pv_write(float in);        /* ISR: feed one input sample */
void  pv_render(float *dn, float *up, int ns);   /* ISR: ns (<= 16) samples of the down / up voice */
void  pv_isr_cycles(uint32_t c); /* ISR: report the cycles one I2S callback took (pvDiag.isrLast / isrMax) */
void  pv_io_peaks(float inPk, float outPk, uint32_t adcClips, float limGain);   /* ISR: the block's levels (pvDiag.inPeak / outPeak / adcClips / limGain) */

#include "FreeRTOS.h"
BaseType_t pv_woken_take(void);  /* ISR: take + clear the accumulated xHigherPriorityTaskWoken */

#endif /* PITCHSHIFTPV_H */
