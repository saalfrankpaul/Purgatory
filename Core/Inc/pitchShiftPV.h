/*
 * pitchShiftPV.h
 *
 *   Phase-vocoder octaver for Purgatory - alternative to the granular / WSOLA
 *   engine, selected by PITCH_ENGINE (main.h).
 *
 *   ISR side (from processData): pv_write() per input sample, pv_read_down() /
 *   pv_read_up() per output sample. The FFT work runs in pvTask, which
 *   pv_start_task() creates and pv_write() wakes once per hop.
 */

#ifndef PITCHSHIFTPV_H
#define PITCHSHIFTPV_H

#include <stdint.h>

void  pv_init(float sampleRate);
void  pv_start_task(void);

void  pv_write(float in);        /* ISR: feed one input sample */
float pv_read_down(void);        /* ISR: one octave-down output sample */
float pv_read_up(void);          /* ISR: one octave-up output sample */

#include "FreeRTOS.h"
BaseType_t pv_woken_take(void);  /* ISR: take + clear the accumulated xHigherPriorityTaskWoken */

#endif /* PITCHSHIFTPV_H */
