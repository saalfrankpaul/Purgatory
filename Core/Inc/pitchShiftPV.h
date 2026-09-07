/*
 * pitchShiftPV.h
 *
 *  Phasengelockter Phasenvocoder-Oktaver fuer Purgatory - Alternative zur
 *  Granular-/WSOLA-Engine. Auswahl per PITCH_ENGINE (main.h).
 *
 *  ISR-Seite (aus processData): pv_write() je Eingangssample, pv_read_down()/
 *  pv_read_up() je Ausgangssample. Die FFT-Arbeit laeuft im pvTask, den
 *  pv_start_task() anlegt und pv_write() je Hop anstoesst.
 */

#ifndef PITCHSHIFTPV_H
#define PITCHSHIFTPV_H

#include <stdint.h>

void  pv_init(float sampleRate);
void  pv_start_task(void);

void  pv_write(float in);        /* ISR: ein Eingangssample einspeisen */
float pv_read_down(void);        /* ISR: ein Oktave-runter-Ausgangssample */
float pv_read_up(void);          /* ISR: ein Oktave-hoch-Ausgangssample */

#include "FreeRTOS.h"
BaseType_t pv_woken_take(void);  /* ISR: gesammeltes xHigherPriorityTaskWoken holen + loeschen */

#endif /* PITCHSHIFTPV_H */
