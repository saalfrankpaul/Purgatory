# Purgatory

Firmware for a **polyphonic octave / pitch-shifter guitar pedal** on an STM32H750VB.
It generates a **one-octave-down** and a **one-octave-up** voice from the dry
input in real time and mixes all three under foot-switch-selectable presets.

Two pitch-shift engines, picked at build time by `PITCH_ENGINE` in
[`Core/Inc/main.h`](Core/Inc/main.h):

* **`PITCH_ENGINE_GRANULAR`** — a granular / delay-line engine with WSOLA grain
  alignment, no FFT. Lower latency (~20 ms), clean on single notes, residual
  warble on chords (one time-shift can't align inharmonic notes).
* **`PITCH_ENGINE_PV`** — **FFT analysis + per-partial tracking + a time-domain
  oscillator bank** ([`Core/Src/pitchShiftPV.c`](Core/Src/pitchShiftPV.c)), the
  current default, built to handle chords. A 4096-pt analysis FFT (all past
  samples → no output delay) tracks partials by frequency; a second, long
  analysis splits close note pairs the 4096 window can't resolve; each partial is
  resynthesised as a sine **in the I2S ISR**. Per-partial EQ restores the timbre
  the octave shift drags off.

Earlier phase-vocoder attempts (large-FFT peak-shift; then a split analysis/
synthesis STFT with overlap-add; then an oscillator bank *plus* a low-mixed STFT
residual layer) were removed — windowed OLA floored latency around 35–40 ms and
the residual trailed the oscillators audibly. The engine now keeps only the
analysis and resynthesises purely with oscillators.

Full runtime model, DSP derivations and concurrency analysis:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBTx, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, 48 kHz / 16-bit, config over I2C4. STM32 is I2S master; **MCK (PC6) needs `GPIO_SPEED_FREQ_VERY_HIGH`** — the CubeMX `LOW` default slews the ~12 MHz master clock badly and the codec produces idle tones (fixed in `HAL_I2S_MspInit`). |
| Controls | 9 potentiometers on ADC1 (circular DMA, TIM3-triggered), 2 foot-switches `SW_1` / `SW_2` on GPIOD |
| Caches | **I-cache + D-cache on**; the ~200 bytes of DMA buffers live in an MPU-carved non-cacheable region (`.dma_buffer`) so there's no cache maintenance. The phase vocoder's FFT scratch stays in **DTCM** (0-wait-state, no miss latency). |
| Channels | left channel processed, right channel muted |

The 9 pots map to 3 presets × `{ up, down, dry }` gain (index order matches the
pot wiring):

| Foot-switch state | Preset | Pot indices (`controlData[]`) |
|---|---|---|
| neither | Red | up 0, down 1, dry 2 |
| `SW_1` | Blue | up 3, down 4, dry 5 |
| `SW_2` | Green | up 6, down 7, dry 8 |

---

## How it works

The granular engine lives in [`Core/Src/main.c`](Core/Src/main.c) (`USER CODE`
sections); the phase vocoder is [`Core/Src/pitchShiftPV.c`](Core/Src/pitchShiftPV.c).
`main.c`'s ISR and mix are shared; `#if PITCH_ENGINE` swaps which engine feeds
`downOut` / `upOut`.

`leftIn` first passes a 2nd-order Butterworth **high-pass** (`INPUT_HP_HZ`, 30 Hz)
— DC / subsonic rumble / handling thump removed before it reaches either engine
*and* the dry, so the pitch tracker can't lock onto it. Below the lowest note, so
drop tunings are unaffected.

### Signal flow (granular engine)

```
 I2S in ──► HP 30 Hz ──► leftIn ──┬──► grainBuf[8192]                        (raw dry history, grain playback)
                                  ├──► 4th-order Butterworth LP 2 kHz ─────► grainBufUp[8192]   (anti-alias, up-voice playback)
                                  ├──► 2nd-order Butterworth LP 160 Hz ────► grainBufCorr[8192] (WSOLA search only, both voices)
                                  ├──► grainVoice(grainBuf,   gvsDown) ────► downOut   (octave down, 0.5×)
                                  └──► grainVoiceUp(grainBufUp, gvsUp) ────► upOut     (octave up,   2×)

 I2S out ◄── clamp( leftIn·2·dryS + (downOut·downS + upOut·upS)·PITCH_MIX_MAKEUP )
```

`dryS` / `downS` / `upS` are the three preset gains, one-pole-ramped per sample
toward the selected preset's pot values (`presetRampK`, ~17 ms) so switching
presets or twisting a pot doesn't step the mix. The wet makeup
(`PITCH_MIX_MAKEUP`, 2× granular / 1× PV) applies to the octave voices only; the
dry term carries its own fixed 2× so a full dry pot is unity at the output.

### Granular voices

Both octave buffers are one shared 8192-sample delay line's worth of history.
The up voice reads an **anti-alias-low-passed copy** (`grainBufUp`) because
reading at 2× would otherwise fold content above `fs/4` back into the audible
band.

Each voice (`GrainVoiceState`) has **two read heads half a grain apart**
(`phA`, `phB`), crossfaded with a `sin²`/`cos²` (equal-power) window from the
`grainEnv` LUT so the two weights always sum to 1. Read position per head is
`grainWrite − (GRAIN_BASE + phX·grainSize) + offX`, sampled with Catmull-Rom
interpolation. Whichever head is restarting is always masked by the other one
sitting at its window peak.

* **Down voice** (`grainVoice`): phase runs **up**, wraps at 1, grain jumps
  **forward** on wrap (restart ≈ `grainWrite − GRAIN_BASE_DELAY`). Reads at 0.5×.
* **Up voice** (`grainVoiceUp`): phase runs **down**, wraps at 0, grain jumps
  **back** on wrap (restart ≈ `grainWrite − GRAIN_BASE_UP − GRAIN_SIZE_UP`).
  Reads at 2×. Needs its own WSOLA search base because the restart point differs.

### WSOLA (waveform-similarity grain alignment)

On every grain wrap, a **cross-correlation search** picks the jump distance that
makes the newly starting head phase-align with the partner head → no periodic
detune / "warble" on sustained notes.

The correlation is **normalised** (`Σab / √(Σa²·Σb²)`, range −1…1), so it locks
onto waveform *similarity* rather than the loudest stretch.

Both voices' searches correlate against **`grainBufCorr`** — a heavily
low-passed copy of the input (2nd-order Butterworth, `WSOLA_SEARCH_LP_HZ`,
160 Hz) — **not** the wideband playback buffers. Stripping the high harmonics
collapses a chord's cross-correlation (which otherwise has one competing peak
per note) toward the single strong low periodicity, usually the bass, so the
search stops jumping between candidates frame to frame. Playback stays
full-bandwidth; only the alignment decision uses the filtered signal. The
cutoff is a guitar compromise — low enough to isolate chord bass fundamentals,
high enough that single mid notes still track; lower it for more chord
stability, raise it if high single-note lines get erratic.

The search is **bursty** (a few hundred µs at once), so it does **not** run in
the I2S ISR — it runs in a dedicated low-priority FreeRTOS task (`wsolaTask`).
The ISR, a fixed fraction of a grain *before* each head's wrap
(`WSOLA_TASK_LEAD`), projects that head's anchor positions to the post-wrap state
(partner = the other head, ½ grain away) and posts them; the task computes the
offset into `offXn`; the ISR adopts it (`offX = offXn`) at the wrap
(double-buffered → no click mid-grain). Moving the search off the ISR is what
lets `BUFFER_SIZE` be tiny.

### Pitch engine (`PITCH_ENGINE_PV`) — analysis + oscillator bank

Built to handle chords, which the time-domain engine can't fully.
Full description, measurements and tuning: [`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-phase-vocoder-engine-pitchshiftpvc).

* **Analysis** (`pvTask`, every `PV_HOP` = 128 samples ≈ 2.7 ms): 4096-pt FFT,
  |X|² per bin, a noise floor, peaks (±2-bin local maxima above a
  frequency-weighted relative floor); per peak the instantaneous frequency from
  the phase advance over one hop and the phase (for the birth of a new
  oscillator).
* **Close pairs**: a streaming long-window analysis (300 ms below 450 Hz, 150 ms
  up to 900 Hz) splits a 4096 lobe that holds two notes (e.g. B3 + C4) into both
  partials at their exact frequencies; gates keep it out of new notes, note
  changes and stopping notes.
* **Tracking**: peaks matched to tracks by frequency; birth / fade / free;
  attack compensation boosts young partials against the window-fill curve.
* **Synthesis** (`pv_render`, once per I2S block, in the ISR): the
  `PV_OSC_MAX` loudest tracks, one sine each per voice (`freq·0.5`, `freq·2`),
  per-partial EQ folded into the target amplitude, a soft clipper per voice.
* **Diagnostics**: one struct, `pvDiag`, as a debugger Live Expression (timing,
  tracks, long-window activity, levels).

### Threading

| Context | Priority | Job |
|---|---|---|
| I2S DMA ISR → `processData()` | NVIC 5 | input, pitch engine feed / oscillator bank, mix, limiter, output |
| `wsolaTask` **or** `pvTask` (per `PITCH_ENGINE`) | `osPriorityBelowNormal` / prio 16 | WSOLA searches / phase-vocoder FFT work |
| `defaultTask` → `StartDefaultTask()` | `osPriorityNormal` | pot smoothing every 5 ms, sets `dataReadyFlag` once after `osKernelStart()` |

FPU **flush-to-zero + default-NaN** is set in `main()` and in every task —
otherwise denormals in a note's decay are emulated in software and cause CPU
spikes.

---

## Latency

* **Granular**: per voice ≈ `(GRAIN_BASE + GRAIN_SIZE / 2) / fs`, roughly
  20–35 ms, plus `BUFFER_SIZE / 2 / fs` of I/O buffering.
* **Pitch engine (PV)**: no synthesis-side delay; the parameters are ~1 hop old.
  The attack is set by the 4096 window filling with the new note: measured on
  hardware, the octave reaches half its level ~26 ms after the dry with attack
  compensation (~40–48 ms without), at every pitch. Details and the remaining
  levers: [`docs/ARCHITECTURE.md` §7.5 / §13](docs/ARCHITECTURE.md).

The dry path is latency-free (mixed directly in the ISR) for both engines.

---

## Tuning knobs

`PITCH_ENGINE` (`main.h`) selects the engine. The rest are `#define`s at the
top of `main.c` (granular) or `pitchShiftPV.c` (PV).

**Shared** (`main.c`):

| Define | Effect |
|---|---|
| `INPUT_HP_HZ` | input high-pass cutoff (2nd-order Butterworth, **30 Hz**) — DC / subsonic / hum-below-the-lowest-note removed before the engine and the dry. 30 Hz is drop-tuning-neutral; toward 45–55 Hz rejects more mains hum but eats drop-B/C fundamental level. `0` = bypass. |
| `OUT_LIMITER` / `OUT_LIM_THRESH` / `OUT_LIM_REL_MS` | output limiter before the DAC clamp (on / 0.95 / 100 ms): a short gain dip instead of hard clipping. Gain staging: [`docs/ARCHITECTURE.md` §9](docs/ARCHITECTURE.md#9-numerical-robustness). |
| `AUDIO_PASSTHROUGH` | `1` = codec input copied bit-exactly to the output, all processing skipped (engine task idle) — for checking the analog path / codec alone. |

**Pitch engine** (`pitchShiftPV.c`): the full parameter table is in
[`docs/ARCHITECTURE.md` §7.3](docs/ARCHITECTURE.md#73-parameters). The ones most
likely to be touched:

| Define | Effect |
|---|---|
| `PV_OUT_GAIN`, `PV_GAIN_DOWN` / `PV_GAIN_UP` | drive into the per-voice soft clipper (1.0 / 1.0 / 1.0). Watch `pvDiag.clipInDn/Up`. |
| `PITCH_MIX_MAKEUP` (`main.h`) | wet-only makeup: `1.0f` for PV, `2.0f` for granular. |
| `PV_ATTACK_COMP` | attack compensation on (1) — ~20 ms faster attack on hardware. |
| `PV_HIRES_SPLIT` | close-pair split on (1) — fixes warble on chords with notes < ~35 Hz apart. |
| `PV_OSC_MAX` | oscillators the ISR runs (32); bounded by the ISR budget (`pvDiag.isrMax`). |
| `PV_EQ` | per-partial EQ; control points `cpDn` / `cpUp` in `pv_init`, tune by ear. |
| `PV_NOISE_REL` / `PV_ABS_FLOOR_AMP` / `PV_BIRTH_HYST` | noise floor and birth hysteresis (no phantom partials in silence). |

**Granular** (`main.c`):

| Define | Effect |
|---|---|
| `BUFFER_SIZE` | I2S DMA block. Smaller = less I/O latency, more ISR overhead. |
| `GRAIN_SIZE_DOWN` / `GRAIN_SIZE_UP_I` | grain length. Larger = less warble, more latency. |
| `GRAIN_BASE_DELAY` / `GRAIN_BASE_UP` | min read distance behind the write head ≈ the voice latency. Must exceed `WSOLA_SEARCH*` (compile-time `#error` guard). |
| `GRAIN_UP_LP_HZ` | anti-alias cutoff for the up voice (brightness vs. aliasing trade-off). |
| `WSOLA_SEARCH` / `WSOLA_SEARCH_UP` | ± search range. Needs to span ~one period of the lowest note to align low tones. |
| `WSOLA_WIN` / `WSOLA_WIN_UP` | correlation window length (≥ lowest period). |
| `WSOLA_WIN_STEP` / `WSOLA_WIN_STEP_UP` | correlation sub-sampling stride. Coarser (**24**) smooths the metric and stops it locking onto side-peaks — this was the fix for the residual warble/dropouts. |
| `WSOLA_SEARCH_LP_HZ` | cutoff of the search-only low-pass (`grainBufCorr`). Lower = more chord stability (search biased to bass fundamentals), worse high single-note tracking. |
| `WSOLA_TASK_LEAD` | how far before the wrap the search is kicked off (task response headroom). |

Compile-time guards in `main.c` catch `WSOLA_SEARCH*` too large for `GRAIN_BASE*`
and the delay line being too small for the up voice.

---

## Known limitations (by design)

* **Formant correction** — the PV engine has a per-partial EQ that puts back most
  of the timbre the shift drags off; the **granular** engine has none, so its
  down octave is a bit darker and its up octave a bit thinner than the dry.
* **Polyphony (granular engine)** — a single time-shift cannot phase-align
  inharmonically related notes, so complex chords / wide intervals keep some
  residual warble. The normalised correlation metric and the search-only
  low-pass (`grainBufCorr`, biases alignment to the bass) reduce it; they don't
  remove it. (Offset smoothing, grain-length dither and a 4-head/75 %-overlap
  variant were each tried against it and reverted.) **The `PITCH_ENGINE_PV`
  phase vocoder is the answer to this** — it resynthesises each partial
  coherently rather than aligning one lag for all of them.
* Only ±1 octave (ratios 0.5 / 2.0). Other intervals would need proper
  fractional-rate interpolation (granular) or fractional bin remapping (PV).

---

## Build

STM32CubeIDE project (`.ioc` + `.cproject`). CMSIS-DSP is linked as the prebuilt
`arm_cortexM7lfsp_math` library — the granular engine uses only `math.h`; the
phase vocoder uses `arm_rfft_fast_f32`. Build and flash from the IDE; there is
no external toolchain script.

The Debug config builds at **`-Og`** (Release at `-Os`), except
**`Core/Src/pitchShiftPV.c` at `-O2`** (per-file setting, stored in `.cproject`) —
the analysis needs it to fit its per-hop budget with the long-window split; a
`#pragma GCC optimize` does not work under `-Og`. The H750VB has only
**128 KB of flash**, and CMSIS FFT twiddle/bit-reversal tables dominate
`.rodata`; the PV build has one 4096 and one 512 rfft instance (~45 KB of
tables), ~101 KB in all. `pv_init` uses length-specific inits, never the generic
`arm_rfft_fast_init_f32` (drags in every size, ~28 KB more). `-Og` also matters
at runtime: at `-O0` the ISR oscillator loop calls out to `pv_sin_lut` per
partial per sample and overruns — the hot helpers are `always_inline` to blunt
that, and `PV_OSC_MAX` is the backstop.

Non-`main.c` sources: `pitchShiftPV.c` (pitch engine), `codecSetup.c` (CS4270
register setup), `freertos.c`, and the CubeMX HAL/startup files.

---

## History

| Approach | Outcome |
|---|---|
| `while(1)` polled 4-state pitch shifter | replaced |
| FreeRTOS phase vocoder (STFT, 4096-pt FFT, peak-shift, formant correction, peak tracking) | too much latency (~130 ms) and "metallic" on the up octave — **removed** |
| Hybrid: granular down + small-FFT peak-shift vocoder up (own task) | up octave still metallic (peak-shift discards attack/body noise) — **removed** |
| Granular both voices, separate engines, WSOLA in a task | `PITCH_ENGINE_GRANULAR` — current default, good on single notes |
| Phase-locked STFT with split 4096-analysis / 1536-synthesis + overlap-add | got the low octave accurate, but windowed OLA floored latency at ~35–40 ms — **replaced** |
| Oscillator bank + a low-mixed STFT **residual** layer for attack/air | residual ran ~40 ms behind the oscillators and trailed audibly on transients — **residual removed** |
| 4096 FFT analysis + per-partial tracking + **time-domain oscillator bank** (sines in the ISR), per-partial EQ, per-voice soft clipper | `PITCH_ENGINE_PV` — current default; latency ~0 on held notes, sound approved on hardware |
| + analysis that fits its hop, noise floor, attack compensation, natural birth phase, long-window split of close pairs with young / transition / stop gates, gain staging + output limiter, `pvDiag` | current `PITCH_ENGINE_PV`, each step measured on hardware recordings ([`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-phase-vocoder-engine-pitchshiftpvc)). Tried and dropped: a transient "click" layer (heard as a second note) |

The *removed* engines are gone from the source. The current pair
(`PITCH_ENGINE_GRANULAR` / `_PV`) is a build-time toggle, not dead code. Notes on
the earlier attempts are in the developer memory.
