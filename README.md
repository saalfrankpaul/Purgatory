# Purgatory

Firmware for a **polyphonic octave / pitch-shifter guitar pedal** on an STM32H750VB.
It generates a **one-octave-down** and a **one-octave-up** voice from the dry
input in real time and mixes all three under foot-switch-selectable presets.

Three pitch-engine configurations, picked at build time by `PITCH_ENGINE` in
[`Core/Inc/main.h`](Core/Inc/main.h):

* **`PITCH_ENGINE_HYBRID`** — **the default.** Each voice uses the engine that
  does it best:
  * **up voice: an STFT phase vocoder** with identity phase locking and
    low-delay asymmetric windows, running at a quarter of the sample rate
    ([`Core/Src/pitchShiftSTFT.c`](Core/Src/pitchShiftSTFT.c)). It moves each
    spectral peak *with its whole lobe*, so the octave keeps the guitar's attack
    and body noise and sounds natural, and it holds steady on chords.
  * **down voice: FFT analysis + per-partial tracking + an oscillator bank**
    ([`Core/Src/pitchShiftPV.c`](Core/Src/pitchShiftPV.c)): a 4096-pt analysis
    (all past samples → no output delay) tracks partials by frequency, a second,
    long analysis splits close note pairs, and each partial is resynthesised as a
    sine **in the I2S ISR** at half its frequency.
* **`PITCH_ENGINE_PV`** — the oscillator-bank engine for **both** voices.
* **`PITCH_ENGINE_GRANULAR`** — a granular / delay-line engine with WSOLA grain
  alignment, no FFT: clean on single notes, warbles on chords (one time-shift
  can't align inharmonic notes).

Compared with a commercial reference octaver (re-amped from the same DI
recording, see [Latency](#latency)): pitch accuracy on par for the up voice and
better on every chord section for the down voice, no clicks, ~10 ms more delay
on the up voice.

Full runtime model, DSP derivations and concurrency analysis:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBTx, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, 48 kHz / 16-bit, config over I2C4. STM32 is I2S master; **MCK (PC6) needs `GPIO_SPEED_FREQ_VERY_HIGH`** — the CubeMX `LOW` default slews the ~12 MHz master clock badly and the codec produces idle tones (fixed in `HAL_I2S_MspInit`). |
| Controls | 9 potentiometers on ADC1 (circular DMA, TIM3-triggered), 2 foot-switches `SW_1` / `SW_2` on GPIOD |
| Caches | **I-cache + D-cache on**; the 146 bytes of DMA buffers live in an MPU-carved non-cacheable region (`.dma_buffer`) so there's no cache maintenance. Both engines keep their FFT buffers in **DTCM** (0-wait-state, no miss latency); together ~123 KB of 128. |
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

`main.c` holds the I2S ISR (`processData`), the mix and the granular engine
(`USER CODE` sections); [`pitchShiftPV.c`](Core/Src/pitchShiftPV.c) is the
oscillator-bank engine, [`pitchShiftSTFT.c`](Core/Src/pitchShiftSTFT.c) the STFT
up voice. The `PE_*` macros in `main.h` (derived from `PITCH_ENGINE`) decide which
engine feeds `downOut` / `upOut`.

`leftIn` first passes a 2nd-order Butterworth **high-pass** (`INPUT_HP_HZ`, 30 Hz)
— DC / subsonic rumble / handling thump removed before it reaches either engine
*and* the dry, so the pitch tracker can't lock onto it. Below the lowest note, so
drop tunings are unaffected.

### Signal flow (hybrid engine, default)

```
                         ┌─► pv_write ─► pvInRing ···► pvTask (prio 16, every 128 samples):
                         │                               4096 FFT, peaks, long-window split, tracking
                         │                               └──► oscillator list ──┐
 I2S in ─► HP 30 Hz ─► leftIn                                                   ▼
                         │                         pv_render (ISR, per block): Σ sines at f/2 ─► downOut
                         │
                         └─► stft_process (ISR, per sample): FIR ↓4 ─► stftIn ···► stftTask (prio 17, every 32·4 samples):
                                                                                    2048 FFT at fs/4, region shift ×2,
                               upOut ◄─ FIR ↑4 ◄─ outLo + outHi (each 2M + slack late) ◄── 2 inverse FFTs, overlap-add

 I2S out ◄── limiter( leftIn·2·dryS + downOut·downS·PITCH_MAKEUP_DOWN + upOut·upS·PITCH_MAKEUP_UP )
```

`dryS` / `downS` / `upS` are the three preset gains, one-pole-ramped per sample
toward the selected preset's pot values (`presetRampK`, ~17 ms) so switching
presets or twisting a pot doesn't step the mix. The makeups apply to the octave
voices only (both 2× in the hybrid); the dry term carries its own fixed 2× so a
full dry pot is unity at the output.

### Up voice — STFT phase vocoder (`pitchShiftSTFT.c`)

Full description: [`docs/ARCHITECTURE.md` §7b](docs/ARCHITECTURE.md#7b-stft-up-voice-pitchshiftstftc).

* **Quarter rate.** The octave-up output is band-limited to ~5.5 kHz anyway, so
  only input below ~2.75 kHz matters: the ISR decimates by 4 (48-tap FIR), the
  vocoder runs at ~12 kHz (same frequency resolution as 8192 points at 48 kHz,
  a quarter of the work), the ISR interpolates back (160-tap polyphase FIR).
* **Asymmetric window** (`STFT_N` 2048 = 171 ms, 5.9 Hz bins): a long rising part
  for frequency resolution (B3 / C4, 12.6 Hz apart, are resolved), a short falling
  part of `STFT_F` samples. Synthesis covers only the last 2·M samples, so the
  output delay is 2·M + slack, not half the window.
* **Two speeds.** Partials whose octave lies below 800 Hz are synthesised with
  M 192 (32 ms, clean on chords), the rest with M 96 (16 ms, fast attack): the
  treble of an attack arrives ~16 ms before the low part.
* **Peak phase bias correction.** The asymmetric window biases a peak's measured
  phase by its sub-bin offset; when a partial flips to the neighbouring bin the
  phase jumped, which doubled into audible pitch spikes ("voices dropping out" on
  octave chords). Corrected with a table measured at start-up.
* **Per frame** (`stftTask`, every `STFT_HOP` = 32 decimated samples ≈ 2.7 ms):
  forward FFT → peaks (local maxima) → every bin joins the region of its nearest
  peak and the region moves by round(2·peak) − peak bins → new phase = the
  peak's phase doubled, relative phases inside the lobe kept
  (`Y[k+d] += X[k]·X[p]/|X[p]|`, no atan2, no phase unwrapping) → HP / LP / band
  limit as gains on the target bins → inverse FFT → overlap-add.

### Down voice — analysis + oscillator bank (`pitchShiftPV.c`)

Full description, measurements and tuning: [`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-phase-vocoder-engine-pitchshiftpvc).

* **Analysis** (`pvTask`, every `PV_HOP` = 128 samples ≈ 2.7 ms): 4096-pt FFT,
  |X|² per bin, a noise floor, peaks (±2-bin local maxima above a
  frequency-weighted relative floor); per peak the instantaneous frequency from
  the phase advance over one hop and the phase (for the birth of a new
  oscillator). An **attack detector** (strongest bin up 3 dB within ~11 ms) tells
  real attacks from partials re-born mid-note (bends, vibrato).
* **Close pairs**: a streaming long-window analysis (300 ms below 450 Hz, 150 ms
  up to 900 Hz) splits a 4096 lobe that holds two notes (e.g. B3 + C4) into both
  partials at their exact frequencies; gates keep it out of new notes, note
  changes, stopping notes and bends / vibrato (motion gate).
* **Tracking**: peaks matched to tracks by frequency; birth / fade / free;
  attack compensation boosts young partials of a real attack against the
  window-fill curve.
* **Synthesis** (`pv_render`, once per I2S block, in the ISR): up to
  `PV_OSC_MAX` (64) tracks, one sine each at `freq·0.5`; a fast amplitude ramp
  (~1 ms) only for partials of a fresh attack, a slow one (~5 ms) for everything
  else so partials born or dying mid-chord fade instead of switching (no
  crackle); a soft clipper.
* **Diagnostics**: `pvDiag` and `stftDiag`, debugger Live Expressions (timing,
  backlog, tracks, levels; per-stage cycle profile of the STFT frame).

### Threading

| Context | Priority | Job |
|---|---|---|
| I2S DMA ISR → `processData()` | NVIC 5, every 8 frames (~167 µs) | input, STFT decimation / interpolation, oscillator bank, mix, limiter, output |
| `stftTask` (hybrid) | 17 | STFT frames — above `pvTask`: a frame must land within `STFT_SLACK` (2 ms), the PV analysis can absorb a short backlog |
| `pvTask` | 16 | PV analysis + tracking |
| `wsolaTask` (granular voices only) | `osPriorityBelowNormal` (+1 next to `pvTask`) | WSOLA searches |
| `defaultTask` → `StartDefaultTask()` | `osPriorityNormal` | pot smoothing every 5 ms, sets `dataReadyFlag` once after `osKernelStart()` |

FPU **flush-to-zero + default-NaN** is set in `main()` and in every task —
otherwise denormals in a note's decay are emulated in software and cause CPU
spikes.

**CPU (hybrid, measured):** ISR ~25 % (`pvDiag.isrAvg` ~20 k of 80 k cycles);
`stftTask` ~25–30 % (a frame takes ~0.45 M of its 1.28 M-cycle period, wall-clock
incl. ISR preemption); `pvTask` `hopCyc` ~0.6 M of 1.28 M. `lagMax` 1, no skips,
no late STFT frames.

---

## Latency

Measured on hardware by re-amping one DI recording (single notes, median; time
from the dry onset until the octave reaches 50 % / 80 % of its level; includes
the ~0.6 ms converter path):

| | 50 % | 80 % |
|---|---|---|
| **Hybrid up** (STFT, two speeds) | **~25 ms** (21–35 ms by note) | **~37 ms** (25–43 ms) |
| **Hybrid down** (PV) | **30 ms** | **43 ms** |
| reference octaver, up | 27 ms | 37 ms |
| reference octaver, down | 30 ms | 36 ms |

* **STFT up**: per band 2·M + `STFT_SLACK` decimated samples + the minimum-phase
  FIRs (~0.4 ms) + I/O: ~19.4 ms for the treble (M 96), ~35.4 ms for the octave
  below 800 Hz (M 192). Low notes, whose octave lies mostly below 800 Hz, reach
  half level later (B1 35 ms) than higher ones (C#3 21 ms). Before the two
  speeds: 37 ms on every note.
* **PV down**: no synthesis-side delay; the attack is set by the 4096 window
  filling with the new note, shortened by attack compensation.
* **Granular**: per voice ≈ `(GRAIN_BASE + GRAIN_SIZE / 2) / fs`, roughly
  20–35 ms.
* I/O buffering: `BUFFER_SIZE / 4` frames per callback (8 → ~0.17 ms per side).

The dry path is latency-free (mixed directly in the ISR) for every engine.

---

## Tuning knobs

`PITCH_ENGINE` (`main.h`) selects the engine. The rest are `#define`s at the
top of `main.c`, `pitchShiftSTFT.c` or `pitchShiftPV.c`.

**Shared** (`main.c` / `main.h`):

| Define | Effect |
|---|---|
| `INPUT_HP_HZ` | input high-pass cutoff (2nd-order Butterworth, **30 Hz**) — DC / subsonic / hum-below-the-lowest-note removed before the engine and the dry. 30 Hz is drop-tuning-neutral; toward 45–55 Hz rejects more mains hum but eats drop-B/C fundamental level. `0` = bypass. |
| `PITCH_MAKEUP_UP` / `PITCH_MAKEUP_DOWN` (`main.h`) | wet-only makeup per voice: hybrid **2.0 / 2.0**; PV 1.0; granular 2.0. |
| `BUFFER_SIZE` | I2S DMA block, **32** (8 frames per callback). Smaller = less I/O latency but more per-callback cost: at 8 the ISR took ~46 % of the CPU instead of ~25 %. |
| `OUT_LIMITER` / `OUT_LIM_THRESH` / `OUT_LIM_REL_MS` | output limiter before the DAC clamp (on / 0.95 / 100 ms): a short gain dip instead of hard clipping. Gain staging: [`docs/ARCHITECTURE.md` §9](docs/ARCHITECTURE.md#9-numerical-robustness). |
| `AUDIO_PASSTHROUGH` | `1` = codec input copied bit-exactly to the output, all processing skipped (engine task idle) — for checking the analog path / codec alone. |

**Up voice, STFT** (`pitchShiftSTFT.c`; full table in [`docs/ARCHITECTURE.md` §7b.2](docs/ARCHITECTURE.md#7b2-parameters)):

| Define | Effect |
|---|---|
| `STFT_M_LO` / `STFT_M_HI` | synthesis length of the low / high band, **192 / 96**. Bigger = cleaner (less energy between the harmonics), each step of 1 adds 2 decimated samples (~0.17 ms) to that band. Steps of 16; `M_HI` ≤ F ≤ 2·`M_HI` and `M_LO` ≤ F ≤ 2·`M_LO`. |
| `STFT_F` | falling edge of the analysis window, **192** (usually = `M_LO`). |
| `STFT_XOVER_HZ` | octave frequency of the split, **800**. Lower = faster low notes, more fuzz. |
| `STFT_PHASE_CORR` | peak phase bias correction, **1**. |
| `STFT_PHASE_SMOOTH` | per-peak phase smoothing, **0** (superseded by the bias correction). |
| `STFT_HOP` | frame period, **32** (2.7 ms). Power of two, ≤ M, 2·M a multiple of it (compile-time check). 16 overloads the CPU next to the PV down voice. |
| `STFT_SLACK` | output delay beyond 2·M = time the task has to finish a frame (24 = 2 ms). |
| `UP_HP_HZ` / `UP_HP_ORDER` | high-pass on the octave (output frequency): 100 Hz, 2nd order. Order 0 = off. |
| `UP_LP_HZ` / `UP_LP_ORDER` | low-pass on the octave: 5.5 kHz, 2nd order — the brightness control. |
| `BAND_TOP_HZ` / `BAND_TAPER_HZ` | hard band end (5.5 kHz, raised-cosine over 1 kHz), just below the 6 kHz Nyquist of the quarter rate — can only go lower. |
| `STFT_FLOOR` | \|X\|² below this is no peak (**2.5e-7** ≈ −120 dB). At −100 dB decaying chord harmonics flickered in and out; the hiss is gated by the adaptive noise floor (`STFT_NOISE_FLOOR`, `STFT_NOISE_REL` 2.0). |

**Down voice, PV** (`pitchShiftPV.c`; full table in [`docs/ARCHITECTURE.md` §7.3](docs/ARCHITECTURE.md#73-parameters)):

| Define | Effect |
|---|---|
| `PV_OUT_GAIN`, `PV_GAIN_DOWN` / `PV_GAIN_UP` | drive into the per-voice soft clipper (1.0 / 1.0 / 1.0). Watch `pvDiag.clipInDn/Up`. |
| `PV_ATTACK_COMP`, `PV_AC_ONSET_*` | attack compensation on (1), only for partials of a real attack — ~20 ms faster attack. |
| `PV_HIRES_SPLIT`, `PV_HR_MOTION_*` | close-pair split on (1) — fixes warble on chords with notes < ~35 Hz apart; the motion gate keeps it out of bends. |
| `PV_AMP_K` / `PV_AMP_K_SLOW` / `PV_AMP_FAST_HOPS` | amplitude ramps: fast (~1 ms) for the first ~64 ms of an attack partial, slow (~5 ms) otherwise. |
| `PV_OSC_MAX` | oscillators the ISR runs (64 = every track); bounded by the ISR budget (`pvDiag.isrMax`). |
| `PV_EQ` | per-partial EQ (off in the hybrid); control points `cpDn` / `cpUp` in `pv_init`, tune by ear. |
| `PV_FLOOR_HI_MULT` | detection threshold above 2.5 kHz — higher = weak high partials dropped, darker / cleaner down voice. |
| `PV_NOISE_REL` / `PV_ABS_FLOOR_AMP` / `PV_BIRTH_HYST` | noise floor and birth hysteresis (no phantom partials in silence). |

**Granular** (`main.c`):

| Define | Effect |
|---|---|
| `GRAIN_SIZE_DOWN` / `GRAIN_SIZE_UP_I` | grain length. Larger = less warble, more latency. |
| `GRAIN_BASE_DELAY` / `GRAIN_BASE_UP` | min read distance behind the write head ≈ the voice latency. Must exceed `WSOLA_SEARCH*` (compile-time `#error` guard). |
| `GRAIN_UP_LP_HZ` | anti-alias cutoff for the up voice (brightness vs. aliasing trade-off). |
| `WSOLA_SEARCH` / `WSOLA_SEARCH_UP` | ± search range. Needs to span ~one period of the lowest note to align low tones. |
| `WSOLA_WIN` / `WSOLA_WIN_UP` | correlation window length (≥ lowest period). |
| `WSOLA_WIN_STEP` / `WSOLA_WIN_STEP_UP` | correlation sub-sampling stride. Coarser (**24**) smooths the metric and stops it locking onto side-peaks. |
| `WSOLA_SEARCH_LP_HZ` | cutoff of the search-only low-pass (`grainBufCorr`). Lower = more chord stability, worse high single-note tracking. |
| `WSOLA_TASK_LEAD` | how far before the wrap the search is kicked off (task response headroom). |

---

## Known limitations (by design)

* **Close intervals on the up octave** — add2 / maj7 chords (a whole or half step
  apart) beat audibly an octave up; the reference octaver does the same.
* **Up-voice delay** — ~25 ms to half level on average; low notes ~35 ms
  (their octave lies mostly in the slow, clean band; see [Latency](#latency)).
* **Up voice on power / octave chords** — coinciding harmonics beat, as on the
  reference octaver; since the phase bias correction at about its level.
* **Up-voice band** — ends at ~5.5 kHz (quarter-rate vocoder). Its octave of
  input hiss sits at ~−85 dBFS in silence (inaudible; `STFT_NOISE_REL` gates it).
* **Polyphony (granular engine)** — a single time-shift cannot phase-align
  inharmonically related notes, so complex chords keep some residual warble.
  The hybrid / PV engines are the answer to this.
* Only ±1 octave (ratios 0.5 / 2.0). The oscillator bank handles any ratio; the
  STFT's region shift and phase doubling assume the octave.

---

## Build

STM32CubeIDE project (`.ioc` + `.cproject`). CMSIS-DSP is linked as the prebuilt
`arm_cortexM7lfsp_math` library (`arm_rfft_fast_f32`). Build and flash from the
IDE; there is no external toolchain script.

The Debug config builds at **`-Og`** (Release at `-Os`), except
**`Core/Src/pitchShiftPV.c` and `Core/Src/pitchShiftSTFT.c` at `-O2`** (per-file
settings, stored in `.cproject`) — both need it to fit their per-hop budgets; a
`#pragma GCC optimize` does not work under `-Og`.

The H750VB has only **128 KB of flash**, and CMSIS FFT twiddle/bit-reversal
tables dominate `.rodata`: the hybrid links a 4096, a 2048 and a 512 rfft
(the image is **~124 KB** — nearly full). Both engines use length-specific inits,
never the generic `arm_rfft_fast_init_f32` (drags in every size). If flash runs
out: generate the 2048 tables in RAM at boot, or move to the pin-compatible
STM32H743VI (2 MB flash).

Non-`main.c` sources: `pitchShiftSTFT.c` (STFT up voice), `pitchShiftPV.c`
(oscillator-bank engine), `codecSetup.c` (CS4270 register setup), `freertos.c`,
and the CubeMX HAL/startup files.

---

## History

| Approach | Outcome |
|---|---|
| `while(1)` polled 4-state pitch shifter | replaced |
| FreeRTOS phase vocoder (STFT, 4096-pt FFT, peak-shift, formant correction, peak tracking) | too much latency (~130 ms) and "metallic" on the up octave — **removed** |
| Hybrid: granular down + small-FFT peak-shift vocoder up (own task) | up octave still metallic (peak-shift discards attack/body noise) — **removed** |
| Granular both voices, separate engines, WSOLA in a task | `PITCH_ENGINE_GRANULAR`, good on single notes, warble on chords |
| Phase-locked STFT with split 4096-analysis / 1536-synthesis + overlap-add | got the low octave accurate, but windowed OLA floored latency at ~35–40 ms — **replaced** |
| Oscillator bank + a low-mixed STFT **residual** layer for attack/air | residual ran ~40 ms behind the oscillators and trailed audibly on transients — **residual removed** |
| 4096 FFT analysis + per-partial tracking + **time-domain oscillator bank** (sines in the ISR), noise floor, attack compensation, long-window split of close pairs with gates, gain staging + output limiter | `PITCH_ENGINE_PV`; each step measured on hardware recordings ([`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-phase-vocoder-engine-pitchshiftpvc)) |
| Hybrid: granular up (band-split, 4 heads) + PV down | the granular up voice sounded more like a guitar than the oscillators, but still warbled on chords — **replaced** |
| **Hybrid: STFT phase-vocoder up (identity locking, asymmetric window, quarter rate) + PV down** with bend / chord fixes (motion gate, attack-only boost, per-track amplitude ramps) | `PITCH_ENGINE_HYBRID` — **current default**. Up voice chosen by listening to offline prototype renders (A/B); `STFT_M` 192 / hop 32 and `BUFFER_SIZE` 32 tuned on hardware. |

The *removed* engines are gone from the source. The three current configurations
are a build-time toggle, not dead code.
