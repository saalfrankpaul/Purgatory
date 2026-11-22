# Purgatory

Firmware for a **polyphonic octave guitar pedal** on an STM32H750VB. It generates
a **one-octave-down** and a **one-octave-up** voice from the dry input in real time
and mixes all three under foot-switch-selectable presets.

**Release 1.0** (branch `release_1.0`). Each voice uses the engine that does it best:

* **Up voice: an STFT phase vocoder**
  ([`Core/Src/pitchShiftSTFT.c`](Core/Src/pitchShiftSTFT.c)). Identity phase
  locking, low-delay asymmetric windows, a quarter of the sample rate,
  **two-speed synthesis** and a **peak phase bias correction**. It moves each
  spectral peak *with its whole lobe*, so the octave keeps the guitar's attack and
  body noise and sounds natural, and it holds steady on chords.
* **Down voice: FFT analysis + per-partial tracking + an oscillator bank**
  ([`Core/Src/pitchShiftPV.c`](Core/Src/pitchShiftPV.c)).
  * A 4096-pt analysis (all past samples, so no output delay) tracks partials by
    frequency.
  * A second, long analysis splits close note pairs.
  * Each partial is resynthesised as a sine **in the I2S ISR** at half its
    frequency.

**Compared with a commercial reference octaver** (both re-amped from the same DI
recording, see [Latency](#latency)):

* **Up voice:**
  * on average slightly faster (~25 vs ~27 ms to half level);
  * pitch accuracy on par or better in every section except Cmaj7;
  * on power and octave chords at about the same steadiness.
* **Down voice:** better pitch on every chord section, the same attack time.
* No clicks.

Full runtime model, DSP derivations and concurrency analysis:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBTx, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | **Cirrus Logic CS4270**: I2S2 full-duplex DMA, 48 kHz / 16-bit, configured over I2C4. The STM32 is I2S master. **MCK (PC6) needs `GPIO_SPEED_FREQ_VERY_HIGH`**: the CubeMX `LOW` default slews the ~12 MHz master clock badly and the codec produces idle tones (fixed in `HAL_I2S_MspInit`). |
| Controls | 9 potentiometers on ADC1 (circular DMA, TIM3-triggered), 2 foot-switches `SW_1` / `SW_2` on GPIOD |
| Caches | **I-cache + D-cache on.** The 146 bytes of DMA buffers live in an MPU-carved non-cacheable region (`.dma_buffer`), so there's no cache maintenance. Both voices keep their FFT buffers in **DTCM** (0 wait states, no miss latency): ~123 KB of 128. |
| Channels | left channel processed, right channel muted |
| Power | 9 V DC; the pedal draws **~270 mA** (measured, release 1.0 firmware running) |

The 9 pots map to 3 presets × `{ up, down, dry }` gain (index order matches the
pot wiring):

| Foot-switch state | Preset | Pot indices (`controlData[]`) |
|---|---|---|
| neither | Red | up 0, down 1, dry 2 |
| `SW_1` | Blue | up 3, down 4, dry 5 |
| `SW_2` | Green | up 6, down 7, dry 8 |

---

## How it works

* **[`main.c`](Core/Src/main.c)** holds the I2S ISR (`processData`), the input
  high-pass, the mix and the limiter (`USER CODE` sections).
* **[`pitchShiftSTFT.c`](Core/Src/pitchShiftSTFT.c)** renders `upOut`.
* **[`pitchShiftPV.c`](Core/Src/pitchShiftPV.c)** renders `downOut`.

`leftIn` first passes a 2nd-order Butterworth **high-pass** (`INPUT_HP_HZ`, 30 Hz).
It removes DC, subsonic rumble and handling thump before the signal reaches either
voice *and* the dry, so the pitch tracker can't lock onto it. 30 Hz is below the
lowest note, so drop tunings are unaffected.

### Signal flow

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

* **Preset gains:** `dryS` / `downS` / `upS` are one-pole-ramped per sample toward
  the selected preset's pot values (`presetRampK`, ~17 ms), so switching presets
  or twisting a pot doesn't step the mix.
* **Makeups:** both 2×, octave voices only.
* **Dry:** carries its own fixed 2×, so a full dry pot is unity at the output.

### Up voice — STFT phase vocoder (`pitchShiftSTFT.c`)

Full description: [`docs/ARCHITECTURE.md` §7b](docs/ARCHITECTURE.md#7b-stft-up-voice-pitchshiftstftc).

* **Quarter rate.** The octave-up output is band-limited to ~5.5 kHz anyway, so
  only input below ~2.75 kHz matters.
  * The ISR decimates by 4 (48-tap FIR) and interpolates back (160-tap polyphase
    FIR). Both filters are minimum-phase.
  * The vocoder runs at ~12 kHz: the same frequency resolution as 8192 points at
    48 kHz, for a quarter of the work.
* **Asymmetric window** (`STFT_N` 2048 = 171 ms, 5.9 Hz bins).
  * A long rising part gives the frequency resolution (B3 / C4, 12.6 Hz apart, are
    resolved).
  * A short falling part of `STFT_F` samples.
  * Synthesis covers only the last 2·M samples, so the output delay is 2·M + slack,
    not half the window.
* **Two speeds.** Partials whose octave lies below 800 Hz are synthesised with
  M 192 (32 ms, clean on chords), the rest with M 96 (16 ms, fast attack). The
  treble of an attack arrives ~16 ms before the low part.
* **Peak phase bias correction.** The asymmetric window biases a peak's measured
  phase by its sub-bin offset. When a partial flipped to the neighbouring bin, the
  phase jumped, and the doubling turned that into audible pitch spikes ("voices
  dropping out" on octave chords). It is corrected with a table measured at
  start-up.
* **Per frame** (`stftTask`, every `STFT_HOP` = 32 decimated samples ≈ 2.7 ms):
  1. forward FFT;
  2. peaks (local maxima above `STFT_FLOOR`);
  3. every bin joins a peak's region (boundary at the magnitude minimum), and the
     region moves by round(2·peak) − peak bins;
  4. new phase = the peak's (bias-corrected) phase doubled, relative phases inside
     the lobe kept;
  5. HP / LP / band limit as gains on the target bins;
  6. split into the two bands;
  7. two inverse FFTs → overlap-add.

### Down voice — analysis + oscillator bank (`pitchShiftPV.c`)

Full description, measurements and tuning: [`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-down-voice-pitchshiftpvc).

* **Analysis** (`pvTask`, every `PV_HOP` = 128 samples ≈ 2.7 ms):
  * 4096-pt FFT, |X|² per bin, a noise floor;
  * peaks: ±2-bin local maxima above a frequency-weighted relative floor;
  * per peak, the instantaneous frequency from the phase advance over one hop, and
    the phase (for the birth of a new oscillator);
  * an **attack detector** (strongest bin up 3 dB within ~11 ms) tells real
    attacks from partials re-born mid-note (bends, vibrato).
* **Close pairs:** a streaming long-window analysis (300 ms below 450 Hz, 150 ms
  up to 900 Hz) splits a 4096 lobe that holds two notes (e.g. B3 + C4) into both
  partials at their exact frequencies. Gates keep it out of new notes, note
  changes, stopping notes and bends / vibrato (motion gate).
* **Tracking:** peaks are matched to tracks by frequency, with birth, fade and
  free. Attack compensation boosts the young partials of a real attack against the
  window-fill curve.
* **Synthesis** (`pv_render`, once per I2S block, in the ISR): up to `PV_OSC_MAX`
  (64) tracks, one sine each at `freq·0.5`.
  * A fast amplitude ramp (~1 ms) only for partials of a fresh attack.
  * A slow one (~5 ms) for everything else, so partials born or dying mid-chord
    fade instead of switching (no crackle).
  * A soft clipper.
* **Diagnostics:** `pvDiag` and `stftDiag`, as debugger Live Expressions (timing,
  backlog, tracks, levels, and a per-stage cycle profile of the STFT frame).

### Threading

| Context | Priority | Job |
|---|---|---|
| I2S DMA ISR → `processData()` | NVIC 5, every 8 frames (~167 µs) | input, STFT decimation / interpolation, oscillator bank, mix, limiter, output |
| `stftTask` | 17 | STFT frames. Above `pvTask`: a frame must land within `STFT_SLACK` (2 ms), whereas the PV analysis can absorb a short backlog. |
| `pvTask` | 16 | PV analysis + tracking |
| `defaultTask` → `StartDefaultTask()` | `osPriorityNormal` | pot smoothing every 5 ms, sets `dataReadyFlag` once after `osKernelStart()` |

FPU **flush-to-zero + default-NaN** is set in `main()` and in every task.
Otherwise denormals in a note's decay are emulated in software and cause CPU
spikes.

**CPU (measured):**
* ISR ~25 % (`pvDiag.isrAvg` ~20 k of 80 k cycles).
* `pvTask` `hopCyc` ~0.6 M of 1.28 M.
* The STFT frame now runs two inverse FFTs. On hardware: `stftDiag.late` and
  `ghostSkip` 0, `lagMax` 1, no skips.

---

## Latency

Measured on hardware by re-amping one DI recording. Times are single notes, median,
from the dry onset until the octave reaches 50 % / 80 % of its level, including the
~0.6 ms converter path:

| | 50 % | 80 % |
|---|---|---|
| **Up voice** (STFT, two speeds) | **~25 ms** (22–35 ms by note) | **~34 ms** (25–42 ms) |
| **Down voice** (PV) | **30 ms** | **43 ms** |
| reference octaver, up | 27 ms | 37 ms |
| reference octaver, down | 30 ms | 36 ms |
| dry (codec + buffers) | ~0.9 ms | |

* **Up voice:** per band 2·M + `STFT_SLACK` decimated samples, plus the
  minimum-phase FIRs (~0.4 ms), plus I/O.
  * ~19.4 ms for the treble (M 96).
  * ~35.4 ms for the octave below 800 Hz (M 192).
  * So low notes, whose octave lies mostly below 800 Hz, reach half level later
    (B1 35 ms) than higher ones (C#3 22 ms).
* **Down voice:** no synthesis-side delay. The attack is set by the 4096 window
  filling with the new note, shortened by attack compensation.
* **I/O buffering:** `BUFFER_SIZE / 4` frames per callback (8 → ~0.17 ms per side).

---

## Tuning knobs

`#define`s at the top of `main.c` / `main.h`, `pitchShiftSTFT.c` and
`pitchShiftPV.c`.

**Shared** (`main.c` / `main.h`):

| Define | Effect |
|---|---|
| `INPUT_HP_HZ` | Input high-pass cutoff (2nd-order Butterworth, **30 Hz**), before both voices and the dry. 30 Hz is drop-tuning-neutral. 45–55 Hz rejects more mains hum but eats drop-B/C fundamental level. `0` = bypass. |
| `PITCH_MAKEUP_UP` / `PITCH_MAKEUP_DOWN` (`main.h`) | wet-only makeup per voice, **2.0 / 2.0** |
| `BUFFER_SIZE` | I2S DMA block, **32** (8 frames per callback). Smaller = less I/O latency but more per-callback cost: at 8 the ISR took ~46 % of the CPU instead of ~25 %. |
| `OUT_LIMITER` / `OUT_LIM_THRESH` / `OUT_LIM_REL_MS` | Output limiter before the DAC clamp (on / 0.95 / 100 ms): a short gain dip instead of hard clipping. Gain staging: [`docs/ARCHITECTURE.md` §9](docs/ARCHITECTURE.md#9-numerical-robustness). |
| `AUDIO_PASSTHROUGH` | `1` = codec input copied bit-exactly to the output, all processing skipped, for checking the analog path / codec alone. |

**Up voice, STFT** (`pitchShiftSTFT.c`; full table in [`docs/ARCHITECTURE.md` §7b.2](docs/ARCHITECTURE.md#7b2-parameters)):

| Define | Effect |
|---|---|
| `STFT_M_LO` / `STFT_M_HI` | Synthesis length of the low / high band, **192 / 96**. Bigger = cleaner (less energy between the harmonics); each step of 1 adds 2 decimated samples (~0.17 ms) to that band. Steps of 16. Needs `M_HI` ≤ F ≤ 2·`M_HI` and `M_LO` ≤ F ≤ 2·`M_LO` (compile-time check). |
| `STFT_F` | falling edge of the analysis window, **192** (usually = `M_LO`) |
| `STFT_XOVER_HZ` | octave frequency of the split, **800**. Lower = faster low notes, more fuzz. |
| `STFT_HOP` | Frame period, **32** (2.7 ms). Power of two, ≤ `M_HI`, each 2·M a multiple of it. 16 overloads the CPU next to the PV down voice. |
| `STFT_SLACK` | Output delay beyond 2·M = time the task has to finish a frame (**24** = 2 ms). 16 caused attack artefacts. |
| `STFT_FLOOR` | \|X\|² below this is no peak (**2.5e-8** ≈ −130 dB). At −100 dB decaying chord harmonics flickered in and out. |
| `UP_HP_HZ` / `UP_HP_ORDER` | high-pass on the octave (output frequency): 100 Hz, 2nd order. Order 0 = off. |
| `UP_LP_HZ` / `UP_LP_ORDER` | low-pass on the octave: 5.5 kHz, 2nd order — the brightness control |
| `BAND_TOP_HZ` / `BAND_TAPER_HZ` | Hard band end (5.5 kHz, raised-cosine over 1 kHz), just below the 6 kHz Nyquist of the quarter rate. Can only go lower. |

**Down voice, PV** (`pitchShiftPV.c`; full table in [`docs/ARCHITECTURE.md` §7.3](docs/ARCHITECTURE.md#73-parameters)):

| Define | Effect |
|---|---|
| `PV_OUT_GAIN`, `PV_GAIN_DOWN` | drive into the soft clipper (1.0 / 1.0). Watch `pvDiag.clipInDn`. |
| `PV_AC_ONSET_*` | attack compensation: only for partials of a real attack, ~20 ms faster attack |
| `PV_HR_MOTION_*` | Close-pair split, which fixes warble on chords with notes < ~35 Hz apart. The motion gate keeps it out of bends. |
| `PV_AMP_K` / `PV_AMP_K_SLOW` / `PV_AMP_FAST_HOPS` | amplitude ramps: fast (~1 ms) for the first ~64 ms of an attack partial, slow (~5 ms) otherwise |
| `PV_OSC_MAX` | oscillators the ISR runs (64 = every track); bounded by the ISR budget (`pvDiag.isrMax`) |
| `PV_FLOOR_HI_MULT` | detection threshold above 2.5 kHz. Higher = weak high partials dropped, darker / cleaner down voice. |
| `PV_NOISE_REL` / `PV_ABS_FLOOR_AMP` / `PV_BIRTH_HYST` | noise floor and birth hysteresis (no phantom partials in silence) |

---

## Known limitations (by design)

* **Close intervals on the up octave.** Add2 / maj7 chords (a whole or half step
  apart) beat audibly an octave up; the reference octaver does the same.
* **Up-voice delay.** ~25 ms to half level on average; low notes ~35 ms, because
  their octave lies mostly in the slow, clean band (see [Latency](#latency)).
* **Up-voice band** ends at ~5.5 kHz (quarter-rate vocoder). Its octave of input
  hiss sits at ~−85 dBFS in silence, which is inaudible.
* **Only ±1 octave** (ratios 0.5 / 2.0). The oscillator bank handles any ratio,
  but the STFT's region shift and phase doubling assume the octave.

---

## Build

STM32CubeIDE project (`.ioc` + `.cproject`). Build and flash from the IDE; there is
no external toolchain script. CMSIS-DSP is linked as the prebuilt
`arm_cortexM7lfsp_math` library (`arm_rfft_fast_f32`).

**Optimisation:** the Debug config builds at **`-Og`** (Release at `-Os`), except
**`Core/Src/pitchShiftPV.c` and `Core/Src/pitchShiftSTFT.c` at `-O2`**. These are
per-file settings stored in `.cproject`. Both files need `-O2` to fit their per-hop
budgets, and a `#pragma GCC optimize` does not work under `-Og`.

**Flash:** the H750VB has only **128 KB of flash**, and CMSIS FFT
twiddle/bit-reversal tables dominate `.rodata`.
* The firmware links a 4096, a 2048 and a 512 rfft; the image is **~124 KB**,
  nearly full.
* Both voices use length-specific inits, never the generic
  `arm_rfft_fast_init_f32` (that drags in every size).
* If flash runs out: generate the 2048 tables in RAM at boot, or move to the
  pin-compatible STM32H743VI (2 MB flash).

**Sources:**
* `main.c`: ISR, mix, controls, CubeMX init;
* `pitchShiftSTFT.c`: up voice;
* `pitchShiftPV.c`: down voice;
* `codecSetup.c`: CS4270 register setup;
* `freertos.c` and the CubeMX HAL/startup files.

---

## History

| Approach | Outcome |
|---|---|
| `while(1)` polled 4-state pitch shifter | replaced |
| FreeRTOS phase vocoder (STFT, 4096-pt FFT, peak-shift, formant correction, peak tracking) | too much latency (~130 ms) and "metallic" on the up octave — **removed** |
| Hybrid: granular down + small-FFT peak-shift vocoder up (own task) | up octave still metallic (peak-shift discards attack/body noise) — **removed** |
| Granular both voices, separate engines, WSOLA in a task | good on single notes, warble on chords — **removed in 1.0** |
| Phase-locked STFT with split 4096-analysis / 1536-synthesis + overlap-add | got the low octave accurate, but windowed OLA floored latency at ~35–40 ms — **replaced** |
| Oscillator bank + a low-mixed STFT **residual** layer for attack/air | residual ran ~40 ms behind the oscillators and trailed audibly on transients — **residual removed** |
| 4096 FFT analysis + per-partial tracking + **time-domain oscillator bank** (sines in the ISR), noise floor, attack compensation, long-window split of close pairs with gates, gain staging + output limiter | both voices from the oscillator bank (an engine option until 1.0); the down voice of the release ([`docs/ARCHITECTURE.md` §7](docs/ARCHITECTURE.md#7-down-voice-pitchshiftpvc)) |
| Hybrid: granular up (band-split, 4 heads) + PV down | the granular up voice sounded more like a guitar than the oscillators, but still warbled on chords — **replaced** |
| **STFT phase-vocoder up (identity locking, asymmetric window, quarter rate) + PV down** with bend / chord fixes (motion gate, attack-only boost, per-track amplitude ramps) | `STFT_M` 192 / hop 32 and `BUFFER_SIZE` 32 tuned on hardware; up voice 37 ms |
| **1.0:** two-speed synthesis (192 / 96 split at 800 Hz), minimum-phase FIRs, peak phase bias correction, −130 dB peak floor | up voice ~25 ms to half level, power / octave chords at about the reference octaver's steadiness; palm-mute pitch outliers 28.7 → 9.9 % |

The alternative engines (granular, PV for both voices) and the switched-off
experiments were removed for 1.0. They remain in the git history before
`release_1.0`.
