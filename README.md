# Purgatory

Firmware for a **polyphonic octave / pitch-shifter guitar pedal** on an STM32H750VB.
It generates a **one-octave-down** and a **one-octave-up** voice from the dry
input in real time and mixes all three under foot-switch-selectable presets.

The pitch shifting is a **granular / delay-line engine with WSOLA grain
alignment** — no FFT. Two earlier approaches (a phase vocoder, and a small-FFT
peak-shift for the up voice) were tried and removed; see *History* below.

Full runtime model, DSP derivations and concurrency analysis:
[`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Hardware

| | |
|---|---|
| MCU | STM32H750VBTx, Cortex-M7 @ 480 MHz, 128 KB flash, 1 MB RAM (D1 512 KB) |
| Audio codec | Cirrus Logic CS4270, I2S2 full-duplex DMA, 48 kHz / 16-bit, config over I2C4 |
| Controls | 9 potentiometers on ADC1 (circular DMA, TIM3-triggered), 2 foot-switches `SW_1` / `SW_2` on GPIOD |
| Caches | D-cache and I-cache **off** (MPU region non-cacheable) → no DMA coherency handling needed |
| Channels | left channel processed, right channel muted |

The 9 pots map to 3 presets × `{ up, dry, down }` gain:

| Foot-switch state | Preset | Pot indices (`controlData[]`) |
|---|---|---|
| neither | Red | up 0, dry 1, down 2 |
| `SW_1` | Blue | up 3, dry 4, down 5 |
| `SW_2` | Green | up 6, dry 7, down 8 |

---

## How it works

All DSP lives in [`Core/Src/main.c`](Core/Src/main.c) (`USER CODE` sections only;
the rest is CubeMX-generated).

### Signal flow

```
                         ┌──────────────── grainBuf[8192] (raw dry history)
 I2S in ──► leftIn ──┬──►│
                     │   └──► 4th-order Butterworth LP ──► grainBufUp[8192]
                     │
                     ├──► grainVoice(grainBuf,  gvsDown)  ──► downOut   (octave down, 0.5×)
                     ├──► grainVoiceUp(grainBufUp, gvsUp)  ──► upOut     (octave up,   2×)
                     │
 I2S out ◄── clamp( leftIn·dry + downOut·oct_down + upOut·oct_up )
```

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
onto waveform *similarity* rather than the loudest stretch — the aim is to stop
it snapping to a side-peak on chords.

The search is **bursty** (a few hundred µs at once), so it does **not** run in
the I2S ISR — it runs in a dedicated low-priority FreeRTOS task (`wsolaTask`).
The ISR, a fixed fraction of a grain *before* each head's wrap
(`WSOLA_TASK_LEAD`), projects that head's anchor positions to the post-wrap state
(partner = the other head, ½ grain away) and posts them; the task computes the
offset into `offXn`; the ISR adopts it (`offX = offXn`) at the wrap
(double-buffered → no click mid-grain). Moving the search off the ISR is what
lets `BUFFER_SIZE` be tiny.

### Threading

| Context | Priority | Job |
|---|---|---|
| I2S DMA ISR → `processData()` | NVIC 5 | per-sample: delay line, both voices, anti-alias biquad, mix, output |
| `wsolaTask` → `StartWsolaTask()` | `osPriorityBelowNormal`, static 2 KB stack | WSOLA cross-correlation searches |
| `defaultTask` → `StartDefaultTask()` | `osPriorityNormal` | pot smoothing every 5 ms, sets `dataReadyFlag` once after `osKernelStart()` |

FPU **flush-to-zero + default-NaN** is set in `main()` and in both tasks —
otherwise denormals in a note's decay are emulated in software and cause CPU
spikes.

---

## Latency

Per voice ≈ `(GRAIN_BASE + GRAIN_SIZE / 2) / fs`, roughly 20–35 ms at the current
settings, plus `BUFFER_SIZE / 2 / fs` of I/O buffering. The dry path is
latency-free (mixed directly in the ISR).

---

## Tuning knobs (`#define`s at the top of `main.c`)

| Define | Effect |
|---|---|
| `BUFFER_SIZE` | I2S DMA block. Smaller = less I/O latency, more ISR overhead. |
| `GRAIN_SIZE_DOWN` / `GRAIN_SIZE_UP_I` | grain length. Larger = less warble, more latency. |
| `GRAIN_BASE_DELAY` / `GRAIN_BASE_UP` | min read distance behind the write head ≈ the voice latency. Must exceed `WSOLA_SEARCH*` (compile-time `#error` guard). |
| `GRAIN_UP_LP_HZ` | anti-alias cutoff for the up voice (brightness vs. aliasing trade-off). |
| `WSOLA_SEARCH` / `WSOLA_SEARCH_UP` | ± search range. Needs to span ~one period of the lowest note to align low tones. |
| `WSOLA_WIN` / `WSOLA_WIN_UP` | correlation window length (≥ lowest period). |
| `WSOLA_WIN_STEP` / `WSOLA_WIN_STEP_UP` | correlation sub-sampling stride. Coarser (**24**) smooths the metric and stops it locking onto side-peaks — this was the fix for the residual warble/dropouts. |
| `WSOLA_TASK_LEAD` | how far before the wrap the search is kicked off (task response headroom). |

Compile-time guards in `main.c` catch `WSOLA_SEARCH*` too large for `GRAIN_BASE*`
and the delay line being too small for the up voice.

---

## Known limitations (by design)

* **No formant correction** — the down octave sounds a bit darker, the up octave
  a bit thinner, than the dry. A tilt/LPC stage could be added later.
* **Polyphony** — a single time-shift cannot phase-align inharmonically related
  notes, so complex chords / wide intervals keep some residual warble. The
  normalised correlation metric reduces it; it does not remove it. (Offset
  smoothing, grain-length dither and a 4-head/75 %-overlap variant were each
  tried against it and reverted.)
* Only ±1 octave (ratios 0.5 / 2.0). Other intervals would need proper
  fractional-rate interpolation.

---

## Build

STM32CubeIDE project (`.ioc` + `.cproject`). CMSIS-DSP is linked as the prebuilt
`arm_cortexM7lfsp_math` library, though `main.c` currently only uses `math.h`
(`sinf` / `cosf` / `M_PI`). Build and flash from the IDE; there is no external
toolchain script.

Non-`main.c` sources: `codecSetup.c` (CS4270 register setup), `freertos.c`,
and the CubeMX HAL/startup files.

---

## History

| Approach | Outcome |
|---|---|
| `while(1)` polled 4-state pitch shifter | replaced |
| FreeRTOS phase vocoder (STFT, 4096-pt FFT, peak-shift, formant correction, peak tracking) | too much latency (~130 ms) and "metallic" on the up octave — **removed** |
| Hybrid: granular down + small-FFT peak-shift vocoder up (own task) | up octave still metallic (peak-shift discards attack/body noise) — **removed** |
| **Granular both voices, separate engines, WSOLA in a task** | current |

The removed engines are gone from the source (they were `#if`-gated dead code).
Notes on why each was dropped are in the developer memory.
