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
  samples → no output delay) tracks partials by frequency; each partial is
  resynthesised as a sine **in the I2S ISR**, so latency is ~0 on a held note.
  Per-partial EQ restores the timbre the octave shift drags off, and a per-voice
  soft clipper lets the low octave be driven loud.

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

Built to handle chords, which the time-domain engine can't fully. Two stages:

**Analysis + tracking** (`pvTask`, once per `PV_HOP` = 128 samples ≈ 2.7 ms — see
the backlog cap under *Budget*). A **4096-pt FFT** (`PV_ANA`, ~12 Hz bins) resolves
the low drop-tuned harmonics; the window is all past samples so it adds no output
delay. Per bin: magnitude, phase, and **instantaneous frequency from the inter-hop
phase advance** (sub-Hz, independent of the bin grid). Local-max peaks are
**tracked across frames by frequency** into `pvTrk[]` (birth / match / age-out at
`PV_TRK_MISS` … `PV_TRK_KILL` misses), each track carrying a continuous
`{frequency, amplitude, phase}` per voice.

The peak-detection floor is **frequency-weighted** (`PV_FLOOR_TILT`): sensitive
below ~400 Hz, strict above ~2.5 kHz. During a pluck the harmonics build energy
faster than the fundamental and the broadband transient inflates the frame max,
so a flat relative floor lets the harmonics register first — for the **down**
voice that means it briefly halves only `2f0, 3f0…` and sounds an octave high
until `f0` catches up. The tilt catches `f0` early; the strict top end still
kills HF churn. A newly-born track also gets a **wider match tolerance** for its
first `PV_TRK_YOUNG_HOPS` (its frequency estimate is still settling), so it
doesn't lose its peak and get reborn mid-attack.

**Synthesis — oscillator bank, in the ISR.** `pv_read_down()` / `pv_read_up()`
walk a task-built shortlist of the loudest tracks (`pvOscList`, capped at
`PV_OSC_MAX`) and sum one sine each: `phase += freq·ratio`, `amp → target`
(one-pole ramp, `PV_AMP_K`), `Σ amp·sin(phase)` via a DTCM sine LUT. **No
synthesis FFT, no overlap-add window, no ring** — output latency is just the
~1-hop staleness of the parameters, so **~0 for a held note** and ~10–15 ms while
a new note's pitch locks. New tracks are born at phase 0 / amp 0, so the ramp
fades them in click-free and every partial starting at phase 0 makes a natural
pluck transient.

Two refinements keep the shortlist quiet:

* **Per-partial EQ** (`PV_EQ`) — a fixed gain-vs-log-frequency curve per voice
  (`pvEqDn` / `pvEqUp`, built in `pv_init` from `{Hz, gain}` control points),
  applied to each track's target amplitude. The 0.5×/2× shift drags the guitar's
  body/pickup resonances with it; this puts the timbre back (down: sub cut,
  low-mid warmth; up: low-mid boost, progressive HF tame against "chipmunk").
* **Soft clipper** (`pv_softclip`, tanh-Padé) per voice in the ISR — the master
  gain (`PV_OUT_GAIN`) drives into it, catching the peaks from the phase-0
  simultaneous births without hard clipping and adding a little guitar-ish
  saturation.

**Shortlist hysteresis.** A track flickering in/out of `pvOscList` hop-to-hop
would have its phase frozen while out, then jump on re-entry → buzz at the hop
rate. Prior members get a score bonus (`×1.6`) so membership is sticky, and a
re-entering track's phase is advanced by `freq · gap` to catch up. `pvOscDrop`
counts drops for debugging.

**Budget & the backlog cap.** ISR: ~2·`pvOscN` sine evals per sample, hard-capped
at `2·PV_OSC_MAX`. Task: one 4096 FFT + analysis + tracking per hop. The ISR
plays parameters from `pvHopDone`, so if the task falls behind, the latency
*grows monotonically* and never recovers. The drain loop therefore **skips
ahead** when it's more than `PV_MAX_BACKLOG` hops behind: `pvHopDone` jumps to
~1 hop of lag and the next `pv_process_hop` runs a cheap **resync** (FFT +
magnitude/phase, reseed the phase history, return — the skipped hops make the
inter-hop phase delta meaningless). Latency stays bounded at ~`PV_MAX_BACKLOG`
hops **regardless of whether each hop fits its cycle budget** — so `PV_HOP` can
be set smaller than the compute budget on purpose (the analysis then runs "as
fast as the CPU can" and `pvOverrunCnt` climbs steadily, which is fine; what
matters is `pvMaxLag ≈ PV_MAX_BACKLOG` and clean audio). Load-bearing: **both
caches on**, FFT scratch + analysis arrays + sine/EQ LUTs in **DTCM**, poly
`pv_atan2f`, and `pv_sin_lut` / `pv_softclip` forced `always_inline` (at `-O0` a
plain `static inline` becomes a real call per oscillator per sample → ISR
overrun).

Debug globals (non-static, read in the debugger): `pvHopCyc` / `pvHopCycMax`
(last full hop) / `pvMaxLag` (peak lag seen) / `pvOverrunCnt` (backlog-cap
skips) / `pvTrkActive` / `pvOscDrop`.

### Threading

| Context | Priority | Job |
|---|---|---|
| I2S DMA ISR → `processData()` | NVIC 5 | per-sample: pitch engine feed/read, mix, output |
| `wsolaTask` **or** `pvTask` (per `PITCH_ENGINE`) | `osPriorityBelowNormal` / prio 16 | WSOLA searches / phase-vocoder FFT work |
| `defaultTask` → `StartDefaultTask()` | `osPriorityNormal` | pot smoothing every 5 ms, sets `dataReadyFlag` once after `osKernelStart()` |

FPU **flush-to-zero + default-NaN** is set in `main()` and in every task —
otherwise denormals in a note's decay are emulated in software and cause CPU
spikes.

---

## Latency

* **Granular**: per voice ≈ `(GRAIN_BASE + GRAIN_SIZE / 2) / fs`, roughly
  20–35 ms, plus `BUFFER_SIZE / 2 / fs` of I/O buffering.
* **Pitch engine (PV)**: the oscillator bank has **no synthesis-side delay** —
  latency is only the parameter age, bounded by the backlog cap to
  ~`PV_MAX_BACKLOG · PV_HOP / fs` (a few ms at `PV_HOP 128`) and ~0 on a held
  note. What you hear as "attack" is the analysis window filling with the new
  note until its partials cross the peak threshold (2–3 hops); a smaller
  `PV_HOP` / `PV_ANA` shortens it.

The dry path is latency-free (mixed directly in the ISR) for both engines.

---

## Tuning knobs

`PITCH_ENGINE` (`main.h`) selects the engine. The rest are `#define`s at the
top of `main.c` (granular) or `pitchShiftPV.c` (PV).

**Shared** (`main.c`):

| Define | Effect |
|---|---|
| `INPUT_HP_HZ` | input high-pass cutoff (2nd-order Butterworth, **30 Hz**) — DC / subsonic / hum-below-the-lowest-note removed before the engine and the dry. 30 Hz is drop-tuning-neutral; toward 45–55 Hz rejects more mains hum but eats drop-B/C fundamental level. `0` = bypass. |

**Pitch engine** (`pitchShiftPV.c`):

| Define | Effect |
|---|---|
| `PV_OUT_GAIN`, `PV_GAIN_DOWN` / `PV_GAIN_UP` | master × per-voice drive into the soft clipper, by ear. Currently `2.0` master, `1.0 / 1.0` per voice — shape the balance with the EQ curves instead. |
| `PITCH_MIX_MAKEUP` (`main.h`) | wet-only makeup: `1.0f` for PV, `2.0f` for granular. |
| `PV_ANA` | analysis FFT + window, **4096**. Larger = better low-note resolution at **no latency cost** (all past samples), but a new note fills it slower → softer attack. Frequency comes from phase advance, not bins, so a smaller window only costs selectivity. |
| `PV_HOP` | **128** (~2.7 ms). Analysis / param-update period. Smaller → fresher params (faster attack / pitch tracking). Thanks to `PV_MAX_BACKLOG` it can be set *below* the per-hop compute budget — the analysis just runs as fast as the CPU allows and latency stays bounded (`pvOverrunCnt` climbs, which is expected here). |
| `PV_MAX_BACKLOG` | **3**. More than this many hops behind → the drain loop skips ahead to ~1 hop of lag with a phase-history resync, instead of grinding through every stale frame. Bounds latency to ~`PV_MAX_BACKLOG · PV_HOP / fs` no matter the load. `pvOverrunCnt` counts skips (1 at startup normal). |
| `PV_MAX_TRK` / `PV_TRK_TOL_BINS` / `PV_TRK_MISS` / `PV_TRK_KILL` | max tracked partials (64) / steady-state frequency match tolerance in bins (1.0) / *processed*-hops without a match before amp→0 (6) / before the slot frees (18). Resync/skipped hops don't count toward the miss counters. Widen the tolerance if vibrato drops partials; raise the miss counts for noisy input. |
| `PV_TRK_YOUNG_HOPS` / `PV_TRK_YOUNG_TOL` | for the first N hops of a track's life (8 ≈ 21 ms) the match tolerance is `PV_TRK_TOL_BINS · PV_TRK_YOUNG_TOL` (2.5×) — covers the settling frequency estimate of a fresh low partial so it isn't lost and reborn during the attack. `0` = off. |
| `PV_OSC_MAX` | **32** — hard cap on oscillators the ISR synthesises (task keeps the loudest). Too high → I2S callback overruns and the audio hangs. `-O0` tolerates ~20, `-Og` ~32–40. |
| `PV_SIN_N` | sine LUT size (2048) — bigger = less interpolation distortion, more DTCM. Sets timbral purity, not pitch. |
| `PV_AMP_K` | oscillator amplitude ramp (one-pole, **0.1** ≈ 1 ms; ~0.02 ≈ 5 ms softer). Click-free either way thanks to the phase-0 birth. |
| `PV_OSC_NYQ` | shifted-frequency ceiling (3.04 rad/sample) — a partial past it is muted for that voice (alias guard). |
| `PV_PEAK_FLOOR_REL` | base for how loud a bin must be vs the frame max to count as a peak (**0.01**). ISR load is capped by `PV_OSC_MAX` regardless. |
| `PV_FLOOR_TILT` / `PV_FLOOR_LO_HZ` / `PV_FLOOR_HI_HZ` / `PV_FLOOR_LO_MULT` / `PV_FLOOR_HI_MULT` | frequency-weighted peak floor on (1) / full-sensitivity corner (400 Hz) / full-strict corner (2.5 kHz) / floor below `LO_HZ` = `PV_PEAK_FLOOR_REL · 0.02` / above `HI_HZ` = `· 3.0`. Log-interpolated between. `PV_FLOOR_TILT 0` = flat = old behaviour. |
| `PV_EQ` / `PV_EQ_N` / `PV_EQ_FLO_HZ` / `PV_EQ_FHI_HZ` | per-partial "formant" EQ on (1) / LUT points (32) / log-frequency range (25 Hz … 12 kHz). Curve control points `cpDn` / `cpUp` are in `pv_init` — tune by ear. |
| `PV_IRING` | input ring (16384) — past `PV_ANA` + task-burst slack. |
| `PV_TRIG_EXACT` | 1 = exact `atan2f` in analysis instead of the Rajan approximation (A/B test only). |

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

The Debug config builds at **`-Og`** (Release at `-Os`). The H750VB has only
**128 KB of flash**, and CMSIS FFT twiddle/bit-reversal tables dominate
`.rodata`; the PV build has **one** 4096 rfft instance (~40 KB of tables) and
fits. `pv_init` uses length-specific inits, never the generic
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

The *removed* engines are gone from the source. The current pair
(`PITCH_ENGINE_GRANULAR` / `_PV`) is a build-time toggle, not dead code. Notes on
the earlier attempts are in the developer memory.
