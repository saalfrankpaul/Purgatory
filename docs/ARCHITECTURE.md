# Purgatory — Architecture

Deep-dive companion to [`../README.md`](../README.md). Covers the runtime model,
the DSP algorithms, the concurrency scheme, and the numerical/timing reasoning.

Application code: [`../Core/Src/main.c`](../Core/Src/main.c) (inside the `USER CODE`
regions), [`../Core/Src/pitchShiftPV.c`](../Core/Src/pitchShiftPV.c) and
[`../Core/Src/pitchShiftSTFT.c`](../Core/Src/pitchShiftSTFT.c). Everything else (`SystemClock_Config`, `MX_*_Init`,
`stm32h7xx_it.c`, `freertos.c`, HAL, startup) is CubeMX-generated and unmodified.

---

## 1. System overview

```
              ┌───────────────────────── STM32H750VB @ 480 MHz ──────────────────────────┐
   guitar ──► │ CS4270 ──I2S2(SPI2)── SAI/I2S RX ─DMA1_S1─┐                               │
   in         │        ◄─I2S2───────── I2S TX     ─DMA1_S0─┤   adcData[32] / dacData[32]  │
              │                                            │   (ping-pong, half+full IRQ) │
              │   9 pots ──ADC1──DMA2_S0(circular)──────────┤   potData[9]                 │
              │   TIM3 (100 Hz) ──TRGO──► ADC1 trigger      │                             │
              │   2 foot-switches ── GPIOD (polled)         │                             │
              │   CS4270 config ── I2C4 (once, at boot)     │                             │
              └────────────────────────────────────────────┴─────────────────────────────┘
```

* **Three pitch-engine configurations, compile-time selectable** via
  `PITCH_ENGINE` in [`../Core/Inc/main.h`](../Core/Inc/main.h):
  `PITCH_ENGINE_HYBRID` (**default**: STFT phase-vocoder up voice, §7b, + the
  oscillator-bank down voice, §7), `PITCH_ENGINE_PV` (oscillator bank for both
  voices, §7) or `PITCH_ENGINE_GRANULAR` (2-head granular + WSOLA, §5–§6). The
  `PE_*` macros in `main.h` derive which engine renders which voice; only those
  are compiled in. §2–§4 and §8 are common.
* **Sample rate** 48 kHz nominal (`SAMPLERATE 47991` is the actual rate the PLL
  yields, used only for filter coefficients).
* **Only the left channel** is processed; the right channel is written as 0 and
  the CS4270's DAC B is muted (−127.5 dB).
* **Data path width**: `int16` on the wire, `float` internally.

### 1.1 Clock / memory

| | |
|---|---|
| SYSCLK / CPU | 480 MHz (HSE 8 MHz → PLL1 ×120 / P=2) |
| AXI / AHB (`HCLK`) | 240 MHz — this is what the AXI SRAM (`RAM_D1`) runs at |
| Flash | 128 KB @ `FLASH_LATENCY_4` |
| RAM — general | AXI SRAM `RAM_D1` (0x2400_0000, 512 KB) — output rings, `pvInRing`, task stacks, everything else |
| RAM — FFT buffers of both engines | **DTCM** (0x2000_0000, 128 KB) — 0-wait-state, off the AXI bus, no cache-miss latency (§7.8, §7b.8); ~123 KB used in the hybrid |
| RAM — DMA buffers | 256-byte `.dma_buffer` region in `RAM_D1`, MPU-marked non-cacheable |
| I-cache | **ON** |
| D-cache | **ON** |

### 1.2 Caches and the DMA-coherency carve-out

`MPU_Config()` installs two regions and enables the MPU with the privileged
default background map:

* **Region 0** — the top half of the external-memory space
  (0x6000_0000–0xDFFF_FFFF, all unused) as `NO_ACCESS`.
* **Region 1** — the 256-byte `.dma_buffer` section (`_sdma_buffer`, holds
  `adcData` / `dacData` / `potData`) as **Normal, non-cacheable** (`TEX=1, C=0,
  B=0`), higher priority than the background map.

Everything else (Flash, the rest of SRAM) keeps the Cortex-M7 default attributes
= Normal cacheable, so with **both caches on**:

* **I-cache** removes the 4-wait-state Flash stall on the phase vocoder's branchy
  FFT / trig loops.
* **D-cache** makes AXI-SRAM data access ~1 cycle instead of several — an FFT is
  memory-bound, so this is what lets the `PV_ANA 4096` buffers that don't fit in
  DTCM still stream fast from AXI-SRAM.
* The **only** DMA targets are the three buffers in the non-cacheable region, so
  there is no `SCB_CleanInvalidateDCache` maintenance anywhere and no class of
  stale-data bugs. `.dma_buffer` is `NOLOAD`; `main()` `memset`s it before
  starting the DMA.
* The engines keep their **FFT scratch + per-bin arrays** (`pvFrame`, `pvSpec`,
  `pvMag2`, the sine LUT; the STFT's `fbuf` / `spec` / `Y`, window and FFT
  tables) in **DTCM** — single-cycle, no cache-miss/eviction cost during the
  strided FFT passes (§7.8, §7b.8).
* **The FPU matters a lot.** The FFTs are CMSIS `arm_rfft_fast_f32`; everything
  else is plain `float` + `math.h`.

---

## 2. Peripheral / DMA topology

| Peripheral | DMA | Mode | NVIC prio | Role |
|---|---|---|---|---|
| I2S2 (SPI2) TX | DMA1_Stream0 | circular | **5** | codec playback, `dacData[BUFFER_SIZE]` |
| I2S2 (SPI2) RX | DMA1_Stream1 | circular | **5** | codec capture, `adcData[BUFFER_SIZE]` |
| ADC1 (9 ch) | DMA2_Stream0 | circular | low | `potData[9]`, free-running |
| I2C4 | — (blocking) | — | — | CS4270 register setup, once at boot |
| TIM3 | — | — | — | 100 Hz update event → `TRGO` → ADC1 external trigger |

The I2S is started once with
`HAL_I2SEx_TransmitReceive_DMA(&hi2s2, dacData, adcData, BUFFER_SIZE)` and runs
forever. The DMA is circular over the full `BUFFER_SIZE` (**32** `int16` slots),
and the HAL raises two callbacks per lap:

* `HAL_I2SEx_TxRxHalfCpltCallback` → first half ready
* `HAL_I2SEx_TxRxCpltCallback` → second half ready

Each sets `inBufPtr` / `outBufPtr` to the correct half and calls `processData()`.
So `processData()` runs every `BUFFER_SIZE/2 = 16` slots (8 stereo frames) ≈
**~167 µs**, and processes `n < (BUFFER_SIZE/2) - 1` stepping `n += 2` — **8
left-channel samples** per call over the interleaved stereo buffer. The block
was 8 slots (2 frames, ~42 µs) until the hybrid engine: the per-callback cost
(ISR entry, HAL, preset pick, every oscillator's state loaded and stored once
per block) then took ~46 % of the CPU with ~50 oscillators and starved the
tasks; at 32 slots the ISR takes ~25 % for +~0.25 ms of I/O latency.

**I2S pin drive strength.** `PC6 = I2S2_MCK` carries the codec master clock at
~12 MHz (256·Fs). CubeMX defaults the I2S GPIOs to `GPIO_SPEED_FREQ_LOW`
(≈ 12 MHz ceiling, less under load) — too slow for MCK, which then reaches the
CS4270 slew-limited/jittery and its delta-sigma converters produce **idle tones**
(a constant low hum). `HAL_I2S_MspInit`'s `USER CODE BEGIN SPI2_MspInit 1` block
re-asserts the pins at `GPIO_SPEED_FREQ_VERY_HIGH` (survives an `.ioc` regen —
still worth fixing the pin speed in CubeMX too).

---

## 3. Interrupt priority & FreeRTOS boundary

`configPRIO_BITS = 4`, `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`.

```
 urgency
   high   0  ── (unused)
          …
          4  ── faults / non-kernel-aware ISRs would go here
   ─────  5  ── I2S DMA1_Stream0/1   ← configMAX_SYSCALL level
          …      • may call *FromISR APIs
          …      • IS masked by taskENTER_CRITICAL / portSET_INTERRUPT_MASK
          15 ── PendSV, SysTick (kernel)
   low
```

The I2S ISR sits **exactly at** the max-syscall level. That is deliberate:

* it is allowed to call `vTaskNotifyGiveFromISR` / `portYIELD_FROM_ISR`;
* `taskENTER_CRITICAL()` (BASEPRI ← 5) **does** mask it, so the search task can
  take a consistent snapshot of a job posted by the ISR (§5.3).

The ADC DMA IRQ is at a lower urgency and does no application work
(`HAL_DMA_IRQHandler` only); `potData` is just refreshed in place.

---

## 4. Execution model — three contexts

Shown for `PITCH_ENGINE_GRANULAR`. With `PITCH_ENGINE_PV` the middle context is
`pvTask` instead of `wsolaTask`, and the ISR feeds the input block
(`inputSample` + `pv_write` per sample), renders both voices once
(`pv_render`, §7.5b), then mixes. With `PITCH_ENGINE_HYBRID` (default) there are
two engine tasks, `stftTask` (prio 17, §7b.3) above `pvTask` (prio 16); per input
sample the ISR also calls `stft_process` (decimate, read the overlap-add ring,
interpolate → up voice), and `pv_render` renders the down voice only.
`defaultTask` and the I/O framing are identical.

```
┌─ I2S DMA IRQ (prio 5, ~167 µs period) ───────────────────────────────────────┐
│ processData()                                                                │
│   pick preset from foot-switches                                             │
│   for each of 8 samples:                                                     │
│     leftIn = HP 30 Hz (INPUT_HP_HZ)   ── DC / subsonic / hum out             │
│     grainBuf[grainWrite]     = leftIn                                        │
│     downOut = grainVoice(grainBuf, gvsDown)          ── may post a WSOLA job  │
│     grainBufUp[grainWrite]   = 4th-order Butterworth LP 2 kHz  (leftIn)       │
│     upOut  = grainVoiceUp(grainBufUp, gvsUp)         ── may post a WSOLA job  │
│     grainBufCorr[grainWrite] = 2nd-order Butterworth LP 160 Hz (leftIn)       │
│     grainWrite = (grainWrite+1) & 8191                                       │
│     ramp dryS/downS/upS → targets; clamp NaN/Inf                            │
│     out = leftIn·2·dryS + downOut·downS·MAKEUP_DN + upOut·upS·MAKEUP_UP       │
│   portYIELD_FROM_ISR(wsWoken)                                                │
└─────────────────────────────────────────────────────────────────────────────┘
        │ vTaskNotifyGiveFromISR (when a grain is ~WSOLA_TASK_LEAD from wrapping)
        ▼
┌─ wsolaTask (osPriorityBelowNormal, static 2 KB stack) ───────────────────────┐
│ for(;;):                                                                     │
│   ulTaskNotifyTake(pdTRUE, portMAX_DELAY)                                     │
│   for each of the 4 heads (down A/B, up A/B):                                 │
│     wsTake()  → critical-section snapshot of {rSelf, rRef, pend}              │
│     if pending: gvsX.offXn = grainWsolaSearch[Up](grainBufCorr, rSelf, rRef)  │
└─────────────────────────────────────────────────────────────────────────────┘

┌─ defaultTask (osPriorityNormal, 1 KB stack, 5 ms period) ────────────────────┐
│ once: dataReadyFlag = 1                                                      │
│ loop every 5 ms (osDelayUntil):                                              │
│   read potData[9] → EMA (α = 0, i.e. pass-through) → dead-zone below 0.055   │
│   taskENTER_CRITICAL(); controlData[9] = new; taskEXIT_CRITICAL()            │
└─────────────────────────────────────────────────────────────────────────────┘
```

### 4.1 Startup ordering

`main()` → `MX_*_Init` → `Codec_Init` (I2C, blocking) →
`HAL_I2SEx_TransmitReceive_DMA` (DMA starts, callbacks begin firing but
`dataReadyFlag == 0` so `processData` returns immediately) →
`HAL_ADC_Start_DMA` → `HAL_TIM_Base_Start` → `audioEngineInit()` →
`osKernelInitialize` → `osThreadNew(defaultTask)` + `osThreadNew(wsolaTask)` (or
`pv_start_task()` for `PITCH_ENGINE_PV`; `pv_start_task()` + `stft_start_task()`
for `PITCH_ENGINE_HYBRID`, after `pv_init` / `stft_init` in `audioEngineInit`) →
`osKernelStart()`.

`dataReadyFlag` is raised **inside `StartDefaultTask`**, not in `main()`.
Rationale: if audio were enabled before the scheduler is running, the first
`vTaskNotifyGiveFromISR` / `portYIELD_FROM_ISR` would fault (no task context, no
PendSV). Deferring the flag guarantees the RTOS is live before any grain can
wrap.

### 4.2 FPU flush-to-zero

`FPSCR |= (3 << 24)` (FZ + DN) is set in three places: `main()`'s `SysInit`,
`StartDefaultTask`, and the pitch tasks (`StartWsolaTask` / `StartPvTask` /
`StartStftTask`).
FreeRTOS lazily stacks the FPU context
per task, so each task must set it once. Without FTZ, denormal `float`s — which
appear naturally in a plucked note's exponential decay — trap into a slow
software path and cause periodic CPU spikes that were audible as dropouts in an
earlier iteration.

---

## 5. Granular pitch-shift engine

### 5.1 The delay line and the two-head model

```
grainBuf[8192]      raw dry history, written at grainWrite every sample     (down-voice grain playback)
grainBufUp[8192]    4th-order Butterworth LP @ 2 kHz, same write index      (up-voice grain playback)
grainBufCorr[8192]  2nd-order Butterworth LP @ WSOLA_SEARCH_LP_HZ (160 Hz)  (WSOLA search only, both voices — §6.2)
```

Both are ring buffers of power-of-two length, wrapped with `& (SIZE-1)`.
`grainWrite` advances one slot per processed sample and is the single clock that
everything else is phrased relative to.

A **voice** (`GrainVoiceState`) resynthesises pitched audio with **two read
heads** (`phA`, `phB`) held **half a grain apart** in phase. Head A is weighted
by a Hann window `eA = grainEnv[phA·N] = sin²(π·phA)`, head B by the complement
`eB = 1 − eA = cos²(π·phA)`, so the two weights sum to exactly 1 (equal-power
crossfade) and the output has no amplitude ripple.

```
rA   = grainWrite − (GRAIN_BASE + phA·grainSize) + offA
rB   = grainWrite − (GRAIN_BASE + phB·grainSize) + offB
eA   = grainEnv[ (phA·GRAIN_ENV_SIZE) & (GRAIN_ENV_SIZE−1) ]
out  = eA·read(rA) + (1−eA)·read(rB)
```

A single grain restart is therefore always masked by the *other* head sitting at
its window peak (`eX ≈ 1`), so the seam itself is inaudible on clean single
notes. What it cannot hide is a chord note that WSOLA failed to lock — that note
is discontinuous at the seam and warbles once per grain (see §11).

`read()` is 4-point Catmull-Rom interpolation (`grainReadAt`). Catmull-Rom was
chosen over linear because linear interpolation has a built-in low-pass that
*masked* granular artefacts — useful as a crutch, misleading while tuning.

### 5.2 Phase / rate — why down and up need different code

The read pointer moves at `d(rA)/dsample = 1 − rate·grainSize`. `rate` is the
per-sample phase increment:

| | `rate` | phase | wrap | grain jump on wrap | read speed |
|---|---|---|---|---|---|
| **down** (`grainVoice`) | `(1 − 0.5)/GRAIN_SIZE_DOWN` > 0 | 0 → 1 | at ≥ 1 | **forward** (restart ≈ `grainWrite − GRAIN_BASE_DELAY`) | 0.5× |
| **up** (`grainVoiceUp`) | `(1 − 2.0)/GRAIN_SIZE_UP` < 0 | 1 → 0 | at < 0 | **backward** (restart ≈ `grainWrite − GRAIN_BASE_UP − GRAIN_SIZE_UP`) | 2× |

The down grain restarts *near* the write head; the up grain restarts *a full
grain further back* (because after its wrap `phA ≈ 1`, so `phA·grainSize ≈
grainSize`). That single fact forces two separate voice functions and — more
importantly — two different **WSOLA anchor formulas** (§6.2). An earlier version
shared one `grainVoice` for both and searched at `grainWrite − BASE` for the up
voice too; the up grain was actually landing `GRAIN_SIZE_UP` samples away from
where WSOLA aligned it → phase-mismatched crossfades → warble that got worse the
lower you played.

### 5.3 Grain geometry and latency

Over one grain the read head sweeps `rA − grainWrite` across an interval of
width `grainSize`, sitting on average `GRAIN_BASE + grainSize/2` behind the write
pointer. So:

```
latency ≈ (GRAIN_BASE + grainSize/2) / fs   per wet voice
        + (BUFFER_SIZE/2) / fs              I/O buffering
```

The dry path has **zero** added latency — it is `leftIn` mixed straight through
in the ISR.

Current values: down `(820 + 512)/48k ≈ 28 ms`, up `(1000 + 1000)/48k ≈ 42 ms`,
plus ~0.7 ms I/O. Bigger grains → fewer crossfades → less warble, but more
latency; this is the fundamental knob.

### 5.4 Anti-aliasing on the up voice

Reading `grainBufUp` at 2× shifts everything up an octave, so any source content
above `fs/4` (≈ 12 kHz) would alias down into the audible band. `grainBufUp` is
therefore a **low-passed copy** of the input: a 4th-order Butterworth
(`GRAIN_UP_LP_HZ = 2 kHz`) built as two cascaded RBJ biquads in Direct-Form-II-
transposed, coefficients computed once in `audioEngineInit` with the two
Butterworth pole-Q values (0.5412, 1.3066). A `+1e-18` bias on the biquad input
keeps the filter state out of denormal range. The down voice reads at 0.5× and
never aliases, so its *playback* reads `grainBuf` raw — but its *search*, like
the up voice's, correlates on the 160 Hz-filtered `grainBufCorr` (§6.2).

---

## 6. WSOLA grain alignment

### 6.1 The problem

Fixed grain jumps produce a periodic detune / "warble": the two crossfading
heads read the recording at points that are `grainSize/2` apart, and unless that
gap is an integer number of pitch periods, the heads are out of phase where they
overlap. WSOLA (Waveform-Similarity Overlap-Add) fixes this by, on every grain
restart, **searching for the jump offset that makes the new head phase-align with
its partner**, via cross-correlation.

### 6.2 The search

`grainWsolaSearch(buf, rBase, rRef)` — for the **down** voice:

* `rBase` = where the restarting head lands (its position with `off = 0`)
* `rRef` = the partner head's current position
* sweep `o ∈ [−WSOLA_SEARCH, +WSOLA_SEARCH]` step `WSOLA_STEP`, maximise
  `grainCorr(buf, rBase + o, rRef)` (backward-windowed over `WSOLA_WIN`,
  sub-sampled by `WSOLA_WIN_STEP`)
* refine the winning `o` with a 3-point parabola for sub-sample precision
* return `o` — this becomes the head's `offX`

`grainWsolaSearchUp` is the same idea with the up-voice constants, plus a
**two-stage** search (coarse `WSOLA_COARSE_UP` then fine `WSOLA_FINE_UP` around
the coarse peak) to keep the operation count down (~66 correlations vs ~137 for a
flat sweep of the wider `WSOLA_SEARCH_UP` range).

The correlation is **normalised**:
`grainCorr = Σ(a·b) / √(Σa²·Σb²)` ∈ [−1, 1]. Being level-independent, the search
locks onto the best *waveform similarity* rather than the loudest region. A
near-silent window returns `−2` (never selected); the search returns offset `0`
(neutral) when the best score over the whole range is still ≤ 0. Cost: one
`sqrtf` + divide per correlation, absorbed by `wsolaTask` having plenty of
headroom.

**Both searches run on `grainBufCorr`, not the playback buffers.** `grainBufCorr`
is a heavily low-passed copy of the input (2nd-order Butterworth,
`WSOLA_SEARCH_LP_HZ`, one biquad in the ISR alongside the up-voice filter). On a
chord, the wideband cross-correlation has one strong peak per note period and
the "best" one flips between candidates frame to frame — that's the erratic
jumping. Stripping the high harmonics collapses the correlation toward the
single strongest low periodicity (usually the bass note), so the chosen offset
stays put. Playback is untouched — only the alignment decision sees the filtered
signal, and since both anchors (`rSelf`, `rRef`) read the *same* filtered buffer,
the filter's group delay is common-mode and cancels in the offset. The cutoff is
a guitar compromise: 160 Hz passes the chord bass fundamentals (drop-D 73 Hz up
to high barre chords ~165 Hz) with the harmonic collision zone above already
rolling off, while single mid notes still track. Lower → more chord stability,
worse high single-note tracking.

`WSOLA_WIN*` must span at least one period of the lowest note (~585 samples for
open low E). `WSOLA_SEARCH*` must be able to shift by ~one period so it can find
*any* alignment — and, by the `#error` guards, must stay below `GRAIN_BASE*` so
the search never reads past the write pointer.

**`WSOLA_WIN_STEP` turned out to be a sensitive parameter.** A fine stride
makes the correlation metric jagged and prone to locking onto a side-peak; a
coarse stride (**24**) smooths it and was the fix for the last residual
warble/dropouts on single notes. It's a crude decimation-without-anti-alias
low-pass on the metric — `grainBufCorr` does the same job properly, so
`WSOLA_WIN_STEP` may be a candidate to dial finer again.

**Chord warble** is inherent to a single-lag time-shift on polyphonic material —
the normalised metric and the `grainBufCorr` search low-pass are the two
mitigations in place; the failure-mode table covers what else was tried.

### 6.3 Offloading the search to a task

The search is a burst of a few thousand cache-cold multiply-accumulates —
hundreds of µs at once. Running it in the I2S ISR set a floor on how small
`BUFFER_SIZE` could be. So it runs in `wsolaTask` instead:

**Post (ISR, `wsolaArm`)** — per head (A and B of each voice), when that head is
within `WSOLA_TASK_LEAD` of wrapping and its `armX` is set:

1. project `Gw = grainWrite + dToWrap·grainSize` (grainWrite *at* the wrap)
2. write `rSelf = Gw − baseDelay − selfPh·grainSize` and
   `rRef  = Gw − baseDelay − 0.5·grainSize + partnerOff` (partner = the other head)
3. clear `armX`, set `pendX = 1`, `vTaskNotifyGiveFromISR(wsolaTask)`

**Compute (task)** — `ulTaskNotifyTake(pdTRUE)` wakes it; for each of the 4 heads
(down A/B, up A/B) it takes a critical-section snapshot (`wsTake`) of
`{rSelf, rRef, pend}`, runs the search, and writes into `gvsX.offXn`.

**Adopt (ISR)** — at the actual wrap, `grainVoice[Up]` does
`v->offX = v->offXn` and re-arms. `offXn`/`offX` is a **double buffer**: the
task writes `offXn` whenever it finishes; the ISR only latches it into the live
`offX` at the wrap, so a mid-grain arrival can never jump the read pointer
while the head's window ≠ 0 (that would click).

**Why the projection is sound.** `rSelf` and `rRef` are both `Gw − baseDelay −
…`; the `Gw` term cancels in `rSelf − rRef`, and the search only cares about that
difference. The partner head is always at phase 0.5 at the moment the self head
wraps (equal rates, half-grain offset, and it cannot wrap inside the lead
window), so `rRef`'s `0.5·grainSize` is exact. And `rA(t) − rB(t)` is constant
across the whole grain, so an alignment established for the wrap instant holds
for the entire crossfade — regardless of *when* the task actually computed it.

**Known soft spot (accepted).** The projection uses `dToWrap · grainSize`, which
for the down voice is ~half the true sample distance to the wrap
(`dToWrap / rate = 2·dToWrap·grainSize`). `rRef` then references audio ~200
samples stale. On a few notes this shows up as a faint ~1 Hz flutter. Making the
projection exact, or searching exactly at the wrap in the task with a
grace-window latch, were both tried and both regressed the perceived sound in
other ways; the current form is the one that sounded right.

### 6.4 Read safety

All eight anchors are **absolute ring indices into already-written history**. The
task reads them (via the critical-section snapshot) some time after the ISR
posted them, but `grainWrite` only ever advances, and the `#error` guards keep
`rSelf ± WSOLA_SEARCH` strictly behind the point where `grainWrite` was when the
job was posted. So the search can never read a slot that has not been written
this lap. No lock on the buffers themselves is needed.

---

## 7. Phase-vocoder engine (`pitchShiftPV.c`)

Compiled with `PITCH_ENGINE_PV` (both voices) or `PITCH_ENGINE_HYBRID` (down
voice only; the up voice is the STFT of §7b, `PE_PV_UP` 0) in
[`../Core/Inc/main.h`](../Core/Inc/main.h). The granular block in `main.c` is then
`#if`'d out, and `audioEngineInit` / `processData` / the RTOS thread creation take
their PV branches instead. Everything below lives in `pitchShiftPV.c`, wrapped in
`#if PE_PV`.

The numbers quoted in this section come from hardware recordings (dry input +
octave output, analysed offline) and from an offline replay of the tracker on
those recordings; see §7.9.

### 7.1 Why this shape

The granular engine time-shifts one lag for the whole signal; on a chord no
single lag aligns every note (§6.2, §11). Per-partial tracking handles polyphony
natively. Analysis is a phase vocoder (4096 FFT, instantaneous frequency per
peak); synthesis is additive (an oscillator per tracked partial). The long
analysis window resolves low drop-tuned harmonics but, being all past samples,
costs no output latency — only the ~1-hop staleness of the parameters. What it
does cost is the **window fill** at a note's start (§7.5).

### 7.2 Data flow

```
 ISR (processData, per I2S block)        pvTask (prio 16, static 6 KB stack)
 ────────────────────────────────        ──────────────────────────────────
 per input sample: pv_write(in)          ulTaskNotifyTake(pdTRUE, ∞)
   pvInRing[pvW++ & 16383] = in          while (pvHopDone != pvHopReady):
   every PV_HOP'th sample:                 if lag > PV_MAX_BACKLOG: skip ahead (resync)
     pvHopReady++                          pv_process_hop(pvHopDone·PV_HOP):
     vTaskNotifyGiveFromISR ───────►         4096 analysis FFT, |X|², noise level
                                             long-window feed (+ refresh every 16 hops)
 once per block: pv_render(dn, up, ns)       peaks (+ close-pair split / injection)
   per listed track and voice:               match / birth / kill pvTrk[]
     oAm += (oTg−oAm)·oK                     oFr*, oTg*, oK (attack comp, EQ)
     oPh += oFr; wrap; Σ += oAm·sin_lut      pvOscList = loudest ≤ PV_OSC_MAX
   gain, clipper statistics, soft clip   ◄──────────────────────── params
```

`pv_woken_take()` hands the accumulated `xHigherPriorityTaskWoken` back to
`processData`, folded into the same `portYIELD_FROM_ISR` the granular path uses.

### 7.3 Parameters

| | value | |
|---|---|---|
| `PV_ANA` | **4096** (~12 Hz/bin) | analysis FFT + Hann. Drop-tuned low strings need ~4096 to be resolved at all. All past samples → no output latency, but a new note takes ~half the window (~43 ms) to reach half level (§7.5). |
| `PV_HOP` | **128** (~2.7 ms) | analysis period, power of two. Must fit its cycle budget (~1.28 M cycles at 480 MHz): then `pvDiag.lagMax` is 1 and the parameters are ~1 hop old. |
| `PV_MAX_BACKLOG` | 3 | drain-loop skip-ahead threshold (§7.7) — a safety net, not an operating mode. |
| `PV_PEAK_FLOOR_REL`, `PV_FLOOR_*` | 0.01; 50 Hz / 2.5 kHz; ×0.01 / ×3 | frequency-weighted relative floor (§7.4) |
| `PV_NOISE_REL` / `PV_ABS_FLOOR_AMP` / `PV_BIRTH_HYST` | 5 / 1e-4 (−80 dBFS) / 2 | noise floor and birth hysteresis (§7.4) |
| `PV_HIRES_SPLIT`, `PV_HR_*`, `PV_INJECT_LIMIT`, `PV_STOP_*` | on | close-pair split and its gates, incl. the motion gate `PV_HR_MOTION_*` (0.2 bins / 0.25 / hold 8 refreshes) (§7.5d) |
| `PV_MAX_TRK` / `PV_TRK_TOL_BINS` / `PV_TRK_MISS` / `PV_TRK_KILL` | 64 / 1.0 / 6 / 18 | tracks / match tolerance (bins) / processed hops without a match before amplitude → 0 / before the slot is freed |
| `PV_TRK_YOUNG_HOPS` / `PV_TRK_YOUNG_TOL` | 16 / 3.0 | wider match tolerance during a partial's first hops |
| `PV_BIRTH_PHASE` | 1 | new oscillators start at the partial's measured phase (§7.5) |
| `PV_ATTACK_COMP`, `PV_AC_*` | 1; cap 10, from ratio 1.15, until 90 % fill | attack compensation (§7.5) |
| `PV_AC_ONSET_RISE` / `_LAG` / `_HOPS` | 1.4 (+3 dB) / 4 hops / 32 hops | attack detector: strongest bin up by RISE within LAG hops; tracks born within HOPS of it count as attack partials (attack compensation, fast ramp) |
| `PV_OSC_MAX` | 64 (= `PV_MAX_TRK`) | oscillators the ISR runs (the loudest tracks) — hard cap on ISR load. With 32, bends overflowed the shortlist (dropped tracks stop dead, re-entering ones restart) → clicks. |
| `PV_SIN_N` | 2048 | sine LUT (linear interpolation, error ~−130 dB) |
| `PV_AMP_K` / `PV_AMP_K_SLOW` / `PV_AMP_FAST_HOPS` | 0.1 (~1 ms) / 0.004 (~5 ms) / 24 hops | per-track amplitude one-pole `oK`: fast only during the first ~64 ms of a track born at an attack, slow otherwise (§7.5); new oscillators start at amplitude 0, so no click |
| `PV_OSC_NYQ` | 3.04 rad/sample | a partial shifted past this is muted for that voice |
| `PV_OUT_GAIN` / `PV_GAIN_DOWN` / `PV_GAIN_UP` | 1.0 / 1.0 / 1.0 | drive into the per-voice soft clipper (§9) |
| `PV_EQ`, `PV_EQ_*` | **off** (0); 32 points, 25 Hz … 12 kHz | per-partial EQ (§7.5c) |
| `PV_TRIG_EXACT` | 0 | 1 = libm `atan2f` instead of the polynomial (A/B) |

### 7.4 Analysis — once per hop

The frame ending at `pvHopDone·PV_HOP` is windowed (periodic Hann) and
transformed (`arm_rfft_fast_f32`, `PV_ANA`). Then:

* **|X|² for every bin** (DC and Nyquist forced to 0) and the frame maximum. No
  sqrt or phase per bin — that was the hop's main cost: computing |X|, `atan2`
  and the instantaneous frequency for all 2049 bins took ~3.4 M cycles at `-Og`
  against a budget of ~1.28 M, so the backlog cap skipped about two hops in three
  (parameters several hops old, tracking updated only every few hops).
* **Noise level** = median of 64 bins spread over the spectrum (a chord leaves
  most bins at the noise). A peak must exceed it by `PV_NOISE_REL` (amplitude),
  and at least `PV_ABS_FLOOR_AMP`. Without it the relative floor sank with the
  noise in silence: ~43 phantom tracks alive (replay). **Birth hysteresis:** a peak
  may continue a track down to that floor but must be `PV_BIRTH_HYST`× above it to
  start one (hardware: births/deaths kept climbing in silence before).
* **Peaks**: local maximum over ±2 bins and above
  `max(maxMag²·pvBinFloor[k], noise floor)`. `pvBinFloor` is the
  frequency-weighted relative floor (`PV_FLOOR_TILT`): sensitive low (catch `f0`
  early — otherwise the down voice halves only `2f0, 3f0 …` and sounds an octave
  high during the attack), strict high (kills HF churn).
* **Per peak only**: parabolic refine of the amplitude on √|X|² of bins k−1..k+1
  (lobe-corrected, `pv_hann_lobe`); **instantaneous frequency** from the phase
  advance over one hop, `arg(S_k·conj(Sprev_k)) − k·PV_EXP_ADV` wrapped, divided
  by `PV_HOP` (sub-bin exact); **phase at the frame start**
  `arg(S_k) − (ω − ω_k)·PV_ANA/2` (for the birth phase). `pv_atan2f` is an
  Abramowitz & Stegun 4.4.49 polynomial (~1e-7 rad in float); the earlier Rajan
  approximation's ~0.0015 rad error was ~0.1 Hz of per-hop frequency jitter, and
  newlib-nano's `atan2f` is slow.
* The previous spectrum is kept (`pvPrevSpec`) for the next hop's phase advance;
  a resync hop (§7.7) only refreshes it.

### 7.5 Tracking — once per hop

1. **Match** each peak to the nearest active track within `PV_TRK_TOL_BINS`
   (1 bin), or `·PV_TRK_YOUNG_TOL` during a track's first `PV_TRK_YOUNG_HOPS` (a
   fresh low partial's estimate jitters until the window fills). Unmatched peak
   → **birth** (if it passes the birth hysteresis): amplitude 0, phase per
   `PV_BIRTH_PHASE`, `__DMB()`, then `active = 1`. Unmatched track → `miss++`; at
   `miss > PV_TRK_MISS` its target goes to 0 (the ISR rings it down), at
   `PV_TRK_KILL` the slot is freed.
2. **Birth phase** (`PV_BIRTH_PHASE 1`): the input phase at the sample the ISR is
   about to play, `θ = φ0 + ω·(pvW − frameStart)`, continued as `cos(ratio·θ)`.
   With phase 0 for every partial, all partials of a strum peaked together in the
   first sample. (The clipper peaks seen on strums turned out to be gain
   staging, §9, not this — but natural phase relations are kept.)
3. **Attack compensation** (`PV_ATTACK_COMP`). A Hann window that has seen a new
   note for a fraction x of its length shows `r(x) = x − sin(2πx)/(2π)` of the
   final magnitude (−40 dB at 10 ms, −22 dB at 20 ms, −6 dB at 43 ms). For a
   partial born last hop, the magnitude ratio of its first two hops gives x (table
   `pvAcG`; a steady partial has ratio 1, ratios below `PV_AC_G_MIN` are not
   treated as a fill); from then on its target is divided by `r(x)` (capped at
   `PV_AC_MAX`) and x advances one hop per hop until `PV_AC_X_END`. Hardware: the
   delay of the up voice to half level, over the dry, went from ~47 ms to ~26 ms.
   **Only partials of a real attack** are compensated (`acArm`, born within
   `PV_AC_ONSET_HOPS` of the attack detector firing): partials re-born mid-note
   by bends or vibrato also show a rising magnitude and burst by up to +20 dB
   otherwise (bend re-amp).
4. **Targets** per live track: `oFrDn = freq·0.5`, `oFrUp = freq·2` (0 = muted
   past `PV_OSC_NYQ`), `oTg* = amp·PV_AMP_SCALE` (·attack comp) `·pv_eq_lut()`.
5. **Amplitude ramp** `oK` per track: `PV_AMP_K` (~1 ms) for the first
   `PV_AMP_FAST_HOPS` of a track born at an attack (`onsetBorn`), `PV_AMP_K_SLOW`
   (~5 ms) for everything else. With one fast ramp for all, partials born or
   dying mid-chord (and short-lived junk tracks) switched in ~1 ms — crackle on
   chords and power chords; a global fast/slow switch instead clicked in palm
   mutes. Per-track fixes both (chord re-amps against the reference octaver).
6. **Shortlist** `pvOscList`: the ≤ `PV_OSC_MAX` tracks with the highest
   `max(oTg*, oAm*)`; last hop's members get ×1.6 (hysteresis); a track re-entering
   the list has its phase advanced over the hops it sat out. List and `pvOscN`
   are published together inside `taskENTER_CRITICAL()` (§7.7).

The task only writes `oFr*`, `oTg*`, `active`, `pvOscList`/`pvOscN`, and (at
birth, before `active`, or on list re-entry) `oPh*`/`oAm*`.

**Latency in practice.** The window fill dominates: on hardware the up voice
reaches half its level ~40–48 ms after the dry without attack compensation and
~26 ms with it, at every pitch (it is the same fill law). Low notes feel later
because their own attack is slower and their harmonics (only f0 apart) need
~25–50 ms of signal to be resolvable at all. The parameter age (~1 hop) and the
I/O (~0.6 ms incl. the codec filters) are small next to that.

### 7.5b Synthesis — the oscillator bank, in the ISR

`processData` first feeds the whole input block (`pv_write` per sample), then
calls `pv_render(dn, up, ns)` once. It reads `pvOscN`, `__DMB()`s, then per listed,
still-active track runs one loop per voice over the block
(oscillator-outer / sample-inner, state in registers):

```
oAm += (oTg − oAm) · oK
oPh += oFr;  if (oPh ≥ 2π) oPh −= 2π
out[s] += oAm · pv_sin_lut(oPh)
```

then per sample gain, clipper statistics and `pv_softclip` (tanh-Padé). The
earlier per-sample `pv_read_down/up` re-loaded every track's state per sample and
cost ~110 cycles per oscillator-sample at `-Og` (`isrMax` ~14 000 of ~20 000 —
most of the CPU, which is why the task missed its budget); block rendering and
`-O2` for this file brought `isrMax` below 10 000 (2 samples per callback then).
With 64 oscillators and 2-sample blocks the per-callback overhead grew to ~46 %
of the CPU; 8-sample blocks (`BUFFER_SIZE` 32, §2) bring the hybrid ISR to
`isrAvg` ~20 000 of 80 000 cycles. Below `pvSteady` (startup backlog) the voices
are silent.

### 7.5c Per-partial EQ (`PV_EQ`)

Shifting every partial by 0.5×/2× drags the guitar's body/pickup resonances with
it — the down octave goes dull, the up octave thin. A fixed gain-vs-frequency
curve per voice (`pvEqDn` / `pvEqUp`, 32-point LUT over log-frequency, built in
`pv_init` from the `cpDn` / `cpUp` control points) is applied to each track's
target in the task (`pv_fast_log2` + lerp), so the ISR cost is zero.
Currently **off** (`PV_EQ 0`): in the hybrid the down voice sounded right
without it; the curve is kept for tuning.

### 7.5d Close pairs — the long-window split (`PV_HIRES_SPLIT`)

Two partials closer than ~3 bins (~35 Hz) share one lobe of the 4096 window: one
peak, its frequency pulled toward the stronger, its level beating at the
difference frequency — audible as warble. Hardware, open C plus B3 on the G
string (B3 246.9 / C4 261.6 Hz, 1.25 bins apart): up voice B3 +32 cents, C4
−11 cents, both lines smeared; down voice B3 35 dB too quiet. Every other partial
of the chord was within ±0.3 cents.

**Long-window analysis.** The input is low-passed (two biquads, 4th-order
Butterworth) and decimated as it streams in — `pv_hr_feed` filters only the
samples that arrived since the last hop — into a 512-sample ring per band. Every
`PV_HR_EVERY` (16) hops `pv_hr_refresh` windows the last `PV_HR_N` (448)
decimated samples (Hann), runs a 512-point rfft and lists the peaks (±2-bin local
maxima, `PV_HR_REL` of the band's strongest, ≥ `PV_HR_ABS_AMP`, parabolic refine):

| band | low-pass | decimation | rate | window | grid | covers |
|---|---|---|---|---|---|---|
| 0 | 500 Hz | /32 | 1.5 kHz | 299 ms | 2.9 Hz | < 450 Hz |
| 1 | 1 kHz | /16 | 3 kHz | 149 ms | 5.9 Hz | 450 … 900 Hz |

**Split.** A 4096 peak below 900 Hz with ≥ 2 unused long-window peaks within
`PV_HR_WIN_BINS` (2 bins) is replaced by one sub-peak each: the long-window
frequency as it is, the lobe's amplitude shared by the long-window power ratio.
**Injection:** long-window peaks no 4096 peak accounts for (a weaker partner is
no ±2-bin local maximum) are added, limited to `PV_INJECT_LIMIT` × the local 4096
magnitude and subject to the same relative and noise floors as every peak (an
earlier version without the floors produced periodic idle noise at the refresh
rate).

**Gates** — each fixes a problem the split caused on hardware:

| gate | condition → plain 4096 peak, no injection | problem it fixes |
|---|---|---|
| young (`PV_HR_YOUNG_RATIO`) | long-window amplitude in the lobe < 0.5 × the 4096 lobe's | a new note is still mostly absent from the long window, whose frequency for it is biased → undertones at chord changes |
| transition (`PV_HR_MOVE_LO/HI`) | a long-window peak in the lobe is new, or changed since the previous refresh by > ×1.1 up or down (band 0) / rose by > ×1.2 (band 1) | on a quick change between close notes (C3 ↔ D3, 1.3 bins) the old note still fills the long window, passes the young gate, and the lobe was split onto the **old** frequency: the voice stayed on the previous note for 130–160 ms, longer the lower the note. Band 1 has no fall test: its partials beat by more than 10 % per refresh, and a fall test there undid the pair fix. |
| stop (`PV_STOP_*`) | strongest bin < 0.25 × its ~150 ms peak hold | the long window holds a stopped note for ~300 ms → ghost octave after stopping |
| motion (`PV_HR_MOTION_*`) | a strong long-window peak (> 0.25 × the band's strongest) moved > 0.2 long-window bins since the last refresh, or vanished without an attack → the whole band neither splits nor injects for 8 refreshes (~340 ms, longer than the window) | bends / vibrato / slides: the ~300 ms window still holds the old or an averaged pitch, and split / injection added a partial at that stale pitch next to the moving one — bursts and clicks while bending, worse higher up the neck (`pvDiag.hrMotion`) |

Results on hardware (same chord): up B3 −0.6 cents, C4 −0.5 cents; down B3
+0.8 cents at normal level. Replay of the C3 ↔ D3 passage: worst note change
203 ms with the split and the young gate only, 64 ms with the transition gate —
the same as without the split. Cost: ~+9 KB flash (512-point tables + code),
a few % of the hop.

### 7.6 Diagnostics (`pvDiag`)

One struct, a Live Expression in the debugger. It lives in DTCM, which the
D-cache does not cover, so the debugger sees current values (globals in cached
AXI RAM showed stale memory). "Recent" fields reset every `PV_DIAG_WINDOW` (1024)
hops (~2.7 s).

| field | meaning | healthy |
|---|---|---|
| `hopCyc`, `hopCycMax` | last / recent worst full hop, wall-clock cycles incl. ISR preemption | < ~1.2 M |
| `cycFft`, `cycPeaks`, `cycTrk` | split of the last hop: window + FFT / \|X\|², noise, peaks, split / matching, targets, shortlist | |
| `lagMax`, `skips` | recent worst backlog / backlog-cap skips since boot | 1 / not climbing |
| `isrLast`, `isrMax`, `isrAvg` | I2S callback cycles (budget `BUFFER_SIZE/4` × 10 000 = 80 000 for 8 samples) | `isrAvg` ~20 000, `isrMax` < ~35 000 (hybrid) |
| `trkActive`, `oscN`, `oscDrop` | active tracks / oscillators the ISR runs / shortlist drops since boot | |
| `births`, `deaths`, `jumps` | since boot; `jumps` = a settled track moved > 0.5 bin in one hop | not climbing in silence |
| `peaks`, `peaksCapped` | peaks in the last hop / beyond the 64-entry list | `peaksCapped` 0 |
| `noisePpm` | noise level (median bin) as partial amplitude, ppm of full scale | |
| `hrN`, `splits`, `injected`, `hrYoung`, `hrMoving`, `hrMotion`, `stopped` | long-window list size / split lobes / injected peaks / lobes held back by the young / transition gate / band refreshes held by the motion gate / stop state | |
| `clipInDn/Up`, `clipCntDn/Up` | recent peak into the soft clippers / samples above 1.0 | < ~0.5 / 0 |
| `inPeak`, `outPeak`, `adcClips`, `limGain` | recent input peak / mix peak before the limiter / input samples at ADC full scale / lowest limiter gain (§9) | < ~0.5 / < 1 / 0 / 1.0 |

### 7.7 Concurrency

| State | Written by | Read by | Protection |
|---|---|---|---|
| `pvInRing` | ISR (`pv_write`) | task | task only reads frames whose hop boundary `pvHopReady` already counted; `__DMB()` release before `pvHopReady++`, acquire at the top of `pv_process_hop` |
| `pvW`, `pvHopReady` | ISR | ISR; task | `uint32` aligned = atomic (the task reads `pvW` once at a birth for the phase) |
| `pvHopDone`, long-window state, peak list | task | task | task-only |
| `pvSteady` | task | ISR | `uint8`, one-way 0→1 |
| `pvTrk[].active` | task | ISR | birth writes `oPh*`/`oAm*` into an inactive slot, `__DMB()`, then `active` |
| `pvTrk[].oFr*`, `.oTg*` | task (per hop) | ISR | aligned `float` = atomic; a one-sample blend at the hop boundary is inaudible |
| `pvTrk[].oPh*`, `.oAm*` | ISR | ISR; task (birth, list re-entry) | the task only writes them for a track it is adding, before publishing |
| `pvOscList[]`, `pvOscN` | task | ISR | `memcpy` + `pvOscN` inside `taskENTER_CRITICAL()` (masks the I2S ISR, which sits at the syscall ceiling; ~100 cycles); ISR reads `pvOscN`, `__DMB()`, then the list. Before, the list was copied in place with only a barrier before the count: an ISR landing mid-copy read the old count with a half-new list — a track rendered twice (phase jump, click) or skipped. Found in an independent code review. |
| `pvDiag` | task and ISR (different fields; clipper / I/O fields reset by the task) | debugger | benign: statistics only |
| `pvWoken` | ISR | ISR | taken + cleared each block |

**Backlog cap.** If the task falls more than `PV_MAX_BACKLOG` hops behind,
`pvHopDone` jumps to `pvHopReady − 1` and the next hop is a **resync** (FFT and
|X|², keep the spectrum for the next phase advance, stop attack compensation,
return). Latency stays bounded, but with the analysis now fitting its budget this
should not happen in normal play (`skips` 1 at startup).

### 7.8 Memory placement and CPU

| buffers | where | why |
|---|---|---|
| `pvFftA`, `pvFrame`/`pvSpec`/`pvPrevSpec` (`PV_ANA`), `pvMag2`, `pvSin`, `pvEqDn/Up`, `pvHrBuf/Spec`, `pvDiag` | **DTCM** (~70 KB of 128) | strided FFT accesses, random per-bin access, LUTs, debugger-visible diagnostics |
| `anaWin`, `pvBinFloor`, `pvTrk`, peak list, shortlist, long-window rings/lists, task stack | D-cached AXI | swept sequentially |
| `pvInRing` (16384) | D-cached AXI | large ring |

`.dtcm_bss` is `NOLOAD`; `pv_init()` clears everything.

**Build.** `pitchShiftPV.c` is compiled at **`-O2`** (per-file setting in the
IDE, stored in `.cproject`); the rest of the Debug build stays at `-Og`. A
`#pragma GCC optimize("O2")` does **not** work for this: under `-Og` GCC uses a
reduced pass pipeline that a per-function optimize level cannot switch (the
output was byte-identical to `-Og`). Measured with `-O2`: `hopCycMax` ~0.8 M
before and < 1.2 M with the long-window split, `isrMax` < 10 000.

### 7.9 Measurement method

Changes to the engine were judged on recordings, not by ear alone: the dry input
and one octave voice (wet only) recorded in parallel at 44.1 kHz / 24 bit (files
not in the repo), analysed offline with numpy scripts — partial pitch error
against the dry partial ~40 ms earlier (the voice's delay), line purity and level
of each chord partial (32k-point FFT over held chords), time to 25/50/80 % of the
level after onsets from silence, note-change trajectories, idle spectra — and an
offline replay (a numpy port of the analysis and tracking, fed with the recorded
dry signal) to try a change on the same material before building it. One change
per recording; `pvDiag` read alongside.

---

## 7b. STFT up voice (`pitchShiftSTFT.c`)

Selected with `PITCH_ENGINE_HYBRID` (`PE_STFT_UP`). It renders the **up** voice;
`pitchShiftPV.c` (§7) then renders only the down voice (`PE_PV_UP` 0). Everything
below lives in `pitchShiftSTFT.c`, API in `pitchShiftSTFT.h`: `stft_init`,
`stft_start_task`, `stft_process` (ISR, per sample), `stft_woken_take`.

### 7b.1 Why this shape

The oscillator bank (§7) resynthesises bare sines: clean and stable, but the
octave-up sounded synthetic next to the granular up voice, which kept the pick
attack and body noise but warbled on chords (§5–§6). A phase vocoder that moves
each spectral peak **together with its whole lobe** keeps the noise and
transients around every partial (sounds like a guitar) and still treats every
partial separately (chords). Its classic cost is latency (an STFT delays by
about half its window: ~85 ms for 4096 points at 48 kHz). Two measures bring that
down without losing frequency resolution:

* **Low-delay asymmetric windows** (after Mauler / Martin): the analysis window
  is the rising half of a long Hann over N − M samples followed by the falling
  half of a short Hann over M; the synthesis window is non-zero only on the last
  2M samples, chosen so that analysis × synthesis = Hann(2M) there. Frequency
  resolution comes from the long part, the output delay only from 2M.
* **Two speeds.** One analysis per frame, two syntheses: the regions of partials
  whose octave lies below `STFT_XOVER_HZ` (800 Hz) use a long synthesis (2·192:
  clean on chords), the rest a short one (2·96: fast attack). Each band has its
  own delay, so the treble of an attack arrives ~16 ms before the low part.
* **Quarter rate.** The up voice is low-passed at ~5.5 kHz anyway, so input above
  ~2.75 kHz cannot contribute. The ISR decimates by 4, the vocoder runs at
  fs/4 ≈ 12 kHz — a 2048-point FFT there has the bins and window length of 8192
  points at 48 kHz for a quarter of the work — and the ISR interpolates back.

The algorithm was prototyped offline first (`testdata/analysis/stft_pv.py`, numpy,
on the hardware DI recordings); of the rendered variants, "Q6" (N 8192, M 512,
hop 256 at 48 kHz) sounded best and was ported; M and the hop were then tuned on
the pedal (§7b.6).

### 7b.2 Parameters

Vocoder lengths are in decimated samples (fs/4 ≈ 11 998 Hz).

| | value | |
|---|---|---|
| `STFT_DEC` | 4 | decimation / interpolation factor |
| `STFT_N` | **2048** (171 ms, 5.9 Hz bins) | analysis length. B3 / C4 (12.6 Hz apart) are resolved. 4096 would double the CPU and the flash tables for no audible gain in the prototype. |
| `STFT_F` | **192** | falling edge of the analysis window (phase reference at its peak, N − F). Each band needs M ≤ F ≤ 2M (`#error`). |
| `STFT_M_LO` | **192** | low band: synthesis support 2M = 32 ms |
| `STFT_M_HI` | **96** | high band: 2M = 16 ms. `M_LO` = `M_HI` = `F` = M is the old single-speed engine. |
| `STFT_XOVER_HZ` | **800** | split by the peak's octave frequency (whole region in one band) |
| `STFT_HOP` | **32** (2.7 ms) | frame period; power of two, ≤ `M_HI`, and each 2M a multiple of it (`#error` otherwise: the synthesis windows only sum flat then). 16 overloads the CPU next to the PV down voice. |
| `STFT_SLACK` | 24 (2 ms) | output delay beyond 2M = the time `stftTask` has to finish a frame. 64 was compared blind: no better. 16 caused attack artefacts once the frame got more expensive (§7b.6). |
| `STFT_DELAY_LO` / `_HI` | 2M + SLACK = 408 / 216 (34.0 / 18.0 ms) | output read delay per band |
| `STFT_RING` / `STFT_ORING` | 4096 / 1024 | input ring (≥ N + slack) / overlap-add rings, one per band (> `DELAY_LO` + HOP) |
| `STFT_PHASE_CORR` | **1** | peak phase bias correction (§7b.4 step 2), table measured at init |
| `STFT_PHASE_SMOOTH`, `STFT_PS_KAPPA` / `_BETA` | **0**, 0.15 / 0.2 | per-peak phase smoothing (§7b.4); superseded by the bias correction |
| `STFT_FLOOR` | **2.5e-7** (\|X\|², ≈ −120 dB re full scale) | peaks below are ignored. Was −100 dB: decaying chord harmonics flickered in and out around it; the hiss is gated by the noise floor |
| `STFT_PEAK_HOLD` | **0** | off: the octave chord was calmer without it on the pedal (UP-108) |
| `STFT_NOISE_FLOOR`, `STFT_NOISE_REL` | 1, **2.0** | peaks must also exceed the noise median × REL² (+6 dB). 4.0 (+12 dB) made weak high octave partials drop in and out on chords |
| `DEC_TAPS` / `DEC_FC` | 48 / 5.5 kHz | decimator, Blackman-windowed sinc: flat to ~2.7 kHz; what aliases lands beyond the octave's band |
| `INT_TAPS` / `INT_FC` | 160 / 5.9 kHz | interpolator (40 taps per phase): flat to ~5 kHz, images of the 4× upsampling ≥ 6.7 kHz suppressed |
| `STFT_FIR_MINPHASE` | 1 | minimum-phase versions of both FIRs, same magnitude response (designed offline, `testdata/analysis/stft_minphase.py`): group delay 0.49 → 0.15 ms and 1.66 → 0.20 ms |
| `UP_HP_HZ` / `UP_HP_ORDER` | 100 Hz / 2 | Butterworth high-pass magnitude on the output bins (order 0 = off) |
| `UP_LP_HZ` / `UP_LP_ORDER` | 5.5 kHz / 2 | Butterworth low-pass magnitude on the output bins |
| `BAND_TOP_HZ` / `BAND_TAPER_HZ` | 5.5 kHz / 1 kHz | band end: raised-cosine to 0 from 4.5 to 5.5 kHz (Nyquist at the quarter rate is 6 kHz) |

HP, LP and band end are one precomputed gain per output bin (`gainT`), applied
while the bins are moved: no filter cost at all.

### 7b.3 Data flow

```
 ISR (stft_process, per input sample)              stftTask (prio 17, static 2 KB stack)
 ────────────────────────────────────              ─────────────────────────────────────
 decimator history; every 4th sample:              ulTaskNotifyTake(pdTRUE, ∞)
   xd = 48-tap FIR                                 while (stftHopDone != stftHopReady):
   stftIn[n & 4095] = xd                             > 1 hop behind: skip to the newest
   yd = outLo[n − DELAY_LO] + outHi[n − DELAY_HI]      (stftDiag.skips)
   every HOP'th: __DMB(), stftHopReady++,            stft_frame(stftHopDone·HOP)
     vTaskNotifyGiveFromISR ──────────────────►      slot already read? → stftDiag.late
 polyphase interpolation of yd (40 taps / phase)     still behind → overload++, vTaskDelay(1)
   → upOut                                 ◄───────── overlap-add into outLo / outHi
```

`stftTask` runs one priority above `pvTask`: a frame must land within
`STFT_SLACK`, whereas the PV analysis can absorb a short backlog (§7.7). If the
STFT task itself falls behind it yields a tick (`overload`) rather than starve
`pvTask` — the up voice then skips frames instead of the down voice going silent.

### 7b.4 One frame

For the frame ending at decimated sample t (samples t − N … t − 1):

1. **Window and rotate.** `x · wa`, rotated by −`STFT_REF` (= N − F, the peak of
   the analysis window) so phases are referenced to the window peak; 2048-point
   `arm_rfft_fast_f32`.
2. **Peaks.** Local maxima of |X|² over ±1 bin above the floor: `STFT_FLOOR`, or
   (`STFT_NOISE_FLOOR`) the noise level × `STFT_NOISE_REL`² if higher. The noise
   level is the median of 64 passband bins (47 Hz … 2.7 kHz). `STFT_PEAK_HOLD`: a
   bin within ±1 of a strict peak of the last 6 frames also counts while it is
   still a bump on the slope (|X|² > the geometric mean of its neighbours). A weak
   note under a neighbour's skirt keeps its own region for a few frames. Held peaks
   never re-arm the hold, and of two adjacent peaks the stronger stays. Sub-bin offset
   d from a parabola through the log2 magnitudes (`fast_log2`; it only decides the
   rounding), target bin `round(2·(k + d))`, shift `D = target − k`, and the
   peak's unit phasor `u = X[k]/|X[k]|`.
3. **Regions.** Every bin belongs to a peak and moves by that peak's D. The boundary
   is at the magnitude minimum between neighbouring peaks (`STFT_REGION_MIN`; 0 =
   the midpoint):
   `Y[k + D] += X[k] · u · gainT[k + D]`.
   For an exact octave a partial's output phase is twice its input phase.
   Multiplying by `u` adds the peak's phase once, so the peak bin gets 2φ while
   every other bin of the lobe keeps its phase *relative* to the peak (identity
   phase locking). No phase unwrapping.
   **Phase bias correction** (`STFT_PHASE_CORR`, on): the analysis window is
   asymmetric, so its spectrum is complex and the phase measured at a peak bin
   carries a bias of about −1.9·d rad (d = sub-bin offset). When a partial sits near
   a half bin and the peak flips to the neighbouring bin, d jumps from −0.5 to +0.5
   and the phase by ~1.9 rad; doubled, that was a pitch spike (octave chord: 30–40
   cents on the strongest octave line, the "voices dropping out"; also beating
   pairs, vibrato, bends, attack pitch drift). `u = X[k]/|X[k]| · e^{−j·bias(d)}`.
   The table bias(d) (33 points) is measured in `stft_init` with synthetic sines
   through the same window, rotation, FFT and sub-bin estimate, so it follows
   `STFT_F`. The second-opinion review had predicted this; the first offline try
   used an analytic formula with the wrong sign (bends got worse), the measured
   table is right.
   **Phase smoothing** (`STFT_PHASE_SMOOTH`, off by default): `u` is replaced by `e^{j(θ − φ)}`.
   Each peak is matched to the previous frame's within ±1 bin. Its output phase θ
   advances by twice the smoothed input advance (β = 0.2 per frame) and is pulled
   toward the exact 2φ (κ = 0.15), so the pitch stays exact. New peaks start at 2φ.
   Why: two partials 1–3 Hz apart (power and octave chords: coinciding harmonics)
   are one peak whose phase jitters from frame to frame, and the overlap-add of
   jittering frames deepened the pair's natural beating (offline up to 2×, the
   reference octaver stays at the input's). Fast polynomial `atan2` / sin / cos,
   ~80 cycles per peak. With the bias correction it brings no further gain
   (offline) and bends track slightly better without it, so it is off.
4. **Two syntheses.** The region of a peak whose target bin is ≥ the crossover bin
   goes into `Yhi`, the rest into `Y`. Per band: inverse FFT, the last 2M frame
   samples `× ws` (Hann(2M) / `wa`, scaled by HOP / ΣHann(2M)), overlap-add into
   that band's ring at t − 2M … t − 1 (`stft_ola`, with the ghost guard).

### 7b.5 Latency

The frame ending at t writes each band's slots t − 2M … t − 1; the ISR reads
slot n − (2M + `STFT_SLACK`) when it writes decimated sample n, i.e. the first
slot of that frame at n = t + `STFT_SLACK` for both bands. So the task has
`STFT_SLACK` decimated samples (2 ms) after the hop boundary. Per band:

```
                         high band (M 96)        low band (M 192)
2M + SLACK               216 → 18.0 ms           408 → 34.0 ms
FIRs (minimum phase)     ≈ 0.4 ms                ≈ 0.4 ms
I/O blocks + codec       ≈ 1.0 ms                ≈ 1.0 ms
                         ≈ 19.4 ms               ≈ 35.4 ms
```

What a note's onset looks like depends on how much of its octave energy lies
above 800 Hz. Measured (UP-104 re-amp, time to 50 % / 80 % over the loopback):
B1 35 / 43 ms, C2 29 / 36, E2 27 / 34, F#2 25 / 39, A2 23 / 28, B2 22.5 / 39,
C#3 21 / 25.5 ms. Before the two speeds: 37 ms on every note (single speed
M 192); single speed M 128: 24 ms. The reference octaver: ~27 ms to 50 %,
~37 ms to 80 %.

### 7b.6 Tuning on hardware

* **M 128 → 192.** With M 128 the high notes of some chords (A and G of the chord
  DI) jumped — "notes fighting each other to be heard"; the reference octaver
  did not. M 192 removed it by ear. Not reproduced by the offline model: its
  output differed audibly from the pedal on the same input, so this was decided
  on the pedal.
* **Hop.** A smaller hop sounded smoother at first, but M turned out to be the
  real lever; at M 192, hop 32 is enough. 16 overloads the CPU next to the PV
  voice (`pvDiag.lagMax` 5, skips); 32 fits.
* **Slack.** 24 vs 64 in a blind A/B: no audible gain → 24.
* **Analysis edge vs synthesis length (hardware, refuted).** M sets both the
  synthesis support (2M) and the falling edge of the analysis window, whose
  leakage skirt is ~7 dB wider at M 128 (12 bins out). Hypothesis: the skirt
  causes the jumping. Test: the falling edge as its own length F (`wa` falls
  over F, `wsT = Hann(2M)/wa`, reference at N − F; exact reconstruction
  checked offline) — M 128 with F 192 and F 256 jumped like M 128. So the
  stabiliser is the synthesis length / overlap, and the extra ~11 ms of M 192
  is the price.
* **Region robustness (hardware, kept).** These came from the second-opinion
  review: the magnitude-minimum boundaries, the peak hold, and the noise-adaptive
  floor (each with its own switch). Paul heard no change on the remaining chord
  artefact. That artefact turned out to sit on the *harmonics of the low chord
  notes* (it is audible on an A power chord alone), not on weak high notes. Kept
  because it is cheaper on edge cases and gates hiss-only frames.
* **Beating of coinciding harmonics (power / octave chords).** Re-amps of one power
  chord through both pedals (DI-096, UP-097, PF-098). The jumping sits on partial
  pairs 1–3 Hz apart; both pedals beat at the input's rate, but ours deepened the
  beating (octave of 288/290 Hz: 3.6 dB vs the input's 1.8, reference octaver 1.9).
  A null test (frame model vs pedal) showed it is the algorithm, not the port.
  Longer M averages more frames: M 128 4.3, M 192 3.2, M 256 2.7 dB (model). That
  was the real reason M 192 had sounded better than 128. Ruled out: peak flicker,
  region capture, target-bin flips (fractional placement changed nothing). Fix: the
  phase smoothing above (M 128 + smoothing: 2.2 dB).
* **Energy between the harmonics ("harmonics going in and out").** In a spectrogram
  the pedal showed fuzz between the octave lines that the reference octaver does
  not have (Paul confirmed that this is what he hears). Energy between the lines
  relative to on the lines: M 128 −25 dB, M 192 −30 dB, M 256 −32 dB, reference
  −30.5 dB. Not changed by the smoothing, a skirt taper (at best −1 dB) or the
  noise floor: it is the short synthesis itself. Hence the **two speeds**
  (`testdata/analysis/stft_2speed.py`): 192/96 with the split at 800 Hz gave
  −31.8 dB below 800 Hz at an attack as fast as M 128. Split at 1200 / 2000 Hz
  lost the latency gain (single low notes carry most of their octave below that).
* **Slack 16 + minimum-phase FIRs.** −2.5 ms in the emulation. Together with the
  smoothing and M 128, slack 16 produced attack artefacts on the pedal (palm mutes
  > 25 c: 35 % instead of 16 %), back to 24 → `late` / `ghostSkip` 0. The FIRs
  stayed minimum phase.
* **Two-speed result** (UP-103 / UP-104): fuzz below 800 Hz −31.8 dB, weak-partial
  dropouts 41 per 4 s (M 128: 58, reference 34), silence −85 dBFS. Open: low notes
  are slower (B1 35 ms), fuzz above 800 Hz is the highest of all variants
  (−23.5 dB), palm mutes > 25 c 28.7 % (single speed M 192: 15.6 %).
* **"Voices dropping out" on octave chords** (DI-105, UP-106 … UP-113, PF_UP-107).
  Paths that did not explain it:
  * the high band's M or stronger smoothing there;
  * merging close peaks;
  * input noise: the model fed with pedal-level noise sounded the same as with a
    clean input (Paul);
  * a per-region or per-bin expander, and a stability gate.
  The floor fix (−120 dB) cured the flicker of decaying harmonics. Paul pointed to
  0.47–0.70 s; the frequency (not level) trace of the strongest octave line showed
  30–40 cent spikes exactly at the frames where its pair's peak flipped between
  bins 24 and 25, which led to the **phase bias correction**. Result on the pedal
  (UP-113 vs UP-104, pitch > 25 c): palm mutes 28.7 → 9.9 %, power chords
  4.1 → 1.5 %, Cmaj7 21.2 → 16.6 %, C3/D3 changes 5.2 → 3.7 %, single notes
  0.2 → 0.0 %. Latency unchanged.
* **Tried offline, not adopted** (no consistent improvement on the chord DI):
  target hysteresis between frames, regions for weak peaks only, minimum region
  widths, N 4096, a steeper decimator, per-bin instead of identity locking, a skirt
  taper (−1 dB fuzz at best), fractional target placement (no effect),
  magnitude-weighted phase smoothing, a stability gate and a per-bin expander
  against input noise (noise was not what is heard).

**Final re-amp** (same DI as the reference octaver; share of pitch measurements
> 25 cents off): single notes 0.2 % (reference 0.4 %), palm mutes 15.6 % (27.3 %),
Cmaj7 14.6 % (14.0 %), Emaj7 26 % (28 %), power chords 3.2 % (2.1 %), high dyads
6.4 % (6.8 %). No clicks outside pick attacks. Levels +0.6 … +2.5 dB over the
dry (makeup 2.0). In silence the octaved input hiss sits at −85 dBFS
(200 Hz – 3 kHz; reference −92); a higher `STFT_FLOOR` would gate it.

### 7b.7 Diagnostics (`stftDiag`)

In DTCM like `pvDiag`, so the debugger sees current values.

| field | meaning | healthy |
|---|---|---|
| `frames` | frames processed since boot | rising |
| `late` | frames that finished after their first output slot was read | 0 |
| `skips` | frames skipped because the task was > 1 hop behind | 0 |
| `overload` | times the task was still behind after a frame (yielded a tick) | 0 |
| `peaks` | peaks in the last frame | ~10 sustained, hundreds at attacks |
| `cycLast`, `cycMax` | last / worst frame, wall-clock cycles incl. ISR preemption | < HOP · 4 · 10 000 = 1.28 M at hop 32 |
| `cycFwd`, `cycPeak`, `cycShift`, `cycInv`, `cycOla` | last frame by stage: window + FFT / peaks (incl. phase smoothing) / region shift / both inverse FFTs + both OLAs / rest | ~126 k / 60–120 k / 80 k / ~290 k / – |
| `held` | peaks in the last frame that were kept by `STFT_PEAK_HOLD` | > 0 on chords |
| `noisePpm` | noise level (median passband bin), ppm of a full-scale sine's peak bin | for tuning `STFT_NOISE_REL` |
| `ghostSkip` | output samples a late frame did not add (slot already played) | 0 |

### 7b.8 Concurrency and memory

| State | Written by | Read by | Protection |
|---|---|---|---|
| `stftIn` | ISR | task | the task only reads frames whose hop `stftHopReady` already counted; `__DMB()` before `stftHopReady++` |
| `stftW`, `stftHopReady` | ISR | ISR; task | `uint32` aligned = atomic |
| `stftOut` | task (adds), ISR (reads + zeroes) | both | the task adds only to slots ≥ `STFT_SLACK` ahead of the ISR's read position. A late frame is counted (`late`), and the *ghost guard* skips the slots already played (`ghostSkip`). Otherwise their content would stay in the ring and play one lap (`STFT_ORING`, ~85 ms) later |
| `stftHopDone`, `spec`, `Y`, `fbuf` | task | task | task-only |
| `stftWoken` | ISR | ISR | taken + cleared each block |

| buffers | where | size |
|---|---|---|
| `wa`, `fbuf`, `spec`, `Y` (2048 floats each), the FFT instance and copies of its twiddle / bit-reversal tables, `stftDiag` | **DTCM** | ~52 KB (with the PV engine's ~70 KB: ~123 of 128 KB) |
| `stftIn`, `stftOut`, `wsT`, `gainT`, FIR coefficients / histories, task stack | D-cached AXI | ~28 KB |
| CMSIS 2048 rfft tables | flash `.rodata` | ~20 KB |

**CPU.** Per frame ~0.43–0.52 M wall-clock cycles of the 1.28 M period at hop 32
(the two FFTs are about half of it); `pitchShiftSTFT.c` is compiled at `-O2`
like `pitchShiftPV.c` (§7.8). The ISR side costs one 48-tap FIR output per 4
input samples plus a 40-tap interpolation per sample. With `BUFFER_SIZE` 8 the
FFT stages took ~1.4–1.7× as long — the ISR preempted the task every 2 frames and
ate ~46 % of the CPU; `BUFFER_SIZE` 32 (§2) cut that to ~25 %.

---

## 8. Control path

* ADC1 samples all 9 pots into `potData[9]` via circular DMA, triggered by TIM3
  at 100 Hz. Nothing in software drives it; `potData` is simply always current.
* `StartDefaultTask` wakes every 5 ms (`osDelayUntil`, absolute-time cadence),
  maps each raw 10-bit reading to `[0,1)`, applies an EMA
  (`CONTROL_SETTING_ALPHA` — currently `0`, i.e. no smoothing) and a dead-zone
  (values below `0.055` snap to `0` for a clean "off"), then copies the 9 values
  into `controlData[9]` inside a short `taskENTER_CRITICAL()`.
* `processData` reads three of those nine (`dryT`, `downT`, `upT`) **once per
  callback**, selected by the two foot-switches (`SW_1` → Blue preset, `SW_2` →
  Green, neither → Red). These are *targets*: the actual mix gains `dryS` / `downS`
  / `upS` (function-`static`, persist across calls) one-pole-ramp toward them per
  sample (`presetRampK ≈ 0.0005`, ~17 ms), so a preset switch or a pot twist
  glides instead of stepping. Reading the targets once per block avoids mid-block
  preset changes.

The critical section is the only place `controlData` is written; `processData`
reads it without a lock, which is safe because each element is a single aligned
`float` (atomic) and a torn *set* of three values across a preset boundary is
inaudible — and the ramp smooths it anyway.

---

## 9. Numerical robustness

| Guard | Where | Against |
|---|---|---|
| FZ + DN in `FPSCR` | `main`, `defaultTask`, pitch task | denormal-induced CPU spikes in note decays |
| `+1e-18` on biquad input | `processData` | biquad state decaying into denormal range |
| input clamp `leftIn ∈ [−1,1]` | `processData` | out-of-range codec samples |
| input high-pass (`INPUT_HP_HZ`, 30 Hz, 2nd-order) | `processData`, before engine + dry | DC / subsonic rumble / hum below the lowest note — keeps the pitch tracker from locking onto it. Drop-tuning-neutral; raise toward 45–55 Hz for more mains-hum rejection. |
| `downOut,upOut ∈ (−4,4)` else `0` | `processData` | a single `NaN`/`Inf` from a voice poisoning the mix via `NaN·0` (a zeroed gain does **not** save you) |
| output limiter (`OUT_LIMITER`: threshold 0.95, instant attack, 100 ms release) | `processData`, before the clamp | the mix exceeding full scale → a short gain dip instead of hard clipping at the DAC |
| output clamp `leftOut ∈ [−1,1]` | `processData` | mix overflow before the `int16` cast |
| PV: `pv_softclip` per voice | `pv_render` | a voice reaching the mix over ±1 |
| `bestS < 1e-9 → return 0` | search | correlation on silence |
| `den < −1e-9` before parabola divide | search | divide-by-zero in the peak refine |

**Gain staging (measured, hard strums).** With every pot at half the input peak
after the high-pass reached 1.08 (`pvDiag.inPeak`): the ADC itself clips
(`adcClips` > 0) — an analog front-end level issue; aim for ~0.5 (−6 dBFS) on
the hardest strums. With `PV_OUT_GAIN 2.0` the soft clippers were driven to ~2.0
on every attack (held chords: 0.3) and the mix reached 1.4–1.5 = hard clipping at
the DAC. Now `PV_OUT_GAIN 1.0` (clipper input ~1.0 on the same strums) and the
output limiter; with the input still clipping the limiter dips to ~0.6 (−4 dB)
on hard strums. Once the input level is right the mix should peak ~0.8 and the
limiter rarely act.

Mix (`processData`, before the limiter and the clamp):
`leftOut = leftIn·2·dryS + downOut·downS·PITCH_MAKEUP_DOWN + upOut·upS·PITCH_MAKEUP_UP`.
The dry term carries a fixed `×2` so a full dry pot is unity at the output; the
makeups are **wet-only**, per voice (`main.h`): `2.0f` for granular voices
(windowed grains come out ~0.5–0.7×), `1.0f` for `PITCH_ENGINE_PV` (the
oscillator bank scales itself to unity and has its own per-voice gain + soft
clipper), and in the hybrid `2.0f` for both (set by ear; the final re-amp has the
up voice +0.6 … +2.5 dB and the down voice +1.2 … +3.1 dB over the dry at equal
pot positions).

---

## 10. Resource budget

Only one engine's buffers are linked (the other side is `#if`'d out).

**RAM — `PITCH_ENGINE_GRANULAR`** (all `static`, in `RAM_D1`):

| Buffer | Bytes |
|---|---|
| `grainBuf[8192] float` | 32 KB |
| `grainBufUp[8192] float` | 32 KB |
| `grainBufCorr[8192] float` | 32 KB |
| `grainEnv[512] float` | 2 KB |
| `adcData` + `dacData` (`int16[64]` ×2) | 256 B |
| `wsolaTaskStack[512] uint32` | 2 KB |
| task TCBs, `gvs*`, biquad state, `ws*` anchors | < 1 KB |
| **engine total** | **≈ 100 KB** of 512 KB |

**RAM — `PITCH_ENGINE_PV`** (all `static`; `PV_ANA 4096`):

| Buffer | Where | size |
|---|---|---|
| `pvFrame`/`pvSpec`/`pvPrevSpec` (`float[PV_ANA]`), `pvMag2`, `pvSin`, `pvEqDn`/`pvEqUp`, `pvFftA`, `pvHrBuf`/`pvHrSpec`, `pvDiag` | **DTCM** | ≈ 70 KB of 128 |
| `anaWin`, `pvBinFloor`, `pvTrk[64]`, peak list, shortlist, long-window rings / lists, `pvTaskStack[1536]` | D-cached AXI `RAM_D1` | ≈ 50 KB |
| `pvInRing[16384]` | D-cached AXI `RAM_D1` | 64 KB |
| CMSIS twiddles (4096 rfft + 2048 cfft, 512 rfft + 256 cfft) | flash `.rodata` | ~45 KB; whole image ~101 KB of 128 |
| `adcData`+`dacData`+`potData` | `.dma_buffer` (non-cacheable, `RAM_D1`) | 256 B |

**RAM — `PITCH_ENGINE_HYBRID`**: the PV table above (its up-voice state unused)
plus the STFT (§7b.8): ~52 KB more DTCM (~123 KB of 128 in all), ~28 KB AXI, and
~20 KB of 2048-rfft tables in flash — the image is **~124 KB of 128 KB**.

**CPU — `PITCH_ENGINE_HYBRID`** (measured, `pvDiag` / `stftDiag`, M 192 / hop 32,
`BUFFER_SIZE` 32): ISR `isrAvg` ~20 000 of 80 000 cycles (~25 %); STFT frame
~0.43–0.52 M wall-clock of 1.28 M; PV hop ~0.6 M of 1.28 M (`hopCycMax` ~1.36 M on
attacks, `lagMax` 1, no skips); `stftDiag.late` / `overload` 0. Hop 16 for the
STFT does not fit (PV `lagMax` 5, skips).

**CPU — `PITCH_ENGINE_GRANULAR`** (very rough; the granular engine predates the
caches being enabled — it's fine either way):

* per-sample ISR work — `2 voices × 2 heads` Catmull-Rom reads + windows +
  the 2 kHz (4th-order) and 160 Hz (2nd-order) biquads + mix ≈ 250–350 cycles
  → ~2 % at 48 kHz;
* each WSOLA search ≈ `(2·WSOLA_SEARCH/WSOLA_STEP) · (WSOLA_WIN/WSOLA_WIN_STEP)`
  MACs ≈ 1–3 k (plus a `sqrtf`+divide per correlation for the normalised metric);
  2 heads per grain per voice, all inside `wsolaTask` — a few % amortised, and
  crucially **not** in the ISR.

**CPU — `PITCH_ENGINE_PV`** (measured with `DWT->CYCCNT`, `pvDiag`; engine file at `-O2`):

* **ISR**: the oscillator bank, ≤ `PV_OSC_MAX` tracks × 2 voices, rendered per
  block (§7.5b) — `isrMax` < 10 000 of the ~20 000-cycle budget of a 2-sample
  callback (`PITCH_ENGINE_PV`, 32 oscillators, `BUFFER_SIZE` 8 at the time).
* **Task, per hop**: 4096 FFT + |X|² + noise level + peaks (sqrt / atan2 per peak
  only) + long-window feed (and a 512-point refresh every 16 hops) + matching +
  targets + shortlist — `hopCycMax` < 1.2 M wall-clock cycles (budget ~1.28 M),
  `lagMax` 1, no skips.
* Load-bearing: both caches on, the FFT scratch / per-bin arrays / LUTs in DTCM,
  `-O2` for `pitchShiftPV.c` (§7.8).

**Timing headroom.** The ISR must finish its 8 samples well inside the ~167 µs
callback period; the `wsolaTask` search for a head must finish before that head wraps
(`grainSize / rate` samples after it was armed ≈ several ms of slack at
`WSOLA_TASK_LEAD = 0.22`). If a search is late, the grain simply reuses the
previous offset for one cycle — graceful, and inaudible on sustained material.

For `PITCH_ENGINE_PV`: a late analysis hop means staler oscillator parameters,
never a dropout; the backlog cap (§7.7) bounds how stale. Keep `lagMax` at 1
(every hop analysed in time) — skipping hops costs both latency and tracking
smoothness. The ISR's load is bounded by `PV_OSC_MAX`.

---

## 11. Shared state / concurrency

Granular engine (for the PV engine see §7.7):

| State | Written by | Read by | Protection |
|---|---|---|---|
| `grainBuf`, `grainBufUp`, `grainBufCorr` | ISR | ISR (`grainBuf`/`grainBufUp` playback), `wsolaTask` (`grainBufCorr` search) | task only reads history slots `grainWrite` has already passed; no lock |
| `grainWrite` | ISR | ISR, (`wsolaArm` snapshots it) | `int32` aligned = atomic; task uses the snapshot, not the live value |
| `gvsX.phX/offX/armX` | ISR | ISR | ISR-only |
| `gvsX.offXn` | `wsolaTask` | ISR | single aligned `float` = atomic; double-buffered into `offX` at the wrap |
| `wsDnX_/wsUpX_ rSelf/rRef/pend` | ISR (`wsolaArm`) | `wsolaTask` (`wsTake`) | `taskENTER_CRITICAL` on the read side masks the ISR → consistent triple snapshot |
| `controlData[9]` | `defaultTask` (in critical section) | ISR | per-element atomic; torn preset across a switch is inaudible |
| `potData[9]` | ADC DMA | `defaultTask` | benign racing, values are just "recent" |
| `dataReadyFlag` | `defaultTask` (once) | ISR | write-once gate |
| `wsWoken` | ISR | ISR | reset at top of `processData`, yielded at the end |

---

## 12. Failure modes & how they present

| Symptom | Likely cause | Lever |
|---|---|---|
| periodic tremolo / dropouts across the whole output (dry too) | ISR overrunning its ~167 µs callback slot | shrink per-sample work, raise `BUFFER_SIZE`, keep WSOLA out of the ISR |
| warble on sustained single notes | WSOLA not locking | `WSOLA_WIN` (≥ period), `WSOLA_SEARCH` (≥ period), `WSOLA_WIN_STEP` (coarser = smoother metric) |
| warble worse the lower you play | search range < low-note period, or `WSOLA_WIN` too short | raise `WSOLA_SEARCH*` / `WSOLA_WIN*`, raise `GRAIN_BASE*` to make room |
| high single notes (above ~G4) track erratically or the octave "drops out" on them | `WSOLA_SEARCH_LP_HZ` too low — their fundamental is below the search low-pass cutoff, so the search has nothing to lock to | raise `WSOLA_SEARCH_LP_HZ` |
| warble on chords / wide inharmonic intervals | no single lag aligns all notes; misaligned notes glitch at grain seams | inherent; the normalised correlation metric + the `grainBufCorr` search low-pass (`WSOLA_SEARCH_LP_HZ`, biases alignment to the bass) are the mitigations; larger `GRAIN_SIZE` / `WSOLA_WIN` help a little. Tried & reverted: offset smoothing, grain-length dither, 4-head/75 %-overlap |
| faint ~1 Hz flutter on some notes | stale `rRef` from the approximate projection (§6.3) | accepted; exact projection regresses other things |
| "sparkle" / fizz on the up octave | anti-alias LP too high or bypassed | lower `GRAIN_UP_LP_HZ` |
| clicks once per grain | offset latched mid-grain | `offXn`/`offX` double-buffer must latch only at the wrap (it does) |
| CPU spikes during note decay | FPU denormals | `FPSCR` FZ+DN in every context |

PV engine (`PITCH_ENGINE_PV`) — oscillator-bank synthesis:

| Symptom | Likely cause | Lever |
|---|---|---|
| octaves sound clean but "synthetic" / no pick attack | pure additive sines | inherent to the model |
| octave arrives late / soft attack, worse on low notes | window fill (§7.5) | `PV_ATTACK_COMP`; structurally a shorter window for mid/high partials (§13) |
| **down** octave an octave high during the attack | harmonics cross the floor before `f0` | `PV_FLOOR_TILT` (§7.4); still visible on hardware (§13) |
| warble / beating on a chord with two notes < ~35 Hz apart | unresolved pair in the 4096 window | `PV_HIRES_SPLIT` (§7.5d) |
| voice stays on the previous note, then glides, on close-note changes | long window still holds the old note | transition gate `PV_HR_MOVE_*` (§7.5d) |
| undertones at chord changes / ghost octave after stopping | long-window split without the young / stop gates | `PV_HR_YOUNG_RATIO`, `PV_STOP_*` (§7.5d) |
| faint partials / flicker in silence, `births` climbing at rest | noise peaks at the floor | `PV_NOISE_REL`, `PV_ABS_FLOOR_AMP`, `PV_BIRTH_HYST` (§7.4) |
| buzz on the octaves at a fixed rate | shortlist churn | `oscDrop` climbing → `PV_OSC_MAX` (ISR budget) / hysteresis |
| dropouts across the whole output incl. dry | ISR overrun | `isrMax`; lower `PV_OSC_MAX`; check the file is at `-O2` |
| `lagMax` > 1, `skips` climbing | hop over its budget | check `-O2` for the engine file, `hopCycMax`, `cycFft/cycPeaks/cycTrk` |
| crunchy attacks on hard strums | soft clippers driven past ~1 / input clipping | `clipIn*`, `inPeak`, `adcClips`; gain staging (§9) |
| constant faint tone at 375 Hz (and 750 Hz in the up voice) in silence | CPU load at the hop rate coupling into the analog side; the tracker plays the input copy an octave up | hardware (supply / ground around the codec); gone on PCB V1.3 (lines now < −110 dBFS); not a firmware fault |
| up octave aliases on high notes | partial shifted past Nyquist | `PV_OSC_NYQ` (< π) |
| flash `.rodata` overflow | a generic `arm_rfft_fast_init_f32` linked every table | length-specific inits only (4096, 2048 and 512) |
| down voice gone / stuck after enabling the STFT | `pvTask` starved by `stftTask` (prio 17) | `stftDiag.overload` > 0 → the STFT is over its budget: `-O2` for `pitchShiftSTFT.c`, larger `STFT_HOP`, check `pvDiag.isrAvg` |

STFT up voice (`PITCH_ENGINE_HYBRID`, §7b):

| Symptom | Likely cause | Lever |
|---|---|---|
| high notes of chords "fighting" / jumping | synthesis support too short | `STFT_M` up (192 now; +0.17 ms delay per step) |
| crackle / gaps on the up voice only | frames late or skipped | `stftDiag.late` / `skips` / `cycMax` vs the period; `STFT_SLACK`, `STFT_HOP` |
| `pvDiag.lagMax` > 1 with the hybrid only | STFT + ISR leave the PV task too little | `STFT_HOP` up (16 does not fit), `pvDiag.isrAvg` (`BUFFER_SIZE`) |
| ripple at the frame rate on held notes | 2M not a multiple of the hop | prevented by the `#error`; keep the check |
| hiss on the up voice in silence (−85 dBFS) | octaved input noise above `STFT_FLOOR` | raise `STFT_FLOOR` (softer decays get cut) |
| up octave too dull / too bright / boomy | output EQ | `UP_LP_HZ` / `UP_LP_ORDER`, `UP_HP_HZ` / `UP_HP_ORDER` (≤ 5.5 kHz) |

---

## 13. Deliberate limitations / extension points

* **Formant correction.** The **granular** engine has none — pitched voices carry
  the dry's spectral envelope scaled with them (down darker, up thinner). The
  **PV** engine has a fixed per-voice EQ curve (§7.5c) that puts most of it back;
  a signal-dependent `envIn(freq)/envIn(freq·ratio)` ratio (cepstral / LPC) would
  be more exact but needs the envelope estimate back in the task.
* **Ratios fixed at 0.5 / 2.0.** The oscillator bank handles any ratio for free
  (`oFr* = freq·ratio`); the octave assumption is only in the `main.h` `#define`s.
* **PV onset / latency.** The window fill sets the attack: ~26 ms over the dry
  to half level with attack compensation (~40–48 ms without). Tried and
  rejected: a transient "click" layer (a separate, bright first event before the
  tonal body — heard as a second note); a rectifier octave bridging the first
  ~40 ms (only for low notes, phase mismatch at the hand-over). The promising
  lever is **multi-resolution analysis** — a 1024/2048 window for partials above
  ~400 Hz (2–4× faster there); low notes are bound by the time it takes to
  resolve harmonics f0 apart. To be prototyped in the replay first.
* **PV down voice.** Its sub-octave (`f0/2`) arrives ~20–40 ms after the `f0`
  component (missing at 30 ms in most notes from silence) and sits 8–12 dB below
  it once settled, so the octave-down character is weak (guitar fundamentals are
  weak; the down EQ cuts below ~90 Hz). Open.
* **Audio path 16 bit.** I2S runs 16-bit; the CS4270 can do 24. Matters for quiet
  material and the dry path.
* **PV on noisy/distorted input.** The sine model is weak where the signal isn't
  a sum of stable partials.
* **STFT up voice.** ~37 ms to half level (reference octaver ~27 ms), set by
  `STFT_M` 192; the band ends at ~5.5 kHz (quarter rate); close intervals (add2,
  maj7) beat an octave up as they do in the reference. A shorter delay at the
  same chord stability would need a different trade (e.g. analysis at fs/8 with a
  1024 FFT to free CPU for a smaller hop / M), not tried yet.
* **Flash.** ~124 of 128 KB. Next steps if it runs out: build the 2048-rfft
  tables in RAM at boot, or the pin-compatible STM32H743VI (2 MB).
* **One footswitch layer.** The 3 presets are `{Red, Blue, Green}` via 2
  switches; a third switch or a latch could add more.

---

## 14. File map

| File | Contents |
|---|---|
| `Core/Src/main.c` — `USER CODE` regions | dispatch + shared bits: `audioEngineInit`, `processData`, `StartDefaultTask`; granular engine (`#if PITCH_ENGINE_GRANULAR`): `grainReadAt`, `grainCorr[Up]`, `grainWsolaSearch[Up]`, `wsolaArm`, `grainVoice[Up]`, `wsTake`, `StartWsolaTask` |
| `Core/Src/pitchShiftSTFT.c` / `Core/Inc/pitchShiftSTFT.h` | STFT up voice (`#if PE_STFT_UP`, hybrid): decimator / interpolator (`stft_process`, ISR) → frames (`stft_frame`, `stftTask`), `stftDiag`. API `stft_init`/`stft_start_task`/`stft_process`/`stft_woken_take` (§7b) |
| `Core/Src/pitchShiftPV.c` / `Core/Inc/pitchShiftPV.h` | oscillator-bank engine (`#if PE_PV`): FFT analysis + long-window split + peak tracking + EQ + shortlist (`pv_process_hop`, task) → oscillator bank + soft clipper (`pv_render`, ISR), `pvDiag`. API `pv_init`/`pv_start_task`/`pv_write`/`pv_render`/`pv_woken_take`/`pv_io_peaks`/`pv_isr_cycles` |
| `Core/Inc/main.h` — `USER CODE BEGIN Private defines` | `PITCH_ENGINE` selector, `PE_*` voice macros, `PITCH_RATIO_DOWN/UP`, `PITCH_MAKEUP_DOWN/UP` |
| `Core/Src/codecSetup.c` / `.h` | CS4270 reset + register config over I2C4 (slave mode, HPF off, right channel muted) |
| `Core/Src/freertos.c` | CubeMX RTOS scaffold, unused by the app |
| `Core/Src/stm32h7xx_it.c` | ISR vectors — DMA1_S0/S1 (I2S), DMA2_S0 (ADC), TIM1 tick |
| `Core/Inc/FreeRTOSConfig.h` | 1 kHz tick, prio 5 syscall ceiling, static+dynamic alloc, 15 KB heap |
| `Purgatory.ioc` | CubeMX config source of truth for clocks / pins / DMA |
| `STM32H750VBTX_FLASH.ld` | 128 KB flash, `RAM_D1` 512 KB as the default `.bss`/`.data` region |
