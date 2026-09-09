# Purgatory — Architecture

Deep-dive companion to [`../README.md`](../README.md). Covers the runtime model,
the DSP algorithms, the concurrency scheme, and the numerical/timing reasoning.

All application code is in [`../Core/Src/main.c`](../Core/Src/main.c) inside the
`USER CODE` regions. Everything else (`SystemClock_Config`, `MX_*_Init`,
`stm32h7xx_it.c`, `freertos.c`, HAL, startup) is CubeMX-generated and unmodified.

---

## 1. System overview

```
              ┌───────────────────────── STM32H750VB @ 480 MHz ──────────────────────────┐
   guitar ──► │ CS4270 ──I2S2(SPI2)── SAI/I2S RX ─DMA1_S1─┐                               │
   in         │        ◄─I2S2───────── I2S TX     ─DMA1_S0─┤   adcData[64] / dacData[64]  │
              │                                            │   (ping-pong, half+full IRQ) │
              │   9 pots ──ADC1──DMA2_S0(circular)──────────┤   potData[9]                 │
              │   TIM3 (100 Hz) ──TRGO──► ADC1 trigger      │                             │
              │   2 foot-switches ── GPIOD (polled)         │                             │
              │   CS4270 config ── I2C4 (once, at boot)     │                             │
              └────────────────────────────────────────────┴─────────────────────────────┘
```

* **Two pitch engines, compile-time selectable** via `PITCH_ENGINE` in
  [`../Core/Inc/main.h`](../Core/Inc/main.h): `PITCH_ENGINE_GRANULAR` (2-head
  granular + WSOLA, §5–§6) or `PITCH_ENGINE_PV` (phase-locked phase vocoder,
  §7). Only one is compiled in. §2–§4 and §8 are common; §5–§6 are granular-only,
  §7 is PV-only.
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
| RAM — phase-vocoder FFT scratch | **DTCM** (0x2000_0000, 128 KB) — 0-wait-state, off the AXI bus, no cache-miss latency (§7.8) |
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
* The pitch engine keeps its **FFT scratch + analysis per-bin arrays** (`pvFrame`,
  `pvSpec`, `pvMag`/`pvPhase`/… , the sine LUT) in **DTCM** — single-cycle, no
  cache-miss/eviction cost during the strided FFT passes (§7.8).
* **The FPU still matters a lot.** `arm_math.h` is linked but unused; the hot
  path is plain `float` + `math.h`.

---

## 2. Peripheral / DMA topology

| Peripheral | DMA | Mode | NVIC prio | Role |
|---|---|---|---|---|
| I2S2 (SPI2) TX | DMA1_Stream0 | circular | **5** | codec playback, `dacData[64]` |
| I2S2 (SPI2) RX | DMA1_Stream1 | circular | **5** | codec capture, `adcData[64]` |
| ADC1 (9 ch) | DMA2_Stream0 | circular | low | `potData[9]`, free-running |
| I2C4 | — (blocking) | — | — | CS4270 register setup, once at boot |
| TIM3 | — | — | — | 100 Hz update event → `TRGO` → ADC1 external trigger |

The I2S is started once with
`HAL_I2SEx_TransmitReceive_DMA(&hi2s2, dacData, adcData, BUFFER_SIZE)` and runs
forever. The DMA is circular over the full `BUFFER_SIZE` (**8** `int16` slots),
and the HAL raises two callbacks per lap:

* `HAL_I2SEx_TxRxHalfCpltCallback` → first half ready
* `HAL_I2SEx_TxRxCpltCallback` → second half ready

Each sets `inBufPtr` / `outBufPtr` to the correct half and calls `processData()`.
So `processData()` runs every `BUFFER_SIZE/2 = 4` slots (2 stereo frames) ≈
**~42 µs**, and processes `n < (BUFFER_SIZE/2) - 1` stepping `n += 2` — **2
left-channel samples** per call over the interleaved stereo buffer. The small
block keeps I/O latency negligible; the per-call fixed cost (preset pick,
`portYIELD`) is paid more often but is cheap.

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
`pvTask` instead of `wsolaTask` and the ISR's per-sample body is just
`pv_write(leftIn)` + `pv_read_down()` + `pv_read_up()` (§7.2); `defaultTask` and
the I/O framing are identical.

```
┌─ I2S DMA IRQ (prio 5, ~42 µs period) ────────────────────────────────────────┐
│ processData()                                                                │
│   pick preset from foot-switches                                             │
│   for each of 2 samples:                                                     │
│     leftIn = HP 30 Hz (INPUT_HP_HZ)   ── DC / subsonic / hum out             │
│     grainBuf[grainWrite]     = leftIn                                        │
│     downOut = grainVoice(grainBuf, gvsDown)          ── may post a WSOLA job  │
│     grainBufUp[grainWrite]   = 4th-order Butterworth LP 2 kHz  (leftIn)       │
│     upOut  = grainVoiceUp(grainBufUp, gvsUp)         ── may post a WSOLA job  │
│     grainBufCorr[grainWrite] = 2nd-order Butterworth LP 160 Hz (leftIn)       │
│     grainWrite = (grainWrite+1) & 8191                                       │
│     ramp dryS/downS/upS → targets; clamp NaN/Inf                            │
│     out = leftIn·2·dryS + (downOut·downS + upOut·upS)·PITCH_MIX_MAKEUP        │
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
`pv_start_task()` for `PITCH_ENGINE_PV`) → `osKernelStart()`.

`dataReadyFlag` is raised **inside `StartDefaultTask`**, not in `main()`.
Rationale: if audio were enabled before the scheduler is running, the first
`vTaskNotifyGiveFromISR` / `portYIELD_FROM_ISR` would fault (no task context, no
PendSV). Deferring the flag guarantees the RTOS is live before any grain can
wrap.

### 4.2 FPU flush-to-zero

`FPSCR |= (3 << 24)` (FZ + DN) is set in three places: `main()`'s `SysInit`,
`StartDefaultTask`, and the pitch task (`StartWsolaTask` / `StartPvTask`).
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

Selected at compile time with `PITCH_ENGINE PITCH_ENGINE_PV` in
[`../Core/Inc/main.h`](../Core/Inc/main.h). When it is active, the entire granular
block in `main.c` (`grainBuf*`, `GrainVoiceState`, `grainVoice[Up]`,
`grainWsolaSearch*`, `wsolaArm`, `StartWsolaTask`) is `#if`'d out, and
`audioEngineInit` / `processData` / the RTOS thread creation take their PV
branches instead. The two engines never coexist in one binary. Everything below
lives in `pitchShiftPV.c`, wrapped in `#if PITCH_ENGINE == PITCH_ENGINE_PV`.

### 7.1 Why this shape

The granular engine time-shifts one lag for the whole signal; on a chord no
single lag aligns every note (§6.2, §11). Per-partial tracking handles polyphony
natively. Analysis is a phase vocoder (4096 FFT, instantaneous frequency per
bin); synthesis is additive (an oscillator per tracked partial). The long
analysis window resolves low drop-tuned harmonics but, being all past samples,
costs no output latency — only the ~1-hop staleness of the parameters.

### 7.2 Data flow

```
 ISR (processData)                     pvTask (prio 16, static 6 KB stack)
 ─────────────────                     ──────────────────────────────────
 pv_write(leftIn):                     ulTaskNotifyTake(pdTRUE, ∞)
   pvInRing[pvW++ & 16383] = in        while (pvHopDone != pvHopReady):
   every PV_HOP'th sample:               if lag > PV_MAX_BACKLOG: skip ahead (resync)
     pvHopReady++                        pvHopDone++
     vTaskNotifyGiveFromISR ───────►      pv_process_hop(pvHopDone·PV_HOP):
                                            4096 analysis FFT
                                            peaks → match/birth/kill pvTrk[]
 pv_read_down()/up()  (per sample):         set each track's oFr*, oTg*
   pv_osc_tick(dn): Σ over pvOscList:        (oTg* also gets the per-partial EQ)
     oAm += (oTg−oAm)·PV_AMP_K               build pvOscList = loudest ≤PV_OSC_MAX
     oPh += oFr; wrap; Σ += oAm·sin_lut(oPh)   tracks (score hysteresis)      ──┐
   return softclip(Σ · PV_GAIN_{DOWN,UP})   ◄─────────────────────────────────┘ params
```

`pv_woken_take()` hands the accumulated `xHigherPriorityTaskWoken` back to
`processData`, folded into the same `portYIELD_FROM_ISR` the granular path uses.

### 7.3 Parameters

| | value | reason |
|---|---|---|
| `PV_ANA` | **4096** (~12 Hz/bin) | analysis FFT + Hann. Drop-tuned low strings (~60 Hz fundamental, harmonics ~60 Hz apart) need ~4096 to be resolved / peak-detected at all. All past samples → **no output latency**, only ~1-hop parameter staleness. A shorter window fills faster (snappier attack) and only costs selectivity — frequency comes from the phase advance, not the bin grid. |
| `PV_HOP` | **128** (~2.7 ms) | analysis / track-update period. Power of two (`pv_write` tests `pvW & (PV_HOP-1)`). Smaller → fresher params. Can sit *below* the per-hop compute budget — `PV_MAX_BACKLOG` (§7.7) keeps latency bounded and the analysis just runs at whatever rate the CPU sustains. |
| `PV_MAX_BACKLOG` | **3** | drain-loop skip-ahead threshold (§7.7): more than this many hops behind → jump to ~1 hop of lag + resync. Bounds PV latency to ~`PV_MAX_BACKLOG · PV_HOP / fs`. |
| `PV_ANA_BINS` | `PV_ANA/2+1` = 2049 | analysis packed-spectrum size |
| `PV_MAX_TRK` / `PV_TRK_TOL_BINS` / `PV_TRK_MISS` / `PV_TRK_KILL` | 64 / 1.0 / 6 / 18 | max tracked partials / steady-state frequency match tolerance (analysis bins) / *processed* hops without a match before amplitude → 0 / before the slot is freed. Resync/skipped hops don't tick the miss counters. |
| `PV_TRK_YOUNG_HOPS` / `PV_TRK_YOUNG_TOL` | 8 / 2.5 | for the first N hops after birth the match tolerance is `PV_TRK_TOL_BINS · PV_TRK_YOUNG_TOL` — covers the still-settling frequency estimate of a fresh (esp. low) partial so it isn't lost + reborn mid-attack (§7.5). `0` = off. |
| `PV_OSC_MAX` | **32** | hard cap on oscillators the ISR synthesises per hop (task keeps the loudest into `pvOscList`). ISR cost ≈ `2·PV_OSC_MAX` sines/sample. Overrun the I2S callback and audio hangs. `-O0` ≈ 20, `-Og` ≈ 32–40. |
| `PV_AMP_SCALE` | `4/PV_ANA` | analysis magnitude (`≈ A·PV_ANA/4`, lobe-corrected) → oscillator amplitude `A` |
| `PV_AMP_K` | 0.1 | per-sample one-pole coefficient for the oscillator amplitude ramp (~1 ms; ~0.02 ≈ 5 ms softer). Click-free either way — tracks are born at phase 0. |
| `PV_OSC_NYQ` | 3.04 rad/sample | a partial whose shifted frequency reaches this is muted for that voice (alias guard, just under π) |
| `PV_SIN_N` | 2048 | sine LUT size (`PV_SIN_N+1` entries in DTCM, linear-interpolated). Sets interpolation-distortion floor, not pitch. |
| `PV_EQ` / `PV_EQ_N` / `PV_EQ_FLO_HZ` / `PV_EQ_FHI_HZ` | 1 / 32 / 25 / 12000 | per-partial "formant" EQ on / LUT points / log-frequency span (Hz). Control points `cpDn`/`cpUp` in `pv_init`. |
| `PV_OUT_GAIN` / `PV_GAIN_DOWN` / `PV_GAIN_UP` | 2.0 / 1.0 / 1.0 | master × per-voice drive into the soft clipper; voice balance is done in the EQ curves |
| `PV_PEAK_FLOOR_REL` | 0.01 | base fraction of the frame max a bin must exceed to be a peak. The effective floor is per-bin (`PV_FLOOR_TILT`). |
| `PV_FLOOR_TILT` / `PV_FLOOR_LO_HZ` / `PV_FLOOR_HI_HZ` / `PV_FLOOR_LO_MULT` / `PV_FLOOR_HI_MULT` | 1 / 400 / 2500 / 0.02 / 3.0 | frequency-weighted peak floor: `pvBinFloor[k] = PV_PEAK_FLOOR_REL · g(k)`, `g` log-interpolated from `LO_MULT` at `LO_HZ` to `HI_MULT` at `HI_HZ`. Sensitive low (catch `f0` early), strict high (kill churn). See §7.4. `PV_FLOOR_TILT 0` = flat. |
| `PV_IRING` | 16384 | input ring — past `PV_ANA` + task-burst slack |
| `PV_TRIG_EXACT` | 0 | 1 = exact `atan2f` in analysis instead of the Rajan approximation (A/B test) |

DC (bin 0) and Nyquist are forced to zero — for guitar they carry
nothing. Analysis loops run `k = 1 .. PV_ANA_BINS-2`.

### 7.4 Analysis — once per hop

For frame ending at `pvHopDone·PV_HOP`, window `pvInRing[start..start+PV_ANA]`
(`start = endSample − PV_ANA`) into `pvFrame`, forward `arm_rfft_fast_f32` with the
`PV_ANA` instance `pvFftA`. Then per analysis bin `k` (`1 .. PV_ANA_BINS−2`):

* `pvMag[k] = √(re²+im²)` (HW `VSQRT`), `pvPhase[k] = pv_atan2f(im, re)` (Rajan
  approx, ~0.0015 rad / −56 dB — fine for the frequency estimate and the
  identity round-trip), track `maxMag`.
* On a **resync hop** (§7.7 backlog cap): stop here — copy `pvPhase → pvPrevPhase`
  and return. The skipped hops make the next inter-hop delta valid again.
* **Instantaneous frequency** from the inter-frame phase advance:
  `dphi = pvPhase[k] − pvPrevPhase[k] − k·PV_EXP_ADV`, wrapped to `(−π, π]` with a
  single `floorf`, then `pvFreq[k] = k·2π/N + dphi/HOP` (rad/sample).
  `PV_EXP_ADV = 2π·HOP/PV_ANA` is the phase a bin-centre sinusoid should advance in
  one hop. `pvPrevPhase[k] = pvPhase[k]` for next time.
* **Peak flags** (`pvBinPeak`): local max over ±2 bins
  (`m > k±1`, `m > k±2`, with `≥` on the upper side) and `m > maxMag·pvBinFloor[k]`.
  `pvBinFloor[]` is a per-bin threshold built once in `pv_init` (`PV_FLOOR_TILT`):
  `PV_PEAK_FLOOR_REL·0.02` below 400 Hz, log-ramping to `·3.0` above 2.5 kHz.
  Rationale: in a pluck the harmonics build faster than the fundamental and the
  broadband transient inflates `maxMag`, so a flat relative floor lets the
  harmonics register first. For the **down** voice that's an audible octave error
  — it halves only `2f0, 3f0…` → lowest synthesised partial `f0` → sounds an
  octave high until `f0` is finally tracked and `f0/2` appears. The low-end
  sensitivity catches `f0` in its first hop with energy; the strict top still
  suppresses HF churn.

### 7.5 Tracking — `pv_process_hop`, once per hop

After the peak flags:

1. **Peak list**: for each `pvBinPeak[k]`, parabolic sub-bin refine on
   `pvMag[k−1..k+1]` (offset `d` clamped `±0.5`), `pvPkFreq = pvFreq[k]` (already
   sub-bin-exact from the phase advance), `pvPkAmp = pvMag[k] / pv_hann_lobe(d)`
   (lobe-corrected true amplitude, `≈ A·PV_ANA/4`; `pv_hann_lobe` is a parabolic
   approximation of the Hann main lobe).
2. **Match** each peak to the nearest active `pvTrk[]` track within tolerance —
   `PV_TRK_TOL_BINS` (1.0 bin) once settled, but `· PV_TRK_YOUNG_TOL` (2.5×) for
   the track's first `PV_TRK_YOUNG_HOPS` (8) hops, because a fresh low partial's
   phase-advance frequency estimate jitters ±2–3 bins until the window fills — a
   tight tolerance there loses the peak, the track dies and is reborn, and the
   octave flickers through the attack. "Closest eligible wins" still prevents
   mismatches when a nearer peak exists. Unmatched peak → **birth** a track:
   `oPh* = 0` (the sine starts at a zero crossing → click-free regardless of ramp
   speed; every partial born the same hop starting at phase 0 also makes a sharp
   `t = 0` impulse → pluck-like attack), `oAm* = oTg* = oFr* = 0`, `age = 0`,
   `__DMB()`, then `active = 1`. Unmatched track → `miss++`; at
   `miss > PV_TRK_MISS` (6) its target amplitude is set to 0 (the ISR rings it
   down), at `miss ≥ PV_TRK_KILL` (18) `active = 0`. `PV_MAX_TRK` = 64.
3. **Set oscillator targets** for each live track: `oFrDn = freq·0.5`,
   `oFrUp = freq·2` (rad/sample; set to 0, muting the track for that voice, if
   `≥ PV_OSC_NYQ` = 3.04 — alias guard), `oTg* = pvPkAmp·PV_AMP_SCALE`
   (`= 4/PV_ANA`) `· pv_eq_lut(pvEq{Dn,Up}, oFr*)` — the per-partial EQ (§7.5c) is
   folded straight into the target amplitude, so the ISR never sees it.
4. **Build `pvOscList`** — the ≤`PV_OSC_MAX` loudest tracks by
   `score = max(oTg*, oAm*)`. **Hysteresis**: a track already in the list last hop
   gets `score · 1.6`, so membership doesn't flicker hop-to-hop. A track
   *re-entering* the list has its phase advanced by `oFr* · (gap · PV_HOP)` to
   catch up the hops it sat frozen (otherwise the phase jump clicks). `pvOscDrop`
   counts drops. `memcpy` into `pvOscList`, `__DMB()`, then publish `pvOscN`.

The task **only** writes `oFr*`, `oTg*`, `active`, `pvOscList`/`pvOscN`, and (at
birth, before `active`) `oPh*`/`oAm*`. Everything else about the oscillators is
the ISR's.

### 7.5b Synthesis — the oscillator bank, in the ISR

`pv_read_down()` / `pv_read_up()` each call `pv_osc_tick(dn)` once per output
sample. It reads `pvOscN`, `__DMB()`s (acquire the task's list + track writes),
then walks `pvOscList` — for each still-`active` track:

```
oAm += (oTg − oAm) · PV_AMP_K          // one-pole amplitude smoother (~1 ms, PV_AMP_K = 0.1) — click-free birth/death
oPh += oFr;  if (oPh ≥ 2π) oPh −= 2π   // single-subtract wrap (oFr < PV_OSC_NYQ < 2π)
Σ  += oAm · pv_sin_lut(oPh)            // (PV_SIN_N+1)-entry sine LUT in DTCM, linear-interpolated
```

Returns `pv_softclip(Σ · PV_GAIN_{DOWN,UP})` — a tanh-Padé soft clipper per voice
(the master `PV_OUT_GAIN` drives into it, catching the phase-0-birth peaks
without hard clipping and adding a little saturation). No window, no OLA, no
ring, no read gate — **output latency is only
the parameter age**: the params for a sample played at time `t` came from the
analysis ending `~[½..1½]·PV_HOP` before `t`, bounded by the backlog cap (§7.7)
to `~PV_MAX_BACKLOG·PV_HOP` — a few ms at `PV_HOP 128` — and ~0 on a held note.
Below `pvSteady` (task still in startup backlog) `pv_osc_tick` returns 0.

Cost: `pvOscN` (≤ `PV_OSC_MAX` = 32) iterations, ~25 cycles each, ×2 voices, per
sample — hard-capped regardless of how many partials are live. `pvTrkActive` /
`pvOscN` are debug globals. `pv_sin_lut` and `pv_softclip` are
`__attribute__((always_inline))`: at `-O0` a plain `static inline` becomes a real
`bl` per oscillator per sample and the I2S callback overruns (audio "hangs",
looping the last buffer).

**Race safety** (single Cortex-M7, ISR preempts task): `active`, `pvOscN` and the
`float` params are naturally-aligned → atomic writes, never torn. Birth writes
`oPh*`/`oAm*` into a slot the ISR is skipping (`active == 0`), then `__DMB()`,
then `active = 1`; the ISR's `__DMB()` after reading `pvOscN` pairs with it. A
mid-`pv_process_hop` tick just blends a few old and new track targets for one
sample — inaudible (params move slowly).

### 7.5c Per-partial EQ (`PV_EQ`, default **1**)

Shifting every partial by 0.5×/2× drags the guitar's body/pickup resonances with
it — the down octave goes dull, the up octave thin ("chipmunk"). Because each
partial is synthesised on its own, a fixed **gain-vs-frequency curve per voice**
fixes it for free: `pv_init` builds `pvEqDn` / `pvEqUp` (32-point LUTs over
log-frequency, 25 Hz … 12 kHz) by log-interpolating the `{Hz, gain}` control
points `cpDn` / `cpUp`. `pv_eq_lut` (one `log2f` + lerp) is evaluated once per
track per hop **in the task** and multiplied into `oTg*` (step 3 above), so the
ISR cost is zero. Down curve: sub cut, low-mid warmth. Up curve: strong low-mid
boost, progressive HF tame. Tune the control points by ear.

The earlier low-mixed **STFT residual** layer (broadband remainder through an
inverse-FFT/OLA base layer) was **removed** — it ran ~40 ms behind the
oscillators and trailed audibly on transients. History is in git.

### 7.6 Debug globals

`pvMaxLag` (peak `pvHopReady − pvHopDone` ever seen — should sit at
~`PV_MAX_BACKLOG`, not keep rising), `pvOverrunCnt` (backlog-cap skips — 1 at
startup normal; a steady climb just means `PV_HOP` is below the compute budget,
which is a valid choice), `pvHopCyc` / `pvHopCycMax` (cycles for the last *full*
hop vs `PV_HOP·480e6/SAMPLERATE`), `pvTrkActive` (live partials), `pvOscN`
(oscillators the ISR is running, ≤ `PV_OSC_MAX`), `pvOscDrop` (times a track fell
out of the shortlist — climbing = churn, listen for buzz).
`PV_TRIG_EXACT` swaps `pv_atan2f` for `libm`.

### 7.7 Concurrency

| State | Written by | Read by | Protection |
|---|---|---|---|
| `pvInRing` | ISR (`pv_write`) | task | task only reads frames whose hop boundary `pvHopReady` already counted; `__DMB()` release before `pvHopReady++`, acquire at the top of `pv_process_hop` |
| `pvW`, `pvHopReady` | ISR | ISR; task reads `pvHopReady` | `uint32` aligned = atomic |
| `pvHopDone` | task | task | task-only |
| `pvSteady` | task (after backlog empties) | ISR (gates `pv_osc_tick`) | `uint8` atomic; one-way 0→1 |
| `pvTrk[].active` | task (birth 0→1 after `__DMB()`; death 1→0) | ISR (`pv_osc_tick`) | `uint8` atomic; birth writes `oPh*`/`oAm*` into an *inactive* slot the ISR skips, then `__DMB()`, then `active`; ISR `__DMB()`s before reading the flags |
| `pvTrk[].oFr*`, `.oTg*` | task (once per hop) | ISR (per sample) | aligned `float` = atomic write, never torn; a one-sample stale/fresh blend at the hop boundary is inaudible |
| `pvTrk[].oPh*`, `.oAm*` | ISR (per sample) | ISR; task (phase catch-up on list re-entry, into an active slot) | aligned `float` = atomic; the task only touches `oPh*` of a track it is *adding back* to `pvOscList` this hop, one write, immediately before publishing `pvOscN` |
| `pvOscList[]`, `pvOscN` | task (once per hop) | ISR (`pv_osc_tick`) | `memcpy` list, `__DMB()`, then `pvOscN` (release); ISR reads `pvOscN`, `__DMB()` (acquire), then the list. Stale list for ≤1 sample at the boundary is inaudible. |
| `pvOscMember[]`, `pvTrkHop[]` | task | task | task-only (hysteresis + catch-up bookkeeping) |
| `pvWoken` | ISR | ISR (`pv_woken_take`) | taken + cleared each block |

**Backlog cap.** The ISR plays parameters from `pvHopDone`, so if the task falls
behind, the perceived latency = `(pvHopReady − pvHopDone)·PV_HOP` and it *grows
monotonically* — a CPU spike that costs one hop is never repaid, it just adds
permanent lag (each note's transient spectrum spikes `pvPkN` → a hop overruns →
+1). So the drain loop skips: when `pvHopReady − pvHopDone > PV_MAX_BACKLOG` (3),
`pvHopDone` jumps to `pvHopReady − 1` and the next `pv_process_hop` runs in
**resync** mode — FFT + magnitude/phase only, reseed `pvPrevPhase`, return
(the skipped hops make the inter-hop phase delta meaningless; one hop of held
oscillator params, inaudible). Latency stays bounded at ~`PV_MAX_BACKLOG` hops
**whether or not each hop fits its cycle budget** — which is what lets `PV_HOP`
be set below the budget on purpose (currently 128): the analysis then runs at
the CPU's sustainable rate, `pvOverrunCnt` climbs steadily (fine), and only a
`pvMaxLag` that drifts *above* `PV_MAX_BACKLOG` or audible tracking lag on fast
passages is a problem. **1 skip at startup is normal** (draining the DMA warm-up
burst). The oscillator bank itself never underruns — no input dependency, only
stale params.

### 7.8 Memory placement (why DTCM)

An FFT is memory-bound. History: at a 1024-point FFT a hop was ~2.44 M cycles vs
budget with only the I-cache on (~3.7 M without either cache); DTCM buffers cut it
to ~1.5 M. The D-cache (§1.2) then let `PV_ANA` grow to 4096.

**Placement** (`PV_DTCM` → `.dtcm_bss` in `DTCMRAM`; `PV_BINBUF` → plain D-cached
AXI). Split by access pattern:

| buffers | where | why |
|---|---|---|
| `pvFftA` instance, `pvFrame`/`pvSpec` (`PV_ANA`), `pvMag`/`pvPhase`/`pvPrevPhase`/`pvFreq` (`PV_ANA_BINS`), `pvSin` LUT, `pvEqDn`/`pvEqUp` | **DTCM** (~90 KB) | strided FFT butterflies + the analysis per-bin arrays the peak/track code hits randomly + the LUTs the ISR/task read — DTCM has no miss/eviction cost |
| `anaWin`, `pvBinPeak`, `pvTrk`/`pvPk*`, `pvOscList`, `pvOscMember`/`pvTrkHop`, task stack | D-cached AXI (`PV_BINBUF`) | sequential sweeps / ISR-touched track state — the D-cache streams these |
| `pvInRing` (16384) | D-cached AXI | large ring |

`.dtcm_bss` is `NOLOAD`, so `pv_init()` `memset`s every DTCM buffer before use.

Per-hop **task** budget = `PV_HOP·480e6/SAMPLERATE` (≈ 1.3 M cycles at
`PV_HOP 128`) — one 4096 forward FFT + the per-bin analysis sweeps + tracking +
the shortlist build. At a small `PV_HOP` a full hop **does not fit** this budget;
that is deliberate — the backlog cap (§7.7) skips the overflow, so the analysis
runs at the CPU's sustainable rate and `pvHopCyc` (last *full* hop) shows the
real cost while `pvOverrunCnt` counts the skips. The **ISR** additionally runs
the oscillator bank (§7.5b, ≤ `2·PV_OSC_MAX` sines/sample); watch that the I2S
callback still finishes well inside the ~42 µs callback period.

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
| output clamp `leftOut ∈ [−1,1]` | `processData` | mix overflow before the `int16` cast |
| PV: `pv_softclip` per voice | `pv_read_down/up` | the driven-hot down octave (phase-0 births spike) reaching the mix over ±1 |
| `bestS < 1e-9 → return 0` | search | correlation on silence |
| `den < −1e-9` before parabola divide | search | divide-by-zero in the peak refine |

Mix (`processData`, before the output clamp):
`leftOut = leftIn·2·dryS + (downOut·downS + upOut·upS)·PITCH_MIX_MAKEUP`.
The dry term carries a fixed `×2` so a full dry pot is unity at the output; the
`PITCH_MIX_MAKEUP` makeup is **wet-only** — `2.0f` for `PITCH_ENGINE_GRANULAR`
(windowed grain voices come out ~0.5–0.7×), `1.0f` for `PITCH_ENGINE_PV` (the
oscillator bank scales itself to unity and has its own per-voice gain + soft
clipper).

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
| `pvFrame`,`pvSpec` (`float[PV_ANA]`), `pvMag`/`pvPhase`/`pvPrevPhase`/`pvFreq` (`float[PV_ANA_BINS]`), `pvSin[PV_SIN_N+1]`, `pvEqDn`/`pvEqUp[32]`, `pvFftA` | **DTCM** | ≈ 90 KB of 128 (shares `DTCMRAM` with the main stack — check `.map`) |
| `anaWin[PV_ANA]`, `pvBinPeak`, `pvTrk[64]` (~5 KB), `pvPk*`, `pvOscList`/`pvOscMember`/`pvTrkHop`, `pvTaskStack[1536]` | D-cached AXI `RAM_D1` | ≈ 30 KB |
| `pvInRing[16384]` | D-cached AXI `RAM_D1` | 64 KB |
| `pvFftA` twiddles (CMSIS: 4096 rfft + 2048 cfft) | flash `.rodata` | ~40 KB |
| `adcData`+`dacData`+`potData` | `.dma_buffer` (non-cacheable, `RAM_D1`) | 256 B |

**CPU — `PITCH_ENGINE_GRANULAR`** (very rough; the granular engine predates the
caches being enabled — it's fine either way):

* per-sample ISR work — `2 voices × 2 heads` Catmull-Rom reads + windows +
  the 2 kHz (4th-order) and 160 Hz (2nd-order) biquads + mix ≈ 250–350 cycles
  → ~2 % at 48 kHz;
* each WSOLA search ≈ `(2·WSOLA_SEARCH/WSOLA_STEP) · (WSOLA_WIN/WSOLA_WIN_STEP)`
  MACs ≈ 1–3 k (plus a `sqrtf`+divide per correlation for the normalised metric);
  2 heads per grain per voice, all inside `wsolaTask` — a few % amortised, and
  crucially **not** in the ISR.

**CPU — `PITCH_ENGINE_PV`** (measured with `DWT->CYCCNT`; watch `pvHopCyc`):

* **ISR, per sample** — the oscillator bank: at most `PV_OSC_MAX` (32) tracks ×
  ~25 cycles (one-pole ramp + phase incr + LUT sin + soft clip), ×2 voices —
  **hard-capped** regardless of how many partials are live, unlike the earlier
  per-`pvTrkActive` cost. Roughly **~12–15 %** of the I2S callback budget at the
  cap. `pv_sin_lut` / `pv_softclip` must inline (`always_inline`) or the loop
  turns into a call per oscillator and overruns.
* **Task, per hop**: 1 forward 4096 FFT + per-bin analysis over 2049 bins
  (`sqrtf`, `pv_atan2f`, inst-freq, peak flags) + peak list + track matching +
  per-track EQ LUT + shortlist build. No inverse FFT. This is a fixed cost per
  full hop (`pvHopCyc`); `PV_HOP` sets how often it's *attempted*, and the
  backlog cap (§7.7) skips the ones that don't fit — so a small `PV_HOP` doesn't
  need to fit the budget, it just makes `pvOverrunCnt` climb.
* Load-bearing: **both caches on**, the FFT scratch + analysis per-bin arrays +
  sine/EQ LUTs in **DTCM**, `pv_atan2f` (Rajan poly, not `libm`).

**Timing headroom.** The ISR must finish its 2 samples well inside the ~42 µs
callback period; the `wsolaTask` search for a head must finish before that head wraps
(`grainSize / rate` samples after it was armed ≈ several ms of slack at
`WSOLA_TASK_LEAD = 0.22`). If a search is late, the grain simply reuses the
previous offset for one cycle — graceful, and inaudible on sustained material.

For `PITCH_ENGINE_PV`: a late analysis hop just means staler oscillator params,
never a dropout, and the backlog cap (§7.7) bounds how stale — so `PV_HOP` is a
free latency/freshness knob, `pvMaxLag` should stay at ~`PV_MAX_BACKLOG` and
`pvOverrunCnt` climbing is expected at small `PV_HOP`. The **ISR** also runs the
oscillator bank (§7.5b) — its per-sample budget must cover up to `2·PV_OSC_MAX`
sine evaluations on top of the existing per-sample work; `PV_OSC_MAX` is what
keeps that bounded.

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
| periodic tremolo / dropouts across the whole output (dry too) | ISR overrunning its ~42 µs callback slot | shrink per-sample work, raise `BUFFER_SIZE`, keep WSOLA out of the ISR |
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
| octaves sound clean but "synthetic" / no pick attack, no breath | expected — the path is pure additive sines (the broadband STFT residual was removed for its latency) | inherent to the model |
| octave "blooms in" over the first ~2–3 hops of a note | the analysis window fills before partials cross the peak threshold | smaller `PV_ANA` or `PV_HOP`; `PV_AMP_K` up |
| **down** octave jumps an octave high during the attack, then snaps back | the harmonics cross the peak floor before `f0` does, so the down voice halves only `2f0, 3f0…` → lowest partial `f0` | frequency-weighted floor (`PV_FLOOR_TILT`, §7.4) — lower `PV_FLOOR_LO_MULT` / raise `PV_FLOOR_LO_HZ` to catch `f0` sooner; a young track dying and being reborn also flickers it → `PV_TRK_YOUNG_HOPS` / `_TOL` up |
| gurgly / unstable on distorted or percussive guitar | inharmonic / noisy input → few stable tracks, thrashing births/deaths | raise `PV_TRK_MISS`/`PV_TRK_KILL` / `PV_TRK_YOUNG_HOPS`; this material is genuinely hard for a sine model |
| buzz on the octaves at a fixed rate | shortlist churn — a track flickering in/out of `pvOscList`, phase frozen while out | hysteresis + phase catch-up already handle this; if `pvOscDrop` climbs, raise `PV_OSC_MAX` or the hysteresis factor |
| dropouts / tremolo across the whole output incl. dry, or audio loops the last buffer | ISR overrun — the oscillator bank pushed `processData` past its slot (at `-O0` if the hot helpers didn't inline) | lower `PV_OSC_MAX`; confirm `-Og`; check `pvOscN` and the callback timing |
| latency creeps up with every note played (never recovers) | task falling behind unbounded → ISR plays ever-staler params. The `PV_MAX_BACKLOG` cap prevents this — if it still creeps, the cap isn't firing (check `pvOverrunCnt` moves) or something else writes `pvHopDone` | confirm `pvOverrunCnt` increments; `pvMaxLag` should sit at ~`PV_MAX_BACKLOG` |
| `pvOverrunCnt` climbs steadily during play | `PV_HOP` is below the per-hop compute budget — the analysis runs at the CPU's rate and skips the rest. **Not a fault** as long as `pvMaxLag ≈ PV_MAX_BACKLOG` and audio is clean; raise `PV_HOP` if the reduced analysis rate audibly hurts tracking | leave it, or `PV_HOP` up / `PV_ANA 2048`; confirm `-Og` |
| tracking sluggish on fast runs / trills | analysis rate limited by the backlog cap (each real hop is skipped-ahead) | raise `PV_HOP` so more hops fit; or cut `pvHopCyc` (`PV_ANA 2048`, confirm `-Og`) |
| zipper noise / clicks on notes | `PV_AMP_K` too large (ramp too abrupt) | lower `PV_AMP_K` toward 0.02 |
| up octave aliases / whistles on high notes | partial shifted past Nyquist | `PV_OSC_NYQ` guard should mute it (< π); check it's < 3.1 |
| clipping | `PV_GAIN_DOWN`/`PV_GAIN_UP` drive into the soft clipper too hard | trim by ear |
| flash `.rodata` overflow | a second FFT twiddle set got linked (e.g. generic `arm_rfft_fast_init_f32`, or a second instance) | length-specific inits only; keep to the one 4096 instance |

---

## 13. Deliberate limitations / extension points

* **Formant correction.** The **granular** engine has none — pitched voices carry
  the dry's spectral envelope scaled with them (down darker, up thinner). The
  **PV** engine has a fixed per-voice EQ curve (§7.5c) that puts most of it back;
  a signal-dependent `envIn(freq)/envIn(freq·ratio)` ratio (cepstral / LPC) would
  be more exact but needs the envelope estimate back in the task.
* **Ratios fixed at 0.5 / 2.0.** The oscillator bank handles any ratio for free
  (`oFr* = freq·ratio`); the octave assumption is only in the `main.h` `#define`s.
* **PV onset / transient.** A new note takes ~2–3 hops to fill the analysis
  window before its partials cross the peak threshold, then ramps in over
  `PV_AMP_K` — the attack softens, and there is no genuine pick noise (the
  broadband STFT residual that used to supply it was removed for its ~40 ms lag).
  An energy-envelope **onset detector** (drop the threshold + skip the amp ramp
  for the first hops of a note) was built and reverted — the `PV_HOP 128` +
  backlog-cap combination made the attack fast enough on its own. The deeper fix
  is a **recent-weighted / asymmetric analysis window** (weight toward the newest
  samples), which cuts the fill time at its source — costs peak separation on
  dense low material, needs the `PV_EXP_ADV` phase reference recomputed for the
  shifted window centroid; worth a `PV_WIN` A/B switch. A short-window transient
  path could reinstate time-aligned pick noise.
* **PV on noisy/distorted input.** The sine model is weak where the signal isn't
  a sum of stable partials.
* **One footswitch layer.** The 3 presets are `{Red, Blue, Green}` via 2
  switches; a third switch or a latch could add more.

---

## 14. File map

| File | Contents |
|---|---|
| `Core/Src/main.c` — `USER CODE` regions | dispatch + shared bits: `audioEngineInit`, `processData`, `StartDefaultTask`; granular engine (`#if PITCH_ENGINE_GRANULAR`): `grainReadAt`, `grainCorr[Up]`, `grainWsolaSearch[Up]`, `wsolaArm`, `grainVoice[Up]`, `wsTake`, `StartWsolaTask` |
| `Core/Src/pitchShiftPV.c` / `Core/Inc/pitchShiftPV.h` | pitch engine (`#if PITCH_ENGINE_PV`): FFT analysis + peak tracking + per-partial EQ + shortlist (`pv_process_hop`, task) → oscillator bank + soft clipper (`pv_osc_tick` in `pv_read_down/up`, ISR). API `pv_init`/`pv_start_task`/`pv_write`/`pv_read_down/up`/`pv_woken_take` |
| `Core/Inc/main.h` — `USER CODE BEGIN Private defines` | `PITCH_ENGINE` selector, `PITCH_RATIO_DOWN/UP`, `PITCH_MIX_MAKEUP` |
| `Core/Src/codecSetup.c` / `.h` | CS4270 reset + register config over I2C4 (slave mode, HPF off, right channel muted) |
| `Core/Src/freertos.c` | CubeMX RTOS scaffold, unused by the app |
| `Core/Src/stm32h7xx_it.c` | ISR vectors — DMA1_S0/S1 (I2S), DMA2_S0 (ADC), TIM1 tick |
| `Core/Inc/FreeRTOSConfig.h` | 1 kHz tick, prio 5 syscall ceiling, static+dynamic alloc, 15 KB heap |
| `Purgatory.ioc` | CubeMX config source of truth for clocks / pins / DMA |
| `STM32H750VBTX_FLASH.ld` | 128 KB flash, `RAM_D1` 512 KB as the default `.bss`/`.data` region |
