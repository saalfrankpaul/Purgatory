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
| Flash | 128 KB @ `FLASH_LATENCY_4`, ART accelerator on |
| RAM used by the engine | AXI SRAM `RAM_D1` (0x2400_0000, 512 KB) — the big `float` buffers land here |
| D-cache / I-cache | **OFF** |

### 1.2 MPU and the "no cache" decision

`MPU_Config()` installs one region covering the whole 4 GB space as
**non-cacheable, non-bufferable, no-execute, shareable**, then enables the MPU
with the default background map for privileged code. Net effect: caches are
effectively disabled for all data.

Consequences that shape the rest of the design:

* **No cache-coherency handling for DMA.** `adcData`, `dacData`, `potData` are
  touched by DMA and CPU with no `SCB_CleanInvalidateDCache` dances. This is the
  main reason caches are off — it removes an entire class of bugs.
* **Every RAM access is an AXI SRAM access at 240 MHz** (~2 CPU cycles latency,
  more under contention). The DSP is written to be cache-friendly anyway
  (sequential sweeps, power-of-two ring buffers), but the correlation search —
  which strides through history with `& mask` indexing — pays full price. That
  cost is precisely why the search was moved off the audio ISR (§5).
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
forever. The DMA is circular over the full `BUFFER_SIZE` (64 samples), and the
HAL raises two callbacks per lap:

* `HAL_I2SEx_TxRxHalfCpltCallback` → first half ready
* `HAL_I2SEx_TxRxCpltCallback` → second half ready

Each sets `inBufPtr` / `outBufPtr` to the correct half and calls `processData()`.
So `processData()` runs every `BUFFER_SIZE/2 = 32` sample-slots ≈ **667 µs**, and
processes `((BUFFER_SIZE/2) - 1) / 2` ≈ **16 left-channel samples** per call
(the loop steps `n += 2` over an interleaved stereo buffer).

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

```
┌─ I2S DMA IRQ (prio 5, ~667 µs period) ───────────────────────────────────────┐
│ processData()                                                                │
│   pick preset from foot-switches                                             │
│   for each of ~16 samples:                                                   │
│     grainBuf[grainWrite]   = leftIn                                          │
│     downOut = grainVoice(grainBuf, gvsDown)          ── may post a WSOLA job  │
│     y = 4th-order Butterworth LP (leftIn)                                     │
│     grainBufUp[grainWrite] = y                                              │
│     upOut  = grainVoiceUp(grainBufUp, gvsUp)         ── may post a WSOLA job  │
│     grainWrite = (grainWrite+1) & 8191                                       │
│     clamp NaN/Inf; out = 2·(dry·leftIn + oct_down·downOut + oct_up·upOut)     │
│   portYIELD_FROM_ISR(wsWoken)                                                │
└─────────────────────────────────────────────────────────────────────────────┘
        │ vTaskNotifyGiveFromISR (when a grain is ~WSOLA_TASK_LEAD from wrapping)
        ▼
┌─ wsolaTask (osPriorityBelowNormal, static 2 KB stack) ───────────────────────┐
│ for(;;):                                                                     │
│   ulTaskNotifyTake(pdTRUE, portMAX_DELAY)                                     │
│   for each of the 4 heads (down A/B, up A/B):                                 │
│     wsTake()  → critical-section snapshot of {rSelf, rRef, pend}              │
│     if pending: gvsX.offXn = grainWsolaSearch[Up](buf, rSelf, rRef)          │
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
`osKernelInitialize` → `osThreadNew(defaultTask)` + `osThreadNew(wsolaTask)` →
`osKernelStart()`.

`dataReadyFlag` is raised **inside `StartDefaultTask`**, not in `main()`.
Rationale: if audio were enabled before the scheduler is running, the first
`vTaskNotifyGiveFromISR` / `portYIELD_FROM_ISR` would fault (no task context, no
PendSV). Deferring the flag guarantees the RTOS is live before any grain can
wrap.

### 4.2 FPU flush-to-zero

`FPSCR |= (3 << 24)` (FZ + DN) is set in three places: `main()`'s `SysInit`,
`StartDefaultTask`, and `StartWsolaTask`. FreeRTOS lazily stacks the FPU context
per task, so each task must set it once. Without FTZ, denormal `float`s — which
appear naturally in a plucked note's exponential decay — trap into a slow
software path and cause periodic CPU spikes that were audible as dropouts in an
earlier iteration.

---

## 5. Granular pitch-shift engine

### 5.1 The delay line and the two-head model

```
grainBuf[8192]     raw dry history, written at grainWrite every sample
grainBufUp[8192]   anti-alias-LP'd copy, same write index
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
(`GRAIN_UP_LP_HZ = 6 kHz`) built as two cascaded RBJ biquads in Direct-Form-II-
transposed, coefficients computed once in `audioEngineInit` with the two
Butterworth pole-Q values (0.5412, 1.3066). A `+1e-18` bias on the biquad input
keeps the filter state out of denormal range. The down voice reads at 0.5× and
never aliases, so it reads `grainBuf` raw.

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
locks onto the best *waveform similarity* rather than the loudest region — the
intent is to stop it snapping to a side-peak on chords. A near-silent window
returns `−2` (never selected); the search returns offset `0` (neutral) when the
best score over the whole range is still ≤ 0. Cost: one `sqrtf` + divide per
correlation, absorbed by `wsolaTask` having plenty of headroom.

`WSOLA_WIN*` must span at least one period of the lowest note (~585 samples for
open low E). `WSOLA_SEARCH*` must be able to shift by ~one period so it can find
*any* alignment — and, by the `#error` guards, must stay below `GRAIN_BASE*` so
the search never reads past the write pointer.

**`WSOLA_WIN_STEP` turned out to be the sensitive parameter.** A fine stride
makes the correlation metric jagged and prone to locking onto a side-peak; a
coarse stride (**24**) smooths it and was the fix for the last residual
warble/dropouts on single notes, together with a search range and a
`GRAIN_BASE_DELAY` big enough to hold it.

**Chord warble** is inherent to a single-lag time-shift on polyphonic material —
the normalised metric and the failure-mode table cover the levers tried against
it.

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

## 7. Control path

* ADC1 samples all 9 pots into `potData[9]` via circular DMA, triggered by TIM3
  at 100 Hz. Nothing in software drives it; `potData` is simply always current.
* `StartDefaultTask` wakes every 5 ms (`osDelayUntil`, absolute-time cadence),
  maps each raw 10-bit reading to `[0,1)`, applies an EMA
  (`CONTROL_SETTING_ALPHA` — currently `0`, i.e. no smoothing) and a dead-zone
  (values below `0.055` snap to `0` for a clean "off"), then copies the 9 values
  into `controlData[9]` inside a short `taskENTER_CRITICAL()`.
* `processData` reads three of those nine (`dry`, `oct_down`, `oct_up`) **once
  per callback**, selected by the two foot-switches (`SW_1` → Blue preset,
  `SW_2` → Green, neither → Red). Reading them once per block, not per sample,
  keeps the switch/branch cost negligible and avoids mid-block preset changes.

The critical section is the only place `controlData` is written; `processData`
reads it without a lock, which is safe because each element is a single aligned
`float` (atomic) and a torn *set* of three values across a preset boundary is
inaudible.

---

## 8. Numerical robustness

| Guard | Where | Against |
|---|---|---|
| FZ + DN in `FPSCR` | `main`, both tasks | denormal-induced CPU spikes in note decays |
| `+1e-18` on biquad input | `processData` | biquad state decaying into denormal range |
| input clamp `leftIn ∈ [−1,1]` | `processData` | out-of-range codec samples |
| `downOut,upOut ∈ (−4,4)` else `0` | `processData` | a single `NaN`/`Inf` from a voice poisoning the mix via `NaN·0` (a zeroed gain does **not** save you) |
| output clamp `leftOut ∈ [−1,1]` | `processData` | mix overflow before the `int16` cast |
| `bestS < 1e-9 → return 0` | search | correlation on silence |
| `den < −1e-9` before parabola divide | search | divide-by-zero in the peak refine |

The final mix has a `× 2.0f` makeup gain (`(dry·leftIn + …) · 2`), applied before
the output clamp.

---

## 9. Resource budget

**RAM (all `static`, in `RAM_D1`):**

| Buffer | Bytes |
|---|---|
| `grainBuf[8192] float` | 32 KB |
| `grainBufUp[8192] float` | 32 KB |
| `grainEnv[512] float` | 2 KB |
| `adcData` + `dacData` (`int16[64]` ×2) | 256 B |
| `wsolaTaskStack[512] uint32` | 2 KB |
| task TCBs, `gvs*`, biquad state, `ws*` anchors | < 1 KB |
| **engine total** | **≈ 68 KB** of 512 KB |

FreeRTOS heap (`configTOTAL_HEAP_SIZE = 15 KB`) is nearly untouched — both
application tasks are statically allocated.

**CPU** (very rough, caches off):

* per-sample ISR work — `2 voices × 2 heads` Catmull-Rom reads + windows +
  biquad + mix ≈ 200–300 cycles → ~1–2 % at 48 kHz;
* each WSOLA search ≈ `(2·WSOLA_SEARCH/WSOLA_STEP) · (WSOLA_WIN/WSOLA_WIN_STEP)`
  MACs ≈ 1–3 k (plus a `sqrtf`+divide per correlation for the normalised metric);
  2 heads per grain per voice, all inside `wsolaTask` — a few % amortised, and
  crucially **not** in the ISR.

**Timing headroom.** The ISR must finish its ~16 samples well inside 667 µs; the
`wsolaTask` search for a head must finish before that head wraps
(`grainSize / rate` samples after it was armed ≈ several ms of slack at
`WSOLA_TASK_LEAD = 0.22`). If a search is late, the grain simply reuses the
previous offset for one cycle — graceful, and inaudible on sustained material.

---

## 10. Shared state / concurrency

| State | Written by | Read by | Protection |
|---|---|---|---|
| `grainBuf`, `grainBufUp` | ISR | ISR, `wsolaTask` | task only reads history slots `grainWrite` has already passed; no lock |
| `grainWrite` | ISR | ISR, (`wsolaArm` snapshots it) | `int32` aligned = atomic; task uses the snapshot, not the live value |
| `gvsX.phX/offX/armX` | ISR | ISR | ISR-only |
| `gvsX.offXn` | `wsolaTask` | ISR | single aligned `float` = atomic; double-buffered into `offX` at the wrap |
| `wsDnX_/wsUpX_ rSelf/rRef/pend` | ISR (`wsolaArm`) | `wsolaTask` (`wsTake`) | `taskENTER_CRITICAL` on the read side masks the ISR → consistent triple snapshot |
| `controlData[9]` | `defaultTask` (in critical section) | ISR | per-element atomic; torn preset across a switch is inaudible |
| `potData[9]` | ADC DMA | `defaultTask` | benign racing, values are just "recent" |
| `dataReadyFlag` | `defaultTask` (once) | ISR | write-once gate |
| `wsWoken` | ISR | ISR | reset at top of `processData`, yielded at the end |

---

## 11. Failure modes & how they present

| Symptom | Likely cause | Lever |
|---|---|---|
| periodic tremolo / dropouts across the whole output (dry too) | ISR overrunning its 667 µs slot | shrink per-sample work, raise `BUFFER_SIZE`, keep WSOLA out of the ISR |
| warble on sustained single notes | WSOLA not locking | `WSOLA_WIN` (≥ period), `WSOLA_SEARCH` (≥ period), `WSOLA_WIN_STEP` (coarser = smoother metric) |
| warble worse the lower you play | search range < low-note period, or `WSOLA_WIN` too short | raise `WSOLA_SEARCH*` / `WSOLA_WIN*`, raise `GRAIN_BASE*` to make room |
| warble on chords / wide inharmonic intervals | no single lag aligns all notes; misaligned notes glitch at grain seams | inherent; the normalised correlation metric is the current mitigation; larger `GRAIN_SIZE` / `WSOLA_WIN` help a little. Tried & reverted: offset smoothing, grain-length dither, 4-head/75 %-overlap |
| faint ~1 Hz flutter on some notes | stale `rRef` from the approximate projection (§6.3) | accepted; exact projection regresses other things |
| "sparkle" / fizz on the up octave | anti-alias LP too high or bypassed | lower `GRAIN_UP_LP_HZ` |
| clicks once per grain | offset latched mid-grain | `offXn`/`offX` double-buffer must latch only at the wrap (it does) |
| CPU spikes during note decay | FPU denormals | `FPSCR` FZ+DN in every context |

---

## 12. Deliberate limitations / extension points

* **No formant correction** — pitched voices carry the dry's spectral envelope
  scaled with them (down = darker, up = thinner). A spectral-tilt or LPC
  envelope-warp stage (~+15 ms) could be dropped in front of the voices.
* **Ratios fixed at 0.5 / 2.0.** Other intervals need genuine fractional-rate
  resampling in the read head, not just a different `rate`.
* **Mono WSOLA.** True polyphonic alignment would need per-partial tracking
  (which is what the removed phase-vocoder attempted, at a latency the pedal
  couldn't afford).
* **One footswitch layer.** The 3 presets are `{Red, Blue, Green}` via 2
  switches; a third switch or a latch could add more.

---

## 13. File map

| File | Contents |
|---|---|
| `Core/Src/main.c` — `USER CODE` regions | the entire engine: `audioEngineInit`, `processData`, `grainReadAt`, `grainCorr[Up]`, `grainWsolaSearch[Up]`, `wsolaArm`, `grainVoice[Up]`, `wsTake`, `StartWsolaTask`, `StartDefaultTask` |
| `Core/Src/codecSetup.c` / `.h` | CS4270 reset + register config over I2C4 (slave mode, HPF off, right channel muted) |
| `Core/Src/freertos.c` | CubeMX RTOS scaffold, unused by the app |
| `Core/Src/stm32h7xx_it.c` | ISR vectors — DMA1_S0/S1 (I2S), DMA2_S0 (ADC), TIM1 tick |
| `Core/Inc/FreeRTOSConfig.h` | 1 kHz tick, prio 5 syscall ceiling, static+dynamic alloc, 15 KB heap |
| `Purgatory.ioc` | CubeMX config source of truth for clocks / pins / DMA |
| `STM32H750VBTX_FLASH.ld` | 128 KB flash, `RAM_D1` 512 KB as the default `.bss`/`.data` region |
