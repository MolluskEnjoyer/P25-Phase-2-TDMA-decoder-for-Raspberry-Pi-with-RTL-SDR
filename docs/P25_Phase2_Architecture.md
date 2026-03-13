# SDR Trunk — P25 Phase 2 TDMA Decoding Pipeline Architecture

**Repository:** [DSheirer/sdrtrunk](https://github.com/DSheirer/sdrtrunk) (master branch, Java, GPL-3.0)  
**Audio Codec:** [DSheirer/jmbe](https://github.com/DSheirer/jmbe) (AMBE/IMBE Java library)  
**Purpose:** This document describes the complete P25 Phase 2 HDQPSK TDMA decoding pipeline for porting to C.

---

## Table of Contents

1. [High-Level Pipeline Overview](#1-high-level-pipeline-overview)
2. [DSP Components (IQ → Dibits)](#2-dsp-components-iq--dibits)
3. [TDMA Sync Detection & Superframe Framing](#3-tdma-sync-detection--superframe-framing)
4. [Timeslot Types & Data Unit IDs](#4-timeslot-types--data-unit-ids)
5. [Scrambling & Descrambling (LFSR)](#5-scrambling--descrambling-lfsr)
6. [Error Correction Codes (EDAC)](#6-error-correction-codes-edac)
7. [Message Processing & MAC Layer](#7-message-processing--mac-layer)
8. [Channel Tuning & Filtering](#8-channel-tuning--filtering)
9. [Audio Decoding](#9-audio-decoding)
10. [Key Constants & Parameters](#10-key-constants--parameters)
11. [Class Dependency Graph](#11-class-dependency-graph)
12. [Porting Notes for C](#12-porting-notes-for-c)

---

## 1. High-Level Pipeline Overview

```
IQ Samples (complex float pairs from SDR hardware)
       │
       ▼
 ┌─────────────────────┐
 │  ComplexGainControl  │   AGC — automatic gain control
 │  (IComplexGainControl)│
 └────────┬────────────┘
          │
          ▼
 ┌─────────────────────┐
 │  Baseband Filters    │   Separate I and Q FIR lowpass filters
 │  (IRealFilter x 2)  │   Designed per sample rate (coefficients cached)
 └────────┬────────────┘
          │
          ▼
 ┌─────────────────────┐
 │  CostasLoop (PLL)   │   Carrier frequency offset recovery
 │                      │   Modeled from KA1RBI's OP25/cqpsk.py
 └────────┬────────────┘
          │ (mixed/corrected complex samples)
          ▼
 ┌──────────────────────────────┐
 │  InterpolatingSampleBuffer   │   Stores samples, provides interpolated
 │                              │   current/middle samples for symbol timing
 └────────┬─────────────────────┘
          │
          ▼
 ┌──────────────────────────────┐
 │  DQPSKGardnerDemodulator     │   Gardner timing error detector
 │  + DQPSKGardnerSymbolEvaluator│  Differential decode → Dibit decisions
 └────────┬─────────────────────┘
          │ (stream of Dibit symbols: D00, D01, D10, D11)
          ▼
 ┌─────────────────────┐
 │  P25P2MessageFramer  │   Delegates to P25P2SuperFrameDetector
 └────────┬────────────┘
          │
          ▼
 ┌──────────────────────────────┐
 │  P25P2SuperFrameDetector     │   720-dibit fragment detection
 │  ├─ P25P2SyncDetector        │   Sync pattern correlation (40-bit pattern)
 │  ├─ DibitDelayBuffer (frag)  │   Circular buffer for 720+4 dibits
 │  ├─ DibitDelayBuffer (sync)  │   160+2 dibit delay for alignment
 │  └─ ScramblingSequence       │   Per-timeslot descrambling sequences
 └────────┬─────────────────────┘
          │ (SuperFrameFragment: 1440 bits)
          ▼
 ┌──────────────────────────────┐
 │  P25P2MessageProcessor       │   Extracts IISCH, Timeslots, MAC messages,
 │                              │   ESS (Encryption Sync Sequences)
 └────────┬─────────────────────┘
          │ (per-timeslot messages)
          ▼
 ┌─────────────────────────────────────────┐
 │  P25P2DecoderState (x2: TS1 + TS2)     │   Per-timeslot state machine
 │  ├─ PatchGroupManager (shared)          │   Call/control/data/idle states
 │  ├─ P25P2NetworkConfigurationMonitor    │
 │  └─ P25TrafficChannelManager            │
 └────────┬────────────────────────────────┘
          │
          ▼
 ┌──────────────────────────────┐
 │  P25P2AudioModule (x2)       │   AMBE voice frame extraction
 │  └─ jmbe AMBE codec          │   → PCM audio output
 └──────────────────────────────┘
```

**Entry point class:** `P25P2DecoderHDQPSK` (extends `P25P2Decoder`)  
**Factory:** `DecoderFactory.processP25Phase2()` wires everything together.

---

## 2. DSP Components (IQ → Dibits)

### 2.1 Automatic Gain Control (AGC)

- **Class:** `ComplexGainFactory.getComplexGainControl()` → `IComplexGainControl`
- Applied first to normalize the complex I/Q sample amplitude.

### 2.2 Baseband Filters

- **Class:** `FilterFactory.getRealFilter(float[] coefficients)` → `IRealFilter`
- **Two separate filters:** one for I channel, one for Q channel.
- Filter coefficients are designed per sample rate using `FIRFilterSpecification` and cached in a `Map<Double, float[]>`.
- Both scalar and SIMD-vector optimized implementations exist in the `dsp/filter` package.

### 2.3 Costas Loop (Carrier Recovery PLL)

**Class:** `io.github.dsheirer.dsp.psk.pll.CostasLoop` implements `IPhaseLockedLoop`

**Purpose:** Removes carrier frequency offset from the received signal.

**Key parameters:**
| Parameter | Value/Formula |
|-----------|--------------|
| `mLoopPhase` | Tracks current phase angle (radians) |
| `mLoopFrequency` | Current frequency offset estimate |
| `mMaximumLoopFrequency` | `2π × (symbolRate / 2) / sampleRate` |
| `mDamping` | `√2 / 2` (critical damping factor) |
| `mAlphaGain` | Proportional gain (from loop bandwidth) |
| `mBetaGain` | Integral gain (from loop bandwidth) |
| PLL Bandwidth | `PLLBandwidth.BW_300` (set in P25P2DecoderHDQPSK) |

**Core operations:**
```
// Per-sample phase tracking:
increment():
    mLoopPhase += mLoopFrequency
    
getCurrentVector():
    return Complex(cos(mLoopPhase), sin(mLoopPhase))

// Mix with incoming sample (removes frequency offset):
correctedSample = receivedSample × currentVector

// Phase error feedback:
adjust(phaseError):
    mLoopFrequency += betaGain × phaseError
    mLoopPhase += alphaGain × phaseError

// Phase inversion correction (±90° or 180°):
correctInversion(correction):
    mLoopFrequency += correction
    // Wrap to [-maxFreq, +maxFreq]
```

**Gain formulas (from Trondeau's blog):**
```
denominator = 1 + 2×damping×loopBW + loopBW²
alpha = 4×damping×loopBW / denominator
beta = 4×loopBW² / denominator
```

### 2.4 Interpolating Sample Buffer

**Class:** `io.github.dsheirer.dsp.psk.InterpolatingSampleBuffer`

**Purpose:** Circular delay line that stores I/Q samples and produces interpolated complex samples at arbitrary fractional timing offsets.

**Key parameters:**
| Parameter | Value |
|-----------|-------|
| `samplesPerSymbol` | `sampleRate / symbolRate` (25000/6000 ≈ 4.1667) |
| `sampleCounterGain` | `SYMBOL_TIMING_GAIN` = 0.1f |
| Max deviation | ±2% of nominal samples/symbol |
| Delay line size | `2 × floor(2 × samplesPerSymbol)` samples |

**Core operations:**
```
receive(sample):
    delayLineI[ptr] = sample.I
    delayLineI[ptr + 2×samplesPerSymbol] = sample.I   // duplicate for wrap-around
    delayLineQ[ptr] = sample.Q
    delayLineQ[ptr + 2×samplesPerSymbol] = sample.Q
    ptr = (ptr + 1) % (2×samplesPerSymbol)
    samplingPoint -= 1

hasSymbol():
    return samplingPoint < 1.0

getCurrentSample():   // Interpolated at current position (uses 8-tap interpolator)
getMiddleSample():    // Interpolated at half-symbol after current

resetAndAdjust(timingError):
    detectedSPS += timingError × detectedSPSGain
    clamp(detectedSPS, minSPS, maxSPS)
    samplingPoint += (detectedSPS + timingError × counterGain)
```

### 2.5 DQPSK Gardner Demodulator

**Class:** `io.github.dsheirer.dsp.psk.DQPSKGardnerDemodulator` extends `PSKDemodulator<Dibit>`

**Purpose:** Performs differential QPSK demodulation with Gardner timing error detection.

**Processing chain per sample (in PSKDemodulator.receive()):**
```
1. mReceivedSample = (inphase, quadrature)
2. mReceivedSample *= PLL.incrementAndGetCurrentVector()    // carrier removal
3. interpolatingBuffer.receive(mReceivedSample)
4. if interpolatingBuffer.hasSymbol():
       calculateSymbol()
```

**calculateSymbol() — DQPSKGardnerDemodulator:**
```
// Get interpolated samples (note: flipped naming in code)
middleSample = buffer.getCurrentSample()    // mid-point for Gardner TED
currentSample = buffer.getMiddleSample()    // actual symbol sample

// Differential decode: current × conj(previous)
middleSymbol.I = current.I × prevMiddle.I + current.Q × prevMiddle.Q
middleSymbol.Q = current.Q × prevMiddle.I - current.I × prevMiddle.Q
// (same for currentSymbol vs prevCurrentSample)

// Normalize to unit magnitude
middleSymbol.normalize()
currentSymbol.normalize()

// Evaluate via DQPSKGardnerSymbolEvaluator
symbolEvaluator.setSymbols(middleSymbol, currentSymbol)

// Feedback loops:
buffer.resetAndAdjust(symbolEvaluator.timingError)
PLL.adjust(symbolEvaluator.phaseError)

// Broadcast the Dibit decision
broadcast(symbolEvaluator.symbolDecision)
```

### 2.6 Gardner Symbol Evaluator

**Class:** `io.github.dsheirer.dsp.psk.DQPSKGardnerSymbolEvaluator`

**DQPSK constellation (after differential decode):**
| Quadrant | I > 0 | Q > 0 | Dibit | Angle |
|----------|-------|-------|-------|-------|
| +I, +Q  | yes   | yes   | D00 (+1) | +45° |
| -I, +Q  | no    | yes   | D01 (+3) | +135° |
| -I, -Q  | no    | no    | D10 (-1) | -135° |
| +I, -Q  | yes   | no    | D11 (-3) | -45° |

**Reference rotation vectors:**
```
ROTATE_FROM_PLUS_135  = Complex.fromAngle(-3π/4)
ROTATE_FROM_PLUS_45   = Complex.fromAngle(-π/4)
ROTATE_FROM_MINUS_45  = Complex.fromAngle(+π/4)
ROTATE_FROM_MINUS_135 = Complex.fromAngle(+3π/4)
```

**Gardner timing error detector:**
```
timingError = normalize(
    (prevSymbol.I - currentSymbol.I) × middleSymbol.I +
    (prevSymbol.Q - currentSymbol.Q) × middleSymbol.Q,
    0.3f  // clamp range
)
```

**Phase error:** Angular distance from the decided symbol to the reference point.

---

## 3. TDMA Sync Detection & Superframe Framing

### 3.1 P25 Phase 2 Frame Structure

P25 Phase 2 uses a **superframe** structure. Each superframe consists of **12 timeslots** organized into **2 half-superframes** of 6 timeslots each. The decoder processes **superframe fragments** of 720 dibits (1440 bits).

**Superframe fragment layout (720 dibits = 1440 bits):**
```
┌──────────┬────────────┬──────────┬────────────┬────────────────┬────────────┬────────────────┬────────────┐
│ I-ISCH1  │ TIMESLOT 1 │ I-ISCH2  │ TIMESLOT 2 │ S-ISCH1 (sync1)│ TIMESLOT 3 │ S-ISCH2 (sync2)│ TIMESLOT 4 │
│ 20 dibits│ 160 dibits │ 20 dibits│ 160 dibits │ 20 dibits      │ 160 dibits │ 20 dibits      │ 160 dibits │
└──────────┴────────────┴──────────┴────────────┴────────────────┴────────────┴────────────────┴────────────┘
 offset:  0        20         180        200          360              380           540             560    → 720
```

- **I-ISCH** = Informational Inter-Slot Signaling Channel (20 dibits each)
- **S-ISCH** = Synchronization Inter-Slot Signaling Channel (contains the sync pattern)
- **Timeslot** = 160 dibits = 320 bits each

Each timeslot carries 320 bits. The **Data Unit ID (DUID)** is a fragmented 8-bit field spread across bits: **0, 1, 74, 75, 244, 245, 318, 319** of the 320-bit timeslot.

### 3.2 Sync Pattern

**Sync word:** `FrameSync.P25_PHASE2_NORMAL` (40-bit pattern, carried in the 20-dibit S-ISCH fields)

**Detection parameters:**
| Parameter | Value |
|-----------|-------|
| Frame length | 1440 bits (720 dibits) |
| Sync lost threshold | 40 bits (in `MultiSyncPatternMatcher`) |
| `SYNC_MATCH_THRESHOLD` | Defined in `SoftSyncDetector` |
| Synchronized match threshold | ≤ 7 bit errors |
| Unsynchronized match threshold | ≤ 4 bit errors |

### 3.3 Sync Detection Flow

**Class:** `P25P2SyncDetector` → `MultiSyncPatternMatcher` → `SoftSyncDetector`

```
Dibit stream
    │
    ▼
P25P2SyncDetector.receive(dibit):
    mMatcher.receive(dibit.bit1, dibit.bit2)
    │
    ▼
MultiSyncPatternMatcher (frame=1440 bits, syncLost=40):
    ├── SoftSyncDetector (P25_PHASE2_NORMAL pattern)
    └── [Optional: PLLPhaseInversionDetectors for 90°/180° correction — currently commented out]
    │
    ▼ (triggers ISyncDetectListener.syncDetected(bitErrors))
```

### 3.4 SuperFrame Detector State Machine

**Class:** `P25P2SuperFrameDetector` implements `Listener<Dibit>, ISyncDetectListener`

**Two operating modes:**
1. **Unsynchronized:** Feeds dibits through delay buffer → sync detector. On sync detect, checks both sync1 (at offset 360) and sync2 (at offset 540) patterns.
2. **Synchronized:** Counts dibits (720 per fragment). At fragment boundary, checks both sync patterns. Handles ±1–2 dibit stuffing/deletion.

**Key buffers:**
- `mFragmentBuffer`: `DibitDelayBuffer(720 + 4)` — holds complete fragment + 2-dibit padding on each side
- `mSyncDetectionDelayBuffer`: `DibitDelayBuffer(160 + 2)` — delay for alignment

**Sync offset detection:** When synchronized, if sync patterns don't match at expected positions, the detector tries offsets of ±1 and ±2 dibits (with progressively tighter thresholds) to handle dibit stuffing/deletion.

**Fragment broadcast:**
```
broadcastFragment(bitErrors, dibitOffset):
    message = fragmentBuffer.getMessage(oversizeOffset + dibitOffset, 720 dibits)
    fragment = new SuperFrameFragment(message, timestamp, scramblingSequence)
    updateScramblingCode(fragment)  // auto-detect WACN/SYS/NAC
    broadcast(fragment)
```

---

## 4. Timeslot Types & Data Unit IDs

### 4.1 DataUnitID Enum

**Class:** `io.github.dsheirer.module.decode.p25.phase2.enumeration.DataUnitID`

The DUID is an 8-bit value (4-bit value + 4-bit parity):

| Value | Encoded (w/parity) | Name | Label | Description |
|-------|-------------------|------|-------|-------------|
| 0 | 0x00 | VOICE_4 | VOICE-4 | 4-voice frame timeslot (4 IMBE/AMBE frames) |
| 3 | 0x39 | SCRAMBLED_SACCH | SACCH-S | Scrambled Slow Associated Control Channel |
| 6 | 0x65 | VOICE_2 | VOICE-2 | 2-voice frame timeslot (2 IMBE/AMBE + ESS) |
| 9 | 0x9A | SCRAMBLED_FACCH | FACCH-S | Scrambled Fast Associated Control Channel |
| 10 | 0xA3 | SCRAMBLED_DATCH | DATCH-S | Motorola TDMA Data Channel (APX-NEXT) |
| 12 | 0xC6 | UNSCRAMBLED_SACCH | SACCH-U | Unscrambled SACCH |
| 13 | 0xD1 | UNSCRAMBLED_LCCH | LOCCH-U | Logical Control Channel |
| 15 | 0xFF | UNSCRAMBLED_FACCH | FACCH-U | Unscrambled FACCH |
| 1,2,4,5,7,8,11,14 | various | RESERVED_x | — | Reserved |

### 4.2 Timeslot Class Hierarchy

```
P25P2Message
  └─ Timeslot (abstract base)
       ├─ AbstractVoiceTimeslot (abstract)
       │    ├─ Voice4Timeslot     — 4 AMBE voice frames (VOICE_4)
       │    └─ Voice2Timeslot     — 2 AMBE voice frames + ESS (VOICE_2)
       ├─ AbstractSignalingTimeslot (abstract)
       │    ├─ SacchTimeslot      — Slow Associated Control Channel
       │    ├─ FacchTimeslot      — Fast Associated Control Channel
       │    └─ LcchTimeslot       — Logical Control Channel
       ├─ DatchTimeslot           — Motorola TDMA Data Channel
       └─ UnknownTimeslot         — Unknown/reserved DUID
```

### 4.3 TimeslotFactory

**Class:** `TimeslotFactory.getTimeslot(message, scramblingSequence, timeslot, timestamp)`

Routes based on DUID:
```java
switch(dataUnitID) {
    case VOICE_4:          → new Voice4Timeslot(msg, scramble, ts, time)
    case VOICE_2:          → new Voice2Timeslot(msg, scramble, ts, time)
    case SCRAMBLED_FACCH:  → new FacchTimeslot(msg, scramble, ts, time)
    case SCRAMBLED_SACCH:  → new SacchTimeslot(msg, scramble, ts, time)
    case SCRAMBLED_DATCH:  → new DatchTimeslot(msg, scramble, ts, time)
    case UNSCRAMBLED_FACCH → new FacchTimeslot(msg, ts, time)
    case UNSCRAMBLED_SACCH → new SacchTimeslot(msg, ts, time)
    case UNSCRAMBLED_LCCH  → new LcchTimeslot(msg, ts, time)
    default:               → new UnknownTimeslot(msg, ts, time, duid)
}
```

### 4.4 LCH Types (from I-ISCH)

**Class:** `io.github.dsheirer.module.decode.p25.phase2.enumeration.LCHType`

| Value | Type | Description |
|-------|------|-------------|
| 0 | VCH | Voice Channel |
| 1 | DCH | Data Channel |
| 2 | RESERVED | Reserved |
| 3 | LCCH | Logical Control Channel |

### 4.5 I-ISCH Structure

The Informational Inter-Slot Signaling Channel (I-ISCH) carries:
- **LCH Type** — VCH, DCH, RESERVED, or LCCH
- **Channel Number** — (channel_number + 1 = timeslot 1 or 2)
- **ISCH Sequence** — location within superframe (1, 2, or 3/final)
- **BER** — Bit Error Rate indicator
- **RF Level** — Signal strength indicator

---

## 5. Scrambling & Descrambling (LFSR)

### 5.1 Scramble Parameters

**Class:** `ScrambleParameters` — contains WACN (20-bit), System ID (12-bit), NAC (12-bit)

These are obtained from Network Status Broadcast messages (auto-detected) or configured manually.

### 5.2 Linear Feedback Shift Register

**Class:** `LinearFeedbackShiftRegister`

**Generates** a 4320-bit scrambling sequence from the WACN/System/NAC seed.

**Scrambling sequence segmentation (per superframe):**
```
Total LFSR output: 4320 bits
Divided into 12 segments of 320 bits each:
    - Starting at bit 20 of each 360-bit interval
    - Segments: bits [20..340), [380..700), [740..1060), ...

for x in range(20, 4320, 360):
    segment[i] = lfsrSequence[x : x+320]
```

### 5.3 Descrambling

**In Timeslot constructor (scrambled variant):**
```
message.xor(scramblingSequence)
```

Simple bitwise XOR of the 320-bit timeslot data with the corresponding 320-bit segment from the scrambling sequence.

### 5.4 ScramblingSequence Class

**Class:** `ScramblingSequence` — manages the 12 scrambling segments

```
update(wacn, system, nac):
    lfsr = new LinearFeedbackShiftRegister()
    fullSequence = lfsr.generateScramblingSequence(wacn, system, nac)  // 4320 bits
    for x = 20 to 4320 step 360:
        segments.add(fullSequence[x : x+320])

getTimeslotSequence(timeslotIndex):  // 0-11
    return segments[timeslotIndex]
```

---

## 6. Error Correction Codes (EDAC)

### 6.1 EDAC Classes Used by P25 Phase 2

Located in `io.github.dsheirer.edac`:

| Class | Code | Used For |
|-------|------|----------|
| `ReedSolomon_63_35_29_P25` | RS(63,35,29) | FACCH, SACCH, LCCH timeslots |
| `ReedSolomon_24_12_13_P25` | RS(24,12,13) | P25 P1 TDULC (shared code) |
| `ReedSolomon_24_16_9_P25` | RS(24,16,9) | Header Data Unit |
| `ReedSolomon_63_47_17_P25` | RS(63,47,17) | Various |
| `ReedSolomon_44_16_29_P25` | RS(44,16,29) | Various |
| `CRCP25` | CRC-12, CRC-16 | FACCH (CRC-12), SACCH (CRC-12), LCCH (CRC-16) |
| `Golay18` / `Golay23` / `Golay24` | Golay codes | Various P25 messages |
| `Hamming10` / `Hamming13` / `Hamming15`+ | Hamming codes | Various P25 messages |
| `BerlekempMassey` | — | RS syndrome polynomial solving |
| `Binary40_9_16` | (40,9,16) | NID/sync related |
| `trellis/` (subdirectory) | Trellis ½ rate | Various P25 trellis coded data |
| `bch/` (subdirectory) | BCH codes | P25 P1 NID error correction |

### 6.2 FACCH/SACCH/LCCH Reed-Solomon Decoding

The signaling timeslots (FACCH, SACCH, LCCH) use `ReedSolomon_63_35_29_P25`:

**SACCH processing example (from SacchTimeslot.getMacMessages()):**
```
1. Extract 6-bit symbols from the 320-bit timeslot at defined INFO/PARITY field positions
2. Run RS(63,35,29) decode on the symbol array
3. If irrecoverable errors → create MacStructureFailedRS
4. Otherwise → reassemble corrected binary message
5. Apply CRC-12 check (CRCP25.crc12_SACCH)
6. Parse MAC messages via MacMessageFactory
```

**LCCH uses:** `ReedSolomon_63_35_29_P25` + CRC-16 (`CRCP25.crc16_LCCH`)

### 6.3 CRC Checks in MacMessageFactory

```java
if (dataUnitID.isFACCH())    → CRCP25.crc12_FACCH(message)
if (dataUnitID.isLCCH())     → CRCP25.crc16_LCCH(message)
if (dataUnitID.isSACCH())    → CRCP25.crc12_SACCH(message)
```

---

## 7. Message Processing & MAC Layer

### 7.1 P25P2MessageProcessor

**Class:** `P25P2MessageProcessor` implements `Listener<IMessage>`

Receives `SuperFrameFragment` messages and extracts:

1. **I-ISCH messages** (x2 per fragment) — broadcast directly
2. **Timeslots** (x4 per fragment) — processed per type:
   - **DatchTimeslot** → broadcast directly
   - **AbstractSignalingTimeslot** (SACCH/FACCH/LCCH) → extract `MacMessage` list, process by MAC PDU type:
     - `MAC_1_PTT` (Push-to-Talk)
     - `MAC_2_END_PTT` (End PTT)
     - `MAC_3_IDLE` / `MAC_4_ACTIVE` / `MAC_6_HANGTIME` → extract `MacStructure` and broadcast with timeslot ID
   - **AbstractVoiceTimeslot** → route to ESS processor by timeslot:
     - Timeslot 1 → `ESSProcessor1`
     - Timeslot 2 → `ESSProcessor2`
     - On `Voice2Timeslot`: extract `EncryptionSynchronizationSequence`, broadcast, reset ESS processor

### 7.2 MAC Messages & Opcodes

**Class:** `MacOpcode` enum — defines ~200+ MAC layer opcodes

Categories include:
- Push-to-Talk, End PTT, Idle, Active, Hangtime
- Group/Unit Voice Channel Grants
- Network Status Broadcast (Implicit/Explicit)
- RFSS/Adjacent Status Broadcast
- Telephone Interconnect
- SNDCP Data Channel
- Vendor-specific (Motorola, L3Harris)
- Multi-fragment messages (extended LCCH)

### 7.3 Decoder State Machine

**Class:** `P25P2DecoderState` extends `TimeslotDecoderState`

**States:** CALL, CONTROL, DATA, IDLE

**Per-timeslot processing:**
- Voice timeslots → manage call state, track talk groups, subscriber IDs
- Signaling timeslots → process MAC messages, handle channel grants
- EncryptionSynchronizationSequence → track encryption parameters
- DatchTimeslot → Motorola data channel handling

**Shared resources:**
- `PatchGroupManager` — shared between both timeslot decoder states
- `P25TrafficChannelManager` — traffic channel allocation

---

## 8. Channel Tuning & Filtering

### 8.1 Channel Specification

**Class:** `DecodeConfigP25Phase2`

```java
ChannelSpecification(
    50000.0,   // sample rate (Hz) — overall channel sample rate
    12500,     // channel spacing (Hz)
    6500.0,    // pass frequency (Hz) — filter passband edge
    7200.0     // stop frequency (Hz) — filter stopband edge
)
```

### 8.2 Baseband Filter Design

Filter coefficients are designed using `FIRFilterSpecification` in `P25P2DecoderHDQPSK`:
- Separate I and Q lowpass filters
- Coefficients cached per sample rate in `mBasebandFilters` map
- Both scalar and SIMD-optimized `IRealFilter` implementations

### 8.3 Frequency Band System

**Class:** `P25FrequencyBand` — defines frequency bands for channel calculation

```
downlinkFrequency = baseFrequency + (channelSpacing × channelNumber)
uplinkFrequency = downlinkFrequency + transmitOffset
```

### 8.4 Channel Number → Timeslot Mapping

**Class:** `P25P2Channel`
```
timeslot = channelNumber % timeslotCount   // timeslotCount = 2 for P25P2
```
- Always 2 timeslots for P25 Phase 2
- `isTDMAChannel()` = true

---

## 9. Audio Decoding

### 9.1 Voice Timeslots

**Voice4Timeslot:** Contains 4 AMBE/IMBE voice frames (160 dibits = 320 bits)
**Voice2Timeslot:** Contains 2 AMBE/IMBE voice frames + Encryption Synchronization Sequence (ESS)

### 9.2 Audio Module

**Class:** `P25P2AudioModule` — one per timeslot

- Extracts voice frames from `AbstractVoiceTimeslot.getVoiceFrames()` → list of `BinaryMessage`
- Feeds to jmbe AMBE codec for decoding to PCM audio
- Created in `DecoderFactory`: one for `TIMESLOT_1`, one for `TIMESLOT_2`

### 9.3 ESS Processing

**Class:** `ESSProcessor` — one per timeslot in `P25P2MessageProcessor`

- Accumulates ESS fragments from Voice4 and Voice2 timeslots
- On Voice2Timeslot receipt: extracts complete `EncryptionSynchronizationSequence`
- Reports encryption algorithm ID and key ID for encrypted call detection

---

## 10. Key Constants & Parameters

| Constant | Value | Description |
|----------|-------|-------------|
| Symbol Rate | 6000 symbols/sec | P25 Phase 2 symbol rate |
| Sample Rate | 25000 Hz | Default internal sample rate |
| Samples/Symbol | ~4.1667 | 25000 / 6000 |
| Modulation | HDQPSK | Harmonic DQPSK |
| Timeslots | 2 | TDMA timeslot count |
| Timeslot size | 320 bits (160 dibits) | Per timeslot |
| Fragment size | 1440 bits (720 dibits) | 4 timeslots + 4 ISCHs |
| Sync pattern length | 40 bits (20 dibits) | S-ISCH sync pattern |
| Sync1 offset | 360 dibits from fragment start | After TS1+TS2+2×IISCH |
| Sync2 offset | 540 dibits from fragment start | After TS1+TS2+TS3+3×IISCH |
| ISCH size | 40 bits (20 dibits) | I-ISCH and S-ISCH |
| Scrambling seq length | 4320 bits total, 320 bits per segment | 12 segments per superframe |
| LFSR seed | WACN(20) + System(12) + NAC(12) = 44 bits | Scrambling seed |
| DUID bit positions | bits 0,1,74,75,244,245,318,319 | Fragmented 8-bit field |
| Symbol timing gain | 0.1f | Gardner TED gain |
| PLL bandwidth | BW_300 | Costas loop bandwidth |
| Sync detect threshold | 4 bit errors (unsync) / 7 bit errors (sync) | Hamming distance |
| Channel bandwidth | 12.5 kHz | P25 Phase 2 channel width |
| Filter passband | 6.5 kHz | Baseband filter |
| Filter stopband | 7.2 kHz | Baseband filter |
| SACCH max octets | 168 bits (180 - 12 CRC) | Usable SACCH payload |

---

## 11. Class Dependency Graph

```
DecoderFactory.processP25Phase2()
├── P25P2DecoderHDQPSK
│   ├── IComplexGainControl (AGC)
│   ├── IRealFilter × 2 (I/Q baseband)
│   ├── CostasLoop (PLL)
│   ├── InterpolatingSampleBuffer
│   ├── DQPSKGardnerDemodulator
│   │   └── DQPSKGardnerSymbolEvaluator
│   └── P25P2MessageFramer
│       └── P25P2SuperFrameDetector
│           ├── P25P2SyncDetector
│           │   ├── MultiSyncPatternMatcher
│           │   └── SoftSyncDetector
│           ├── DibitDelayBuffer × 2
│           └── ScramblingSequence
│               └── LinearFeedbackShiftRegister
├── P25P2MessageProcessor
│   └── ESSProcessor × 2
├── P25P2DecoderState × 2 (TS1 + TS2)
│   ├── PatchGroupManager (shared)
│   ├── P25P2NetworkConfigurationMonitor
│   └── P25TrafficChannelManager
├── P25P2AudioModule × 2 (TS1 + TS2)
│   └── jmbe AMBE codec
└── TimeslotFactory
    ├── Voice4Timeslot → AbstractVoiceTimeslot → Timeslot
    ├── Voice2Timeslot → AbstractVoiceTimeslot → Timeslot
    ├── SacchTimeslot → AbstractSignalingTimeslot → Timeslot
    │   └── ReedSolomon_63_35_29_P25 + CRCP25.crc12_SACCH
    ├── FacchTimeslot → AbstractSignalingTimeslot → Timeslot
    │   └── ReedSolomon_63_35_29_P25 + CRCP25.crc12_FACCH
    ├── LcchTimeslot → AbstractSignalingTimeslot → Timeslot
    │   └── ReedSolomon_63_35_29_P25 + CRCP25.crc16_LCCH
    ├── DatchTimeslot → Timeslot
    └── UnknownTimeslot → Timeslot
```

---

## 12. Porting Notes for C

### 12.1 Data Types Mapping

| Java Type | C Equivalent | Notes |
|-----------|-------------|-------|
| `float` | `float` | 32-bit IEEE 754 |
| `double` | `double` | 64-bit IEEE 754 |
| `Complex` (custom) | `typedef struct { float i, q; } complex_f;` | Or use C99 `_Complex float` |
| `CorrectedBinaryMessage` | `uint8_t[]` + bit manipulation macros | Java uses arbitrary-length `BitSet` |
| `BinaryMessage` | `uint8_t[]` + length | Fixed-size bit arrays |
| `Dibit` (enum: D00, D01, D10, D11) | `uint8_t` (0-3) | 2-bit symbol |
| `Listener<T>` (callback interface) | Function pointer `void (*callback)(T*)` | |
| `Broadcaster<T>` | Array of function pointers | Fan-out pattern |
| `Map<K,V>` | Hash table or fixed lookup | Filter coefficient cache |
| `List<T>` | Dynamic array or linked list | |
| `enum` with methods | `enum` + switch/function | Java enums are richer |

### 12.2 Critical Algorithms to Port

1. **CostasLoop** — PLL with alpha/beta gains, phase increment, frequency tracking
2. **InterpolatingSampleBuffer** — Circular delay line with 8-point interpolation
3. **DQPSKGardnerDemodulator** — Differential decode + Gardner TED
4. **DQPSKGardnerSymbolEvaluator** — Constellation slicer + phase/timing error
5. **ScramblingSequence + LFSR** — 44-bit LFSR → 4320-bit sequence → 12×320-bit segments
6. **SuperFrameDetector** — Circular dibit buffer, dual sync pattern detection, ±2 dibit offset correction
7. **ReedSolomon_63_35_29_P25** — GF(2^6) RS decoder with Berlekamp-Massey
8. **CRC-12/CRC-16** — P25-specific CRC polynomials
9. **TimeslotFactory** — DUID extraction from fragmented bit positions + routing
10. **MacMessageFactory** — MAC opcode parsing and structure extraction

### 12.3 Architecture Suggestions for C

```c
// Suggested C module structure:
p25p2_decoder.h/c          // Top-level decoder (replaces P25P2DecoderHDQPSK)
costas_loop.h/c            // PLL
interpolating_buffer.h/c   // Sample buffer with interpolation
dqpsk_demod.h/c            // Gardner demodulator + symbol evaluator
sync_detector.h/c          // Sync pattern matching
superframe_detector.h/c    // Fragment framing (replaces P25P2SuperFrameDetector)
scrambling.h/c             // LFSR + scrambling sequences
timeslot.h/c               // Timeslot parsing + DUID extraction
reed_solomon.h/c           // RS(63,35,29) decoder
crc_p25.h/c                // CRC-12/CRC-16
mac_message.h/c            // MAC layer parsing
message_processor.h/c      // Fragment → timeslot → message routing
decoder_state.h/c          // Per-timeslot state machine
```

### 12.4 Key Considerations

1. **Bit manipulation:** Java's `BitSet` operations (`xor`, `get`, `set`, `clear`) need equivalent C macros/functions for arbitrary-length bit arrays.

2. **Interpolation:** The `InterpolatorScalar` uses an 8-tap interpolation filter. Verify the exact coefficients from the source.

3. **Reed-Solomon:** The RS decoder operates over GF(2^6) for the 63-symbol codes. You may want to use a pre-existing C RS library or port the `BerlekempMassey` + `ReedSolomon_63_P25` implementation.

4. **Thread safety:** The Java implementation uses separate threads for different modules. In C, you can use a single-threaded pipeline or explicit thread synchronization.

5. **AMBE/IMBE codec:** The jmbe library is Java-only. You'll need a C AMBE/IMBE decoder (e.g., mbelib, codec2 AMBE support, or a proprietary implementation).

6. **Filter design:** The baseband filter coefficients are generated at runtime from `FIRFilterSpecification`. For C, you can either port the Parks-McClellan filter design algorithm or pre-compute and hard-code the coefficients for 25000 Hz sample rate.

7. **SIMD optimization:** The Java codebase has both scalar and vector (Java Vector API) implementations of filters and the differential demodulator. For C, consider SSE/AVX or NEON intrinsics.

---

## Source Files Reference

| Component | Java Source Path |
|-----------|-----------------|
| Main decoder | `module/decode/p25/phase2/P25P2DecoderHDQPSK.java` |
| Base decoder | `module/decode/p25/phase2/P25P2Decoder.java` |
| Message framer | `module/decode/p25/phase2/P25P2MessageFramer.java` |
| Superframe detector | `module/decode/p25/phase2/P25P2SuperFrameDetector.java` |
| Sync detector | `module/decode/p25/phase2/P25P2SyncDetector.java` |
| Sync pattern | `module/decode/p25/phase2/P25P2SyncPattern.java` |
| Message processor | `module/decode/p25/phase2/P25P2MessageProcessor.java` |
| Decoder state | `module/decode/p25/phase2/P25P2DecoderState.java` |
| Audio module | `module/decode/p25/phase2/P25P2AudioModule.java` |
| Timeslot base | `module/decode/p25/phase2/timeslot/Timeslot.java` |
| Timeslot factory | `module/decode/p25/phase2/timeslot/TimeslotFactory.java` |
| SACCH | `module/decode/p25/phase2/timeslot/SacchTimeslot.java` |
| FACCH | `module/decode/p25/phase2/timeslot/FacchTimeslot.java` |
| LCCH | `module/decode/p25/phase2/timeslot/LcchTimeslot.java` |
| Voice 4 | `module/decode/p25/phase2/timeslot/Voice4Timeslot.java` |
| Voice 2 | `module/decode/p25/phase2/timeslot/Voice2Timeslot.java` |
| DATCH | `module/decode/p25/phase2/timeslot/DatchTimeslot.java` |
| Scrambling seq | `module/decode/p25/phase2/timeslot/ScramblingSequence.java` |
| LFSR | `module/decode/p25/phase2/timeslot/LinearFeedbackShiftRegister.java` |
| DataUnitID | `module/decode/p25/phase2/enumeration/DataUnitID.java` |
| ScrambleParams | `module/decode/p25/phase2/enumeration/ScrambleParameters.java` |
| LCHType | `module/decode/p25/phase2/enumeration/LCHType.java` |
| I-ISCH | `module/decode/p25/phase2/message/isch/IISCH.java` |
| SuperFrameFragment | `module/decode/p25/phase2/message/SuperFrameFragment.java` |
| MAC factory | `module/decode/p25/phase2/message/mac/MacMessageFactory.java` |
| MAC opcodes | `module/decode/p25/phase2/message/mac/MacOpcode.java` |
| Costas Loop | `dsp/psk/pll/CostasLoop.java` |
| PSK demod base | `dsp/psk/PSKDemodulator.java` |
| Gardner demod | `dsp/psk/DQPSKGardnerDemodulator.java` |
| Symbol evaluator | `dsp/psk/DQPSKGardnerSymbolEvaluator.java` |
| Interp buffer | `dsp/psk/InterpolatingSampleBuffer.java` |
| Dibit | `dsp/symbol/Dibit.java` |
| FrameSync | `dsp/symbol/FrameSync.java` |
| RS(63,35,29) | `edac/ReedSolomon_63_35_29_P25.java` |
| RS base | `edac/ReedSolomon_63_P25.java` |
| CRC P25 | `edac/CRCP25.java` |
| Trellis | `edac/trellis/` |
| Config | `module/decode/p25/phase2/DecodeConfigP25Phase2.java` |
| Factory | `controller/channel/map/DecoderFactory.java` |
| Channel | `module/decode/p25/phase2/P25P2Channel.java` |
| Freq band | `module/decode/p25/reference/P25FrequencyBand.java` |

*All paths relative to: `src/main/java/io/github/dsheirer/`*
