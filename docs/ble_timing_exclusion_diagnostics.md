# Fix 9B-2B3B: publication timing exclusion evidence

The observer-only correction in [B3C](ble_coherent_publication_timing.md) now
uses fresh evaluation time. This document retains B3B's historical diagnostics
and verification. E still reports the saved application tick; the added F and
fc fields identify the current authoritative observer comparison.

This stage records evidence only. FUTURE_COMPLETION exclusions, original timing
acceptance, baseline invalidation, deadlines, Pairing ACK checks, scheduler,
dwell, GAP lifecycle, frames and message counters are unchanged. The existing
STRICT preparation and independent System TX OFF defaults are unchanged. UTC
source quality remains UNVERIFIED and BUR0030 remains OPEN.

## Collection and timing provenance

`RidBlePublicationTiming` collects per-message counters independently of L4 and
of diagnostic printing. One fixed last-exclusion record is shared across types;
it is copied by value and replaced only on a subsequent exclusion. Its cumulative
`n` counts excluded observations across types, not print events. Successful
observations do not clear this record. Intermediate failures can be coalesced;
the per-type histograms retain their counts. Diagnostic counts saturate rather
than wrap, with saturation flags separate from the existing timing counters.

The record preserves the diagnostic START request identity, actual frozen
Location BLE selection/System pairing handle when available, message index,
original request tick R, callback tick C, saved evaluation tick E, fresh processing
tick P, availability flags, reason and modular/signed differences:

- R: original main-loop timestamp used when issuing START.
- C: `Esp32RidBleTransport::enqueue()` samples `esp_timer_get_time()/1000` in
  the GAP callback, before queueing. No callback Serial output is added.
- E: original `RidBleBroadcaster::update(nowMs, ...)` argument, still passed
  unchanged to the observer and existing Pairing/ACK/lifecycle decisions.
- P: `Esp32RidBleTransport::poll()` samples `esp_timer_get_time()/1000`
  immediately after a successful `xQueueReceive()`. This is separate diagnostic
  metadata, never an acceptance-time replacement. The overflow sentinel has no
  dequeued callback or processing timestamp. Older fake transports explicitly
  leave P unavailable unless they supply it.

Arduino millis and these ESP timer values use the same monotonic clock domain,
truncated to UInt32 milliseconds. Zero is a legitimate tick. Explicit flags,
not a zero sentinel, control availability. The queue capacity remains eight;
its element grows only to retain the additional processing tick and flag.

Differences are C-R (`cr`), E-C (`ec`), P-C (`pc`) and P-E (`pe`). Each reports
raw UInt32 modular milliseconds (`_mod`) and its principal signed interpretation
(`_s`). Arithmetic widens before subtracting 2^32; no unsafe signed narrowing
is used. Exactly 0x80000000 has no unique sign and prints `_s=NA`. A principal
signed difference alone does not prove absolute chronology or unseen wrap count.

## Counters and accounting

The five reasons preserve the original branch precedence:

| Output | Reason | Existing baseline effect |
|---|---|---|
| mr | MISSING_REQUEST | Invalidate continuity |
| dup | DUPLICATE_OR_STALE_REQUEST | Preserve continuity |
| mc | MISSING_COMPLETION | Invalidate continuity |
| before | BEFORE_REQUEST | Invalidate continuity |
| future | FUTURE_COMPLETION | Invalidate continuity |

The diagnostic does not count callbacks that the existing broadcaster rejects
before reaching the publication timing observer. An otherwise accepted callback
can still increment the old core `ok` count while timing evidence is excluded.
STARTED here means the observer's timed `startedCount`, not every physical GAP
event. Enum/storage indices remain Basic 0, Location 1, Operator 2, System 3;
Operator's ASTM wire type remains 5.

Before counter saturation, for each message type:

```
excluded = mr + dup + mc + before + future
started = samples + base + ambig
base = (started > 0 ? 1 : 0) + reset
future = ff + fp + fa + fu
```

`base` (`baselineEstablishmentCount`) includes the first baseline and each
later valid rebaseline. `reset` (`baselineResetCount`) counts those subsequent
rebaselines, when a new valid STARTED actually arrives after continuity was
invalidated. It is not incremented once per excluded callback. Consecutive or
trailing exclusions need not produce a reset yet; leading exclusions precede
the initial baseline. Poll-detected time-domain ambiguity can also cause a
later rebaseline without an excluded callback.

`ambig` (`ambiguousIntervalCount`) is an accepted timed STARTED whose interval
from the retained continuous baseline exceeds the half range. It is neither an
interval sample nor a rebaseline in that existing code path. A known stale
request increments excluded timing without breaking the valid baseline.
Therefore `samples + excluded + 1` is not a general formula for `started`.

## FUTURE_COMPLETION classification

Existing exclusion remains exactly `uint32_t(E - C) > INT32_MAX`.
The diagnostic first requires R, C and P availability. It expresses E, C and P
as forward offsets from the same original R. All three offsets must be at most
INT32_MAX, P must not precede E, and C must be later than E. Otherwise ordering
is ambiguous. This common request-origin arc avoids inferring chronology from
incompatible pairwise signs. A normal UInt32 wrap is supported.

| Output | Class | Diagnostic interpretation |
|---|---|---|
| ff | STALE_EVALUATION_CANDIDATE | E < C <= P on the established half-cycle |
| fp | AFTER_PROCESSING | E <= P < C on that half-cycle |
| fa | AMBIGUOUS | No consistent supported common ordering |
| fu | PROCESSING_UNAVAILABLE | Fresh dequeue timestamp unavailable |

These are evidence classes, not permissions. A stale-evaluation candidate is
consistent with the loop sampling E before a callback arrives. It does not
prove the device's historical exclusion cause, correct callback association,
UTC accuracy, measurement age or RF transmission. AFTER_PROCESSING can indicate
invalid timing provenance; the diagnostic does not guess its physical cause.

The real adapter/Pairing/Fake-GAP regression has R=3310, C=3321, E=3320, P=3322.
It is classified as a stale-evaluation candidate, while the observer still
excludes FUTURE_COMPLETION and Pairing still rejects ACK_COMPLETION_FUTURE using
the original E=3320. No acceptance or ACK semantics are corrected here.

## Output and collection

`RID_BLE_TIMING_EXCLUSION_DIAGNOSTIC` defaults to 1 and controls only printing.
Collection remains active with that flag 0 or L4 disabled. The existing BLE
five-second summary queues a coherent snapshot in a fixed 6144-byte buffer.
Every complete output line is at most 112 bytes including newline. At most one
line is drained per loop, only when `Serial.availableForWrite()` can accept the
whole line. There is no heap allocation, wait or callback printing.

Fields wrap onto additional lines with the same prefix and `msg`/`t` or `msg`/`n`
to identify their common snapshot. For example, one frozen exclusion includes:

```
[RID BLE TIMING EXCLUSION LAST] msg=LOCATION n=1 reason=FUTURE_COMPLETION class=STALE_EVALUATION_CANDIDATE
```

Subsequent lines include `request`, `selection`, `pair`, R/C/E/P, all four
differences, revoked state and count saturation. Unavailable operands print NA.
The summary prefix is `[RID BLE TIMING EXCLUSION]`; its fields are `started`,
`samples`, `excluded`, the five reason counts, `ambig`, `base`, `reset`, four
future-class counts and `diagSat`. All four message types are included even
when System is OFF. With no failures the LAST prefix reports `available=NO`.

If the UART has not drained the previous snapshot by the next summary, it is
retained intact; `skippedReports` records skipped formatting opportunities.
Histograms and the live last-exclusion record keep collecting. The last record
is historical: repeated n values across reports describe the same failure.
Maximum-width formatter tests verify no truncation; a defensive TRUNCATED marker
exists rather than silently emitting a partial or overflowing report.

For hardware verification, using firmware deliberately installed separately:

1. Keep preparation STRICT, System TX OFF and L4 OFF. Do not enable LAB or change
   timing/freshness policies. Open Serial Monitor at the configured 115200 baud.
2. Capture at least 60 seconds with MAVLink telemetry, including the old
   `[RID BLE TIMING]`, both new exclusion prefixes, `[RID BLE]`, RID AGE and any
   `[RID SYSTEM PAIR ACK]` lines. No high-frequency trace is required.
3. Group split summary lines by msg/t and LAST lines by msg/n. Confirm the
   accounting equations and System started/samples/excluded remaining zero.
4. For a rising future count, compare ff/fp/fa/fu and retain R/C/E/P plus the
   modular/signed differences. An ff record with negative ec and nonnegative pc
   supports the stale-loop-E hypothesis; it still remains excluded.
5. Preserve simultaneous ACK diagnostics without assuming that the most recent
   global exclusion necessarily refers to the same selection as the last ACK.
   Match the retained selection/request and event evidence explicitly.

Host tests do not measure serial latency or radio behavior. Validate UART load
and actual hardware provenance in that capture. The added output is buffered,
but formatting and printing still consume time. This stage neither proves
ASTM deadline coverage for excluded intervals nor resolves BUR0030/UTC quality.

## Tests and scope

Run `python tests/run_ble_timing_exclusion_tests.py`, all 20 preceding host
runners, then `pio run`. The focused suite compiles print/L4 OFF/OFF, ON/OFF,
OFF/ON and ON/ON. It checks all reasons and accounting, missing/duplicate evidence,
future and half-range cases, normal wrap, leading/trailing/clustered exclusions,
actual pairing ACK preservation, frozen operands, maximum-width output and
backpressure. A full/dropping L4 ring does not lose the new exclusion counts.
System remains OFF. Exact existing three-message functional fingerprints remain
2935099012226779302 (10-ms callbacks) and 14467966543546394411 (30-ms callbacks).

Changed by this stage:

- `include/RidBlePublicationTiming.h`: independent diagnostic counters/evidence.
- `include/RidBleBroadcaster.h`: event metadata and const evidence getter.
- `src/RidBleBroadcaster.cpp`: forwards P without changing E.
- `src/Esp32RidBleTransport.cpp`: samples P after actual dequeue.
- `src/main.cpp`: five-second queueing and nonblocking line drain.
- `include/RidBleTimingExclusionReport.h`: bounded diagnostic formatter.
- `tests/ble_timing_exclusion_tests.cpp` and its Python runner.
- `tests/README.md` and this document.

The current platformio.ini, Location L1-L4, UTC evidence/quarantine, Pairing,
authorization, ASTM encoders and all existing test sources are preserved.
No firmware upload or Git write is part of verification. A future correction
must use collected operands to establish the actual device cause before
changing clock provenance or acceptance.

## Recorded host verification

All 21 host runners passed: the new runner and all 20 existing runners. The
final focused rerun completed 11,998 assertions with zero failures:

| Exclusion printing | L4 | Assertions | Parsed MAVLink frames |
|---|---|---:|---:|
| OFF | OFF | 2667 | 590 |
| ON | OFF | 2930 | 590 |
| OFF | ON | 3069 | 673 |
| ON | ON | 3332 | 673 |

All four configurations preserve the exact existing functional fingerprints.
No host compiler warnings were emitted. Existing suites cover Basic ID,
BLE, publication timing, Location/Vector, Location timestamp/age, L4, L4-B,
Operator ID, System altitude, Area Radius, provider, scheduler, encoder safety,
pairing, preparation, timestamp gate, timestamp mapping, Takeoff Snapshot,
Takeoff MAVLink integration and UTC evidence. Area Radius retains its six
previously documented Core C reference differences; no new failure is waived.

Focused results are under `.pio/host-ble-timing-exclusion-tests/results.txt`.
The complete run has per-runner logs and a summary under its `regression/`
subdirectory. Those files are ignored build artifacts. Task-start SHA256 checks
confirm every protected source/test/configuration file remains unchanged.
The original observer's exclude, poll and snapshot bodies are byte-identical.
`git diff --check` reports only the pre-existing trailing space on main's
System diagnostic guard, preserved exactly from the task-start snapshot.

PlatformIO `pio run -j 2` completed SUCCESS in 417.58 seconds with unchanged
`platformio.ini`: STRICT preparation (`RID_SYSTEM_LAB_POLICY=0`), independent
System TX OFF (`RID_SYSTEM_BLE_TX_MODE=0`), L4 OFF and exclusion printing ON.

- RAM: 53,500 / 327,680 bytes (16.3%).
- Flash: 1,135,777 / 1,310,720 bytes (86.7%).
- Compiled ESP32 report object: 6,272 bytes, including its 6,144-byte fixed
  output buffer and formatting state.
- No hardware/RF test or firmware upload was performed. The actual hardware
  exclusion causes and serial runtime impact still require the collection above.
