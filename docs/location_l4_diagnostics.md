# Location L4-A diagnostics

L4-B now supplies independent selected-event eligibility to the active firmware.
See [event-scoped eligibility and updated rejection masks](location_l4b_eligibility.md).
The original no-context fake-GAP STOP test remains as a fail-closed compatibility
test; its historical reproduction is not the corrected production-path result.

This feature observes the existing Location age guard and BLE lifecycle. It does
not authorize or reject messages. Negative-age blocking, its zero-crossing
release, all freshness/UTC thresholds, revocation, scheduling, counters, encoders,
System policy and BUR0030 behavior are unchanged. System advertising is disabled.

`RID_LOCATION_L4_DIAGNOSTIC` defaults to **0** in `RidLocationAgeMonitor.h`.
With the flag off, main creates no trace object and the BLE hooks are compiled
out. The age monitor's optional operand output and small attribution fields do
not participate in any production decision.

## Architecture and original evidence

- `RidLocationAgeMonitor::snapshot(now, operands)` copies values from its actual
  live-anchor, captured-anchor and history calculation into an optional output.
  It does not perform an extra stateful snapshot or change the returned guard.
- At actual GPI reception, after existing Pairing observation, main gives the
  diagnostic the adapter's immutable input and the matching Pairing identity.
  Only admitted NEW_EVENT captures replace this metadata. Duplicate reception
  cannot change original RX or the recorded UTC generation.
- The original event key contains selected source IDs, observation, FC boot
  generation, GPI boot/first RX, original SYSTEM_TIME boot/RX, original UTC
  revocation generation, and the full Pairing clock/lifecycle generation when
  available. A missing full identity prints `NA`, rather than substituting the
  current context's generation into an earlier event.
- The diagnostic keeps separate prepared, configuration-request, CONFIGURED,
  START-request and active copies. CONFIGURED uses the configuration request's
  copy; STARTED uses the START request's copy. Later telemetry cannot overwrite
  those callback associations, including when encoded bytes happen to match.
- Every stop/revocation record has both selected and latest event keys. Current
  clock/UTC generations and quarantine state are separate from historical ones.
  Existing Pairing hooks are left attached and unchanged.

The diagnostic object has fixed storage: 32 bounded trace lines, a serializer
buffer, a few frozen metadata records and three publication accumulators. It
uses no heap allocation, strings with dynamic storage, UART reads or callback
printing. Oldest trace lines are overwritten on overflow, with a saturating
drop count. Formatting truncation has its own count and replaces the incomplete
record with an explicit `FORMAT_TRUNCATED` marker. Report headers/footers expose
drops before and during the drain, and skipped reports. `complete=NO` must not
be treated as a complete event history.

## Record fields

`[RID LOCATION L4 GUARD]` records a new evaluated event or a changed guard/reason:

- `seq`, `t`: capture sequence and ESP32 evaluation time.
- `event={sys/comp:observation ...}`: original event key, boot/first RX,
  `bootGen`, original Pairing `clock`/`life`, original `utcGen`, `sys=boot/rx`.
- `liveClock`, `liveUtcGen`: current context, never substituted into the key.
- `original={...}` and `live={...}`: actual evaluated anchor operands. `db` is
  GPI minus SYSTEM boot; `dr` is original GPI RX minus SYSTEM RX; `lag=dr-db`;
  `est` is the raw signed estimated age. Negative values are not clamped.
- `rxAge`: original GPI reception age, including legitimate tick zero/wrap.
- `hist`: the retained/aged history bound when history existed before this
  evaluation. Raw original/live calculations remain separately visible.
- `guard`, `stale`, `clock`: unchanged production guard results.
- `reason`: diagnostic attribution; `rawTS`, `utcQ` and numeric observer
  `evidence=state/issue` supply independent context. State values are
  0 UNAVAILABLE, 1 OBSERVED, 2 CONSISTENT, 3 AMBIGUOUS, 4 STALE.

Reason priority is UTC_QUARANTINE, known source/domain fault, actual staleness,
temporary negative estimate, missing timestamp, or UNKNOWN when evidence is
insufficient. NONE means no observed timing/timestamp suppression. In particular:

- TEMPORARY_NEGATIVE_ESTIMATE is transport-derived timing uncertainty, not a
  verified clock failure or UTC discontinuity.
- STALE_GPI needs actual reception expiry or the monitor's recorded staleness
  evidence. A forced invalidation of a still-young event is not mislabeled stale.
- CLOCK_DOMAIN_AMBIGUITY and SOURCE_OR_GENERATION_MISMATCH follow actual rejected
  inputs/half-range/history uncertainty. A payload conflict without a resolved
  cause is UNKNOWN.
- INVALID_OR_MISSING_TIMESTAMP can accompany `guard=PASS`: the age guard can
  pass while the adapter's timestamp is unavailable. This category does not
  introduce a new age-guard decision.

`[RID LOCATION L4 BLE]` records PREPARE, CONFIGURE_REQUEST, CONFIGURED,
START_REQUEST, STARTED, REVOKED, STOP_REQUEST, STOPPED and ERROR for Location.
Routine static-message lifecycle lines are omitted to limit overhead; their
requests/acknowledgements are still counted independently. Faults are recorded
for every type.

Each Location line includes actual scheduler state, selection and counter,
selected/latest keys, latest reason, START request/completion time when known,
wire `pos`/`ts` KNOWN or UNKNOWN, and:

- `ownRxAge` / `ownFresh`: selected event's original RX age against the unchanged
  1000-ms receive limit; unresolved ordering is UNKNOWN.
- `ownTsAge` / `ownTiming`: broadcaster's actual stored per-packet age screening,
  advanced to this event. YES is not a new transmission authorization.
- `ownEst=original/live`: additional read-only arithmetic for the selected boot
  tag against its original anchor and the available current live anchor. These
  are labeled estimates, not a substituted anchor or a new production guard.
- `utcEpoch`, `sourceSession`: comparison with the current known epoch/context;
  absent identity evidence stays UNKNOWN.
- `sourceFault`: known monitor domain/source invalidation, separately from an
  identity match. Unknown causes remain UNKNOWN.
- `utcQ`, `liveClock`, `liveUtcGen`: global context at the lifecycle event.

`stop` is the set of actual satisfied STOP-branch conditions. `revoke` retains
the reason that first latched Location revocation, even if the live guard later
releases before STARTED is handled:

| Bit | Meaning |
|---:|---|
| 0x001 | Normal dwell reached |
| 0x002 | Latest GPI guard suppressed |
| 0x004 | Latest outgoing position invalid |
| 0x008 | Stored packet timestamp age stale |
| 0x010 | Stored packet original RX age expired |
| 0x020 | Location revocation latched |
| 0x040 | Latest outgoing timestamp invalid |
| 0x080 | UTC revocation generation missing/changed |
| 0x100 | Existing fault/best-effort STOP path |

For example, different `selected`/`latest` observations, latest reason
TEMPORARY_NEGATIVE_ESTIMATE, `ownFresh=YES`, `ownTiming=YES`, positive own
estimates, matching source/UTC epochs, `utcQ=NO`, no source fault and early stop
bits 0x026 / revoke 0x040 demonstrate the event-scope interaction in the current
model. They do not prove physical GNSS age, externally accurate UTC or RF safety.

`[RID LOCATION L4 GAP]` supplies separate BASIC_ID, LOCATION and OPERATOR_ID
rows: attempted START requests, successfully handled STARTED acknowledgements,
last callback time, last same-type STARTED-to-STARTED interval, and Location
payload availability counts. `locBothKnown` means non-Unknown wire position and
timestamp; `locAnyUnknown` means either field is Unknown. Neither is an ASTM or
RF compliance certification. A missing callback timestamp yields `NA`, not an
invented acknowledgement time. A real acknowledged revoked start is still
counted, matching the unchanged production counter behavior.

## Serial collection

Use an explicitly selected diagnostic build, for example in PowerShell:

```powershell
$previousL4Flags = $env:PLATFORMIO_BUILD_FLAGS
$env:PLATFORMIO_BUILD_FLAGS = "$previousL4Flags -DRID_LOCATION_L4_DIAGNOSTIC=1"
pio run -j 2
```

This command builds only. This task performs no firmware installation. Keep
consistent flags in any separately authorized manual installation workflow;
otherwise PlatformIO can rebuild the default OFF firmware. Restore normal
build flags after collection:

```powershell
$env:PLATFORMIO_BUILD_FLAGS = $previousL4Flags
```

Reporting starts from the existing five-second BLE summary interval, independent
of TIMING_ONLY. The drain writes one short newline-terminated chunk only when
the Serial FIFO has room for it. No long record is printed synchronously from
a telemetry/GAP callback, and fragments cannot be confused with intervening
existing diagnostics. Chunks look like:

```text
[RID LOCATION L4 GUARD] @12:0/431 [RID LOCATION L4 GUARD] seq=7 t=...
```

`@record:offset/total` refers to a serialized output line, not a GPI/selection.
Capture Serial at 115200 baud from before the first report after reset, and
decode the saved log. Joining later is deliberately reported as a partial
capture; a new boot starts a new record sequence.

```powershell
python tests/decode_location_l4_trace.py serial-log.txt
```

The decoder prints reconstructed GUARD/BLE/GAP records and exits nonzero for
missing/conflicting chunks. Firmware drop/truncation counters and transport
chunk loss are separate: inspect both. Large diagnostic windows can overflow
the intentionally bounded ring or skip a report under backpressure. The trace
must then be interpreted as partial. Collection/formatting still has CPU and
Serial bandwidth cost; identical host decisions do not prove zero hardware
observer effect.

## Tests and limitations

Run `python tests/run_location_l4_diagnostics_tests.py`. It reuses the actual
MAVLink/parser/Pairing fixture and fake GAP, compiles with flag 0 and 1, checks
guard output with/without operand capture, and compares complete deterministic
transport-control fingerprints across builds. It also compares traced/untraced
frame bytes, operation order, rotation, counters and decisions at every update.

Coverage includes the exact -23/-14-ms release ticks; original-RX duplicate
protection; reason classification and UNKNOWN cases; quarantine priority;
pending/configured/active event identity; delayed equal-byte callbacks; an actual
old-advertisement/new-pending-event early STOP; typed intervals; known/Unknown
payload counts; overflow; serialization round trip; missing Serial chunks; and
the continued prohibition of System frames. The reliability suite and all
fourteen prior regression runners remain independent and must also pass.

The host reproduction retains an older event with original RX 34900 and boot
SYSTEM+450. A new event at RX 34908 / boot SYSTEM+500 is pending at -23 ms. The
unchanged broadcaster requests STOP while the selected older event is 8 ms old,
its stored/original/live timing estimates are 27 ms, and source/UTC epochs match.
This confirms the interaction can occur in the current code. Device traces are
still needed to determine whether it causes the observed hardware gaps.

SDK callbacks carry type/status/time, not an application selection ID. Attribution
uses the existing single-outstanding-operation state and the frozen request
record. Unexpected callbacks follow the unchanged fault path; their original
transaction cannot be invented. STOP is asynchronous and STARTED is not proof
of RF reception. Missing timing/identity evidence remains NA/UNKNOWN. No trace
field feeds back into eligibility, and there is no L4-B policy correction here.

## Host verification for L4-A

All sixteen host runners passed, including the fourteen existing suites:
Location/Vector, Basic ID, Operator ID, BLE, UTC Evidence, System Timestamp,
System Altitude, System Area Radius, System Encoder Safety, System Timestamp
Gate, System Preparation, System/Location Pairing, Takeoff Snapshot and Takeoff
MAVLink Integration. The existing reliability runner passed 1619 checks over
423 parsed frames, plus both independent 10-check arithmetic-overflow probes.

The new L4 runner passed 2602 assertions with diagnostics compiled OFF and 2701
with diagnostics ON. Both returned the same deterministic control fingerprint,
`10912746921055682926`. Its Serial decoder checks passed for a complete trace,
a removed fragment and an entirely removed output record. These are host
results; this task did not install firmware or collect ESP32/RF measurements.

Both ESP32 PlatformIO variants passed with `pio run -j 2`, using an environment
build flag for the ON variant without changing `platformio.ini`:

| Variant | RAM | Flash | Result |
|---|---:|---:|---|
| L4 diagnostic ON | 72,276 bytes | 1,155,025 bytes | SUCCESS |
| Default L4 diagnostic OFF | 44,348 bytes | 1,118,693 bytes | SUCCESS |

The final firmware artifact is the default OFF build. The bounded diagnostic
object is 27,936 bytes in the host ABI; the target resource totals above are
from the actual ESP32 linker reports.

## Bounded transport summary (B4D-D1)

`include/RidTransportDiagnostics.h` provides a separate, observation-only
`RID_TRANSPORT_DIAGNOSTIC` flag, default **0**. To collect evidence, deliberately
add `-D RID_TRANSPORT_DIAGNOSTIC=1` to the existing PlatformIO `build_flags` and
build. Keep `RID_SYSTEM_LAB_POLICY`, `RID_SYSTEM_BLE_TX_MODE` and
`RID_SYSTEM_BLE_LAB_TX_OPT_IN` at **0**. L4 is independently configurable; this
task leaves the workspace's existing `RID_LOCATION_L4_DIAGNOSTIC=1` unchanged.
Removing the transport flag restores its default OFF. No simulation or message
drop is introduced, and no diagnostic value controls a RID decision.

The current UART configuration is `HardwareSerial FCSerial(2)`, followed in
`setup()` by `FCSerial.begin(115200, SERIAL_8N1, 33, 32)` after Serial setup and
BLE initialization. There is no project `setRxBufferSize()` call. The installed
Arduino-ESP32 package `3.20017.241212` initializes `_rxBufferSize` to 256 in its
`HardwareSerial` constructor; `begin()` passes this member through `uartBegin`
to `uart_driver_install`. Thus the traced **driver RX buffer request is 256
bytes**, with no project override before or after begin. This is configuration
evidence, not a runtime capacity readback or proof against overflow. The same
framework sets the FIFO-full threshold to 120 bytes at 115200 baud and uses its
RX timeout setting; these can affect when bytes become available to the task.
No UART configuration is changed here.

Main instruments the following locations only when the new flag is ON:

| Field | Units and update point |
|---|---|
| `uart_service_max_ms` | Maximum modular interval between loop entry and subsequent pre-parser service opportunities, including between drained bytes. Includes intervening BLE work, reports, other loop work and preemption; it is not a byte arrival timestamp. |
| `rx_available_max` | Maximum bytes returned by one `FCSerial.available()` sample at loop entry immediately before the drain loop. Bytes arriving during a drain may not be sampled. |
| `parser_dispatch_max_us` | Maximum per-byte parser/complete-message-dispatch wall duration, from immediately before `mavlink_parse_char()` to the end of that iteration's dispatch. Excludes UART read/wait and total frame assembly time. Includes preemption. |
| `gpi_negative_count` | Genuine accepted GPI identities with negative inferred age at their original reception, or a subsequently observed negative original/live guard estimate; counted once per identity. Uses adapter immutable original RX/anchor, not duplicate RX. |
| `lag_min_ms`, `lag_max_ms` | Signed extrema of `GPI_RX - SYSTEM_RX - (GPI_boot - SYSTEM_boot)`, from each accepted event's original anchor and available original/live guard calculations. `NA` until an unambiguous calculation exists. These are inferred differential delays, not measured one-way transport latency. |
| `negative_block_max_ms` | Longest observed negative-triggered guard block, from first qualifying BLOCKED snapshot until same-event PASS, accepted replacement, or the most recent still-blocked snapshot. May include intervening other blocking causes; not a physical negative-delay duration. |
| `same_event_recovered` | Negative-blocked identities observed PASS without replacement; at most once per identity. No timestamp is changed or telemetry fabricated to obtain PASS. |
| `superseded_before_recovery` | Observed negative-blocked identities replaced by another accepted NEW_EVENT before observed PASS. Duplicate/rejected attempts do not count. |
| `ambiguous` | Diagnostic-only rejected half-range/future timing calculations. Such values do not update duration/lag extrema. Does not change the production guard. |
| `saturated` | 1 if a cumulative UInt64 counter reached its limit and another increment was attempted. Counters do not wrap. |

GPI identity includes source IDs, source generation, observation ID, boot tag
and original RX time. Guard observations must match the full identity. The
existing single age-monitor snapshot supplies its actual operands; this feature
does not call an extra stateful snapshot or change the original parser-completion
`rxNowMs`. A GPI can arrive and recover (or be replaced) within one drain batch
before a guard snapshot. It can contribute to `gpi_negative_count` without
contributing to either observed-block outcome. Consequently those counts are
not a partition. The observed 56-ms block for event 721 starts at its first
guard evaluation, rather than its reception 1 ms earlier.
PASS here means the existing age guard passes, not that UTC is verified,
the complete BLE selection is eligible, or a Location STARTED occurred.

Statistics are cumulative since boot or explicit observer `reset()`; periodic
reports do not clear them. All state/storage is fixed, and each instrumented
operation takes constant work. The service-gap baseline starts at first loop
entry, so setup/BLE initialization before the first UART service is not covered.
Short elapsed times use unsigned modular
subtraction, supporting normal millis/micros wrap and rejecting differences
greater than `INT32_MAX` (including the exact half-range). This assumes regular
servicing and does not reconstruct an unobserved full counter cycle. Reset
clears identity, baselines, extrema, saturation and pending output together.
There is no new runtime command to reset statistics; reboot starts a fresh run.

Every 10 seconds, main freezes one summary and drains five self-contained lines,
at most one per loop. Each fits fewer than 128 bytes even at field extremes,
is formatted once, and is written only when `Serial.availableForWrite()` can
accept it in full. A pending report is retained rather than overwritten; heavy
Serial load can therefore postpone output beyond ten seconds. No synchronous
per-event print is added. Instrumentation and Serial still have a measurement
cost; compare runs with equivalent flags/output load.

The separate L4 `[RID LOCATION L4 GAP]` summary retains `locBothKnown` and
`locAnyUnknown`, and adds `unkStartup`, `unkNegative`, `unkStale`, `unkOther`.
These count Location STARTED payloads, not GPI events. Exactly one cause is
attached when preparing an Unknown payload and follows its configure/start
selection. It is refreshed if the prepared bytes/selection are refreshed.
STARTED never classifies from a newer unrelated guard. Negative/stale buckets
use existing preparation-time L4 guard reasons. Startup means missing original
event/anchor before any both-known Location STARTED; quarantine and explicit
clock/source faults remain Other. Other includes missing timestamp/position
validity without one of the preceding reasons. These are attribution buckets,
not a new encoder or freshness policy. Their sum equals `locAnyUnknown` until
counter saturation. Existing wire-based known/Unknown tests are unchanged.

For hardware collection, the user must install the deliberately enabled build
separately, open Serial Monitor at 115200, and capture complete ten-second
summaries through startup, TAKEOFF, horizontal movement, landing/disarm and an
optional second flight. Keep SITL stream rates, runtime, receiver conditions and
L4/report flags identical between comparison runs. With L4 ON, correlate guard
event IDs and zero-crossing records with cumulative transport changes and the
frozen STARTED buckets. With L4 OFF, summaries alone cannot identify individual
anchors/events. No upload is performed by these tests.

Sampled `available()` is **not** a physical queue high-water mark. These counters
cannot separate SITL scheduling, FC emission, host/USB/UART buffering, driver
FIFO delivery, interrupt delays and parser servicing into individual delays.
They do not timestamp the physical first/last byte, detect/count all UART
overruns or MAVLink frame loss, or establish GNSS measurement age. Actual delay
provenance remains OPEN; external capture or additional platform evidence may
be needed. No UTC quality, ASTM BUR0030, RF publication or latency compliance
claim follows from these observations.

### D1 verification

The focused runner passed 9 checks in each transport-OFF/L4-OFF and
transport-OFF/L4-ON variant, and 56 in each transport-ON variant. The existing
Location timestamp/age runner, L4 diagnostics runner, L4-B runner, BLE legacy
runner and all four B4B callback/dwell variants passed. L4 control fingerprints
remain `10912746921055682926` and `6944566286462160372`. These verify frames,
event/freshness isolation, rotation, counters, callback timing and STOP behavior
on the host; they do not establish diagnostic overhead or RF behavior on ESP32.

Both firmware builds passed `pio run -j 2` with STRICT preparation, System TX
OFF, LAB TX opt-in OFF and the workspace's existing L4 ON setting:

| Transport diagnostic | RAM bytes | Flash bytes |
|---|---:|---:|
| Default OFF | 81,796 | 1,176,601 |
| Explicit ON | 82,124 | 1,178,673 |

The enabled build uses an isolated ignored build profile/directory. Its binary
contains the transport summary strings with verbose MAVLink disabled; the
default binary does not. The project configuration is unchanged. No device
upload, Serial capture or hardware timing verification was performed here.

## UART RX buffer A/B experiment (B4D-D3)

`RID_UART_RX_BUFFER_4096_EXPERIMENT` defaults to **0** in `main.cpp`. Undefined
or zero leaves the original `FCSerial.begin(115200, SERIAL_8N1, FC_RX, FC_TX)`
path unchanged: no setter, extra driver query or new boot report. The installed
framework's 256-byte constructor setting remains the baseline request.

For B only, add `-D RID_UART_RX_BUFFER_4096_EXPERIMENT=1` to `build_flags` and
build. Setup calls `FCSerial.setRxBufferSize(4096)` immediately before the
existing `FCSerial.begin()`. Serial setup, its 2000-ms delay and BLE initialization
remain ahead of both. Baud 115200, UART2, RX33/TX32 and 8N1 remain unchanged.
After begin, B prints one line, independent of Transport Diagnostic:

```text
[RID UART RX AB] requested=4096 api_size=4096 accepted=YES uart_started=YES installed_size=UNVERIFIED
```

The installed Arduino-ESP32 `HardwareSerial.cpp` setter returns zero if `_uart`
already exists. Otherwise it stores and returns the requested size (with a
FIFO-minimum adjustment only for too-small requests); it does not allocate the
RX buffer. `begin()` passes `_rxBufferSize` into `uartBegin()`, which supplies
`rx_buffer_size` to `uart_driver_install()`. `HardwareSerial::operator bool()`
then checks whether the driver is installed. Thus `api_size=4096` confirms the
accepted API setting, and `uart_started=YES` confirms installed-driver status.
Neither is a direct buffer-capacity readback. The public HardwareSerial API
exposes no RX-capacity getter; `available()` measures current buffered bytes,
not installed capacity. No private-driver access or framework patch is added.

If `accepted=NO` or `uart_started=NO`, label the run invalid for the 4096-byte
comparison. The firmware reports the problem and retains the original begin
flow; it does not retry, resize an active driver, change pins or baud, or claim
the requested capacity was installed. Successful compilation cannot confirm
runtime allocation. Expect roughly 3840 additional requested RX bytes plus any
driver/allocator effects; static RAM build totals do not measure this heap cost.

The experiment does not enable Transport Diagnostic, L4, LAB preparation or
System TX. Keep both A and B at `RID_LOCATION_L4_DIAGNOSTIC=0` and System policy,
TX mode and LAB opt-in at zero. Keep the same independent
`RID_TRANSPORT_DIAGNOSTIC` setting for both; the current workspace deliberately
has it ON. No project configuration default is changed by this task. To return
to A, remove the experiment flag or set it to zero and reboot with that build.
There is no NVS setting or runtime resize.

For an equivalent hardware comparison:

1. Build A with the flag absent/zero; build B with only this flag changed to one.
   Preserve firmware source revision, SITL stream rates, UART wiring/adapter,
   BLE receiver conditions and every diagnostic flag/output setting.
2. Install each image manually and reboot for each run. Use the same SITL reset,
   flight sequence, warm-up, movement/landing/re-arm steps and fixed runtime.
   Repeat paired runs, preferably A/B/B/A, to help expose run-order effects.
3. Capture the whole Serial log. Require the successful B boot report above.
   A intentionally has no new boot line, preserving its original startup.
   B's one extra startup line is an output-load difference; exclude startup
   from steady-state count comparisons and retain the warm-up summaries.
4. Compare negative-event/recovery count increments over the same observation
   duration (and per accepted GPI if that count is independently available),
   lag extrema, blocked durations, service gaps, sampled queue occupancy and
   parser/dispatch time. Existing extrema are cumulative since reboot and
   cannot be subtracted to isolate a later test window; identify warm-up peaks.
5. Also compare received/parsed telemetry, stale/unknown outputs and BLE Location,
   Basic/Operator max gaps and deadline misses. A larger backlog can lengthen a
   drain pass and delay BLE servicing; the host tests cannot establish hardware
   load behavior. Do not judge improvement from fewer negative events alone.

Larger buffering may retain more old data, consume more heap, or increase delay.
It does not prove reduced latency, frame-loss elimination, physical queue peak,
correct UTC or GNSS measurement age. Original reception timestamps remain at
parser completion, and all age rejection, freshness, R1 scheduler, dwell,
Pairing, authorization and encoding logic are unchanged. UTC source quality
remains UNVERIFIED and BUR0030 remains OPEN. No upload is performed by this task.

D3 host verification passed all 230 checks across undefined/zero/one experiment
flags and independent Transport OFF/ON configurations, plus the compile-failure
check for an invalid experiment flag. Existing Transport Diagnostic, Location
timestamp/age (including both overflow probes), and BLE legacy regression
runners also passed. The two STRICT/System-TX-OFF, L4-OFF builds passed
`pio run -j 2`; Transport remained ON in both, matching the current workspace:

| UART experiment | Static RAM bytes | Flash bytes |
|---|---:|---:|
| Default OFF / 256-byte framework request | 53,948 | 1,141,389 |
| Explicit ON / 4096-byte API request | 53,948 | 1,141,773 |

These are host/build results, not device confirmation of the new request. The
normal artifact remains at `.pio/build/m5stick-c/firmware.bin`. The temporary
experimental profile and artifact are isolated under `.pio/host-uart-rx-buffer-tests`
and `.pio/build-uart-rx-4096` respectively; `platformio.ini` is unchanged.

## System time evidence collection (SYS-UTC-A2)

`RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC` defaults to **0** in its own header. Enable
only this observer with `-D RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC=1` in build flags.
It does not enable L4, Transport Diagnostic, the 4096-byte UART experiment or
System TX. The current project configuration keeps those options OFF, STRICT
preparation, System TX OFF and LAB opt-in OFF; this task does not edit it.

The selected-FC parser/adapter/Pairing path runs first. Main then gives the
observer the same parsed message and original `rxNowMs`, the adapter's immutable
Location input, current Pairing context and read-only source/UTC generations.
The new adapter accessor returns its existing source-generation counter; it
does not alter state. No extra Location age snapshot or gate evaluation occurs.
Unrelated messages are ignored. No diagnostic feeds back into a RID decision.

The observer stores only the latest record for each stream, by value:

| Record | Captured original fields |
|---|---|
| `SYS` | Exact `time_unix_usec`, `time_boot_ms`, parser-completion RX, system/component IDs and capture-time source/UTC/Pairing-clock generations. Zero and extreme UTC remain visible as raw evidence. |
| `GPS` | Exact `time_usec`, `fix_type`, parser-completion RX, source/context, magnitude candidate and progression. RX belongs to this received packet; it is not a GNSS measurement timestamp or an immutable raw-fix epoch. |
| `GPI` | Only adapter-accepted genuine NEW_EVENT observations: original boot tag, first RX, observation ID, source generation, capture context, exact captured SYSTEM_TIME anchor and reconstructed UTC validity/value. Duplicates, reordered/conflicting/rejected input and repeated observer delivery do not refresh it. |
| `ANCHOR` | The original GPI input's actual SYSTEM_TIME tuple: source, Unix UTC, boot tag, original RX and validity. It is never replaced by the summary's latest SYS record. `valid` is the existing Location synchronization flag, not verified UTC quality. |

`src_gen` is the adapter's FC boot-domain generation. `utc_gen` is its separate
UTC-quarantine/revocation generation. `clk_gen` is the Pairing clock context,
printed only when that context is available for the same source. GPI also
retains the actual Pairing event identity and its lifecycle generation.
`pair_id_match` means those IDs match at capture, not that a Location STARTED
occurred, Pairing committed, or System transmission is authorized. Generations
are bookkeeping identities, not evidence of absolute UTC accuracy.

Source, source-generation, UTC-generation or Pairing-clock changes reset the
progression baselines and the changed-GPS-tag marker. Counts stay cumulative;
older latest records retain their own original contexts. No deltas are taken
across those transitions. A takeoff lifecycle change alone does not assert a
new FC clock domain. Nothing pairs a GPI with the nearest GPS timestamp.

Domain classification is deliberately conservative, diagnostic-only magnitude
screening, not an ASTM rule or an assertion of the FC's actual clock domain:

| Classification | Raw `time_usec` range |
|---|---|
| `BOOT_CANDIDATE` | 1 through `UINT32_MAX * 1000 + 999`, compatible with a 32-bit boot-millisecond domain. |
| `UNIX_CANDIDATE` | 1546300800000000 through 3693784447999999: the project's 2019-to-conservative-2087 sanity window. |
| `UNKNOWN` | Zero, the gap between the two ranges, and values outside the upper window, including `UINT64_MAX`. |

A valid longer 64-bit boot uptime or older Unix date can therefore be UNKNOWN.
Zero may mean boot tick zero or unavailable time; the frame cannot resolve that.
GPS_RAW_INT's base timestamp has no separate missing flag. `zero` counts received
decoded zeros; an absent GPS stream remains `GPS=NA` without inventing missing
packets. MAVLink 2 trailing-zero truncation is not treated as a missing field.
`fix_type` and plausible Unix magnitude do not prove UTC quality. A changed raw
timestamp does not prove a new physical GNSS measurement.

Each `[RID TIME EVIDENCE]` summary is one frozen snapshot, approximately every
ten seconds after loop servicing begins. Its sixteen lines are drained at most
one per loop, each fewer than 128 bytes including newline, only when Serial has
room for the whole line. Formatting is cached while waiting. The report cannot
be overwritten mid-drain; heavy existing output can postpone it. Own storage
is fixed and per-message work is constant, with no dynamic allocation. Logging
still has an observation cost; use equivalent output loads for comparisons.

| Field(s) | Meaning / units |
|---|---|
| `t_ms` | ESP32 monotonic snapshot time. |
| `sys_n`, `gps_n` | Selected-source parsed messages, including raw values that the production UTC monitor rejects. |
| `gpi_n` | Genuine accepted immutable GPI observations; duplicate reception does not count. |
| `utc_us`, `raw_us` | Original UInt64 fields, microseconds. `GPI_UTC` prints NA unless the original validity flag is true. |
| `boot_ms`, `rx_ms`, `age_ms` | Original FC boot tag, original parser-completion RX and local time since that RX, respectively. Different clock origins must not be directly subtracted. |
| `GPS_STEP`, `d_us` | Latest raw GPS progression and unsigned microsecond delta only within the same known candidate domain/context. Backward values are not interpreted as rollover/reboot. |
| `repeated`, `zero`, `unknown` | Cumulative identical GPS stamps, received zeros and UNKNOWN domains. Repeats include zero; zero is also UNKNOWN, so counts overlap. |
| `domain_changes`, `backward` | Candidate changes and backward raw stamps within a known unchanged domain/context. |
| `GPI_STEP`, `SYS_STEP`, `d_ms` | Latest boot progression and ordinary nonnegative millisecond delta. A decreasing tag, including a plausible wrap, or an exact half-range separation is ambiguous. |
| `no_new_gps_tag` | Accepted GPI events with no first/changed recognized nonzero GPS timestamp observed since the previous accepted GPI or context reset. Zero/UNKNOWN and repeated stamps do not set the marker. Backward/domain-changing recognized values are numeric tag changes, not fresh-measurement proofs. |
| `boot_amb` | Cumulative ambiguous boot steps for that stream. |
| `RX_DELTA_MS` | Last per-stream parser-reception interval. Normal UInt32 local wrap is supported; half-range/future ordering is unavailable. |
| `ref_age_ms`, `clock_usable` | The existing UTC observer's current reference age and internal-consistency usability from its read-only snapshot. No independent freshness threshold or quality decision is added. |
| `contexts`, `rx_amb`, `saturated` | Context changes, ambiguous local timing calculations, and a UInt64 counter saturation indicator. Counters saturate rather than wrap. |

All elapsed-time ordering uses the UInt32 half-range convention. Availability
flags preserve legitimate zero ticks. No full missing counter cycle can be
reconstructed. Statistics reset on reboot or explicit observer `reset()`; this
adds no runtime reset command. SYS/GPI boot-wrap ambiguity is reported only
within an unchanged context; an already-detected generation change instead
starts a new baseline. No UTC or boot epoch is inferred by this observer.

For device collection, build with the new flag enabled and install that image
manually when ready. Keep all System options zero. Capture Serial at 115200
through equal-duration startup, ground, takeoff, movement and landing/re-arm
sequences. Save complete groups beginning with `t_ms`. Keep telemetry rates and
other flags unchanged; L4 is not needed. A summary contains latest records, not
an exhaustive per-event trace, and different streams can have different latest
contexts/ages. Use the GPI's own ANCHOR when examining its provenance.

No ArduPilot binary/version, SITL launcher/parameter snapshot, simulation speed
or GPS/RTC-source runtime evidence was found in the project. The MAVLink C
library revision is not the running FC version. This diagnostic neither sends
requests nor changes FC parameters. Record the actual firmware/git version
(for example from existing AUTOPILOT_VERSION or startup logs), SITL command,
simulation clock/start UTC and speed, RTC source settings, and GPS backend/rate/
lag configuration separately using runtime readback; names vary by FC version.
Do not assume defaults from source references establish the running values.

Reception age, changed tags, matching event IDs and clock consistency establish
neither a physical GNSS measurement epoch nor a qualified EKF applicability
epoch. UTC quality remains UNVERIFIED; BUR0030 remains OPEN; STRICT System TX
remains NO-GO. No Location, System, UART or BLE policy/encoding is changed.

A2 verification passed 94 checks in each of two OFF configurations and 241 in
each of two ON configurations (670 total), using actual parsed MAVLink frames.
All four production replay fingerprints were `12166315464498192662`. Existing
UTC Evidence (13,847 assertions), Location timestamp/age (1619 + two 10-check
overflow probes), and BLE legacy (93,032 assertions) runners passed. The source
comparison preserves main outside the conditional hooks and adds only one
const adapter accessor. No source in the listed protected algorithms changed.

Both firmware builds passed `pio run -j 2` with STRICT preparation, System TX
OFF, LAB opt-in OFF, L4 OFF, Transport Diagnostic OFF and the UART experiment OFF:

| Time evidence diagnostic | Static RAM bytes | Flash bytes |
|---|---:|---:|
| Default OFF | 53,620 | 1,139,293 |
| Explicit ON, separate build directory | 54,836 | 1,145,477 |

The enabled observer object occupies 1208 bytes of fixed target storage; total
static RAM increases by 1216 bytes including alignment. The enabled
binary contains the summary strings with verbose MAVLink disabled; the default
binary excludes them. No hardware runtime evidence or RF validation was collected,
and no firmware was uploaded. The final project configuration is unchanged.
