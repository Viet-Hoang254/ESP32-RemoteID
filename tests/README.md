**Location timestamp/data-age reliability regressions**

Run `python tests/run_location_timestamp_age_tests.py`. See
[the case-by-case expectations and baseline](location_timestamp_age_tests.md).
The original tests-first failures are retained and repaired by L1, L2-A, L2-B
and L3. The suite now passes without waiving safety assertions. Signed-overflow
probes execute the production adapter with host-only `-ftrapv` in separate
processes. See the linked case report for quarantine, recovery and fake-GAP
coverage, including the asynchronous controller cancellation limitation.

**Location L4-A diagnostic tests**

Run `python tests/run_location_l4_diagnostics_tests.py`. It compiles diagnostic
OFF/ON variants using the real parser/adapter and existing fake-GAP fixture,
checks exact -23/-14 ms release times, immutable event/lifecycle attribution,
reason classification, separate publication intervals, bounded trace overflow,
Serial chunk reconstruction and identical production-control fingerprints.
See [collection instructions and field definitions](../docs/location_l4_diagnostics.md).
The feature defaults OFF and does not change any guard or BLE decision.

**Location L4-B event-scoped eligibility tests**

Run `python tests/run_location_l4b_tests.py`. Both diagnostic OFF and ON builds
use the actual parser/adapter, immutable age-monitor copies and fake GAP. Tests
reproduce hardware observations 93/94, independently expire old selections,
check hard faults and delayed/duplicate callbacks, reject incomplete evidence,
preserve exact pairing, and compare normal framing/rotation/counters with the
compatibility path. See [L4-B implementation and hardware checks](../docs/location_l4b_eligibility.md).

**System BLE provider and ACK diagnostics (9B-2B1)**

Run `python tests/run_system_ble_provider_tests.py`. It covers default STRICT/OFF,
explicit LAB preparation without TX permission, immutable candidate tokens and
retirement, current source/clock/UTC faults and expiry, identical-byte different
events, actual ACK_INVALID branch evidence and unchanged BLE bytes/rotation.
See [provider policy and diagnostics](../docs/system_ble_provider.md).

**System BLE scheduler integration (9B-2B2)**

Run `python tests/run_system_ble_scheduler_tests.py`. It exercises the actual
production scheduler with L4 diagnostics OFF/ON and an exclusively host-test
authorized source that delegates all immutable pairing/evidence checks to B1.
It compares default-OFF bytes/operations/timing with captured pre-B2 fingerprints,
checks six-slot scheduling, private framing, counter wraps, asynchronous
revocation, malformed evidence and timing/deadline limits. Negative compile
probes reject ESP32 mock injection, production mock attachment, provider
subclassing and public raw-System framing. See
[scheduler implementation and measured limits](../docs/system_ble_scheduler.md).

**BLE publication timing (9B-2B3)**

Run `python tests/run_ble_publication_timing_tests.py`. It checks all four
message types, completion-time attribution, interval/deadline and overdue-episode
statistics, missing/stale/duplicate timing, clock wrap, L4 OFF/ON and ring
overflow independence. It reuses the real scheduler/Fake-GAP fixtures and
reproduces a legitimate 50-ms early-STOP Location interval. Exact pre-B2
functional fingerprints are still required. See
[timing semantics and hardware collection](../docs/ble_publication_timing.md).

**BLE timing exclusion diagnostics (9B-2B3B)**

Run `python tests/run_ble_timing_exclusion_tests.py`. It builds all four
combinations of exclusion printing and L4 OFF/ON. It checks the five independent
reason counters, baseline accounting, frozen request/completion/evaluation/fresh
dequeue operands, future classification and modular ambiguity. Real scheduler
fixtures now apply B3C's fresh observer clock while retaining pairing ACK_INVALID,
pre-B2 frame/rotation/counter fingerprints and zero System publications. Exclusion
counters are exercised while the separate L4 trace ring is dropping records.
Formatting uses bounded, complete UART lines and tests maximum-width counters.
See [timing exclusion collection and counter semantics](../docs/ble_timing_exclusion_diagnostics.md).

**Coherent publication timing evaluation (9B-2B3C)**

Run `python tests/run_ble_coherent_timing_tests.py`. Four printing/L4 combinations
exercise the exact hardware R=94803/C=94817/E=94816/P=94817 interleaving through
the real broadcaster, acceptance at/after completion, genuinely future and
missing/before-request timing, duplicate identity, wrap and half-range ambiguity.
Independent live clocks verify overdue polling, summary age, deadline boundaries
and baseline preservation while the saved application tick remains behind.
Existing advertising fingerprints and Pairing ACK rejection remain unchanged;
actual System TX remains OFF. See
[clock provenance and hardware checks](../docs/ble_coherent_publication_timing.md).

**System/Pairing callback-time coherence (9B-2C-B1)**

Run `python tests/run_system_callback_time_tests.py`. It builds STRICT/LAB
preparation with L4 OFF/ON; System TX is OFF in all four configurations. The
real Pairing/provider use the same synthetic processing clock as fake GAP.
Both Pairing and the host-only System scheduler reproduce exactly R=94803,
C=94817, E=94816, P=94817. Tests retain original request/completion/reception,
UTC, guard and packet identities, and reject genuine future/missing/before-
request/duplicate ACKs, wrong bindings, quarantine, expired/revoked evidence,
clock rollback and half-range ambiguity. Valid wrap and zero ticks remain valid.
Provider calls with the old E after P do not create artificial backwards time;
eligibility/expiry use P while guard provenance and call ordering retain E.
Production permission remains denied. Actual System STARTED tests use only the
pre-existing host mock, never a LAB transmission mode or ESP32 mock attachment.
Existing byte/counter/operation/timing fingerprints must match with the clock
bound. B3B/B3C handoff tests now expect the deliberate B1 Pairing correction;
Publication Timing Observer algorithms and guards remain unchanged.

**Location/Vector host tests**

Run from the project root:

```powershell
python tests/run_location_tests.py
```

The runner needs Python 3, GCC, G++, and the project's installed MAVLink C
headers. It locates `.pio/libdeps/*/c_library_v2` automatically. Override tools
or headers with `--cc`, `--cxx`, and `--mavlink` if needed. It makes no network
requests, opens no serial port, and runs no firmware build or upload.

The C++ test links the actual project Mapper, Encoder, and Adapter. OpenDroneID
Core C is compiled separately as C, from the unmodified vendored reference in
`reference/opendroneid`. Its commit and license are recorded beside the files.
The reference is used only by host tests and is not linked into ESP32 firmware.

Coverage includes complete 25-byte golden vectors, 1,000 deterministic varied
packets compared byte for byte with OpenDroneID, every status currently in
DroneState, unknown fields, AGL/takeoff type, height 10 m, signed coordinates,
speed/direction boundaries, altitude/timestamp boundaries, accuracy thresholds
and adjacent floating-point values, nonfinite inputs, reserved bits, buffer
guards, freshness isolation/recovery, and arming-reference protection.

The extreme-direction test runs in a child process with a three-second deadline
so a mapper hang is reported as a failure instead of hanging the test runner.

Current result: 4,985 assertions, 1,239 complete packets, and 1,201 independent
OpenDroneID packet comparisons; zero failures. Results are saved under
`.pio/host-location-tests/results.txt`. Open adapter observations reported by
the runner are review findings, not claims of conformance.

**Reference normalization and deliberate differences**

- The reference adapter consumes physical DroneState fields and validity flags;
  it never consumes RidLocationMapped output. Upstream performs its own mapping
  and packing, including accuracy categorization.
- Project validity flags are authoritative. Unavailable values are translated to
  upstream sentinels. Valid physical speeds/altitudes beyond the wire range are
  clamped before entering upstream's stricter input API. Finite angles are
  normalized independently using double-precision remainder.
- Golden vectors were generated independently using Python `struct.pack` with
  specified integer field codes. The test stores the resulting full literals.
- UTC boundary tests use an integer-microsecond rounding oracle; the upstream
  API's float seconds lose precision immediately around some rounding points.
- A valid altitude just above -1000 m is clamped to code 1 by project policy,
  preserving the reserved unknown code 0. Upstream rounds -999.99 m to code 0.
  This case uses an explicit integer expectation instead of claiming equivalence.
- Explicitly valid zero accuracy means known zero in DroneState and selects the
  finest category. Upstream convenience helpers treat zero as unavailable.
  Separate tests exercise both valid-zero and unavailable-zero cases. The MAVLink
  adapter currently treats zero GPS uncertainty as unavailable.

Packet equality proves the tested binary representation. It does not establish
that incoming uncertainty values are 95% bounds, that GPS_RAW uncertainty bounds
the fused GLOBAL_POSITION_INT solution, or that source samples satisfy ASTM
data-age requirements. See `../docs/location_vector_audit.md`.

**Basic ID V1 host tests**

```powershell
python tests/run_basic_id_tests.py
```

This suite is independent of MAVLink and does not alter the Location test runner.
It links the actual `RidBasicIdEncoder.cpp` and separately compiled, pinned
OpenDroneID Core C. Python 3 and GCC/G++ are sufficient. Compiler paths can be
specified with `--cc` and `--cxx`; no serial, network, firmware build, or upload
is performed by this runner.

All identity fixtures are DEVELOPMENT-ONLY. `TEST4DEV1` has serial syntax for
testing, but no manufacturer-code assignment, aircraft identity, authenticity,
or uniqueness is claimed. CAA fixtures likewise assert no real registration.
These fixtures are not used in device configuration.

Results: 12,884 assertions, 536 complete 25-byte OpenDroneID comparisons, zero
failures. Coverage includes a fixed golden vector, every serial length code
1..F, all 16 UA types, every byte value at each position of a sample serial,
20-character identifiers, exact text bytes, zero padding, reserved zeros,
invalid ID/UA types, invalid serial/CAA formats, hidden text after a terminator,
non-ASCII input, null/short/oversized output buffers, and clearing stale packet
bytes on validation failure. Output is saved in
`.pio/host-basic-id-tests/results.txt`.

OpenDroneID's Basic ID encoder packs and truncates text; it does not validate
CTA serial syntax or real assignment. Byte comparisons use identifiers accepted
by the project's stricter validator. Project rejection tests exercise those
additional rules independently. See `../docs/basic_id_v1.md` for configuration,
wire layout, and unsupported binary ID types.

**BLE 4 legacy advertising host tests**

```powershell
python tests/run_ble_tests.py
```

Python 3 and G++ are required (`--cxx` can select the compiler). This runner
links the actual broadcaster, Location mapper/encoder and Basic ID encoder to
an asynchronous fake GAP transport. It opens no serial port and uses no radio.
The existing encoder/reference suites above remain unchanged.

Results: 93,032 assertions, zero failures. The original two-message regressions
remain included. Coverage includes full 31-byte golden
framing, UUID/application code, buffer guards, unchanged message bytes,
alternation, per-type counters through wraparound, invalid/unset Basic ID,
callback ordering, acknowledged dwell and publication deadlines, state freshness
handoff/refresh during configuration, timer rollover, delayed loops, immediate
and completion errors, late/missing callbacks and queue faults. Output is saved
under `.pio/host-ble-tests/results.txt`. See `../docs/ble_legacy.md` for stack
inspection, radio timing, fault behavior, and Android on-air verification.

The BLE suite additionally checks unchanged-payload counter policy, successful
versus failed publications, immutable encoder bytes, a freshly received GPI
with a 60-second-old boot timestamp, unknown/ambiguous clocks, stale replay
latching and recovery, isolation of the outgoing guard from shared telemetry,
age of the actual prepared packet, early stopping, and timestamped GAP restart
gap accounting. Sensor applicability age and RF transmission are not proven by
these tests; BUR0030 remains open. Existing encoder/reference suites are preserved.

**Operator ID encoder and BLE integration**

```powershell
python tests/run_operator_id_tests.py
python tests/run_ble_tests.py
```

The new encoder suite reuses the supplied, unchanged Operator ID encoder and
separately compiled pinned Core C. It requires Python 3 and GCC/G++ (`--cc`,
`--cxx` overrides). Result: 31,512 assertions and 1,921 complete 25-byte reference
comparisons, zero failures. Output: `.pio/host-operator-id-tests/results.txt`.

It covers a complete golden fixture, wire type 5/version 2/header 0x52, type 0,
lengths 1..20, padding/reserved bytes, every nonzero input byte at every ID
position, null/empty/long strings, all unsupported types and output guards.
Fixtures are development-only, not assigned operator registrations.

The BLE suite additionally covers the exact Operator AD buffer, internal index
2 versus wire type 5, unchanged encoder bytes, Location/Basic/Location/Operator
scheduling, all three counter wraps, delayed callbacks, invalid ID combinations,
age-guard/recovery isolation, Operator start failure and overdue Location priority.
Maximum host gaps with 30 ms simulated completion delay: Location 680 ms, Basic
1360 ms, Operator 1360 ms. See `../docs/operator_id_ble.md` for the evidence and
physical receiver test plan. No test runner uploads firmware or uses BLE RF.

**Controlled System LAB TX authorization (9B-2C-B3)**

```powershell
python -B tests/run_system_lab_tx_tests.py
```

This uses the production provider and real MAVLink/parser/preparation/Pairing
fixtures with `RID_SYSTEM_BLE_HOST_TEST=0`. It covers safe defaults, LAB
preparation with TX OFF, unchanged STRICT authorization, explicit LAB opt-in,
canonical frozen packet validation, token/event/generation integrity, missing
original reception evidence, quarantine, exact expiry, and irreversible
retirement. Twelve invalid build combinations must fail compilation.

The fake asynchronous GAP exercises all existing System lifecycle checks,
delayed/duplicate callbacks, independent counters/wrap, 25/31-byte preservation,
the existing four-message rotation, B1's recorded R/C/E/P values, and the original
OFF fingerprints at 10/30-ms simulated latency. Six valid configurations include
LAB TX with L4 both OFF and ON. None of these tests establish BLE RF delivery,
external UTC quality, or physical measurement-age/BUR0030 compliance.

**BLE callback/dwell time coherence (9B-2C-B4B)**

```powershell
python -B tests/run_ble_dwell_time_tests.py
```

Four configurations cover STRICT/OFF, LAB preparation/OFF and real LAB TX with
L4 OFF/ON. There is no host MockSource in this runner. Tests exercise original
R94803/C94817 with E94816/P94817, repeated saved E while P advances, exact
249/250-ms dwell boundaries, valid delayed callbacks, coherent timed STOPPING,
missing timing, invalid/future/before-request/half-range ordering, wrap into zero,
clock rollback, duplicate and delayed callbacks, and no repeated STOP requests.

Real MAVLink/Pairing/provider fixtures prove immediate Location/System revocation
STOPs survive the correction and old tokens cannot revive. Existing normal OFF
fingerprints, conditional rotation, exact bytes, independent counters and wrap
are rechecked. Earlier observer tests retain their raw exclusion assertions;
their malformed timed-callback expectations now require B4B's fault/STOP rather
than successful counter consumption. Independent B1 Pairing rejection checks
remain covered. These tests do not by themselves prove deadline admission or RF timing.

**B4B scheduler baseline restoration (9B-2C-B4C-R1)**

```powershell
python -B tests/run_ble_deadline_admission_tests.py
```

The runner name is retained for compatibility, but production B4C admission is
removed. READY uses the pre-B4C 750-ms Location-priority check and original static
cursor. Normal rotation is Location/Basic/Location/Operator; when independently
authorized, System extends it to Location/Basic/Location/Operator/Location/System.
No new scheduler, deadline estimator, TX authorization, dwell or interval policy
is introduced. The B4B original callback C, coherent processing P, 250-ms dwell,
STOP timestamp origin and STOPPING timeout handling remain unchanged.

The rejected estimator is archived solely as a host-test fixture at
`fixtures/RidBleDeadlineAdmissionRejected.h`. It must not be included by firmware.
Its initial ordinary-service budget of 321 ms was not a worst-case latency bound.
With 80-ms GAP service, a 10-ms loop and one Location configuration, its 671-ms
budget exceeded the 670-ms slack after every Location dwell/STOP. Repeated DEFER
therefore starved Basic and Operator entirely despite the B4B rotation achieving
980-ms Location and 1960-ms static gaps. The H1 audit also reproduced periodic
150-ms pauses producing 3800-ms B4C static gaps versus 1430 ms in B4B. These are
historical regression evidence, not operating guarantees or hardware attribution.

The restoration tests exercise constant 75/79/80/81-ms GAP latency, first eligible
publication latency as well as later gaps, periodic 150/200-ms loop pauses,
dynamic Location refresh, and unchanged frames/counters/rotation. The production
provider runs in STRICT/OFF, LAB preparation/OFF and explicit LAB TX configurations
(including L4 OFF/ON). Existing B4B, Pairing, retirement/revocation, publication
observer and L1-L4 suites remain required. Never-published statics must be asserted
explicitly: without a first STARTED baseline, maxGap/overDeadline alone can remain
zero during starvation.

The rollback restores a working baseline, not a hard real-time guarantee. At
81-ms GAP latency with a 10-ms service cadence, even B4B can exceed the Location
deadline. One finite 600-ms Location configuration delay plus a payload refresh
also reproduced a 1160-ms Location gap in both B4B and B4C. Such cases remain
visible in unchanged publication timing statistics; no active dwell is shortened
to conceal a miss. Controller GAP STARTED does not establish RF publication time,
external UTC accuracy, or end-to-end GNSS sample age. BUR0030 remains OPEN.

For a controlled hardware comparison, use original B4B, B4C and restored R1
firmware with the same SITL telemetry rates, flight/movement/landing/re-arm script,
start/reset sequence, fixed runtime and warm-up. Keep UART baud, diagnostic flags,
receiver app/device/activity, antenna placement, power and other test conditions
the same. Collect full STARTED timing, first-publication delays, counters, dwell
and guard/revocation records, rather than only totals or maximum gaps.

The production `[RID BLE ADMISSION]` line and its measurement overhead are removed.
Consequently, distinguish a natural-output comparison from a separate print-load-
matched experiment: match diagnostic byte volume, cadence and processing placement
without enabling the rejected policy. Otherwise lower Serial load can be confused
with a scheduler effect. Do not change observer timestamp acceptance or treat the
receiver display as proof of internal state transitions. Repeat paired runs for
the same duration; this documentation does not upload or authorize firmware.

Final project configuration remains STRICT preparation, System TX OFF, independent
LAB TX opt-in OFF and L4 diagnostics OFF (`0/0/0/0`). Explicit LAB test builds are
separate, deliberate verification profiles. UTC source quality remains UNVERIFIED;
BUR0030 remains OPEN.

A future deadline scheduler needs phase-specific timing evidence, first-publication
and recurring deadlines for all eligible messages, and an explicit infeasible-load
result. The constant-latency and recurring-pause regressions must pass before such
a design replaces this restored baseline. R1 implements no replacement scheduler.

**Bounded transport observations (9B-2C-B4D-D1)**

```powershell
python -B tests/run_transport_diagnostics_tests.py
```

`RID_TRANSPORT_DIAGNOSTIC` defaults to **0** independently of L4. The runner
checks that the default preprocessed header contains no observer implementation,
then tests all four transport/L4 OFF/ON combinations. It reproduces hardware
event 721 (boot delta 501 ms, reception delta 444 ms, lag -57 ms), observing a
56-ms negative-age BLOCKED interval and same-event PASS without new telemetry.
It checks genuine-event counting, duplicates/reordering/rejected input, live
anchor observations, supersession, exact source/generation matching, stale
guards, reset, saturating counters, UInt32 wrap/half-range rejection, bounded
report snapshots and maximum-width output. L4 tests freeze Unknown causes with
the actual prepared bytes so newer telemetry cannot relabel STARTED outcomes.

See [transport field definitions and hardware procedure](../docs/location_l4_diagnostics.md#bounded-transport-summary-b4d-d1).
These software observations do not measure physical UART arrival or prove
end-to-end sample age. BUR0030 remains OPEN; UTC quality remains UNVERIFIED.

**UART RX buffer A/B experiment (B4D-D3)**

```powershell
python -B tests/run_uart_rx_buffer_tests.py
```

The runner extracts the current flag, pin declarations and actual `setup()` from
`src/main.cpp` into an ignored generated header. It compiles that setup against
call-recording UART/console/BLE doubles. Undefined and explicit-OFF flags must
keep the original initialization sequence and console banner without a resize
call or new report. Opt-in must request exactly 4096 before the one UART begin.
API refusal, unexpected returned size, already-running UART and driver-start
failure are distinguishable in the one-time report. Transport Diagnostic OFF/ON
does not select the UART experiment; invalid experiment flag values fail compile.
L4 remains OFF in every UART test profile. These tests verify application wiring
and reporting, not hardware allocation or effective installed buffer capacity.

See [A/B configuration, API evidence and hardware procedure](../docs/location_l4_diagnostics.md#uart-rx-buffer-ab-experiment-b4d-d3).

**Original MAVLink time evidence (SYS-UTC-A2)**

```powershell
python -B tests/run_system_time_evidence_diagnostics_tests.py
```

The independent `RID_SYSTEM_TIME_EVIDENCE_DIAGNOSTIC` flag defaults to zero.
The runner checks the default preprocessed header excludes the observer and
compares actual parsed MAVLink/adapter/age-monitor/Location packet fingerprints
with diagnostics OFF/ON and the three other diagnostic/experiment flags OFF/ON.
Focused tests cover raw SYS/GPS/GPI capture, conservative domain boundaries,
repeated/zero/extreme GPS timestamps, original GPI anchor/UTC immutability,
numeric GPS-tag changes between GPI observations, generation/source transitions,
local RX wrap, ambiguous FC boot wrap and half-range timing, reset, saturation,
and frozen sixteen-line reports at maximum field widths. Signed overflow traps
are enabled for this host runner. No hardware serial access or firmware upload
is performed, and no assertion equates these observations with UTC accuracy or
GNSS/EKF applicability age.

See [record semantics, counter units and collection procedure](../docs/location_l4_diagnostics.md#system-time-evidence-collection-sys-utc-a2).
