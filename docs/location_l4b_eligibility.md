# Location L4-B: event-scoped BLE eligibility

L4-B corrects the hardware-confirmed cross-event revocation. It does not change
Location UTC reconstruction, negative-age acceptance, freshness thresholds,
UTC Evidence, the System gate, encoders, scheduling, dwell or framing. System
advertising remains prohibited. UTC source quality remains UNVERIFIED and
BUR0030 remains OPEN.

## Root cause

The previous broadcaster used `!outgoingState.locationTimestampValid` to latch
revocation of any selected timestamped Location. `forAdvertising()` cleared
that latest-event flag during a temporary negative estimate. The ADVERTISING
STOP condition also consumed the latest event's suppression/position flags.
Consequently, pending Event 94 could abort independently fresh Event 93.
The L4-A `0x040` reason means latest outgoing timestamp invalid; it is not proof
of global UTC quarantine. The old assertion is retained in the compatibility
test with no selection context; the corrected production path supplies context.

## Evidence and independent revalidation

`RidBleLocationContext` carries current adapter event evidence, the existing
Pairing source/clock/lifecycle context, actual UTC quarantine and a borrowed
read-only pointer to the live age monitor. Main supplies it regardless of the
diagnostic flag, after the same single live freshness/age update as before.
The pointer is never retained.

At preparation the broadcaster freezes the accepted input, full event identity,
UTC generation and a value copy of the age monitor. The copy contains original
GPI RX/boot, original UTC/anchor, domain flags, strongest learned age history and
expiry latches. Only current SYSTEM_TIME observations are followed by this copy;
new GPI data are never passed to it. Its normal `snapshot()` algorithm then
rechecks that selected event. A separate copy verifies the caller's latest
guard before allowing a new known Location packet; main's live monitor is never
advanced a second time.

A saturating selection-revocation epoch also records rejected hard GPI input
(conflict/reordering/source/domain failures) or a backward SYSTEM_TIME domain.
This preserves a hard fault even when a later valid packet in the same UART
batch clears the latest-event flags. Pending negative age never increments it.
Older selection copies cannot cross that epoch; exhaustion fails closed.

Cross-event retention requires complete, mutually matching metadata, a consistent
current UTC observation sequence, matching source/boot/clock/lifecycle and UTC
generations, no quarantine or unresolved reset/rollover, and valid original UTC
arithmetic. Consistency is not externally verified UTC accuracy. Missing or
inconsistent evidence fails closed. It cannot submit a known Location START;
the existing mapper/encoder supply Unknown fields instead. No wire sentinel or
timestamp source is introduced.

For the current event, the adapter's initial OBSERVED UTC startup behavior is
preserved with matching original evidence and no clock fault. L4-B does not
silently impose the System gate's stricter UTC policy on normal Location.
Retaining a different older event needs current consistent clock evidence.

An invalid coordinate sample is also local when its independently available
source/boot/UTC provenance and current global clock remain valid. It cannot
replace or revoke an independently eligible older packet. Missing/ambiguous
provenance still fails closed; conflict/reorder/domain epochs remain hard faults.

Negative age continues to block the NEW event. It can no longer revoke a
different selected event that passes its own unchanged screening. RX expiration
is still `>=1000 ms`; the existing estimated-age stale condition is `>1000 ms`.
The selected copy follows current anchors and retains its strongest prior bound;
neither duplicate reception nor a weaker subsequent estimate renews it.

## Advertising states and retirement

| Actual state | L4-B behavior |
|---|---|
| READY / logical preparation | Prepare latest eligible data, or existing Unknown fallback. Freeze evidence before CONFIGURE. |
| CONFIGURING | Keep the outstanding configuration's identity. Revalidate it while awaiting CONFIGURED. |
| READY_TO_START | A valid older selection can proceed when the latest GPI is pending. Ordinary eligible replacement remains possible after CONFIGURED; changed or retired event bindings get a new selection identity. Recheck latest evidence before a known START. |
| STARTING | Revalidate the frozen START selection before handling STARTED. Hard revocation latches across recovery and delayed callbacks. |
| ADVERTISING | Use selected-event freshness/timing plus current global validity. Pending newer telemetry alone cannot stop it. The existing 250-ms dwell and ordinary replacement remain unchanged. |
| STOPPING | No revival or extension. Handle STOPPED through the existing state machine and continue the normal static-message rotation. |
| FAULT | Existing best-effort STOP and reset-required behavior. Duplicate/unexpected callbacks cannot commit a retired candidate. |

UTC quarantine, genuine UTC-generation changes, source/session/lifecycle changes,
invalid event streams, boot-domain ambiguity, invalid original timing and selected
expiry still revoke. The first rejection is retained in
`locationRejection()` until replacement; `selectedLocationEvidence()` exposes
the historical record read-only, not an authorization signal. Already issued
controller START requests cannot be cancelled synchronously. A delayed STARTED
may describe controller activity before STOP; it must not commit the retired
Pairing candidate. STARTED counts/counters still reflect actual acknowledgements.

The optional three-argument compatibility API does not gain permission to retain
an old packet under a suppressed latest guard: absent independent evidence it
keeps its previous conservative behavior. Active firmware uses the complete
four-argument path.

## Pairing and diagnostics

Pairing algorithms, gate policy and System Preparation are unchanged. Retired
candidates stay retired; continuing Event 93 BLE cannot commit Event 94 System.
Pairing can conservatively retire its candidate under the latest guard even
while the independently screened older BLE packet finishes its ordinary slot.
A subsequent eligible event requires its own capture and STARTED commitment.
STRICT remains the source default, and this change never selects LAB.

L4 diagnostics add `kind=REVALIDATED`, emitted once for a newly blocked event
while a different selected event remains eligible. It reports both frozen and
latest identities, selected original RX/timing, source/UTC comparisons and zero
revocation/stop masks. Existing records and per-message STARTED statistics remain.
Additional rejection bits are:

| Bit | Meaning |
|---:|---|
| 0x200 | Explicit UTC quarantine |
| 0x400 | Source/session/generation mismatch |
| 0x800 | Selected original timing invalid/unavailable |
| 0x1000 | Independent selection evidence missing |
| 0x2000 | Current clock evidence invalid/ambiguous |
| 0x4000 | Current event stream/input invalid |
| 0x8000 | Hard input/domain fault since selection, including faults followed by valid telemetry in one UART batch |

Existing 0x008/0x010 distinguish selected timing staleness/RX expiry, 0x080 UTC
generation changes and 0x020 latched revocation. The first revocation cause
survives a later guard release. Trace overflow/truncation/chunk-loss handling
and fixed storage are unchanged; see [L4 collection](location_l4_diagnostics.md).

## Verification and hardware follow-up

Run `python tests/run_location_l4b_tests.py`, the reliability runner, L4-A
OFF/ON runner and all fourteen preceding regression runners. The L4-B runner
compiles OFF and ON and compares production-control fingerprints.

The hardware regression uses actual parser observation numbers 93 and 94 and
the measured time relationships. At t=49056, Event 94 remains blocked at -44 ms;
Event 93 retains RX age 496 ms and timing estimate 470 ms, with unchanged encoded
bytes. The new event releases at 49100 without telemetry. The old advertisement
stops at its ordinary dwell boundary, not because the new event is pending.
The fixture's first advertisement counter/selection number differs from the
recorded device's 87/88; counter/framing behavior is independently checked.

On a separately installed test firmware, capture Serial from reset and decode
the L4 trace. Expect REVALIDATED with different selected/latest observations,
ownFresh/ownTiming YES, matching source/UTC generations and no quarantine. Confirm
there is no early STOP solely for TEMPORARY_NEGATIVE_ESTIMATE; verify the normal
dwell STOP and independently measured per-message STARTED gaps. Repeat UTC loss,
reset and telemetry-loss scenarios to verify hard revocation. No RF reception,
physical GNSS age, UTC accuracy or ASTM compliance is established by host tests
or controller callbacks. This task performs no firmware upload.

The final diagnostic-OFF ESP32 build passed `pio run -j 2`: RAM 44,644 bytes,
flash 1,120,961 bytes. The source default remains OFF. The user's existing
`platformio.ini` enables L4 diagnostics and was preserved byte-for-byte; OFF
verification used temporary environment flags, restored after the command:

```powershell
$previousFlags = $env:PLATFORMIO_BUILD_FLAGS
$previousUnflags = $env:PLATFORMIO_BUILD_UNFLAGS
try {
    $env:PLATFORMIO_BUILD_UNFLAGS = "$previousUnflags -DRID_LOCATION_L4_DIAGNOSTIC=1"
    $env:PLATFORMIO_BUILD_FLAGS = "$previousFlags -DRID_LOCATION_L4_DIAGNOSTIC=0"
    pio run -j 2
} finally {
    $env:PLATFORMIO_BUILD_FLAGS = $previousFlags
    $env:PLATFORMIO_BUILD_UNFLAGS = $previousUnflags
}
```

The final artifact is OFF. A subsequent build without these overrides follows
the user's existing ON project configuration.

The final host run passed all 17 runners. L4-B passed 6287 assertions OFF and
6344 ON (970 parsed frames each); both produced control fingerprint
`6944566286462160372`. L4-A passed 2602/2701 assertions with its unchanged
`10912746921055682926` control fingerprint. Reliability passed 1619 checks plus
both 10-check overflow probes. All fourteen prior suites passed independently.

SDK completions do not contain an application selection/transaction ID. The
existing single-outstanding-operation state and frozen request identity are
retained, together with Pairing's completion-time checks. Unexpected/duplicate
callbacks in an incompatible state fault. Arbitrary anomalous same-type SDK
callbacks in a later compatible operation cannot be unambiguously identified
from an application selection ID that the SDK does not supply. This change
does not claim stronger RF or callback guarantees than those interfaces allow.
