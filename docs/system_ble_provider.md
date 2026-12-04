# Fix 9B-2B1: provider, authorization and ACK diagnostics

## Current follow-up: 9B-2C-B3 LAB transmission authorization

The B1 description below is historical. The production provider now supports
`EXPLICIT_LAB_TX=2`, independently of unchanged `OFF=0` and `STRICT=1`.
Authorization requires all three build settings: `RID_SYSTEM_LAB_POLICY=1`,
`RID_SYSTEM_BLE_TX_MODE=2`, `RID_SYSTEM_BLE_LAB_TX_OPT_IN=1`, plus the
provider's explicit policy opt-in. Invalid build combinations fail compilation;
a runtime policy cannot enable LAB permission in a normal build. Defaults are
STRICT preparation / TX OFF / opt-in OFF. Pairing itself still grants no TX.

The provider checks token ownership/serial/handle/selection/event, retirement,
quarantine, UTC and source generations, current committed Pairing eligibility,
the complete frozen binding and original reception/UTC checkpoint. Only then
does the LAB branch validate successful LAB preparation and reconstruct the
canonical Phase-1 TAKEOFF/default-area packet with the existing mapper/encoder
for comparison. This local validation never replaces bytes or retimes evidence.
It must be updated explicitly if future preparation adds other System fields.

An accepted result is marked `laboratoryAuthorizationUsed=true`, while UTC
quality remains UNVERIFIED, `utcSourceExternallyVerified=false`, and
`bur0030Resolved=false`. STRICT never falls back to LAB and remains blocked.
An invalidated frozen handle is retired permanently. Selection of another
candidate is explicit; evaluate/update cannot follow the latest preparation.

Run `python -B tests/run_system_lab_tx_tests.py` for real-provider tests with
host mock injection disabled, six valid configurations and twelve expected
negative configuration compilations. Hardware LAB transmission has not been
tested by this change; no firmware is uploaded by any runner.

Follow-up 9B-2C-B1 binds firmware Pairing to the transport processing clock.
Provider revalidation/retirement still pass the original saved input tick, but
Pairing checks candidate ages at fresh processing time on an independent
monotonic timeline. ACK failure diagnostics now distinguish snapshot and actual
evaluation times. The historical stale-now rejection below remains covered by
standalone caller-clock tests; the bound-clock interleaving now commits safely.
Default STRICT/OFF and production authorization denial are unchanged.

This stage adds a System source for a future BLE scheduler. No System slot,
transport hook, advertising counter, dwell, framing or Location behavior is
changed. The frame builder still rejects System wire type 4. No B1 authorization
path returns `transmissionAuthorized=true`.

## Safe defaults

`RidSystemConfig.h` is shared by main and host configuration tests:

- `RID_SYSTEM_LAB_POLICY=0`: STRICT preparation by default. Explicit `=1`
  still selects LAB preparation and preserves the existing LAB test fixtures.
- `RID_SYSTEM_BLE_TX_MODE=0`: independent TX OFF. Explicit `=1` selects STRICT
  authorization checks, which reject UNVERIFIED UTC. No LAB transmission mode
  is implemented or accepted in this stage.

Mode values beyond 0/1 fail the configuration static assertion. Runtime-invalid
policy values also deny authorization. Neither encoding, consistent UTC, LAB
preparation nor eligible pairing grants transmission permission. BUR0030 remains
OPEN and cannot be marked resolved by a caller-set policy boolean. The current
UTC source implementation exposes UNVERIFIED only; there is no fabricated
externally verified input. Even a future verified input would encounter the
unresolved BUR0030 and absent-transport barriers in B1.

## Provider ownership and use

`RidSystemBleProvider` owns one frozen `RidSystemLocationCandidate` by value and
references one long-lived Pairing manager. `acquire(handle, context, now, token)`
selects an explicit already-committed candidate; it does not select the latest
preparation result. The context supplies explicit UTC-generation availability,
generation and quarantine from the adapter. Source, clock and lifecycle checks
are reused from the Pairing manager.

The candidate retains the exact pairing handle, BLE Location selection, source
IDs, GPI observation, FC boot/first RX, original SYSTEM_TIME UTC/boot/RX, raw UTC
applicability, clock/lifecycle/UTC generations, takeoff record, original gate
checkpoint and both encoded 25-byte packets. Raw microseconds and event identity
are preserved even when two System packets have identical whole-second bytes.

The opaque token binds provider ownership, a monotonic provider serial, handle,
selection and full event identity. Tokens are copyable; the candidate and
retirement state are provider-owned. Wrong-owner, replaced, expired or retired
tokens cannot adopt another candidate or renew original times. Handle retirement
is latched; copying a token, restoring context or reacquiring the same handle
cannot revive it. Serial exhaustion fails closed rather than reusing a token.

`evaluate(token, context, now)` repeats current Pairing checks and compares the
full binding, original timing/UTC and exact bytes. Byte comparison is defensive
validation, never an association mechanism. A later GPI/preparation cannot amend
the frozen copy. The same call is intended for future CONFIGURING, STARTING and
ADVERTISING boundaries. It must be called immediately before acting on a token;
the const candidate getter is evidence access, not a cached permission.

`update()` can retire an existing selection; it never auto-acquires a new one.
Main constructs the provider and calls update independently of diagnostics, but
there is deliberately no scheduler consumer in B1. Thus `frozen=NO` and
`selectedEligible=NO` are normal device values even if the separate Pairing
diagnostic temporarily reports eligible=YES. Tests explicitly acquire and
exercise frozen candidates. Future B2 must attach the consumer and independent
authorization, rather than change the meaning of these flags.

The provider has no transport dependency, heap allocation, scheduler index,
global message-count assumption or generic single-page interface. It handles
the one-page System message only. Later Self-ID and multi-page Authentication
can have separate sources and page-set/counter handling; none are implemented
here. Operator internal index 2 / wire type 5 remains unchanged.

## ACK_INVALID evidence

The original guards and their evaluation order are unchanged. A fixed-size
`lastAckFailure()` record is captured only at the two actual rejection branches,
before `invalidate()` clears the candidate. It survives retirement and later
successful candidates. Count increments only on another real ACK_INVALID and
saturates safely at UINT64_MAX.

Branches:

- `STARTING_STATE`: matching candidate is already starting or committed.
- `STARTED_STATE_OR_TIME`: no START request state, already committed, unavailable
  completion time, completion preceding request, or completion after supplied now.

| Predicate bit | Meaning |
|---:|---|
| 0x01 | Not starting |
| 0x02 | Already starting (STARTING branch) |
| 0x04 | Already committed |
| 0x08 | Completion timestamp unavailable |
| 0x10 | Completion-minus-request modular delta exceeds half range |
| 0x20 | Evaluation-minus-completion modular delta exceeds half range |

The mask describes available violating predicates, not an assertion that all
short-circuited C++ terms executed. Ignored inactive/wrong-selection callbacks
do not increment the count. Request/completion/delta availability is explicit;
legitimate tick zero is never treated as a missing timestamp.

The existing five-second System diagnostic prints:

- `[RID SYSTEM PAIR ACK] scope=LAST_FAILURE`: count, branch/mask, handle,
  selection, original starting/committed flags, request/completion/evaluation
  times, raw UInt32 modular differences and signed interpretations.
- `[RID SYSTEM PAIR ACK] part=EVENT`: the failed candidate's original source,
  observation, clock/lifecycle generations, GPI boot and first RX.
- `[RID SYSTEM TX] stage=PROVIDER_ONLY`: independent TX mode, selected-candidate
  status, authorization rejection and unverified/open assurance status.

Unavailable operands print NA. Records are not printed from ACK handlers.
`RID_SYSTEM_DIAGNOSTIC=0` suppresses printing; recording does not alter decisions.

A deterministic host case with completion 3302 and evaluation 3301 still rejects
with bit 0x20 and modular delta 4294967295 (signed -1). This characterizes the
stale-loop-now race identified in the audit; it does not prove that this was the
device's previous failure. No ordering tolerance or acknowledgement semantics
were changed. Collect the last-failure operands on hardware before considering
a separate correction to processing-time association.

## Verification and next stage

Run `python tests/run_system_ble_provider_tests.py`. It links the actual MAVLink
parser/adapter, gate, preparation, Pairing, encoders and fake GAP. It builds:
default STRICT/OFF; STRICT/STRICT; explicit LAB/OFF; LAB/STRICT authorization. All must
produce no System advertising and no transmission authorization. It also tests
immutable binding, same-byte different events, wrong/retired handles, source and
generation faults, exact expiry, UTC quarantine, defensive checkpoint corruption,
all ACK predicates, tick zero/wrap and count saturation. Side-by-side advertisers
verify unchanged bytes, operations, rotation and counters with provider activity.

Rerun all 17 preceding host runners, then PlatformIO with normal defaults and an
explicit LAB/diagnostic configuration. No test is permitted to fabricate verified
UTC or resolved GNSS age to make production authorization pass.

Recorded host results for this change: all 18 runners passed, comprising the
17 existing runners and the new provider runner. The provider runner completed
13,032 assertions across these four configurations, with 321 parsed MAVLink
frames per configuration and no failures:

| Preparation | TX policy | Assertions | Result |
|---|---|---:|---|
| Default STRICT | Default OFF | 2,822 | PASS |
| STRICT | Explicit STRICT | 2,822 | PASS |
| Explicit LAB | OFF | 3,694 | PASS |
| Explicit LAB | Explicit STRICT | 3,694 | PASS |

Existing passing runners cover Basic ID, BLE, Location/Vector, Location
timestamp/age reliability, L4 diagnostics, L4-B eligibility, Operator ID, System
altitude, Area Radius, encoder safety, pairing, preparation, timestamp gate,
timestamp mapping, Takeoff Snapshot, Takeoff MAVLink integration and UTC evidence.
The Area Radius runner retains its six previously documented Core C reference
differences. The Location reliability runner reports zero known-defect safety
failures and zero unexpected failures. The L4 diagnostic/control traces match;
the new provider comparison also preserves all three existing advertising types.

PlatformIO `pio run -j 2` passed for both configurations below. The diagnostic
overrides were supplied through the build process environment, leaving
`platformio.ini` unchanged. The final build/artifact uses normal defaults.

| Firmware configuration | RAM bytes | Flash bytes | Result |
|---|---:|---:|---|
| Explicit LAB preparation, System diagnostic ON, TX OFF | 45,292 | 1,124,701 | SUCCESS |
| Default STRICT preparation, System diagnostic ON, TX OFF | 45,292 | 1,124,697 | SUCCESS |

Diff/status inspection against the task-start snapshot confirms that scheduler,
transport, Location L1-L4, UTC quarantine, timestamp gate, mapping/encoding and
project configuration files are unchanged. `git diff --check` still reports the
pre-existing trailing space on the `RID_SYSTEM_DIAGNOSTIC` guard in main; this
line is unchanged by B1. Device diagnostics and RF behavior require subsequent
physical verification. No firmware upload or Git write was performed.

B2 still needs a separately reviewed explicit LAB TX mode if desired, an
authorized System frame path, System scheduler slots/deadline admission, pending
and active System revocation, System counters, expanded publication diagnostics
and RF/Android validation. The existing generic frame rejection must stay until
that complete path exists. Production transmission also needs genuine UTC
quality and resolved measurement-age assurance. This stage performs no upload.
