# Fix 9B-2B2: conditional System BLE scheduling

Current follow-up 9B-2C-B3 adds an independently opted-in production LAB provider
path; the original B2 implementation notes below describe its earlier state.
`EXPLICIT_LAB_TX=2` is accepted by the existing authorization consumers only
with the build opt-in, explicit LAB preparation, and a real authorized provider
result. Neither OFF nor STRICT inherits this exception. No slot, dwell, interval,
counter rule or GAP state transition is changed: OFF remains `L B L O`, and
eligible explicitly authorized LAB System uses existing `L B L O L S`.

The private System frame builder re-evaluates the token before inserting the
unchanged 25 bytes into `1E 16 FA FF 0D counter payload` (31 bytes). Existing
CONFIGURING, READY_TO_START, STARTING, STARTED, ADVERTISING and STOPPING checks
remain active. Retired/revoked selections cannot recover or substitute newer
bytes. B1 still samples coherent transport processing time after dequeue for
Pairing ACK and System STARTED ordering; original saved input/request/guard
timestamps are retained.

Revocation cannot retract an already submitted asynchronous controller START.
The earliest safe STOP is requested after its completion; during a pending STOP
the controller may continue transmitting. Host tests bound requests under their
simulated callback delays, not actual RF STOP latency or physical sample age.
Follow-up B4B fixes the saved-loop callback/dwell `C > E` underflow using fresh
transport processing time, while keeping original C, START requests and snapshot
provenance. The 750-ms deadline-admission limitation is unchanged. See
`ble_coherent_publication_timing.md` for the separate processing/guard timelines.

`[RID SYSTEM TX]` reports the last provider evaluation, `[RID SYSTEM SELECTED]`
the last scheduler check and phase, and `[RID SYSTEM FROZEN]`/`FROZEN25` the exact
selected identity and bytes. `stage=STARTED` is emitted from accepted main-loop
completion handling, never the GAP callback. Prepared bytes are separately
labelled as the latest preparation, not a transmission record. These optional
diagnostics add no unbounded storage or transmission permission.

For the next hardware stage, deliberately build LAB flags `1/2/1` with L4 OFF,
then manually deploy only in the intended controlled test environment. At 115200
baud collect authorization, frozen identity/bytes, STARTED/revocation and timing
rows. Scan one BLE address in Android (nRF Connect passive advertisement view
or an OpenDroneID receiver): Service Data UUID 0xFFFA, application 0x0D, independent
counter and 25-byte System beginning 0x42. Compare to FROZEN25, verify all four
messages and Location gaps, then interrupt UTC/GPI and inspect revocation/STOP
and stale replay. Restore STRICT/OFF/opt-in OFF afterward. RF delivery, actual
STOP latency, receiver association and BUR0030 remain unverified by host tests.

System scheduling and framing are implemented and host-tested. Real System TX
remains disabled: default preparation is STRICT, independent System TX is OFF,
and the production provider still never returns transmission authorization.
UTC quality is UNVERIFIED and BUR0030 is OPEN. LAB preparation and valid pairing
are not transmission permissions. No LAB TX mode, hardware transmission or upload
is introduced by this change.

## Architecture and defaults

`RidSystemBleSource` separates scheduler consumption from B1's concrete provider.
`RidSystemBleProvider` is final. Firmware can attach only that concrete class via
`setSystemProvider()` before begin. The scheduler stores the source interface
and calls its select/evaluate/candidate contract. All B1 acquisition, immutable
token ownership, retirement, freshness, UTC/source and pairing checks remain in
the provider, rather than a second implementation in the scheduler.

The only mock attachment method is compiled with `RID_SYSTEM_BLE_HOST_TEST=1`.
That flag produces a compile error for Arduino/ESP32. The test-only mock wraps
the real B1 provider, grants explicit synthetic permission only to an otherwise
eligible frozen selection, and leaves UTC quality UNVERIFIED and BUR0030 OPEN.
It does not claim production or laboratory transmission eligibility on hardware.

`RidSystemConfig.h` retains STRICT preparation / TX OFF defaults and rejects
unsupported configuration values. Selecting STRICT TX checks still cannot
authorize the externally unverified UTC source. Main attaches the production
provider and passes current UTC and boot/source generations on each update.
Provider retirement also runs with BLE or diagnostic printing disabled.

## Scheduling and framing

The static-source table is Basic, Operator, System. Each eligible static is
preceded by Location. Its entries carry independent maximum-gap policies; adding
packet sources does not require a new set of GAP states. Self-ID, Authentication
page sets and their message-set counter semantics remain unimplemented.

- OFF or unavailable System: `L B L O` with no empty System slot.
- Explicitly authorized host selection: `L B L O L S`.
- Missing Basic/Operator sources are skipped; no static source means Location.
- The existing 750-ms overdue-Location selection priority, 250-ms advertising
  dwell and all transport timing constants are unchanged.

Internal storage indices are Basic 0, Location 1, Operator 2, System 3.
Their ASTM wire message types remain 0, 1, 5 and 4. Each has an independent UInt8
counter, incremented only on its accepted successful STARTED completion. An
invalid/revoked System completion does not count as an authorized publication.

Generic `RidBleLegacyFrame::encode()` still rejects System type 4. A private
System framing method, accessible only to the broadcaster, reevaluates the
provider token before copying its frozen packet. It emits exactly:

`1E 16 FA FF 0D counter [25 bytes beginning 42]`

The scheduler checks the selected binding again after framing. Basic, Location
and Operator raw encoding paths and counter behavior remain unchanged. Existing
L4 diagnostics retain their three-message storage: System events use separate
System diagnostics and are not misclassified as Basic or Location.

## Immutable event and asynchronous lifecycle

Selection retains the provider token and a by-value candidate, including handle,
paired Location selection, FC IDs, observation/boot/first RX, exact original
SYSTEM_TIME anchor and UTC applicability, clock/lifecycle/UTC generations and
both encoded packets. Capture now also copies the existing adapter's
`sourceGeneration` as metadata. This adds no pairing state-machine decisions.
The provider requires that generation to be available and unchanged.

No identity is inferred from matching bytes. Equal whole-second System packets
from distinct GPI observations are still distinct selections. Current preparation
and newer GPI values never replace a frozen selected packet.

| Boundary | Action |
|---|---|
| Selection / before CONFIGURE | Acquire an exact committed handle; validate authorization and immutable binding; private framing rechecks the token |
| CONFIGURING | Revalidate every loop; latch faults while awaiting the outstanding configure completion |
| READY_TO_START | Recheck; a revoked selection is discarded after CONFIGURED without issuing START |
| STARTING | Revalidate every loop; a hard fault remains latched through later recovery |
| STARTED callback | Recheck authorization, binding and explicit completion-time ordering before recording a publication |
| ADVERTISING | Revalidate every loop; revocation requests STOP immediately without waiting for dwell |
| STOPPING | Recheck still-eligible selections; already-revoked selections stay revoked while waiting for STOPPED |

Controller requests cannot be cancelled synchronously. A revoked outstanding
START may physically complete; the scheduler records its physical active state
and requests STOP without incrementing publication/counter state or invoking
Location commitment. No claim is made that software can retract that RF event.
Duplicate/wrong callbacks still fault the transport. A timeout faults and asks
for a best-effort STOP; late callbacks cannot revive a faulted selection.
System STARTED never invokes Location's preparation/starting/commit hooks.
Follow-up 9B-2C-B1 evaluates System STARTED ordering with a fresh transport-clock
read. Pairing uses that same clock for ACK ordering and candidate ages while
retaining saved input ticks for provenance/call-order bookkeeping. A legitimate
C>E but C<=P no longer fails solely because E was sampled before the callback.
Genuinely future completion, processing/input rollback, missing time and the
original half-range bounds remain fail-closed. No timing tolerance, Location
L1-L4 policy, rotation, dwell, transport or authorization change was introduced.

## Host evidence and limits

The pre-B2 implementation was run before production edits with real MAVLink
parser, preparation, pairing and Fake GAP. The 20-second control fingerprints
include all GAP requests/times, configured payloads, started payloads/times and
counters. Post-change TX OFF and actual STRICT denial match exactly:

| Callback delay | Fingerprint | STARTED records |
|---:|---:|---:|
| 10 ms | 2935099012226779302 | 72 |
| 30 ms | 14467966543546394411 | 57 |

The authorized host path with a 10-ms main-loop step measured:

| Callback delay | Max Location gap | Max Basic / Operator / System gap |
|---:|---:|---:|
| 0 ms | 540 ms | 1620 ms |
| 10 ms | 560 ms | 1680 ms |
| 30 ms | 710 ms | 2100 ms |

The live GPI stream is updated every 100 ms. The 30-ms profile includes real
Location refreshes during CONFIGURING; it is higher than the earlier 680/2040-ms
projection. The long 10-ms test publishes 357 System packets, crossing UInt8
counter wrap for all types. L4 OFF and ON have identical functional results.

With slower 500-ms GPI input and 100/200-ms callbacks, maximum Location gaps are
1210/1910 ms; actual DEADLINE_MISSED diagnostics are verified. Holding a System
CONFIGURED or STARTED callback reaches the unchanged transport timeout with the
last Location 1260 ms old; holding STOPPED reaches 1530 ms. The existing 1000-ms
shared configure/start timeout and STOP timeout therefore do not guarantee a
1000-ms Location refresh deadline. Application stalls, controller uncertainty,
interference and receiver losses can worsen physical reception.

Tests cover A-T: OFF and real STRICT denial, LAB without permission, controlled
framing and exact payloads, independent wrapping counters, sparse/fallback
rotation and overdue Location priority; immutable handle/source/session/clock/
lifecycle/UTC identity; quarantine, reboot/rollover ambiguity, missing and
contradictory evidence; every asynchronous boundary, natural expiry, retained
revocation, invalid/missing/future/duplicate callbacks, stalled operations and
Location commitment isolation. Four negative compile probes enforce firmware
mock exclusion, concrete-only attachment, final provider and private framing.
Existing provider, pairing, L4/L4-B, Location overflow and other regressions must
also pass. This is host/Fake-GAP evidence, not ASTM certification or RF testing.

Recorded verification: all 19 host runners passed. The new scheduler runner
completed 51,476 assertions with L4 OFF and 51,533 with L4 ON, each with 14,772
parsed MAVLink frames, no failures and identical functional timing/control
fingerprints. Four compile-rejection probes also passed. The B1 provider runner
passed all four STRICT/LAB preparation and OFF/STRICT TX configurations, now
including missing/changed boot/source-generation rejection.

The existing Basic ID, BLE, Location/Vector, Location reliability/overflow,
L4 diagnostics, L4-B, Operator ID, System altitude, Area Radius, System encoder,
pairing, preparation, timestamp gate/mapping, Takeoff Snapshot, Takeoff MAVLink
integration and UTC runners all passed. Area Radius retains its six documented
Core C reference differences; no new failure is waived. L4 controls remain
10912746921055682926 and L4-B controls 6944566286462160372, for both flags.

PlatformIO normal-default builds passed with both `pio run -j 2` and
`pio run -j 1`: STRICT preparation, System TX OFF, L4 diagnostic OFF, System
diagnostic ON. The full parallel build took 665.72 seconds, including a long
pause before archive/link; it finished before any process needed stopping.
The subsequent single-job verification completed in 10.73 seconds.

- RAM: 45,924 / 327,680 bytes (14.0%), +632 bytes versus B1.
- Flash: 1,128,697 / 1,310,720 bytes (86.1%), +4,000 bytes versus B1.
- Firmware ELF symbol inspection confirms no `MockSource`,
  `setSystemTestSource` or scheduler-test symbols. The production System provider,
  controlled framing and scheduler attachment are present.
- Configuration remains `RID_SYSTEM_LAB_POLICY=0`, `RID_SYSTEM_BLE_TX_MODE=0`;
  production authorization is always denied with current UTC/BUR0030 evidence.
- No upload, commit, push, merge or PR was performed.

## Files in this change

Created:

- `include/RidSystemBleSource.h`
- `tests/system_ble_scheduler_tests.cpp`
- `tests/run_system_ble_scheduler_tests.py`
- `docs/system_ble_scheduler.md`

Modified:

- `include/RidBleBroadcaster.h` / `src/RidBleBroadcaster.cpp`: table, independent
  System counter, controlled framing, immutable selection and lifecycle checks.
- `include/RidSystemBleProvider.h` / `src/RidSystemBleProvider.cpp`: implement
  the source contract, select an exact committed handle and validate boot/source
  generation without granting any new production authorization.
- `include/RidSystemLocationPairing.h` / `src/RidSystemLocationPairing.cpp`:
  one capture-time generation field and its assignment; no pairing decisions.
- `include/RidSystemConfig.h`: diagnostic assertion wording only; defaults and
  permitted policy values are unchanged.
- `src/main.cpp`: attach the concrete provider, pass current generation context,
  retain independent retirement, and report scheduler/revocation status.
- `tests/system_ble_provider_tests.cpp`: supply the newly explicit original
  generation evidence and add missing/changed-generation rejection cases.
- `tests/README.md`: document the new runner.

The protected MAVLink, DroneState, Location L1-L4 monitor/diagnostics, UTC
evidence, Takeoff Tracker, timestamp gate, preparation, mapper/encoders, BLE
transport and `platformio.ini` files remain unchanged from B1. Diff/status
review preserves all earlier uncommitted work. The pre-existing trailing space
on main's `RID_SYSTEM_DIAGNOSTIC` guard is unchanged.

## Remaining hardware and authorization work

Normal firmware should continue reporting only Basic, Location and Operator
advertisements, plus `[RID SYSTEM TX] stage=SCHEDULER_ATTACHED mode=OFF ...
authorized=NO reason=TX_OFF`. No System packet should appear in an Android scan.
`[RID BLE SYSTEM]` reports an actual selected-System revocation if a future
authorized mode is implemented. Existing ACK diagnostics remain unchanged.
Its `check` values are 1 authorization, 2 immutable binding, 3 completion-time
ordering and 4 transport-fault revocation. The authorization reason is reported
separately; an AUTHORIZED mock may still be rejected for completion ordering.

Before explicit LAB hardware System TX, review and implement a separately
identified LAB transmission authorization policy; do not enable host mocks on
ESP32. Validate original event pairing, revocation/STOP latency, UART load,
controller failure behavior, all per-type receive intervals and Android receiver
association with a deliberate physical test procedure. Genuine UTC-quality
evidence and measurement-age assurance remain prerequisites for production.
The observed slow/stalled callback deadline gaps need separate timing work.
