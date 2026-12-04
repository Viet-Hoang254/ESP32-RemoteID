**Location timestamp and data-age reliability regressions — 2026-11-10**

This is the tests-first phase following the read-only Location timestamp/age
audit in the project conversation. The original baseline is retained below;
the L1 through L3 implementations and current results are recorded at the end. The older
[Location/Vector audit](../docs/location_vector_audit.md) also documents the
receipt-age/source-age distinction. The baseline tests-first phase changed no
production logic; the subsequent focused L1 repair is described separately.

Run from the project root:

```powershell
python tests/run_location_timestamp_age_tests.py
```

The runner follows the existing Python/G++/installed-MAVLink host-test pattern.
Options: `--cxx` and `--mavlink`. It builds into
`.pio/host-location-timestamp-age-tests` and saves `results.txt` there. It does
not build/upload firmware, use a serial port, access the network or edit
`platformio.ini`.

**Failure semantics**

The new suite is deliberately red against the current firmware. A
`KNOWN-DEFECT FAIL` is a real failing safety assertion; it is not an xfail, skip,
or passing characterization of bad behavior. Any such failure returns nonzero.
Unexpected control/parser assertions are reported separately. Fixed behavior may
make a safety assertion pass without requiring an assertion change.

The `negative-21` and `negative-40` cases characterize the existing conservative
guard policy. They assert the current BLOCKED-to-RELEASED transitions and Unknown
outgoing fields while blocked. These passing observations are not arithmetic
defects, validated GNSS age, permission to relax a threshold, or a requirement
that a future qualified timing policy must retain this exact behavior.

The safety expectations below are proposed firmware reliability contracts from
the audit/task, not claims that ASTM mandates a particular implementation,
UTC-evidence enum, observation count, or new timeout. In particular, no Location
date-range policy is invented by importing the System Mapper's epoch/range.

**Actual components exercised**

The C++ fixture serializes real MAVLink messages, feeds their bytes through
`mavlink_frame_char_buffer`, and calls the actual `MavlinkAdapter` followed by
the actual `RidLocationAgeMonitor` with the parsed source fields and original
reception tick. Freshness is applied before outgoing snapshots, matching the
relevant ordering in `main.cpp`. It links the unchanged Location Mapper and
Encoder to check timestamp Unknown encoding and the normal wire code.

No private fields are exposed or changed. `locationApplicability()` supplies the
adapter's genuine captured Location anchor; `utcEvidence()` supplies the
independent consistency result. The fixture separately records the actual parsed
SYSTEM_TIME boot/reception pair passed to the guard, so diagnostics distinguish
the frozen Location anchor from the latest live guard anchor. It does not invent
a pairing event sequence or claim a synthetic event has passed System pairing.

**Cases, safe expectations and observed baseline**

| Case / request item | Expected safe behavior | Actual current behavior / baseline result |
|---|---|---|
| `normal` / 1 | Reconstruct a coherent GPI exactly; later queries age the event without changing its UTC or original anchor. | Correct `1700000002500000 us`; RX age 80 ms, estimated age 100 ms. PASS. |
| `negative-21` / 2, 4 | Characterize the present conservative policy without declaring physical clock failure or weakening it. | Original anchor boot 11484491/RX 98795; GPI boot 11484992/RX 99275. The input relationship gives -21 ms. BLOCKED through 99295, RELEASED at 99296 with estimate zero, then 13 ms at 99309. No new telemetry. PASS characterization. |
| `negative-40` / 3, 4, 6 | Same characterization for the measured 40 ms differential-delay relationship. | Prior anchor boot 2990492/RX 78728; GPI boot 2991492/RX 79688. -40 ms; BLOCKED through 79727, RELEASED at 79728 without new telemetry. A later same-boot SYSTEM_TIME at 79728 yields RX age 156 ms / estimate 116 ms at 79844. PASS characterization. Only the UTC value for this fixture is synthetic. |
| `duplicate-no-anchor` / 5, 11 | Duplicate receipt must not keep a known >1-second-old sample eligible when no UTC anchor exists. Last-message RX may remain a separate transport metric. | First RX 1000, duplicate RX 1999, query 2001: original event age 1001 ms, reported RX age 2 ms, outgoing position still valid. FAIL `DUPLICATE_AGE`. |
| `duplicate-advancing-anchor` / 5, 11 | Preserve the existing stale latch when an advancing anchor proves an old GPI stale. | RX age 1 ms but estimate 1001 ms; outgoing position/timestamp Unknown. Another duplicate cannot clear staleness. PASS control. |
| `duplicate-both` / 5, 6, 11 | Exact SYSTEM_TIME/GPI replays must not renew original clock evidence or sample eligibility. | At 6401 the original event/anchor is 5401 ms old, but outgoing position and UTC remain valid with estimated age 1 ms. Independent UTC Evidence correctly remains STALE with first anchor RX 1000. Two safety failures: `DUPLICATE_AGE`, `DUPLICATE_SYNC`. |
| `anchor-retiming` / 6, 11 | A new live anchor alone must not reduce an existing event's screening age. Keep the original UTC on a duplicate, or invalidate it. Unavailable age is not accepted as a substitute for suppression. | At the same ESP32 tick 99309, guard estimate drops 13 -> 0 ms; cached Location UTC correctly stays unchanged until a duplicate arrives. Duplicate at 99320 changes UTC from 1794237539829802 to 1794237539829435 (-367 us). Two safety failures: `ANCHOR_AGE_RENEWAL`, `DUPLICATE_RETIMING`. |
| `fc-rollover` / 7 | Reconstruct the known +32 ms continuation correctly or explicitly quarantine ambiguity; never label a 49.7-day error valid. Also preserve quarantine after explicit crossed-anchor evidence. | Anchor boot UINT32_MAX-15, GPI boot 16: oracle 1700000000032000 us, actual valid 1695705032736000 us, error -4294967296000 us. Guard passes. A new crossed SYSTEM_TIME yields ambiguous rollover evidence, but Location still advertises a valid timestamp. Two safety failures: `FC_ROLLOVER_UTC`, `CLOCK_QUARANTINE`. |
| `fc-reboot` / 8 | Do not apply the old boot offset to a regressed boot domain. One GPI must not erase unresolved reset quarantine. Consistent recovery may later restore UTC. | Pre-anchor regressed GPI gets valid old-offset UTC (guard initially suppresses it). After reset SYSTEM_TIME, one GPI releases the guard while independent evidence still reports reboot ambiguity. Two safety failures: `OLD_BOOT_OFFSET`, `CLOCK_QUARANTINE`. Three coherent reset anchors plus a fresh GPI restore consistency; recovery control passes. |
| `utc-jumps` / 9 | Quarantine unresolved UTC discontinuities independently of ordinary boot/reception freshness. | Both -60 s and +60 s jumps produce valid outgoing UTC while UTC Evidence is AMBIGUOUS; boot-only guard passes. Two `UTC_JUMP` safety failures. |
| `freshness-controls` / 1, 11 | Preserve GPI 999/1000 ms and SYSTEM_TIME 4999/5000 ms limits, recovery, explicit zero boot/RX validity, and local uint32 reception rollover. | Existing limits/Unknown timestamp/recovery pass. ESP32 RX wrapping to zero gives valid age 1 ms and correct UTC; this is distinct from the FC reconstruction failure. |
| `extreme-no-overflow` / 10 | At signed edges, reject unsupported UTC or reconstruct exactly; reject a reconstruction exceeding UInt64 capacity. Do not assert an arbitrary new date ceiling. | INT64_MAX and INT64_MAX-1000/+1000 arithmetic controls pass (independent evidence rejects their source range). UINT64_MAX/+1000 becomes valid UTC 999 us; (UINT64_MAX-500)/+1000 becomes valid UTC 499 us. Two `UINT64_NARROWING` safety failures. |
| `--overflow-add` / 10 | Reject unsupported input or calculate safely without signed overflow; if accepted, match the independent unsigned oracle. | INT64_MAX SYSTEM_TIME, boot 0, then GPI boot 1 terminates under host overflow trapping at the GPI step. Process failure remains nonzero. |
| `--overflow-subtract` / 10 | Reject unsupported input or calculate safely before narrowing/subtraction. | SYSTEM_TIME UTC 2^63, boot 1 terminates under host overflow trapping at the SYSTEM_TIME step. Process failure remains nonzero. |

Baseline ordinary run: **308 checks, 92 parsed MAVLink frames, 13 known-defect
safety failures, zero unexpected failures**. Both separate signed-overflow probes
also fail. The runner exits **1**, intentionally reporting overall failure.

The ordinary counter excludes probes terminated by the arithmetic trap. Numeric
process termination codes depend on host/compiler; on this MinGW host both were
3. No deterministic C++ result is asserted after undefined signed arithmetic.

**Arithmetic instrumentation**

The host executable, including the actual unmodified adapter translation unit,
is compiled with GCC-compatible `-ftrapv`. This affects only this host executable.
It is not a firmware flag and does not use `-fwrapv`, which could conceal the
bug. Each overflow boundary runs in its own child process, after the ordinary
suite, so one trap cannot hide other results. The tests flush progress markers
before dangerous calls and suppress Windows crash-report dialogs. Missing trap
support is a compiler failure, not a silently skipped probe.

Unsigned oracles use known fixture intervals (+32 ms across FC wrap), original
capture values, independently checked UInt64 capacity, and exact constants. The
test does not compute its expected rollover UTC using the adapter's offset
formula. A nonnegative screening estimate, shared provenance, or CONSISTENT UTC
Evidence never becomes a claim of externally verified UTC or BUR0030 compliance.

**Minimal production corrections recommended for the next phase**

1. Checked UTC arithmetic and a qualified short boot relationship; reject or
   quarantine unresolved FC rollover/reboot rather than reuse an old epoch.
2. Retain first reception/event identity independently of latest-message RX;
   duplicates must not refresh the event's age, UTC or synchronization lifetime.
3. Keep the captured event/anchor distinct from live clock observations, and
   prevent live re-anchoring from renewing an old event's eligibility.
4. Quarantine discontinuous/reset UTC until an explicitly qualified recovery;
   preserve independent position/motion availability where safe.
5. Review negative-delay screening using measured bounds and source semantics.
   Passing the characterization is not a reason to enlarge timeouts, remove the
   guard or claim a physical measurement-age upper bound.

At the tests-first baseline, no production correction was included. Existing Location, UTC Evidence,
System/Takeoff, Basic ID, Operator ID and BLE suites remain independent; they
should continue passing while this new safety suite exposes unfixed defects.

**Location Fix L1 — immutable source-event freshness**

L1 changes the adapter's GPI acceptance/metadata handoff and the production age
monitor path. It does not change the original UTC arithmetic, codecs, timeout
constants, UTC Evidence policy, System gate, System preparation algorithms,
takeoff tracker rules, or BLE scheduling/framing. The firmware's System LAB
fallback is restored to OFF; explicit LAB selection is still available.

The adapter owns the single source observation sequence. A source event retains
source IDs, original raw boot tag, original RX, original UTC/anchor and source
generation. Pairing uses that same observation token in the existing
`RidLocationEventIdentity`, adding its existing UTC/lifecycle generations.
Latest processing RX, disposition and current eligibility are separate metadata.
`DroneState.positionUpdatedMs` remains a last-transport-RX diagnostic/legacy API
field: it must not be used instead of original event RX to establish freshness.
The takeoff bridge passes original RX to the unchanged tracker.

An exact duplicate does not rerun the producer, consume a new sequence, capture
height, reconstruct UTC or refresh the adapter's source-event freshness timer.
Periodic freshness still runs before advertising. An already invalidated event
cannot become valid again through duplicates. The guard independently expires
the original RX and retains captured-anchor age screening while preserving all
live-anchor ambiguity/staleness checks; a later anchor cannot lower the original
event's screening estimate. A stronger intervening estimate is also aged and
retained until a new event, including its stale-clock reference. No physical
GNSS-age upper bound is claimed.

All decoded GPI fields are compared on repeated boot tags. A conflict is latched
for that event; returning the old bytes cannot clear it. Older boot tags are
rejected. Only a genuine new accepted tag can clear ordinary event conflict or
expiry. One adapter is bound to its first selected FC for its lifetime, matching
main's existing source-selection contract: foreign source packets cannot switch
its clock or revive old-source data. Dynamic FC selection is not implemented.

A backward SYSTEM_TIME boot anchor establishes an identity-recovery fence and a
new source generation. The existing UTC Evidence recovery sequence must become
usable before a new GPI can be accepted in that counter domain. This is a minimal
duplicate/epoch-protection check, not a full FC rollover or UTC-quarantine repair.
The System gate's stricter post-recovery reception barrier remains unchanged.
The remaining first-GPI rollover case below proves the UTC equation is unfixed.

New L1 controls cover first RX and sequence ownership, duplicate expiry at the
original 1000 ms boundary, fresh-event recovery, position/velocity conflicts,
foreign system and component IDs, no UTC backfill, original tick zero and ESP32
RX rollover. Existing same-tag stale suppression is preserved. The System
pairing suite additionally expires an event during asynchronous GAP configuration:
the duplicate cannot refresh it, only Unknown Location fields reach STARTED,
and neither a retired pairing handle nor System authorization can recover.
The takeoff integration suite verifies that a duplicate cannot refresh a ground
candidate or authorize locking a >1000 ms-old ground fix.

At L1 completion, the ordinary focused result was **513 checks, 148 parsed frames, 5 remaining
safety failures, zero unexpected failures**; both isolated overflow probes still
fail and the runner still exits **1**. None of the original safety assertions
were removed or relaxed. Two former characterization expectations were corrected
to require original RX age and forbid same-event UTC backfill; a separate fresh
fixture continues to verify legitimate zero boot/RX timestamps.

| Original defect/assertion | L1 result | Remaining scope |
|---|---|---|
| Duplicate without UTC, original age 1001 ms | PASS; guard/source event age stays 1001 ms and outgoing position is invalid | First-reception freshness, not GNSS measurement age |
| Repeated SYSTEM_TIME/GPI, original age 5401 ms | Both output safety assertions PASS | Replayed SYSTEM_TIME's independent synchronization holdover is not separately repaired; it cannot revive this GPI |
| Anchor-only screening age 13 -> 0 ms | PASS; original 13 ms bound retained | Differential reception delay/source quality remain unverified |
| Same GPI retimed by -367 us | PASS; original UTC/anchor retained | New genuinely distinct events still use the current UTC equation |
| GPI boot regression before a replacement anchor | PASS via rejection of the older source-event tag | No proof of reboot versus reorder is claimed |
| Explicit reset/crossed-anchor recovery ambiguity | Two assertions PASS via identity fence | General UTC-discontinuity quarantine is still L3 |
| First GPI straddling FC wrap | Still FAIL `FC_ROLLOVER_UTC` | L2: full checked boot/UTC reconstruction |
| +/-60-second UTC jumps | Still two FAIL `UTC_JUMP` | L3: UTC clock consistency/eligibility |
| Extreme UInt64 narrowing | Still two FAIL `UINT64_NARROWING` | L2: checked unsigned arithmetic and invalid input handling |
| Isolated signed add/subtract overflow | Both still fail | L2: arithmetic safety |
| -21/-40 ms BLOCKED-to-RELEASED observations | PASS, unchanged | Separate policy qualification; no threshold relaxation |
| Intervening fast anchor followed by delayed anchor | PASS; 200 ms estimate advances to 400 ms instead of dropping to 300 ms; a new event resets it | Conservative estimate history only, not physical measurement-age verification |

Related old-fixture corrections preserve safety coverage: takeoff lifecycle
tests now give genuinely new fixes distinct FC boot tags instead of reusing 1.
Legacy System gate/preparation integration expects an earlier `GPI_NOT_ACCEPTED`
when L1 has already rejected an event. Separate rejection-only unit inputs retain
the gate's own GPI-reorder and rollover checks. No invalid event is made eligible
to keep a test green.

**Location Fix L2-A — checked UTC arithmetic**

Only the Location UTC arithmetic in `src/MavlinkAdapter.cpp` changes in this
phase. The existing signed offset representation and exact microsecond equation
are retained. Full FC rollover reconstruction and UTC-discontinuity quarantine
remain separate work; their failing assertions are still active.

The old SYSTEM_TIME expression narrowed `time_unix_usec` to `int64_t` before
subtracting boot microseconds. On the tested compiler, UInt64 maximum became -1
and UInt64 maximum minus 500 became -501. A later GPI at boot 1 ms added 1000,
producing apparently valid 999/499 us. These are not portable signed conversions.
The subtraction probe narrowed 2^63 to INT64_MIN, then subtracted 1000, causing
signed underflow. The addition probe used a representable INT64_MAX anchor,
then added 1000 at GPI reconstruction, causing signed overflow.

The repaired path checks the full source UTC is within 1..INT64_MAX before
conversion. This is the existing signed representation's arithmetic capacity,
not a new UTC-quality or ASTM date policy. Boot milliseconds are widened before
scaling; a static assertion proves UINT32_MAX * 1000 = 4294967295000 fits int64.
The offset subtracts two nonnegative signed operands, so the difference fits;
negative offsets and zero offsets remain allowed. Reconstruction checks
`offset <= INT64_MAX - bootUs` before adding. Since bootUs is nonnegative,
addition cannot underflow. The existing positive reconstructed Unix UTC policy
is retained: results <= 0 are unavailable. Boot and reception tick zero remain
valid when their explicit evidence permits them.

An arithmetic-invalid new GPI clears its scalar UTC to internal zero and sets
`locationTimestampValid=false`; its captured `utcValid` is also false. Internal
zero is not an ASTM wire sentinel. The unchanged Location mapper emits timestamp
Unknown (65535) from the validity flag. A failed reconstruction never advances
`timeUpdatedMs`, retains a previous event's valid UTC, changes the event's first
reception/identity, or gains valid UTC through a later anchor/duplicate. Position
and motion availability continue independently. Raw original anchor values are
retained with their own validity flags. No UTC accuracy or trust is inferred.

Added controls include 22 source/reconstruction boundary combinations, negative
boot differences, maximum boot scaling, valid negative/zero offsets, exact
INT64_MAX results, one microsecond beyond capacity, unavailable UTC, nonpositive
results, invalid-event duplicate/anchor recovery and original-reception expiry.
A complete independent 25-byte golden vector verifies unchanged normal Location
encoding. The existing overflow child processes still compile and execute the
actual production adapter under `-ftrapv`; neither probe is disabled or waived.
Actual parser -> adapter -> pairing -> System preparation tests verify that
invalid UTC cannot produce an eligible System packet or revive cached evidence;
the frame builder still rejects System advertising.

At L2-A completion, the ordinary focused result was **924 checks, 212 parsed frames, 3 remaining
safety failures, zero unexpected failures**. Both UInt64 narrowing assertions
now pass. Each isolated overflow probe passes **10 checks / 2 parsed frames**,
returns zero and reports no arithmetic trap. The runner still exits **1** for
the remaining three failures, without weakening or ignoring them:

| Assertion | L2-A result / remaining scope |
|---|---|
| `UINT64_NARROWING` (both inputs) | PASS: source rejected before conversion; UTC invalid, cleared internal value, wire Unknown |
| `--overflow-add` | PASS: reject unrepresentable sum before addition |
| `--overflow-subtract` | PASS: reject unrepresentable source before conversion/subtraction |
| `FC_ROLLOVER_UTC` | Still FAIL: first GPI straddling FC wrap can retain the approximately 49.7-day error; full FC rollover repair deferred |
| `UTC_JUMP` (-60 s / +60 s) | Still two FAIL: UTC discontinuity quarantine deferred |
| L1 immutable event / original RX / conflict / source / local RX wrap controls | PASS, unchanged |
| -21/-40 ms BLOCKED -> RELEASED characterization | PASS, unchanged; no GNSS-age or BUR0030 assurance |

All fourteen existing host regression suites pass, including the extended
System/Location pairing suite (4240 assertions, 605 parsed MAVLink frames).
System transmission authorization remains false; STRICT remains the default.

**Location Fix L2-B — counter-domain quarantine and recovery**

The remaining rollover error came from using two raw UInt32 boot counters as if
they belonged to one unbounded timeline. For anchor boot 4294967280 (UINT32_MAX
minus 15) and GPI boot 16, the old equation used -4294967264 ms instead of the
fixture's actual +32 ms. The resulting UTC error was -4294967296000 us, exactly
one 32-bit boot-counter period. Checked integer arithmetic alone cannot qualify
which timeline interpretation is correct.

The existing UTC Evidence module explicitly quarantines a decreasing SYSTEM_TIME
boot counter even when UTC/boot/reception deltas agree. Its flag is named
`rolloverConsistentWithObservations`, not proof of rollover; it requires its
existing three-observation recovery sequence. Its policy, implementation and
thresholds are unchanged. The System Gate and Pairing also reject unresolved
rollover/reboot evidence. A reboot near wrap, a delayed frame and continuous
rollover can provide indistinguishable fields. No independent boot/session ID or
reboot-proof extended counter is available in these messages.

L2-B therefore **does not authorize direct cross-boundary UTC reconstruction**.
It rejects unqualified crossings and resumes from a new original anchor only
after recovery. This is the explicitly permitted fail-closed outcome, not a
claim that rollover has been proved. Additional independent session-continuity
evidence would be needed before permitting an uninterrupted modular crossing.

The adapter uses the following minimal policy:

1. Preserve the L2-A checked signed arithmetic. Bound a reconstructed UTC's raw
   anchor/GPI boot separation to 5000 ms, reusing the existing holdover horizon
   as a firmware correspondence bound, not an ASTM rule. Ordinary out-of-window
   samples retain independent position/motion handling but have invalid UTC.
   All receive freshness thresholds and negative-age guards are unchanged.
2. An apparent counter crossing with raw absolute separation > INT32_MAX is
   rejected before accepting the GPI or assigning a new event identity. A small
   forward modular step (<= 5000 ms) is used only to enter quarantine; it is
   never added to UTC or accepted as proof of wrap. Late high pre-wrap GPI in a
   low post-wrap domain is rejected without inventing a new future event.
3. A SYSTEM_TIME raw decrease or forward jump > INT32_MAX revokes eligibility,
   including before the first GPI. The first anchor also revokes a prior GPI
   when their raw boot domains are separated by > INT32_MAX.
4. The existing source-generation fence advances once per pending recovery.
   Original event UTC/anchor/identity/first RX are left unchanged; eligibility
   is revoked separately. A GPI-only crossing additionally requires an actual
   SYSTEM_TIME boundary observation, so further pre-boundary anchors/duplicates
   cannot release it.
5. Recovery requires the unchanged UTC Evidence consistency/freshness checks,
   a valid current synchronization matching the observer's actual UTC/boot
   anchor, and a genuinely new event within the bounded new raw domain. Only
   then can a new source generation/event replace the old observation. A later
   SYSTEM_TIME alone, a delayed old-domain GPI or an expired duplicate cannot
   restore it. System's stricter post-recovery timing checks remain intact.

The complete original first-GPI fixture is retained without changing its oracle:
three pre-boundary SYSTEM_TIME observations ending at UTC 1700000000000000 us /
boot 4294967280, followed by GPI boot 16 at RX 3032. Its mathematical +32 ms oracle
is **1700000000032000 us**. It now fails closed (`locationTimestampValid=false`,
no accepted GPI identity), rather than publishing the old 49.7-day-shifted value.
It has no post-boundary UTC/boot anchor and cannot exclude reboot; pre-boundary
consistency is not sufficient evidence to accept the crossing.

A separate recovery fixture observes post-boundary pairs at boot 984/1984/2984
and UTC +1/+2/+3 seconds. The first two remain quarantined. A new GPI boot 2994
at RX 6010 after the third pair reconstructs **1700000003010000 us**, exactly
the new original anchor +10 ms and the fixture's continuous timeline +3010 ms.
Subsequent genuine GPI increments, original-RX expiry, later anchors, late
pre-wrap GPI, conflicting/duplicate replays and no-backfill checks are covered.
This reestablishes a usable new domain; it does not retroactively validate the
rejected +32 ms event or prove the boundary was a rollover rather than reboot.

Other new cases cover a pre-wrap GPI followed by a post-wrap SYSTEM_TIME, no
original UTC, sparse boundary evidence, reordered SYSTEM_TIME, non-boundary
reboot indications, foreign system/component IDs, a late pre-wrap SYSTEM_TIME,
simultaneous ESP32 reception wrap, and the 5000/5001 ms UTC correspondence bound.
The existing local reception-wrap expiry and L2-A arithmetic tests remain active.
One L2-A negative-UTC case spans incompatible raw boot domains and now requires
earlier clock rejection; its UTC-invalid assertion is unchanged. An additional
within-domain maximum-boot case still executes negative reconstructed UTC in
the production arithmetic. No numeric safety assertion is relaxed.

Pairing integration tests verify revocation before any post-wrap anchor, no
capture during ambiguity, unchanged old evidence, a new generation after
recovery, exact Location/System UTC equality and original anchor association,
correct whole-second System bytes, immutable duplicate handling and retired
handle rejection. STRICT continues blocking UNVERIFIED source quality. LAB is
explicitly selected in tests only; System transmission authorization and its
frame-builder prohibition remain unchanged. No System Gate/Pairing, UTC Evidence,
Age Monitor, encoder, Takeoff Tracker, main or BLE algorithms are modified.

Final L2-B focused result: **1220 checks, 296 parsed MAVLink frames, two remaining
safety failures, zero unexpected failures**. The unchanged failing assertions
are `UTC_JUMP` for -60 seconds and +60 seconds; they remain deferred to L3.
The reliability runner therefore still exits **1**. Each isolated `-ftrapv`
overflow probe passes **10 checks / 2 parsed frames**, returning zero.

All fourteen existing regression suites pass. Extended pairing coverage passes
4377 assertions / 643 parsed frames; UTC Evidence passes 13829 assertions / 78
parsed frames. Its former assertion requiring the known wrong 49.7-day-shifted
Location UTC is replaced by explicit clock rejection and unmodified observer
evidence checks. The other existing suites retain their assertions and pass.
PlatformIO `pio run` succeeds (35.87 s; RAM 44276 bytes, flash 1117737 bytes).
These are host/build results; no firmware upload or RF validation was performed.

**Location Fix L3 — UTC discontinuity quarantine and safe recovery**

The observer already detected the +/-60-second jumps. `handleSystemTime()` fed
the same selected-FC fields to UTC Evidence first, but then installed the new
UTC-minus-boot offset without consuming its rejection. The Location age monitor
compares boot and reception fields, so a UTC-only jump was invisible to that
guard. Compilation, a nonnegative age estimate and a fresh UART packet did not
establish UTC continuity.

`MavlinkAdapter::refreshLocationUtcEvidence()` now consumes the existing
observer's decisions immediately after SYSTEM_TIME, after GPI observation, and
after every periodic observer update. No second delta algorithm or threshold is
introduced. Quarantine latches on discontinuity/reboot/rollover flags, stale
evidence, or loss of previously established internal consistency. In particular,
an unavailable or malformed pair cannot erase established evidence and let the
next single OBSERVED anchor silently install a different UTC domain.

Quarantine clears synchronization, Location timestamp and timestamp-accuracy
validity immediately, before the adapter could install the rejected offset. It
does not overwrite an older event's historical UTC/anchor or renew its original
RX, token, position age, takeoff timing or height reference. A genuine GPI during
UTC quarantine may retain independent position/motion with Unknown timestamp;
the existing age guard still applies. Original capture-time `utcValid` and anchor
validity remain immutable. The existing mapper emits 65535 from invalid UTC;
no new wire sentinel or codec change is introduced.

The UTC quarantine generation is separate from the FC boot-domain generation.
Incrementing the latter for a UTC-only jump would reset the age monitor's known
boot-age history, allowing a new-but-still-old GPI to erase staleness. L3 instead
exposes a read-only UTC revocation epoch, supplies it in the existing Location
guard handoff, and freezes it with each BLE selection. Epoch exhaustion fails
closed rather than wrapping into an old identity. Actual FC boot discontinuities
retain L2-B's source-generation/recovery fence. A retired same-boot GPI is refused
before that fence can recapture it under a recovered clock.

Recovery uses the observer's actual policy: default three genuinely coherent
observations (the valid discontinuity seed can be the first), 100000 us inclusive
UTC/boot delta tolerance, 2000 ms boot/reception tolerance and reception age below
5000 ms. Duplicates cannot count or renew its reference. Missing/invalid evidence
can restart the sequence. Source identity must remain selected and reboot/
rollover ambiguity must clear. Only an accepted recovered SYSTEM_TIME can install
an offset, and only a subsequent genuinely new GPI can produce valid UTC from it.
A coherent sequence alone never revalidates the cached pre-quarantine or
quarantined event. Initial startup OBSERVED behavior is retained for compatibility;
this is not a claim that a first timestamp has been consistency-checked. Fresh
arithmetic-boundary controls likewise do not establish UTC accuracy or System
range eligibility.

Existing Pairing context observation invalidates candidates as soon as the UTC
observer loses consistency. Captured-context/clock checks prevent recovery from
reviving them. BLE additionally aborts a revoked selection before processing a
queued completion and suppresses its Location STARTED commitment. No Pairing or
System Gate algorithms were changed; exact original-anchor/full-UTC association,
STRICT default, explicit LAB selection and disabled System authorization remain.

| BLE state when UTC is revoked | Implemented behavior |
|---|---|
| Before preparation | Existing mapper/encoder prepares Unknown timestamp from invalid state |
| CONFIGURING / READY_TO_START | Existing current-state revalidation replaces outdated bytes before START; counter/deadline are not renewed |
| STARTING | Latch revocation, abort pairing, suppress eligible STARTED commitment and request STOP as soon as STARTED is handled |
| ADVERTISING | Request STOP on the next broadcaster update, without waiting for normal dwell |
| Jump and recovery completed within one UART batch | Frozen/live UTC generation mismatch still revokes the old pending/active selection even though the current timestamp flag is true again |

The transport exposes asynchronous configure/start/stop completions, not a
synchronous cancellation of a pending start. Old bytes may already be on air
before STARTED is drained or while STOP is pending. L3 cannot promise immediate
RF cancellation or an RF latency bound. Existing operation timeouts still fault
and attempt best-effort stop; this is not proof that the controller stopped.
Fake-GAP tests verify requests, ordering, eligibility and callback handling, not
over-the-air behavior. Normal Basic/Location/Operator rotation, per-type counters,
31-byte framing and encoder bytes are unchanged. An actually acknowledged START
still consumes its normal counter even if immediately stopped after revocation.

New actual-parser controls cover both jump directions, immediate revocation
before a new GPI, retained historical evidence, cached SYSTEM_TIME/GPI, invalid
UTC during quarantine, inclusive tolerance boundaries, stale reference recovery,
established-reference loss, selected-source rejection, reboot/rollover combined
with a UTC jump and ESP32 reception wrap. Pairing tests cover both STRICT and
LAB, retired handles, exact UTC recovery and Unknown packets. Five fake-GAP
scenarios cover pre-prepare, configuring, pending start, active advertising and a
pending STARTED callback after a whole jump/recovery/new-GPI batch. They also
check no System frame, unchanged 31-byte prefix and the normal next Basic slot.

The original `UTC_JUMP` safety assertions are unchanged and both pass. Former
observer tests that explicitly expected the known accepted jump now require
invalid UTC plus coherent recovery. Holdover fixtures still test their original
4999/5000 boundaries; recovery fixtures now require the observer's real sequence
instead of a single pair. The L2-A invalid-source fixture retains its UTC-invalid,
immutable/duplicate and exact recovered-UTC assertions; established observer-range
loss now invalidates that anchor earlier, while the isolated probes continue
executing production checked arithmetic. No safety assertion or probe is waived.

Final results: **1619 checks, 423 parsed frames, zero safety failures, zero
unexpected failures; reliability runner exits 0**. Both isolated `-ftrapv`
probes pass 10 checks / 2 parsed frames each. All fourteen existing suites pass;
pairing passes 4818 assertions / 770 frames, UTC Evidence 13847 assertions / 83
frames, and Location 4985 assertions / 1239 packets / 1201 Core C comparisons.
PlatformIO `pio run` succeeds (51.31 s; RAM 44348 bytes, flash 1118289 bytes).

Source quality remains UNVERIFIED. Internal continuity does not prove absolute
UTC accuracy, GNSS synchronization, physical measurement age, RF transmission,
or BUR0030 compliance. Negative-age policy and BUR0030 diagnostics are unchanged.
