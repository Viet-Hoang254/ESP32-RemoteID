# Fix 9B-2B3C: coherent observer time

Current follow-up 9B-2C-B4B also fixes callback delay and advertising dwell.
The callback completion C is retained. A fresh transport-clock P is read after
dequeue for callback delay, and reread for every advertising dwell decision,
including calls carrying the same older snapshot E. E remains the input for
Location guards, Pairing/provider call order, START requests, CONFIGURE/START
deadlines, selection and the unchanged 750-ms priority rule.

New timed STOP requests record actual processing time and STOPPING uses that
same clock for its unchanged 1000-ms timeout. Feeding the next saved E into a
P-origin STOP deadline would recreate the underflow; B4B explicitly avoids it.
Original START request timestamps and callback completions are never rewritten.
Callback, restart and dwell arithmetic reject future/before-request/exact-half
ambiguity. A valid delayed callback can legitimately have exhausted its dwell.

The common lifecycle now fails closed and requests best-effort STOP on malformed
timed callbacks; System keeps its existing revocation/drain/earliest-STOP path.
Raw B3C future/before-request exclusions retain the same operands and counters.
Legacy untimed non-System test callbacks retain caller-timed dwell and explicit
missing timing, not a fabricated C; ESP32 transport callbacks are always timed.
System still rejects untimed completion. Observer acceptance code is unchanged.

One bounded `RidBleDwellTimingEvidence` retains original R/E/C/P, publication
request/selection/System identities, latest dwell E/P/age and STOP reason.
`[RID BLE DWELL] scope=LAST_START` is printed by the existing five-second
main-loop summary; missing ages/delays print NA. It is historical evidence,
not permission or RF confirmation. No GAP callback printing is added.

Normal frame/counter/operation fingerprints and rotation remain unchanged.
The separate deadline-admission limitation, System eligibility outages, UTC
quality UNVERIFIED and BUR0030 OPEN remain unresolved. Default flags are STRICT
preparation / System TX OFF / LAB opt-in OFF / L4 OFF. The B3C notes below are
historical; see `tests/run_ble_dwell_time_tests.py` for the B4B regression runner.

Follow-up B1 now also corrects Pairing ACK and System STARTED processing-time
evaluation. Firmware binds Pairing to the transport clock, keeps saved E for
guard/call-order provenance and checks ACK/eligibility at fresh P. The historical
unchanged-ACK statements below describe B3C before B1. No LAB TX permission was
added. See `tests/run_system_callback_time_tests.py` and `tests/README.md`.

The hardware-proven stale-evaluation interleaving is accepted by the publication
timing observer. This correction does not change BLE callback acceptance,
scheduler rotation, dwell, advertising interval, Location L1-L4, Pairing ACK,
authorization, UTC policy or BUR0030. System TX remains OFF; STRICT preparation
remains the default. Tests use synthetic clocks/Fake GAP, not a new RF capture.

## Root cause and pre-change timestamp provenance

Main captures `freshnessNowMs = millis()` before freshness, Takeoff and System
preparation updates and passes it to `RidBleBroadcaster::update(nowMs, ...)`.
Meanwhile the asynchronous GAP callback timestamps completion C with
`uint32_t(esp_timer_get_time()/1000)` and enqueues the event. Transport dequeue
records a later processing tick P from the same ESP timer.

Before B3C, the publication timing observer used the saved main-loop tick E in
all of these paths:

| Path | Old time source | Consequence |
|---|---|---|
| Accepted STARTED `record()` | `update(nowMs)` argument | C newer than E was excluded as FUTURE_COMPLETION |
| `PollOnExit` | E copied at update entry | A baseline newer than E could lose continuity as half-range ambiguous |
| `publicationStats(type, nowMs)` | Caller-supplied E | Since-last/overdue could become unavailable for a future-relative baseline |
| Main timing and exclusion summaries | Original `freshnessNowMs` | Reused E after further processing/Serial work |

Observer `record()` checked `uint32_t(E-C) > INT32_MAX`; `poll()` similarly used
`uint32_t(E-lastStartedMs)` to invalidate continuity. `snapshot()` marked age
unavailable on the same kind of backwards comparison. The guard arithmetic was
conservative; its evaluation operand was not a coherent current processing time.

Confirmed device R=94803, C=94817, E=94816, P=94817 gives C-R=14 and E-C=0xFFFFFFFF
(principal signed -1). Thus R<E<C<=P, but the old observer excluded the callback.
At the supplied 100001-ms observation all ten exclusions were FUTURE_COMPLETION
classified STALE_EVALUATION_CANDIDATE; this is the hardware evidence for the fix.

## Corrected data flow

`RidBlePublicationClock` is a small required read-only interface. Transport
implements it so the observer has a live clock in the callback clock domain.
`Esp32RidBleTransport::publicationNowMs()` returns a fresh
`uint32_t(esp_timer_get_time()/1000)` on each call. There is no stale caller-time,
completion-time or nonzero-value fallback. Host transports explicitly provide
their synthetic observer clocks; untimed legacy fixtures retain unavailable
callback flags and do not acquire fabricated completion evidence.

1. After a STARTED event reaches the existing successful-update branch, the
   broadcaster reads fresh F and passes it as `record()`'s evaluation operand.
   The original raw C and availability flag are preserved. Validation is still
   `uint32_t(C-R) <= INT32_MAX` followed by `uint32_t(F-C) <= INT32_MAX`, plus the
   existing request, duplicate and completion-availability checks.
2. `PollOnExit` borrows the live clock and reads it in its destructor, after
   event processing and any early-return/fault path. It never captures an entry
   tick. Ongoing overdue and continuity checks therefore use a fresh read.
3. `publicationStats(type)` reads the same clock before `snapshot()`. The old
   caller-time argument is removed, preventing summaries from passing stale E.
   Snapshot remains read-only; it does not increment ongoing-episode counters.
4. Main's timing and exclusion summary helpers no longer take freshness time.
   Each age query reads the observer clock. The exclusion report's `t` is a
   fresh report tick; individual row ages may be sampled slightly later. The
   existing five-second reporting trigger still uses the application timer.

F can equal P or be later; it is sampled after successful callback dequeue. The
hardware-proven C=94817/F=94817 case passes at equality with zero age. A genuinely
future C=94818/F=94817 still produces FUTURE_COMPLETION. C before R still produces
BEFORE_REQUEST. Missing request, stale/duplicate identity and missing completion
checks retain their original precedence and counter/baseline behavior.

UInt32 wrap is valid within the existing half-range rules, including C=0/F=0
after R near UINT32_MAX. Exactly 0x80000000 is still ambiguous. No threshold or
validation inequality has been widened. Counter identities, gap attribution to
original C, deadline equality, baseline policy and maximum-gap calculations are
unchanged. Fresh time fixes only the observer evaluation provenance.

## Diagnostic meaning

The fixed-size B3B histograms, baseline counters, last-exclusion record and
five-second nonblocking output remain. No per-callback Serial output is added.

- E: saved application/loop evaluation tick, retained as diagnostic metadata.
- P: original post-dequeue tick, retained as diagnostic metadata.
- F: fresh authoritative observer validation tick.
- `ec_mod/ec_s`: saved E-C, retained for comparison with B3B captures.
- `fc_mod/fc_s`: actual F-C comparison used by the current observer.

The direct observer test interface can omit saved-loop metadata; then E and F
both identify its supplied evaluation tick. Production explicitly supplies both.
The old future-class analysis continues using saved E/P and its existing common
half-cycle ordering rules. It does not authorize a timestamp. Accepted C>E but
C<=F observations produce no exclusion record or future-class increment.

On a fresh boot with only the previously observed interleaving, expect:

```
[RID BLE TIMING EXCLUSION LAST] available=NO
```

The four `[RID BLE TIMING EXCLUSION]` summaries should show excluded/future/ff
remaining zero for that pattern, while timed STARTED counts and interval samples
increase. `base=1 reset=0` is expected per continuously observed active type.
Actual missing/invalid evidence or a genuine ambiguity can still change these
counts. System started/samples/excluded remain zero with TX OFF.

For a synthetic genuinely future example R=94803, C=94818, E=94816, P=F=94817,
LAST retains reason FUTURE_COMPLETION, class AFTER_PROCESSING, E/P/F and
`ec_s=-2 fc_s=-1`. If an exclusion is retained, repeated `n` still describes the
same historical failure rather than a new one. Buffer capacity is unchanged
at 6144 bytes and each drained complete line remains at most 112 bytes.

## Host tests and preservation

Run `python tests/run_ble_coherent_timing_tests.py`. It builds all four printing/
L4 combinations with the real broadcaster and existing MAVLink/Pairing fixtures.

- A-C: exact hardware interleaving, C equal to/earlier than fresh processing.
- D-H: genuine future, before-request, missing request/completion, duplicate ID.
- I-J: normal wrap and valid tick zero, exact-half ambiguity in validation/poll.
- K-L/R: consecutive valid interleavings without spurious resets, real rejection
  followed by a rebaseline without inventing an interval across the exclusion.
- M-O: Location 1000/1001-ms and static 3000/3001-ms publication deadlines.
- P-Q: live end-of-update polling and live read-only summary age even with E
  held behind C; once-only overdue episodes and healthy/fault/early-return paths.
- S-U: exact existing Basic/Location/Operator operation, frame and counter
  fingerprints, including the existing callback acceptance of legacy events.
- V: timing accepts C=3321 using F=3322, while actual Pairing still rejects
  ACK_COMPLETION_FUTURE using its unchanged E=3320.
- W-X: actual production System provider OFF; existing L4/L4-B suites unchanged.

The B3B runner retains all reason/ordering/format tests. Its old actual-handoff
case now expects the deliberately corrected observer acceptance and unchanged
Pairing rejection. Its dropping-L4-ring case injects C beyond the live clock so
it still tests real exclusions rather than expecting the repaired defect.
All preceding runners must pass. Existing functional fingerprints remain
2935099012226779302 (10-ms callback profile) and 14467966543546394411 (30-ms).

## Files and scope

Production/interface changes:

- `include/RidBlePublicationTiming.h`: required observer clock, fresh exit read,
  F and saved-E diagnostic metadata; validation inequalities unchanged.
- `include/RidBleBroadcaster.h`: clock contract and fresh summary API.
- `include/Esp32RidBleTransport.h` / `src/Esp32RidBleTransport.cpp`: live ESP clock
  read; enqueue/dequeue callbacks and timestamps remain unchanged.
- `src/RidBleBroadcaster.cpp`: only observer recording and exit clock inputs.
- `include/RidBleTimingExclusionReport.h`: bounded F/fc output fields.
- `src/main.cpp`: timing-only summary calls; other timestamp consumers untouched.

Test/documentation changes:

- New `tests/ble_coherent_timing_tests.cpp` and Python runner, and this document.
- `tests/ble_publication_timing_tests.cpp` and
  `tests/ble_timing_exclusion_tests.cpp` use the fresh summary API.
- `tests/system_ble_scheduler_tests.cpp`, `tests/system_pairing_tests.cpp`,
  `tests/system_preparation_tests.cpp` and `tests/ble_legacy_tests.cpp` supply
  explicit fake-transport clocks; no production Pairing/preparation logic changes.
- `tests/README.md` documents the new runner. `docs/ble_publication_timing.md`
  and `docs/ble_timing_exclusion_diagnostics.md` link to the current clock
  behavior while retaining their historical verification records.

## Recorded host verification

All 22 host runners passed: this runner and all 21 existing runners. The final
focused suite completed 12,282 assertions with no failures:

| Exclusion printing | L4 | Assertions | Parsed MAVLink frames |
|---|---|---:|---:|
| OFF | OFF | 3062 | 754 |
| ON | OFF | 3079 | 754 |
| OFF | ON | 3062 | 754 |
| ON | ON | 3079 | 754 |

All four configurations retain both exact existing functional fingerprints.
The old publication timing runner retains its 5669/5682 passing assertions;
the exclusion runner passes all four configurations, including bounded output
with full-width counters and real exclusions while L4 records are dropped.
Location reliability, L4/L4-B, Pairing, provider, scheduler, all encoders,
Takeoff and UTC evidence runners pass. Area Radius retains its six previously
documented Core C reference differences. No new failure is waived. The final
legacy-BLE rerun passes 93,032 assertions after explicit synthetic-clock setup.

Focused results are saved in `.pio/host-ble-coherent-timing-tests/results.txt`;
the full run's per-runner logs and summary are under its `regression/` folder.
These are ignored artifacts. No host compiler warnings were reported.

PlatformIO `pio run -j 2` completed SUCCESS in 46.25 seconds with unchanged
configuration: STRICT preparation, independent System TX OFF, L4 diagnostics
OFF and exclusion printing ON.

- RAM: 53,516 / 327,680 bytes (16.3%), +16 bytes versus the matching B3B build.
- Flash: 1,136,069 / 1,310,720 bytes (86.7%), +292 bytes versus B3B.
- No upload or new hardware/RF test was performed.

Diff/status and task-start SHA256 inspection identify exactly 16 modified files
and the three new test/runner/report files listed above. All other captured
files are unchanged, including the existing L4 test sources and protected
production code/configuration. Observer poll/snapshot/exclude algorithm bodies,
transport enqueue/dequeue/callback bodies and their original timestamps remain
byte-identical. `git diff --check` reports only the pre-existing trailing space
on main's System diagnostic guard, retained from the task-start snapshot.

## Hardware follow-up and limitations

Keep STRICT preparation, System TX OFF and L4 OFF. After firmware is installed
separately, capture at least 60-120 seconds at 115200 baud with old timing lines,
both exclusion prefixes, controller status and Pairing ACK diagnostics. Check
that stale-E patterns no longer increase observer exclusions/reset counts,
System remains zero, and all real failures retain reason and E/P/F operands.
Compare actual receive intervals separately on Android. No upload is performed
by the host runners or this verification task.

This is not a general application-clock correction. Pairing/System ACK checks
intentionally still use the saved application tick and can still reject C>E.
Existing controller diagnostics and dwell arithmetic also still use the saved
tick: `uint32_t(nowMs-completedMs)` can wrap, and the existing dwell comparison
can request STOP immediately for C>E. Those separate existing paths are outside
this task and are preserved, rather than silently corrected with the observer.

The observer measures accepted-and-processed controller STARTED events, not RF
reception or physical GNSS age. Genuine invalid/missing timing still excludes
interval coverage. Snapshot age is relative to the last processed timed start;
an unprocessed queued callback is not incorporated yet. Full/unseen clock wraps
remain unknowable; the existing half-range assumption applies. Output/runtime
effects and the corrected hardware exclusion statistics still need device
verification. UTC quality remains UNVERIFIED and BUR0030 remains OPEN.
