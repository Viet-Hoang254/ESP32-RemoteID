# Fix 9B-2B3: BLE publication timing instrumentation

Current observer evaluation uses the fresh clock implemented by
[B3C](ble_coherent_publication_timing.md). The saved-loop-time flow and build
results below describe the original B3 implementation, retained for provenance.

This change observes main-loop handling of successful BLE STARTED completions.
It does not change scheduling, dwell/interval, deadlines, callback acceptance,
message counters, packets, Location L1-L4, UTC quarantine or System permission.
STRICT preparation / System TX OFF remain configured. UTC quality remains
UNVERIFIED and BUR0030 remains OPEN.

## Verified normative references

The primary local reference is `local_reference/ASTMF3411-22a.pdf`; the document
is image-based. Relevant pages were visually inspected, not inferred from
OpenDroneID. Extracted reference images are ignored build artifacts only.

- Section 5.4.4.1, printed/PDF page 9: BUR0010 dynamic refresh and BUR0020 static
  refresh requirements. Table 21, page 34, maps these IDs to that section.
- Annex A3, Table A3.1, page 42: BcMinUasLocRefreshRate = 1 second and
  BcMinStaticRefreshRate = 3 seconds. BUR0030 data age is a different requirement.
- Section 5.4.5.7, page 14: Location/Vector is dynamic.
- Sections 5.4.5.5 (page 13), 5.4.5.18 and 5.4.5.20 (page 17): Basic ID,
  System and Operator ID are static.

The observer uses the broadcaster's existing 1000/3000-ms constants, without
changing them. Exactly at the limit is within budget; greater than the limit
is a completed miss or current overdue condition. STARTED timing is a controller
proxy, not RF reception evidence or a proof of ASTM transmission compliance.

## Observation, identity and exclusions

`RidBleBroadcaster::update()` records immediately after its existing
`++successfulUpdates`, in the accepted STARTED branch. Incorrect event/state,
failed status and operation timeout paths never reach that point. Invalid or
revoked System starts also never reach it. The immutable `currentType`, packet
and active start request bind the sample to the selected message.

The transport timestamps GAP completions using `esp_timer_get_time()/1000`,
truncated to UInt32, on the same monotonic time domain used by the main loop.
The observer uses the original `event.completedMs` only. CONFIGURE/START request
times are identity/ordering evidence, never replacements for a completion time.

Each actual START request receives a separate diagnostic UInt64 sequence. Its
frozen metadata retains the existing BLE Location selection when available,
System pairing handle when applicable, planned message type and Basic/Operator
availability bits. This diagnostic sequence never controls transmission. If it
exhausts, timing evidence becomes unavailable; scheduling remains unchanged.

`startedCount` counts accepted callbacks with verifiable timing. The observer
excludes unavailable completion/request evidence, completion preceding its
request, completion later than the supplied evaluation tick, and repeated/older
diagnostic request IDs. Known request IDs are tracked even for excluded events,
so a later duplicate cannot turn an untimed operation into a new publication.

Legacy Basic/Location/Operator callback acceptance is deliberately unchanged.
An accepted callback without usable timing can therefore increment the existing
`successfulUpdates` or L4 count while incrementing `excludedTiming` instead of
the new timed count. No loop-time fallback is used. Intervals are not bridged
across an accepted-but-unmeasured operation: doing so could fabricate a gap or
miss. Historical last valid time/min/max remain available, while current age
and overdue become UNKNOWN until the next valid baseline.

Location packets whose data are unknown still count if their STARTED is accepted
with valid timing. This instrument does not impose a new data-eligibility gate.
The short record separately indicates an already-revoked selection.

Out-of-state duplicates remain existing transport faults. Old completion times
replayed in a later STARTING window fail the observer's request-time check.
However, GAP events carry no operation cookie. A pathological duplicate given
a plausible new timestamp during a later STARTING state cannot be proved stale
by this diagnostic alone. No acknowledgement semantics or transport API changed.

## Independent statistics and ongoing overdue detection

`RidBlePublicationTiming<COUNT>` is fixed-size, allocation-free and independent
of the optional L4 trace ring. `publicationStats(type, now)` returns a read-only
snapshot containing all requested fields, explicit availability flags, exclusion
count and ongoing-episode count. No metric feeds a scheduler decision.

The first timed STARTED establishes a timestamp, including legitimate tick zero,
without creating a sample or zero minimum. Subsequent known intervals update
last/min/max, interval count and completed `deadlineExceededCount`.

An observer-only scope guard polls after every update path, including faults and
early returns. Polling after completion processing avoids inventing an overdue
episode from an already queued, timely callback. If the latest known publication
becomes older than its limit, `overdueEpisodeCount` increments once. Repeated
loops do not increment it again. A new timed publication ends that episode.
Completed misses and ongoing episodes are separate and may both describe one
long interval; they must not be added as distinct RF violations.

Snapshots compute current age without requiring a new callback. A message with
no timed publication, especially System OFF, is not overdue. Since/callback gaps
use unsigned modular subtraction with explicit validity; intervals up to
INT32_MAX ms are unambiguous. A larger time difference is reported unavailable
and cannot turn fresh after wrap. Call the update loop regularly (less than
half a UInt32 cycle between calls); multiple unseen clock wraps are unknowable.

## Short Location intervals

The old `[RID LOCATION L4 GAP] ackGap_ms` is the latest same-type callback
timestamp difference. It is not the five-second reporting interval or an
average. Its aggregate counters already survive dropped trace lines.

A genuine 50-ms interval is reproducible without changing the scheduler:
with both static IDs unavailable, Location is followed directly by Location.
A real MAVLink/selected-event test starts a nearly expired first packet at
4165 ms, based on a GPI originally received at 3200 ms. Fresh GPI data arrive at
4195 ms, before the retained packet expires and requests STOP at 4200 ms with
LOCATION_REVOKED / SELECTED_EXPIRED. The live source remains fresh throughout;
the next distinct selection starts at 4215 ms. The same-type gap is 50 ms and
the configured dwell is still 250 ms. This is a host reproduction of an existing
path, not an explanation proven for the supplied device observation.

Current device configuration contains valid development Basic and Operator IDs.
With a normal intervening static publication held for its 250-ms dwell and
coherent callback timestamps, a 50-ms Location-to-Location gap is not the normal
four-message rotation. Location priority alone requires the previous Location
to be at least 750 ms old. The supplied aggregate line does not reveal IDs,
selection history, STOP cause or callback attribution, so the device cause
remains unconfirmed. No attribution defect was established from that line.

For same-type measured intervals shorter than the existing dwell, one fixed
last-example record retains both diagnostic request IDs, actual Location
selection IDs, both original completion timestamps, previous STOP request/cause,
planned types, ID availability and current revoked flag. A cumulative count
survives replacement; intermediate short examples are intentionally coalesced.
This threshold is diagnostic only, not an ASTM minimum or rejection policy.

## Output and hardware collection

`RID_BLE_TIMING_DIAGNOSTIC=1` enables printing by default. Set it to 0 to suppress
only printing; timing collection is independent of this flag and L4. The current
project's `RID_LOCATION_L4_DIAGNOSTIC=1` is preserved.

Four `[RID BLE TIMING]` lines are printed in the existing five-second summary
path, one per type, including last/min/max gaps, completed misses, current age,
ongoing status/episodes and excluded timing count. Unavailable values are NA;
unverifiable ongoing status is UNKNOWN. System OFF has this invariant output:

```text
[RID BLE TIMING] msg=SYSTEM started=0 samples=0 lastStarted_ms=NA lastGap_ms=NA minGap_ms=NA maxGap_ms=NA overDeadline=0 overdue=NO sinceLast_ms=NA overdueEpisodes=0 excludedTiming=0
```

`[RID BLE TIMING SHORT]` prints at most the most recent new short example once
per summary. `previous_stop` distinguishes DWELL, EARLY_LOCATION,
LOCATION_REVOKED, SYSTEM_REVOKED and FAULT. `stop_detail` is the existing
Location/System rejection enum value; `ids` bit 0 means Basic available and bit
1 means Operator available. Request IDs differ from actual Location selection
IDs. No formatting/printing runs in a GAP callback.

With this firmware running, open Serial Monitor at 115200 and capture at least
60 seconds including the four timing lines, any SHORT line, existing BLE init,
RID AGE and L4 diagnostics. Confirm System remains zero and its authorization
remains OFF; compare interval ranges with the known Fake-GAP results. For another
50-ms gap retain both selections, timestamps, STOP reason, plans and ID masks;
the aggregate L4 line alone is insufficient. If L4 reports drops, the new timing
counters should continue normally. Capture `excludedTiming` as well as gap data.

Use the existing Android scanner/receiver to independently capture the same
advertiser's Basic, Location and Operator receive intervals; default firmware
must show no System 0x42. Do not equate phone receive gaps with controller gaps
without considering scan loss and interference. Serial output can perturb loop
latency and UART load; evaluate this on hardware. The new instrumentation does
not resolve callback latency, UTC quality, GNSS sample age or BUR0030.

A callback may complete after the main loop sampled its `nowMs`. The observer
conservatively excludes such future-relative-to-evaluation timing and reports
it, without changing legacy callback handling. This is an explicit completeness
limit; no missing event is silently replaced with a guessed time.

## Recorded verification and files

All 20 host runners passed: the new timing runner plus all 19 preceding suites.
The final focused timing rerun strengthened the short-gap case to use the real
MAVLink parser, freshness updates, pairing and selected-event guard. It passed
5669 assertions with L4 OFF and 5682 with L4 ON, each parsing 2146 MAVLink frames.
The pre-B2 functional fingerprints remain 2935099012226779302 (10 ms) and
14467966543546394411 (30 ms). The existing L4/L4-B controls, System provider,
pairing/scheduler, Location reliability/overflow, encoders, takeoff and UTC tests
remain passing. No new failure is waived. Area Radius retains its previously
documented six Core C reference differences.

`pio run -j 2` passed in 402.47 seconds with the current project configuration:
L4 diagnostic ON, timing print ON, STRICT preparation and System TX OFF.

- RAM: 74,564 / 327,680 bytes (22.8%).
- Flash: 1,168,793 / 1,310,720 bytes (89.2%).
- Host fixed observer storage: 664 bytes; there is no heap allocation.
- No firmware upload or Git write was performed.

Created:

- `include/RidBlePublicationTiming.h`
- `tests/ble_publication_timing_tests.cpp`
- `tests/run_ble_publication_timing_tests.py`
- `docs/ble_publication_timing.md`

Modified:

- `include/RidBleBroadcaster.h`: observer storage and read-only statistics API.
- `src/RidBleBroadcaster.cpp`: completion/request/STOP observations and an
  end-of-update timing poll; no original statement was changed or removed.
- `src/main.cpp`: five-second bounded summary/short-example printing, with
  no original statement changed or removed.
- `tests/system_ble_scheduler_tests.cpp`: reuse existing fixtures through a
  separately named entry point, preserving its standalone regression behavior.
- `tests/README.md`: new runner documentation.

Task-start hashes confirm every other source and `platformio.ini` is unchanged,
including current L4=1, System defaults, transport, all freshness, Location and
System authorization/pairing implementations. `git diff --check` still reports
the existing whitespace on main's System diagnostic guard, now at line 58 due
to inserted lines. That original whitespace was preserved.
