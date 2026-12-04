#include "RidTakeoffSnapshot.h"

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

namespace
{
unsigned assertions = 0, failures = 0;
#define CHECK(condition) do { ++assertions; if (!(condition)) { ++failures; \
    std::printf("FAIL line %d: %s\n", __LINE__, #condition); } } while (0)

DroneStateV1 ground(double latitude = -35.3, double longitude = 149.1)
{
    DroneStateV1 s;
    s.operationalStatus = RidOperationalStatus::GROUND;
    s.operationalStatusValid = true;
    s.positionValid = true;
    s.latitudeDeg = latitude;
    s.longitudeDeg = longitude;
    s.geodeticAltitudeValid = true;
    s.geodeticAltitudeM = 587.0f;
    s.positionUpdatedMs = 80;
    s.geodeticAltitudeUpdatedMs = 70;
    s.statusUpdatedMs = 90;
    return s;
}

DroneStateV1 airborne()
{
    auto s = ground(50, 60);
    s.operationalStatus = RidOperationalStatus::AIRBORNE;
    s.geodeticAltitudeM = 2000;
    s.positionUpdatedMs = s.geodeticAltitudeUpdatedMs = s.statusUpdatedMs = 200;
    return s;
}

RidTakeoffTimingValidity verifiedTiming()
{
    RidTakeoffTimingValidity timing;
    timing.positionUpdatedMsValid = true;
    timing.geodeticAltitudeUpdatedMsValid = true;
    return timing;
}

void updateVerified(RidTakeoffSnapshot& tracker, const DroneStateV1& source, uint32_t nowMs)
{
    tracker.update(source, nowMs, verifiedTiming());
}

void sameRecord(const RidTakeoffPosition& actual, const RidTakeoffPosition& expected)
{
    CHECK(actual.positionValid == expected.positionValid);
    CHECK(actual.latitudeDeg == expected.latitudeDeg);
    CHECK(actual.longitudeDeg == expected.longitudeDeg);
    CHECK(actual.altitudeValid == expected.altitudeValid);
    CHECK(actual.altitudeHAEM == expected.altitudeHAEM ||
          (std::isnan(actual.altitudeHAEM) && std::isnan(expected.altitudeHAEM)));
    CHECK(actual.recordedMs == expected.recordedMs);
    CHECK(actual.positionTimingValid == expected.positionTimingValid);
    CHECK(actual.positionUpdatedMs == expected.positionUpdatedMs);
    CHECK(actual.altitudeUpdatedMs == expected.altitudeUpdatedMs);
    CHECK(actual.altitudeTimingValid == expected.altitudeTimingValid);
    CHECK(actual.statusUpdatedMs == expected.statusUpdatedMs);
}

void noTakeoff(const RidTakeoffSnapshot& tracker)
{
    CHECK(!tracker.isLocked());
    CHECK(!tracker.takeoffPosition().positionValid);
    CHECK(!tracker.takeoffPosition().altitudeValid);
    CHECK(std::isnan(tracker.takeoffPosition().altitudeHAEM));
}

void initialAndGroundUpdates()
{
    RidTakeoffSnapshot tracker;
    CHECK(tracker.state() == RidTakeoffSnapshotState::EMPTY);
    CHECK(!tracker.hasGroundCandidate());
    CHECK(!tracker.groundCandidate().positionValid);
    noTakeoff(tracker);
    updateVerified(tracker, ground(), 100);
    CHECK(tracker.state() == RidTakeoffSnapshotState::GROUND_CANDIDATE);
    CHECK(tracker.hasGroundCandidate());
    CHECK(tracker.groundCandidate().positionValid);
    CHECK(tracker.groundCandidate().latitudeDeg == -35.3);
    CHECK(tracker.groundCandidate().longitudeDeg == 149.1);
    CHECK(tracker.groundCandidate().altitudeValid && tracker.groundCandidate().altitudeHAEM == 587);
    CHECK(tracker.groundCandidate().recordedMs == 100);
    CHECK(tracker.groundCandidate().positionUpdatedMs == 80);
    CHECK(tracker.groundCandidate().altitudeUpdatedMs == 70);
    CHECK(tracker.groundCandidate().statusUpdatedMs == 90);
    noTakeoff(tracker); // Candidate must never be exposed as confirmed takeoff.
    auto next = ground(10, 20);
    next.geodeticAltitudeM = -25;
    next.geodeticAltitudeUpdatedMs = 170;
    next.positionUpdatedMs = 180;
    updateVerified(tracker, next, 200);
    CHECK(tracker.groundCandidate().latitudeDeg == 10 && tracker.groundCandidate().longitudeDeg == 20);
    CHECK(tracker.groundCandidate().altitudeHAEM == -25 && tracker.groundCandidate().altitudeValid);
    CHECK(tracker.groundCandidate().recordedMs == 200 && tracker.groundCandidate().positionUpdatedMs == 180);
    // Input lifetime/mutation cannot change the owned candidate.
    next.latitudeDeg = 99;
    next.geodeticAltitudeM = 999;
    CHECK(tracker.groundCandidate().latitudeDeg == 10 && tracker.groundCandidate().altitudeHAEM == -25);
    noTakeoff(tracker);
    std::puts("PASS initial state, confirmed-ground updates, record ownership and candidate/locked separation");
}

void unknownAndInvalidStatus()
{
    for (auto status : {RidOperationalStatus::UNDECLARED, RidOperationalStatus::EMERGENCY,
                        static_cast<RidOperationalStatus>(255)})
    {
        auto unknown = ground(40, 50);
        unknown.operationalStatus = status;
        RidTakeoffSnapshot empty;
        updateVerified(empty, unknown, 200);
        CHECK(!empty.hasGroundCandidate());
        CHECK(empty.state() == RidTakeoffSnapshotState::EMPTY);
        noTakeoff(empty);
        RidTakeoffSnapshot pending;
        updateVerified(pending, ground(), 100);
        const auto expected = pending.groundCandidate();
        updateVerified(pending, unknown, 200);
        sameRecord(pending.groundCandidate(), expected);
        noTakeoff(pending);
        updateVerified(pending, airborne(), 300);
        CHECK(pending.isLocked());
        sameRecord(pending.takeoffPosition(), expected);
    }
    for (auto status : {RidOperationalStatus::GROUND, RidOperationalStatus::AIRBORNE,
                        RidOperationalStatus::UNDECLARED, RidOperationalStatus::EMERGENCY})
    {
        auto invalid = ground(60, 70);
        invalid.operationalStatus = status;
        invalid.operationalStatusValid = false;
        RidTakeoffSnapshot empty;
        updateVerified(empty, invalid, 200);
        CHECK(!empty.hasGroundCandidate());
        noTakeoff(empty);
        RidTakeoffSnapshot pending;
        updateVerified(pending, ground(), 100);
        const auto expected = pending.groundCandidate();
        updateVerified(pending, invalid, 200);
        sameRecord(pending.groundCandidate(), expected);
        noTakeoff(pending);
    }
    std::puts("PASS UNKNOWN/invalid/emergency status cannot authorize ground updates or an inferred lock");
}

void airborneNeverFallsBack()
{
    RidTakeoffSnapshot empty;
    auto air = airborne();
    for (unsigned i = 0; i < 5; ++i)
    {
        air.latitudeDeg += 1;
        air.geodeticAltitudeM += 100;
        updateVerified(empty, air, 200 + i);
        CHECK(empty.state() == RidTakeoffSnapshotState::EMPTY);
        CHECK(!empty.hasGroundCandidate());
        noTakeoff(empty);
    }
    RidTakeoffSnapshot tracker;
    updateVerified(tracker, ground(), 100);
    const auto expected = tracker.groundCandidate();
    updateVerified(tracker, airborne(), 200);
    CHECK(tracker.state() == RidTakeoffSnapshotState::LOCKED);
    CHECK(tracker.isLocked() && tracker.hasGroundCandidate());
    sameRecord(tracker.takeoffPosition(), expected);
    sameRecord(tracker.groundCandidate(), expected);
    for (auto status : {RidOperationalStatus::AIRBORNE, RidOperationalStatus::GROUND,
                        RidOperationalStatus::UNDECLARED, RidOperationalStatus::EMERGENCY})
    {
        air.operationalStatus = status;
        updateVerified(tracker, air, 300);
        CHECK(tracker.isLocked()); // Position-only updates cannot end a flight.
        sameRecord(tracker.takeoffPosition(), expected);
        sameRecord(tracker.groundCandidate(), expected);
    }
    // Lock uses the preceding ground sample even if the airborne GPS is absent.
    RidTakeoffSnapshot lostGps;
    updateVerified(lostGps, ground(), 100);
    air = airborne();
    air.positionValid = false;
    air.latitudeDeg = std::numeric_limits<double>::quiet_NaN();
    air.geodeticAltitudeM = 9999;
    updateVerified(lostGps, air, 200);
    CHECK(lostGps.isLocked());
    sameRecord(lostGps.takeoffPosition(), expected);
    std::puts("PASS no airborne fallback, prior-ground-only lock, immutable lock and no position-only reset");
}

void coordinateValidation()
{
    const double inf = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double invalid[][2] = {
        {91, 0}, {-91, 0}, {0, 181}, {0, -181},
        {std::nextafter(90.0, inf), 0}, {std::nextafter(-90.0, -inf), 0},
        {0, std::nextafter(180.0, inf)}, {0, std::nextafter(-180.0, -inf)},
        {nan, 0}, {0, nan}, {inf, 0}, {-inf, 0}, {0, inf}, {0, -inf},
        {std::numeric_limits<double>::max(), 0}, {0, std::numeric_limits<double>::lowest()}
    };
    for (const auto& coords : invalid)
    {
        RidTakeoffSnapshot empty;
        updateVerified(empty, ground(coords[0], coords[1]), 100);
        CHECK(!empty.hasGroundCandidate());
        updateVerified(empty, airborne(), 200);
        noTakeoff(empty);
        RidTakeoffSnapshot pending;
        updateVerified(pending, ground(), 100);
        const auto expected = pending.groundCandidate();
        updateVerified(pending, ground(coords[0], coords[1]), 200);
        sameRecord(pending.groundCandidate(), expected); // Reject the update, retain prior candidate.
    }
    auto invalidFlag = ground();
    invalidFlag.positionValid = false;
    RidTakeoffSnapshot tracker;
    updateVerified(tracker, invalidFlag, 100);
    CHECK(!tracker.hasGroundCandidate());
    noTakeoff(tracker);
    const double boundaries[][2] = {{-90, -180}, {90, 180}, {0, 0}};
    for (const auto& coords : boundaries)
    {
        RidTakeoffSnapshot boundary;
        updateVerified(boundary, ground(coords[0], coords[1]), 100);
        CHECK(boundary.hasGroundCandidate() && boundary.groundCandidate().positionValid);
        CHECK(boundary.groundCandidate().latitudeDeg == coords[0] && boundary.groundCandidate().longitudeDeg == coords[1]);
    }
    std::puts("PASS coordinate validity flag, inclusive geographic bounds, NaN/Infinity and rejected-update isolation");
}

void altitudeValidityIsIndependent()
{
    auto missing = ground();
    missing.geodeticAltitudeValid = false;
    missing.geodeticAltitudeM = 12345; // Invalid numeric storage must not be copied.
    missing.pressureAltitudeValid = missing.heightValid = true;
    missing.pressureAltitudeM = 600;
    missing.heightM = 10;
    RidTakeoffSnapshot tracker;
    updateVerified(tracker, missing, 100);
    CHECK(tracker.hasGroundCandidate() && tracker.groundCandidate().positionValid);
    CHECK(!tracker.groundCandidate().altitudeValid && std::isnan(tracker.groundCandidate().altitudeHAEM));
    CHECK(tracker.groundCandidate().altitudeUpdatedMs == 0);
    updateVerified(tracker, airborne(), 200); // Current valid HAE must not fill missing ground HAE.
    CHECK(tracker.isLocked() && tracker.takeoffPosition().positionValid);
    CHECK(!tracker.takeoffPosition().altitudeValid && std::isnan(tracker.takeoffPosition().altitudeHAEM));

    RidTakeoffSnapshot replace;
    updateVerified(replace, ground(), 100);
    missing.latitudeDeg = 20;
    missing.positionUpdatedMs = 180;
    updateVerified(replace, missing, 200);
    CHECK(replace.groundCandidate().latitudeDeg == 20);
    CHECK(!replace.groundCandidate().altitudeValid && std::isnan(replace.groundCandidate().altitudeHAEM));
    updateVerified(replace, airborne(), 300);
    CHECK(!replace.takeoffPosition().altitudeValid && std::isnan(replace.takeoffPosition().altitudeHAEM));
    for (float value : {std::numeric_limits<float>::quiet_NaN(),
                       std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity()})
    {
        auto s = ground();
        s.geodeticAltitudeM = value;
        RidTakeoffSnapshot badAltitude;
        updateVerified(badAltitude, s, 100);
        CHECK(badAltitude.groundCandidate().positionValid);
        CHECK(!badAltitude.groundCandidate().altitudeValid && std::isnan(badAltitude.groundCandidate().altitudeHAEM));
        updateVerified(badAltitude, airborne(), 200);
        CHECK(badAltitude.takeoffPosition().positionValid && !badAltitude.takeoffPosition().altitudeValid);
    }
    auto zero = ground();
    zero.geodeticAltitudeM = 0;
    zero.positionUpdatedMs = zero.geodeticAltitudeUpdatedMs = zero.statusUpdatedMs = 0;
    RidTakeoffSnapshot seaLevel;
    updateVerified(seaLevel, zero, 0);
    updateVerified(seaLevel, airborne(), 1);
    CHECK(seaLevel.isLocked() && seaLevel.takeoffPosition().altitudeValid);
    CHECK(seaLevel.takeoffPosition().altitudeHAEM == 0);
    CHECK(seaLevel.takeoffPosition().recordedMs == 0 && seaLevel.takeoffPosition().positionUpdatedMs == 0);
    std::puts("PASS independently unavailable HAE, no height/pressure/airborne substitution, nonfinite altitude and real zero HAE");
}

DroneStateV1 timedGround(uint32_t positionMs, uint32_t altitudeMs)
{
    auto s = ground();
    s.positionUpdatedMs = positionMs;
    s.geodeticAltitudeUpdatedMs = altitudeMs;
    return s;
}

void positionFreshnessAndTimingEvidence()
{
    CHECK(RidTakeoffFreshnessConfig().positionMaxAgeMs == 1000);
    CHECK(RidTakeoffFreshnessConfig().altitudeMaxAgeMs == 1000);
    for (uint32_t age : {0U, 999U, 1000U, 1001U})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(2000 - age, 2000), 2000);
        CHECK(tracker.hasGroundCandidate() == (age < 1000));
        CHECK(tracker.groundCandidate().positionValid == (age < 1000));
        noTakeoff(tracker);
    }
    auto s = timedGround(0, 0);
    s.locationTimestampValid = true;
    s.locationTimestampUtcUs = UINT64_C(1700000000000000);
    s.timeUpdatedMs = 0;
    RidTakeoffSnapshot missing;
    missing.update(s, 0); // Timestamp zero without explicit evidence is missing.
    CHECK(!missing.hasGroundCandidate());
    noTakeoff(missing);
    auto timing = verifiedTiming();
    timing.positionUpdatedMsValid = false;
    s.positionUpdatedMs = 100;
    missing.update(s, 110, timing); // A nonzero recent timestamp is not proof either.
    CHECK(!missing.hasGroundCandidate());
    for (uint32_t future : {101U, 1000U, UINT32_C(0x80000064)})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(future, 100), 100);
        CHECK(!tracker.hasGroundCandidate());
    }
    RidTakeoffSnapshot futureAcrossWrap;
    updateVerified(futureAcrossWrap, timedGround(5, 5), UINT32_MAX - 5);
    CHECK(!futureAcrossWrap.hasGroundCandidate());

    RidTakeoffSnapshot repeated;
    const auto original = timedGround(80, 70);
    updateVerified(repeated, original, 100);
    auto sameTime = original;
    sameTime.latitudeDeg = 20;
    sameTime.geodeticAltitudeM = 999;
    updateVerified(repeated, sameTime, 500);
    CHECK(repeated.groundCandidate().latitudeDeg == original.latitudeDeg);
    CHECK(repeated.groundCandidate().altitudeHAEM == original.geodeticAltitudeM);
    CHECK(repeated.groundCandidate().recordedMs == 100 && repeated.groundCandidate().positionUpdatedMs == 80);
    updateVerified(repeated, original, 1079); // Original position age = 999.
    CHECK(repeated.hasGroundCandidate());
    CHECK(repeated.groundCandidate().recordedMs == 100 && repeated.groundCandidate().positionUpdatedMs == 80);
    updateVerified(repeated, original, 1080); // Same source cannot renew the timer.
    CHECK(!repeated.hasGroundCandidate() && repeated.state() == RidTakeoffSnapshotState::EMPTY);
    updateVerified(repeated, airborne(), 1081);
    noTakeoff(repeated);

    RidTakeoffSnapshot reordered;
    updateVerified(reordered, timedGround(200, 200), 200);
    const auto saved = reordered.groundCandidate();
    updateVerified(reordered, timedGround(150, 150), 210);
    sameRecord(reordered.groundCandidate(), saved);
    std::puts("PASS position age 999/1000 boundary, missing/untrusted/future timing, no timestamp renewal and reordered samples");
}

void lockingUsesOriginalTimes()
{
    for (uint32_t lockMs : {1099U, 1100U, 1101U})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(100, 100), 100);
        const auto expected = tracker.groundCandidate();
        auto air = airborne();
        air.positionUpdatedMs = air.geodeticAltitudeUpdatedMs = lockMs;
        updateVerified(tracker, air, lockMs);
        if (lockMs == 1099)
        {
            CHECK(tracker.isLocked());
            sameRecord(tracker.takeoffPosition(), expected);
            updateVerified(tracker, air, 1000000); // Historical lock does not expire or overwrite.
            CHECK(tracker.isLocked());
            sameRecord(tracker.takeoffPosition(), expected);
        }
        else
        {
            CHECK(tracker.state() == RidTakeoffSnapshotState::EMPTY);
            CHECK(!tracker.hasGroundCandidate());
            noTakeoff(tracker); // Fresh airborne data cannot replace the expired candidate.
        }
    }
    for (bool unknownStatus : {false, true})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(100, 100), 100);
        auto unconfirmed = timedGround(900, 900);
        unconfirmed.operationalStatus = unknownStatus ? RidOperationalStatus::UNDECLARED : RidOperationalStatus::GROUND;
        unconfirmed.operationalStatusValid = unknownStatus;
        updateVerified(tracker, unconfirmed, 900);
        CHECK(tracker.groundCandidate().positionUpdatedMs == 100);
        CHECK(tracker.groundCandidate().recordedMs == 100);
        updateVerified(tracker, unconfirmed, 1100);
        CHECK(!tracker.hasGroundCandidate());
        updateVerified(tracker, airborne(), 1101);
        noTakeoff(tracker);
    }
    std::puts("PASS lock-time original age checks, stale/no-candidate refusal, UNKNOWN cannot keep samples alive, immutable historical lock");
}

void independentAltitudeFreshness()
{
    for (uint32_t altitudeAge : {0U, 999U, 1000U, 1001U})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(2000, 2000 - altitudeAge), 2000);
        CHECK(tracker.hasGroundCandidate() && tracker.groundCandidate().positionValid);
        CHECK(tracker.groundCandidate().altitudeValid == (altitudeAge < 1000));
        auto air = airborne();
        air.geodeticAltitudeUpdatedMs = 2000;
        updateVerified(tracker, air, 2000);
        CHECK(tracker.isLocked() && tracker.takeoffPosition().positionValid);
        CHECK(tracker.takeoffPosition().altitudeValid == (altitudeAge < 1000));
        if (altitudeAge >= 1000) CHECK(std::isnan(tracker.takeoffPosition().altitudeHAEM));
        else CHECK(tracker.takeoffPosition().altitudeHAEM == 587);
    }
    for (bool futureTimestamp : {false, true})
    {
        RidTakeoffSnapshot tracker;
        auto timing = verifiedTiming();
        timing.geodeticAltitudeUpdatedMsValid = futureTimestamp;
        tracker.update(timedGround(100, futureTimestamp ? 101 : 100), 100, timing);
        CHECK(tracker.hasGroundCandidate() && !tracker.groundCandidate().altitudeValid);
        CHECK(!tracker.groundCandidate().altitudeTimingValid);
        updateVerified(tracker, airborne(), 150);
        CHECK(tracker.takeoffPosition().positionValid && !tracker.takeoffPosition().altitudeValid);
        CHECK(std::isnan(tracker.takeoffPosition().altitudeHAEM));
    }
    for (uint32_t lockMs : {2499U, 2500U})
    {
        RidTakeoffSnapshot tracker;
        updateVerified(tracker, timedGround(2000, 1500), 2000);
        CHECK(tracker.groundCandidate().altitudeValid);
        updateVerified(tracker, airborne(), lockMs);
        CHECK(tracker.isLocked() && tracker.takeoffPosition().positionValid);
        CHECK(tracker.takeoffPosition().altitudeValid == (lockMs == 2499));
        if (lockMs == 2500) CHECK(std::isnan(tracker.takeoffPosition().altitudeHAEM));
    }
    RidTakeoffFreshnessConfig config;
    config.altitudeMaxAgeMs = 100;
    RidTakeoffSnapshot replacement(config);
    updateVerified(replacement, timedGround(100, 100), 100);
    CHECK(replacement.groundCandidate().altitudeValid);
    auto next = timedGround(200, 100);
    next.latitudeDeg = 10;
    updateVerified(replacement, next, 200);
    CHECK(replacement.groundCandidate().positionValid && replacement.groundCandidate().latitudeDeg == 10);
    CHECK(!replacement.groundCandidate().altitudeValid && std::isnan(replacement.groundCandidate().altitudeHAEM));
    updateVerified(replacement, airborne(), 210);
    CHECK(replacement.takeoffPosition().positionValid && !replacement.takeoffPosition().altitudeValid);

    RidTakeoffSnapshot asynchronous;
    updateVerified(asynchronous, timedGround(100, 100), 100);
    auto altitudeOnly = timedGround(100, 150);
    altitudeOnly.geodeticAltitudeM = 777;
    updateVerified(asynchronous, altitudeOnly, 150);
    CHECK(asynchronous.groundCandidate().recordedMs == 100 && asynchronous.groundCandidate().positionUpdatedMs == 100);
    CHECK(asynchronous.groundCandidate().altitudeValid && asynchronous.groundCandidate().altitudeUpdatedMs == 150);
    updateVerified(asynchronous, airborne(), 175);
    CHECK(asynchronous.takeoffPosition().altitudeHAEM == 777 && asynchronous.takeoffPosition().altitudeUpdatedMs == 150);
    std::puts("PASS independent HAE timing/lock-time expiry, missing/future timing, no inherited stale altitude and asynchronous ground HAE");
}

void zeroWraparoundAndConfiguration()
{
    RidTakeoffSnapshot zero;
    updateVerified(zero, timedGround(0, 0), 0);
    CHECK(zero.hasGroundCandidate() && zero.groundCandidate().positionTimingValid);
    CHECK(zero.groundCandidate().altitudeTimingValid);
    updateVerified(zero, airborne(), 999);
    CHECK(zero.isLocked());
    CHECK(zero.takeoffPosition().positionUpdatedMs == 0 && zero.takeoffPosition().altitudeUpdatedMs == 0);
    for (uint32_t nowMs : {498U, 499U})
    {
        RidTakeoffSnapshot tracker;
        const uint32_t sampleMs = UINT32_MAX - 500;
        updateVerified(tracker, timedGround(sampleMs, sampleMs), sampleMs);
        CHECK(tracker.hasGroundCandidate());
        updateVerified(tracker, airborne(), nowMs);
        CHECK(tracker.isLocked() == (nowMs == 498)); // Wrapped ages 999 / 1000.
        if (nowMs == 498) CHECK(tracker.takeoffPosition().positionUpdatedMs == sampleMs);
        else noTakeoff(tracker);
    }
    RidTakeoffSnapshot wrappedAltitude;
    updateVerified(wrappedAltitude, timedGround(0, UINT32_MAX - 500), 0);
    CHECK(wrappedAltitude.groundCandidate().altitudeValid);
    updateVerified(wrappedAltitude, airborne(), 499);
    CHECK(wrappedAltitude.isLocked() && !wrappedAltitude.takeoffPosition().altitudeValid);

    RidTakeoffFreshnessConfig custom;
    custom.positionMaxAgeMs = 250;
    custom.altitudeMaxAgeMs = 50;
    for (uint32_t nowMs : {249U, 250U})
    {
        RidTakeoffSnapshot tracker(custom);
        updateVerified(tracker, timedGround(0, 0), 0);
        updateVerified(tracker, airborne(), nowMs);
        CHECK(tracker.isLocked() == (nowMs == 249));
        CHECK(!tracker.takeoffPosition().altitudeValid);
    }
    for (uint32_t badLimit : {0U, UINT32_C(0x80000000), UINT32_MAX})
    {
        RidTakeoffFreshnessConfig invalid;
        invalid.positionMaxAgeMs = badLimit;
        RidTakeoffSnapshot tracker(invalid);
        updateVerified(tracker, timedGround(0, 0), 0);
        CHECK(!tracker.hasGroundCandidate());
        invalid.positionMaxAgeMs = 1000;
        invalid.altitudeMaxAgeMs = badLimit;
        RidTakeoffSnapshot badAltitudeLimit(invalid);
        updateVerified(badAltitudeLimit, timedGround(0, 0), 0);
        CHECK(badAltitudeLimit.hasGroundCandidate() && !badAltitudeLimit.groundCandidate().altitudeValid);
    }
    std::puts("PASS explicitly valid tick zero, uint32 wrap boundaries, independent configurable limits and invalid policy rejection");
}

RidTakeoffLifecycleInput lifecycle(uint32_t nowMs, RidOperationalStatus status = RidOperationalStatus::GROUND,
                                 bool armed = false)
{
    RidTakeoffLifecycleInput input;
    input.operationalStatus = status;
    input.operationalStatusValid = input.armedValid = true;
    input.armed = armed;
    input.operationalStatusUpdatedMs = input.armedUpdatedMs = input.nowMs = nowMs;
    input.operationalStatusTimingValid = input.armedTimingValid = true;
    return input;
}

RidTakeoffPosition firstFlight(RidTakeoffSnapshot& tracker, uint32_t lockMs = 200, bool confirmAirborne = true)
{
    const uint32_t groundMs = lockMs - 100;
    updateVerified(tracker, timedGround(groundMs, groundMs), groundMs);
    updateVerified(tracker, airborne(), lockMs);
    CHECK(tracker.isLocked());
    if (confirmAirborne)
        tracker.updateLifecycle(lifecycle(lockMs, RidOperationalStatus::AIRBORNE, true));
    return tracker.takeoffPosition();
}

void clearedAfterCompletion(const RidTakeoffSnapshot& tracker)
{
    CHECK(tracker.state() == RidTakeoffSnapshotState::EMPTY);
    CHECK(!tracker.hasGroundCandidate() && !tracker.isResetPending());
    noTakeoff(tracker);
    const RidTakeoffPosition empty;
    sameRecord(tracker.groundCandidate(), empty);
    sameRecord(tracker.takeoffPosition(), empty);
}

void completionBoundariesAndFlightOwnership()
{
    CHECK(RidTakeoffFreshnessConfig().operationalStatusMaxAgeMs == 3000);
    CHECK(RidTakeoffFreshnessConfig().armedStateMaxAgeMs == 3000);
    CHECK(RidTakeoffFreshnessConfig().completionConfirmationMs == 2000);
    for (uint32_t duration : {1999U, 2000U, 2001U})
    {
        RidTakeoffSnapshot tracker;
        const auto original = firstFlight(tracker);
        tracker.updateLifecycle(lifecycle(300));
        CHECK(tracker.isLocked() && tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), original);
        tracker.updateLifecycle(lifecycle(1300));
        tracker.updateLifecycle(lifecycle(300 + duration));
        if (duration < 2000)
        {
            CHECK(tracker.isLocked());
            sameRecord(tracker.takeoffPosition(), original);
            sameRecord(tracker.groundCandidate(), original);
        }
        else clearedAfterCompletion(tracker);
    }

    RidTakeoffSnapshot noAirborneEvidence;
    noAirborneEvidence.updateLifecycle(lifecycle(100, RidOperationalStatus::AIRBORNE, true));
    const auto original = firstFlight(noAirborneEvidence, 200, false);
    // Pre-lock AIRBORNE, future AIRBORNE, untrusted AIRBORNE and stale AIRBORNE
    // must not authorize completion of this lifecycle.
    auto air = lifecycle(200, RidOperationalStatus::AIRBORNE, true);
    air.operationalStatusUpdatedMs = 199;
    noAirborneEvidence.updateLifecycle(air);
    air.operationalStatusUpdatedMs = 201;
    noAirborneEvidence.updateLifecycle(air);
    air.operationalStatusUpdatedMs = 200;
    air.operationalStatusTimingValid = false;
    noAirborneEvidence.updateLifecycle(air);
    for (uint32_t nowMs : {300U, 1300U, 2300U})
        noAirborneEvidence.updateLifecycle(lifecycle(nowMs));
    air = lifecycle(3200, RidOperationalStatus::AIRBORNE, true);
    air.operationalStatusUpdatedMs = 200; // Age exactly 3000 ms.
    noAirborneEvidence.updateLifecycle(air);
    for (uint32_t nowMs : {3300U, 4300U, 5300U})
        noAirborneEvidence.updateLifecycle(lifecycle(nowMs));
    CHECK(noAirborneEvidence.isLocked() && !noAirborneEvidence.isResetPending());
    sameRecord(noAirborneEvidence.takeoffPosition(), original);
    noAirborneEvidence.updateLifecycle(lifecycle(5400, RidOperationalStatus::AIRBORNE, true));
    // A fresh-looking old disarmed timestamp still predates current flight
    // evidence. It cannot be used to begin completion confirmation.
    auto oldDisarmed = lifecycle(5500);
    oldDisarmed.armedUpdatedMs = 5399;
    noAirborneEvidence.updateLifecycle(oldDisarmed);
    CHECK(!noAirborneEvidence.isResetPending());
    for (uint32_t nowMs : {5600U, 6600U, 7600U})
        noAirborneEvidence.updateLifecycle(lifecycle(nowMs));
    clearedAfterCompletion(noAirborneEvidence);

    RidTakeoffSnapshot delayedFirstPair;
    firstFlight(delayedFirstPair);
    auto delayed = lifecycle(500);
    delayed.operationalStatusUpdatedMs = delayed.armedUpdatedMs = 300;
    delayedFirstPair.updateLifecycle(delayed);
    delayedFirstPair.updateLifecycle(lifecycle(1500));
    delayedFirstPair.updateLifecycle(lifecycle(2300));
    CHECK(delayedFirstPair.isLocked()); // Start at observation time, not an older sample time.
    delayedFirstPair.updateLifecycle(lifecycle(2500));
    clearedAfterCompletion(delayedFirstPair);
    std::puts("PASS completion period 1999/2000/2001 boundaries, full record clearing and post-lock AIRBORNE ownership");
}

void interruptedCompletionAndInFlightPreservation()
{
    for (unsigned fault = 0; fault < 17; ++fault)
    {
        RidTakeoffSnapshot tracker;
        const auto original = firstFlight(tracker);
        tracker.updateLifecycle(lifecycle(300));
        CHECK(tracker.isResetPending());
        auto input = lifecycle((fault == 8 || fault == 9) ? 3300 : 1300);
        switch (fault)
        {
            case 0: input.operationalStatus = RidOperationalStatus::AIRBORNE; input.armed = true; break;
            case 1: input.armed = true; break; // GROUNDED but ARMED.
            case 2: input.operationalStatus = RidOperationalStatus::AIRBORNE; break; // DISARMED in air.
            case 3: input.operationalStatus = RidOperationalStatus::UNDECLARED; break;
            case 4: input.operationalStatusValid = false; break;
            case 5: input.armedValid = false; break;
            case 6: input.operationalStatusTimingValid = false; break;
            case 7: input.armedTimingValid = false; break;
            case 8: input.operationalStatusUpdatedMs = input.nowMs - 3000; break;
            case 9: input.armedUpdatedMs = input.nowMs - 3000; break;
            case 10: input.operationalStatusUpdatedMs = input.nowMs + 1; break;
            case 11: input.armedUpdatedMs = input.nowMs + 1; break;
            case 12: input.operationalStatus = RidOperationalStatus::EMERGENCY; break;
            case 13: input.operationalStatus = static_cast<RidOperationalStatus>(255); break;
            case 14: input = RidTakeoffLifecycleInput(); input.nowMs = 1300; break;
            case 15: input.armedUpdatedMs = 200; break; // Before landing evidence.
            case 16: input.operationalStatusUpdatedMs = 200; break;
        }
        tracker.updateLifecycle(input);
        CHECK(tracker.isLocked() && !tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), original);
        sameRecord(tracker.groundCandidate(), original);
        // The entire confirmation period must restart after the interruption.
        const uint32_t restartMs = input.nowMs + 1;
        tracker.updateLifecycle(lifecycle(restartMs));
        tracker.updateLifecycle(lifecycle(restartMs + 1000));
        tracker.updateLifecycle(lifecycle(restartMs + 1999));
        CHECK(tracker.isLocked());
        sameRecord(tracker.takeoffPosition(), original);
        tracker.updateLifecycle(lifecycle(restartMs + 2000));
        clearedAfterCompletion(tracker);
    }

    RidTakeoffSnapshot landing;
    const auto original = firstFlight(landing);
    auto descending = airborne();
    descending.verticalSpeedValid = descending.heightValid = true;
    descending.verticalSpeedMps = -3;
    descending.heightM = 0; // Neither low height nor descent is flight completion.
    // The real adapter maps MAV_LANDED_STATE_LANDING to AIRBORNE. This tracker
    // has no LAND-mode field, and position telemetry has no reset authority.
    for (uint32_t nowMs : {1000U, 2000U, 3000U, 10000U})
    {
        updateVerified(landing, descending, nowMs);
        landing.updateLifecycle(lifecycle(nowMs, RidOperationalStatus::AIRBORNE, true));
        CHECK(landing.isLocked() && !landing.isResetPending());
        sameRecord(landing.takeoffPosition(), original);
    }

    for (unsigned contradiction = 0; contradiction < 3; ++contradiction)
    {
        RidTakeoffSnapshot tracker;
        const auto expected = firstFlight(tracker);
        tracker.updateLifecycle(lifecycle(300));
        auto positionInput = timedGround(1300, 1300);
        if (contradiction == 0) positionInput.operationalStatus = RidOperationalStatus::AIRBORNE;
        if (contradiction == 1) positionInput.operationalStatus = RidOperationalStatus::UNDECLARED;
        if (contradiction == 2) positionInput.operationalStatusValid = false;
        updateVerified(tracker, positionInput, 1300);
        CHECK(tracker.isLocked() && !tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), expected);
        tracker.updateLifecycle(lifecycle(1400));
        tracker.updateLifecycle(lifecycle(2400));
        CHECK(tracker.isLocked());
        tracker.updateLifecycle(lifecycle(3400));
        clearedAfterCompletion(tracker);
    }
    std::puts("PASS landing/descent/low height preserve lock; contradictory, invalid, missing, stale or future status interrupts reset");
}

void repeatedEvidenceAndTelemetryGaps()
{
    for (unsigned heldSource = 0; heldSource < 3; ++heldSource)
    {
        RidTakeoffSnapshot tracker;
        const auto original = firstFlight(tracker);
        tracker.updateLifecycle(lifecycle(300));
        for (uint32_t nowMs : {1300U, 2299U, 2300U})
        {
            auto repeated = lifecycle(nowMs);
            if (heldSource != 1) repeated.operationalStatusUpdatedMs = 300;
            if (heldSource != 2) repeated.armedUpdatedMs = 300;
            tracker.updateLifecycle(repeated);
            CHECK(tracker.isLocked()); // Both sources must corroborate the whole period.
            sameRecord(tracker.takeoffPosition(), original);
        }
        tracker.updateLifecycle(lifecycle(2301));
        clearedAfterCompletion(tracker);
        tracker.updateLifecycle(lifecycle(2302));
        tracker.updateLifecycle(lifecycle(5000));
        clearedAfterCompletion(tracker); // Repeated evidence cannot create a new candidate.
    }
    RidTakeoffSnapshot cached;
    const auto original = firstFlight(cached);
    auto repeated = lifecycle(300);
    cached.updateLifecycle(repeated);
    repeated.nowMs = 3300;
    cached.updateLifecycle(repeated); // Cached pair expires exactly at its receive timeout.
    CHECK(cached.isLocked() && !cached.isResetPending());
    sameRecord(cached.takeoffPosition(), original);

    for (bool statusGap : {false, true})
    {
        RidTakeoffSnapshot tracker;
        const auto expected = firstFlight(tracker);
        tracker.updateLifecycle(lifecycle(300));
        auto partial = lifecycle(1300);
        // Only one source was refreshed; its peer must expire independently.
        if (statusGap) partial.operationalStatusUpdatedMs = 300;
        else partial.armedUpdatedMs = 300;
        tracker.updateLifecycle(partial);
        tracker.updateLifecycle(lifecycle(3300)); // New fresh pair cannot hide the intervening gap.
        CHECK(tracker.isLocked() && tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), expected);
        tracker.updateLifecycle(lifecycle(4300));
        tracker.updateLifecycle(lifecycle(5299));
        CHECK(tracker.isLocked());
        tracker.updateLifecycle(lifecycle(5300));
        clearedAfterCompletion(tracker);
    }

    RidTakeoffSnapshot reordered;
    const auto expected = firstFlight(reordered);
    reordered.updateLifecycle(lifecycle(300));
    reordered.updateLifecycle(lifecycle(1300));
    auto delayed = lifecycle(1400);
    delayed.operationalStatusUpdatedMs = 1200;
    reordered.updateLifecycle(delayed);
    CHECK(reordered.isLocked() && !reordered.isResetPending());
    sameRecord(reordered.takeoffPosition(), expected);
    reordered.updateLifecycle(lifecycle(1500));
    reordered.updateLifecycle(lifecycle(2500));
    CHECK(reordered.isLocked());
    reordered.updateLifecycle(lifecycle(3500));
    clearedAfterCompletion(reordered);
    std::puts("PASS cached/single-source samples cannot complete confirmation; independent telemetry gaps and reordered evidence restart it");
}

void consecutiveFlights()
{
    for (bool sameCoordinates : {false, true})
    for (unsigned altitudeCase = 0; altitudeCase < 3; ++altitudeCase)
    {
        RidTakeoffSnapshot tracker;
        const auto original = firstFlight(tracker);
        for (uint32_t nowMs : {300U, 1300U, 2300U})
            tracker.updateLifecycle(lifecycle(nowMs));
        clearedAfterCompletion(tracker);
        // Both a just-prior sample and a same-tick sample could still be
        // receive-fresh. Neither is new post-completion position evidence.
        for (uint32_t sampleMs : {2299U, 2300U})
        {
            updateVerified(tracker, timedGround(sampleMs, sampleMs), 2300);
            CHECK(!tracker.hasGroundCandidate());
            noTakeoff(tracker);
        }
        updateVerified(tracker, airborne(), 2350);
        noTakeoff(tracker); // No new ground sample, no second-flight lock.
        auto next = timedGround(2400, altitudeCase == 2 ? 2299 : 2400);
        next.latitudeDeg = sameCoordinates ? original.latitudeDeg : 10;
        next.longitudeDeg = sameCoordinates ? original.longitudeDeg : 20;
        next.geodeticAltitudeM = 123;
        next.geodeticAltitudeValid = altitudeCase != 1;
        tracker.update(next, 2400); // Missing position timing still fails closed after reset.
        CHECK(!tracker.hasGroundCandidate());
        updateVerified(tracker, next, 2400);
        CHECK(tracker.state() == RidTakeoffSnapshotState::GROUND_CANDIDATE);
        CHECK(tracker.groundCandidate().positionUpdatedMs == 2400);
        CHECK(tracker.groundCandidate().altitudeValid == (altitudeCase == 0));
        noTakeoff(tracker);
        updateVerified(tracker, airborne(), 2500);
        CHECK(tracker.isLocked());
        CHECK(tracker.takeoffPosition().latitudeDeg == next.latitudeDeg);
        CHECK(tracker.takeoffPosition().longitudeDeg == next.longitudeDeg);
        CHECK(tracker.takeoffPosition().positionUpdatedMs == 2400);
        CHECK(tracker.takeoffPosition().recordedMs == 2400);
        CHECK(tracker.takeoffPosition().altitudeValid == (altitudeCase == 0));
        if (altitudeCase == 0)
        {
            CHECK(tracker.takeoffPosition().altitudeHAEM == 123);
            CHECK(tracker.takeoffPosition().altitudeUpdatedMs == 2400);
        }
        else
        {
            CHECK(std::isnan(tracker.takeoffPosition().altitudeHAEM));
            CHECK(!tracker.takeoffPosition().altitudeTimingValid);
            CHECK(tracker.takeoffPosition().altitudeUpdatedMs == 0);
        }
        const auto second = tracker.takeoffPosition();
        // Completion observations from the first lifecycle cannot end the next
        // lock, even while those numeric timestamps are still receive-fresh.
        auto replayed = lifecycle(2500);
        replayed.operationalStatusUpdatedMs = replayed.armedUpdatedMs = 2300;
        tracker.updateLifecycle(replayed);
        CHECK(!tracker.isResetPending());
        tracker.updateLifecycle(lifecycle(2500, RidOperationalStatus::AIRBORNE, true));
        tracker.updateLifecycle(replayed);
        CHECK(!tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), second);
        for (uint32_t nowMs : {2600U, 3600U, 4600U})
            tracker.updateLifecycle(lifecycle(nowMs));
        clearedAfterCompletion(tracker);
    }
    std::puts("PASS consecutive flights at same/different coordinates, post-reset sample barrier, no HAE/time leakage and lifecycle replay rejection");
}

void lifecycleTimingAndConfiguration()
{
    RidTakeoffFreshnessConfig config;
    config.operationalStatusMaxAgeMs = 100;
    config.armedStateMaxAgeMs = 150;
    config.completionConfirmationMs = 200;
    for (unsigned source = 0; source < 2; ++source)
    for (bool expired : {false, true})
    {
        RidTakeoffSnapshot tracker(config);
        firstFlight(tracker);
        auto input = lifecycle(400);
        if (source == 0) input.operationalStatusUpdatedMs = 400 - (expired ? 100 : 99);
        else input.armedUpdatedMs = 400 - (expired ? 150 : 149);
        tracker.updateLifecycle(input);
        CHECK(tracker.isResetPending() == !expired);
        CHECK(tracker.isLocked());
    }
    RidTakeoffSnapshot shortPolicy(config);
    firstFlight(shortPolicy);
    for (uint32_t nowMs : {300U, 350U, 400U, 450U, 499U})
    {
        shortPolicy.updateLifecycle(lifecycle(nowMs));
        CHECK(shortPolicy.isLocked());
    }
    shortPolicy.updateLifecycle(lifecycle(500));
    clearedAfterCompletion(shortPolicy);

    for (uint32_t invalid : {0U, UINT32_C(0x80000000), UINT32_MAX})
    for (unsigned field = 0; field < 3; ++field)
    {
        RidTakeoffFreshnessConfig invalidPolicy;
        if (field == 0) invalidPolicy.operationalStatusMaxAgeMs = invalid;
        if (field == 1) invalidPolicy.armedStateMaxAgeMs = invalid;
        if (field == 2) invalidPolicy.completionConfirmationMs = invalid;
        RidTakeoffSnapshot tracker(invalidPolicy);
        const auto expected = firstFlight(tracker);
        for (uint32_t nowMs : {300U, 1300U, 2300U, 3300U, 4300U})
            tracker.updateLifecycle(lifecycle(nowMs));
        CHECK(tracker.isLocked() && !tracker.isResetPending());
        sameRecord(tracker.takeoffPosition(), expected);
    }

    for (uint32_t endMs : {1499U, 0U})
    {
        const uint32_t startMs = endMs - 2000;
        RidTakeoffSnapshot tracker;
        firstFlight(tracker, startMs - 100);
        tracker.updateLifecycle(lifecycle(startMs));
        tracker.updateLifecycle(lifecycle(startMs + 1000));
        tracker.updateLifecycle(lifecycle(endMs - 1));
        CHECK(tracker.isLocked());
        tracker.updateLifecycle(lifecycle(endMs));
        clearedAfterCompletion(tracker);
        updateVerified(tracker, timedGround(endMs - 1, endMs - 1), endMs);
        CHECK(!tracker.hasGroundCandidate());
        updateVerified(tracker, timedGround(endMs, endMs), endMs);
        CHECK(!tracker.hasGroundCandidate());
        updateVerified(tracker, timedGround(endMs + 1, endMs + 1), endMs + 1);
        CHECK(tracker.hasGroundCandidate() && tracker.groundCandidate().altitudeValid);
        updateVerified(tracker, airborne(), endMs + 2);
        CHECK(tracker.isLocked());
        CHECK(tracker.takeoffPosition().positionUpdatedMs == endMs + 1);
    }
    RidTakeoffSnapshot zero;
    firstFlight(zero, 0); // Valid tick-zero AIRBORNE evidence is not a missing sentinel.
    for (uint32_t nowMs : {100U, 1100U, 2100U}) zero.updateLifecycle(lifecycle(nowMs));
    clearedAfterCompletion(zero);

    RidTakeoffSnapshot rebootInFlight;
    for (uint32_t nowMs : {0U, 100U, 2000U})
    {
        rebootInFlight.updateLifecycle(lifecycle(nowMs, RidOperationalStatus::AIRBORNE, true));
        updateVerified(rebootInFlight, airborne(), nowMs);
        clearedAfterCompletion(rebootInFlight);
    }
    for (uint32_t nowMs : {3000U, 4000U, 5000U})
        rebootInFlight.updateLifecycle(lifecycle(nowMs));
    clearedAfterCompletion(rebootInFlight);
    std::puts("PASS independent lifecycle timeout boundaries, configurable confirmation, invalid policy rejection, uint32 wrap/zero and airborne reboot safety");
}
} // namespace

int main()
{
    initialAndGroundUpdates();
    unknownAndInvalidStatus();
    airborneNeverFallsBack();
    coordinateValidation();
    altitudeValidityIsIndependent();
    positionFreshnessAndTimingEvidence();
    lockingUsesOriginalTimes();
    independentAltitudeFreshness();
    zeroWraparoundAndConfiguration();
    completionBoundariesAndFlightOwnership();
    interruptedCompletionAndInFlightPreservation();
    repeatedEvidenceAndTelemetryGaps();
    consecutiveFlights();
    lifecycleTimingAndConfiguration();
    std::printf("Takeoff snapshot: %u assertions, %u failures (host build has no Arduino/Serial dependency)\n", assertions, failures);
    return failures ? 1 : 0;
}
