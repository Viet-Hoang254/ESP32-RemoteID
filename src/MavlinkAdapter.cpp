#include "MavlinkAdapter.h"
#include <math.h>


namespace
{

// Experimental firmware receive-timeout policies, not ASTM requirements.
constexpr uint32_t HEARTBEAT_RX_TIMEOUT_MS = 3000;
constexpr uint32_t EXTENDED_STATE_RX_TIMEOUT_MS = 3000;

// Experimental receive-timeout policy for the measured 2 Hz GPI stream.
// NOT a complete ASTM data-age/compliance check.
constexpr uint32_t GPI_RX_TIMEOUT_MS = 1000;
constexpr uint32_t GPS_RAW_RX_TIMEOUT_MS = 1000;
constexpr uint32_t SCALED_PRESSURE_RX_TIMEOUT_MS = 1000;

// Provisional firmware synchronization holdover policy, not an ASTM requirement.
constexpr uint32_t SYSTEM_TIME_HOLDOVER_TIMEOUT_MS = 5000;
// Bound correspondence to one raw FC boot domain. This reuses the existing
// holdover horizon; it does not change any receive timeout or infer a rollover.
constexpr uint32_t LOCATION_BOOT_SEPARATION_MS = SYSTEM_TIME_HOLDOVER_TIMEOUT_MS;

// The existing Location path stores a signed UTC-minus-boot offset. Validate
// the complete MAVLink UTC value before narrowing; this is an arithmetic range,
// not evidence of UTC accuracy. Zero UTC retains the existing unavailable policy.
static_assert(static_cast<uint64_t>(UINT32_MAX) <= static_cast<uint64_t>(INT64_MAX) / UINT64_C(1000),
              "FC boot milliseconds must fit signed microseconds");

bool locationUtcOffset(uint64_t utcUs, uint32_t bootMs, int64_t& offsetUs)
{
    if (utcUs == 0 || utcUs > static_cast<uint64_t>(INT64_MAX)) return false;
    const int64_t utc = static_cast<int64_t>(utcUs);
    const int64_t bootUs = static_cast<int64_t>(bootMs) * INT64_C(1000);
    // Both operands are nonnegative and <= INT64_MAX, so their difference is
    // representable (in particular, a negative offset is not itself invalid).
    offsetUs = utc - bootUs;
    return true;
}

bool locationUtcSample(int64_t offsetUs, uint32_t bootMs, uint32_t anchorBootMs, uint64_t& utcUs)
{
    const uint32_t distance = bootMs >= anchorBootMs ? bootMs - anchorBootMs : anchorBootMs - bootMs;
    if (distance > LOCATION_BOOT_SEPARATION_MS) return false;
    const int64_t bootUs = static_cast<int64_t>(bootMs) * INT64_C(1000);
    // bootUs is nonnegative: addition cannot underflow. Check the upper bound
    // BEFORE adding, then retain the existing strictly positive Unix UTC range.
    if (offsetUs > INT64_MAX - bootUs) return false;
    const int64_t sampleUs = offsetUs + bootUs;
    if (sampleUs <= 0) return false;
    utcUs = static_cast<uint64_t>(sampleUs);
    return true;
}
} // namespace

// ======================================================
// Constructor
// ======================================================

MavlinkAdapter::MavlinkAdapter(DroneStateV1& state)
    : state(state)
{
}

RidUtcEvidenceInfo MavlinkAdapter::utcEvidence(uint32_t nowMs) const
{
    return utcEvidenceMonitor.snapshot(nowMs);
}

RidTakeoffTimingValidity MavlinkAdapter::takeoffTimingValidity() const
{
    RidTakeoffTimingValidity timing;
    // Every decoded GPI records positionUpdatedMs, including at tick zero.
    timing.positionUpdatedMsValid = globalPositionReceived;
    // Set only when an actual HAE field is accepted, never from MSL altitude.
    timing.geodeticAltitudeUpdatedMsValid = geodeticAltitudeTimingValid;
    return timing;
}

RidTakeoffLifecycleInput MavlinkAdapter::takeoffLifecycle(uint32_t nowMs) const
{
    RidTakeoffLifecycleInput input;
    input.nowMs = nowMs;
    const bool heartbeatFresh = heartbeatReceived &&
        static_cast<uint32_t>(nowMs - lastHeartbeatRxMs) < HEARTBEAT_RX_TIMEOUT_MS;
    const bool extendedFresh = extendedStateReceived &&
        static_cast<uint32_t>(nowMs - lastExtendedStateRxMs) < EXTENDED_STATE_RX_TIMEOUT_MS;

    input.armed = armed;
    input.armedValid = armedStateInitialized && heartbeatFresh;
    input.armedUpdatedMs = lastHeartbeatRxMs;
    input.armedTimingValid = armedStateInitialized && heartbeatReceived;

    input.operationalStatus = state.operationalStatus;
    const bool emergency = state.operationalStatus == RidOperationalStatus::EMERGENCY;
    input.operationalStatusValid = state.operationalStatusValid && heartbeatFresh &&
        (emergency || extendedFresh);
    // GROUND/AIRBORNE are established by EXTENDED_SYS_STATE, with HEARTBEAT
    // freshness required independently. Emergency originates from HEARTBEAT.
    input.operationalStatusUpdatedMs = emergency ? lastHeartbeatRxMs : lastExtendedStateRxMs;
    input.operationalStatusTimingValid = emergency ? heartbeatReceived : extendedStateReceived;
    return input;
}


// ======================================================
// Main MAVLink message dispatcher
// ======================================================

void MavlinkAdapter::handleMessage(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    if (!sourceSeen)
    {
        sourceSeen = true; sourceSystem = msg.sysid; sourceComponent = msg.compid;
    }
    else if (msg.sysid != sourceSystem || msg.compid != sourceComponent)
    {
        // Caller source selection is fixed. Do not merge a foreign FC's clock,
        // navigation or arming state into the selected FC's existing snapshot.
        gpiConflict = true;
        locationApplicabilityInput.latestReceivedMs = nowMs;
        locationApplicabilityInput.reception = RidGpiReception::SOURCE_MISMATCH;
        invalidateGpi();
        return;
    }
    switch (msg.msgid)
    {
        case MAVLINK_MSG_ID_HEARTBEAT:
            handleHeartbeat(msg, nowMs);
            break;

        case MAVLINK_MSG_ID_EXTENDED_SYS_STATE:
            handleExtendedSysState(msg, nowMs);
            break;

        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT:
            processGlobalPositionInt(msg, nowMs);
            break;

        case MAVLINK_MSG_ID_GPS_RAW_INT:
            handleGpsRawInt(msg, nowMs);
            break;

        case MAVLINK_MSG_ID_SCALED_PRESSURE:
            handleScaledPressure(msg, nowMs);
            break;

        case MAVLINK_MSG_ID_SYSTEM_TIME:
            handleSystemTime(msg, nowMs);
            break;

        default:
            // Message not used by Remote ID Location/Vector V1.
            break;
    }
}

void MavlinkAdapter::invalidateGpi()
{
    state.positionValid = false;
    state.horizontalSpeedValid = state.trackDirectionValid = state.verticalSpeedValid = false;
    state.heightValid = state.locationTimestampValid = state.timestampAccuracyValid = false;
    locationApplicabilityInput.eventUsable = false;
}

void MavlinkAdapter::requireClockRecovery(bool systemBoundaryObserved)
{
    if (!clockResetPending)
    {
        if (sourceGeneration == UINT64_MAX) eventIdsExhausted = true;
        else ++sourceGeneration;
        clockResetAnchorSeen = false;
    }
    clockResetPending = true;
    clockResetAnchorSeen = clockResetAnchorSeen || systemBoundaryObserved;
    invalidateGpi();
}

void MavlinkAdapter::refreshLocationUtcEvidence(uint32_t nowMs)
{
    const auto e = utcEvidenceMonitor.snapshot(nowMs);
    if (e.usableForClockConsistency) locationUtcEvidenceEstablished = true;
    // Reuse the observer's decisions and recovery policy, never a second UTC
    // delta algorithm. Initial OBSERVED evidence retains the existing startup
    // behavior; an established discontinuity or stale reference is latched.
    const bool revoked = e.clockDiscontinuityDetected || e.rebootSuspected ||
        e.rolloverConsistentWithObservations || e.state == RidUtcEvidenceState::STALE ||
        (locationUtcEvidenceEstablished && !e.usableForClockConsistency);
    if (revoked && !locationUtcQuarantined)
    {
        // UTC changes do not reset boot-domain age history. Reusing the FC
        // source generation here would let an old GPI erase known staleness.
        if (locationUtcGeneration == UINT64_MAX) eventIdsExhausted = true;
        else ++locationUtcGeneration;
        locationUtcQuarantined = true;
    }
    if (locationUtcQuarantined && !revoked && e.usableForClockConsistency)
        locationUtcQuarantined = false;
    if (locationUtcQuarantined)
    {
        timeSyncValid = false;
        state.locationTimestampValid = false;
        state.timestampAccuracyValid = false;
    }
    // Recovery does not set these flags true or retime any captured event.
    // Only a subsequent genuine GPI may consume a newly accepted UTC anchor.
}

void MavlinkAdapter::processGlobalPositionInt(const mavlink_message_t& msg, uint32_t nowMs)
{
    mavlink_global_position_int_t pos;
    mavlink_msg_global_position_int_decode(&msg, &pos);
    // Preserve the independent observer's raw latest-reception semantics.
    utcEvidenceMonitor.observePosition(pos.time_boot_ms, nowMs, true);
    refreshLocationUtcEvidence(nowMs);
    locationApplicabilityInput.latestReceivedMs = nowMs;
    // DroneState retains its documented last-transport-RX field. Eligibility,
    // immutable evidence and the takeoff bridge use the original RX separately.
    state.positionUpdatedMs = nowMs;
    const uint32_t bootSeparation = pos.time_boot_ms >= locationSyncAnchor.bootMs
        ? pos.time_boot_ms - locationSyncAnchor.bootMs : locationSyncAnchor.bootMs - pos.time_boot_ms;
    const bool sameBootDomain = locationSyncAnchor.available && bootSeparation <= LOCATION_BOOT_SEPARATION_MS;
    if (clockResetPending)
    {
        const auto e = utcEvidenceMonitor.snapshot(nowMs);
        const uint32_t sinceAnchor = static_cast<uint32_t>(nowMs - e.referenceReceivedMs);
        if (!clockResetAnchorSeen || !sameBootDomain || !timeSyncValid ||
            !e.usableForClockConsistency || sinceAnchor > INT32_MAX ||
            e.referenceBootMs != locationSyncAnchor.bootMs || e.referenceUtcUs != locationSyncAnchor.utcUs)
        {
            locationApplicabilityInput.reception = RidGpiReception::CLOCK_UNRESOLVED;
            invalidateGpi(); return;
        }
        if (gpiEventSeen && pos.time_boot_ms == originalGpi.time_boot_ms)
        {
            // A recovered anchor cannot recapture the retired event under a
            // new UTC/boot epoch. Wait for a genuinely different source event.
            locationApplicabilityInput.reception = RidGpiReception::CLOCK_UNRESOLVED;
            invalidateGpi(); return;
        }
        // Recovered observations establish a fresh raw counter domain, not
        // proof that the boundary was rollover rather than reboot. Old GPI
        // evidence cannot cross it or be backfilled from these new anchors.
        clockResetPending = false; clockResetAnchorSeen = false; gpiEventSeen = false;
    }
    if (gpiEventSeen && pos.time_boot_ms == originalGpi.time_boot_ms)
    {
        const bool same = pos.lat == originalGpi.lat && pos.lon == originalGpi.lon &&
            pos.alt == originalGpi.alt && pos.relative_alt == originalGpi.relative_alt &&
            pos.vx == originalGpi.vx && pos.vy == originalGpi.vy && pos.vz == originalGpi.vz &&
            pos.hdg == originalGpi.hdg;
        gpiConflict = gpiConflict || !same;
        locationApplicabilityInput.reception = gpiConflict ? RidGpiReception::CONFLICT : RidGpiReception::DUPLICATE;
        // Never run the mapper-input/height/UTC producer again for this event.
        // Expiry/conflict remains latched even if the original bytes return.
        if (gpiConflict) invalidateGpi();
        // Periodic updateFreshness still runs before advertising. No validity
        // flag is set true here, so an already expired event cannot recover.
        return;
    }
    if (timeSyncValid && locationSyncAnchor.available && bootSeparation > INT32_MAX)
    {
        // Diagnose a small forward modular step only to QUARANTINE it. Even
        // consistent pre-boundary anchors cannot distinguish a wrap from a
        // reboot near UINT32_MAX. Never use this unsigned value as a UTC delta.
        const uint32_t modularStep = static_cast<uint32_t>(pos.time_boot_ms - locationSyncAnchor.bootMs);
        if (pos.time_boot_ms < locationSyncAnchor.bootMs && modularStep <= LOCATION_BOOT_SEPARATION_MS)
            requireClockRecovery(false);
        else
        {
            gpiConflict = true;
            invalidateGpi();
        }
        locationApplicabilityInput.reception = RidGpiReception::CLOCK_UNRESOLVED;
        return;
    }
    if (gpiEventSeen && pos.time_boot_ms < originalGpi.time_boot_ms)
    {
        locationApplicabilityInput.reception = RidGpiReception::REORDERED;
        gpiConflict = true; invalidateGpi(); return;
    }
    if (eventIdsExhausted || observationSequence == UINT64_MAX)
    {
        eventIdsExhausted = true;
        locationApplicabilityInput.reception = RidGpiReception::ID_EXHAUSTED;
        invalidateGpi(); return;
    }
    handleGlobalPositionInt(msg, nowMs); // Existing units, height and UTC equation.
    originalGpi = pos; gpiEventSeen = true; gpiConflict = false; gpiExpired = false;
    RidLocationApplicabilityInput captured;
    captured.observed = true; captured.systemId = msg.sysid; captured.componentId = msg.compid;
    captured.bootMs = pos.time_boot_ms; captured.receivedMs = captured.latestReceivedMs = nowMs;
    captured.positionAccepted = state.positionValid; captured.utcValid = state.locationTimestampValid;
    captured.utcUs = state.locationTimestampUtcUs; captured.anchor = locationSyncAnchor;
    captured.anchor.valid = locationSyncAnchor.valid && timeSyncValid;
    captured.observation = ++observationSequence; captured.sourceGeneration = sourceGeneration;
    captured.reception = RidGpiReception::NEW_EVENT; captured.eventUsable = state.positionValid;
    locationApplicabilityInput = captured;
}


// ======================================================
// Message handlers
//
// These are intentionally empty for now.
// We will implement them one by one.
// ======================================================

void MavlinkAdapter::handleHeartbeat(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_heartbeat_t heartbeat;

    mavlink_msg_heartbeat_decode(
        &msg,
        &heartbeat
    );

    // Check continuity before recording this heartbeat's reception.
    const bool heartbeatReceptionGap =
        heartbeatReceived &&
        static_cast<uint32_t>(
            nowMs - lastHeartbeatRxMs
        ) >= HEARTBEAT_RX_TIMEOUT_MS;

    heartbeatReceived = true;
    lastHeartbeatRxMs = nowMs;
    state.statusUpdatedMs = nowMs;

   bool newArmedState =
    (heartbeat.base_mode &
     MAV_MODE_FLAG_SAFETY_ARMED) != 0;

fcEmergency =
    (heartbeat.system_status ==
     MAV_STATE_EMERGENCY);


// ==================================================
// First HEARTBEAT
//
// Synchronize current armed state only.
// Do NOT interpret it as an arm/disarm transition.
// ==================================================

if (!armedStateInitialized)
{
    armed = newArmedState;
    armedStateInitialized = true;

    takeoffReferencePending = false;
    takeoffReferenceValid = false;

    state.heightValid = false;

    updateOperationalStatus(nowMs);
    return;
}

    // Across a receive gap, synchronize the armed bit without inferring an
    // ARM/DISARM transition or scheduling a mid-flight reference capture.
    if (heartbeatReceptionGap)
    {
        takeoffReferencePending = false;

        if (armed != newArmedState || !newArmedState)
        {
            takeoffReferenceValid = false;
            state.heightValid = false;
        }

        armed = newArmedState;
    }


// ==================================================
// DISARMED -> ARMED
// ==================================================

if (!armed && newArmedState)
{
    takeoffReferencePending = true;
    takeoffReferenceValid = false;

    state.heightValid = false;
}


// ==================================================
// ARMED -> DISARMED
// ==================================================

if (armed && !newArmedState)
{
    takeoffReferencePending = false;
    takeoffReferenceValid = false;

    state.heightValid = false;
}


armed = newArmedState;

updateOperationalStatus(nowMs);
   
}


void MavlinkAdapter::handleExtendedSysState(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_extended_sys_state_t ext;

    mavlink_msg_extended_sys_state_decode(
        &msg,
        &ext
    );

    extendedStateReceived = true;
    lastExtendedStateRxMs = nowMs;
    state.statusUpdatedMs = nowMs;

    // Store source state.
    // Final Remote ID operational status is decided
    // by updateOperationalStatus().
    landedState = ext.landed_state;

    updateOperationalStatus(nowMs);
}


void MavlinkAdapter::updateOperationalStatus(
    uint32_t nowMs
)
{
    const bool heartbeatRxFresh =
        heartbeatReceived &&
        static_cast<uint32_t>(
            nowMs - lastHeartbeatRxMs
        ) < HEARTBEAT_RX_TIMEOUT_MS;

    const bool extendedStateRxFresh =
        extendedStateReceived &&
        static_cast<uint32_t>(
            nowMs - lastExtendedStateRxMs
        ) < EXTENDED_STATE_RX_TIMEOUT_MS;

    // --------------------------------------------------
    // Emergency reported by the flight controller
    // has priority over normal landed state.
    // --------------------------------------------------

    if (heartbeatRxFresh && fcEmergency)
    {
        state.operationalStatus =
            RidOperationalStatus::EMERGENCY;

        state.operationalStatusValid = true;
    }
    else if (heartbeatRxFresh && extendedStateRxFresh)
    {
        switch (landedState)
        {
            case MAV_LANDED_STATE_ON_GROUND:
                state.operationalStatus =
                    RidOperationalStatus::GROUND;

                state.operationalStatusValid = true;
                break;


            case MAV_LANDED_STATE_IN_AIR:

            case MAV_LANDED_STATE_TAKEOFF:

            case MAV_LANDED_STATE_LANDING:
                state.operationalStatus =
                    RidOperationalStatus::AIRBORNE;

                state.operationalStatusValid = true;
                break;


            case MAV_LANDED_STATE_UNDEFINED:

            default:
                state.operationalStatus =
                    RidOperationalStatus::UNDECLARED;

                state.operationalStatusValid = false;
                break;
        }
    }

    else
    {
        state.operationalStatus =
            RidOperationalStatus::UNDECLARED;

        state.operationalStatusValid = false;
    }
}

void MavlinkAdapter::handleGlobalPositionInt(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_global_position_int_t pos;

    mavlink_msg_global_position_int_decode(
        &msg,
        &pos
    );
    
    // A GPI message from the selected source has been received.
globalPositionReceived = true;
lastGlobalPositionRxMs = nowMs;
    // ==================================================
    // 1. Latitude / Longitude
    // MAVLink:
    //   lat, lon = degE7
    // DroneState:
    //   degree
    // ==================================================

    state.latitudeDeg =
        static_cast<double>(pos.lat) / 1e7;

    state.longitudeDeg =
        static_cast<double>(pos.lon) / 1e7;


    bool latitudeValid =
        state.latitudeDeg >= -90.0 &&
        state.latitudeDeg <= 90.0;

    bool longitudeValid =
        state.longitudeDeg >= -180.0 &&
        state.longitudeDeg <= 180.0;

    state.positionValid =
        latitudeValid && longitudeValid;

    state.positionUpdatedMs = nowMs;


    // ==================================================
    // 2. Horizontal velocity components
    //
    // MAVLink GLOBAL_POSITION_INT:
    //   vx = North velocity, cm/s
    //   vy = East velocity,  cm/s
    //
    // Convert to m/s
    // ==================================================

    float velocityNorthMps =
        static_cast<float>(pos.vx) * 0.01f;

    float velocityEastMps =
        static_cast<float>(pos.vy) * 0.01f;


    // ==================================================
    // 3. Horizontal Speed
    // ==================================================

    state.horizontalSpeedMps =
        sqrtf(
            velocityNorthMps * velocityNorthMps +
            velocityEastMps  * velocityEastMps
        );

    state.horizontalSpeedValid = true;


    // ==================================================
    // 4. Track Direction
    //
    // atan2(East, North)
    //
    // Result:
    //   0 deg   = North
    //   90 deg  = East
    //   180 deg = South
    //   270 deg = West
    // ==================================================

    constexpr float RAD_TO_DEG =
        57.29577951308232f;

    float trackDirection =
        atan2f(
            velocityEastMps,
            velocityNorthMps
        ) * RAD_TO_DEG;

    if (trackDirection < 0.0f)
    {
        trackDirection += 360.0f;
    }

    state.trackDirectionDeg =
        trackDirection;


    // Temporary mathematical validity rule:
    // if both horizontal components are exactly zero,
    // direction is undefined.
    //
    // Final low-speed validity threshold is still OPEN.
    state.trackDirectionValid =
        (pos.vx != 0 || pos.vy != 0);


    // ==================================================
    // 5. Vertical Speed
    //
    // MAVLink:
    //   vz positive = DOWN
    //
    // Remote ID semantic:
    //   positive = UP
    // ==================================================

    state.verticalSpeedMps =
        -(static_cast<float>(pos.vz) * 0.01f);

    state.verticalSpeedValid = true;


    // Position and motion came from this same message.
    state.motionUpdatedMs = nowMs;



    // ============================================
    // Height Above Takeoff  
    // ============================================

    float currentAltitudeMslM =
        static_cast<float>(pos.alt) / 1000.0f;

    if (takeoffReferencePending)
    {
        takeoffAltitudeMslM =
            currentAltitudeMslM;

        takeoffReferenceValid = true;
        takeoffReferencePending = false;
    }

    if (takeoffReferenceValid)
    {
        state.heightM =
            currentAltitudeMslM -
            takeoffAltitudeMslM;

        state.heightReference =
            RidHeightReference::ABOVE_TAKEOFF;

        state.heightValid = true;

        state.heightUpdatedMs = nowMs;
    }
    else
    {
        state.heightValid = false;
    }

    // ==================================================
// 7. Location Timestamp
//
// GLOBAL_POSITION_INT.time_boot_ms:
//   time of this position sample since FC boot
//
// Convert that sample time to UTC using SYSTEM_TIME.
// ==================================================

// A new event must not inherit a previous event's UTC on arithmetic failure.
// Zero is only an internal cleared value; the validity flag controls mapping.
state.locationTimestampValid = false;
state.locationTimestampUtcUs = 0;
uint64_t sampleUtcUs = 0;
if (timeSyncValid && locationUtcSample(unixMinusBootUs, pos.time_boot_ms, locationSyncAnchor.bootMs, sampleUtcUs))
{
    state.locationTimestampUtcUs = sampleUtcUs;
    state.locationTimestampValid = true;
    state.timeUpdatedMs = nowMs;
}

}



void MavlinkAdapter::handleGpsRawInt(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_gps_raw_int_t gps;

    mavlink_msg_gps_raw_int_decode(
        &msg,
        &gps
    );

    gpsRawReceived = true;
    lastGpsRawRxMs = nowMs;


    // ==================================================
    // Geodetic Altitude
    //
    // GPS_RAW_INT.alt_ellipsoid:
    //   altitude above WGS84 ellipsoid
    //   unit: mm
    //
    // DroneState:
    //   geodeticAltitudeM
    //   unit: m
    // ==================================================

    bool has3DFix =
        gps.fix_type >= GPS_FIX_TYPE_3D_FIX;


    // alt_ellipsoid is a MAVLink 2 extension field.
    //
    // GPS_RAW_INT minimum payload = original MAVLink 1 fields.
    // alt_ellipsoid occupies the first 4 extension bytes.
    //
    // Conservative V1 check:
    // only accept it when those extension bytes are present.
    bool altEllipsoidPresent =
        msg.len >=
        (MAVLINK_MSG_ID_GPS_RAW_INT_MIN_LEN + 4);


    if (has3DFix && altEllipsoidPresent)
    {
        state.geodeticAltitudeM =
            static_cast<float>(
                gps.alt_ellipsoid
            ) / 1000.0f;

        state.geodeticAltitudeValid = true;

        state.geodeticAltitudeUpdatedMs =
            nowMs;
        geodeticAltitudeTimingValid = true;
    }
    else
    {
        state.geodeticAltitudeValid = false;
        geodeticAltitudeTimingValid = false;
    }
    // ==================================================
// GPS Accuracy / Uncertainty
//
// GPS_RAW_INT:
//   h_acc   = horizontal position uncertainty, mm
//   v_acc   = vertical altitude uncertainty, mm
//   vel_acc = speed uncertainty, mm/s
//
// ArduPilot currently sends these as one-sigma
// standard deviation estimates.
// ==================================================


// --------------------------------------------------
// Horizontal Accuracy
// --------------------------------------------------

if (has3DFix && gps.h_acc > 0)
{
    state.horizontalAccuracyM =
        static_cast<float>(gps.h_acc) / 1000.0f;

    state.horizontalAccuracyValid = true;
}
else
{
    state.horizontalAccuracyValid = false;
}


// --------------------------------------------------
// Vertical Accuracy
// --------------------------------------------------

if (has3DFix && gps.v_acc > 0)
{
    state.verticalAccuracyM =
        static_cast<float>(gps.v_acc) / 1000.0f;

    state.verticalAccuracyValid = true;
}
else
{
    state.verticalAccuracyValid = false;
}


// --------------------------------------------------
// Speed Accuracy
// --------------------------------------------------

if (has3DFix && gps.vel_acc > 0)
{
    state.speedAccuracyMps =
        static_cast<float>(gps.vel_acc) / 1000.0f;

    state.speedAccuracyValid = true;
}
else
{
    state.speedAccuracyValid = false;
}


// Update accuracy freshness timestamp if at least
// one accuracy source is available.
if (state.horizontalAccuracyValid ||
    state.verticalAccuracyValid ||
    state.speedAccuracyValid)
{
    state.accuracyUpdatedMs = nowMs;
}
}


void MavlinkAdapter::handleScaledPressure(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_scaled_pressure_t pressure;

    mavlink_msg_scaled_pressure_decode(
        &msg,
        &pressure
    );
    

    scaledPressureReceived = true;
    lastScaledPressureRxMs = nowMs;

    // ==================================================
    // Pressure Altitude
    //
    // SCALED_PRESSURE.press_abs:
    //   absolute pressure, hPa
    //
    // ASTM / Remote ID pressure altitude:
    //   referenced to standard pressure 1013.25 hPa
    // ==================================================

    constexpr float STANDARD_PRESSURE_HPA = 1013.25f;

    if (isfinite(pressure.press_abs) &&
        pressure.press_abs > 0.0f)
    {
        float ratio =
            pressure.press_abs /
            STANDARD_PRESSURE_HPA;

        state.pressureAltitudeM =
            44330.0f *
            (1.0f - powf(ratio, 0.1903f));

        state.pressureAltitudeValid = true;

        state.pressureAltitudeUpdatedMs =
            nowMs;
    }
    else
    {
        state.pressureAltitudeValid = false;
    }
}


void MavlinkAdapter::handleSystemTime(
    const mavlink_message_t& msg,
    uint32_t nowMs
)
{
    mavlink_system_time_t sys;

    mavlink_msg_system_time_decode(
        &msg,
        &sys
    );

    // Observe the same selected-FC pair before deciding Location eligibility.
    utcEvidenceMonitor.observeSystemTime(sys.time_unix_usec, sys.time_boot_ms, nowMs, true);
    refreshLocationUtcEvidence(nowMs);

    const bool anchorBoundary = locationSyncAnchor.available &&
        (sys.time_boot_ms < locationSyncAnchor.bootMs ||
         static_cast<uint32_t>(sys.time_boot_ms - locationSyncAnchor.bootMs) > INT32_MAX);
    const uint32_t positionSeparation = sys.time_boot_ms >= originalGpi.time_boot_ms
        ? sys.time_boot_ms - originalGpi.time_boot_ms : originalGpi.time_boot_ms - sys.time_boot_ms;
    const bool firstAnchorBoundary = !locationSyncAnchor.available && gpiEventSeen && positionSeparation > INT32_MAX;
    if (anchorBoundary || firstAnchorBoundary)
    {
        // Applies even before the first GPI. A late pre-wrap anchor is also
        // ambiguous; the independent UTC observer must establish recovery.
        requireClockRecovery(true);
    }


    // ==================================================
    // Synchronize FC boot time with UTC
    //
    // SYSTEM_TIME:
    //   time_unix_usec = UTC Unix time [us]
    //   time_boot_ms   = time since FC boot [ms]
    // ==================================================

    int64_t offsetUs = 0;
    if (!locationUtcQuarantined && locationUtcOffset(sys.time_unix_usec, sys.time_boot_ms, offsetUs))
    {
        unixMinusBootUs = offsetUs;
        timeSyncValid = true;
        timeSyncUpdatedMs = nowMs;
    }
    else
    {
        timeSyncValid = false;
    }

    locationSyncAnchor.available = true;
    locationSyncAnchor.valid = timeSyncValid;
    locationSyncAnchor.systemId = msg.sysid;
    locationSyncAnchor.componentId = msg.compid;
    locationSyncAnchor.utcUs = sys.time_unix_usec;
    locationSyncAnchor.bootMs = sys.time_boot_ms;
    locationSyncAnchor.receivedMs = nowMs;

    state.timestampAccuracyS = 0.0f;
    state.timestampAccuracyValid = false;
}

void MavlinkAdapter::updateFreshness(uint32_t nowMs)
{
    utcEvidenceMonitor.update(nowMs);
    refreshLocationUtcEvidence(nowMs);

    // Re-evaluate both status sources even when no messages arrive.
    updateOperationalStatus(nowMs);

    // Expire UTC synchronization independently of telemetry receive freshness.
    if (!timeSyncValid ||
        static_cast<uint32_t>(
            nowMs - timeSyncUpdatedMs
        ) >= SYSTEM_TIME_HOLDOVER_TIMEOUT_MS)
    {
        timeSyncValid = false;
        state.locationTimestampValid = false;
        state.timestampAccuracyValid = false;
    }

    // ==================================================
    // GLOBAL_POSITION_INT
    // ==================================================

    if (globalPositionReceived && static_cast<uint32_t>(nowMs - lastGlobalPositionRxMs) >= GPI_RX_TIMEOUT_MS)
        gpiExpired = true;
    const bool gpiRxFresh = !gpiExpired && !gpiConflict && !clockResetPending &&
        globalPositionReceived &&
        static_cast<uint32_t>(
            nowMs - lastGlobalPositionRxMs
        ) < GPI_RX_TIMEOUT_MS;

    if (!gpiRxFresh)
    {
        invalidateGpi();
    }


    // ==================================================
    // GPS_RAW_INT
    // ==================================================

    const bool gpsRawFresh =
        gpsRawReceived &&
        static_cast<uint32_t>(
            nowMs - lastGpsRawRxMs
        ) < GPS_RAW_RX_TIMEOUT_MS;

    if (!gpsRawFresh)
    {
        state.geodeticAltitudeValid = false;

        state.horizontalAccuracyValid = false;
        state.verticalAccuracyValid = false;
        state.speedAccuracyValid = false;
    }

    // ==================================================
// SCALED_PRESSURE freshness
// ==================================================

const bool scaledPressureFresh =
    scaledPressureReceived &&
    static_cast<uint32_t>(
        nowMs - lastScaledPressureRxMs
    ) < SCALED_PRESSURE_RX_TIMEOUT_MS;

if (!scaledPressureFresh)
{
    state.pressureAltitudeValid = false;
}
}
