#pragma once

#include <stdint.h>
#include <ardupilotmega/mavlink.h>

#include "DroneState.h"
#include "RidTakeoffSnapshot.h"
#include "RidUtcEvidence.h"
#include "RidGpiApplicability.h"


class MavlinkAdapter
{
public:

    // Adapter receives MAVLink data and updates DroneState.
    explicit MavlinkAdapter(DroneStateV1& state);

    // Entry point for every successfully parsed MAVLink message.
    void handleMessage(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    // Periodic check, called even when no MAVLink message arrives.
// First implementation: GLOBAL_POSITION_INT receive timeout.
void updateFreshness(uint32_t nowMs);

    // Read-only takeoff inputs. Callers must feed this adapter only messages
    // from the selected FC (main.cpp already filters sysid/compid 1/1).
    // These timestamps describe local reception, not GNSS measurement age.
    RidTakeoffTimingValidity takeoffTimingValidity() const;
    RidTakeoffLifecycleInput takeoffLifecycle(uint32_t nowMs) const;

    // Read-only consistency evidence; Location consumes its revocation/recovery
    // decisions separately. Consistency does not establish external UTC accuracy.
    RidUtcEvidenceInfo utcEvidence(uint32_t nowMs) const;
    const RidLocationApplicabilityInput& locationApplicability() const { return locationApplicabilityInput; }
    // Current UTC revocation epoch, separate from the FC boot-domain generation.
    uint64_t locationClockGeneration() const { return locationUtcGeneration; }
    uint64_t locationSourceGeneration() const { return sourceGeneration; } // Read-only FC boot-domain epoch.
    bool locationUtcQuarantinedForDiagnostics() const { return locationUtcQuarantined; }

private:

    DroneStateV1& state;
    RidUtcEvidence utcEvidenceMonitor;
    RidLocationUtcAnchor locationSyncAnchor;
    RidLocationApplicabilityInput locationApplicabilityInput;
    // One selected FC per adapter lifetime, as required by the existing caller
    // contract. Foreign packets cannot switch clocks or refresh its old event.
    bool sourceSeen = false;
    uint8_t sourceSystem = 0, sourceComponent = 0;
    bool gpiEventSeen = false, gpiConflict = false, gpiExpired = false;
    bool clockResetPending = false, eventIdsExhausted = false;
    // A GPI-only apparent wrap cannot prove a new boot domain. Recovery also
    // needs an actual SYSTEM_TIME boundary followed by its consistency sequence.
    bool clockResetAnchorSeen = false;
    bool locationUtcQuarantined = false;
    bool locationUtcEvidenceEstablished = false; // Internal consistency was observed, never external accuracy.
    uint64_t locationUtcGeneration = 1;
    uint64_t observationSequence = 0, sourceGeneration = 1;
    mavlink_global_position_int_t originalGpi = {};
    void processGlobalPositionInt(const mavlink_message_t& msg, uint32_t nowMs);
    void invalidateGpi();
    void requireClockRecovery(bool systemBoundaryObserved);
    void refreshLocationUtcEvidence(uint32_t nowMs);

    // Independent reception tracking for Operational Status sources.
    bool heartbeatReceived = false;
    uint32_t lastHeartbeatRxMs = 0;
    bool extendedStateReceived = false;
    uint32_t lastExtendedStateRxMs = 0;

    // GLOBAL_POSITION_INT receive tracking.
// These describe message reception, not sensor-data age.
bool globalPositionReceived = false;
uint32_t lastGlobalPositionRxMs = 0;
bool gpsRawReceived = false;
uint32_t lastGpsRawRxMs = 0;
bool geodeticAltitudeTimingValid = false;
bool scaledPressureReceived = false;
uint32_t lastScaledPressureRxMs = 0;


    
    // --------------------------------------------------
// ARM / Takeoff reference state
// --------------------------------------------------

bool armedStateInitialized = false;

bool armed = false;

bool takeoffReferencePending = false;

bool takeoffReferenceValid = false;

float takeoffAltitudeMslM = 0.0f;

bool fcEmergency = false;


uint8_t landedState = MAV_LANDED_STATE_UNDEFINED;

// --------------------------------------------------
// UTC / boot-time synchronization
// --------------------------------------------------

bool timeSyncValid = false;

int64_t unixMinusBootUs = 0;

uint32_t timeSyncUpdatedMs = 0;

    // --------------------------------------------------
    // MAVLink message handlers
    // --------------------------------------------------

    void handleHeartbeat(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void handleExtendedSysState(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void handleGlobalPositionInt(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void handleGpsRawInt(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void handleScaledPressure(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void handleSystemTime(
        const mavlink_message_t& msg,
        uint32_t nowMs
    );

    void updateOperationalStatus(
          uint32_t nowMs
    );
};
