#pragma once

#include "MavlinkAdapter.h"
#include "RidTakeoffSnapshot.h"

// Pure C++ handoff shared by firmware and host integration tests. The adapter
// must receive the selected FC's messages only. No Serial or BLE dependency.
inline void updateRidTakeoffFromMavlink(RidTakeoffSnapshot& tracker,
                                      const MavlinkAdapter& adapter,
                                      const DroneStateV1& state, uint32_t nowMs)
{
    const RidTakeoffLifecycleInput lifecycle = adapter.takeoffLifecycle(nowMs);
    DroneStateV1 takeoffSource = state;
    // Last transport RX is not the age of a duplicate's original position.
    if (adapter.locationApplicability().observed)
        takeoffSource.positionUpdatedMs = adapter.locationApplicability().receivedMs;
    // Independently guard status even between per-loop freshness updates.
    // Keep shared Location/Vector state and its combined status time untouched.
    takeoffSource.operationalStatus = lifecycle.operationalStatus;
    takeoffSource.operationalStatusValid = lifecycle.operationalStatusValid;
    takeoffSource.statusUpdatedMs = lifecycle.operationalStatusUpdatedMs;
    tracker.update(takeoffSource, nowMs, adapter.takeoffTimingValidity());
    tracker.updateLifecycle(lifecycle);
}
