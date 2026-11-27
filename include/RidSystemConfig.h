#pragma once

#include "RidSystemBleProvider.h"

#ifndef RID_SYSTEM_LAB_POLICY
#define RID_SYSTEM_LAB_POLICY 0
#endif
#ifndef RID_SYSTEM_BLE_TX_MODE
#define RID_SYSTEM_BLE_TX_MODE 0
#endif
#ifndef RID_SYSTEM_BLE_LAB_TX_OPT_IN
#define RID_SYSTEM_BLE_LAB_TX_OPT_IN 0
#endif
static_assert(RID_SYSTEM_LAB_POLICY == 0 || RID_SYSTEM_LAB_POLICY == 1, "System LAB preparation must be explicitly 0 or 1");
static_assert(RID_SYSTEM_BLE_TX_MODE >= 0 && RID_SYSTEM_BLE_TX_MODE <= 2,
              "System TX modes: 0 OFF, 1 STRICT, 2 EXPLICIT_LAB_TX");
static_assert(RID_SYSTEM_BLE_LAB_TX_OPT_IN == 0 || RID_SYSTEM_BLE_LAB_TX_OPT_IN == 1,
              "System LAB TX opt-in must be explicitly 0 or 1");
static_assert(RID_SYSTEM_BLE_TX_MODE != 2 || (RID_SYSTEM_LAB_POLICY == 1 && RID_SYSTEM_BLE_LAB_TX_OPT_IN == 1),
              "EXPLICIT_LAB_TX requires LAB preparation and independent LAB TX opt-in");
static_assert(RID_SYSTEM_BLE_LAB_TX_OPT_IN == 0 || (RID_SYSTEM_LAB_POLICY == 1 && RID_SYSTEM_BLE_TX_MODE == 2),
              "LAB TX opt-in requires EXPLICIT_LAB_TX mode and LAB preparation");

namespace RidSystemConfig
{
inline RidSystemTimestampGatePolicy preparationPolicy()
{
    RidSystemTimestampGatePolicy p;
    p.quality = RID_SYSTEM_LAB_POLICY ? RidSystemUtcQualityPolicy::EXPLICIT_LAB : RidSystemUtcQualityPolicy::STRICT;
    return p;
}
inline RidSystemTxPolicy transmissionPolicy()
{
    RidSystemTxPolicy p;
    p.mode = static_cast<RidSystemTxMode>(RID_SYSTEM_BLE_TX_MODE);
    p.labOptIn = RID_SYSTEM_BLE_LAB_TX_OPT_IN == 1;
    return p;
}
}
