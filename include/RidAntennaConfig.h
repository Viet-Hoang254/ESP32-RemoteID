#pragma once

#include <stdint.h>

// Antenna / RF Broadcast configuration for ESP32 (M5StickC Plus internal 2.4 GHz antenna)

// BLE Advertising TX power level index (ESP-IDF esp_power_level_t):
// 0=-12dBm, 1=-9dBm, 2=-6dBm, 3=-3dBm, 4=0dBm, 5=+3dBm, 6=+6dBm, 7=+9dBm (max)
#ifndef RID_ANTENNA_BLE_TX_POWER_LEVEL
#define RID_ANTENNA_BLE_TX_POWER_LEVEL 7
#endif

// Wi-Fi 2.4 GHz Remote ID Broadcast (ASTM F3411-22a Section 5.4.8 NAN & 5.4.9 Beacon)
#ifndef RID_WIFI_BROADCAST_ENABLED
#define RID_WIFI_BROADCAST_ENABLED 1
#endif

#ifndef RID_WIFI_BEACON_ENABLED
#define RID_WIFI_BEACON_ENABLED 1
#endif

#ifndef RID_WIFI_NAN_ENABLED
#define RID_WIFI_NAN_ENABLED 1
#endif

// Social Wi-Fi channel 6 (2437 MHz) per ASTM F3411-22a Section 5.4.8.6 & 5.4.9.3
#ifndef RID_WIFI_CHANNEL
#define RID_WIFI_CHANNEL 6
#endif

// Max Wi-Fi TX power in 0.25 dBm units (78 = 19.5 dBm; range 8..84)
#ifndef RID_WIFI_TX_POWER_QDBM
#define RID_WIFI_TX_POWER_QDBM 78
#endif

// Beacon & NAN broadcast intervals in milliseconds (<= 200 TU per BWFB0040)
#ifndef RID_WIFI_BEACON_INTERVAL_MS
#define RID_WIFI_BEACON_INTERVAL_MS 200
#endif

#ifndef RID_WIFI_NAN_INTERVAL_MS
#define RID_WIFI_NAN_INTERVAL_MS 200
#endif

#ifndef RID_WIFI_NAN_SYNC_INTERVAL_MS
#define RID_WIFI_NAN_SYNC_INTERVAL_MS 500
#endif

#ifndef RID_WIFI_SSID_PREFIX
#define RID_WIFI_SSID_PREFIX "RID-"
#endif

#ifndef RID_ANTENNA_DIAGNOSTIC
#define RID_ANTENNA_DIAGNOSTIC 1
#endif

namespace RidAntennaConfig
{
static_assert(RID_ANTENNA_BLE_TX_POWER_LEVEL >= 0 && RID_ANTENNA_BLE_TX_POWER_LEVEL <= 7,
              "BLE TX power level must be 0 (-12 dBm) .. 7 (+9 dBm)");
static_assert(RID_WIFI_BROADCAST_ENABLED == 0 || RID_WIFI_BROADCAST_ENABLED == 1,
              "RID_WIFI_BROADCAST_ENABLED must be 0 or 1");
static_assert(RID_WIFI_BEACON_ENABLED == 0 || RID_WIFI_BEACON_ENABLED == 1,
              "RID_WIFI_BEACON_ENABLED must be 0 or 1");
static_assert(RID_WIFI_NAN_ENABLED == 0 || RID_WIFI_NAN_ENABLED == 1,
              "RID_WIFI_NAN_ENABLED must be 0 or 1");
static_assert(RID_WIFI_CHANNEL >= 1 && RID_WIFI_CHANNEL <= 13,
              "Wi-Fi 2.4 GHz channel must be 1..13");
static_assert(RID_WIFI_TX_POWER_QDBM >= 8 && RID_WIFI_TX_POWER_QDBM <= 84,
              "Wi-Fi TX power must be 8..84 quarter-dBm");
static_assert(RID_ANTENNA_DIAGNOSTIC == 0 || RID_ANTENNA_DIAGNOSTIC == 1,
              "RID_ANTENNA_DIAGNOSTIC must be 0 or 1");

constexpr int8_t bleLevelToDbm(uint8_t level)
{
    return level <= 7 ? static_cast<int8_t>(-12 + static_cast<int8_t>(level) * 3) : 0;
}
} // namespace RidAntennaConfig
