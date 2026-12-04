#pragma once

#include "RidAuthEncoder.h"

// Development-only Authentication configuration, separate from encoding and RF transport.
// Set RID_AUTH_ENABLED to 0 to disable Authentication broadcasting.
#ifndef RID_AUTH_ENABLED
#define RID_AUTH_ENABLED 1
#endif

// ASTM F3411-22a Table 8 AuthType:
// 0 = NONE, 1 = UAS_ID_SIGNATURE, 2 = OPERATOR_ID_SIGNATURE,
// 3 = MESSAGE_SET_SIGNATURE, 4 = NETWORK_REMOTE_ID, 5 = SPECIFIC_AUTH_METHOD
#ifndef RID_AUTH_TYPE
#define RID_AUTH_TYPE 1
#endif

// Signing algorithm mode:
// 1 = ECDSA P-256 (secp256r1) via ESP32 mbedtls (64-byte signature, 4 pages); falls back to HMAC-SHA256 on host
// 2 = HMAC-SHA256 (32-byte tag, 2 pages) on all targets
#ifndef RID_AUTH_SIGNING_MODE
#define RID_AUTH_SIGNING_MODE 1
#endif

#ifndef RID_AUTH_REFRESH_INTERVAL_MS
#define RID_AUTH_REFRESH_INTERVAL_MS 5000
#endif

#ifndef RID_AUTH_SAM_TYPE
#define RID_AUTH_SAM_TYPE 225
#endif

namespace RidAuthConfig
{
static_assert(RID_AUTH_ENABLED == 0 || RID_AUTH_ENABLED == 1,
              "RID_AUTH_ENABLED must be 0 or 1");
static_assert((RID_AUTH_TYPE >= 0 && RID_AUTH_TYPE <= 5) ||
                  (RID_AUTH_TYPE >= 0x0A && RID_AUTH_TYPE <= 0x0F),
              "RID_AUTH_TYPE must be a valid ASTM F3411-22a AuthType");
static_assert(RID_AUTH_SIGNING_MODE == 1 || RID_AUTH_SIGNING_MODE == 2,
              "RID_AUTH_SIGNING_MODE must be 1 (ECDSA/HMAC fallback) or 2 (HMAC-SHA256)");
static_assert(RID_AUTH_SAM_TYPE >= 1 && RID_AUTH_SAM_TYPE <= 255,
              "RID_AUTH_SAM_TYPE must be 1..255");

constexpr RidAuthType AUTH_TYPE = static_cast<RidAuthType>(RID_AUTH_TYPE);
constexpr uint32_t REFRESH_INTERVAL_MS = RID_AUTH_REFRESH_INTERVAL_MS;
constexpr uint8_t SAM_TYPE = static_cast<uint8_t>(RID_AUTH_SAM_TYPE);

// Development-only 32-byte private key / HMAC secret (NEVER use in certified production).
constexpr uint8_t DEV_PRIVATE_KEY[32] = {
    0x45, 0x53, 0x50, 0x33, 0x32, 0x2D, 0x52, 0x49,
    0x44, 0x2D, 0x44, 0x45, 0x56, 0x2D, 0x4B, 0x45,
    0x59, 0x2D, 0x32, 0x30, 0x32, 0x36, 0x2D, 0x41,
    0x53, 0x54, 0x4D, 0x46, 0x33, 0x34, 0x31, 0x31
};
} // namespace RidAuthConfig
