#pragma once

#include "RidSelfIdEncoder.h"

// Development-only Self-ID configuration, separate from encoding and RF transport.
// Set RID_SELF_ID_DESCRIPTION to "" to suppress Self-ID broadcasting.
#ifndef RID_SELF_ID_DESC_TYPE
#define RID_SELF_ID_DESC_TYPE 0
#endif

#ifndef RID_SELF_ID_DESCRIPTION
#define RID_SELF_ID_DESCRIPTION "ESP32 RemoteID UAV"
#endif

namespace RidSelfIdConfig
{
static_assert(RID_SELF_ID_DESC_TYPE >= 0 && RID_SELF_ID_DESC_TYPE <= 255,
              "Self-ID Description Type must fit one byte");
constexpr RidSelfIdDescType DESC_TYPE =
    static_cast<RidSelfIdDescType>(RID_SELF_ID_DESC_TYPE);
constexpr char DESCRIPTION[] = RID_SELF_ID_DESCRIPTION;
static_assert(sizeof(DESCRIPTION) <= RidSelfIdEncoder::DESCRIPTION_SIZE + 1,
              "Configured Self-ID description exceeds 23 characters");
} // namespace RidSelfIdConfig
