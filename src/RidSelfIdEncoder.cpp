#include "RidSelfIdEncoder.h"

#include <string.h>

namespace
{

constexpr uint8_t SELF_ID_MESSAGE_TYPE = 3;
constexpr uint8_t PROTOCOL_VERSION = 2;

bool isValidDescType(uint8_t rawType)
{
    return rawType <= 2 || rawType >= 201;
}

} // namespace

static_assert(
    RidSelfIdEncoder::MESSAGE_SIZE == 25,
    "Remote ID Self-ID message must be 25 bytes"
);

static_assert(
    RidSelfIdEncoder::DESCRIPTION_SIZE == 23,
    "Remote ID Self-ID description must be 23 bytes"
);

bool RidSelfIdEncoder::encode(
    RidSelfIdDescType descType,
    const char* description,
    uint8_t out[MESSAGE_SIZE]
) const
{
    if (out == nullptr)
    {
        return false;
    }

    memset(out, 0, MESSAGE_SIZE);

    if (description == nullptr)
    {
        return false;
    }

    const uint8_t rawType = static_cast<uint8_t>(descType);
    if (!isValidDescType(rawType))
    {
        return false;
    }

    size_t length = 0;
    while (length <= DESCRIPTION_SIZE && description[length] != '\0')
    {
        const uint8_t ch = static_cast<uint8_t>(description[length]);
        if (ch < 0x20 || ch > 0x7E)
        {
            return false;
        }
        ++length;
    }

    if (length == 0 || length > DESCRIPTION_SIZE)
    {
        return false;
    }

    out[0] = static_cast<uint8_t>(
        ((SELF_ID_MESSAGE_TYPE & 0x0F) << 4) |
        (PROTOCOL_VERSION & 0x0F)
    );
    out[1] = rawType;
    memcpy(&out[2], description, length);

    return true;
}
