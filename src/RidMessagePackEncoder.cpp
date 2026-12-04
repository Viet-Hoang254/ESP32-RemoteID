#include "RidMessagePackEncoder.h"

#include <string.h>

namespace
{

constexpr uint8_t MESSAGE_PACK_TYPE = 0x0F;
constexpr uint8_t PROTOCOL_VERSION = 0x02;
constexpr size_t MAX_BASIC_ID_IN_PACK = 2;
constexpr size_t MAX_AUTH_PAGES_IN_PACK = 9;

} // namespace

static_assert(
    RidMessagePackEncoder::MAX_PACK_SIZE == 228,
    "Message Pack max size must be 228 bytes"
);

bool RidMessagePackEncoder::encode(
    const uint8_t (*messages)[SINGLE_MESSAGE_SIZE],
    size_t messageCount,
    uint8_t* out,
    size_t outCapacity,
    size_t* outLength
) const
{
    if (outLength != nullptr)
    {
        *outLength = 0;
    }

    if (messages == nullptr || out == nullptr ||
        messageCount == 0 || messageCount > MAX_MESSAGES)
    {
        return false;
    }

    const size_t requiredBytes = HEADER_SIZE + messageCount * SINGLE_MESSAGE_SIZE;
    if (outCapacity < requiredBytes)
    {
        return false;
    }

    size_t counts[6] = {0, 0, 0, 0, 0, 0};
    for (size_t i = 0; i < messageCount; ++i)
    {
        const uint8_t header = messages[i][0];
        const uint8_t msgType = static_cast<uint8_t>(header >> 4);
        const uint8_t protoVer = static_cast<uint8_t>(header & 0x0F);

        if (protoVer != PROTOCOL_VERSION || msgType > 5)
        {
            return false;
        }
        ++counts[msgType];
    }

    if (counts[0] > MAX_BASIC_ID_IN_PACK ||
        counts[1] > 1 ||
        counts[2] > MAX_AUTH_PAGES_IN_PACK ||
        counts[3] > 1 ||
        counts[4] > 1 ||
        counts[5] > 1)
    {
        return false;
    }

    out[0] = static_cast<uint8_t>(
        ((MESSAGE_PACK_TYPE & 0x0F) << 4) |
        (PROTOCOL_VERSION & 0x0F)
    );
    out[1] = static_cast<uint8_t>(SINGLE_MESSAGE_SIZE);
    out[2] = static_cast<uint8_t>(messageCount);

    for (size_t i = 0; i < messageCount; ++i)
    {
        memcpy(&out[HEADER_SIZE + i * SINGLE_MESSAGE_SIZE],
               messages[i],
               SINGLE_MESSAGE_SIZE);
    }

    if (outLength != nullptr)
    {
        *outLength = requiredBytes;
    }

    return true;
}
