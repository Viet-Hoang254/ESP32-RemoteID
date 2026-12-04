#pragma once

#include <stdint.h>
#include <stddef.h>

#include "RidSystemMapped.h"


class RidSystemEncoder
{
public:

    static constexpr size_t MESSAGE_SIZE = 25;


    // Checked mapped-data packing only; successful encoding does not prove
    // UTC source quality, a passed System Timestamp Gate, or a locked TAKEOFF
    // snapshot. Future runtime transmission must enforce those independently.
    // Requires known position (a zero axis is valid; the pair 0,0 is Unknown)
    // and valid timestamp. Optional operator HAE may use its Unknown code 0.
    // On false, output is untouched. On true, exactly 25 bytes are written.
    // Check the result before use: failure can leave a previous packet in the buffer.
    // Caller must supply an honest writable capacity; no unchecked overload.
    bool encode(
        const RidSystemMapped& mapped,
        uint8_t* out,
        size_t outCapacity
    ) const;
};

