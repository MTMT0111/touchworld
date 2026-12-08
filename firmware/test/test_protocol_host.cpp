#include <cassert>
#include <cstdint>
#include <iostream>

#include "../src/protocol_crc8.h"

int main() {
    static_assert(sizeof(TwDownlinkFrame) == 20, "Downlink frame must be 20 bytes");
    static_assert(sizeof(TwUplinkFrame) == 24, "Uplink frame must be 24 bytes");

    TwDownlinkFrame down{};
    down.magic = TW_DOWNLINK_MAGIC;
    down.seq = 1;
    down.mode = TW_MODE_PROBE;
    down.rtp_amp[0] = 64;
    down.rtp_amp[6] = 90;
    down.tremor_mask = 0x02;
    down.pulse_flags = 0x08;
    down.crc8 = tw_crc8(reinterpret_cast<const uint8_t*>(&down), sizeof(down) - 1);

    const uint8_t* raw = reinterpret_cast<const uint8_t*>(&down);
    // Little-endian 0xAA55 -> [0x55, 0xAA]
    assert(raw[0] == 0x55 && raw[1] == 0xAA);
    assert(tw_crc8(raw, 19) == down.crc8);

    // Sequence wraparound checks
    assert(tw_is_newer_seq(1, 0, true));
    assert(tw_is_newer_seq(0, 255, true));
    assert(!tw_is_newer_seq(254, 255, true));
    assert(!tw_is_newer_seq(5, 5, true));

    std::cout << "C++ protocol alignment & CRC8 checks passed.\n";
    return 0;
}
