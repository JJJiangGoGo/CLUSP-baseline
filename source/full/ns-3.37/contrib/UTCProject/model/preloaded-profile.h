#ifndef PRELOADED_PROFILE_H
#define PRELOADED_PROFILE_H

#include <array>
#include <cstdint>
#include "security-crypto.h"

namespace utc {

// Deployment-time pre-burned UAV communication profile.
// These values model information provisioned before field deployment and
// stored in non-volatile memory. Runtime resources (NodeID, SessionKey,
// slot/band/channel/MCS/power grants) are still assigned by the center.
struct PreloadedUavProfile {
    uint32_t serialNum = 0;
    uint16_t networkId = 0;
    SecurityKey256 rootKey{};          // 256-bit factory root key; never transmitted
    uint8_t protocolVersion = 1;
    uint8_t supportedBandMask = 0x07;  // bit0 Sub-6, bit1 mmWave, bit2 THz
    uint8_t maxMcs = 3;
    uint8_t maxPower = 3;
    uint8_t defaultAccessChannel = 0;
    uint8_t capabilityFlags = 0;
    uint16_t profileVersion = 1;

    bool IsProvisioned() const {
        return serialNum != 0 && networkId != 0 &&
               std::any_of(rootKey.begin(), rootKey.end(),
                           [](uint8_t value) { return value != 0; });
    }
};

class FactoryProfileProvisioner {
public:
    static constexpr uint32_t SERIAL_BASE = 1000u;
    static constexpr uint16_t DEFAULT_NETWORK_ID = 0x2150u;
    static constexpr uint8_t DEFAULT_PROTOCOL_VERSION = 1u;
    static constexpr uint8_t DEFAULT_SUPPORTED_BANDS = 0x07u;
    static constexpr uint8_t CAPABILITY_CENTRAL_CONTROL = 0x01u;
    static constexpr uint8_t CAPABILITY_UNIFIED_FRAME = 0x02u;
    static constexpr uint8_t CAPABILITY_MULTI_BAND = 0x04u;

    static PreloadedUavProfile Build(uint32_t uavIndex) {
        PreloadedUavProfile profile;
        profile.serialNum = SERIAL_BASE + uavIndex;
        profile.networkId = DEFAULT_NETWORK_ID;
        profile.rootKey = DeriveFactoryRootKey(profile.serialNum);
        profile.protocolVersion = DEFAULT_PROTOCOL_VERSION;
        profile.supportedBandMask = DEFAULT_SUPPORTED_BANDS;
        profile.maxMcs = 3;
        profile.maxPower = 3;
        profile.defaultAccessChannel = 0;
        profile.capabilityFlags = static_cast<uint8_t>(
            CAPABILITY_CENTRAL_CONTROL |
            CAPABILITY_UNIFIED_FRAME |
            CAPABILITY_MULTI_BAND);
        profile.profileVersion = 1;
        return profile;
    }

private:
    static SecurityKey256 DeriveFactoryRootKey(uint32_t serialNum) {
        // Deterministic 256-bit provisioning key for reproducible simulation.
        // A real deployment would inject a random per-device secret from a
        // protected manufacturing database/HSM rather than derive it in code.
        static constexpr std::array<uint8_t, 32> factoryMaster = {{
            0x7a,0x31,0xe4,0x9b,0x22,0x6d,0xc8,0x53,
            0x19,0xa7,0x44,0xf2,0x85,0x0e,0xb1,0x6c,
            0xd3,0x58,0x92,0x2f,0xaa,0x04,0x71,0xcd,
            0x3e,0x88,0x15,0xf9,0x60,0xb4,0x27,0xde
        }};
        uint8_t input[8] = {
            static_cast<uint8_t>(serialNum),
            static_cast<uint8_t>(serialNum >> 8),
            static_cast<uint8_t>(serialNum >> 16),
            static_cast<uint8_t>(serialNum >> 24),
            'U', 'A', 'V', 1
        };
        const auto digest = SecurityCrypto::HmacSha256(
            factoryMaster.data(), factoryMaster.size(), input, sizeof(input));
        SecurityKey256 key{};
        std::copy(digest.begin(), digest.end(), key.begin());
        return key;
    }
};

} // namespace utc

#endif // PRELOADED_PROFILE_H
