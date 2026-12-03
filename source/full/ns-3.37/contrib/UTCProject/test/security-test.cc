#include <array>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "../model/preloaded-profile.h"
#include "../model/crypto-manager.h"
#include "../model/security-crypto.h"

using namespace utc;

static bool HexEquals(const uint8_t* data, std::size_t len, const char* hex)
{
    static const char digits[] = "0123456789abcdef";
    for (std::size_t i = 0; i < len; ++i) {
        if (hex[i * 2] != digits[data[i] >> 4] ||
            hex[i * 2 + 1] != digits[data[i] & 0x0f]) {
            return false;
        }
    }
    return hex[len * 2] == '\0';
}

int main()
{
    const uint8_t abc[] = {'a','b','c'};
    const auto sha = SecurityCrypto::Sha256(abc, sizeof(abc));
    if (!HexEquals(sha.data(), sha.size(),
        "ba7816bf8f01cfea414140de5dae2223"
        "b00361a396177a9cb410ff61f20015ad")) {
        std::fprintf(stderr, "SHA256 vector failed\n");
        return 1;
    }

    const uint8_t hmacKey[20] = {
        0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,
        0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b,0x0b
    };
    const uint8_t hmacData[] = {'H','i',' ','T','h','e','r','e'};
    const auto hmac = SecurityCrypto::HmacSha256(
        hmacKey, sizeof(hmacKey), hmacData, sizeof(hmacData));
    if (!HexEquals(hmac.data(), hmac.size(),
        "b0344c61d8db38535ca8afceaf0bf12b"
        "881dc200c9833da726e9376c2e32cff7")) {
        std::fprintf(stderr, "HMAC-SHA256 vector failed\n");
        return 2;
    }

    SecurityKey256 chachaKey{};
    for (std::size_t i = 0; i < chachaKey.size(); ++i) {
        chachaKey[i] = static_cast<uint8_t>(i);
    }
    uint8_t chachaBuffer[80]{};
    for (uint8_t i = 0; i < 64; ++i) {
        chachaBuffer[i] = i;
    }
    if (!SecurityCrypto::SealTraffic(
            chachaBuffer, sizeof(chachaBuffer), 64, chachaKey,
            1, 2, 3, 0x0102030405060708ULL, 0x0a0b0c0dU)) {
        return 3;
    }
    if (!HexEquals(chachaBuffer, 64,
        "cd42c8b637e6169e2b6f2d496a255847"
        "c498927429aa0ffb237c01d949ac0b52"
        "df314d363fed80a1d0cbc3e01675206c"
        "5daa727e17364120b40569ef521c6682")) {
        std::fprintf(stderr, "ChaCha20 RFC-compatible stream vector failed\n");
        return 3;
    }

    const auto profile = FactoryProfileProvisioner::Build(0);
    const uint64_t clientNonce = SecurityCrypto::MakeNonce64(
        profile.rootKey, profile.serialNum, 100000, 1, 0x434c4e54u);
    const uint64_t serverNonce = SecurityCrypto::MakeNonce64(
        profile.rootKey, profile.serialNum, 100100, 1, 0x53525652u);
    const uint16_t nodeId = 1;
    const auto clientProof = SecurityCrypto::ComputeClientProof(
        profile.rootKey, profile.serialNum, profile.networkId,
        static_cast<uint8_t>(profile.profileVersion), profile.protocolVersion,
        profile.supportedBandMask, profile.maxMcs, profile.maxPower,
        profile.capabilityFlags, clientNonce, serverNonce, nodeId);
    auto tamperedProof = clientProof;
    tamperedProof[0] ^= 0x01;
    if (SecurityCrypto::ConstantTimeEqual(
            clientProof.data(), tamperedProof.data(), clientProof.size())) {
        std::fprintf(stderr, "client proof tamper check failed\n");
        return 3;
    }

    const auto sessionKey = SecurityCrypto::DeriveSessionKey(
        profile.rootKey, profile.serialNum, profile.networkId,
        nodeId, clientNonce, serverNonce);
    SecurityKey256 relayKey{};
    for (std::size_t i = 0; i < relayKey.size(); ++i) {
        relayKey[i] = static_cast<uint8_t>(i * 7 + 3);
    }
    const auto wrapped = SecurityCrypto::WrapRelayTrafficKey(
        relayKey, sessionKey, clientNonce, serverNonce);
    const auto unwrapped = SecurityCrypto::UnwrapRelayTrafficKey(
        wrapped, sessionKey, clientNonce, serverNonce);
    if (relayKey != unwrapped) {
        std::fprintf(stderr, "relay key wrap failed\n");
        return 4;
    }
    const auto serverProof = SecurityCrypto::ComputeServerProof(
        sessionKey, profile.serialNum, profile.networkId,
        nodeId, clientNonce, serverNonce, wrapped);
    if (serverProof == SecurityTag128{}) {
        std::fprintf(stderr, "server proof empty\n");
        return 5;
    }

    uint8_t payload[BufferConfig::MAX_PAYLOAD_SIZE]{};
    if (!BuildBusinessPayload(payload, CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                              123456, nodeId, 2, 1, 77)) {
        return 6;
    }
    const auto original = std::array<uint8_t, BufferConfig::MAX_PAYLOAD_SIZE>{};
    (void)original;
    CryptoManager::ResetStatistics();
    CryptoManager crypto;
    if (!crypto.Encrypt(payload, sizeof(payload), sessionKey,
                        nodeId, 2, 1, 222222, 77)) {
        std::fprintf(stderr, "traffic seal failed\n");
        return 7;
    }
    uint8_t tampered[BufferConfig::MAX_PAYLOAD_SIZE];
    std::memcpy(tampered, payload, sizeof(tampered));
    tampered[25] ^= 0x80;
    if (crypto.Decrypt(tampered, sizeof(tampered), sessionKey,
                       nodeId, 2, 1, 222222, 77)) {
        std::fprintf(stderr, "traffic tamper accepted\n");
        return 8;
    }
    if (!crypto.Decrypt(payload, sizeof(payload), sessionKey,
                        nodeId, 2, 1, 222222, 77)) {
        std::fprintf(stderr, "traffic open failed\n");
        return 9;
    }
    if (!ValidateBusinessPayload(payload,
                                 CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                                 nodeId, 2, 1, 77, nullptr)) {
        std::fprintf(stderr, "plaintext validation failed\n");
        return 10;
    }

    // Replay the same authenticated ciphertext from a fresh sealed copy.
    uint8_t replay[BufferConfig::MAX_PAYLOAD_SIZE]{};
    BuildBusinessPayload(replay, CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                         123456, 2, 2, 1, 88);
    if (!crypto.Encrypt(replay, sizeof(replay), sessionKey,
                        2, 2, 1, 333333, 88)) {
        return 11;
    }
    uint8_t replayCopy[BufferConfig::MAX_PAYLOAD_SIZE];
    std::memcpy(replayCopy, replay, sizeof(replayCopy));
    if (!crypto.Decrypt(replay, sizeof(replay), sessionKey,
                        2, 2, 1, 333333, 88)) {
        return 12;
    }
    if (crypto.Decrypt(replayCopy, sizeof(replayCopy), sessionKey,
                       2, 2, 1, 333333, 88)) {
        std::fprintf(stderr, "replay accepted\n");
        return 13;
    }

    // The wire sequence is intentionally 32-bit.  Verify that the replay
    // window advances across wrap while still rejecting duplicates.
    ReplayWindow wrapWindow;
    if (!wrapWindow.CheckAndMark(0xFFFFFFFEu) ||
        !wrapWindow.CheckAndMark(0xFFFFFFFFu) ||
        !wrapWindow.CheckAndMark(1u) ||
        !wrapWindow.CheckAndMark(2u) ||
        wrapWindow.CheckAndMark(1u)) {
        std::fprintf(stderr, "replay window wrap handling failed\n");
        return 14;
    }

    // A packet from an old sequence cycle must not become acceptable after
    // wrap: the authenticated transmit timestamp has a bounded lifetime.
    uint8_t stale[BufferConfig::MAX_PAYLOAD_SIZE]{};
    BuildBusinessPayload(stale, CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                         400000, 3, 2, 1, 9);
    if (!crypto.Encrypt(stale, sizeof(stale), sessionKey,
                        3, 2, 1, 400000, 9)) {
        return 15;
    }
    if (crypto.Decrypt(stale, sizeof(stale), sessionKey,
                       3, 2, 1, 400000, 9, 2000000)) {
        std::fprintf(stderr, "stale authenticated traffic accepted\n");
        return 16;
    }

    std::printf("SECURITY_TEST_PASS\n");
    return 0;
}
