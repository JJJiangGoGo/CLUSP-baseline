#ifndef UTC_FLOW_KEY_CRYPTO_H
#define UTC_FLOW_KEY_CRYPTO_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "flow-key-security.h"

namespace utc {

constexpr char FLOW_KEY_HKDF_LABEL[] = "UTC-E2E-FLOW-v21.9";
constexpr char FLOW_KEY_CONFIRM_LABEL[] = "UTC-E2E-FLOW-CONFIRM-v21.9";

struct FlowKeyDerivationContext {
    uint16_t srcNodeId = 0;
    uint16_t dstNodeId = 0;
    FlowId flowId = 0;
    uint64_t nonceA = 0;
    uint64_t nonceB = 0;
    FlowPublicKey publicKeyA{};
    FlowPublicKey publicKeyB{};
    uint32_t epoch = 0;
    uint8_t version = 1;

    bool IsValid() const;
    std::vector<uint8_t> BuildHkdfInfo() const;
    std::array<uint8_t, 16> BuildHkdfSalt() const;
};

// Canonical AAD for an end-to-end business packet. These fields remain visible
// to the Center for routing, but any change is detected by the endpoint AEAD.
struct FlowAeadContext {
    static constexpr std::size_t SERIALIZED_SIZE = 26;

    uint16_t srcNodeId = 0;
    uint16_t dstNodeId = 0;
    FlowId flowId = 0;
    uint64_t packetSequence = 0;
    uint32_t keyEpoch = 0;
    uint8_t protocolVersion = 1;
    uint8_t frameType = 0;

    static constexpr std::size_t GetSize() { return SERIALIZED_SIZE; }
    std::array<uint8_t, SERIALIZED_SIZE> ToBuffer() const;
    std::array<uint8_t, 12> BuildNonce() const;
    bool IsValid() const;
};

class FlowKeyCrypto {
public:
    static bool GenerateEphemeralKeyPair(FlowPrivateKey& privateKey,
                                         FlowPublicKey& publicKey);

    // The raw X25519 shared secret is deliberately not exposed to callers.
    static bool DeriveFlowKey(const FlowPrivateKey& localPrivateKey,
                              const FlowPublicKey& peerPublicKey,
                              const FlowKeyDerivationContext& context,
                              SecurityKey256& flowKey);

    static SecurityTag128 ComputeKeyConfirmation(
        const SecurityKey256& flowKey,
        const FlowKeyDerivationContext& context,
        uint16_t confirmingNodeId);

    static bool VerifyKeyConfirmation(
        const SecurityKey256& flowKey,
        const FlowKeyDerivationContext& context,
        uint16_t confirmingNodeId,
        const SecurityTag128& confirmation);

    static bool Encrypt(const SecurityKey256& flowKey,
                        const FlowAeadContext& aad,
                        const uint8_t* plaintext,
                        std::size_t plaintextLen,
                        uint8_t* ciphertext,
                        std::size_t ciphertextCapacity,
                        SecurityTag128& tag);

    static bool Decrypt(const SecurityKey256& flowKey,
                        const FlowAeadContext& aad,
                        const uint8_t* ciphertext,
                        std::size_t ciphertextLen,
                        const SecurityTag128& tag,
                        uint8_t* plaintext,
                        std::size_t plaintextCapacity);

private:
    static bool DeriveX25519SharedSecret(
        const FlowPrivateKey& localPrivateKey,
        const FlowPublicKey& peerPublicKey,
        SecurityKey256& sharedSecret);
};

} // namespace utc

#endif // UTC_FLOW_KEY_CRYPTO_H
