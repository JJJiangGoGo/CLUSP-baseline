#include "flow-key-crypto.h"

#include <array>
#include <cstdint>
#include <cstring>
#include <iostream>

using namespace utc;

namespace {

FlowKeyDerivationContext MakeContext(const FlowPublicKey& publicA,
                                     const FlowPublicKey& publicB,
                                     uint32_t epoch)
{
    FlowKeyDerivationContext context{};
    context.srcNodeId = 25;
    context.dstNodeId = 90;
    context.flowId = 0x0019005A00000007ULL;
    context.nonceA = 0x0102030405060708ULL;
    context.nonceB = 0x1112131415161718ULL;
    context.publicKeyA = publicA;
    context.publicKeyB = publicB;
    context.epoch = epoch;
    context.version = 1;
    return context;
}

FlowAeadContext MakeAad(uint64_t sequence)
{
    FlowAeadContext aad{};
    aad.srcNodeId = 25;
    aad.dstNodeId = 90;
    aad.flowId = 0x0019005A00000007ULL;
    aad.packetSequence = sequence;
    aad.keyEpoch = 1;
    aad.protocolVersion = 1;
    aad.frameType = 2;
    return aad;
}

} // namespace

int main()
{
    FlowPrivateKey privateA{};
    FlowPrivateKey privateB{};
    FlowPrivateKey privateC{};
    FlowPublicKey publicA{};
    FlowPublicKey publicB{};
    FlowPublicKey publicC{};
    if (!FlowKeyCrypto::GenerateEphemeralKeyPair(privateA, publicA) ||
        !FlowKeyCrypto::GenerateEphemeralKeyPair(privateB, publicB) ||
        !FlowKeyCrypto::GenerateEphemeralKeyPair(privateC, publicC)) {
        return 1;
    }

    const FlowKeyDerivationContext context =
        MakeContext(publicA, publicB, 1);
    SecurityKey256 flowKeyA{};
    SecurityKey256 flowKeyB{};
    if (!FlowKeyCrypto::DeriveFlowKey(privateA, publicB, context, flowKeyA) ||
        !FlowKeyCrypto::DeriveFlowKey(privateB, publicA, context, flowKeyB) ||
        flowKeyA != flowKeyB) {
        return 2;
    }

    const SecurityTag128 confirmationA =
        FlowKeyCrypto::ComputeKeyConfirmation(flowKeyA, context, 25);
    if (!FlowKeyCrypto::VerifyKeyConfirmation(
            flowKeyB, context, 25, confirmationA)) {
        return 3;
    }

    const std::array<uint8_t, 37> plaintext = {
        0x55, 0x54, 0x43, 0x2d, 0x45, 0x32, 0x45, 0x20, 0x62, 0x75,
        0x73, 0x69, 0x6e, 0x65, 0x73, 0x73, 0x20, 0x70, 0x61, 0x79,
        0x6c, 0x6f, 0x61, 0x64, 0x20, 0x32, 0x35, 0x2d, 0x74, 0x6f,
        0x2d, 0x39, 0x30, 0x2d, 0x30, 0x31, 0x21};
    std::array<uint8_t, plaintext.size()> ciphertext{};
    std::array<uint8_t, plaintext.size()> recovered{};
    SecurityTag128 tag{};
    const FlowAeadContext aad = MakeAad(1);
    if (!FlowKeyCrypto::Encrypt(flowKeyA, aad, plaintext.data(),
                                plaintext.size(), ciphertext.data(),
                                ciphertext.size(), tag) ||
        !FlowKeyCrypto::Decrypt(flowKeyB, aad, ciphertext.data(),
                                ciphertext.size(), tag, recovered.data(),
                                recovered.size()) ||
        recovered != plaintext) {
        return 4;
    }

    // A third UAV does not possess either endpoint private key and cannot
    // derive the A-B key or decrypt the protected business payload.
    SecurityKey256 wrongKey{};
    if (!FlowKeyCrypto::DeriveFlowKey(privateC, publicA, context, wrongKey)) {
        return 5;
    }
    recovered.fill(0xAAU);
    if (wrongKey == flowKeyA ||
        FlowKeyCrypto::Decrypt(wrongKey, aad, ciphertext.data(),
                               ciphertext.size(), tag, recovered.data(),
                               recovered.size())) {
        return 6;
    }

    auto tamperedCiphertext = ciphertext;
    tamperedCiphertext[5] ^= 0x40U;
    if (FlowKeyCrypto::Decrypt(flowKeyB, aad, tamperedCiphertext.data(),
                               tamperedCiphertext.size(), tag,
                               recovered.data(), recovered.size())) {
        return 7;
    }

    FlowAeadContext tamperedAad = aad;
    tamperedAad.dstNodeId = 91;
    if (FlowKeyCrypto::Decrypt(flowKeyB, tamperedAad, ciphertext.data(),
                               ciphertext.size(), tag, recovered.data(),
                               recovered.size())) {
        return 8;
    }

    FlowPrivateKey rekeyPrivateA{};
    FlowPrivateKey rekeyPrivateB{};
    FlowPublicKey rekeyPublicA{};
    FlowPublicKey rekeyPublicB{};
    if (!FlowKeyCrypto::GenerateEphemeralKeyPair(
            rekeyPrivateA, rekeyPublicA) ||
        !FlowKeyCrypto::GenerateEphemeralKeyPair(
            rekeyPrivateB, rekeyPublicB)) {
        return 9;
    }
    const FlowKeyDerivationContext rekeyContext =
        MakeContext(rekeyPublicA, rekeyPublicB, 2);
    SecurityKey256 rekeyA{};
    SecurityKey256 rekeyB{};
    if (!FlowKeyCrypto::DeriveFlowKey(rekeyPrivateA, rekeyPublicB,
                                      rekeyContext, rekeyA) ||
        !FlowKeyCrypto::DeriveFlowKey(rekeyPrivateB, rekeyPublicA,
                                      rekeyContext, rekeyB) ||
        rekeyA != rekeyB || rekeyA == flowKeyA) {
        return 10;
    }

    std::cout << "FLOW_KEY_CRYPTO_TEST_PASS x25519=PASS hkdf=PASS"
              << " aead=PASS third_party_reject=PASS tamper_reject=PASS"
              << " rekey_changed=PASS\n";
    return 0;
}
