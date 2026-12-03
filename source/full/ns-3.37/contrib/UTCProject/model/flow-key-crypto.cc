#include "flow-key-crypto.h"

#include <algorithm>
#include <climits>
#include <cstring>

#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <openssl/kdf.h>

namespace utc {
namespace {

void AppendUint16(std::vector<uint8_t>& out, uint16_t value)
{
    out.push_back(static_cast<uint8_t>(value >> 8));
    out.push_back(static_cast<uint8_t>(value));
}

void AppendUint32(std::vector<uint8_t>& out, uint32_t value)
{
    for (int shift = 24; shift >= 0; shift -= 8) {
        out.push_back(static_cast<uint8_t>(value >> shift));
    }
}

void AppendUint64(std::vector<uint8_t>& out, uint64_t value)
{
    for (int shift = 56; shift >= 0; shift -= 8) {
        out.push_back(static_cast<uint8_t>(value >> shift));
    }
}

void StoreUint32(uint8_t* out, uint32_t value)
{
    for (int shift = 24; shift >= 0; shift -= 8) {
        *out++ = static_cast<uint8_t>(value >> shift);
    }
}

void StoreUint64(uint8_t* out, uint64_t value)
{
    for (int shift = 56; shift >= 0; shift -= 8) {
        *out++ = static_cast<uint8_t>(value >> shift);
    }
}

bool IsAllZero(const uint8_t* data, std::size_t len)
{
    uint8_t aggregate = 0;
    for (std::size_t i = 0; i < len; ++i) aggregate |= data[i];
    return aggregate == 0;
}

SecurityTag128 Truncate(const SecurityDigest256& digest)
{
    SecurityTag128 result{};
    std::copy_n(digest.begin(), result.size(), result.begin());
    return result;
}

bool ConstantTimeEqual(const uint8_t* left,
                       const uint8_t* right,
                       std::size_t len)
{
    return CRYPTO_memcmp(left, right, len) == 0;
}

} // namespace

bool FlowKeyDerivationContext::IsValid() const
{
    return srcNodeId != 0 && dstNodeId != 0 && srcNodeId != dstNodeId &&
           flowId != 0 && epoch != 0 && version != 0 &&
           !IsAllZero(publicKeyA.data(), publicKeyA.size()) &&
           !IsAllZero(publicKeyB.data(), publicKeyB.size());
}

std::vector<uint8_t> FlowKeyDerivationContext::BuildHkdfInfo() const
{
    std::vector<uint8_t> info;
    constexpr std::size_t labelLen = sizeof(FLOW_KEY_HKDF_LABEL) - 1;
    info.reserve(labelLen + 2 + 2 + 8 + 8 + 8 + 32 + 32 + 4 + 1);
    info.insert(info.end(), FLOW_KEY_HKDF_LABEL,
                FLOW_KEY_HKDF_LABEL + labelLen);
    AppendUint16(info, srcNodeId);
    AppendUint16(info, dstNodeId);
    AppendUint64(info, flowId);
    AppendUint64(info, nonceA);
    AppendUint64(info, nonceB);
    info.insert(info.end(), publicKeyA.begin(), publicKeyA.end());
    info.insert(info.end(), publicKeyB.begin(), publicKeyB.end());
    AppendUint32(info, epoch);
    info.push_back(version);
    return info;
}

std::array<uint8_t, 16> FlowKeyDerivationContext::BuildHkdfSalt() const
{
    std::array<uint8_t, 16> salt{};
    StoreUint64(salt.data(), nonceA);
    StoreUint64(salt.data() + 8, nonceB);
    return salt;
}

std::array<uint8_t, FlowAeadContext::SERIALIZED_SIZE>
FlowAeadContext::ToBuffer() const
{
    std::array<uint8_t, GetSize()> out{};
    std::vector<uint8_t> encoded;
    encoded.reserve(GetSize());
    AppendUint16(encoded, srcNodeId);
    AppendUint16(encoded, dstNodeId);
    AppendUint64(encoded, flowId);
    AppendUint64(encoded, packetSequence);
    AppendUint32(encoded, keyEpoch);
    encoded.push_back(protocolVersion);
    encoded.push_back(frameType);
    std::copy(encoded.begin(), encoded.end(), out.begin());
    return out;
}

std::array<uint8_t, 12> FlowAeadContext::BuildNonce() const
{
    std::array<uint8_t, 12> nonce{};
    StoreUint32(nonce.data(), keyEpoch);
    StoreUint64(nonce.data() + 4, packetSequence);
    return nonce;
}

bool FlowAeadContext::IsValid() const
{
    return srcNodeId != 0 && dstNodeId != 0 && srcNodeId != dstNodeId &&
           flowId != 0 && packetSequence != 0 && keyEpoch != 0 &&
           protocolVersion != 0;
}

bool FlowKeyCrypto::GenerateEphemeralKeyPair(FlowPrivateKey& privateKey,
                                             FlowPublicKey& publicKey)
{
    privateKey.fill(0);
    publicKey.fill(0);
    EVP_PKEY_CTX* context = EVP_PKEY_CTX_new_id(EVP_PKEY_X25519, nullptr);
    EVP_PKEY* keyPair = nullptr;
    bool ok = context != nullptr && EVP_PKEY_keygen_init(context) == 1 &&
              EVP_PKEY_keygen(context, &keyPair) == 1;
    std::size_t privateLen = privateKey.size();
    std::size_t publicLen = publicKey.size();
    if (ok) {
        ok = EVP_PKEY_get_raw_private_key(
                 keyPair, privateKey.data(), &privateLen) == 1 &&
             EVP_PKEY_get_raw_public_key(
                 keyPair, publicKey.data(), &publicLen) == 1 &&
             privateLen == privateKey.size() && publicLen == publicKey.size();
    }
    EVP_PKEY_free(keyPair);
    EVP_PKEY_CTX_free(context);
    if (!ok) {
        OPENSSL_cleanse(privateKey.data(), privateKey.size());
        publicKey.fill(0);
    }
    return ok;
}

bool FlowKeyCrypto::DeriveX25519SharedSecret(
    const FlowPrivateKey& localPrivateKey,
    const FlowPublicKey& peerPublicKey,
    SecurityKey256& sharedSecret)
{
    sharedSecret.fill(0);
    if (IsAllZero(localPrivateKey.data(), localPrivateKey.size()) ||
        IsAllZero(peerPublicKey.data(), peerPublicKey.size())) {
        return false;
    }

    EVP_PKEY* privateKey = EVP_PKEY_new_raw_private_key(
        EVP_PKEY_X25519, nullptr, localPrivateKey.data(),
        localPrivateKey.size());
    EVP_PKEY* publicKey = EVP_PKEY_new_raw_public_key(
        EVP_PKEY_X25519, nullptr, peerPublicKey.data(), peerPublicKey.size());
    EVP_PKEY_CTX* context =
        privateKey == nullptr ? nullptr : EVP_PKEY_CTX_new(privateKey, nullptr);
    std::size_t secretLen = sharedSecret.size();
    const bool ok = privateKey != nullptr && publicKey != nullptr &&
                    context != nullptr &&
                    EVP_PKEY_derive_init(context) == 1 &&
                    EVP_PKEY_derive_set_peer(context, publicKey) == 1 &&
                    EVP_PKEY_derive(context, sharedSecret.data(),
                                    &secretLen) == 1 &&
                    secretLen == sharedSecret.size() &&
                    !IsAllZero(sharedSecret.data(), sharedSecret.size());
    EVP_PKEY_CTX_free(context);
    EVP_PKEY_free(publicKey);
    EVP_PKEY_free(privateKey);
    if (!ok) OPENSSL_cleanse(sharedSecret.data(), sharedSecret.size());
    return ok;
}

bool FlowKeyCrypto::DeriveFlowKey(
    const FlowPrivateKey& localPrivateKey,
    const FlowPublicKey& peerPublicKey,
    const FlowKeyDerivationContext& context,
    SecurityKey256& flowKey)
{
    flowKey.fill(0);
    if (!context.IsValid()) return false;

    SecurityKey256 sharedSecret{};
    if (!DeriveX25519SharedSecret(localPrivateKey, peerPublicKey,
                                  sharedSecret)) {
        return false;
    }

    const std::array<uint8_t, 16> salt = context.BuildHkdfSalt();
    const std::vector<uint8_t> info = context.BuildHkdfInfo();
    EVP_PKEY_CTX* hkdf = EVP_PKEY_CTX_new_id(EVP_PKEY_HKDF, nullptr);
    std::size_t outputLen = flowKey.size();
    const bool ok = hkdf != nullptr && EVP_PKEY_derive_init(hkdf) == 1 &&
                    EVP_PKEY_CTX_set_hkdf_md(hkdf, EVP_sha256()) == 1 &&
                    EVP_PKEY_CTX_set1_hkdf_salt(
                        hkdf, salt.data(), static_cast<int>(salt.size())) == 1 &&
                    EVP_PKEY_CTX_set1_hkdf_key(
                        hkdf, sharedSecret.data(),
                        static_cast<int>(sharedSecret.size())) == 1 &&
                    EVP_PKEY_CTX_add1_hkdf_info(
                        hkdf, info.data(), static_cast<int>(info.size())) == 1 &&
                    EVP_PKEY_derive(hkdf, flowKey.data(), &outputLen) == 1 &&
                    outputLen == flowKey.size();
    EVP_PKEY_CTX_free(hkdf);
    OPENSSL_cleanse(sharedSecret.data(), sharedSecret.size());
    if (!ok) OPENSSL_cleanse(flowKey.data(), flowKey.size());
    return ok;
}

SecurityTag128 FlowKeyCrypto::ComputeKeyConfirmation(
    const SecurityKey256& flowKey,
    const FlowKeyDerivationContext& context,
    uint16_t confirmingNodeId)
{
    std::vector<uint8_t> message;
    constexpr std::size_t labelLen = sizeof(FLOW_KEY_CONFIRM_LABEL) - 1;
    const std::vector<uint8_t> derivationInfo = context.BuildHkdfInfo();
    message.reserve(labelLen + derivationInfo.size() + 2);
    message.insert(message.end(), FLOW_KEY_CONFIRM_LABEL,
                   FLOW_KEY_CONFIRM_LABEL + labelLen);
    message.insert(message.end(), derivationInfo.begin(), derivationInfo.end());
    AppendUint16(message, confirmingNodeId);
    return Truncate(SecurityCrypto::HmacSha256(
        flowKey, message.data(), message.size()));
}

bool FlowKeyCrypto::VerifyKeyConfirmation(
    const SecurityKey256& flowKey,
    const FlowKeyDerivationContext& context,
    uint16_t confirmingNodeId,
    const SecurityTag128& confirmation)
{
    const SecurityTag128 expected =
        ComputeKeyConfirmation(flowKey, context, confirmingNodeId);
    return ConstantTimeEqual(expected.data(), confirmation.data(),
                             expected.size());
}

bool FlowKeyCrypto::Encrypt(const SecurityKey256& flowKey,
                            const FlowAeadContext& aad,
                            const uint8_t* plaintext,
                            std::size_t plaintextLen,
                            uint8_t* ciphertext,
                            std::size_t ciphertextCapacity,
                            SecurityTag128& tag)
{
    tag.fill(0);
    if (!aad.IsValid() || plaintextLen > ciphertextCapacity ||
        plaintextLen > static_cast<std::size_t>(INT_MAX) ||
        (plaintextLen > 0 && (plaintext == nullptr || ciphertext == nullptr))) {
        return false;
    }

    const auto aadBytes = aad.ToBuffer();
    const auto nonce = aad.BuildNonce();
    EVP_CIPHER_CTX* context = EVP_CIPHER_CTX_new();
    int outputLen = 0;
    int finalLen = 0;
    int ignored = 0;
    bool ok = context != nullptr &&
              EVP_EncryptInit_ex(context, EVP_chacha20_poly1305(), nullptr,
                                 nullptr, nullptr) == 1 &&
              EVP_CIPHER_CTX_ctrl(context, EVP_CTRL_AEAD_SET_IVLEN,
                                  static_cast<int>(nonce.size()), nullptr) == 1 &&
              EVP_EncryptInit_ex(context, nullptr, nullptr, flowKey.data(),
                                 nonce.data()) == 1 &&
              EVP_EncryptUpdate(context, nullptr, &ignored, aadBytes.data(),
                                static_cast<int>(aadBytes.size())) == 1;
    if (ok && plaintextLen > 0) {
        ok = EVP_EncryptUpdate(context, ciphertext, &outputLen, plaintext,
                               static_cast<int>(plaintextLen)) == 1;
    }
    if (ok) {
        ok = EVP_EncryptFinal_ex(
                 context,
                 ciphertext == nullptr ? nullptr : ciphertext + outputLen,
                 &finalLen) == 1 &&
             static_cast<std::size_t>(outputLen + finalLen) == plaintextLen &&
             EVP_CIPHER_CTX_ctrl(context, EVP_CTRL_AEAD_GET_TAG,
                                 static_cast<int>(tag.size()), tag.data()) == 1;
    }
    EVP_CIPHER_CTX_free(context);
    if (!ok) tag.fill(0);
    return ok;
}

bool FlowKeyCrypto::Decrypt(const SecurityKey256& flowKey,
                            const FlowAeadContext& aad,
                            const uint8_t* ciphertext,
                            std::size_t ciphertextLen,
                            const SecurityTag128& tag,
                            uint8_t* plaintext,
                            std::size_t plaintextCapacity)
{
    if (!aad.IsValid() || ciphertextLen > plaintextCapacity ||
        ciphertextLen > static_cast<std::size_t>(INT_MAX) ||
        (ciphertextLen > 0 && (ciphertext == nullptr || plaintext == nullptr))) {
        return false;
    }

    const auto aadBytes = aad.ToBuffer();
    const auto nonce = aad.BuildNonce();
    EVP_CIPHER_CTX* context = EVP_CIPHER_CTX_new();
    int outputLen = 0;
    int finalLen = 0;
    int ignored = 0;
    bool ok = context != nullptr &&
              EVP_DecryptInit_ex(context, EVP_chacha20_poly1305(), nullptr,
                                 nullptr, nullptr) == 1 &&
              EVP_CIPHER_CTX_ctrl(context, EVP_CTRL_AEAD_SET_IVLEN,
                                  static_cast<int>(nonce.size()), nullptr) == 1 &&
              EVP_DecryptInit_ex(context, nullptr, nullptr, flowKey.data(),
                                 nonce.data()) == 1 &&
              EVP_DecryptUpdate(context, nullptr, &ignored, aadBytes.data(),
                                static_cast<int>(aadBytes.size())) == 1;
    if (ok && ciphertextLen > 0) {
        ok = EVP_DecryptUpdate(context, plaintext, &outputLen, ciphertext,
                               static_cast<int>(ciphertextLen)) == 1;
    }
    if (ok) {
        ok = EVP_CIPHER_CTX_ctrl(
                 context, EVP_CTRL_AEAD_SET_TAG,
                 static_cast<int>(tag.size()),
                 const_cast<uint8_t*>(tag.data())) == 1 &&
             EVP_DecryptFinal_ex(
                 context,
                 plaintext == nullptr ? nullptr : plaintext + outputLen,
                 &finalLen) == 1 &&
             static_cast<std::size_t>(outputLen + finalLen) == ciphertextLen;
    }
    EVP_CIPHER_CTX_free(context);
    if (!ok && plaintext != nullptr && plaintextCapacity > 0) {
        OPENSSL_cleanse(plaintext,
                        std::min(ciphertextLen, plaintextCapacity));
    }
    return ok;
}

} // namespace utc
