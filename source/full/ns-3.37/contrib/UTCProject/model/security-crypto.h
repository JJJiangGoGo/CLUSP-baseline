#ifndef UTC_SECURITY_CRYPTO_H
#define UTC_SECURITY_CRYPTO_H

#include <array>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <vector>

namespace utc {

using SecurityKey256 = std::array<uint8_t, 32>;
using SecurityTag128 = std::array<uint8_t, 16>;
using SecurityDigest256 = std::array<uint8_t, 32>;

class SecurityCrypto {
public:
    static constexpr uint32_t TRAFFIC_TAG_SIZE = 16;

    static SecurityDigest256 Sha256(const uint8_t* data, std::size_t len)
    {
        Sha256Context ctx;
        Sha256Init(ctx);
        Sha256Update(ctx, data, len);
        SecurityDigest256 digest{};
        Sha256Final(ctx, digest.data());
        return digest;
    }

    static SecurityDigest256 HmacSha256(const uint8_t* key,
                                        std::size_t keyLen,
                                        const uint8_t* data,
                                        std::size_t len)
    {
        std::array<uint8_t, 64> keyBlock{};
        if (keyLen > keyBlock.size()) {
            const SecurityDigest256 hashed = Sha256(key, keyLen);
            std::copy(hashed.begin(), hashed.end(), keyBlock.begin());
        }
        else if (key != nullptr && keyLen > 0) {
            std::memcpy(keyBlock.data(), key, keyLen);
        }

        std::array<uint8_t, 64> innerPad{};
        std::array<uint8_t, 64> outerPad{};
        for (std::size_t i = 0; i < keyBlock.size(); ++i) {
            innerPad[i] = static_cast<uint8_t>(keyBlock[i] ^ 0x36u);
            outerPad[i] = static_cast<uint8_t>(keyBlock[i] ^ 0x5cu);
        }

        Sha256Context inner;
        Sha256Init(inner);
        Sha256Update(inner, innerPad.data(), innerPad.size());
        Sha256Update(inner, data, len);
        SecurityDigest256 innerDigest{};
        Sha256Final(inner, innerDigest.data());

        Sha256Context outer;
        Sha256Init(outer);
        Sha256Update(outer, outerPad.data(), outerPad.size());
        Sha256Update(outer, innerDigest.data(), innerDigest.size());
        SecurityDigest256 result{};
        Sha256Final(outer, result.data());
        return result;
    }

    static SecurityDigest256 HmacSha256(const SecurityKey256& key,
                                        const uint8_t* data,
                                        std::size_t len)
    {
        return HmacSha256(key.data(), key.size(), data, len);
    }

    static SecurityKey256 HkdfSha256(const SecurityKey256& inputKey,
                                     const uint8_t* salt,
                                     std::size_t saltLen,
                                     const uint8_t* info,
                                     std::size_t infoLen)
    {
        const SecurityDigest256 prk = HmacSha256(
            salt, saltLen, inputKey.data(), inputKey.size());
        std::vector<uint8_t> expandInput;
        expandInput.reserve(infoLen + 1);
        if (info != nullptr && infoLen > 0) {
            expandInput.insert(expandInput.end(), info, info + infoLen);
        }
        expandInput.push_back(0x01u);
        const SecurityDigest256 okm = HmacSha256(
            prk.data(), prk.size(), expandInput.data(), expandInput.size());
        SecurityKey256 result{};
        std::copy(okm.begin(), okm.end(), result.begin());
        return result;
    }

    static SecurityKey256 DeriveSessionKey(const SecurityKey256& rootKey,
                                           uint32_t serialNum,
                                           uint16_t networkId,
                                           uint16_t nodeId,
                                           uint64_t clientNonce,
                                           uint64_t serverNonce)
    {
        std::array<uint8_t, 16> salt{};
        Store64Le(salt.data(), clientNonce);
        Store64Le(salt.data() + 8, serverNonce);

        const char label[] = "CLUSP-SESSION";
        std::vector<uint8_t> context(label, label + sizeof(label) - 1);
        Append32Le(context, serialNum);
        Append16Le(context, networkId);
        Append16Le(context, nodeId);
        return HkdfSha256(rootKey,
                          salt.data(), salt.size(),
                          context.data(), context.size());
    }

    static SecurityTag128 ComputeClientProof(
        const SecurityKey256& rootKey,
        uint32_t serialNum,
        uint16_t networkId,
        uint8_t profileVersion,
        uint8_t protocolVersion,
        uint8_t supportedBandMask,
        uint8_t maxMcs,
        uint8_t maxPower,
        uint8_t capabilityFlags,
        uint64_t clientNonce,
        uint64_t serverNonce,
        uint16_t nodeId)
    {
        std::vector<uint8_t> transcript;
        const char label[] = "CLUSP-CLIENT-AUTH";
        transcript.insert(transcript.end(), label, label + sizeof(label) - 1);
        Append32Le(transcript, serialNum);
        Append16Le(transcript, networkId);
        transcript.push_back(profileVersion);
        transcript.push_back(protocolVersion);
        transcript.push_back(supportedBandMask);
        transcript.push_back(maxMcs);
        transcript.push_back(maxPower);
        transcript.push_back(capabilityFlags);
        Append64Le(transcript, clientNonce);
        Append64Le(transcript, serverNonce);
        Append16Le(transcript, nodeId);
        return TruncateTag(HmacSha256(rootKey, transcript.data(), transcript.size()));
    }

    static SecurityTag128 ComputeServerProof(
        const SecurityKey256& sessionKey,
        uint32_t serialNum,
        uint16_t networkId,
        uint16_t nodeId,
        uint64_t clientNonce,
        uint64_t serverNonce,
        const SecurityKey256& wrappedRelayTrafficKey)
    {
        std::vector<uint8_t> transcript;
        const char label[] = "CLUSP-SERVER-AUTH";
        transcript.insert(transcript.end(), label, label + sizeof(label) - 1);
        Append32Le(transcript, serialNum);
        Append16Le(transcript, networkId);
        Append16Le(transcript, nodeId);
        Append64Le(transcript, clientNonce);
        Append64Le(transcript, serverNonce);
        transcript.insert(transcript.end(),
                          wrappedRelayTrafficKey.begin(),
                          wrappedRelayTrafficKey.end());
        return TruncateTag(HmacSha256(sessionKey,
                                      transcript.data(), transcript.size()));
    }

    static SecurityKey256 WrapRelayTrafficKey(
        const SecurityKey256& relayTrafficKey,
        const SecurityKey256& sessionKey,
        uint64_t clientNonce,
        uint64_t serverNonce)
    {
        SecurityKey256 wrapped = relayTrafficKey;
        std::array<uint8_t, 12> nonce{};
        Store64Le(nonce.data(), serverNonce);
        Store32Le(nonce.data() + 8,
                  static_cast<uint32_t>(clientNonce & 0xffffffffu));
        ChaCha20Xor(wrapped.data(), wrapped.size(), sessionKey, nonce, 7);
        return wrapped;
    }

    static SecurityKey256 UnwrapRelayTrafficKey(
        const SecurityKey256& wrappedRelayTrafficKey,
        const SecurityKey256& sessionKey,
        uint64_t clientNonce,
        uint64_t serverNonce)
    {
        return WrapRelayTrafficKey(wrappedRelayTrafficKey,
                                   sessionKey,
                                   clientNonce,
                                   serverNonce);
    }

    static uint64_t MakeNonce64(const SecurityKey256& key,
                                uint32_t serialNum,
                                uint64_t timeUs,
                                uint32_t counter,
                                uint32_t domain)
    {
        std::array<uint8_t, 20> input{};
        Store32Le(input.data(), serialNum);
        Store64Le(input.data() + 4, timeUs);
        Store32Le(input.data() + 12, counter);
        Store32Le(input.data() + 16, domain);
        const SecurityDigest256 digest = HmacSha256(
            key, input.data(), input.size());
        uint64_t value = Load64Le(digest.data());
        return value == 0 ? 1 : value;
    }

    static bool SealTraffic(uint8_t* buffer,
                            uint32_t totalLen,
                            uint32_t plaintextLen,
                            const SecurityKey256& sessionKey,
                            uint16_t nodeId,
                            uint8_t taskType,
                            uint8_t version,
                            uint64_t timestamp,
                            uint32_t sequence)
    {
        if (buffer == nullptr ||
            plaintextLen + TRAFFIC_TAG_SIZE != totalLen) {
            return false;
        }
        const std::array<uint8_t, 12> nonce = BuildTrafficNonce(
            timestamp, sequence);
        ChaCha20Xor(buffer, plaintextLen, sessionKey, nonce, 1);
        const SecurityTag128 tag = ComputeTrafficTag(
            buffer, plaintextLen, sessionKey, nodeId, taskType,
            version, timestamp, sequence);
        std::memcpy(buffer + plaintextLen, tag.data(), tag.size());
        return true;
    }

    static bool OpenTraffic(uint8_t* buffer,
                            uint32_t totalLen,
                            uint32_t plaintextLen,
                            const SecurityKey256& sessionKey,
                            uint16_t nodeId,
                            uint8_t taskType,
                            uint8_t version,
                            uint64_t timestamp,
                            uint32_t sequence)
    {
        if (buffer == nullptr ||
            plaintextLen + TRAFFIC_TAG_SIZE != totalLen) {
            return false;
        }
        const SecurityTag128 expected = ComputeTrafficTag(
            buffer, plaintextLen, sessionKey, nodeId, taskType,
            version, timestamp, sequence);
        if (!ConstantTimeEqual(expected.data(),
                               buffer + plaintextLen,
                               expected.size())) {
            return false;
        }
        const std::array<uint8_t, 12> nonce = BuildTrafficNonce(
            timestamp, sequence);
        ChaCha20Xor(buffer, plaintextLen, sessionKey, nonce, 1);
        return true;
    }

    static bool ConstantTimeEqual(const uint8_t* lhs,
                                  const uint8_t* rhs,
                                  std::size_t len)
    {
        if (lhs == nullptr || rhs == nullptr) {
            return false;
        }
        uint8_t diff = 0;
        for (std::size_t i = 0; i < len; ++i) {
            diff |= static_cast<uint8_t>(lhs[i] ^ rhs[i]);
        }
        return diff == 0;
    }

private:
    struct Sha256Context {
        std::array<uint8_t, 64> data{};
        uint32_t datalen = 0;
        uint64_t bitlen = 0;
        std::array<uint32_t, 8> state{};
    };

    static constexpr std::array<uint32_t, 64> SHA_K = {{
        0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,
        0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
        0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,
        0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
        0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,
        0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
        0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,
        0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
        0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,
        0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
        0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,
        0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
        0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,
        0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
        0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,
        0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
    }};

    static uint32_t Rotr32(uint32_t x, uint32_t n)
    {
        return (x >> n) | (x << (32u - n));
    }

    static void Sha256Transform(Sha256Context& ctx, const uint8_t data[64])
    {
        uint32_t m[64]{};
        for (uint32_t i = 0, j = 0; i < 16; ++i, j += 4) {
            m[i] = (static_cast<uint32_t>(data[j]) << 24) |
                   (static_cast<uint32_t>(data[j + 1]) << 16) |
                   (static_cast<uint32_t>(data[j + 2]) << 8) |
                   static_cast<uint32_t>(data[j + 3]);
        }
        for (uint32_t i = 16; i < 64; ++i) {
            const uint32_t s0 = Rotr32(m[i - 15], 7) ^
                                Rotr32(m[i - 15], 18) ^
                                (m[i - 15] >> 3);
            const uint32_t s1 = Rotr32(m[i - 2], 17) ^
                                Rotr32(m[i - 2], 19) ^
                                (m[i - 2] >> 10);
            m[i] = m[i - 16] + s0 + m[i - 7] + s1;
        }

        uint32_t a = ctx.state[0];
        uint32_t b = ctx.state[1];
        uint32_t c = ctx.state[2];
        uint32_t d = ctx.state[3];
        uint32_t e = ctx.state[4];
        uint32_t f = ctx.state[5];
        uint32_t g = ctx.state[6];
        uint32_t h = ctx.state[7];

        for (uint32_t i = 0; i < 64; ++i) {
            const uint32_t s1 = Rotr32(e, 6) ^ Rotr32(e, 11) ^ Rotr32(e, 25);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t temp1 = h + s1 + ch + SHA_K[i] + m[i];
            const uint32_t s0 = Rotr32(a, 2) ^ Rotr32(a, 13) ^ Rotr32(a, 22);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t temp2 = s0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + temp1;
            d = c;
            c = b;
            b = a;
            a = temp1 + temp2;
        }

        ctx.state[0] += a;
        ctx.state[1] += b;
        ctx.state[2] += c;
        ctx.state[3] += d;
        ctx.state[4] += e;
        ctx.state[5] += f;
        ctx.state[6] += g;
        ctx.state[7] += h;
    }

    static void Sha256Init(Sha256Context& ctx)
    {
        ctx.datalen = 0;
        ctx.bitlen = 0;
        ctx.state = {{
            0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
            0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
        }};
    }

    static void Sha256Update(Sha256Context& ctx,
                             const uint8_t* data,
                             std::size_t len)
    {
        if (data == nullptr || len == 0) {
            return;
        }
        for (std::size_t i = 0; i < len; ++i) {
            ctx.data[ctx.datalen++] = data[i];
            if (ctx.datalen == 64) {
                Sha256Transform(ctx, ctx.data.data());
                ctx.bitlen += 512;
                ctx.datalen = 0;
            }
        }
    }

    static void Sha256Final(Sha256Context& ctx, uint8_t hash[32])
    {
        uint32_t i = ctx.datalen;
        ctx.data[i++] = 0x80u;
        if (i > 56) {
            while (i < 64) {
                ctx.data[i++] = 0;
            }
            Sha256Transform(ctx, ctx.data.data());
            i = 0;
        }
        while (i < 56) {
            ctx.data[i++] = 0;
        }
        ctx.bitlen += static_cast<uint64_t>(ctx.datalen) * 8u;
        for (uint32_t byte = 0; byte < 8; ++byte) {
            ctx.data[63 - byte] = static_cast<uint8_t>(
                (ctx.bitlen >> (byte * 8u)) & 0xffu);
        }
        Sha256Transform(ctx, ctx.data.data());
        for (uint32_t word = 0; word < 8; ++word) {
            hash[word * 4] = static_cast<uint8_t>(ctx.state[word] >> 24);
            hash[word * 4 + 1] = static_cast<uint8_t>(ctx.state[word] >> 16);
            hash[word * 4 + 2] = static_cast<uint8_t>(ctx.state[word] >> 8);
            hash[word * 4 + 3] = static_cast<uint8_t>(ctx.state[word]);
        }
    }

    static uint32_t Load32Le(const uint8_t* p)
    {
        return static_cast<uint32_t>(p[0]) |
               (static_cast<uint32_t>(p[1]) << 8) |
               (static_cast<uint32_t>(p[2]) << 16) |
               (static_cast<uint32_t>(p[3]) << 24);
    }

    static uint64_t Load64Le(const uint8_t* p)
    {
        uint64_t value = 0;
        for (uint32_t i = 0; i < 8; ++i) {
            value |= static_cast<uint64_t>(p[i]) << (8u * i);
        }
        return value;
    }

    static void Store16Le(uint8_t* p, uint16_t value)
    {
        p[0] = static_cast<uint8_t>(value);
        p[1] = static_cast<uint8_t>(value >> 8);
    }

    static void Store32Le(uint8_t* p, uint32_t value)
    {
        for (uint32_t i = 0; i < 4; ++i) {
            p[i] = static_cast<uint8_t>(value >> (8u * i));
        }
    }

    static void Store64Le(uint8_t* p, uint64_t value)
    {
        for (uint32_t i = 0; i < 8; ++i) {
            p[i] = static_cast<uint8_t>(value >> (8u * i));
        }
    }

    static void Append16Le(std::vector<uint8_t>& out, uint16_t value)
    {
        uint8_t bytes[2];
        Store16Le(bytes, value);
        out.insert(out.end(), bytes, bytes + 2);
    }

    static void Append32Le(std::vector<uint8_t>& out, uint32_t value)
    {
        uint8_t bytes[4];
        Store32Le(bytes, value);
        out.insert(out.end(), bytes, bytes + 4);
    }

    static void Append64Le(std::vector<uint8_t>& out, uint64_t value)
    {
        uint8_t bytes[8];
        Store64Le(bytes, value);
        out.insert(out.end(), bytes, bytes + 8);
    }

    static SecurityTag128 TruncateTag(const SecurityDigest256& digest)
    {
        SecurityTag128 tag{};
        std::copy_n(digest.begin(), tag.size(), tag.begin());
        return tag;
    }

    static uint32_t Rotl32(uint32_t value, uint32_t shift)
    {
        return (value << shift) | (value >> (32u - shift));
    }

    static void QuarterRound(uint32_t& a,
                             uint32_t& b,
                             uint32_t& c,
                             uint32_t& d)
    {
        a += b; d ^= a; d = Rotl32(d, 16);
        c += d; b ^= c; b = Rotl32(b, 12);
        a += b; d ^= a; d = Rotl32(d, 8);
        c += d; b ^= c; b = Rotl32(b, 7);
    }

    static void ChaCha20Block(const SecurityKey256& key,
                              uint32_t counter,
                              const std::array<uint8_t, 12>& nonce,
                              uint8_t output[64])
    {
        uint32_t state[16] = {
            0x61707865u, 0x3320646eu, 0x79622d32u, 0x6b206574u,
            Load32Le(key.data()), Load32Le(key.data() + 4),
            Load32Le(key.data() + 8), Load32Le(key.data() + 12),
            Load32Le(key.data() + 16), Load32Le(key.data() + 20),
            Load32Le(key.data() + 24), Load32Le(key.data() + 28),
            counter,
            Load32Le(nonce.data()), Load32Le(nonce.data() + 4),
            Load32Le(nonce.data() + 8)
        };
        uint32_t working[16];
        std::copy(std::begin(state), std::end(state), std::begin(working));
        for (uint32_t round = 0; round < 10; ++round) {
            QuarterRound(working[0], working[4], working[8], working[12]);
            QuarterRound(working[1], working[5], working[9], working[13]);
            QuarterRound(working[2], working[6], working[10], working[14]);
            QuarterRound(working[3], working[7], working[11], working[15]);
            QuarterRound(working[0], working[5], working[10], working[15]);
            QuarterRound(working[1], working[6], working[11], working[12]);
            QuarterRound(working[2], working[7], working[8], working[13]);
            QuarterRound(working[3], working[4], working[9], working[14]);
        }
        for (uint32_t i = 0; i < 16; ++i) {
            Store32Le(output + i * 4, working[i] + state[i]);
        }
    }

    static void ChaCha20Xor(uint8_t* data,
                            uint32_t len,
                            const SecurityKey256& key,
                            const std::array<uint8_t, 12>& nonce,
                            uint32_t initialCounter)
    {
        uint32_t offset = 0;
        uint32_t counter = initialCounter;
        while (offset < len) {
            uint8_t block[64];
            ChaCha20Block(key, counter++, nonce, block);
            const uint32_t blockLen = std::min<uint32_t>(64, len - offset);
            for (uint32_t i = 0; i < blockLen; ++i) {
                data[offset + i] ^= block[i];
            }
            offset += blockLen;
        }
    }

    static std::array<uint8_t, 12> BuildTrafficNonce(uint64_t timestamp,
                                                     uint32_t sequence)
    {
        std::array<uint8_t, 12> nonce{};
        Store64Le(nonce.data(), timestamp);
        Store32Le(nonce.data() + 8, sequence);
        return nonce;
    }

    static SecurityTag128 ComputeTrafficTag(
        const uint8_t* ciphertext,
        uint32_t ciphertextLen,
        const SecurityKey256& sessionKey,
        uint16_t nodeId,
        uint8_t taskType,
        uint8_t version,
        uint64_t timestamp,
        uint32_t sequence)
    {
        std::vector<uint8_t> macInput;
        const char label[] = "CLUSP-TRAFFIC-ETM";
        macInput.insert(macInput.end(), label, label + sizeof(label) - 1);
        Append16Le(macInput, nodeId);
        macInput.push_back(taskType);
        macInput.push_back(version);
        Append64Le(macInput, timestamp);
        Append32Le(macInput, sequence);
        Append32Le(macInput, ciphertextLen);
        if (ciphertext != nullptr && ciphertextLen > 0) {
            macInput.insert(macInput.end(),
                            ciphertext,
                            ciphertext + ciphertextLen);
        }
        const SecurityDigest256 digest = HmacSha256(
            sessionKey, macInput.data(), macInput.size());
        return TruncateTag(digest);
    }
};

class ReplayWindow {
public:
    bool CheckAndMark(uint32_t sequence)
    {
        if (!m_initialized) {
            m_initialized = true;
            m_highest = sequence;
            m_bitmap = 1u;
            return true;
        }
        // RFC-1982-style serial arithmetic.  A forward distance smaller than
        // half the 32-bit sequence space is newer, including the transition
        // UINT32_MAX -> 0/1.  This keeps the 64-packet replay bitmap valid
        // across wire-counter wrap instead of permanently rejecting traffic.
        const uint32_t forward = sequence - m_highest;
        if (forward != 0 && forward < 0x80000000u) {
            const uint32_t shift = forward;
            if (shift >= 64) {
                m_bitmap = 0;
            }
            else {
                m_bitmap <<= shift;
            }
            m_bitmap |= 1u;
            m_highest = sequence;
            return true;
        }
        const uint32_t delta = m_highest - sequence;
        if (delta >= 64) {
            return false;
        }
        const uint64_t mask = static_cast<uint64_t>(1) << delta;
        if ((m_bitmap & mask) != 0) {
            return false;
        }
        m_bitmap |= mask;
        return true;
    }

    void Reset()
    {
        m_initialized = false;
        m_highest = 0;
        m_bitmap = 0;
    }

private:
    bool m_initialized = false;
    uint32_t m_highest = 0;
    uint64_t m_bitmap = 0;
};

} // namespace utc

#endif // UTC_SECURITY_CRYPTO_H
