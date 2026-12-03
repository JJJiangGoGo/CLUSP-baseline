#ifndef UTC_CRYPTO_MANAGER_H
#define UTC_CRYPTO_MANAGER_H

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>

#include "buffer-config.h"
#include "security-crypto.h"
#include "utc-thresholds.h"

namespace utc
{

//==============================================================================
// 业务明文格式
//==============================================================================
#pragma pack(push, 1)
struct BusinessPayloadHeader
{
    uint64_t generationTimeUs;
    uint32_t magic;
    uint16_t sourceNodeId;
    uint8_t taskType;
    uint8_t taskVersion;
    uint32_t sequence;

    static constexpr uint32_t GetSize() { return 20; }
};
#pragma pack(pop)

static_assert(BusinessPayloadHeader::GetSize() == sizeof(BusinessPayloadHeader),
              "BusinessPayloadHeader size mismatch");

inline bool BuildBusinessPayload(uint8_t* output,
                                 uint32_t outputLen,
                                 uint64_t generationTimeUs,
                                 uint16_t sourceNodeId,
                                 uint8_t taskType,
                                 uint8_t taskVersion,
                                 uint32_t sequence)
{
    if (output == nullptr || outputLen < BusinessPayloadHeader::GetSize()) {
        return false;
    }
    BusinessPayloadHeader header{};
    header.generationTimeUs = generationTimeUs;
    header.magic = UtcThresholds::BUSINESS_PAYLOAD_MAGIC;
    header.sourceNodeId = sourceNodeId;
    header.taskType = taskType;
    header.taskVersion = taskVersion;
    header.sequence = sequence;
    std::memcpy(output, &header, sizeof(header));
    for (uint32_t i = BusinessPayloadHeader::GetSize(); i < outputLen; ++i) {
        output[i] = static_cast<uint8_t>(
            (static_cast<uint32_t>(sourceNodeId) + sequence + i) & 0xFFu);
    }
    return true;
}

inline bool ValidateBusinessPayload(const uint8_t* data,
                                    uint32_t len,
                                    uint16_t expectedSourceNodeId,
                                    uint8_t expectedTaskType,
                                    uint8_t expectedTaskVersion,
                                    uint32_t expectedSequence,
                                    uint64_t* generationTimeUs = nullptr)
{
    if (data == nullptr || len < BusinessPayloadHeader::GetSize()) {
        return false;
    }
    BusinessPayloadHeader header{};
    std::memcpy(&header, data, sizeof(header));
    if (header.magic != UtcThresholds::BUSINESS_PAYLOAD_MAGIC ||
        header.sourceNodeId != expectedSourceNodeId ||
        header.taskType != expectedTaskType ||
        header.taskVersion != expectedTaskVersion ||
        header.sequence != expectedSequence) {
        return false;
    }
    for (uint32_t i = BusinessPayloadHeader::GetSize(); i < len; ++i) {
        const uint8_t expected = static_cast<uint8_t>(
            (static_cast<uint32_t>(expectedSourceNodeId) +
             expectedSequence + i) & 0xFFu);
        if (data[i] != expected) {
            return false;
        }
    }
    if (generationTimeUs != nullptr) {
        *generationTimeUs = header.generationTimeUs;
    }
    return true;
}

//==============================================================================
// Authenticated traffic protection
//
// Fixed wire payload stays 300 bytes to preserve the existing PHY/coding
// configuration. 284 bytes are encrypted application plaintext and the final
// 16 bytes carry a truncated HMAC-SHA256 authentication tag.
//
// Encryption: ChaCha20 (256-bit per-node session key)
// Integrity: HMAC-SHA256, encrypt-then-MAC, 128-bit transmitted tag
// Nonce: timestamp(64) || packet-sequence(32)
// Replay protection: per-source 64-packet sliding window
//==============================================================================
class CryptoManager
{
public:
    static constexpr uint32_t AUTH_TAG_SIZE = SecurityCrypto::TRAFFIC_TAG_SIZE;
    static constexpr uint32_t WIRE_PAYLOAD_SIZE = BufferConfig::MAX_PAYLOAD_SIZE;
    static constexpr uint32_t PLAINTEXT_PAYLOAD_SIZE =
        WIRE_PAYLOAD_SIZE - AUTH_TAG_SIZE;

    bool Encrypt(uint8_t* data,
                 uint32_t len,
                 const SecurityKey256& sessionKey,
                 uint16_t nodeId,
                 uint8_t taskType,
                 uint8_t version,
                 uint64_t timestamp,
                 uint32_t sequence)
    {
        const bool ok = SecurityCrypto::SealTraffic(
            data, len, PLAINTEXT_PAYLOAD_SIZE, sessionKey,
            nodeId, taskType, version, timestamp, sequence);
        if (ok) {
            ++m_encryptCalls;
            m_encryptBytes += len;
        }
        return ok;
    }

    bool Decrypt(uint8_t* data,
                 uint32_t len,
                 const SecurityKey256& sessionKey,
                 uint16_t nodeId,
                 uint8_t taskType,
                 uint8_t version,
                 uint64_t timestamp,
                 uint32_t sequence,
                 uint64_t receiveTimeUs = 0)
    {
        if (receiveTimeUs != 0 &&
            (timestamp > receiveTimeUs +
                             UtcThresholds::SESSION_TRAFFIC_MAX_FUTURE_SKEW_US ||
             (receiveTimeUs >= timestamp &&
              receiveTimeUs - timestamp >
                  UtcThresholds::SESSION_TRAFFIC_MAX_AGE_US))) {
            ++m_freshnessRejects;
            return false;
        }
        if (!SecurityCrypto::OpenTraffic(
                data, len, PLAINTEXT_PAYLOAD_SIZE, sessionKey,
                nodeId, taskType, version, timestamp, sequence)) {
            ++m_authTagFailures;
            return false;
        }
        ReplayWindow& window = m_replayWindows[nodeId];
        if (!window.CheckAndMark(sequence)) {
            ++m_replayRejects;
            return false;
        }
        ++m_decryptCalls;
        m_decryptBytes += len;
        ++m_authTagSuccesses;
        return true;
    }

    static void RecordValidation(bool success)
    {
        if (success) ++m_validationSuccesses;
        else ++m_validationFailures;
    }

    static void RecordOpaqueRelayForward() { ++m_opaqueRelayForwards; }
    static void RecordSessionKeyInstalled() { ++m_sessionKeysInstalled; }
    static void RecordAuthenticationChallenge() { ++m_authChallenges; }
    static void RecordAuthenticationSuccess() { ++m_authSuccesses; }
    static void RecordAuthenticationFailure() { ++m_authFailures; }
    static void RecordProfileRejected() { ++m_profileRejects; }

    static void ResetStatistics()
    {
        m_encryptCalls = 0;
        m_decryptCalls = 0;
        m_encryptBytes = 0;
        m_decryptBytes = 0;
        m_validationSuccesses = 0;
        m_validationFailures = 0;
        m_opaqueRelayForwards = 0;
        m_sessionKeysInstalled = 0;
        m_authChallenges = 0;
        m_authSuccesses = 0;
        m_authFailures = 0;
        m_profileRejects = 0;
        m_authTagSuccesses = 0;
        m_authTagFailures = 0;
        m_replayRejects = 0;
        m_freshnessRejects = 0;
        m_replayWindows.clear();
    }

    static uint64_t GetAuthenticationSuccesses() { return m_authSuccesses; }
    static uint64_t GetAuthenticationFailures() { return m_authFailures; }
    static uint64_t GetAuthTagFailures() { return m_authTagFailures; }
    static uint64_t GetReplayRejects() { return m_replayRejects; }
    static uint64_t GetFreshnessRejects() { return m_freshnessRejects; }

    static void PrintStatistics()
    {
        const uint64_t validationTotal =
            m_validationSuccesses + m_validationFailures;
        const double successRate = validationTotal > 0
            ? static_cast<double>(m_validationSuccesses) /
                  static_cast<double>(validationTotal) * 100.0
            : 0.0;

        std::printf("\n==================== 安全接入与密码统计 ====================\n");
        std::printf("预烧录根密钥: 每UAV 256-bit，空口不传输\n");
        std::printf("身份认证: Challenge-Response + HMAC-SHA256\n");
        std::printf("会话密钥: HKDF-SHA256派生，每节点独立256-bit SessionKey\n");
        std::printf("业务保护: ChaCha20 + HMAC-SHA256 Encrypt-then-MAC (128-bit tag)\n");
        std::printf("认证挑战/成功/失败: %llu/%llu/%llu\n",
            static_cast<unsigned long long>(m_authChallenges),
            static_cast<unsigned long long>(m_authSuccesses),
            static_cast<unsigned long long>(m_authFailures));
        std::printf("预烧录Profile拒绝: %llu\n",
            static_cast<unsigned long long>(m_profileRejects));
        std::printf("会话密钥安装节点: %llu\n",
            static_cast<unsigned long long>(m_sessionKeysInstalled));
        std::printf("发送端加密调用/字节: %llu/%llu\n",
            static_cast<unsigned long long>(m_encryptCalls),
            static_cast<unsigned long long>(m_encryptBytes));
        std::printf("最终接收端认证解密调用/字节: %llu/%llu\n",
            static_cast<unsigned long long>(m_decryptCalls),
            static_cast<unsigned long long>(m_decryptBytes));
        std::printf("业务认证标签成功/失败: %llu/%llu\n",
            static_cast<unsigned long long>(m_authTagSuccesses),
            static_cast<unsigned long long>(m_authTagFailures));
        std::printf("重放拒绝: %llu\n",
            static_cast<unsigned long long>(m_replayRejects));
        std::printf("过期/超前时间戳拒绝: %llu\n",
            static_cast<unsigned long long>(m_freshnessRejects));
        std::printf("解密后明文验证成功/失败: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(m_validationSuccesses),
            static_cast<unsigned long long>(m_validationFailures),
            successRate);
        std::printf("中心透明转发加密负载: %llu\n",
            static_cast<unsigned long long>(m_opaqueRelayForwards));
        std::printf("中心转发是否解密UAV间业务负载: 否\n");
        std::printf("============================================================\n");
    }

private:
    inline static uint64_t m_encryptCalls = 0;
    inline static uint64_t m_decryptCalls = 0;
    inline static uint64_t m_encryptBytes = 0;
    inline static uint64_t m_decryptBytes = 0;
    inline static uint64_t m_validationSuccesses = 0;
    inline static uint64_t m_validationFailures = 0;
    inline static uint64_t m_opaqueRelayForwards = 0;
    inline static uint64_t m_sessionKeysInstalled = 0;
    inline static uint64_t m_authChallenges = 0;
    inline static uint64_t m_authSuccesses = 0;
    inline static uint64_t m_authFailures = 0;
    inline static uint64_t m_profileRejects = 0;
    inline static uint64_t m_authTagSuccesses = 0;
    inline static uint64_t m_authTagFailures = 0;
    inline static uint64_t m_replayRejects = 0;
    inline static uint64_t m_freshnessRejects = 0;
    inline static std::map<uint16_t, ReplayWindow> m_replayWindows;
};

} // namespace utc

#endif // UTC_CRYPTO_MANAGER_H
