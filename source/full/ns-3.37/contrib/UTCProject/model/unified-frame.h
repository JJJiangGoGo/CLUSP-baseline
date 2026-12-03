// unified-frame.h
#ifndef UNIFIED_FRAME_H
#define UNIFIED_FRAME_H

#include <cstdint>
#include <cstring>
#include <vector>
#include <algorithm>
#include <cstdio>
#include "buffer-config.h"
#include "crc-check.h"
#include "uav-common.h"
#include "utc-thresholds.h"
#include "security-crypto.h"
#include "flow-key-security.h"



namespace utc {

//==============================================================================
// 广播地址
//==============================================================================
constexpr uint16_t BROADCAST_NODE_ID = 0;

//==============================================================================
// 一体化帧类型
//==============================================================================
enum UnifiedFrameType : uint8_t {
    FRAME_TYPE_BCN_NAV = 0,        // 信标+导航+控制+数据（下行广播）
    FRAME_TYPE_DATA_REPORT = 1,    // 数据上报+测量（上行）
    FRAME_TYPE_DATA_FORWARD = 2,   // 数据转发（中心→UAV）
    FRAME_TYPE_ACCESS_REQ = 3,     // 接入请求（上行）
    FRAME_TYPE_ACCESS_ACCEPT = 4,  // 接入接受（下行）
    FRAME_TYPE_ACCESS_CHALLENGE = 5, // 接入挑战（下行）
    FRAME_TYPE_ACCESS_AUTH = 6,      // 接入认证响应（上行）
    FRAME_TYPE_FLOW_KEY_UPLINK = 7,  // FlowKey握手（UAV→中心）
    FRAME_TYPE_FLOW_KEY_DOWNLINK = 8,// FlowKey握手（中心→UAV）
    FRAME_TYPE_BUSINESS_ACK_UPLINK = 9,
    FRAME_TYPE_BUSINESS_ACK_DOWNLINK = 10,
};

#pragma pack(push, 1)

//==============================================================================
// 安全接入帧
//
// RootKey永不通过空口发送。ACCESS_REQ声明预烧录身份/能力并携带客户端
// nonce；中心返回challenge；UAV用RootKey计算HMAC证明；双方再通过
// HKDF-SHA256独立派生256-bit SessionKey，SessionKey本身也不下发。
//==============================================================================
struct AccessReqPayload {
    uint32_t serialNum;
    uint16_t networkId;
    uint8_t profileVersion;
    uint8_t protocolVersion;
    uint8_t supportedBandMask;
    uint8_t capMcs;
    uint8_t maxPower;
    uint8_t defaultAccessChannel;
    uint8_t capabilityFlags;
    uint64_t clientNonce;

    static constexpr uint16_t GetSize() { return 21; }

    void ToBuffer(uint8_t* buf) const {
        memcpy(buf, &serialNum, 4);
        memcpy(buf + 4, &networkId, 2);
        buf[6] = profileVersion;
        buf[7] = protocolVersion;
        buf[8] = supportedBandMask;
        buf[9] = capMcs;
        buf[10] = maxPower;
        buf[11] = defaultAccessChannel;
        buf[12] = capabilityFlags;
        memcpy(buf + 13, &clientNonce, 8);
    }

    void FromBuffer(const uint8_t* buf) {
        memcpy(&serialNum, buf, 4);
        memcpy(&networkId, buf + 4, 2);
        profileVersion = buf[6];
        protocolVersion = buf[7];
        supportedBandMask = buf[8];
        capMcs = buf[9];
        maxPower = buf[10];
        defaultAccessChannel = buf[11];
        capabilityFlags = buf[12];
        memcpy(&clientNonce, buf + 13, 8);
    }
};

struct AccessChallengePayload {
    uint16_t nodeId;
    uint32_t serialNum;
    uint16_t networkId;
    uint64_t clientNonce;
    uint64_t serverNonce;

    static constexpr uint16_t GetSize() { return 24; }

    void ToBuffer(uint8_t* buf) const {
        memcpy(buf, &nodeId, 2);
        memcpy(buf + 2, &serialNum, 4);
        memcpy(buf + 6, &networkId, 2);
        memcpy(buf + 8, &clientNonce, 8);
        memcpy(buf + 16, &serverNonce, 8);
    }

    void FromBuffer(const uint8_t* buf) {
        memcpy(&nodeId, buf, 2);
        memcpy(&serialNum, buf + 2, 4);
        memcpy(&networkId, buf + 6, 2);
        memcpy(&clientNonce, buf + 8, 8);
        memcpy(&serverNonce, buf + 16, 8);
    }
};

struct AccessAuthPayload {
    uint16_t nodeId;
    uint32_t serialNum;
    uint64_t clientNonce;
    uint64_t serverNonce;
    SecurityTag128 clientProof{};

    static constexpr uint16_t GetSize() { return 38; }

    void ToBuffer(uint8_t* buf) const {
        memcpy(buf, &nodeId, 2);
        memcpy(buf + 2, &serialNum, 4);
        memcpy(buf + 6, &clientNonce, 8);
        memcpy(buf + 14, &serverNonce, 8);
        memcpy(buf + 22, clientProof.data(), clientProof.size());
    }

    void FromBuffer(const uint8_t* buf) {
        memcpy(&nodeId, buf, 2);
        memcpy(&serialNum, buf + 2, 4);
        memcpy(&clientNonce, buf + 6, 8);
        memcpy(&serverNonce, buf + 14, 8);
        memcpy(clientProof.data(), buf + 22, clientProof.size());
    }
};

struct AccessAcceptPayload {
    uint16_t nodeId;
    uint32_t serialNum;
    SecurityKey256 wrappedRelayTrafficKey{};
    SecurityTag128 serverProof{};
    uint8_t defaultPower;
    uint8_t initialTask;
    uint8_t taskVersion;
    uint8_t reserved;

    static constexpr uint16_t GetSize() { return 58; }

    void ToBuffer(uint8_t* buf) const {
        memcpy(buf, &nodeId, 2);
        memcpy(buf + 2, &serialNum, 4);
        memcpy(buf + 6, wrappedRelayTrafficKey.data(),
               wrappedRelayTrafficKey.size());
        memcpy(buf + 38, serverProof.data(), serverProof.size());
        buf[54] = defaultPower;
        buf[55] = initialTask;
        buf[56] = taskVersion;
        buf[57] = reserved;
    }

    void FromBuffer(const uint8_t* buf) {
        memcpy(&nodeId, buf, 2);
        memcpy(&serialNum, buf + 2, 4);
        memcpy(wrappedRelayTrafficKey.data(), buf + 6,
               wrappedRelayTrafficKey.size());
        memcpy(serverProof.data(), buf + 38, serverProof.size());
        defaultPower = buf[54];
        initialTask = buf[55];
        taskVersion = buf[56];
        reserved = buf[57];
    }
};

//==============================================================================
// 按需端到端FlowKey握手控制消息
//
// 控制消息始终经中心转发，但每一跳都使用该UAV已有SessionKey认证。
// keyConfirmation由端到端FlowKey计算，中心只转发，不能验证或获得FlowKey。
// sessionAuthTag不属于被认证正文，计算标签时使用ToAuthenticatedBuffer()。
//==============================================================================
constexpr uint8_t FLOW_KEY_PROTOCOL_VERSION = 1;

enum FlowKeyControlMessageType : uint8_t {
    FLOW_KEY_MESSAGE_INIT = 1,
    FLOW_KEY_MESSAGE_OFFER = 2,
    FLOW_KEY_MESSAGE_RESPONSE = 3,
    FLOW_KEY_MESSAGE_CONFIRM = 4,
    FLOW_KEY_MESSAGE_ACTIVATE = 5,
    FLOW_KEY_MESSAGE_FAILURE = 6,
};

enum FlowKeyFailureCode : uint16_t {
    FLOW_KEY_FAILURE_NONE = 0,
    FLOW_KEY_FAILURE_NOT_AUTHENTICATED = 1,
    FLOW_KEY_FAILURE_NOT_AUTHORIZED = 2,
    FLOW_KEY_FAILURE_BAD_SESSION_AUTH = 3,
    FLOW_KEY_FAILURE_REPLAY = 4,
    FLOW_KEY_FAILURE_TIMEOUT = 5,
    FLOW_KEY_FAILURE_KEY_DERIVATION = 6,
    FLOW_KEY_FAILURE_KEY_CONFIRMATION = 7,
    FLOW_KEY_FAILURE_EXPIRED = 8,
    FLOW_KEY_FAILURE_PROTOCOL = 9,
};

struct FlowKeyControlPayload {
    uint8_t messageType = 0;
    uint8_t protocolVersion = FLOW_KEY_PROTOCOL_VERSION;
    uint16_t srcNodeId = 0;
    uint16_t dstNodeId = 0;
    uint16_t senderNodeId = 0;
    FlowId flowId = 0;
    uint32_t keyEpoch = 0;
    uint32_t handshakeSequence = 0;
    uint64_t nonceA = 0;
    uint64_t nonceB = 0;
    uint64_t expiresAtUs = 0;
    FlowPublicKey publicKeyA{};
    FlowPublicKey publicKeyB{};
    SecurityTag128 keyConfirmation{};
    uint16_t failureCode = FLOW_KEY_FAILURE_NONE;
    uint16_t reserved = 0;
    SecurityTag128 sessionAuthTag{};

    static constexpr uint16_t GetAuthenticatedSize() { return 132; }
    static constexpr uint16_t GetSize() { return 148; }

    void ToAuthenticatedBuffer(uint8_t* buf) const {
        uint16_t offset = 0;
        buf[offset++] = messageType;
        buf[offset++] = protocolVersion;
        memcpy(buf + offset, &srcNodeId, 2); offset += 2;
        memcpy(buf + offset, &dstNodeId, 2); offset += 2;
        memcpy(buf + offset, &senderNodeId, 2); offset += 2;
        memcpy(buf + offset, &flowId, 8); offset += 8;
        memcpy(buf + offset, &keyEpoch, 4); offset += 4;
        memcpy(buf + offset, &handshakeSequence, 4); offset += 4;
        memcpy(buf + offset, &nonceA, 8); offset += 8;
        memcpy(buf + offset, &nonceB, 8); offset += 8;
        memcpy(buf + offset, &expiresAtUs, 8); offset += 8;
        memcpy(buf + offset, publicKeyA.data(), publicKeyA.size());
        offset += static_cast<uint16_t>(publicKeyA.size());
        memcpy(buf + offset, publicKeyB.data(), publicKeyB.size());
        offset += static_cast<uint16_t>(publicKeyB.size());
        memcpy(buf + offset, keyConfirmation.data(), keyConfirmation.size());
        offset += static_cast<uint16_t>(keyConfirmation.size());
        memcpy(buf + offset, &failureCode, 2); offset += 2;
        memcpy(buf + offset, &reserved, 2);
    }

    void ToBuffer(uint8_t* buf) const {
        ToAuthenticatedBuffer(buf);
        memcpy(buf + GetAuthenticatedSize(), sessionAuthTag.data(),
               sessionAuthTag.size());
    }

    void FromBuffer(const uint8_t* buf) {
        uint16_t offset = 0;
        messageType = buf[offset++];
        protocolVersion = buf[offset++];
        memcpy(&srcNodeId, buf + offset, 2); offset += 2;
        memcpy(&dstNodeId, buf + offset, 2); offset += 2;
        memcpy(&senderNodeId, buf + offset, 2); offset += 2;
        memcpy(&flowId, buf + offset, 8); offset += 8;
        memcpy(&keyEpoch, buf + offset, 4); offset += 4;
        memcpy(&handshakeSequence, buf + offset, 4); offset += 4;
        memcpy(&nonceA, buf + offset, 8); offset += 8;
        memcpy(&nonceB, buf + offset, 8); offset += 8;
        memcpy(&expiresAtUs, buf + offset, 8); offset += 8;
        memcpy(publicKeyA.data(), buf + offset, publicKeyA.size());
        offset += static_cast<uint16_t>(publicKeyA.size());
        memcpy(publicKeyB.data(), buf + offset, publicKeyB.size());
        offset += static_cast<uint16_t>(publicKeyB.size());
        memcpy(keyConfirmation.data(), buf + offset, keyConfirmation.size());
        offset += static_cast<uint16_t>(keyConfirmation.size());
        memcpy(&failureCode, buf + offset, 2); offset += 2;
        memcpy(&reserved, buf + offset, 2); offset += 2;
        memcpy(sessionAuthTag.data(), buf + offset, sessionAuthTag.size());
    }

    bool HasValidShape() const {
        return protocolVersion == FLOW_KEY_PROTOCOL_VERSION &&
               messageType >= FLOW_KEY_MESSAGE_INIT &&
               messageType <= FLOW_KEY_MESSAGE_FAILURE &&
               srcNodeId != 0 && dstNodeId != 0 && srcNodeId != dstNodeId;
    }
};

inline SecurityTag128 ComputeFlowKeySessionAuth(
    const SecurityKey256& sessionKey,
    const FlowKeyControlPayload& payload)
{
    std::array<uint8_t, FlowKeyControlPayload::GetAuthenticatedSize()> bytes{};
    payload.ToAuthenticatedBuffer(bytes.data());
    const SecurityDigest256 digest = SecurityCrypto::HmacSha256(
        sessionKey, bytes.data(), bytes.size());
    SecurityTag128 tag{};
    std::copy_n(digest.begin(), tag.size(), tag.begin());
    return tag;
}

inline bool VerifyFlowKeySessionAuth(
    const SecurityKey256& sessionKey,
    const FlowKeyControlPayload& payload)
{
    const SecurityTag128 expected =
        ComputeFlowKeySessionAuth(sessionKey, payload);
    return SecurityCrypto::ConstantTimeEqual(
        expected.data(), payload.sessionAuthTag.data(), expected.size());
}

//==============================================================================
// Unified frame wire version 2: immutable crypto timestamp plus attempt time.
//==============================================================================
struct UnifiedFrameHeader {
    static constexpr uint8_t WIRE_VERSION = 2;
    uint8_t frameType = 0;          // 帧类型
    uint8_t version = WIRE_VERSION;
    uint16_t srcNodeId = 0;         // 源节点ID
    uint16_t dstNodeId = 0;         // 目标节点ID (0=广播)
    uint16_t frameLen = 0;          // 总帧长度
    uint32_t superframeNum = 0;     // 超帧号；业务帧中为packet sequence
    uint64_t timestampUs = 0;       // 时间戳（微秒）← 时钟同步
    FlowId flowId = 0;              // 0=非端到端FlowKey业务
    uint32_t flowKeyEpoch = 0;      // FlowKey生命周期代次
    uint64_t attemptTimeUs = 0;     // Current submission; timestampUs remains the nonce context.

    void ToBuffer(uint8_t* buf) const {
        uint16_t offset = 0;
        buf[offset++] = frameType;
        buf[offset++] = version;
        memcpy(buf + offset, &srcNodeId, 2); offset += 2;
        memcpy(buf + offset, &dstNodeId, 2); offset += 2;
        memcpy(buf + offset, &frameLen, 2); offset += 2;
        memcpy(buf + offset, &superframeNum, 4); offset += 4;
        memcpy(buf + offset, &timestampUs, 8); offset += 8;
        memcpy(buf + offset, &flowId, 8); offset += 8;
        memcpy(buf + offset, &flowKeyEpoch, 4); offset += 4;
        memcpy(buf + offset, &attemptTimeUs, 8); offset += 8;
    }

    void FromBuffer(const uint8_t* buf) {
        uint16_t offset = 0;
        frameType = buf[offset++];
        version = buf[offset++];
        memcpy(&srcNodeId, buf + offset, 2); offset += 2;
        memcpy(&dstNodeId, buf + offset, 2); offset += 2;
        memcpy(&frameLen, buf + offset, 2); offset += 2;
        memcpy(&superframeNum, buf + offset, 4); offset += 4;
        memcpy(&timestampUs, buf + offset, 8); offset += 8;
        memcpy(&flowId, buf + offset, 8); offset += 8;
        memcpy(&flowKeyEpoch, buf + offset, 4); offset += 4;
        memcpy(&attemptTimeUs, buf + offset, 8); offset += 8;
    }

    static constexpr uint16_t GetSize() { return 40; }
};

//==============================================================================
// 导航修正域 (34字节) ← 差分修正 + UAV状态确认
//==============================================================================
struct NavCorrectionField {
    int32_t posCorrectionX;      // X方向位置修正 (cm)
    int32_t posCorrectionY;      // Y方向位置修正 (cm)
    int32_t posCorrectionZ;      // Z方向位置修正 (cm)
    int32_t velCorrectionX;      // X方向速度修正 (cm/s)
    int32_t velCorrectionY;      // Y方向速度修正 (cm/s)
    int32_t velCorrectionZ;      // Z方向速度修正 (cm/s)
    uint32_t refTimeUs;          // 参考时间
    uint16_t confidence;         // 置信度 (0-10000)
    uint32_t reserved;           // 任务状态 + 资源执行确认状态

    void ToBuffer(uint8_t* buf) const {
        memcpy(buf, &posCorrectionX, 4);
        memcpy(buf + 4, &posCorrectionY, 4);
        memcpy(buf + 8, &posCorrectionZ, 4);
        memcpy(buf + 12, &velCorrectionX, 4);
        memcpy(buf + 16, &velCorrectionY, 4);
        memcpy(buf + 20, &velCorrectionZ, 4);
        memcpy(buf + 24, &refTimeUs, 4);
        memcpy(buf + 28, &confidence, 2);
        memcpy(buf + 30, &reserved, 4);
    }

    void FromBuffer(const uint8_t* buf) {
        memcpy(&posCorrectionX, buf, 4);
        memcpy(&posCorrectionY, buf + 4, 4);
        memcpy(&posCorrectionZ, buf + 8, 4);
        memcpy(&velCorrectionX, buf + 12, 4);
        memcpy(&velCorrectionY, buf + 16, 4);
        memcpy(&velCorrectionZ, buf + 20, 4);
        memcpy(&refTimeUs, buf + 24, 4);
        memcpy(&confidence, buf + 28, 2);
        memcpy(&reserved, buf + 30, 4);
    }

    static constexpr uint16_t GetSize() { return 34; }
};

//==============================================================================
// 控制指令域（可变）：4字节域头 + 最多200条命令×26字节；最大序列化5204字节
//==============================================================================
struct ControlField {
    uint8_t cmdCount;
    uint8_t reserved[3];

    struct Command {
        uint8_t cmdType;         // 1=统一集中控制命令：资源调度、任务与业务流策略
        uint8_t priority;
        uint16_t nodeId;
        uint16_t paramLen;
        uint8_t params[20];

        // v14: 12字节无线资源参数 + 8字节超算业务流策略
        // intervalUs(4) + dstNodeId(2) + routeMode(1) + flowVersion(1)
        static constexpr uint16_t GetSize() { return 26; }

        void ToBuffer(uint8_t* buf) const {
            uint16_t offset = 0;
            buf[offset++] = cmdType;
            buf[offset++] = priority;
            memcpy(buf + offset, &nodeId, 2); offset += 2;
            memcpy(buf + offset, &paramLen, 2); offset += 2;
            memset(buf + offset, 0, 20);
            uint16_t copyLen = paramLen > 20 ? 20 : paramLen;
            memcpy(buf + offset, params, copyLen);
        }

        void FromBuffer(const uint8_t* buf) {
            uint16_t offset = 0;
            cmdType = buf[offset++];
            priority = buf[offset++];
            memcpy(&nodeId, buf + offset, 2); offset += 2;
            memcpy(&paramLen, buf + offset, 2); offset += 2;
            memset(params, 0, sizeof(params));
            uint16_t copyLen = paramLen > 20 ? 20 : paramLen;
            memcpy(params, buf + offset, copyLen);
        }
    };

    static_assert(UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME <= 255,
                  "ControlField::cmdCount is uint8_t and cannot exceed 255");
    static_assert(UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME ==
                      BufferConfig::MAX_CONTROL_COMMANDS,
                  "Control command count and message buffer capacity must match");

    Command commands[UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME];

    uint8_t GetSerializedCommandCount() const {
        return static_cast<uint8_t>(std::min<uint16_t>(
            cmdCount,
            UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME));
    }

    void ToBuffer(uint8_t* buf) const {
        uint16_t offset = 0;
        const uint8_t serializedCount = GetSerializedCommandCount();
        buf[offset++] = serializedCount;
        memcpy(buf + offset, reserved, 3); offset += 3;
        for (uint16_t i = 0; i < serializedCount; i++) {
            commands[i].ToBuffer(buf + offset);
            offset += Command::GetSize();
        }
    }

    void FromBuffer(const uint8_t* buf, uint16_t bufLen) {
        cmdCount = 0;
        memset(reserved, 0, sizeof(reserved));

        if (buf == nullptr || bufLen < 4) {
            return;
        }

        uint16_t offset = 0;
        const uint8_t encodedCount = buf[offset++];
        memcpy(reserved, buf + offset, 3); offset += 3;

        const uint16_t completeCommands =
            static_cast<uint16_t>((bufLen - offset) / Command::GetSize());
        const uint16_t parsedCount = std::min<uint16_t>(
            encodedCount,
            std::min<uint16_t>(
                completeCommands,
                UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME));

        cmdCount = static_cast<uint8_t>(parsedCount);
        for (uint16_t i = 0; i < parsedCount; i++) {
            commands[i].FromBuffer(buf + offset);
            offset += Command::GetSize();
        }
    }

    uint16_t GetSize() const {
        return static_cast<uint16_t>(
            4 + GetSerializedCommandCount() * Command::GetSize());
    }

    static constexpr uint16_t GetMaxSize() {
        return static_cast<uint16_t>(
            4 + UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME *
                    Command::GetSize());
    }
};

//==============================================================================
// 完整一体化帧
//==============================================================================
struct UnifiedFrame {
    UnifiedFrameHeader header{};    // 帧头（含时钟同步）
    NavCorrectionField nav{};       // 导航修正（差分修正）
    ControlField control{};         // Empty unless commands are explicitly added.
    uint8_t data[BufferConfig::MAX_DATA_SIZE]{};  // 业务数据
    uint16_t dataLen = 0;
    uint16_t crc16 = 0;             // 帧头+导航域+控制域完整性CRC

    uint16_t GetMetadataSize() const {
        return static_cast<uint16_t>(
            UnifiedFrameHeader::GetSize() +
            NavCorrectionField::GetSize() +
            control.GetSize());
    }

    uint16_t GetTotalSize() const {
        return static_cast<uint16_t>(GetMetadataSize() + dataLen + 2);
    }

    static bool CrcCoversData(uint8_t frameType) {
        // 业务帧的数据域由“加密 + 重复码 + 负载CRC”保护；接入帧没有
        // 独立负载编码，因此必须将接入请求/接受数据域纳入帧CRC。
        return frameType == FRAME_TYPE_ACCESS_REQ ||
               frameType == FRAME_TYPE_ACCESS_CHALLENGE ||
               frameType == FRAME_TYPE_ACCESS_AUTH ||
               frameType == FRAME_TYPE_ACCESS_ACCEPT ||
               frameType == FRAME_TYPE_FLOW_KEY_UPLINK ||
               frameType == FRAME_TYPE_FLOW_KEY_DOWNLINK ||
               frameType == FRAME_TYPE_BUSINESS_ACK_UPLINK ||
               frameType == FRAME_TYPE_BUSINESS_ACK_DOWNLINK;
    }

    uint32_t ToBuffer(uint8_t* buf, uint32_t maxLen) const {
        if (buf == nullptr || dataLen > BufferConfig::MAX_DATA_SIZE) {
            return 0;
        }

        const uint32_t totalLen = GetTotalSize();
        if (maxLen < totalLen) {
            static bool warned = false;
            if (!warned) {
                printf("[警告] UnifiedFrame::ToBuffer: 缓冲区不足! totalLen=%u, maxLen=%u\n",
                    totalLen, maxLen);
                printf("       header=%u, nav=%u, control=%u, dataLen=%u, crc=2\n",
                    UnifiedFrameHeader::GetSize(),
                    NavCorrectionField::GetSize(),
                    control.GetSize(),
                    dataLen);
                warned = true;
            }
            return 0;
        }

        uint32_t offset = 0;
        UnifiedFrameHeader serializedHeader = header;
        serializedHeader.frameLen = static_cast<uint16_t>(totalLen);
        serializedHeader.ToBuffer(buf + offset);
        offset += UnifiedFrameHeader::GetSize();

        nav.ToBuffer(buf + offset);
        offset += NavCorrectionField::GetSize();

        control.ToBuffer(buf + offset);
        offset += control.GetSize();

        const uint32_t metadataLen = offset;
        if (dataLen > 0) {
            memcpy(buf + offset, data, dataLen);
            offset += dataLen;
        }

        const uint32_t crcCoverageLen = CrcCoversData(header.frameType)
            ? metadataLen + dataLen
            : metadataLen;
        // 业务负载继续由重复码+负载CRC纠错；接入载荷（包含会话密钥）
        // 没有独立编码，因此接入帧CRC覆盖完整数据域。
        const uint16_t calculatedCrc = Crc16::Calculate(buf, crcCoverageLen);
        buf[offset++] = static_cast<uint8_t>((calculatedCrc >> 8) & 0xFF);
        buf[offset++] = static_cast<uint8_t>(calculatedCrc & 0xFF);
        return offset;
    }

    bool FromBuffer(const uint8_t* buf, uint32_t len) {
        const uint32_t fixedPrefixSize =
            UnifiedFrameHeader::GetSize() +
            NavCorrectionField::GetSize();
        const uint32_t minimumFrameSize = fixedPrefixSize + 4 + 2;
        if (buf == nullptr || len < minimumFrameSize ||
            len > BufferConfig::MAX_MESSAGE_SIZE) {
            return false;
        }
        if (buf[1] != UnifiedFrameHeader::WIRE_VERSION) return false;

        // cmdCount位于固定头部之后。先做边界检查，再用它确定控制域长度。
        const uint8_t encodedCommandCount = buf[fixedPrefixSize];
        if (encodedCommandCount > UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME) {
            return false;
        }

        const uint32_t controlSize =
            4 + static_cast<uint32_t>(encodedCommandCount) *
                    ControlField::Command::GetSize();
        const uint32_t metadataLen = fixedPrefixSize + controlSize;
        if (metadataLen + 2 > len) {
            return false;
        }

        const uint32_t rawDataLen = len - metadataLen - 2;
        if (rawDataLen > BufferConfig::MAX_DATA_SIZE) {
            return false;
        }
        const uint8_t encodedFrameType = buf[0];
        const uint32_t crcCoverageLen = CrcCoversData(encodedFrameType)
            ? metadataLen + rawDataLen
            : metadataLen;
        const uint16_t receivedCrc =
            (static_cast<uint16_t>(buf[len - 2]) << 8) |
            static_cast<uint16_t>(buf[len - 1]);
        const uint16_t calculatedCrc = Crc16::Calculate(buf, crcCoverageLen);
        if (receivedCrc != calculatedCrc) {
            return false;
        }

        uint32_t offset = 0;
        header.FromBuffer(buf + offset);
        offset += UnifiedFrameHeader::GetSize();
        if (header.frameLen != len) {
            return false;
        }

        nav.FromBuffer(buf + offset);
        offset += NavCorrectionField::GetSize();

        control.FromBuffer(buf + offset, static_cast<uint16_t>(controlSize));
        if (control.cmdCount != encodedCommandCount) {
            return false;
        }
        offset += controlSize;

        if (offset != metadataLen) {
            return false;
        }
        dataLen = static_cast<uint16_t>(rawDataLen);
        if (dataLen > 0) {
            memcpy(data, buf + offset, dataLen);
        }
        crc16 = receivedCrc;
        return true;
    }
};

#pragma pack(pop)

//==============================================================================
// 辅助函数：创建导航修正域
//==============================================================================
inline void MakeNavCorrection(NavCorrectionField& nav,
                              int32_t posX, int32_t posY, int32_t posZ,
                              int32_t velX, int32_t velY, int32_t velZ,
                              uint32_t refTimeUs, uint16_t confidence) {
    nav.posCorrectionX = posX;
    nav.posCorrectionY = posY;
    nav.posCorrectionZ = posZ;
    nav.velCorrectionX = velX;
    nav.velCorrectionY = velY;
    nav.velCorrectionZ = velZ;
    nav.refTimeUs = refTimeUs;
    nav.confidence = confidence;
    nav.reserved = 0;
}

//==============================================================================
// 辅助函数：添加控制指令
//==============================================================================



//==============================================================================
// 一体化帧构建函数
//==============================================================================

// 构建信标导航帧（下行广播）
uint32_t BuildBcnNavFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                          uint16_t srcNodeId,
                          uint32_t superframeNum, uint64_t timestampUs,
                          const NavCorrectionField& nav,
                          const ControlField& control,
                          const uint8_t* data = nullptr, uint16_t dataLen = 0);

// 构建数据上报帧（上行）
uint32_t BuildDataReportFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                              uint16_t srcNodeId, uint16_t dstNodeId,
                              uint32_t seqNum, uint64_t timestampUs,
                              const NavCorrectionField& nav,
                              const uint8_t* data = nullptr, uint16_t dataLen = 0,
                              FlowId flowId = 0, uint32_t flowKeyEpoch = 0);

// 构建数据转发帧（下行）
uint32_t BuildDataForwardFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                               uint16_t srcNodeId, uint16_t dstNodeId,
                               uint32_t seqNum, uint64_t timestampUs,
                               const ControlField& control,
                               const uint8_t* data = nullptr, uint16_t dataLen = 0);

// 构建接入请求帧
uint32_t BuildAccessRequestFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                 const AccessReqPayload& request);

// 构建接入挑战帧
uint32_t BuildAccessChallengeFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                   const AccessChallengePayload& challenge);

// 构建接入认证响应帧
uint32_t BuildAccessAuthFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                              const AccessAuthPayload& auth);

// 构建接入接受帧（SessionKey不经空口传输）
uint32_t BuildAccessAcceptFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                uint16_t nodeId, uint32_t serialNum,
                                const SecurityKey256& wrappedRelayTrafficKey,
                                const SecurityTag128& serverProof,
                                uint8_t defaultPower, TaskType initialTask,
                                uint8_t taskVersion);

// 构建FlowKey握手上行帧。senderNodeId必须是实际发送该消息的UAV。
uint32_t BuildFlowKeyUplinkFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                 const FlowKeyControlPayload& payload,
                                 uint64_t timestampUs);

// 构建FlowKey握手下行帧。recipientNodeId是中心此次转发的目标UAV。
uint32_t BuildFlowKeyDownlinkFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                   uint16_t recipientNodeId,
                                   const FlowKeyControlPayload& payload,
                                   uint64_t timestampUs);

} // namespace utc

#endif // UNIFIED_FRAME_H
