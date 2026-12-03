#include "unified-frame.h"

#include <cstdint>
#include <cstring>
#include <iostream>

using namespace utc;

// Keep this unit test isolated from the simulator's coding/BER counters while
// exercising the exact UnifiedFrame CRC boundary.
uint16_t utc::Crc16::Calculate(const uint8_t* data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (uint8_t bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000U) != 0
                      ? static_cast<uint16_t>((crc << 1) ^ 0x8005U)
                      : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

namespace {

bool Equal(const FlowKeyControlPayload& left,
           const FlowKeyControlPayload& right)
{
    uint8_t leftBytes[FlowKeyControlPayload::GetSize()]{};
    uint8_t rightBytes[FlowKeyControlPayload::GetSize()]{};
    left.ToBuffer(leftBytes);
    right.ToBuffer(rightBytes);
    return std::memcmp(leftBytes, rightBytes, sizeof(leftBytes)) == 0;
}

FlowKeyControlPayload MakePayload()
{
    FlowKeyControlPayload payload{};
    payload.messageType = FLOW_KEY_MESSAGE_RESPONSE;
    payload.srcNodeId = 25;
    payload.dstNodeId = 90;
    payload.senderNodeId = 90;
    payload.flowId = 0x0019005A00000007ULL;
    payload.keyEpoch = 3;
    payload.handshakeSequence = 41;
    payload.nonceA = 0x0102030405060708ULL;
    payload.nonceB = 0x1112131415161718ULL;
    payload.expiresAtUs = 120000000ULL;
    for (std::size_t i = 0; i < payload.publicKeyA.size(); ++i) {
        payload.publicKeyA[i] = static_cast<uint8_t>(i + 1);
        payload.publicKeyB[i] = static_cast<uint8_t>(0x80U + i);
    }
    for (std::size_t i = 0; i < payload.keyConfirmation.size(); ++i) {
        payload.keyConfirmation[i] = static_cast<uint8_t>(0x40U + i);
        payload.sessionAuthTag[i] = static_cast<uint8_t>(0xC0U + i);
    }
    return payload;
}

} // namespace

int main()
{
    FlowKeyControlPayload expected = MakePayload();
    if (!expected.HasValidShape() ||
        FlowKeyControlPayload::GetAuthenticatedSize() +
                expected.sessionAuthTag.size() !=
            FlowKeyControlPayload::GetSize()) {
        return 1;
    }

    SecurityKey256 sessionKey{};
    for (std::size_t i = 0; i < sessionKey.size(); ++i) {
        sessionKey[i] = static_cast<uint8_t>(0x20U + i);
    }
    expected.sessionAuthTag =
        ComputeFlowKeySessionAuth(sessionKey, expected);
    if (!VerifyFlowKeySessionAuth(sessionKey, expected)) {
        return 8;
    }
    FlowKeyControlPayload forged = expected;
    forged.dstNodeId = 91;
    if (VerifyFlowKeySessionAuth(sessionKey, forged)) {
        return 9;
    }

    ReplayWindow dataReplay;
    if (!dataReplay.CheckAndMark(701) || dataReplay.CheckAndMark(701)) {
        return 10;
    }
    ReplayWindow handshakeReplay;
    if (!handshakeReplay.CheckAndMark(expected.handshakeSequence) ||
        handshakeReplay.CheckAndMark(expected.handshakeSequence)) {
        return 11;
    }

    uint8_t payloadBuffer[FlowKeyControlPayload::GetSize()]{};
    expected.ToBuffer(payloadBuffer);
    FlowKeyControlPayload decoded{};
    decoded.FromBuffer(payloadBuffer);
    if (!Equal(expected, decoded)) {
        return 2;
    }

    uint8_t frameBuffer[BufferConfig::MAX_MESSAGE_SIZE]{};
    const uint32_t uplinkLen = BuildFlowKeyUplinkFrame(
        frameBuffer, sizeof(frameBuffer), expected, 555000ULL);
    UnifiedFrame uplink{};
    if (uplinkLen == 0 || !uplink.FromBuffer(frameBuffer, uplinkLen) ||
        uplink.header.frameType != FRAME_TYPE_FLOW_KEY_UPLINK ||
        uplink.header.srcNodeId != expected.senderNodeId ||
        uplink.header.dstNodeId != 0 ||
        uplink.header.superframeNum != expected.handshakeSequence ||
        uplink.dataLen != FlowKeyControlPayload::GetSize()) {
        return 3;
    }
    decoded = FlowKeyControlPayload{};
    decoded.FromBuffer(uplink.data);
    if (!Equal(expected, decoded)) {
        return 4;
    }

    const uint32_t downlinkLen = BuildFlowKeyDownlinkFrame(
        frameBuffer, sizeof(frameBuffer), 25, expected, 556000ULL);
    UnifiedFrame downlink{};
    if (downlinkLen == 0 ||
        !downlink.FromBuffer(frameBuffer, downlinkLen) ||
        downlink.header.frameType != FRAME_TYPE_FLOW_KEY_DOWNLINK ||
        downlink.header.srcNodeId != 0 || downlink.header.dstNodeId != 25) {
        return 5;
    }

    // Handshake payload is covered by the frame CRC. Any bit flip is rejected.
    const uint32_t dataOffset = UnifiedFrameHeader::GetSize() +
                                NavCorrectionField::GetSize() + 4;
    frameBuffer[dataOffset + 12] ^= 0x01U;
    UnifiedFrame tampered{};
    if (tampered.FromBuffer(frameBuffer, downlinkLen)) {
        return 6;
    }

    FlowKeyControlPayload invalid = expected;
    invalid.dstNodeId = invalid.srcNodeId;
    if (BuildFlowKeyUplinkFrame(frameBuffer, sizeof(frameBuffer), invalid, 0) !=
        0) {
        return 7;
    }

    std::cout << "FLOW_KEY_CONTROL_FRAME_TEST_PASS payload_bytes="
              << FlowKeyControlPayload::GetSize()
              << " authenticated_bytes="
              << FlowKeyControlPayload::GetAuthenticatedSize()
              << " session_auth=PASS data_replay=REJECT"
              << " old_handshake_replay=REJECT\n";
    return 0;
}
