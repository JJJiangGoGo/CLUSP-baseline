// unified-frame.cc
#include "unified-frame.h"
#include <cstring>
#include <cstdio>

namespace utc {

//==============================================================================
// BuildBcnNavFrame
//==============================================================================
uint32_t BuildBcnNavFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                          uint16_t srcNodeId,
                          uint32_t superframeNum, uint64_t timestampUs,
                          const NavCorrectionField& nav,
                          const ControlField& control,
                          const uint8_t* data, uint16_t dataLen) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_BCN_NAV;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = srcNodeId;
    frame.header.dstNodeId = BROADCAST_NODE_ID;
    frame.header.superframeNum = superframeNum;
    frame.header.timestampUs = timestampUs;
    frame.header.attemptTimeUs = timestampUs;
    frame.nav = nav;
    frame.control = control;

    if (data && dataLen > 0) {
        uint16_t copyLen = dataLen > BufferConfig::MAX_DATA_SIZE ?
                           BufferConfig::MAX_DATA_SIZE : dataLen;
        memcpy(frame.data, data, copyLen);
        frame.dataLen = copyLen;
    } else {
        frame.dataLen = 0;
    }
    frame.crc16 = 0;

    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildDataReportFrame
//==============================================================================
uint32_t BuildDataReportFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                              uint16_t srcNodeId, uint16_t dstNodeId,
                              uint32_t seqNum, uint64_t timestampUs,
                              const NavCorrectionField& nav,
                              const uint8_t* data, uint16_t dataLen,
                              FlowId flowId, uint32_t flowKeyEpoch) {
    
    
    
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_DATA_REPORT;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = srcNodeId;
    frame.header.dstNodeId = dstNodeId;
    frame.header.superframeNum = seqNum;
    frame.header.timestampUs = timestampUs;
    frame.header.attemptTimeUs = timestampUs;
    frame.header.flowId = flowId;
    frame.header.flowKeyEpoch = flowKeyEpoch;
    frame.nav = nav;
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, 3);
     // ===== 检查数据长度 =====
    if (dataLen > BufferConfig::MAX_DATA_SIZE) {
        printf("[警告] BuildDataReportFrame: dataLen=%u > MAX_DATA_SIZE=%u, 截断\n",
               dataLen, BufferConfig::MAX_DATA_SIZE);
        dataLen = BufferConfig::MAX_DATA_SIZE;
    }

    

    
    // ===== 检查总帧大小 =====
    uint32_t estimatedSize = UnifiedFrameHeader::GetSize() + 
                             NavCorrectionField::GetSize() + 
                             4 +  // control header
                             dataLen + 2;  // crc
    if (estimatedSize > maxOutLen) {
        printf("[警告] BuildDataReportFrame: 帧太大! estimated=%u, maxOutLen=%u, dataLen=%u\n",
               estimatedSize, maxOutLen, dataLen);
        return 0;
    }

    
    if (data && dataLen > 0) {
        uint16_t copyLen = dataLen > BufferConfig::MAX_DATA_SIZE ?
                           BufferConfig::MAX_DATA_SIZE : dataLen;
        memcpy(frame.data, data, copyLen);
        frame.dataLen = copyLen;
    } else {
        frame.dataLen = 0;
    }
    frame.crc16 = 0;

    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildDataForwardFrame
//==============================================================================
uint32_t BuildDataForwardFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                               uint16_t srcNodeId, uint16_t dstNodeId,
                               uint32_t seqNum, uint64_t timestampUs,
                               const ControlField& control,
                               const uint8_t* data, uint16_t dataLen) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_DATA_FORWARD;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = srcNodeId;
    frame.header.dstNodeId = dstNodeId;
    frame.header.superframeNum = seqNum;
    frame.header.timestampUs = timestampUs;
    frame.header.attemptTimeUs = timestampUs;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control = control;

    if (data && dataLen > 0) {
        uint16_t copyLen = dataLen > BufferConfig::MAX_DATA_SIZE ?
                           BufferConfig::MAX_DATA_SIZE : dataLen;
        memcpy(frame.data, data, copyLen);
        frame.dataLen = copyLen;
    } else {
        frame.dataLen = 0;
    }
    frame.crc16 = 0;

    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildAccessRequestFrame
//==============================================================================
uint32_t BuildAccessRequestFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                 const AccessReqPayload& request) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_ACCESS_REQ;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = 0;
    frame.header.dstNodeId = 0;
    frame.header.superframeNum = 0;
    frame.header.timestampUs = 0;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, 3);

    // 接入能力摘要由 UAV 预烧录 Profile 提供。根密钥不通过空口发送。
    // Spectrum路由仍可从payload前4字节解析serialNum，因此保持兼容。
    request.ToBuffer(frame.data);
    frame.dataLen = AccessReqPayload::GetSize();
    frame.crc16 = 0;

    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildAccessChallengeFrame
//==============================================================================
uint32_t BuildAccessChallengeFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                   const AccessChallengePayload& challenge) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_ACCESS_CHALLENGE;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = 0;
    frame.header.dstNodeId = challenge.nodeId;
    frame.header.superframeNum = 0;
    frame.header.timestampUs = 0;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, 3);
    challenge.ToBuffer(frame.data);
    frame.dataLen = AccessChallengePayload::GetSize();
    frame.crc16 = 0;
    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildAccessAuthFrame
//==============================================================================
uint32_t BuildAccessAuthFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                              const AccessAuthPayload& auth) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_ACCESS_AUTH;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = auth.nodeId;
    frame.header.dstNodeId = 0;
    frame.header.superframeNum = 0;
    frame.header.timestampUs = 0;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, 3);
    auth.ToBuffer(frame.data);
    frame.dataLen = AccessAuthPayload::GetSize();
    frame.crc16 = 0;
    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildAccessAcceptFrame
//==============================================================================
uint32_t BuildAccessAcceptFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                uint16_t nodeId, uint32_t serialNum,
                                const SecurityKey256& wrappedRelayTrafficKey,
                                const SecurityTag128& serverProof,
                                uint8_t defaultPower,
                                TaskType initialTask, uint8_t taskVersion) {
    UnifiedFrame frame;
    frame.header.frameType = FRAME_TYPE_ACCESS_ACCEPT;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = 0;
    frame.header.dstNodeId = nodeId;
    frame.header.superframeNum = 0;
    frame.header.timestampUs = 0;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, 3);

    AccessAcceptPayload accept{};
    accept.nodeId = nodeId;
    accept.serialNum = serialNum;
    accept.wrappedRelayTrafficKey = wrappedRelayTrafficKey;
    accept.serverProof = serverProof;
    accept.defaultPower = defaultPower;
    accept.initialTask = static_cast<uint8_t>(initialTask);
    accept.taskVersion = taskVersion;
    accept.reserved = 0;

    accept.ToBuffer(frame.data);
    frame.dataLen = AccessAcceptPayload::GetSize();
    frame.crc16 = 0;

    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildFlowKeyUplinkFrame
//==============================================================================
uint32_t BuildFlowKeyUplinkFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                 const FlowKeyControlPayload& payload,
                                 uint64_t timestampUs) {
    if (!payload.HasValidShape() || payload.senderNodeId == 0) {
        return 0;
    }

    UnifiedFrame frame{};
    frame.header.frameType = FRAME_TYPE_FLOW_KEY_UPLINK;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = payload.senderNodeId;
    frame.header.dstNodeId = 0;
    frame.header.superframeNum = payload.handshakeSequence;
    frame.header.timestampUs = timestampUs;
    frame.header.attemptTimeUs = timestampUs;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, sizeof(frame.control.reserved));
    payload.ToBuffer(frame.data);
    frame.dataLen = FlowKeyControlPayload::GetSize();
    frame.crc16 = 0;
    return frame.ToBuffer(outBuffer, maxOutLen);
}

//==============================================================================
// BuildFlowKeyDownlinkFrame
//==============================================================================
uint32_t BuildFlowKeyDownlinkFrame(uint8_t* outBuffer, uint32_t maxOutLen,
                                   uint16_t recipientNodeId,
                                   const FlowKeyControlPayload& payload,
                                   uint64_t timestampUs) {
    if (!payload.HasValidShape() || recipientNodeId == 0) {
        return 0;
    }

    UnifiedFrame frame{};
    frame.header.frameType = FRAME_TYPE_FLOW_KEY_DOWNLINK;
    frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
    frame.header.srcNodeId = 0;
    frame.header.dstNodeId = recipientNodeId;
    frame.header.superframeNum = payload.handshakeSequence;
    frame.header.timestampUs = timestampUs;
    frame.header.attemptTimeUs = timestampUs;
    memset(&frame.nav, 0, sizeof(frame.nav));
    frame.control.cmdCount = 0;
    memset(frame.control.reserved, 0, sizeof(frame.control.reserved));
    payload.ToBuffer(frame.data);
    frame.dataLen = FlowKeyControlPayload::GetSize();
    frame.crc16 = 0;
    return frame.ToBuffer(outBuffer, maxOutLen);
}

} // namespace utc
