#include "uav-node.h"

namespace utc {

uint32_t UavNode::NextFlowControlSequence(UavNodeInfo& uav){
        uint32_t sequence = uav.nextFlowControlSequence++;
        if (sequence == 0) {
            sequence = uav.nextFlowControlSequence++;
        }
        return sequence;
    }

FlowId UavNode::AllocateFlowId(UavNodeInfo& uav, uint16_t dstNodeId){
        uint32_t counter = uav.nextFlowCounter++;
        if (counter == 0) counter = uav.nextFlowCounter++;
        return (static_cast<uint64_t>(uav.nodeId) << 48) |
               (static_cast<uint64_t>(dstNodeId) << 32) |
               static_cast<uint64_t>(counter);
    }

bool UavNode::SendFlowKeyUplink(UavNodeInfo& uav,
                                  FlowKeyControlPayload payload,
                                  uint64_t currentTimeUs){
        if (!uav.sessionKeyValid) return false;
        payload.handshakeSequence = NextFlowControlSequence(uav);
        payload.sessionAuthTag =
            ComputeFlowKeySessionAuth(uav.sessionKey, payload);
        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE]{};
        const uint32_t len = BuildFlowKeyUplinkFrame(
            buffer, sizeof(buffer), payload, currentTimeUs);
        if (len == 0) return false;
        SendFrame(buffer, len);
        return true;
    }

void UavNode::MarkFlowFailed(EndpointFlowKeyState& state){
        state.state = FlowKeyState::FAILED;
        state.EraseSecrets();
    }

void UavNode::SendFlowFailure(UavNodeInfo& uav,
                                const EndpointFlowKeyState& state,
                                FlowKeyFailureCode failureCode,
                                uint64_t currentTimeUs){
        FlowKeyControlPayload failure{};
        failure.messageType = FLOW_KEY_MESSAGE_FAILURE;
        failure.srcNodeId = state.identity.srcNodeId;
        failure.dstNodeId = state.identity.dstNodeId;
        failure.senderNodeId = uav.nodeId;
        failure.flowId = state.identity.flowId;
        failure.keyEpoch = state.identity.epoch;
        failure.nonceA = state.nonceA;
        failure.nonceB = state.nonceB;
        failure.expiresAtUs = state.expiresAtUs;
        failure.failureCode = failureCode;
        SendFlowKeyUplink(uav, failure, currentTimeUs);
    }

EndpointFlowKeyState* UavNode::FindActiveFlowForDestination(
        UavNodeInfo& uav,
        uint16_t dstNodeId,
        uint64_t currentTimeUs){
        const auto current =
            uav.outboundFlowByDestination.find(dstNodeId);
        if (current == uav.outboundFlowByDestination.end()) return nullptr;
        auto flow = uav.flowKeys.find(current->second);
        if (flow == uav.flowKeys.end()) return nullptr;
        EndpointFlowKeyState& state = flow->second;
        if (state.identity.srcNodeId != uav.nodeId ||
            state.identity.dstNodeId != dstNodeId ||
            state.state != FlowKeyState::ACTIVE ||
            !state.flowKeyValid || currentTimeUs >= state.expiresAtUs) {
            return nullptr;
        }
        return &state;
    }

EndpointFlowKeyState* UavNode::FindEstablishingFlowForDestination(
        UavNodeInfo& uav,
        uint16_t dstNodeId,
        uint64_t currentTimeUs){
        const auto current =
            uav.outboundFlowByDestination.find(dstNodeId);
        if (current == uav.outboundFlowByDestination.end()) return nullptr;
        auto flow = uav.flowKeys.find(current->second);
        if (flow == uav.flowKeys.end()) return nullptr;
        EndpointFlowKeyState& state = flow->second;
        if (state.identity.srcNodeId == uav.nodeId &&
            state.identity.dstNodeId == dstNodeId &&
            state.state == FlowKeyState::ESTABLISHING &&
            currentTimeUs < state.handshakeDeadlineUs) {
            return &state;
        }
        return nullptr;
    }

bool UavNode::StartFlowHandshake(UavNodeInfo& uav,
                                   PendingBusinessPacket& packet,
                                   uint64_t currentTimeUs){
        EndpointFlowKeyState state{};
        state.identity.flowId = AllocateFlowId(uav, packet.dstNodeId);
        state.identity.srcNodeId = uav.nodeId;
        state.identity.dstNodeId = packet.dstNodeId;
        state.identity.epoch = 1;
        state.identity.version = FLOW_KEY_PROTOCOL_VERSION;
        state.state = FlowKeyState::ESTABLISHING;
        state.createdAtUs = currentTimeUs;
        state.handshakeDeadlineUs =
            currentTimeUs + UtcThresholds::FLOW_KEY_HANDSHAKE_TIMEOUT_US;
        state.expiresAtUs =
            currentTimeUs + UtcThresholds::FLOW_KEY_LIFETIME_US;
        if (!FlowKeyCrypto::GenerateEphemeralKeyPair(
                state.localPrivateKey, state.localPublicKey)) {
            MarkFlowFailed(state);
            return false;
        }
        state.privateKeyValid = true;
        state.nonceA = SecurityCrypto::MakeNonce64(
            uav.sessionKey, uav.serialNum, currentTimeUs,
            uav.nextFlowCounter, 0x464B494EU);

        FlowKeyControlPayload request{};
        request.messageType = FLOW_KEY_MESSAGE_INIT;
        request.srcNodeId = state.identity.srcNodeId;
        request.dstNodeId = state.identity.dstNodeId;
        request.senderNodeId = uav.nodeId;
        request.flowId = state.identity.flowId;
        request.keyEpoch = state.identity.epoch;
        request.nonceA = state.nonceA;
        request.expiresAtUs = state.expiresAtUs;
        request.publicKeyA = state.localPublicKey;

        const FlowId flowId = state.identity.flowId;
        uav.flowKeys[flowId] = state;
        uav.outboundFlowByDestination[packet.dstNodeId] = flowId;
        packet.flowId = flowId;
        if (!SendFlowKeyUplink(uav, request, currentTimeUs)) {
            MarkFlowFailed(uav.flowKeys[flowId]);
            return false;
        }
        return true;
    }

bool UavNode::PrepareUavToUavFlow(UavNodeInfo& uav,
                                    PendingBusinessPacket& packet,
                                    uint64_t currentTimeUs){
        if (!packet.securityQueued) {
            packet.securityQueued = true;
            packet.securityQueueEnterUs = currentTimeUs;
            FlowKeyMetrics::Mutable().securityQueuePackets++;
        }

        if (packet.flowId != 0) {
            auto flowIt = uav.flowKeys.find(packet.flowId);
            if (flowIt != uav.flowKeys.end()) {
                EndpointFlowKeyState& state = flowIt->second;
                if (state.state == FlowKeyState::ACTIVE &&
                    state.flowKeyValid && currentTimeUs < state.expiresAtUs) {
                    return true;
                }
                if (state.state == FlowKeyState::ESTABLISHING &&
                    currentTimeUs < state.handshakeDeadlineUs) {
                    return false;
                }
            }
            packet.flowId = 0;
        }

        if (EndpointFlowKeyState* active =
                FindActiveFlowForDestination(uav, packet.dstNodeId,
                                             currentTimeUs)) {
            packet.flowId = active->identity.flowId;
            return true;
        }
        if (EndpointFlowKeyState* establishing =
                FindEstablishingFlowForDestination(
                    uav, packet.dstNodeId, currentTimeUs)) {
            packet.flowId = establishing->identity.flowId;
            return false;
        }
        StartFlowHandshake(uav, packet, currentTimeUs);
        return false;
    }

void UavNode::ProcessFlowKeyLifecycle(UavNodeInfo& uav,
                                        uint64_t currentTimeUs){
        if (currentTimeUs < uav.nextFlowLifecycleCheckUs) return;
        uav.nextFlowLifecycleCheckUs = currentTimeUs +
            UtcThresholds::FLOW_KEY_MAINTENANCE_INTERVAL_US;
        auto flowIt = uav.flowKeys.begin();
        while (flowIt != uav.flowKeys.end()) {
            EndpointFlowKeyState& state = flowIt->second;
            if (state.state == FlowKeyState::ESTABLISHING &&
                currentTimeUs >= state.handshakeDeadlineUs) {
                MarkFlowFailed(state);
            }
            else if (state.state == FlowKeyState::ACTIVE &&
                     currentTimeUs >= state.expiresAtUs) {
                state.state = FlowKeyState::EXPIRED;
                state.EraseSecrets();
            }
            const bool terminal = state.state == FlowKeyState::EXPIRED ||
                                  state.state == FlowKeyState::FAILED;
            const uint64_t retainFromUs = state.expiresAtUs != 0
                ? state.expiresAtUs
                : state.createdAtUs;
            if (terminal && currentTimeUs >= retainFromUs &&
                currentTimeUs - retainFromUs >=
                    UtcThresholds::FLOW_KEY_TERMINAL_RETENTION_US) {
                const auto outbound = uav.outboundFlowByDestination.find(
                    state.identity.dstNodeId);
                if (outbound != uav.outboundFlowByDestination.end() &&
                    outbound->second == flowIt->first) {
                    uav.outboundFlowByDestination.erase(outbound);
                }
                flowIt = uav.flowKeys.erase(flowIt);
                continue;
            }
            ++flowIt;
        }
    }

void UavNode::HandleFlowKeyDownlink(uint32_t uavIdx,
                                      const UnifiedFrame& frame,
                                      uint64_t receiveTimeUs){
        if (uavIdx == 0xFFFFFFFF ||
            frame.dataLen < FlowKeyControlPayload::GetSize()) {
            return;
        }
        UavNodeInfo& uav = m_uavInfos[uavIdx];
        if (!uav.hasJoined || !uav.sessionKeyValid ||
            frame.header.dstNodeId != uav.nodeId) {
            return;
        }

        FlowKeyControlPayload message{};
        message.FromBuffer(frame.data);
        if (!message.HasValidShape() ||
            !VerifyFlowKeySessionAuth(uav.sessionKey, message)) {
            return;
        }
        if (!uav.flowControlReplayWindow.CheckAndMark(
                message.handshakeSequence)) {
            FlowKeyMetrics::Mutable().handshakeReplayRejects++;
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_OFFER &&
            message.dstNodeId == uav.nodeId &&
            message.senderNodeId == message.srcNodeId) {
            auto existing = uav.flowKeys.find(message.flowId);
            if (existing != uav.flowKeys.end() &&
                existing->second.state != FlowKeyState::FAILED &&
                existing->second.state != FlowKeyState::EXPIRED) {
                return;
            }

            EndpointFlowKeyState state{};
            state.identity.flowId = message.flowId;
            state.identity.srcNodeId = message.srcNodeId;
            state.identity.dstNodeId = message.dstNodeId;
            state.identity.epoch = message.keyEpoch;
            state.identity.version = message.protocolVersion;
            state.state = FlowKeyState::ESTABLISHING;
            state.createdAtUs = receiveTimeUs;
            state.handshakeDeadlineUs = receiveTimeUs +
                UtcThresholds::FLOW_KEY_HANDSHAKE_TIMEOUT_US;
            state.expiresAtUs = message.expiresAtUs;
            state.nonceA = message.nonceA;
            state.peerPublicKey = message.publicKeyA;
            if (!FlowKeyCrypto::GenerateEphemeralKeyPair(
                    state.localPrivateKey, state.localPublicKey)) {
                MarkFlowFailed(state);
                return;
            }
            state.privateKeyValid = true;
            state.nonceB = SecurityCrypto::MakeNonce64(
                uav.sessionKey, uav.serialNum, receiveTimeUs,
                uav.nextFlowCounter++, 0x464B5253U);
            const FlowKeyDerivationContext context =
                MakeFlowDerivationContextForNode(state, uav.nodeId);
            if (!FlowKeyCrypto::DeriveFlowKey(
                    state.localPrivateKey, state.peerPublicKey,
                    context, state.flowKey)) {
                MarkFlowFailed(state);
                SendFlowFailure(uav, state,
                                FLOW_KEY_FAILURE_KEY_DERIVATION,
                                receiveTimeUs);
                return;
            }
            state.flowKeyValid = true;
            uav.flowKeys[message.flowId] = state;

            FlowKeyControlPayload response = message;
            response.messageType = FLOW_KEY_MESSAGE_RESPONSE;
            response.senderNodeId = uav.nodeId;
            response.nonceB = state.nonceB;
            response.publicKeyB = state.localPublicKey;
            response.keyConfirmation =
                FlowKeyCrypto::ComputeKeyConfirmation(
                    state.flowKey, context, uav.nodeId);
            response.failureCode = FLOW_KEY_FAILURE_NONE;
            response.sessionAuthTag.fill(0);
            SendFlowKeyUplink(uav, response, receiveTimeUs);
            return;
        }

        auto flowIt = uav.flowKeys.find(message.flowId);
        if (flowIt == uav.flowKeys.end()) return;
        EndpointFlowKeyState& state = flowIt->second;
        if (state.identity.srcNodeId != message.srcNodeId ||
            state.identity.dstNodeId != message.dstNodeId ||
            state.identity.epoch != message.keyEpoch) {
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_RESPONSE &&
            uav.nodeId == message.srcNodeId &&
            message.senderNodeId == message.dstNodeId &&
            state.state == FlowKeyState::ESTABLISHING &&
            state.localPublicKey == message.publicKeyA &&
            state.nonceA == message.nonceA) {
            state.peerPublicKey = message.publicKeyB;
            state.nonceB = message.nonceB;
            state.expiresAtUs = message.expiresAtUs;
            const FlowKeyDerivationContext context =
                MakeFlowDerivationContextForNode(state, uav.nodeId);
            if (!FlowKeyCrypto::DeriveFlowKey(
                    state.localPrivateKey, state.peerPublicKey,
                    context, state.flowKey) ||
                !FlowKeyCrypto::VerifyKeyConfirmation(
                    state.flowKey, context, message.dstNodeId,
                    message.keyConfirmation)) {
                MarkFlowFailed(state);
                SendFlowFailure(uav, state,
                                FLOW_KEY_FAILURE_KEY_CONFIRMATION,
                                receiveTimeUs);
                return;
            }
            state.flowKeyValid = true;
            state.peerConfirmationVerified = true;
            FlowKeyControlPayload confirmation = message;
            confirmation.messageType = FLOW_KEY_MESSAGE_CONFIRM;
            confirmation.senderNodeId = uav.nodeId;
            confirmation.keyConfirmation =
                FlowKeyCrypto::ComputeKeyConfirmation(
                    state.flowKey, context, uav.nodeId);
            confirmation.sessionAuthTag.fill(0);
            SendFlowKeyUplink(uav, confirmation, receiveTimeUs);
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_CONFIRM &&
            uav.nodeId == message.dstNodeId &&
            message.senderNodeId == message.srcNodeId &&
            state.flowKeyValid) {
            const FlowKeyDerivationContext context =
                MakeFlowDerivationContextForNode(state, uav.nodeId);
            if (!FlowKeyCrypto::VerifyKeyConfirmation(
                    state.flowKey, context, message.srcNodeId,
                    message.keyConfirmation)) {
                MarkFlowFailed(state);
                SendFlowFailure(uav, state,
                                FLOW_KEY_FAILURE_KEY_CONFIRMATION,
                                receiveTimeUs);
                return;
            }
            state.peerConfirmationVerified = true;
            FlowKeyControlPayload confirmation = message;
            confirmation.senderNodeId = uav.nodeId;
            confirmation.keyConfirmation =
                FlowKeyCrypto::ComputeKeyConfirmation(
                    state.flowKey, context, uav.nodeId);
            confirmation.sessionAuthTag.fill(0);
            SendFlowKeyUplink(uav, confirmation, receiveTimeUs);
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_ACTIVATE &&
            state.flowKeyValid && state.peerConfirmationVerified &&
            receiveTimeUs < state.expiresAtUs) {
            state.state = FlowKeyState::ACTIVE;
            state.activatedAtUs = receiveTimeUs;
            state.localPrivateKey.fill(0);
            state.privateKeyValid = false;
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_FAILURE) {
            MarkFlowFailed(state);
        }
    }

FlowKeyDerivationContext UavNode::MakeFlowDerivationContextForNode(
        const EndpointFlowKeyState& state,
        uint16_t ownerNodeId){
        FlowKeyDerivationContext context{};
        context.srcNodeId = state.identity.srcNodeId;
        context.dstNodeId = state.identity.dstNodeId;
        context.flowId = state.identity.flowId;
        context.nonceA = state.nonceA;
        context.nonceB = state.nonceB;
        if (ownerNodeId == state.identity.srcNodeId) {
            context.publicKeyA = state.localPublicKey;
            context.publicKeyB = state.peerPublicKey;
        }
        else {
            context.publicKeyA = state.peerPublicKey;
            context.publicKeyB = state.localPublicKey;
        }
        context.epoch = state.identity.epoch;
        context.version = state.identity.version;
        return context;
    }

} // namespace utc
