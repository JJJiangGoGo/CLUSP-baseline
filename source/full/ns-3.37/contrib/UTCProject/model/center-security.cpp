#include "center-controller.h"

namespace utc {

std::vector<CenterFlowKeyMetadata> CenterNode::BuildFlowKeyReplicaSnapshot(){
        return m_flowDirectory.BuildReplicaSnapshot();
    }

FlowKeyReplicaDelta CenterNode::BuildFlowKeyReplicaDelta(
        uint64_t afterRevision){
        return m_flowDirectory.BuildReplicaDelta(afterRevision);
    }

void CenterNode::ApplyFlowKeyReplicaSnapshot(
        const std::vector<CenterFlowKeyMetadata>& snapshot){
        m_flowDirectory.ApplyReplicaSnapshot(snapshot);
    }

bool CenterNode::AccessProfileMatches(const AccessReqPayload& request,
                                     const PreloadedUavProfile& profile){
        return request.serialNum == profile.serialNum &&
               request.networkId == profile.networkId &&
               request.profileVersion == static_cast<uint8_t>(
                   std::min<uint16_t>(profile.profileVersion, 255)) &&
               request.protocolVersion == profile.protocolVersion &&
               request.supportedBandMask == profile.supportedBandMask &&
               request.capMcs == profile.maxMcs &&
               request.maxPower == profile.maxPower &&
               request.defaultAccessChannel == profile.defaultAccessChannel &&
               request.capabilityFlags == profile.capabilityFlags &&
               request.clientNonce != 0;
    }

void CenterNode::HandleAccessRequest(uint16_t srcNodeId,
                                    const UnifiedFrame& frame,
                                    uint64_t receiveTimeUs){
        (void)srcNodeId;
        if (frame.dataLen < AccessReqPayload::GetSize()) {
            CryptoManager::RecordProfileRejected();
            return;
        }

        AccessReqPayload request{};
        request.FromBuffer(frame.data);
        if (m_serialToNodeId.find(request.serialNum) != m_serialToNodeId.end()) {
            return;
        }

        const auto profileIt = m_provisionedProfiles.find(request.serialNum);
        if (profileIt == m_provisionedProfiles.end() ||
            !profileIt->second.IsProvisioned() ||
            !AccessProfileMatches(request, profileIt->second)) {
            CryptoManager::RecordProfileRejected();
            std::printf("[安全接入] 拒绝未注册或Profile不匹配 serial=%u\n",
                        request.serialNum);
            return;
        }

        PendingAccessAuthentication pending{};
        auto pendingIt = m_pendingAccessAuth.find(request.serialNum);
        if (pendingIt != m_pendingAccessAuth.end()) {
            pending.nodeId = pendingIt->second.nodeId;
        }
        else {
            pending.nodeId = static_cast<uint16_t>(m_nextNodeId++);
        }
        pending.request = request;
        pending.createdAtUs = receiveTimeUs;
        pending.serverNonce = SecurityCrypto::MakeNonce64(
            profileIt->second.rootKey,
            request.serialNum,
            receiveTimeUs,
            ++m_accessNonceCounter,
            0x53525652u);
        m_pendingAccessAuth[request.serialNum] = pending;

        AccessChallengePayload challenge{};
        challenge.nodeId = pending.nodeId;
        challenge.serialNum = request.serialNum;
        challenge.networkId = request.networkId;
        challenge.clientNonce = request.clientNonce;
        challenge.serverNonce = pending.serverNonce;
        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint32_t len = BuildAccessChallengeFrame(
            buffer, sizeof(buffer), challenge);
        if (len > 0) {
            CryptoManager::RecordAuthenticationChallenge();
            SendFrame(buffer, len);
        }
    }

void CenterNode::FinalizeAuthenticatedAccess(
        const PendingAccessAuthentication& pending,
        const SecurityKey256& sessionKey,
        const SecurityKey256& wrappedRelayTrafficKey,
        const SecurityTag128& serverProof){
        const uint16_t nodeId = pending.nodeId;
        const uint32_t serialNum = pending.request.serialNum;
        m_serialToNodeId[serialNum] = nodeId;
        m_nodeToSerial[nodeId] = serialNum;
        m_nodeSessionKeys[nodeId] = sessionKey;

        UAVState state;
        state.nodeId = nodeId;
        state.priority = PRIO_MED;
        state.hasDataToSend = true;
        state.dataRate = 0;
        state.packetsPerSecond = 0;
        state.packetsToSend = 0;
        TaskType initialTask = static_cast<TaskType>((nodeId - 1) % 4);
        auto initialTaskIt = m_initialTaskPlan.find(nodeId);
        if (initialTaskIt != m_initialTaskPlan.end()) {
            initialTask = initialTaskIt->second;
        }
        state.currentTask = initialTask;
        state.targetTask = initialTask;
        state.taskStartTime = 0;
        state.taskVersion = 0;
        state.confirmedTaskVersion = 0;
        state.taskSwitchPending = false;
        state.trafficLoadMultiplier = 1.0;
        RefreshTrafficPolicy(nodeId, state, initialTask, true);
        g_uavStates[nodeId] = state;

        LinkQuality lq;
        lq.snr = UtcThresholds::LINK_SAMPLE_BASE_SNR_DB;
        lq.rssi = 80;
        lq.fer = 0;
        lq.lastUpdateTime = 0;
        lq.hasMeasuredSnr = false;
        lq.firstMeasurementTimeUs = 0;
        lq.lastMeasurementTimeUs = 0;
        g_linkQualities[nodeId] = lq;

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint32_t len = BuildAccessAcceptFrame(
            buffer, sizeof(buffer), nodeId, serialNum,
            wrappedRelayTrafficKey, serverProof, 1,
            initialTask, state.taskVersion);
        if (len > 0) {
            SendFrame(buffer, len);
        }
    }

void CenterNode::HandleAccessAuth(uint16_t srcNodeId,
                                 const UnifiedFrame& frame,
                                 uint64_t receiveTimeUs){
        (void)srcNodeId;
        (void)receiveTimeUs;
        if (frame.dataLen < AccessAuthPayload::GetSize()) {
            CryptoManager::RecordAuthenticationFailure();
            return;
        }

        AccessAuthPayload auth{};
        auth.FromBuffer(frame.data);
        const auto pendingIt = m_pendingAccessAuth.find(auth.serialNum);
        const auto profileIt = m_provisionedProfiles.find(auth.serialNum);
        if (pendingIt == m_pendingAccessAuth.end() ||
            profileIt == m_provisionedProfiles.end()) {
            CryptoManager::RecordAuthenticationFailure();
            return;
        }
        const PendingAccessAuthentication pending = pendingIt->second;
        if (auth.nodeId != pending.nodeId ||
            auth.clientNonce != pending.request.clientNonce ||
            auth.serverNonce != pending.serverNonce) {
            CryptoManager::RecordAuthenticationFailure();
            return;
        }

        const PreloadedUavProfile& profile = profileIt->second;
        const SecurityTag128 expectedClientProof =
            SecurityCrypto::ComputeClientProof(
                profile.rootKey,
                pending.request.serialNum,
                pending.request.networkId,
                pending.request.profileVersion,
                pending.request.protocolVersion,
                pending.request.supportedBandMask,
                pending.request.capMcs,
                pending.request.maxPower,
                pending.request.capabilityFlags,
                pending.request.clientNonce,
                pending.serverNonce,
                pending.nodeId);
        if (!SecurityCrypto::ConstantTimeEqual(
                expectedClientProof.data(),
                auth.clientProof.data(),
                expectedClientProof.size())) {
            CryptoManager::RecordAuthenticationFailure();
            std::printf("[安全接入] HMAC认证失败 serial=%u\n", auth.serialNum);
            return;
        }

        const SecurityKey256 sessionKey = SecurityCrypto::DeriveSessionKey(
            profile.rootKey,
            pending.request.serialNum,
            pending.request.networkId,
            pending.nodeId,
            pending.request.clientNonce,
            pending.serverNonce);
        const SecurityKey256 wrappedRelayTrafficKey =
            SecurityCrypto::WrapRelayTrafficKey(
                m_relayTrafficKey, sessionKey,
                pending.request.clientNonce, pending.serverNonce);
        const SecurityTag128 serverProof = SecurityCrypto::ComputeServerProof(
            sessionKey,
            pending.request.serialNum,
            pending.request.networkId,
            pending.nodeId,
            pending.request.clientNonce,
            pending.serverNonce,
            wrappedRelayTrafficKey);

        CryptoManager::RecordAuthenticationSuccess();
        FinalizeAuthenticatedAccess(
            pending, sessionKey, wrappedRelayTrafficKey, serverProof);
        m_pendingAccessAuth.erase(pendingIt);
    }

bool CenterNode::SendFlowKeyDownlink(uint16_t recipientNodeId,
                                    FlowKeyControlPayload message,
                                    uint64_t currentTimeUs){
        const auto keyIt = m_nodeSessionKeys.find(recipientNodeId);
        if (keyIt == m_nodeSessionKeys.end()) return false;
        message.handshakeSequence = NextFlowControlSequence();
        message.sessionAuthTag =
            ComputeFlowKeySessionAuth(keyIt->second, message);
        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE]{};
        const uint32_t len = BuildFlowKeyDownlinkFrame(
            buffer, sizeof(buffer), recipientNodeId, message,
            currentTimeUs);
        if (len == 0) return false;
        SendFrame(buffer, len);
        return true;
    }

void CenterNode::HandleFlowKeyControl(uint16_t srcNodeId,
                                     const UnifiedFrame& frame,
                                     uint64_t receiveTimeUs){
        if (frame.dataLen < FlowKeyControlPayload::GetSize()) return;
        FlowKeyControlPayload message{};
        message.FromBuffer(frame.data);
        if (!message.HasValidShape() ||
            message.senderNodeId != srcNodeId ||
            frame.header.srcNodeId != srcNodeId ||
            !FlowIdMatchesEndpoints(message)) {
            return;
        }

        const auto sessionIt = m_nodeSessionKeys.find(srcNodeId);
        if (sessionIt == m_nodeSessionKeys.end() ||
            !VerifyFlowKeySessionAuth(sessionIt->second, message)) {
            return;
        }
        ReplayWindow& replayWindow =
            m_flowHandshakeReplayWindows[srcNodeId];
        if (!replayWindow.CheckAndMark(message.handshakeSequence)) {
            FlowKeyMetrics::Mutable().handshakeReplayRejects++;
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_INIT) {
            if (srcNodeId != message.srcNodeId ||
                message.keyEpoch == 0 || message.nonceA == 0 ||
                !HasPublicKey(message.publicKeyA) ||
                HasPublicKey(message.publicKeyB) ||
                m_nodeSessionKeys.find(message.dstNodeId) ==
                    m_nodeSessionKeys.end() ||
                m_flowDirectory.Find(message.flowId) != nullptr) {
                return;
            }

            CenterFlowKeyMetadata metadata{};
            metadata.identity.flowId = message.flowId;
            metadata.identity.srcNodeId = message.srcNodeId;
            metadata.identity.dstNodeId = message.dstNodeId;
            metadata.identity.epoch = message.keyEpoch;
            metadata.identity.version = message.protocolVersion;
            metadata.state = FlowKeyState::ESTABLISHING;
            metadata.publicKeyA = message.publicKeyA;
            metadata.nonceA = message.nonceA;
            metadata.createdAtUs = receiveTimeUs;
            const uint64_t maximumExpiry = receiveTimeUs +
                UtcThresholds::FLOW_KEY_LIFETIME_US;
            metadata.expiresAtUs =
                message.expiresAtUs > receiveTimeUs
                    ? std::min(message.expiresAtUs, maximumExpiry)
                    : maximumExpiry;
            metadata.authorizationVersion =
                static_cast<uint64_t>(message.protocolVersion);
            metadata.lastHandshakeSequence = message.handshakeSequence;
            metadata.sourceAuthenticated = true;
            if (!m_flowDirectory.InsertOrAssign(metadata)) return;

            FlowKeyStatistics& metrics = FlowKeyMetrics::Mutable();
            metrics.handshakeStarted++;

            FlowKeyControlPayload offer = message;
            offer.messageType = FLOW_KEY_MESSAGE_OFFER;
            offer.expiresAtUs = metadata.expiresAtUs;
            offer.sessionAuthTag.fill(0);
            if (!SendFlowKeyDownlink(message.dstNodeId, offer,
                                     receiveTimeUs)) {
                CenterFlowKeyMetadata* stored =
                    m_flowDirectory.Find(message.flowId);
                if (stored != nullptr) {
                    stored->state = FlowKeyState::FAILED;
                    m_flowDirectory.MarkModified(message.flowId);
                }
                metrics.handshakeFailed++;
            }
            return;
        }

        CenterFlowKeyMetadata* metadata =
            m_flowDirectory.Find(message.flowId);
        if (metadata == nullptr ||
            !MatchesCenterMetadata(message, *metadata) ||
            metadata->state != FlowKeyState::ESTABLISHING) {
            return;
        }
        metadata->lastHandshakeSequence = message.handshakeSequence;

        if (message.messageType == FLOW_KEY_MESSAGE_RESPONSE &&
            srcNodeId == metadata->identity.dstNodeId &&
            message.nonceB != 0 && HasPublicKey(message.publicKeyB)) {
            metadata->nonceB = message.nonceB;
            metadata->publicKeyB = message.publicKeyB;
            metadata->destinationAuthenticated = true;
            m_flowDirectory.MarkModified(message.flowId);
            FlowKeyControlPayload forwarded = message;
            forwarded.sessionAuthTag.fill(0);
            SendFlowKeyDownlink(metadata->identity.srcNodeId,
                                forwarded, receiveTimeUs);
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_CONFIRM &&
            srcNodeId == metadata->identity.srcNodeId &&
            metadata->destinationAuthenticated &&
            message.nonceB == metadata->nonceB &&
            message.publicKeyB == metadata->publicKeyB) {
            metadata->sourceConfirmed = true;
            m_flowDirectory.MarkModified(message.flowId);
            FlowKeyControlPayload forwarded = message;
            forwarded.sessionAuthTag.fill(0);
            SendFlowKeyDownlink(metadata->identity.dstNodeId,
                                forwarded, receiveTimeUs);
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_CONFIRM &&
            srcNodeId == metadata->identity.dstNodeId &&
            metadata->sourceConfirmed &&
            message.nonceB == metadata->nonceB &&
            message.publicKeyB == metadata->publicKeyB) {
            metadata->destinationConfirmed = true;
            metadata->state = FlowKeyState::ACTIVE;
            m_flowDirectory.MarkModified(message.flowId);
            FlowKeyStatistics& metrics = FlowKeyMetrics::Mutable();
            metrics.handshakeSuccess++;
            metrics.handshakeLatencySamples++;
            const uint64_t latencyUs =
                receiveTimeUs >= metadata->createdAtUs
                    ? receiveTimeUs - metadata->createdAtUs
                    : 0;
            metrics.handshakeLatencyTotalUs += latencyUs;
            metrics.handshakeLatencyMaxUs = std::max(
                metrics.handshakeLatencyMaxUs, latencyUs);
            metrics.activeFlowKeys++;

            FlowKeyControlPayload activate = message;
            activate.messageType = FLOW_KEY_MESSAGE_ACTIVATE;
            activate.senderNodeId = 0;
            activate.keyConfirmation.fill(0);
            activate.sessionAuthTag.fill(0);
            // Activate the destination first so it is ready before the source
            // is allowed to release queued ciphertext.
            SendFlowKeyDownlink(metadata->identity.dstNodeId,
                                activate, receiveTimeUs);
            SendFlowKeyDownlink(metadata->identity.srcNodeId,
                                activate, receiveTimeUs);
            return;
        }

        if (message.messageType == FLOW_KEY_MESSAGE_FAILURE) {
            metadata->state = FlowKeyState::FAILED;
            m_flowDirectory.MarkModified(message.flowId);
            FlowKeyMetrics::Mutable().handshakeFailed++;
            SendFlowFailureToEndpoints(*metadata,
                                       static_cast<FlowKeyFailureCode>(
                                           message.failureCode),
                                       receiveTimeUs);
        }
    }

void CenterNode::ProcessFlowKeyDirectory(uint64_t currentTimeUs){
        if (currentTimeUs < m_nextFlowKeyMaintenanceUs) return;
        m_nextFlowKeyMaintenanceUs = currentTimeUs +
            UtcThresholds::FLOW_KEY_MAINTENANCE_INTERVAL_US;
        m_flowDirectory.ForEachMutable(
            [currentTimeUs](CenterFlowKeyMetadata& metadata) {
                bool modified = false;
                if (metadata.state == FlowKeyState::ESTABLISHING &&
                    currentTimeUs >= metadata.createdAtUs +
                    UtcThresholds::FLOW_KEY_HANDSHAKE_TIMEOUT_US) {
                    metadata.state = FlowKeyState::FAILED;
                    FlowKeyStatistics& metrics = FlowKeyMetrics::Mutable();
                    metrics.handshakeTimeout++;
                    metrics.handshakeFailed++;
                    SendFlowFailureToEndpoints(
                        metadata, FLOW_KEY_FAILURE_TIMEOUT, currentTimeUs);
                    modified = true;
                }
                else if (metadata.state == FlowKeyState::ACTIVE &&
                         currentTimeUs >= metadata.expiresAtUs) {
                    metadata.state = FlowKeyState::EXPIRED;
                    FlowKeyStatistics& metrics = FlowKeyMetrics::Mutable();
                    metrics.expiredFlowKeys++;
                    if (metrics.activeFlowKeys > 0) metrics.activeFlowKeys--;
                    modified = true;
                }
                if (modified) {
                    m_flowDirectory.MarkModified(metadata.identity.flowId);
                }
            });
        m_flowDirectory.RemoveTerminalFlows(
            currentTimeUs,
            UtcThresholds::FLOW_KEY_TERMINAL_RETENTION_US);
    }

} // namespace utc
