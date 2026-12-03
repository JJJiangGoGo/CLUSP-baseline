#include "uav-node.h"

namespace utc {

void UavNode::CreateUavNodes(uint32_t nUavs){
        m_uavInfos.clear();
        m_nextSerial = FactoryProfileProvisioner::SERIAL_BASE;
        ResetResourceExecutionStatistics();
        CryptoManager::ResetStatistics();
        for (uint32_t i = 0; i < nUavs; ++i) {
            UavNodeInfo info;
            info.idx = i;
            info.preloadedProfile = FactoryProfileProvisioner::Build(i);
            info.serialNum = info.preloadedProfile.serialNum;
            m_nextSerial = info.serialNum + 1;
            info.nodeId = i+1;
            // 导航初值的水平坐标来自场景级位置注册表，保证与频段选择、
            // 传播时延、Spectrum 和 MIMO 使用同一份一次性生成的位置。
            // Z 仍是终端自己的导航高度估计，不参与默认二维射频距离。
            {
                const UavPosition2d position =
                    UavPositionModel::GetPosition(info.nodeId);
                info.navigation.positionXcm = position.xKm * 100000.0;
                info.navigation.positionYcm = position.yKm * 100000.0;
                info.navigation.positionZcm =
                    10000.0 + static_cast<double>(i % 5u) * 500.0;
                info.navigation.lastUpdateUs = 0;
                info.navigation.initialized = true;
            }
            info.sessionKey.fill(0);
            info.relayTrafficKey.fill(0);
            info.sessionKeyValid = false;
            info.relayTrafficKeyValid = false;
            info.flowKeys.clear();
            info.outboundFlowByDestination.clear();
            info.nextFlowCounter = 1;
            info.nextFlowControlSequence = 1;
            info.nextFlowLifecycleCheckUs = 0;
            info.flowControlReplayWindow = ReplayWindow{};
            info.accessClientNonce = 0;
            info.accessServerNonce = 0;
            info.pendingAccessNodeId = 0;
            info.accessChallengeValid = false;
            info.hasJoined = false;
            info.seqNum = 0;
            info.pendingData = 0;
            info.pendingPackets.clear();
            info.nextTrafficGenerationUs = 0;
            info.configuredTrafficIntervalUs = 0;
            info.configuredTrafficDstNodeId = BROADCAST_NODE_ID;
            info.configuredDirectToCenter = true;
            info.trafficFlowVersion = 0;
            info.trafficPolicyInstalled = false;
            info.nextQueueStatusReportUs = 0;
            info.lastQueueStatusHeartbeatUs = 0;
            info.lastReportedPendingData = 0;
            info.lastReportedOldestAgeUs = 0;
            info.loadChangePending = false;
            info.loadChangeBaselineSlots = 0;
            info.packetsSent = 0;
            info.currentPower = 1;
            // 错开启动时间，避免碰撞
            info.nextActionTimeUs = UavConfig::INITIAL_DELAY_US + i * UavConfig::START_STEP_US;
            m_uavInfos[i] = info;
        }
        printf("[UAV] 创建 %u 个UAV节点；已加载 %u 份预烧录通信Profile (networkId=0x%04X, profileVersion=%u)\n",
               nUavs, nUavs,
               static_cast<unsigned>(FactoryProfileProvisioner::DEFAULT_NETWORK_ID),
               1u);
    }

void UavNode::HandleAccessChallenge(const UnifiedFrame& frame,
                                      uint64_t receiveTimeUs){
        if (frame.dataLen < AccessChallengePayload::GetSize()) return;
        AccessChallengePayload challenge{};
        challenge.FromBuffer(frame.data);

        for (auto& kv : m_uavInfos) {
            auto& uav = kv.second;
            if (uav.hasJoined || uav.serialNum != challenge.serialNum) {
                continue;
            }
            if (!uav.preloadedProfile.IsProvisioned() ||
                challenge.networkId != uav.preloadedProfile.networkId ||
                challenge.clientNonce != uav.accessClientNonce ||
                challenge.serverNonce == 0 || challenge.nodeId == 0) {
                CryptoManager::RecordAuthenticationFailure();
                return;
            }

            uav.accessServerNonce = challenge.serverNonce;
            uav.pendingAccessNodeId = challenge.nodeId;
            uav.accessChallengeValid = true;

            AccessAuthPayload auth{};
            auth.nodeId = challenge.nodeId;
            auth.serialNum = uav.serialNum;
            auth.clientNonce = uav.accessClientNonce;
            auth.serverNonce = uav.accessServerNonce;
            auth.clientProof = SecurityCrypto::ComputeClientProof(
                uav.preloadedProfile.rootKey,
                uav.preloadedProfile.serialNum,
                uav.preloadedProfile.networkId,
                static_cast<uint8_t>(std::min<uint16_t>(
                    uav.preloadedProfile.profileVersion, 255)),
                uav.preloadedProfile.protocolVersion,
                uav.preloadedProfile.supportedBandMask,
                uav.preloadedProfile.maxMcs,
                uav.preloadedProfile.maxPower,
                uav.preloadedProfile.capabilityFlags,
                uav.accessClientNonce,
                uav.accessServerNonce,
                uav.pendingAccessNodeId);

            uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
            const uint32_t len = BuildAccessAuthFrame(
                buffer, sizeof(buffer), auth);
            if (len > 0) {
                SendFrame(buffer, len);
            }
            (void)receiveTimeUs;
            return;
        }
    }

void UavNode::HandleAccessAccept(const UnifiedFrame& frame,
                                   uint64_t receiveTimeUs){
        if (frame.dataLen < AccessAcceptPayload::GetSize()) return;

        AccessAcceptPayload accept{};
        accept.FromBuffer(frame.data);

        for (auto& kv : m_uavInfos) {
            auto& uav = kv.second;
            if (uav.hasJoined || uav.serialNum != accept.serialNum) {
                continue;
            }
            if (!uav.accessChallengeValid ||
                accept.nodeId != uav.pendingAccessNodeId) {
                CryptoManager::RecordAuthenticationFailure();
                return;
            }

            const SecurityKey256 derivedSessionKey =
                SecurityCrypto::DeriveSessionKey(
                    uav.preloadedProfile.rootKey,
                    uav.preloadedProfile.serialNum,
                    uav.preloadedProfile.networkId,
                    accept.nodeId,
                    uav.accessClientNonce,
                    uav.accessServerNonce);
            const SecurityTag128 expectedServerProof =
                SecurityCrypto::ComputeServerProof(
                    derivedSessionKey,
                    uav.preloadedProfile.serialNum,
                    uav.preloadedProfile.networkId,
                    accept.nodeId,
                    uav.accessClientNonce,
                    uav.accessServerNonce,
                    accept.wrappedRelayTrafficKey);
            if (!SecurityCrypto::ConstantTimeEqual(
                    expectedServerProof.data(),
                    accept.serverProof.data(),
                    expectedServerProof.size())) {
                CryptoManager::RecordAuthenticationFailure();
                std::printf("[安全接入] UAV serial=%u 中心证明验证失败\n",
                            uav.serialNum);
                return;
            }

            const SecurityKey256 relayTrafficKey =
                SecurityCrypto::UnwrapRelayTrafficKey(
                    accept.wrappedRelayTrafficKey,
                    derivedSessionKey,
                    uav.accessClientNonce,
                    uav.accessServerNonce);

            uav.nodeId = accept.nodeId;
            uav.sessionKey = derivedSessionKey;
            uav.relayTrafficKey = relayTrafficKey;
            uav.sessionKeyValid = true;
            uav.relayTrafficKeyValid = true;
            uav.accessChallengeValid = false;
            CryptoManager::RecordSessionKeyInstalled();
            uav.hasJoined = true;
            uav.nextActionTimeUs = 0;
            uav.currentPower = accept.defaultPower;
            DynamicPowerController::SetInitialPowerLevel(
                uav.nodeId, uav.currentPower);
            TaskType initialTask = static_cast<TaskType>(accept.initialTask);
            uav.currentTask = IsValidTaskType(initialTask) ? initialTask : TASK_IDLE;
            uav.taskVersion = accept.taskVersion;
            uav.taskStartTime = receiveTimeUs;
            uav.pendingPackets.clear();
            uav.pendingData = 0;
            uav.nextTrafficGenerationUs = 0;
            uav.trafficPolicyInstalled = false;
            uav.nextQueueStatusReportUs = receiveTimeUs +
                UtcThresholds::QUEUE_STATUS_MIN_INTERVAL_US;
            uav.lastQueueStatusHeartbeatUs = receiveTimeUs;
            uav.lastReportedPendingData = 0;
            SimulationMetrics::RecordAccessComplete(uav.serialNum, receiveTimeUs);
            return;
        }

        std::printf("[警告] 接入接受帧: 未找到 serialNum=%u 的 UAV\n",
                    accept.serialNum);
    }

void UavNode::SendAccessRequest(uint32_t uavIdx, uint64_t currentTimeUs){
        auto& uav = m_uavInfos[uavIdx];
        if (uav.hasJoined) return;

        SimulationMetrics::RecordAccessRequest(uav.serialNum, currentTimeUs);

        if (!uav.preloadedProfile.IsProvisioned()) {
            std::printf("[安全接入] UAV index=%u 未预烧录有效Profile，拒绝接入\n",
                        uav.idx);
            return;
        }
        uav.accessClientNonce = SecurityCrypto::MakeNonce64(
            uav.preloadedProfile.rootKey, uav.preloadedProfile.serialNum,
            currentTimeUs, uav.accessRetryCount, 0x434c4e54u);
        uav.accessServerNonce = 0;
        uav.pendingAccessNodeId = 0;
        uav.accessChallengeValid = false;

        AccessReqPayload request{};
        request.serialNum = uav.preloadedProfile.serialNum;
        request.networkId = uav.preloadedProfile.networkId;
        request.profileVersion = static_cast<uint8_t>(
            std::min<uint16_t>(uav.preloadedProfile.profileVersion, 255));
        request.protocolVersion = uav.preloadedProfile.protocolVersion;
        request.supportedBandMask = uav.preloadedProfile.supportedBandMask;
        request.capMcs = uav.preloadedProfile.maxMcs;
        request.maxPower = uav.preloadedProfile.maxPower;
        request.defaultAccessChannel = uav.preloadedProfile.defaultAccessChannel;
        request.capabilityFlags = uav.preloadedProfile.capabilityFlags;
        request.clientNonce = uav.accessClientNonce;

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        uint32_t len = BuildAccessRequestFrame(buffer, sizeof(buffer), request);
        if (len > 0) {
            SendFrame(buffer, len);
        }
    }

} // namespace utc
