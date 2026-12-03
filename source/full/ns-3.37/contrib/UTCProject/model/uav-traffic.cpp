#include "uav-node.h"

namespace utc {

void UavNode::SetTrafficGenerationEndTimeUs(uint64_t cutoffUs){
        m_trafficGenerationEndTimeUs = cutoffUs;
    }

void UavNode::ConfigureTaskAckRedundancy(uint8_t copies){
        m_taskAckRedundancyCopies = std::max<uint8_t>(1, copies);
    }

uint64_t UavNode::GetPendingPacketCount(TaskType task){
        uint64_t total = 0;
        for (const auto& kv : m_uavInfos) {
            for (const PendingBusinessPacket& packet : kv.second.pendingPackets) {
                if (packet.task == task) {
                    total++;
                }
            }
        }
        return total;
    }

uint64_t UavNode::GetTotalPendingPacketCount(){
        uint64_t total = 0;
        for (const auto& kv : m_uavInfos) {
            total += kv.second.pendingPackets.size();
        }
        return total;
    }

uint64_t UavNode::GetOldestPendingAgeUs(uint64_t currentTimeUs){
        uint64_t oldestGenerationUs = currentTimeUs;
        bool found = false;
        for (const auto& kv : m_uavInfos) {
            for (const PendingBusinessPacket& packet : kv.second.pendingPackets) {
                if (!found || packet.generationTimeUs < oldestGenerationUs) {
                    oldestGenerationUs = packet.generationTimeUs;
                    found = true;
                }
            }
        }
        return found && currentTimeUs >= oldestGenerationUs
            ? currentTimeUs - oldestGenerationUs
            : 0;
    }

uint64_t UavNode::GetNodeOldestPendingAgeUs(
        uint16_t nodeId,
        uint64_t currentTimeUs){
        const UavNodeInfo* uav = GetUavInfoByNodeId(nodeId);
        const uint64_t retainedAge = m_businessReliability ? m_businessReliability->OldestAge(nodeId, currentTimeUs) : 0;
        if (uav == nullptr || uav->pendingPackets.empty()) return retainedAge;
        uint64_t oldestGenerationUs = currentTimeUs;
        for (const PendingBusinessPacket& packet : uav->pendingPackets) {
            oldestGenerationUs = std::min(
                oldestGenerationUs,
                packet.generationTimeUs);
        }
        const uint64_t queueAge = currentTimeUs >= oldestGenerationUs ? currentTimeUs-oldestGenerationUs : 0;
        return std::max(queueAge, retainedAge);
    }

void UavNode::SendFrame(const uint8_t* data, uint32_t len){
        if (g_phyTxCallback) {
            g_phyTxCallback(data, len);
        }
    }

void UavNode::OnFrameReceived(uint16_t srcNodeId, const uint8_t* data, uint32_t len,
                                uint32_t targetUavIdx ,
                                uint64_t receiveTimeUs ){
        (void)srcNodeId;
        if (!data || len < 20) return;

        UnifiedFrame frame;
        if (!frame.FromBuffer(data, len)) {
            return;
        }

        if (frame.header.frameType == FRAME_TYPE_ACCESS_CHALLENGE) {
            HandleAccessChallenge(frame, receiveTimeUs);
            return;
        }
        if (frame.header.frameType == FRAME_TYPE_ACCESS_ACCEPT) {
            HandleAccessAccept(frame, receiveTimeUs);
            return;
        }

        uint32_t uavIdx = targetUavIdx;
        if (uavIdx == 0xFFFFFFFF)
        {
            uavIdx = FindUavByNodeId(frame.header.dstNodeId);
        }


        if (frame.header.dstNodeId == BROADCAST_NODE_ID)
        {
            // Legacy后端只投递一份广播帧，targetUavIdx使用全体哨兵，
            // 因此需要在这里遍历全部UAV。Spectrum后端为每条严格星型
            // 链路分别发送一份控制帧，接收回调已经给出唯一UAV索引；
            // 此时只能处理该UAV，不能再次遍历，否则同一控制命令会被
            // 每架UAV重复执行N次，并触发大量重复任务确认。
            if (targetUavIdx != 0xFFFFFFFFu)
            {
                HandleBcnNav(targetUavIdx, frame, receiveTimeUs);
            }
            else
            {
                for (auto& kv : m_uavInfos)
                {
                    HandleBcnNav(kv.first, frame, receiveTimeUs);
                }
            }
            return;
        }


        if (uavIdx == 0xFFFFFFFF)
            return;


        switch (frame.header.frameType) {
            case FRAME_TYPE_BCN_NAV:
                HandleBcnNav(uavIdx, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_DATA_FORWARD:
                HandleDataForward(uavIdx, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_FLOW_KEY_DOWNLINK:
                HandleFlowKeyDownlink(uavIdx, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_ACCESS_ACCEPT:
                break;
            default:
                break;
        }
    }

void UavNode::DiscardPendingPacketsForTaskSwitch(UavNodeInfo& uav){
        uint32_t droppedByTask[4] = {0, 0, 0, 0};
        for (const PendingBusinessPacket& packet : uav.pendingPackets) {
            const uint8_t taskIndex = static_cast<uint8_t>(packet.task);
            if (taskIndex < 4) {
                droppedByTask[taskIndex]++;
            }
        }
        for (uint8_t taskIndex = 0; taskIndex < 4; ++taskIndex) {
            if (droppedByTask[taskIndex] > 0) {
                SimulationMetrics::RecordTaskSwitchDrop(
                    static_cast<TaskType>(taskIndex),
                    droppedByTask[taskIndex]);
            }
        }
        uav.pendingPackets.clear();
        uav.pendingData = 0;
    }

void UavNode::HandleDataForward(uint32_t uavIdx, const UnifiedFrame& frame, uint64_t receiveTimeUs){
        if (uavIdx == 0xFFFFFFFF) return;
        auto& uav = m_uavInfos[uavIdx];
        if (!uav.hasJoined) return;

        if (frame.dataLen > 0) {

            // ===== UAV 收到转发包：需要解码 =====
            uint8_t decodedData[BufferConfig::MAX_PAYLOAD_SIZE];
            uint32_t decodedLen = 0;
            const auto receivedRedundancy = RepetitionCoder::FromUint8(
                UnpackRedundancyLevel(frame.nav.reserved));
            if (g_cascadedCodingEnabled) {

                decodedLen = CascadedCoder::Decode(frame.data, frame.dataLen,
                                                   decodedData, receivedRedundancy);

            } else if (g_repetitionCodingEnabled) {
                decodedLen = RepetitionCoder::Decode(frame.data, frame.dataLen,
                                                     decodedData, receivedRedundancy);
            } else {
                memcpy(decodedData, frame.data, frame.dataLen);
                decodedLen = frame.dataLen;
            }

            if (decodedLen > 0) {
                const TaskType sourceTask = UnpackTaskType(frame.nav.reserved);
                const TaskType safeTask = IsValidTaskType(sourceTask)
                    ? sourceTask
                    : TASK_IDLE;
                const uint8_t sourceVersion =
                    UnpackTaskVersion(frame.nav.reserved);

                if (frame.header.flowId == 0 ||
                    frame.header.flowKeyEpoch == 0 ||
                    decodedLen != BufferConfig::MAX_PAYLOAD_SIZE) {
                    FlowKeyMetrics::Mutable().e2eShapeRejects++;
                    return;
                }

                auto flowIt = uav.flowKeys.find(frame.header.flowId);
                if (flowIt == uav.flowKeys.end()) {
                    FlowKeyMetrics::Mutable().e2eUnknownFlowRejects++;
                    return;
                }
                EndpointFlowKeyState& flowState = flowIt->second;
                if (flowState.state != FlowKeyState::ACTIVE ||
                    !flowState.flowKeyValid) {
                    FlowKeyMetrics::Mutable().e2eInactiveFlowRejects++;
                    return;
                }
                if (flowState.identity.srcNodeId != frame.header.srcNodeId ||
                    flowState.identity.dstNodeId != uav.nodeId ||
                    flowState.identity.epoch != frame.header.flowKeyEpoch) {
                    FlowKeyMetrics::Mutable().e2eFlowIdentityRejects++;
                    return;
                }
                if (receiveTimeUs >= flowState.expiresAtUs) {
                    FlowKeyMetrics::Mutable().e2eExpiredFlowRejects++;
                    return;
                }

                FlowAeadContext aad{};
                aad.srcNodeId = frame.header.srcNodeId;
                aad.dstNodeId = frame.header.dstNodeId;
                aad.flowId = frame.header.flowId;
                aad.packetSequence = frame.header.superframeNum;
                aad.keyEpoch = frame.header.flowKeyEpoch;
                aad.protocolVersion = flowState.identity.version;
                aad.frameType = FRAME_TYPE_DATA_FORWARD;
                SecurityTag128 tag{};
                memcpy(tag.data(),
                       decodedData + CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                       tag.size());
                if (!FlowKeyCrypto::Decrypt(
                        flowState.flowKey,
                        aad,
                        decodedData,
                        CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                        tag,
                        decodedData,
                        CryptoManager::PLAINTEXT_PAYLOAD_SIZE)) {
                    FlowKeyMetrics::Mutable().ciphertextTamperRejects++;
                    return;
                }
                if (!flowState.dataReplayWindow.CheckAndMark(
                        frame.header.superframeNum)) {
                    FlowKeyMetrics::Mutable().e2eReplayRejects++;
                    return;
                }
                FlowKeyMetrics::Mutable().e2eDecryptCount++;

                uint64_t generationTimeUs = 0;
                const bool plaintextValid = ValidateBusinessPayload(
                    decodedData,
                    CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                    frame.header.srcNodeId,
                    static_cast<uint8_t>(safeTask),
                    sourceVersion,
                    frame.header.superframeNum,
                    &generationTimeUs);
                CryptoManager::RecordValidation(plaintextValid);
                if (!plaintextValid) {
                    FlowKeyMetrics::Mutable().e2ePayloadValidationRejects++;
                    return;
                }

                // 中心未解密转发负载；只有最终目标UAV完成解密和明文校验后
                // 才计入最终业务接收。
                if (m_businessReliability) m_businessReliability->Validated(frame, receiveTimeUs);
                g_uavPacketsReceived++;
                g_totalBytesReceived += CryptoManager::PLAINTEXT_PAYLOAD_SIZE;
                SimulationMetrics::RecordBusinessDelivered(
                    safeTask,
                    generationTimeUs,
                    receiveTimeUs,
                    false,
                    CryptoManager::PLAINTEXT_PAYLOAD_SIZE);
                NomaSicEngine::RecordBusinessDelivered(
                    frame.header.srcNodeId,
                    frame.header.superframeNum,
                    generationTimeUs,
                    receiveTimeUs);
                MimoSpatialMultiplexingEngine::RecordBusinessDelivered(
                    frame.header.srcNodeId,
                    frame.header.superframeNum,
                    generationTimeUs,
                    receiveTimeUs);
                LatencyGuard::RecordDelivered(
                    safeTask,
                    UnpackLatencyProtected(frame.nav.reserved),
                    generationTimeUs,
                    receiveTimeUs);
            }else {
                // 每100次打印一次失败
                static uint32_t decodeFailCount = 0;
                if (++decodeFailCount % 100 == 0) {
                    printf("[调试-转发失败] dataLen=%u, 解码失败次数=%u\n",
                       frame.dataLen, decodeFailCount);
                }
            }
        }
    }

bool UavNode::SendQueueStatusReport(
        uint32_t uavIdx, uint64_t currentTimeUs){
        auto& uav = m_uavInfos[uavIdx];
        if (!uav.hasJoined) {
            return false;
        }

        NavCorrectionField nav{};
        nav.velCorrectionX = static_cast<int32_t>(std::min<size_t>(
            uav.pendingPackets.size() + (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0), static_cast<size_t>(INT32_MAX)));
        nav.velCorrectionY = static_cast<int32_t>(std::min<uint64_t>(
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs),
            static_cast<uint64_t>(INT32_MAX)));
        nav.velCorrectionZ = static_cast<int32_t>(
            uav.configuredTrafficIntervalUs);
        nav.refTimeUs = static_cast<uint32_t>(currentTimeUs & 0xFFFFFFFFu);
        nav.confidence = UtcThresholds::NAV_CONFIDENCE_DEFAULT;
        nav.reserved = PackTaskStatus(
            uav.currentTask,
            uav.taskVersion,
            false,
            uav.resourceCommandExecuted,
            uav.resourceGrantValid,
            uav.resourceReservationClass,
            uav.scheduledSlotCount,
            uav.currentPower,
            true);

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint32_t len = BuildDataReportFrame(
            buffer, sizeof(buffer), uav.nodeId, BROADCAST_NODE_ID,
            uav.seqNum, currentTimeUs, nav, nullptr, 0);
        if (len == 0) {
            return false;
        }
        SendFrame(buffer, len);
        uav.lastReportedPendingData = static_cast<uint32_t>(uav.pendingPackets.size() + (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0));
        uav.lastReportedOldestAgeUs =
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs);
        uav.lastQueueStatusHeartbeatUs = currentTimeUs;
        uav.nextQueueStatusReportUs = currentTimeUs +
            UtcThresholds::QUEUE_STATUS_MIN_INTERVAL_US;
        m_queueStatusReportsSent++;
        return true;
    }

void UavNode::MaybeSendQueueStatus(
        uint32_t uavIdx, uint64_t currentTimeUs){
        auto& uav = m_uavInfos[uavIdx];
        const uint64_t retryDemand = m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0;
        const bool newRetryOnlyDemand = uav.pendingPackets.empty() && retryDemand > 0 && uav.lastReportedPendingData == 0;
        if (!uav.hasJoined ||
            (currentTimeUs < uav.nextQueueStatusReportUs && !newRetryOnlyDemand)) {
            return;
        }
        const uint32_t pendingCount = static_cast<uint32_t>(uav.pendingPackets.size() +
            (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0));
        const uint32_t pendingDelta = pendingCount >=
                uav.lastReportedPendingData
            ? pendingCount - uav.lastReportedPendingData
            : uav.lastReportedPendingData - pendingCount;
        const bool emptyTransition =
            (pendingCount == 0) !=
            (uav.lastReportedPendingData == 0);
        const uint64_t oldestAgeUs =
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs);
        const bool ageAlertCrossed =
            oldestAgeUs >= UtcThresholds::QUEUE_STATUS_AGE_ALERT_US &&
            uav.lastReportedOldestAgeUs <
                UtcThresholds::QUEUE_STATUS_AGE_ALERT_US;
        const bool meaningfulQueueChange =
            emptyTransition ||
            pendingDelta >= UtcThresholds::QUEUE_STATUS_MIN_PACKET_DELTA ||
            ageAlertCrossed;
        const bool heartbeatDue =
            currentTimeUs >= uav.lastQueueStatusHeartbeatUs +
                UtcThresholds::QUEUE_STATUS_HEARTBEAT_US;
        if (meaningfulQueueChange || heartbeatDue) {
            SendQueueStatusReport(uavIdx, currentTimeUs);
        }
        else {
            uav.nextQueueStatusReportUs = currentTimeUs +
                UtcThresholds::QUEUE_STATUS_MIN_INTERVAL_US;
        }
    }

bool UavNode::SendTaskAckReport(uint32_t uavIdx, uint64_t currentTimeUs){
        auto& uav = m_uavInfos[uavIdx];
        if (!uav.hasJoined || !uav.taskAckPending) {
            return false;
        }

        NavCorrectionField nav{};
        nav.velCorrectionX = static_cast<int32_t>(std::min<size_t>(
            uav.pendingPackets.size() + (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0), static_cast<size_t>(INT32_MAX)));
        nav.velCorrectionY = static_cast<int32_t>(std::min<uint64_t>(
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs),
            static_cast<uint64_t>(INT32_MAX)));
        nav.velCorrectionZ = static_cast<int32_t>(
            uav.configuredTrafficIntervalUs);
        nav.refTimeUs = static_cast<uint32_t>(currentTimeUs & 0xFFFFFFFFu);
        nav.confidence = UtcThresholds::NAV_CONFIDENCE_DEFAULT;
        nav.reserved = PackTaskStatus(
            uav.currentTask,
            uav.taskVersion,
            true,
            uav.resourceCommandExecuted,
            uav.resourceGrantValid,
            uav.resourceReservationClass,
            uav.scheduledSlotCount,
            uav.currentPower);

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint32_t len = BuildDataReportFrame(
            buffer,
            sizeof(buffer),
            uav.nodeId,
            BROADCAST_NODE_ID,
            uav.seqNum,
            currentTimeUs,
            nav,
            nullptr,
            0);
        if (len == 0) {
            return false;
        }

        const uint8_t copies = std::max<uint8_t>(
            1,
            m_taskAckRedundancyCopies);
        for (uint8_t copy = 0; copy < copies; ++copy) {
            SendFrame(buffer, len);
            m_taskAckReportsSent++;
            if (copy > 0) {
                m_taskAckRedundantCopiesSent++;
            }
        }
        // 任务确认帧同样携带当前队列遥测。
        uav.lastReportedPendingData = static_cast<uint32_t>(uav.pendingPackets.size() + (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0));
        uav.lastReportedOldestAgeUs =
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs);
        uav.lastQueueStatusHeartbeatUs = currentTimeUs;
        uav.nextQueueStatusReportUs = currentTimeUs +
            UtcThresholds::QUEUE_STATUS_MIN_INTERVAL_US;
        uav.taskChanged = false;
        uav.taskAckPending = false;
        return true;
    }

void UavNode::GeneratePendingTraffic(UavNodeInfo& uav,
                                       uint64_t currentTimeUs){
        if (!uav.hasJoined || !uav.trafficPolicyInstalled ||
            uav.configuredTrafficIntervalUs == 0) {
            return;
        }

        const uint64_t intervalUs = uav.configuredTrafficIntervalUs;
        if (uav.nextTrafficGenerationUs == 0) {
            uav.nextTrafficGenerationUs = currentTimeUs + intervalUs;
            return;
        }

        uint32_t generatedThisCall = 0;
        while (currentTimeUs >= uav.nextTrafficGenerationUs &&
               (m_trafficGenerationEndTimeUs == 0 ||
                uav.nextTrafficGenerationUs < m_trafficGenerationEndTimeUs) &&
               generatedThisCall <
                   UtcThresholds::TRAFFIC_GENERATION_BURST_CAP) {
            const uint64_t generationTimeUs =
                uav.nextTrafficGenerationUs;
            uav.nextTrafficGenerationUs += intervalUs;
            generatedThisCall++;

            // A packet is generated even when the bounded source queue cannot
            // accept it.  Record offered traffic before the capacity check so
            // completion/loss accounting includes source-queue drops.
            SimulationMetrics::RecordBusinessGenerated(
                uav.currentTask,
                uav.configuredDirectToCenter,
                BufferConfig::MAX_PAYLOAD_SIZE);

            if (uav.pendingPackets.size() >=
                UtcThresholds::TRAFFIC_QUEUE_MAX_PACKETS) {
                SimulationMetrics::RecordQueueDrop(uav.currentTask, 1);
                continue;
            }

            PendingBusinessPacket packet;
            packet.generationTimeUs = generationTimeUs;
            packet.task = uav.currentTask;
            packet.dstNodeId = uav.configuredTrafficDstNodeId;
            packet.directToCenter = uav.configuredDirectToCenter;
            uav.pendingPackets.push_back(packet);
            uav.pendingData = static_cast<uint32_t>(
                uav.pendingPackets.size());
        }
    }

bool UavNode::SendDataReport(uint32_t uavIdx,
                               uint64_t currentTimeUs){
        auto& uav = m_uavInfos[uavIdx];
        if (m_businessReliability && !m_businessReliability->CanSubmit(uav.nodeId)) return false;

        if (!uav.hasJoined || uav.pendingPackets.empty()) {
            return false;
        }

        // v14: UAV端不再执行任务优先级比较；中心通过资源授权
        // 决定何时发送，终端只按FIFO取出最早采集的数据。
        const auto packetIt = uav.pendingPackets.begin();
        const PendingBusinessPacket packet = *packetIt;
        const uint64_t packetAgeUs = currentTimeUs >= packet.generationTimeUs
            ? currentTimeUs - packet.generationTimeUs
            : 0;
        const bool latencyProtected = LatencyGuard::IsUrgentAge(packetAgeUs);

        // 构建导航域（复用为测量上报）
        NavCorrectionField nav;
        double snr = LinkBudgetModel::EstimateSnrDb(
            UavPositionModel::GetDistanceKm(uav.nodeId) * 1000.0,
            uav.bandId,
            uav.currentPower);
        snr = PredictiveLinkHealing::ApplyStressSnr(
            uav.nodeId, currentTimeUs, snr);
        if (uav.bandId == static_cast<uint8_t>(BAND_MMWAVE)) {
            snr -= m_mmWaveDegradationDb;
        }
        else if (uav.bandId == static_cast<uint8_t>(BAND_THZ)) {
            snr -= m_terahertzDegradationDb;
        }
        const double rssi =
            UtcThresholds::LINK_SAMPLE_RSSI_BASE_DB +
            snr * UtcThresholds::LINK_SAMPLE_RSSI_SNR_FACTOR;
        double fer =
            UtcThresholds::LINK_SAMPLE_BASE_FER_PERCENT +
            static_cast<double>(
                rand() % UtcThresholds::LINK_SAMPLE_FER_RANDOM_RANGE);
        if (g_nodeTxPackets[uav.nodeId] > 0) {
            fer = static_cast<double>(g_nodeErrorPackets[uav.nodeId]) /
                  static_cast<double>(g_nodeTxPackets[uav.nodeId]) * 100.0;
        }
        fer = PredictiveLinkHealing::ApplyStressFer(
            uav.nodeId, currentTimeUs, fer);
        nav.posCorrectionX = static_cast<int32_t>(snr * 100);
        nav.posCorrectionY = static_cast<int32_t>(rssi * 100);
        nav.posCorrectionZ = static_cast<int32_t>(fer * 100);
        const uint32_t remainingPackets =
            uav.pendingPackets.size() > 0
                ? static_cast<uint32_t>(uav.pendingPackets.size() - 1)
                : 0;
        uint64_t oldestRemainingAgeUs = 0;
        if (uav.pendingPackets.size() > 1) {
            const uint64_t oldestGenerationUs =
                std::next(uav.pendingPackets.begin())->generationTimeUs;
            oldestRemainingAgeUs =
                currentTimeUs >= oldestGenerationUs
                    ? currentTimeUs - oldestGenerationUs
                    : 0;
        }
        nav.velCorrectionX = static_cast<int32_t>(remainingPackets + (m_businessReliability ?
            m_businessReliability->Demand(uav.nodeId, currentTimeUs) +
            m_businessReliability->ProspectiveDemand(uav.nodeId, static_cast<uint8_t>(packet.task), packet.generationTimeUs, currentTimeUs) : 0));
        nav.velCorrectionY = static_cast<int32_t>(std::min<uint64_t>(
            oldestRemainingAgeUs, static_cast<uint64_t>(INT32_MAX)));
        nav.velCorrectionZ = static_cast<int32_t>(
            uav.configuredTrafficIntervalUs);
        nav.refTimeUs = static_cast<uint32_t>(
            packet.generationTimeUs & 0xFFFFFFFFu);
        nav.confidence = UtcThresholds::NAV_CONFIDENCE_DEFAULT;
        nav.reserved = PackTaskStatus(
            packet.task,
            uav.taskVersion,
            uav.taskAckPending,
            uav.resourceCommandExecuted,
            uav.resourceGrantValid,
            uav.resourceReservationClass,
            uav.scheduledSlotCount,
            uav.currentPower,
            false,
            latencyProtected,
            uav.currentRedundancyLevel);

        ChannelSample sample;
        sample.timestampUs = currentTimeUs;
        sample.snr = snr;
        sample.rssi = rssi;
        sample.fer = fer;
        sample.bandId = uav.bandId;
        sample.beamId = uav.beamId;
        sample.powerLevel = uav.currentPower;
        g_channelHistory[uav.nodeId].AddSample(sample);

        EndpointFlowKeyState* flowState = nullptr;
        if (!packet.directToCenter) {
            auto flowIt = uav.flowKeys.find(packet.flowId);
            if (flowIt == uav.flowKeys.end() ||
                flowIt->second.state != FlowKeyState::ACTIVE ||
                !flowIt->second.flowKeyValid ||
                currentTimeUs >= flowIt->second.expiresAtUs) {
                return false;
            }
            flowState = &flowIt->second;
        }

        uint32_t businessSequence = packet.directToCenter
            ? uav.seqNum++
            : flowState->nextPacketSequence++;
        if (businessSequence == 0) {
            // Sequence 0 is reserved; a wrapped per-key counter must force
            // rekey before any nonce could repeat.
            if (flowState != nullptr) {
                flowState->state = FlowKeyState::EXPIRED;
                flowState->EraseSecrets();
                return false;
            }
            businessSequence = uav.seqNum++;
        }
        uint8_t rawData[BufferConfig::MAX_PAYLOAD_SIZE]{};
        if (!BuildBusinessPayload(
                rawData,
                CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                packet.generationTimeUs,
                uav.nodeId,
                static_cast<uint8_t>(packet.task),
                uav.taskVersion,
                businessSequence)) {
            return false;
        }

        static CryptoManager cryptoManager;
        if (packet.directToCenter) {
            if (!uav.sessionKeyValid || !cryptoManager.Encrypt(
                    rawData,
                    BufferConfig::MAX_PAYLOAD_SIZE,
                    uav.sessionKey,
                    uav.nodeId,
                    static_cast<uint8_t>(packet.task),
                    uav.taskVersion,
                    currentTimeUs,
                    businessSequence)) {
                return false;
            }
        }
        else {
            FlowAeadContext aad{};
            aad.srcNodeId = uav.nodeId;
            aad.dstNodeId = packet.dstNodeId;
            aad.flowId = flowState->identity.flowId;
            aad.packetSequence = businessSequence;
            aad.keyEpoch = flowState->identity.epoch;
            aad.protocolVersion = flowState->identity.version;
            // The logical protected operation is endpoint delivery; Center
            // changes DATA_REPORT to DATA_FORWARD without changing this AAD.
            aad.frameType = FRAME_TYPE_DATA_FORWARD;
            SecurityTag128 tag{};
            if (!FlowKeyCrypto::Encrypt(
                    flowState->flowKey,
                    aad,
                    rawData,
                    CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                    rawData,
                    CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                    tag)) {
                return false;
            }
            memcpy(rawData + CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                   tag.data(), tag.size());
            FlowKeyMetrics::Mutable().e2eEncryptCount++;
        }

        uint8_t encodedData[BufferConfig::MAX_ENCODED_SIZE];
        uint32_t encodedLen = 0;
        const auto activeRedundancy = RepetitionCoder::FromUint8(
            uav.currentRedundancyLevel);
        if (g_cascadedCodingEnabled) {
            encodedLen = CascadedCoder::Encode(
                rawData,
                BufferConfig::MAX_PAYLOAD_SIZE,
                encodedData,
                activeRedundancy);
        }
        else if (g_repetitionCodingEnabled) {
            encodedLen = RepetitionCoder::Encode(
                rawData,
                BufferConfig::MAX_PAYLOAD_SIZE,
                encodedData,
                activeRedundancy);
        }
        else {
            memcpy(encodedData,
                   rawData,
                   BufferConfig::MAX_PAYLOAD_SIZE);
            encodedLen = BufferConfig::MAX_PAYLOAD_SIZE;
        }

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint32_t len = BuildDataReportFrame(
            buffer,
            sizeof(buffer),
            uav.nodeId,
            packet.dstNodeId,
            businessSequence,
            currentTimeUs,
            nav,
            encodedData,
            encodedLen,
            flowState != nullptr ? flowState->identity.flowId : 0,
            flowState != nullptr ? flowState->identity.epoch : 0);
        if (len == 0) {
            return false;
        }

        if (m_businessReliability) {
            UnifiedFrame retained;
            if (!retained.FromBuffer(buffer, len)) return false;
            m_businessReliability->Submitted(retained, std::vector<uint8_t>(buffer, buffer+len),
                packet.generationTimeUs, static_cast<uint8_t>(packet.task), currentTimeUs);
        }
        SendFrame(buffer, len);
        if (latencyProtected) {
            LatencyGuard::RecordTerminalProtected(packet.task, packetAgeUs);
        }
        SimulationMetrics::RecordBusinessScheduled(
            packet.task,
            packet.generationTimeUs,
            currentTimeUs);
        uav.packetsSent++;
        uav.pendingPackets.erase(packetIt);
        uav.pendingData = static_cast<uint32_t>(
            uav.pendingPackets.size());
        // 业务帧已经携带删除后的队列遥测，避免随后重复发送
        // 独立队列状态帧。
        uav.lastReportedPendingData = static_cast<uint32_t>(uav.pendingPackets.size() + (m_businessReliability ? m_businessReliability->Demand(uav.nodeId, currentTimeUs) : 0));
        uav.lastReportedOldestAgeUs =
            GetNodeOldestPendingAgeUs(uav.nodeId, currentTimeUs);
        uav.lastQueueStatusHeartbeatUs = currentTimeUs;
        uav.nextQueueStatusReportUs = currentTimeUs +
            UtcThresholds::QUEUE_STATUS_MIN_INTERVAL_US;
        g_totalPacketsSent++;
        if (packet.securityQueued) {
            const uint64_t waitUs =
                currentTimeUs >= packet.securityQueueEnterUs
                    ? currentTimeUs - packet.securityQueueEnterUs
                    : 0;
            FlowKeyStatistics& metrics = FlowKeyMetrics::Mutable();
            metrics.securityQueueWaitSamples++;
            metrics.securityQueueWaitTotalUs += waitUs;
            metrics.securityQueueWaitMaxUs = std::max(
                metrics.securityQueueWaitMaxUs, waitUs);
        }
        return true;
    }

} // namespace utc
