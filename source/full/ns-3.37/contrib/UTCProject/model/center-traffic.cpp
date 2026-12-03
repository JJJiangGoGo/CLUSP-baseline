#include "center-controller.h"

namespace utc {

void CenterNode::SendFrame(const uint8_t* data, uint32_t len){
        if (g_phyTxCallback) {
            g_phyTxCallback(data, len);
        }
    }

void CenterNode::OnFrameReceived(uint16_t srcNodeId, const uint8_t* data, uint32_t len, uint64_t receiveTimeUs ){
        if (!data || len < 20 || !m_info.initialized) return;

        UnifiedFrame frame;
        if (!frame.FromBuffer(data, len)) {
            return;
        }

        switch (frame.header.frameType) {
            case FRAME_TYPE_ACCESS_REQ:
                HandleAccessRequest(srcNodeId, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_ACCESS_AUTH:
                HandleAccessAuth(srcNodeId, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_DATA_REPORT:
                HandleDataReport(srcNodeId, frame, receiveTimeUs);
                break;
            case FRAME_TYPE_FLOW_KEY_UPLINK:
                HandleFlowKeyControl(srcNodeId, frame, receiveTimeUs);
                break;
            default:
                break;
        }
    }

void CenterNode::HandleDataReport(uint16_t srcNodeId, const UnifiedFrame& frame, uint64_t receiveTimeUs){
        TaskType reportedTask = UnpackTaskType(frame.nav.reserved);
        uint8_t reportedVersion = UnpackTaskVersion(frame.nav.reserved);
        const bool taskAck = UnpackTaskAck(frame.nav.reserved);

        auto telemetryStateIt = g_uavStates.find(srcNodeId);
        if (telemetryStateIt != g_uavStates.end()) {
            UAVState& telemetryState = telemetryStateIt->second;
            telemetryState.reportedPendingPackets =
                frame.nav.velCorrectionX > 0
                    ? static_cast<uint32_t>(frame.nav.velCorrectionX)
                    : 0;
            telemetryState.reportedOldestPendingAgeUs =
                frame.nav.velCorrectionY > 0
                    ? static_cast<uint64_t>(frame.nav.velCorrectionY)
                    : 0;
            telemetryState.lastQueueReportTimeUs = receiveTimeUs;
            m_queueTelemetryReports++;
        }

        const bool resourceCommandExecuted =
            UnpackResourceCommandExecuted(frame.nav.reserved);
        const bool resourceGrantValid =
            UnpackResourceGrantValid(frame.nav.reserved);
        const uint8_t reportedResourceClass =
            UnpackResourceClass(frame.nav.reserved);
        const uint8_t reportedGrantedSlots =
            UnpackGrantedSlots(frame.nav.reserved);
        const uint8_t reportedPower =
            UnpackActualPower(frame.nav.reserved);

        const ResourceGrantRecord* grantRecord = nullptr;
        auto grantIt = m_lastResourceGrants.find(srcNodeId);
        if (grantIt != m_lastResourceGrants.end() &&
            IsReportInsideGrant(grantIt->second, (frame.header.attemptTimeUs ? frame.header.attemptTimeUs : frame.header.timestampUs))) {
            grantRecord = &grantIt->second;
        }
        else {
            auto previousIt = m_previousResourceGrants.find(srcNodeId);
            if (previousIt != m_previousResourceGrants.end() &&
                IsReportInsideGrant(previousIt->second,
                                    (frame.header.attemptTimeUs ? frame.header.attemptTimeUs : frame.header.timestampUs))) {
                grantRecord = &previousIt->second;
            }
        }
        const bool hasGrantRecord = grantRecord != nullptr;

        // dataLen==0 表示独立任务确认管理帧，不计入业务时隙执行统计。
        if (frame.dataLen > 0) {
            const bool insideAssignedSlot = hasGrantRecord;

            m_strictSlotReportAttempts++;
            if (insideAssignedSlot) {
                m_strictSlotReportSuccesses++;
            }

            if (resourceCommandExecuted) {
                m_resourceExecutionAckReports++;
                if (hasGrantRecord) {
                    const ResourceGrantRecord& grant = *grantRecord;
                    const TaskQosRequirement qos =
                        GetTaskRequirement(grant.task);
                    const bool ackMatchesGrant =
                        resourceGrantValid == grant.valid &&
                        reportedResourceClass == grant.resourceClass &&
                        reportedGrantedSlots == grant.slotCount &&
                        reportedPower >= qos.minPower;
                    if (ackMatchesGrant) {
                        m_resourceExecutionAckValidReports++;
                        SimulationMetrics::RecordLoadSchedulingConfirmed(
                            srcNodeId,
                            receiveTimeUs);
                    }
                }
            }

            if (hasGrantRecord &&
                grantRecord->task == TASK_COMMAND) {
                m_criticalStrictSlotReportAttempts++;
                const TaskQosRequirement qos =
                    GetTaskRequirement(TASK_COMMAND);
                if (insideAssignedSlot &&
                    resourceCommandExecuted &&
                    resourceGrantValid &&
                    reportedResourceClass ==
                        UtcThresholds::RESOURCE_CLASS_COMMAND &&
                    reportedGrantedSlots >= qos.minSlots &&
                    reportedPower >= qos.minPower) {
                    m_criticalStrictSlotReportSuccesses++;
                }
            }
        }

        // printf(
        //     "[中心收到状态] Node=%u Task=%d Version=%u\n",
        //     srcNodeId,
        //     reportedTask,
        //     reportedVersion
        //     );

        auto stateIt = g_uavStates.find(srcNodeId);
        if (stateIt != g_uavStates.end() && IsValidTaskType(reportedTask)) {
            UAVState& state = stateIt->second;
            if (reportedVersion == state.taskVersion) state.confirmedTaskVersion = reportedVersion;

            if (state.taskSwitchPending && taskAck &&
                reportedVersion == state.taskVersion &&
                reportedTask == state.targetTask) {
                state.currentTask = reportedTask;
                state.targetTask = reportedTask;
                state.taskSwitchPending = false;
                state.taskResourceUpdate = true;
                state.taskStartTime = receiveTimeUs;
                SimulationMetrics::RecordSchedulingConfirmed(
                    srcNodeId,
                    reportedVersion,
                    receiveTimeUs);

                m_taskSwitchConfirmCount++;
                // printf("[任务切换确认] Node=%u %s -> %s, Version=%u, Delay=%.1fms\n",
                //     srcNodeId, TaskName(oldTask), TaskName(reportedTask),
                //     reportedVersion, delayMs);
            }
        }

        // 任务确认管理帧不携带链路测量；只有业务上报更新链路质量。
        if (frame.dataLen > 0) {
            auto it = g_linkQualities.find(srcNodeId);
            if (it != g_linkQualities.end()) {
                if (!it->second.hasMeasuredSnr) {
                    it->second.firstMeasurementTimeUs = receiveTimeUs;
                }
                it->second.snr = frame.nav.posCorrectionX / 100.0;
                it->second.rssi = frame.nav.posCorrectionY / 100.0;
                it->second.fer = frame.nav.posCorrectionZ / 100.0;
                it->second.lastUpdateTime =
                    static_cast<double>(receiveTimeUs) / 1000000.0;
                it->second.hasMeasuredSnr = true;
                it->second.lastMeasurementTimeUs = receiveTimeUs;
            }

            // 处理业务数据
            uint16_t dstNodeId = frame.header.dstNodeId;

            if (dstNodeId == 0 || dstNodeId == m_info.nodeId) {
                // ===== 发给中心的包：需要解码 =====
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
                    const TaskType safeTask = IsValidTaskType(reportedTask)
                        ? reportedTask
                        : TASK_IDLE;
                    auto keyIt = m_nodeSessionKeys.find(srcNodeId);
                    if (keyIt == m_nodeSessionKeys.end()) {
                        return;
                    }

                    static CryptoManager cryptoManager;
                    if (!cryptoManager.Decrypt(
                            decodedData,
                            decodedLen,
                            keyIt->second,
                            srcNodeId,
                            static_cast<uint8_t>(safeTask),
                            reportedVersion,
                            frame.header.timestampUs,
                            frame.header.superframeNum,
                            receiveTimeUs)) {
                        return;
                    }

                    uint64_t generationTimeUs = 0;
                    const bool plaintextValid = ValidateBusinessPayload(
                        decodedData,
                        CryptoManager::PLAINTEXT_PAYLOAD_SIZE,
                        srcNodeId,
                        static_cast<uint8_t>(safeTask),
                        reportedVersion,
                        frame.header.superframeNum,
                        &generationTimeUs);
                    CryptoManager::RecordValidation(plaintextValid);
                    if (plaintextValid) {
                        if (m_businessReliability) m_businessReliability->Validated(frame, receiveTimeUs);
                        g_centerPacketsReceived++;
                        g_totalBytesReceived += decodedLen;
                        SimulationMetrics::RecordBusinessDelivered(
                            safeTask,
                            generationTimeUs,
                            receiveTimeUs,
                            true,
                            CryptoManager::PLAINTEXT_PAYLOAD_SIZE);
                        NomaSicEngine::RecordBusinessDelivered(
                            srcNodeId,
                            frame.header.superframeNum,
                            generationTimeUs,
                            receiveTimeUs);
                        MimoSpatialMultiplexingEngine::RecordBusinessDelivered(
                            srcNodeId,
                            frame.header.superframeNum,
                            generationTimeUs,
                            receiveTimeUs);
                        LatencyGuard::RecordDelivered(
                            safeTask,
                            UnpackLatencyProtected(frame.nav.reserved),
                            generationTimeUs,
                            receiveTimeUs);
                    }
                }
            } else {
                // ===== 发给其他 UAV 的包：不解码，直接转发 =====
                ForwardData(srcNodeId, dstNodeId, frame, receiveTimeUs);
            }
        }
    }

void CenterNode::ForwardData(uint16_t srcNodeId, uint16_t dstNodeId,
                            const UnifiedFrame& frame,
                            uint64_t receiveTimeUs){
        auto it = m_nodeToSerial.find(dstNodeId);
        if (it == m_nodeToSerial.end()) return;

        // Normal UAV-to-UAV traffic must carry an authorized ACTIVE FlowKey
        // identity. RelayTrafficKey remains only as deprecated access-package
        // compatibility data and is never accepted on this path.
        const CenterFlowKeyMetadata* metadata =
            m_flowDirectory.Find(frame.header.flowId);
        if (metadata == nullptr ||
            metadata->state != FlowKeyState::ACTIVE ||
            metadata->identity.srcNodeId != srcNodeId ||
            metadata->identity.dstNodeId != dstNodeId ||
            metadata->identity.epoch != frame.header.flowKeyEpoch ||
            receiveTimeUs >= metadata->expiresAtUs) {
            return;
        }

         // ===== 直接转发原始帧（不解码） =====
        UnifiedFrame fwdFrame = frame;
        fwdFrame.header.frameType = FRAME_TYPE_DATA_FORWARD;
        fwdFrame.header.srcNodeId = srcNodeId;
        fwdFrame.header.dstNodeId = dstNodeId;
        fwdFrame.control.cmdCount = 0;
        memset(fwdFrame.control.reserved, 0, 3);
        fwdFrame.crc16 = 0;

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        uint32_t len = fwdFrame.ToBuffer(buffer, sizeof(buffer));
        if (len > 0) {
            CryptoManager::RecordOpaqueRelayForward();
            FlowKeyMetrics::Mutable().opaqueForwardCount++;
            SendFrame(buffer, len);
            g_totalForwardedPackets++;
        }
    }

} // namespace utc
