#include "uav-node.h"

namespace utc {

void UavNode::PrintResourceExecutionStatistics(){
        const double commandExecutionRate =
            m_resourceCommandsReceived > 0
                ? static_cast<double>(m_resourceCommandsExecuted) /
                      static_cast<double>(m_resourceCommandsReceived) * 100.0
                : 0.0;
        const double criticalGuaranteeRate =
            m_criticalResourceCommandAttempts > 0
                ? static_cast<double>(m_criticalResourceCommandSuccesses) /
                      static_cast<double>(m_criticalResourceCommandAttempts) *
                      100.0
                : 0.0;
        const double surveillanceGuaranteeRate =
            m_surveillanceResourceCommandAttempts > 0
                ? static_cast<double>(
                      m_surveillanceResourceCommandSuccesses) /
                      static_cast<double>(
                          m_surveillanceResourceCommandAttempts) * 100.0
                : 0.0;
        const double strictSlotRate =
            m_strictSlotTxAttempts > 0
                ? static_cast<double>(m_strictSlotTxSuccesses) /
                      static_cast<double>(m_strictSlotTxAttempts) * 100.0
                : 0.0;
        const double criticalStrictSlotRate =
            m_criticalStrictSlotTxAttempts > 0
                ? static_cast<double>(m_criticalStrictSlotTxSuccesses) /
                      static_cast<double>(m_criticalStrictSlotTxAttempts) *
                      100.0
                : 0.0;

        printf("\n==================== UAV资源执行统计 ====================\n");
        printf("资源命令接收/执行: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(m_resourceCommandsReceived),
            static_cast<unsigned long long>(m_resourceCommandsExecuted),
            commandExecutionRate);
        printf("无效资源命令: %llu\n",
            static_cast<unsigned long long>(m_invalidResourceCommands));
        printf("MCS最终命令执行一致/不一致: %llu/%llu；低于任务偏好基线且按命令执行=%llu\n",
            static_cast<unsigned long long>(m_mcsCommandMatches),
            static_cast<unsigned long long>(m_mcsCommandMismatches),
            static_cast<unsigned long long>(m_mcsBelowQosBaselineExecutions));
        printf("指控资源命令保障: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(
                m_criticalResourceCommandSuccesses),
            static_cast<unsigned long long>(
                m_criticalResourceCommandAttempts),
            criticalGuaranteeRate);
        printf("监视资源命令保障: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(
                m_surveillanceResourceCommandSuccesses),
            static_cast<unsigned long long>(
                m_surveillanceResourceCommandAttempts),
            surveillanceGuaranteeRate);
        printf("严格时隙发送成功: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(m_strictSlotTxSuccesses),
            static_cast<unsigned long long>(m_strictSlotTxAttempts),
            strictSlotRate);
        printf("指控严格时隙发送成功: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(
                m_criticalStrictSlotTxSuccesses),
            static_cast<unsigned long long>(
                m_criticalStrictSlotTxAttempts),
            criticalStrictSlotRate);
        printf("非授权时隙发送尝试拦截次数: %llu\n",
            static_cast<unsigned long long>(m_outOfSlotBlockedCount));
        printf("频段切换执行/切换暂停拦截: %llu/%llu\n",
            static_cast<unsigned long long>(m_bandSwitchExecutions),
            static_cast<unsigned long long>(m_bandSwitchPauseBlockedCount));
        printf("任务确认管理帧发送: %llu（冗余副本=%llu）\n",
            static_cast<unsigned long long>(m_taskAckReportsSent),
            static_cast<unsigned long long>(m_taskAckRedundantCopiesSent));
        printf("同版本任务确认重发请求: %llu\n",
            static_cast<unsigned long long>(m_taskAckRepeatRequests));
        printf("超算业务流策略执行: %llu，本地路径/寻址决策: 0\n",
            static_cast<unsigned long long>(m_trafficPoliciesExecuted));
        printf("终端队列状态管理帧发送: %llu\n",
            static_cast<unsigned long long>(m_queueStatusReportsSent));
        printf("=========================================================\n");
    }

UavNode::NavigationSummarySnapshot UavNode::GetNavigationSummarySnapshot(){
        NavigationSummarySnapshot snapshot;
        for (const auto& kv : m_uavInfos) {
            const auto& uav = kv.second;
            if (!uav.hasJoined) continue;
            ++snapshot.joinedNodes;
            if (uav.navigation.appliedCorrections > 0) {
                ++snapshot.correctedNodes;
            }
        }
        snapshot.correctionsApplied = m_navCorrectionsApplied;
        snapshot.correctionsRejected = m_navCorrectionsRejectedStale;
        if (m_navCorrectionsApplied > 0) {
            snapshot.averagePositionAdjustmentCm =
                m_navPositionAdjustmentAbsCm /
                static_cast<double>(m_navCorrectionsApplied);
            snapshot.averageVelocityAdjustmentCmPerSec =
                m_navVelocityAdjustmentAbsCmPerSec /
                static_cast<double>(m_navCorrectionsApplied);
        }
        return snapshot;
    }

void UavNode::PrintNavigationStatistics(){
        uint32_t joined = 0;
        uint32_t correctedNodes = 0;
        for (const auto& kv : m_uavInfos) {
            const auto& uav = kv.second;
            if (!uav.hasJoined) continue;
            ++joined;
            if (uav.navigation.appliedCorrections > 0) {
                ++correctedNodes;
            }
        }
        const double avgConfidence = m_navCorrectionsApplied > 0
            ? m_navConfidenceSum /
                static_cast<double>(m_navCorrectionsApplied)
            : 0.0;
        const double avgPositionAdjustmentCm = m_navCorrectionsApplied > 0
            ? m_navPositionAdjustmentAbsCm /
                static_cast<double>(m_navCorrectionsApplied)
            : 0.0;
        const double avgVelocityAdjustmentCmPerSec = m_navCorrectionsApplied > 0
            ? m_navVelocityAdjustmentAbsCmPerSec /
                static_cast<double>(m_navCorrectionsApplied)
            : 0.0;

        printf("\n==================== 导航状态修正统计 ====================\n");
        printf("已接入/已应用导航修正节点: %u/%u\n",
            correctedNodes, joined);
        printf("导航修正应用/过期或重复拒绝: %llu/%llu\n",
            static_cast<unsigned long long>(m_navCorrectionsApplied),
            static_cast<unsigned long long>(m_navCorrectionsRejectedStale));
        printf("平均修正置信度: %.2f%%\n", avgConfidence);
        printf("单次平均位置/速度状态调整: %.3f cm / %.3f cm/s\n",
            avgPositionAdjustmentCm, avgVelocityAdjustmentCmPerSec);
        const UavNodeInfo* sample = GetUavInfoByNodeId(1);
        if (sample && sample->hasJoined) {
            printf("示例Node1导航状态: pos=(%.2f, %.2f, %.2f) m ",
                sample->navigation.positionXcm / 100.0,
                sample->navigation.positionYcm / 100.0,
                sample->navigation.positionZcm / 100.0);
            printf("vel=(%.3f, %.3f, %.3f) m/s 修正次数=%llu\n",
                sample->navigation.velocityXcmPerSec / 100.0,
                sample->navigation.velocityYcmPerSec / 100.0,
                sample->navigation.velocityZcmPerSec / 100.0,
                static_cast<unsigned long long>(
                    sample->navigation.appliedCorrections));
        }
        printf("说明: 修正量已实际作用于UAV内部位置/速度导航估计状态；不宣称替代真实GNSS/IMU或ns-3 Mobility真值。\n");
        printf("==========================================================\n");
    }

UavNode::SlotCheckResult UavNode::CheckAssignedSlot(
        const UavNodeInfo& uav,
        uint64_t currentTimeUs,
        uint8_t& outSlotId){
        outSlotId = 0xFF;

        if (!uav.resourceCommandExecuted ||
            !uav.resourceGrantValid ||
            uav.scheduledSlotId == 0xFF ||
            uav.scheduledSlotCount == 0) {
            return SLOT_NO_GRANT;
        }

        if (currentTimeUs < uav.scheduledSuperframeStartUs) {
            return SLOT_WAITING;
        }

        const uint64_t elapsedUs =
            currentTimeUs - uav.scheduledSuperframeStartUs;
        if (elapsedUs >=
            UtcThresholds::SCHED_SUPERFRAME_DURATION_US) {
            return SLOT_EXPIRED;
        }

        const uint16_t currentSlot = static_cast<uint16_t>(
            elapsedUs / UtcThresholds::SCHED_SLOT_DURATION_US);
        const uint16_t firstSlot = uav.scheduledSlotId;
        if (uav.scheduledSlotsDistributed) {
            const uint16_t stride = std::max<uint16_t>(
                1,
                UtcThresholds::SCHED_TOTAL_SLOTS /
                    uav.scheduledSlotCount);
            const uint16_t lastSlot = static_cast<uint16_t>(
                firstSlot +
                (uav.scheduledSlotCount - 1) * stride);
            if (currentSlot < firstSlot) {
                return SLOT_WAITING;
            }
            if (currentSlot > lastSlot) {
                return SLOT_EXPIRED;
            }
            if ((currentSlot - firstSlot) % stride != 0) {
                return SLOT_WAITING;
            }
        }
        else {
            const uint16_t endSlot = static_cast<uint16_t>(
                firstSlot + uav.scheduledSlotCount);
            if (currentSlot < firstSlot) {
                return SLOT_WAITING;
            }
            if (currentSlot >= endSlot) {
                return SLOT_EXPIRED;
            }
        }

        outSlotId = static_cast<uint8_t>(currentSlot);
        if (uav.lastExecutedSlotId == outSlotId) {
            return SLOT_ALREADY_USED;
        }
        return SLOT_ALLOWED;
    }

void UavNode::ResetResourceExecutionStatistics(){
        m_resourceCommandsReceived = 0;
        m_resourceCommandsExecuted = 0;
        m_invalidResourceCommands = 0;
        m_mcsCommandMatches = 0;
        m_mcsCommandMismatches = 0;
        m_mcsBelowQosBaselineExecutions = 0;
        m_criticalResourceCommandAttempts = 0;
        m_criticalResourceCommandSuccesses = 0;
        m_surveillanceResourceCommandAttempts = 0;
        m_surveillanceResourceCommandSuccesses = 0;
        m_strictSlotTxAttempts = 0;
        m_strictSlotTxSuccesses = 0;
        m_criticalStrictSlotTxAttempts = 0;
        m_criticalStrictSlotTxSuccesses = 0;
        m_outOfSlotBlockedCount = 0;
        m_bandSwitchExecutions = 0;
        m_bandSwitchPauseBlockedCount = 0;
        m_taskAckReportsSent = 0;
        m_taskAckRedundantCopiesSent = 0;
        m_taskAckRepeatRequests = 0;
        m_trafficPoliciesExecuted = 0;
        m_queueStatusReportsSent = 0;
        m_navCorrectionsApplied = 0;
        m_navCorrectionsRejectedStale = 0;
        m_navConfidenceSum = 0.0;
        m_navPositionAdjustmentAbsCm = 0.0;
        m_navVelocityAdjustmentAbsCmPerSec = 0.0;
    }

bool UavNode::ApplyNavigationCorrection(UavNodeInfo& uav,
                                          const NavCorrectionField& nav,
                                          uint64_t receiveTimeUs){
        if (!uav.navigation.initialized) {
            uav.navigation.initialized = true;
            uav.navigation.lastUpdateUs = receiveTimeUs;
        }
        if (uav.navCorrectionTime != 0 &&
            nav.refTimeUs <= uav.navCorrectionTime) {
            ++m_navCorrectionsRejectedStale;
            return false;
        }

        if (uav.navigation.lastUpdateUs != 0 &&
            receiveTimeUs > uav.navigation.lastUpdateUs) {
            const double dtSeconds = static_cast<double>(
                receiveTimeUs - uav.navigation.lastUpdateUs) / 1e6;
            uav.navigation.positionXcm +=
                uav.navigation.velocityXcmPerSec * dtSeconds;
            uav.navigation.positionYcm +=
                uav.navigation.velocityYcmPerSec * dtSeconds;
            uav.navigation.positionZcm +=
                uav.navigation.velocityZcmPerSec * dtSeconds;
        }

        const double confidenceWeight = std::max(0.0, std::min(1.0,
            static_cast<double>(nav.confidence) / 10000.0));
        const double posDx = static_cast<double>(
            nav.posCorrectionX - uav.navigation.lastPosCorrectionX);
        const double posDy = static_cast<double>(
            nav.posCorrectionY - uav.navigation.lastPosCorrectionY);
        const double posDz = static_cast<double>(
            nav.posCorrectionZ - uav.navigation.lastPosCorrectionZ);
        const double velDx = static_cast<double>(
            nav.velCorrectionX - uav.navigation.lastVelCorrectionX);
        const double velDy = static_cast<double>(
            nav.velCorrectionY - uav.navigation.lastVelCorrectionY);
        const double velDz = static_cast<double>(
            nav.velCorrectionZ - uav.navigation.lastVelCorrectionZ);

        uav.navigation.positionXcm += confidenceWeight * posDx;
        uav.navigation.positionYcm += confidenceWeight * posDy;
        uav.navigation.positionZcm += confidenceWeight * posDz;
        uav.navigation.velocityXcmPerSec += confidenceWeight * velDx;
        uav.navigation.velocityYcmPerSec += confidenceWeight * velDy;
        uav.navigation.velocityZcmPerSec += confidenceWeight * velDz;

        uav.navigation.lastPosCorrectionX = nav.posCorrectionX;
        uav.navigation.lastPosCorrectionY = nav.posCorrectionY;
        uav.navigation.lastPosCorrectionZ = nav.posCorrectionZ;
        uav.navigation.lastVelCorrectionX = nav.velCorrectionX;
        uav.navigation.lastVelCorrectionY = nav.velCorrectionY;
        uav.navigation.lastVelCorrectionZ = nav.velCorrectionZ;
        uav.navigation.lastUpdateUs = receiveTimeUs;
        ++uav.navigation.appliedCorrections;

        ++m_navCorrectionsApplied;
        m_navConfidenceSum += static_cast<double>(nav.confidence) / 100.0;
        m_navPositionAdjustmentAbsCm += confidenceWeight * std::sqrt(
            posDx * posDx + posDy * posDy + posDz * posDz);
        m_navVelocityAdjustmentAbsCmPerSec += confidenceWeight * std::sqrt(
            velDx * velDx + velDy * velDy + velDz * velDz);
        return true;
    }

void UavNode::HandleBcnNav(uint32_t uavIdx, const UnifiedFrame& frame, uint64_t receiveTimeUs){
        if (uavIdx == 0xFFFFFFFF) return;
        auto& uav = m_uavInfos[uavIdx];
        if (!uav.hasJoined) return;

        // 1. 时钟同步（从帧头）
        uav.clock.localTimeUs = frame.header.timestampUs;
        uav.clock.lastSyncTime = frame.header.timestampUs;
        uav.clock.clockSynced = true;

        // 2. 差分修正（从导航域）：不再只保存字段，
        // 而是把修正量实际作用于终端的位置/速度导航估计状态。
        if (ApplyNavigationCorrection(uav, frame.nav, receiveTimeUs)) {
            uav.navCorrection = frame.nav;
            uav.navCorrectionTime = frame.nav.refTimeUs;
            uav.navConfidence = frame.nav.confidence;
        }

        // 3. 每个一体化帧先清除上一超帧授权，防止未下发节点继续使用旧资源。
        uav.scheduledSlotId = 0xFF;
        uav.scheduledSlotCount = 0;
        uav.scheduledSlotsDistributed = false;
        uav.scheduledSlotsUsed = 0;
        uav.lastExecutedSlotId = 0xFF;
        uav.resourceReservationClass =
            UtcThresholds::RESOURCE_CLASS_BEST_EFFORT;
        uav.scheduledSuperframeNum = frame.header.superframeNum;
        uav.scheduledSuperframeStartUs = frame.header.timestampUs;
        uav.resourceCommandExecuted = false;
        uav.resourceGrantValid = false;

        // 4. 控制指令（从控制域）
        //         printf(
        //     "[UAV解析控制帧] node=%u cmdCount=%u\n",
        //     uav.nodeId,
        //     frame.control.cmdCount
        // );
        for (uint8_t i = 0; i < frame.control.cmdCount; i++) {

            const auto& cmd = frame.control.commands[i];
            if(cmd.nodeId != BROADCAST_NODE_ID)
            {
                // printf(
                // "[目标命令检查] 当前UAV=%u 目标=%u type=%u\n",
                // uav.nodeId,
                // cmd.nodeId,
                // cmd.cmdType);
            }
            //if (cmd.nodeId == uav.nodeId || cmd.nodeId == BROADCAST_NODE_ID) {
            if (cmd.nodeId == uav.nodeId ) {
                // printf(
                //     "[命中任务命令] UAV=%u type=%u\n",
                //     uav.nodeId,
                //     cmd.cmdType);
                ExecuteCommand(
                    uavIdx, cmd, receiveTimeUs,
                    frame.header.timestampUs,
                    frame.header.superframeNum);
            }
        }

        // 任务切换确认使用独立管理上报，不占用业务时隙。
        // 如果该上报受信道错误影响，中心会重发同版本命令，UAV再次确认。
        if (uav.taskChanged && uav.taskAckPending) {
            SendTaskAckReport(uavIdx, receiveTimeUs);
        }
    }

void UavNode::ExecuteCommand(uint32_t uavIdx, const ControlField::Command& cmd,
                               uint64_t executionTimeUs,
                               uint64_t superframeStartUs,
                               uint32_t superframeNum){
        auto& uav = m_uavInfos[uavIdx];

        switch (cmd.cmdType) {
            case 1:  // 调度 + 资源预留 + 可选任务切换
                if (cmd.paramLen >= 12) {
                    const TaskType scheduledTask =
                        static_cast<TaskType>(cmd.params[7]);
                    const uint8_t scheduledTaskVersion = cmd.params[9];
                    const bool taskSwitchIncluded = cmd.params[10] != 0;

                    if (taskSwitchIncluded && IsValidTaskType(scheduledTask)) {
                        const bool isNewTaskVersion =
                            scheduledTaskVersion != uav.taskVersion ||
                            scheduledTask != uav.currentTask;
                        if (isNewTaskVersion) {
                            uav.currentTask = scheduledTask;
                            uav.taskVersion = scheduledTaskVersion;
                            uav.taskStartTime = executionTimeUs;
                            // 任务类型改变后清理旧任务队列，并将被清理的
                            // 未发送业务单独计入“任务切换丢弃”。
                            DiscardPendingPacketsForTaskSwitch(uav);
                            // 新任务的业务周期由同一中心控制命令中的
                            // 超算业务流策略决定；未安装策略前不自主生成业务。
                            uav.nextTrafficGenerationUs =
                                uav.trafficPolicyInstalled
                                    ? executionTimeUs +
                                          uav.configuredTrafficIntervalUs
                                    : 0;
                            SimulationMetrics::RecordSchedulingExecuted(
                                uav.nodeId,
                                scheduledTaskVersion,
                                executionTimeUs);
                        }
                        else {
                            m_taskAckRepeatRequests++;
                        }

                        // 中心仍在重发该版本，说明上一次确认可能丢失。
                        // 即使任务和版本相同，也必须重新发送确认。
                        uav.taskAckPending = true;
                        uav.taskChanged = true;
                    }

                    const TaskType enforcedTask = IsValidTaskType(scheduledTask)
                        ? scheduledTask
                        : uav.currentTask;
                    const TaskQosRequirement qos =
                        GetTaskRequirement(enforcedTask);

                    const uint8_t scheduledSlotId = cmd.params[0];
                    const uint8_t scheduledSlotCount = cmd.params[8];
                    const bool distributedSlots =
                        (cmd.params[5] &
                         UtcThresholds::RESOURCE_DISTRIBUTED_SLOT_FLAG) != 0;
                    const uint16_t slotEnd = static_cast<uint16_t>(
                        scheduledSlotId) + scheduledSlotCount;
                    const uint16_t distributedStride =
                        scheduledSlotCount > 0
                            ? std::max<uint16_t>(
                                  1,
                                  UtcThresholds::SCHED_TOTAL_SLOTS /
                                      scheduledSlotCount)
                            : 1;
                    const uint16_t distributedLastSlot =
                        scheduledSlotCount > 0
                            ? static_cast<uint16_t>(
                                  scheduledSlotId +
                                  (scheduledSlotCount - 1) *
                                      distributedStride)
                            : scheduledSlotId;
                    const bool slotRangeValid =
                        scheduledSlotCount == 0
                            ? scheduledSlotId == 0xFF
                            : scheduledSlotId != 0xFF &&
                                  scheduledSlotId <
                                      UtcThresholds::SCHED_TOTAL_SLOTS &&
                                  (distributedSlots
                                      ? distributedLastSlot <
                                            UtcThresholds::SCHED_TOTAL_SLOTS
                                      : slotEnd <=
                                            UtcThresholds::SCHED_TOTAL_SLOTS);

                    m_resourceCommandsReceived++;
                    uav.resourceCommandExecuted = true;
                    uav.scheduledSuperframeNum = superframeNum;
                    uav.scheduledSuperframeStartUs = superframeStartUs;
                    uav.scheduledSlotsUsed = 0;
                    uav.lastExecutedSlotId = 0xFF;

                    // v14 超算业务流策略：终端只执行，不计算业务周期、
                    // 路径或目标地址。策略与资源命令原子下发。
                    if (cmd.paramLen >= 20) {
                        uint32_t commandedIntervalUs = 0;
                        uint16_t commandedDstNodeId = BROADCAST_NODE_ID;
                        memcpy(&commandedIntervalUs, cmd.params + 12, 4);
                        memcpy(&commandedDstNodeId, cmd.params + 16, 2);
                        const bool commandedDirect = cmd.params[18] != 0;
                        const uint8_t commandedFlowVersion = cmd.params[19];
                        const bool newFlow =
                            !uav.trafficPolicyInstalled ||
                            commandedFlowVersion != uav.trafficFlowVersion;
                        const bool intervalChanged =
                            !uav.trafficPolicyInstalled ||
                            commandedIntervalUs !=
                                uav.configuredTrafficIntervalUs;
                        const bool loadIncreased =
                            uav.trafficPolicyInstalled &&
                            commandedIntervalUs > 0 &&
                            commandedIntervalUs <
                                uav.configuredTrafficIntervalUs;
                        if (newFlow) {
                            if (loadIncreased) {
                                uav.loadChangePending = true;
                                uav.loadChangeBaselineSlots =
                                    uav.scheduledSlotCount;
                            }
                            uav.configuredTrafficIntervalUs =
                                std::max<uint32_t>(1, commandedIntervalUs);
                            uav.configuredTrafficDstNodeId =
                                commandedDirect
                                    ? BROADCAST_NODE_ID
                                    : commandedDstNodeId;
                            uav.configuredDirectToCenter = commandedDirect;
                            uav.trafficFlowVersion = commandedFlowVersion;
                            uav.trafficPolicyInstalled = true;
                            // 纯路径轮换不改变业务生成时钟；只有首次安装
                            // 或中心改变业务周期时才重置下一次采集时刻。
                            if (intervalChanged ||
                                uav.nextTrafficGenerationUs == 0) {
                                uav.nextTrafficGenerationUs = executionTimeUs +
                                    uav.configuredTrafficIntervalUs;
                            }
                            m_trafficPoliciesExecuted++;
                        }
                    }

                    const uint8_t commandedBand =
                        std::min<uint8_t>(cmd.params[1], 2);
                    if (uav.bandId != commandedBand) {
                        uav.bandId = commandedBand;
                        uav.bandSwitchBlockedUntilUs = executionTimeUs +
                            UtcThresholds::BAND_SWITCH_PAUSE_US;
                        m_bandSwitchExecutions++;
                    }
                    uav.channelId = cmd.params[2];
                    // cmd.params[3] 已是中心综合链路、保护和任务偏好后的
                    // 最终 MCS。终端只做协议范围校验并原样执行，不能把
                    // 中心为弱链路下调的 MCS 再抬回任务偏好基线。
                    const uint8_t commandedMcs =
                        std::min<uint8_t>(cmd.params[3], 3);
                    uav.currentMcs = commandedMcs;
                    if (uav.currentMcs == commandedMcs) {
                        ++m_mcsCommandMatches;
                    }
                    else {
                        ++m_mcsCommandMismatches;
                    }
                    if (commandedMcs < qos.minMcs) {
                        ++m_mcsBelowQosBaselineExecutions;
                    }
                    uav.currentPower = std::max(cmd.params[4], qos.minPower);
                    uav.beamId = static_cast<uint8_t>(
                        cmd.params[5] & UtcThresholds::RESOURCE_BEAM_ID_MASK);
                    uav.scheduledSlotsDistributed = distributedSlots;
                    // params[6] 承载中心确定的重复码冗余等级。
                    // NOMA 配对仍由中心 PHY 在数据面瞬时完成，终端不决策。
                    uav.currentRedundancyLevel = static_cast<uint8_t>(
                        RepetitionCoder::FromUint8(cmd.params[6]));
                    uav.resourceReservationClass = cmd.params[11];
                    DynamicPowerController::SetInitialPowerLevel(
                        uav.nodeId, uav.currentPower);

                    if (slotRangeValid) {
                        uav.scheduledSlotId = scheduledSlotId;
                        uav.scheduledSlotCount = scheduledSlotCount;
                        uav.resourceGrantValid =
                            scheduledSlotCount > 0;
                        m_resourceCommandsExecuted++;
                    }
                    else {
                        uav.scheduledSlotId = 0xFF;
                        uav.scheduledSlotCount = 0;
                        uav.scheduledSlotsDistributed = false;
                        uav.resourceGrantValid = false;
                        m_invalidResourceCommands++;
                    }

                    // CLUSP_GUI_REALTIME_NODE_TELEMETRY
                    // Read-only GUI telemetry of the state actually applied by
                    // the UAV after executing the center's resource command.
                    // To keep Tk responsive at 240/400 UAV scale, telemetry is
                    // rate-limited per node.  The simulator/protocol state is
                    // untouched; only GUI observation output is throttled.
                    {
                        struct GuiNodeTelemetryState {
                            uint8_t band;
                            uint8_t channel;
                            uint8_t mcs;
                            uint8_t power;
                            uint8_t task;
                            uint8_t slots;
                            uint8_t resourceClass;
                        };
                        static std::map<uint16_t, GuiNodeTelemetryState>
                            s_guiLastEmittedNodeState;
                        static std::map<uint16_t, uint64_t>
                            s_guiLastTelemetryEmitUs;
                        constexpr uint64_t GUI_NODE_TELEMETRY_MIN_INTERVAL_US =
                            250000ULL;

                        const GuiNodeTelemetryState currentGuiState = {
                            uav.bandId,
                            uav.channelId,
                            uav.currentMcs,
                            uav.currentPower,
                            static_cast<uint8_t>(uav.currentTask),
                            uav.scheduledSlotCount,
                            uav.resourceReservationClass
                        };
                        const auto guiStateIt =
                            s_guiLastEmittedNodeState.find(uav.nodeId);
                        const bool guiFirstState =
                            guiStateIt == s_guiLastEmittedNodeState.end();
                        const bool guiAnyStateChanged =
                            !guiFirstState &&
                            (guiStateIt->second.band != currentGuiState.band ||
                             guiStateIt->second.channel != currentGuiState.channel ||
                             guiStateIt->second.mcs != currentGuiState.mcs ||
                             guiStateIt->second.power != currentGuiState.power ||
                             guiStateIt->second.task != currentGuiState.task ||
                             guiStateIt->second.slots != currentGuiState.slots ||
                             guiStateIt->second.resourceClass !=
                                 currentGuiState.resourceClass);

                        // Yellow blink is reserved for meaningful radio/task
                        // changes. Slot-count changes still update the detail
                        // panel, but do not make hundreds of UAVs flash on every
                        // scheduling fluctuation.
                        const bool guiVisualStateChanged =
                            !guiFirstState &&
                            (guiStateIt->second.band != currentGuiState.band ||
                             guiStateIt->second.channel != currentGuiState.channel ||
                             guiStateIt->second.mcs != currentGuiState.mcs ||
                             guiStateIt->second.power != currentGuiState.power ||
                             guiStateIt->second.task != currentGuiState.task ||
                             guiStateIt->second.resourceClass !=
                                 currentGuiState.resourceClass);

                        const auto guiEmitIt =
                            s_guiLastTelemetryEmitUs.find(uav.nodeId);
                        const bool guiIntervalReady =
                            guiEmitIt == s_guiLastTelemetryEmitUs.end() ||
                            executionTimeUs >= guiEmitIt->second +
                                GUI_NODE_TELEMETRY_MIN_INTERVAL_US;

                        if (guiFirstState ||
                            (guiAnyStateChanged && guiIntervalReady)) {
                            const UavPositionMeters truthPosition =
                                UavPositionModel::GetPositionMeters(uav.nodeId);
                            const UavVelocityMps truthVelocity =
                                UavPositionModel::GetVelocityMps(uav.nodeId);
                            const double truthSpeedMps = std::sqrt(
                                truthVelocity.x * truthVelocity.x +
                                truthVelocity.y * truthVelocity.y +
                                truthVelocity.z * truthVelocity.z);
                            s_guiLastEmittedNodeState[uav.nodeId] = currentGuiState;
                            s_guiLastTelemetryEmitUs[uav.nodeId] = executionTimeUs;
                            fprintf(
                                stderr,
                                "[NODE_STATE] t=%.6fs Node %u band=%u channel=%u "
                                "mcs=%u power=%u task=%u slots=%u class=%u changed=%u "
                                "x=%.3f y=%.3f z=%.3f distance=%.3f speed=%.3f\n",
                                static_cast<double>(executionTimeUs) / 1000000.0,
                                static_cast<unsigned>(uav.nodeId),
                                static_cast<unsigned>(currentGuiState.band),
                                static_cast<unsigned>(currentGuiState.channel),
                                static_cast<unsigned>(currentGuiState.mcs),
                                static_cast<unsigned>(currentGuiState.power),
                                static_cast<unsigned>(currentGuiState.task),
                                static_cast<unsigned>(currentGuiState.slots),
                                static_cast<unsigned>(currentGuiState.resourceClass),
                                guiVisualStateChanged ? 1u : 0u,
                                truthPosition.x,
                                truthPosition.y,
                                truthPosition.z,
                                UavPositionModel::GetDistanceToCenterMeters(uav.nodeId),
                                truthSpeedMps);
                            fflush(stderr);
                        }
                    }




                    if (uav.loadChangePending) {
                        const bool grantIncreased =
                            uav.scheduledSlotCount >
                            uav.loadChangeBaselineSlots;
                        // 负荷突变事件可能与超帧控制帧处于同一时刻。旧版会把
                        // 突变前生成的旧资源命令误认为响应并立即清除pending，
                        // 从而出现“50个节点变化、0个节点增加资源也通过”。只有
                        // 真正观察到资源增加后才完成本次负荷调度响应。
                        if (grantIncreased) {
                            SimulationMetrics::RecordLoadSchedulingExecuted(
                                uav.nodeId,
                                executionTimeUs,
                                true);
                            uav.loadChangePending = false;
                        }
                    }

                    if (enforcedTask == TASK_COMMAND) {
                        m_criticalResourceCommandAttempts++;
                        if (slotRangeValid &&
                            scheduledSlotCount >= qos.minSlots &&
                            uav.currentPower >= qos.minPower &&
                            uav.resourceReservationClass ==
                                UtcThresholds::RESOURCE_CLASS_COMMAND) {
                            m_criticalResourceCommandSuccesses++;
                        }
                    }
                    else if (enforcedTask == TASK_SURVEILLANCE) {
                        m_surveillanceResourceCommandAttempts++;
                        if (slotRangeValid &&
                            scheduledSlotCount >= qos.minSlots &&
                            uav.currentPower >= qos.minPower &&
                            uav.resourceReservationClass ==
                                UtcThresholds::RESOURCE_CLASS_SURVEILLANCE) {
                            m_surveillanceResourceCommandSuccesses++;
                        }
                    }
                }
                break;
            default:
                break;
        }
    }

} // namespace utc
