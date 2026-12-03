#include "center-controller.h"
#include "resource-scheduler.h"

namespace utc {

bool CenterNode::IsTaskSwitchLocked(uint16_t nodeId){
        return m_taskSwitchLockedNodes.find(nodeId) !=
               m_taskSwitchLockedNodes.end();
    }

bool CenterNode::RequestTaskSwitch(uint16_t nodeId, TaskType newTask,
                                  uint64_t currentTimeUs){
        if (!IsValidTaskType(newTask)) return false;
        if (IsTaskSwitchLocked(nodeId)) return false;
        if (m_nodeToSerial.find(nodeId) == m_nodeToSerial.end()) return false;

        auto stateIt = g_uavStates.find(nodeId);
        if (stateIt == g_uavStates.end()) return false;

        UAVState& state = stateIt->second;
        TaskType effectiveTask = state.taskSwitchPending ? state.targetTask : state.currentTask;
        if (effectiveTask == newTask) return false;
        state.targetTask = newTask;
        state.taskSwitchPending = true;
        state.taskSwitchRequestTime = currentTimeUs;
        state.lastTaskCommandTime = 0;
        state.taskCommandSendCount = 0;
        state.taskVersion++;
        if (state.taskVersion == 0) state.taskVersion = 1;

        m_taskSwitchRequestCount++;
        SimulationMetrics::RecordSchedulingRequest(
            nodeId,
            state.taskVersion,
            currentTimeUs);

        // printf("[任务切换请求] Node=%u %s -> %s, Version=%u, Time=%.3fs\n",
        //     nodeId, TaskName(oldTask), TaskName(newTask), state.taskVersion,
        //     currentTimeUs / 1000000.0);
        return true;
    }

void CenterNode::EvaluateTaskSwitch(uint64_t currentTimeUs){
        if (m_trafficGenerationEndTimeUs > 0 &&
            currentTimeUs + UtcThresholds::TASK_SWITCH_FINALIZATION_GUARD_US >=
                m_trafficGenerationEndTimeUs) {
            return;
        }

        for(auto& kv : g_uavStates) {
            uint16_t nodeId = kv.first;
            UAVState& state = kv.second;

            if (IsTaskSwitchLocked(nodeId) || state.taskSwitchPending) {
                continue;
            }

            if(currentTimeUs < state.taskStartTime + UtcThresholds::MIN_TASK_HOLD_TIME_US) {
                continue;
            }

            double snr = 20.0;
            double fer = 0.0;

            auto lqIt = g_linkQualities.find(nodeId);
            if(lqIt != g_linkQualities.end() &&
               lqIt->second.hasMeasuredSnr) {
                snr = lqIt->second.snr;
                fer = lqIt->second.fer;
            }

            TaskType nominalTask = static_cast<TaskType>((nodeId - 1) % 4);
            auto nominalIt = m_initialTaskPlan.find(nodeId);
            if (nominalIt != m_initialTaskPlan.end()) {
                nominalTask = nominalIt->second;
            }
            TaskType newTask = state.currentTask;

            if(snr < UtcThresholds::TASK_SWITCH_BAD_SNR_DB ||
               fer > UtcThresholds::TASK_SWITCH_BAD_FER_PERCENT) {
                if (nominalTask == TASK_RECONNAISSANCE ||
                    nominalTask == TASK_IDLE) {
                    newTask = TASK_SURVEILLANCE;
                }
                else {
                    newTask = TASK_COMMAND;
                }
            }
            else if(snr > UtcThresholds::TASK_SWITCH_RECOVER_SNR_DB &&
                    fer < UtcThresholds::TASK_SWITCH_RECOVER_FER_PERCENT) {
                newTask = nominalTask;
            }

            if(newTask != state.currentTask) {
                RequestTaskSwitch(nodeId,newTask,currentTimeUs);
            }
        }
    }

void CenterNode::BroadcastUnifiedFrame(uint64_t currentTimeUs){
        ProcessFlowKeyDirectory(currentTimeUs);
        UnifiedFrame frame{};

        // 1. 帧头 - 时钟同步
        frame.header.frameType = FRAME_TYPE_BCN_NAV;
        frame.header.version = UnifiedFrameHeader::WIRE_VERSION;
        frame.header.srcNodeId = 0;
        frame.header.dstNodeId = BROADCAST_NODE_ID;
        frame.header.superframeNum = m_currentSuperframe++;
        frame.header.timestampUs = currentTimeUs;

        // 2. 导航修正 - 差分修正
        m_navGen.GenerateCorrection(currentTimeUs);
        frame.nav.posCorrectionX = m_navGen.GetCorrectionX();
        frame.nav.posCorrectionY = m_navGen.GetCorrectionY();
        frame.nav.posCorrectionZ = m_navGen.GetCorrectionZ();
        frame.nav.velCorrectionX = m_navGen.GetVelX();
        frame.nav.velCorrectionY = m_navGen.GetVelY();
        frame.nav.velCorrectionZ = m_navGen.GetVelZ();
        frame.nav.refTimeUs = m_navGen.GetRefTimeUs();
        frame.nav.confidence = m_navGen.GetConfidence();
        frame.nav.reserved = 0;

        // ===== 3. 多频段选择 =====
        for (auto& kv : m_nodeToSerial) {
            uint16_t nodeId = kv.first;

            double snr = 20.0;
            bool hasMeasuredSnr = false;
            auto lqIt = g_linkQualities.find(nodeId);
            if (lqIt != g_linkQualities.end() &&
                lqIt->second.hasMeasuredSnr) {
                snr = lqIt->second.snr;
                hasMeasuredSnr = true;
            }

            const double distanceKm =
                UavPositionModel::GetDistanceKm(nodeId);

            // 检查该节点是否正在自愈
            auto healIt =
                m_selfHealStates.find(nodeId);

            bool healing =
                healIt != m_selfHealStates.end() &&
                healIt->second.active;

            // 自愈期间立即锁定Sub-6 GHz；正常选择使用滞回、连续确认
            // 和最小驻留时间，避免频段来回抖动。
            if (healing) {
                s_bandManager.ForceSwitchNodeBand(
                    nodeId,
                    BAND_SUB6,
                    currentTimeUs);
            }
            else {
                s_bandManager.UpdateNodeBand(
                    nodeId,
                    snr,
                    hasMeasuredSnr,
                    distanceKm,
                    DynamicPowerController::GetCurrentPowerLevel(nodeId),
                    currentTimeUs);
            }
        }

        // ===== 4. 大规模MIMO波束成形 =====
        std::map<uint16_t, double> enhancedSnrMap;
        std::set<uint16_t> measuredSnrNodes;
        for (auto& kv : m_nodeToSerial) {
            uint16_t nodeId = kv.first;


            // rawSnr is the latest terminal-reported link-budget SNR.
            // It is measurement state and must never include accumulated
            // beamforming gain from previous superframes.
            double rawSnr = 20.0;
            auto lqIt = g_linkQualities.find(nodeId);
            const bool hasMeasuredSnr =
                lqIt != g_linkQualities.end() &&
                lqIt->second.hasMeasuredSnr;
            if (hasMeasuredSnr) {
                rawSnr = lqIt->second.snr;
                measuredSnrNodes.insert(nodeId);
            }
            else {
                ++m_unmeasuredSnrFallbackCount;
                m_unmeasuredSnrFallbackNodes.insert(nodeId);
            }
            double snr = rawSnr;

            // ===== 信道监控 & 主动调整 =====
            // ===== Tiny-MLP AI干扰检测与链路自愈 =====
            auto historyIt =
                g_channelHistory.find(nodeId);

            if (historyIt != g_channelHistory.end() &&
                !historyIt->second.IsEmpty()) {

                InterferenceResult result =
                    s_interferenceDetector.Detect(
                        nodeId,
                        historyIt->second
                    );

                m_interferenceResults[nodeId] =
                    result;

                auto stateIt = g_uavStates.find(nodeId);
                PredictiveLinkHealing::Sample predictiveSample;
                predictiveSample.timestampUs = currentTimeUs;
                predictiveSample.snrDb = historyIt->second.GetLatest().snr;
                predictiveSample.ferPercent = historyIt->second.GetLatest().fer;
                auto txCountIt = g_nodeTxPackets.find(nodeId);
                predictiveSample.ferTxSamples = txCountIt != g_nodeTxPackets.end()
                    ? txCountIt->second : 0;
                predictiveSample.interferenceScore = std::max(
                    result.score,
                    PredictiveLinkHealing::GetStressInterferenceScore(
                        nodeId, currentTimeUs));
                predictiveSample.bandId = static_cast<uint8_t>(
                    s_bandManager.GetNodeBand(nodeId));
                predictiveSample.powerLevel =
                    DynamicPowerController::GetCurrentPowerLevel(nodeId);
                if (stateIt != g_uavStates.end()) {
                    predictiveSample.pendingPackets =
                        stateIt->second.reportedPendingPackets;
                    predictiveSample.oldestPendingAgeUs =
                        LatencyGuard::ProjectOldestAgeUs(
                            stateIt->second.reportedPendingPackets,
                            stateIt->second.reportedOldestPendingAgeUs,
                            stateIt->second.lastQueueReportTimeUs,
                            currentTimeUs);
                }
                const auto predictiveDecision =
                    PredictiveLinkHealing::ObserveAndPredict(
                        nodeId, predictiveSample);
                if (predictiveDecision.valid &&
                    predictiveDecision.recommendSub6) {
                    const bool predictiveSwitch =
                        s_bandManager.ForceSwitchNodeBand(
                            nodeId, BAND_SUB6, currentTimeUs);
                    PredictiveLinkHealing::RecordBandAction(
                        predictiveSwitch);
                }

                SelfHealState& healState =
                    m_selfHealStates[nodeId];

                // 只有中、高等级干扰才触发正式自愈
                // 低等级只作为AI告警
                bool formalInterference =
                    result.detected &&
                    result.level >=
                        INTERFERENCE_LEVEL_MEDIUM;

                // 从非自愈状态进入自愈状态
                if (formalInterference &&
                    !healState.active) {

                    healState.active = true;
                    healState.actionExecuted = true;
                    healState.consecutiveNormal = 0;

                    m_selfHealCount++;

                    printf(
                        "[自愈触发] Node %u "
                        "干扰类型:%s 等级:%s "
                        "分数:%.1f\n",
                        nodeId,
                        AiInterferenceDetector::
                            TypeName(result.type),
                        AiInterferenceDetector::
                            LevelName(result.level),
                        result.score
                    );
                }

                if (healState.active) {

                    // 自愈期间锁定Sub-6 GHz
                    // 只有真正发生切换时才打印
                    bool switched =
                        s_bandManager.ForceSwitchNodeBand(
                            nodeId,
                            BAND_SUB6,
                            currentTimeUs);

                    if (switched) {
                        printf(
                            "[自愈执行] Node %u "
                            "频段切换为Sub-6GHz\n",
                            nodeId
                        );
                    }

                    // 恢复条件
                    bool normalNow =
                        !result.detected &&
                        result.averageSnr >=
                            UtcThresholds::SELF_HEAL_RECOVERY_SNR_DB &&
                        result.averageFer <=
                            UtcThresholds::SELF_HEAL_RECOVERY_FER_PERCENT &&
                        result.snrTrend >=
                            UtcThresholds::SELF_HEAL_RECOVERY_TREND;

                    if (normalNow) {

                        if (healState.consecutiveNormal <
                            UtcThresholds::SELF_HEAL_CONFIRM_COUNT) {
                            healState.consecutiveNormal++;
                        }
                    }
                    else {
                        // 中途再次恶化，恢复计数清零
                        healState.consecutiveNormal = 0;
                    }

                    // 连续3次检测正常才算自愈成功
                    if (healState.actionExecuted &&
                        healState.consecutiveNormal >=
                            UtcThresholds::SELF_HEAL_CONFIRM_COUNT) {

                        healState.active = false;
                        healState.actionExecuted = false;
                        healState.consecutiveNormal = 0;

                        m_selfHealSuccessCount++;

                        printf(
                            "[自愈成功] Node %u "
                            "连续3次链路检测正常\n",
                            nodeId
                        );
                    }
                }

                // Reuse the existing formal AI verdict as the scope signal for
                // DSSS/anti-jam coordination.  This only connects established
                // mechanisms; it does not alter detector or self-heal logic.
                DsssSpreading::ReportInterferenceDetection(
                    currentTimeUs,
                    nodeId,
                    static_cast<uint8_t>(s_bandManager.GetNodeBand(nodeId)),
                    s_multiChannelManager.GetNodeChannel(nodeId),
                    formalInterference);
            }


            // ===== 信道监控 & 主动调整 =====
            double targetSnr = UtcThresholds::LINK_MONITOR_RECOVERY_SNR_DB;

            if (ShouldAdjustResources(nodeId, targetSnr)) {

                auto it = g_channelHistory.find(nodeId);

                if (it != g_channelHistory.end() &&
                    !it->second.IsEmpty()) {

                    ChannelSample sample =
                        it->second.GetLatest();

                    ApplyResourceAdjustment(
                        nodeId,
                        sample
                    );

                    // Use the recovery estimate only in this superframe.
                    // Raw link-quality state is refreshed only by a real UAV
                    // DATA_REPORT measurement in HandleDataReport().
                    snr = targetSnr;
                }
            }


            const uint32_t serialNum = kv.second;
            const uint32_t totalNodes = std::max<uint32_t>(1, m_info.nUavs);
            const double azimuth = 360.0 *
                static_cast<double>(serialNum % totalNodes) /
                static_cast<double>(totalNodes);
            s_mimoProcessor.SelectBeam(nodeId, azimuth);

            const double effectiveSnr =
                s_mimoProcessor.GetBeamformingGain(nodeId, snr);
            enhancedSnrMap[nodeId] = effectiveSnr;

            // Split the SNR path for verification.  effectiveSnr is transient:
            // raw measurement -> current beamforming gain -> post-processing
            // diagnostics/MIMO analysis.  It is neither an MCS input nor
            // written back to g_linkQualities.
            const double beamformingGainDb = effectiveSnr - snr;
            // 占位 SNR 绝不能进入 RAW/增益/effective 统计。第一次真实
            // DATA_REPORT 到达前仍用中性回退值维持启动，但单独计数。
            if (hasMeasuredSnr) {
                m_rawSnrSamples.push_back(rawSnr);
                m_effectiveSnrSamples.push_back(effectiveSnr);
                m_beamformingGainSamples.push_back(beamformingGainDb);
                const uint8_t snrBand = static_cast<uint8_t>(
                    std::min<int>(2, static_cast<int>(
                        s_bandManager.GetNodeBand(nodeId))));
                m_rawSnrSamplesByBand[snrBand].push_back(rawSnr);
            }
        }

        // ===== 5. NOMA控制职责 =====
        // v17起不再下发静态NOMA簇编号。UAV按严格授权发送，中心PHY
        // 在同一资源的时隙窗口内动态选择两用户并执行功率域SIC。
        // 调度命令 params[6] 用于中心确定的重复码冗余等级。

        // ===== 6. 控制指令（关键任务资源预留） =====
        frame.control.cmdCount = 0;
        memset(frame.control.reserved, 0, sizeof(frame.control.reserved));

        if (!m_nodeToSerial.empty()) {
            constexpr uint16_t maxCommands =
                UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME;
            constexpr uint16_t totalSlotsPerLane =
                UtcThresholds::SCHED_TOTAL_SLOTS;

            std::map<uint16_t, PriorityGroups> laneGroups;
            std::map<uint8_t, uint32_t> dqnChannelNodeCounts;
            s_multiChannelManager.GetChannelStats(dqnChannelNodeCounts);
            const double dqnChannelLoadDenominator = std::max<double>(
                1.0,
                static_cast<double>(m_nodeToSerial.size()) /
                    static_cast<double>(UtcThresholds::MULTI_CHANNEL_COUNT));

            auto buildCandidate = [&](uint16_t nodeId) {
                UAVState& state = g_uavStates[nodeId];
                const TaskType task = state.taskSwitchPending
                    ? state.targetTask
                    : state.currentTask;
                const TaskQosRequirement qos = GetTaskRequirement(task);

                // MCS selection uses only the latest measured raw SNR.  The
                // current-superframe post-beamforming SNR remains available in
                // enhancedSnrMap for diagnostics/MIMO analysis, but must not be
                // counted a second time by the MCS selector.
                double snr = UtcThresholds::SNR_GOOD;
                auto lqIt = g_linkQualities.find(nodeId);
                if (lqIt != g_linkQualities.end() &&
                    lqIt->second.hasMeasuredSnr) {
                    snr = lqIt->second.snr;
                }
                if (measuredSnrNodes.count(nodeId) != 0) {
                    m_mcsInputSnrSamples.push_back(snr);
                }

                // 回到 MCS 审计前已经验收的选择语义：任务 QoS 给出下限，
                // 自适应只在达到旧门限时向上选择。后续干扰、预测和 DQN
                // 保护逻辑仍可降档。
                uint8_t mcs = qos.minMcs;
                if (m_mcsAdaptationEnabled) {
                    if (snr >= UtcThresholds::MCS_LEVEL3_THRESHOLD_DB &&
                        mcs < 3) {
                        mcs = 3;
                    }
                    else if (snr >= UtcThresholds::MCS_LEVEL2_THRESHOLD_DB &&
                             mcs < 2) {
                        mcs = 2;
                    }
                    else if (snr >= UtcThresholds::MCS_LEVEL1_THRESHOLD_DB &&
                             mcs < 1) {
                        mcs = 1;
                    }
                }

                uint8_t desiredSlots = qos.minSlots;
                if (task == TASK_RECONNAISSANCE || task == TASK_IDLE) {
                    desiredSlots = UtcThresholds::BEST_EFFORT_BASE_SLOTS;
                }

                uint8_t interferenceMinPower = 0;
                auto interferenceIt = m_interferenceResults.find(nodeId);
                if (interferenceIt != m_interferenceResults.end() &&
                    interferenceIt->second.detected) {
                    if (interferenceIt->second.level ==
                        INTERFERENCE_LEVEL_HIGH) {
                        if (m_mcsAdaptationEnabled) {
                            mcs = UtcThresholds::INTERFERENCE_HIGH_MCS;
                        }
                        desiredSlots +=
                            UtcThresholds::INTERFERENCE_HIGH_SLOT_COMPENSATION;
                        interferenceMinPower =
                            UtcThresholds::INTERFERENCE_HIGH_MIN_POWER;
                    }
                    else if (interferenceIt->second.level ==
                             INTERFERENCE_LEVEL_MEDIUM) {
                        if (m_mcsAdaptationEnabled) {
                            mcs = std::min<uint8_t>(
                                mcs,
                                UtcThresholds::INTERFERENCE_MEDIUM_MAX_MCS);
                        }
                        desiredSlots +=
                            UtcThresholds::INTERFERENCE_MEDIUM_SLOT_COMPENSATION;
                        interferenceMinPower =
                            UtcThresholds::INTERFERENCE_MEDIUM_MIN_POWER;
                    }
                    else {
                        if (m_mcsAdaptationEnabled) {
                            mcs = std::min<uint8_t>(
                                mcs,
                                UtcThresholds::INTERFERENCE_LOW_MAX_MCS);
                        }
                        desiredSlots +=
                            UtcThresholds::INTERFERENCE_LOW_SLOT_COMPENSATION;
                        interferenceMinPower =
                            UtcThresholds::INTERFERENCE_LOW_MIN_POWER;
                    }
                }

                uint8_t predictiveMinPower = 0;
                const auto predictiveDecision =
                    PredictiveLinkHealing::GetLatestPrediction(nodeId);
                if (predictiveDecision.valid &&
                    predictiveDecision.riskLevel >=
                        PredictiveLinkHealing::RISK_HIGH) {
                    if (m_mcsAdaptationEnabled) {
                        const uint8_t previousMcs = mcs;
                        mcs = std::min<uint8_t>(
                            mcs, predictiveDecision.recommendedMaxMcs);
                        if (mcs != previousMcs) {
                            PredictiveLinkHealing::RecordMcsAction();
                        }
                    }
                    if (predictiveDecision.recommendedExtraSlots > 0) {
                        desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                            static_cast<uint16_t>(desiredSlots) +
                                predictiveDecision.recommendedExtraSlots,
                            UtcThresholds::SLOT_MAX_PER_NODE));
                        PredictiveLinkHealing::RecordSlotAction();
                    }
                    predictiveMinPower =
                        predictiveDecision.recommendedMinPower;
                    if (predictiveMinPower > 0) {
                        PredictiveLinkHealing::RecordPowerAction();
                    }
                }
                else if (predictiveDecision.valid &&
                         predictiveDecision.earlyWarning &&
                         predictiveDecision.riskLevel ==
                             PredictiveLinkHealing::RISK_MEDIUM) {
                    // 趋势预测指出未来 200 ms 窗口内可能越过坏阈值，
                    // 但风险尚未达到HIGH时，只做轻度、可逆的预保护：
                    // MCS最多降到medium上限、增加1个时隙、维持至少Med功率。
                    // 不提前强制切Sub-6/NOMA/MIMO，避免为提高提前量制造大范围抖动。
                    bool earlyProtectionApplied = false;
                    if (m_mcsAdaptationEnabled) {
                        const uint8_t previousMcs = mcs;
                        mcs = std::min<uint8_t>(
                            mcs, UtcThresholds::PREDICTIVE_MEDIUM_MAX_MCS);
                        if (mcs != previousMcs) {
                            PredictiveLinkHealing::RecordMcsAction();
                            earlyProtectionApplied = true;
                        }
                    }
                    const uint8_t previousSlots = desiredSlots;
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::PREDICTIVE_MEDIUM_EXTRA_SLOTS,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                    if (desiredSlots != previousSlots) {
                        PredictiveLinkHealing::RecordSlotAction();
                        earlyProtectionApplied = true;
                    }
                    predictiveMinPower = std::max<uint8_t>(
                        predictiveMinPower,
                        UtcThresholds::PREDICTIVE_MEDIUM_MIN_POWER);
                    if (DynamicPowerController::GetCurrentPowerLevel(nodeId) <
                        predictiveMinPower) {
                        PredictiveLinkHealing::RecordPowerAction();
                        earlyProtectionApplied = true;
                    }
                    if (earlyProtectionApplied) {
                        PredictiveLinkHealing::RecordEarlyProtectionAction();
                    }
                }

                if (snr < UtcThresholds::SLOT_SNR_POOR_DB) {
                    desiredSlots += UtcThresholds::SLOT_ADD_POOR_SNR;
                }
                else if (snr < UtcThresholds::SLOT_SNR_MEDIUM_DB) {
                    desiredSlots += UtcThresholds::SLOT_ADD_MEDIUM_SNR;
                }

                // v14：仅使用中心维护的流策略和终端显式上报副本，
                // 不再读取 UavNodeInfo 的队列或负荷内存。
                RefreshTrafficPolicy(nodeId, state, task, false);
                const uint32_t pendingData =
                    state.reportedPendingPackets;
                const uint64_t trafficIntervalUs =
                    std::max<uint32_t>(1, state.trafficIntervalUs);
                const uint64_t packetsPerSuperframe =
                    (UtcThresholds::SCHED_SUPERFRAME_DURATION_US +
                     trafficIntervalUs - 1) / trafficIntervalUs;
                desiredSlots = std::max<uint8_t>(
                    desiredSlots,
                    static_cast<uint8_t>(std::min<uint64_t>(
                        packetsPerSuperframe,
                        UtcThresholds::SLOT_MAX_PER_NODE)));
                if (task == TASK_COMMAND) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::COMMAND_LOW_LATENCY_EXTRA_SLOTS,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }
                else if (task == TASK_SURVEILLANCE) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::SURVEILLANCE_LOW_LATENCY_EXTRA_SLOTS,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }

                // 队列闭环资源控制：在若干超帧内消化当前积压，并根据最老
                // 待发包等待时间提升资源。该规则对所有任务生效，避免固定
                // 监视弹性时隙长期挤压侦察和普通业务。
                if (pendingData > 0) {
                    const uint32_t drainFrames = std::max<uint32_t>(
                        1,
                        UtcThresholds::SLOT_BACKLOG_DRAIN_SUPERFRAMES);
                    const uint32_t backlogDrainSlots =
                        (pendingData + drainFrames - 1) / drainFrames;
                    desiredSlots = static_cast<uint8_t>(std::min<uint32_t>(
                        UtcThresholds::SLOT_MAX_PER_NODE,
                        static_cast<uint32_t>(desiredSlots) +
                            backlogDrainSlots));
                }

                const uint64_t projectedOldestPendingAgeUs =
                    LatencyGuard::ProjectOldestAgeUs(
                        pendingData,
                        state.reportedOldestPendingAgeUs,
                        state.lastQueueReportTimeUs,
                        currentTimeUs);
                if (projectedOldestPendingAgeUs >=
                    UtcThresholds::SLOT_QUEUE_AGE_CRITICAL_US) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::SLOT_QUEUE_AGE_CRITICAL_BOOST,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }
                else if (projectedOldestPendingAgeUs >=
                         UtcThresholds::SLOT_QUEUE_AGE_WARNING_US) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::SLOT_QUEUE_AGE_WARNING_BOOST,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }

                bool latencyUrgent =
                    LatencyGuard::IsUrgentAge(projectedOldestPendingAgeUs);
                // Deadline Guard V3: urgency changes scheduling priority, not
                // per-node slot demand. Hard promotion of every urgent node to
                // 8 slots was re-tested after rollback and increased the 240-UAV
                // maximum E2E latency from 303.583 ms to 600.322 ms.
                // Queue/backlog demand, age boosts and pairing bypass remain active.

                if (pendingData > UtcThresholds::SLOT_QUEUE_HIGH) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::SLOT_ADD_HIGH_QUEUE,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }
                else if (pendingData > UtcThresholds::SLOT_QUEUE_MEDIUM) {
                    desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                        static_cast<uint16_t>(desiredSlots) +
                            UtcThresholds::SLOT_ADD_MEDIUM_QUEUE,
                        UtcThresholds::SLOT_MAX_PER_NODE));
                }

                desiredSlots = std::min<uint8_t>(
                    desiredSlots,
                    UtcThresholds::SLOT_MAX_PER_NODE);

                BandType band = s_bandManager.GetNodeBand(nodeId);
                uint8_t channelId =
                    s_multiChannelManager.GetNodeChannel(nodeId);
                uint8_t bandId = static_cast<uint8_t>(band);
                const uint8_t currentPower =
                    DynamicPowerController::GetCurrentPowerLevel(nodeId);
                const double channelLoadRatio =
                    static_cast<double>(dqnChannelNodeCounts[channelId]) /
                        dqnChannelLoadDenominator;
                const double channelLoadFraction = std::min(
                    1.0, channelLoadRatio / 2.0);
                const uint8_t predictionRisk = predictiveDecision.valid
                    ? static_cast<uint8_t>(predictiveDecision.riskLevel)
                    : 0;
                const double predictedSnr = predictiveDecision.valid
                    ? predictiveDecision.predictedSnrDb
                    : snr;
                const double snrSlope = predictiveDecision.valid
                    ? predictiveDecision.snrSlopeDbPerSecond
                    : 0.0;
                const auto dqnHistoryIt = g_channelHistory.find(nodeId);
                const double currentFer =
                    dqnHistoryIt != g_channelHistory.end() &&
                        !dqnHistoryIt->second.IsEmpty()
                    ? dqnHistoryIt->second.GetLatest().fer
                    : 0.0;
                const double interferenceScore = interferenceIt !=
                        m_interferenceResults.end()
                    ? interferenceIt->second.score
                    : 0.0;
                DqnScheduler::SafetyContext dqnContext;
                dqnContext.taskType = static_cast<uint8_t>(task);
                dqnContext.currentBand = bandId;
                dqnContext.currentChannel = channelId;
                dqnContext.currentMcs = mcs;
                dqnContext.minimumMcs = m_mcsAdaptationEnabled
                    ? qos.minMcs
                    : mcs;
                dqnContext.currentPower = currentPower;
                dqnContext.minimumPower = std::max<uint8_t>(
                    qos.minPower,
                    std::max(interferenceMinPower, predictiveMinPower));
                dqnContext.desiredSlots = desiredSlots;
                dqnContext.minimumSlots = qos.minSlots;
                dqnContext.maximumSlots = UtcThresholds::SLOT_MAX_PER_NODE;
                dqnContext.predictionRisk = predictionRisk;
                dqnContext.latencyUrgent = latencyUrgent;
                dqnContext.criticalTask = task == TASK_COMMAND;
                dqnContext.surveillanceTask = task == TASK_SURVEILLANCE;
                dqnContext.predictiveMimoAllowed =
                    !predictiveDecision.valid || predictiveDecision.allowMimo;
                dqnContext.predictiveNomaAllowed =
                    !predictiveDecision.valid || predictiveDecision.allowNoma;
                dqnContext.dsssGloballyEnabled = DsssSpreading::IsEnabled();
                dqnContext.bandSwitchAllowed =
                    currentTimeUs >= m_dqnLastBandSwitchUs[nodeId] +
                        UtcThresholds::DQN_BAND_SWITCH_COOLDOWN_US;
                dqnContext.channelSwitchAllowed =
                    channelLoadRatio >=
                        UtcThresholds::DQN_CHANNEL_OVERLOAD_RATIO &&
                    currentTimeUs >= m_dqnLastChannelSwitchUs[nodeId] +
                        UtcThresholds::DQN_CHANNEL_SWITCH_COOLDOWN_US;
                dqnContext.channelLoadFraction = channelLoadRatio;
                const auto dqnState = DqnScheduler::BuildState(
                    static_cast<uint8_t>(task),
                    snr,
                    predictedSnr,
                    snrSlope,
                    currentFer,
                    interferenceScore,
                    pendingData,
                    projectedOldestPendingAgeUs,
                    bandId,
                    channelId,
                    mcs,
                    currentPower,
                    desiredSlots,
                    predictionRisk,
                    m_waitTime[nodeId],
                    channelLoadFraction,
                    latencyUrgent,
                    task == TASK_COMMAND || task == TASK_SURVEILLANCE);
                const auto expertAction = DqnScheduler::SelectExpertAction(
                    dqnState, dqnContext);
                const auto dqnDecision = DqnScheduler::Decide(
                    nodeId, dqnState, dqnContext, expertAction);
                if (dqnDecision.valid) {
                    switch (dqnDecision.executed) {
                        case DqnScheduler::Action::ADD_ONE_SLOT:
                            desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                                UtcThresholds::SLOT_MAX_PER_NODE,
                                static_cast<uint16_t>(desiredSlots) + 1));
                            break;
                        case DqnScheduler::Action::ADD_TWO_SLOTS:
                            desiredSlots = static_cast<uint8_t>(std::min<uint16_t>(
                                UtcThresholds::SLOT_MAX_PER_NODE,
                                static_cast<uint16_t>(desiredSlots) + 2));
                            break;
                        case DqnScheduler::Action::LOWER_MCS:
                            if (m_mcsAdaptationEnabled && mcs > qos.minMcs) {
                                --mcs;
                            }
                            break;
                        case DqnScheduler::Action::RAISE_POWER:
                            dqnContext.minimumPower = std::min<uint8_t>(
                                3,
                                static_cast<uint8_t>(std::max<uint8_t>(
                                    dqnContext.minimumPower,
                                    static_cast<uint8_t>(currentPower + 1))));
                            break;
                        case DqnScheduler::Action::LOW_LOAD_CHANNEL: {
                            uint8_t bestChannel = channelId;
                            uint32_t bestCount = dqnChannelNodeCounts[channelId];
                            for (uint8_t candidateChannel = 0;
                                 candidateChannel < UtcThresholds::MULTI_CHANNEL_COUNT;
                                 ++candidateChannel) {
                                const uint32_t count =
                                    dqnChannelNodeCounts[candidateChannel];
                                if (count < bestCount) {
                                    bestCount = count;
                                    bestChannel = candidateChannel;
                                }
                            }
                            if (bestChannel != channelId &&
                                s_multiChannelManager.SwitchNodeChannel(
                                    nodeId, bestChannel)) {
                                if (dqnChannelNodeCounts[channelId] > 0) {
                                    --dqnChannelNodeCounts[channelId];
                                }
                                ++dqnChannelNodeCounts[bestChannel];
                                channelId = bestChannel;
                                m_dqnLastChannelSwitchUs[nodeId] = currentTimeUs;
                            }
                            break;
                        }
                        case DqnScheduler::Action::SWITCH_SUB6:
                            if (s_bandManager.ForceSwitchNodeBand(
                                    nodeId, BAND_SUB6, currentTimeUs)) {
                                m_dqnLastBandSwitchUs[nodeId] = currentTimeUs;
                            }
                            band = s_bandManager.GetNodeBand(nodeId);
                            bandId = static_cast<uint8_t>(band);
                            break;
                        case DqnScheduler::Action::EMERGENCY_SERVICE:
                            latencyUrgent = true;
                            desiredSlots = std::max<uint8_t>(
                                desiredSlots,
                                UtcThresholds::LATENCY_GUARD_MIN_SLOTS);
                            break;
                        default:
                            break;
                    }
                }
                desiredSlots = std::min<uint8_t>(
                    desiredSlots,
                    UtcThresholds::SLOT_MAX_PER_NODE);

                ++m_finalMcsCounts[mcs];

                uint8_t resourceClass =
                    UtcThresholds::RESOURCE_CLASS_BEST_EFFORT;
                size_t groupIndex = 3;
                if (task == TASK_COMMAND) {
                    resourceClass = UtcThresholds::RESOURCE_CLASS_COMMAND;
                    groupIndex = 0;
                }
                else if (task == TASK_SURVEILLANCE) {
                    resourceClass =
                        UtcThresholds::RESOURCE_CLASS_SURVEILLANCE;
                    groupIndex = 1;
                }
                else if (task == TASK_RECONNAISSANCE) {
                    groupIndex = 2;
                }
                // 时延保护不越过指控/监视最低保障，但会把普通业务
                // 提升到侦察级资源队列，避免接近100ms时仍排在最后。
                if (latencyUrgent && groupIndex == 3) {
                    groupIndex = 2;
                }

                const uint16_t laneId = static_cast<uint16_t>(
                    bandId * UtcThresholds::MULTI_CHANNEL_COUNT +
                    channelId);

                laneGroups[laneId][groupIndex].push_back({
                    nodeId,
                    task,
                    qos,
                    CalculateSchedulingScore(nodeId) +
                        CalculateLatencyPriorityBoost(
                            task,
                            pendingData,
                            projectedOldestPendingAgeUs,
                            latencyUrgent),
                    desiredSlots,
                    0,
                    0xFF,
                    mcs,
                    std::max<uint8_t>(
                        dqnContext.minimumPower,
                        std::max(interferenceMinPower,
                                 predictiveMinPower)),
                    resourceClass,
                    bandId,
                    channelId,
                    laneId,
                    false,  // controlSelected：由后续中心控制面准入阶段决定
                    false,  // distributedSlots：由具体时隙分配阶段决定
                    latencyUrgent,
                    projectedOldestPendingAgeUs,
                    0,      // urgentExtraSlotsGranted（仅诊断）
                    false   // urgentLaneSlotsExhausted（仅诊断）
                });
            };

            for (const auto& kv : m_nodeToSerial) {
                if (g_uavStates.find(kv.first) != g_uavStates.end()) {
                    buildCandidate(kv.first);
                }
            }

            for (auto& laneEntry : laneGroups) {
                for (auto& group : laneEntry.second) {
                    std::sort(
                        group.begin(),
                        group.end(),
                        [](const ScheduleCandidate& a,
                           const ScheduleCandidate& b) {
                            if (a.score != b.score) {
                                return a.score > b.score;
                            }
                            return a.nodeId < b.nodeId;
                        });
                }
            }

            // ==================================================================
            // 控制面准入：>200 UAV 跨超帧公平轮转
            // ==================================================================
            //
            // 背景：
            //   UnifiedFrame::ControlField 的 cmdCount 为 uint8_t，且协议当前
            //   固定每帧最多携带 200 条调度命令。当前实现已经把
            //   MAX_UAV_NODES 扩展到 400，但中心在生成第 201 条命令时直接
            //   break，导致排在 commandOrder 后面的 UAV 长期得不到授权；
            //   同时还把这种“控制帧容量限制”误计成无线资源不足。
            //
            // 修复原则：
            //   1) 保持单帧 200 条命令，不扩大 cmdCount、不修改帧格式；
            //   2) 指控任务属于最高安全优先级，优先进入控制帧；
            //   3) 其余任务采用“等待时间老化 + 任务优先级 + 环形游标”
            //      的准入顺序，保证未被本帧选中的 UAV 下一帧优先级上升；
            //   4) 只对 controlSelected=true 的候选分配无线时隙，避免给
            //      未下发控制命令的 UAV 白白占用 lane slot；
            //   5) 控制轮转延后和 lane 资源不足分别统计。
            //
            // 这仍然是严格集中式机制：UAV 不选择自己何时被轮转，也不自行
            // 选择资源；所有准入、优先级、游标和授权均由活动超算中心计算。
            std::vector<ScheduleCandidate*> allControlCandidates;
            allControlCandidates.reserve(m_nodeToSerial.size());

            for (auto& laneEntry : laneGroups) {
                for (auto& group : laneEntry.second) {
                    for (auto& candidate : group) {
                        candidate.controlSelected = false;
                        allControlCandidates.push_back(&candidate);
                    }
                }
            }

            // 使用 nodeId 构造稳定的环形顺序。m_controlCursor 保存“下一轮
            // 优先作为环起点的 nodeId”，而不是数组下标；这样即使接入集合
            // 在前几个超帧持续增长，也不会因为 vector 重新排列破坏轮转。
            std::vector<uint16_t> activeControlNodeIds;
            activeControlNodeIds.reserve(allControlCandidates.size());
            for (const auto* candidate : allControlCandidates) {
                activeControlNodeIds.push_back(candidate->nodeId);
            }
            std::sort(activeControlNodeIds.begin(), activeControlNodeIds.end());
            activeControlNodeIds.erase(
                std::unique(activeControlNodeIds.begin(),
                            activeControlNodeIds.end()),
                activeControlNodeIds.end());

            size_t ringStart = 0;
            if (!activeControlNodeIds.empty()) {
                const auto cursorIt = std::lower_bound(
                    activeControlNodeIds.begin(),
                    activeControlNodeIds.end(),
                    m_controlCursor);
                ringStart = cursorIt == activeControlNodeIds.end()
                    ? 0
                    : static_cast<size_t>(
                          std::distance(activeControlNodeIds.begin(), cursorIt));
            }

            std::map<uint16_t, size_t> ringRank;
            for (size_t offset = 0;
                 offset < activeControlNodeIds.size();
                 ++offset) {
                const size_t index =
                    (ringStart + offset) % activeControlNodeIds.size();
                ringRank[activeControlNodeIds[index]] = offset;
            }

            std::vector<ScheduleCandidate*> commandPriorityCandidates;
            std::vector<ScheduleCandidate*> otherControlCandidates;
            commandPriorityCandidates.reserve(allControlCandidates.size());
            otherControlCandidates.reserve(allControlCandidates.size());

            for (auto* candidate : allControlCandidates) {
                if (candidate->task == TASK_COMMAND) {
                    commandPriorityCandidates.push_back(candidate);
                }
                else {
                    otherControlCandidates.push_back(candidate);
                }
            }

            auto isTaskSwitchPending =
                [](const ScheduleCandidate* candidate) {
                    const auto stateIt =
                        g_uavStates.find(candidate->nodeId);
                    return stateIt != g_uavStates.end() &&
                           stateIt->second.taskSwitchPending;
                };

            // 控制面准入比较器：
            //   - 时延紧急/任务切换中的节点优先；
            //   - 之后按未获得授权的超帧数 m_waitTime 做 aging，避免饥饿；
            //   - aging 相同时才比较任务 QoS 优先级和调度分数；
            //   - 最后用环形游标排名打破稳定平局，使大量同质节点轮转公平。
            auto controlAdmissionLess =
                [&](const ScheduleCandidate* a,
                    const ScheduleCandidate* b) {
                    if (a->latencyUrgent != b->latencyUrgent) {
                        return a->latencyUrgent > b->latencyUrgent;
                    }

                    const bool aSwitch = isTaskSwitchPending(a);
                    const bool bSwitch = isTaskSwitchPending(b);
                    if (aSwitch != bSwitch) {
                        return aSwitch > bSwitch;
                    }

                    const uint64_t aWait = m_waitTime[a->nodeId];
                    const uint64_t bWait = m_waitTime[b->nodeId];
                    if (aWait != bWait) {
                        return aWait > bWait;
                    }

                    if (a->qos.priority != b->qos.priority) {
                        return a->qos.priority < b->qos.priority;
                    }

                    if (a->score != b->score) {
                        return a->score > b->score;
                    }

                    const size_t aRank = ringRank[a->nodeId];
                    const size_t bRank = ringRank[b->nodeId];
                    if (aRank != bRank) {
                        return aRank < bRank;
                    }

                    return a->nodeId < b->nodeId;
                };

            std::stable_sort(
                commandPriorityCandidates.begin(),
                commandPriorityCandidates.end(),
                controlAdmissionLess);
            std::stable_sort(
                otherControlCandidates.begin(),
                otherControlCandidates.end(),
                controlAdmissionLess);

            size_t remainingControlCommands = maxCommands;
            auto admitCandidates =
                [&](std::vector<ScheduleCandidate*>& candidates) {
                    for (auto* candidate : candidates) {
                        if (remainingControlCommands == 0) {
                            break;
                        }
                        candidate->controlSelected = true;
                        --remainingControlCommands;
                    }
                };

            // 指控任务是系统最高安全优先级，先占用控制帧容量。
            // 如果极端场景中单是指控任务就超过 200，也仍然由 aging+游标
            // 在指控集合内部轮转，而不是越界扩展 cmdCount。
            admitCandidates(commandPriorityCandidates);
            admitCandidates(otherControlCandidates);

            uint32_t deferredControlCommands = 0;
            std::array<uint32_t, 4> deferredByTask{};
            for (const auto* candidate : allControlCandidates) {
                if (!candidate->controlSelected) {
                    ++deferredControlCommands;
                    const size_t taskIndex = std::min<size_t>(
                        static_cast<size_t>(candidate->task),
                        deferredByTask.size() - 1);
                    deferredByTask[taskIndex]++;
                }
            }

            if (deferredControlCommands > 0) {
                ++m_controlDeferredFrames;
                ++m_controlRotationFrames;
                m_totalControlDeferredCommands += deferredControlCommands;
                m_peakControlDeferredCommands = std::max(
                    m_peakControlDeferredCommands,
                    deferredControlCommands);
                for (size_t i = 0;
                     i < m_controlDeferredByTask.size();
                     ++i) {
                    m_controlDeferredByTask[i] += deferredByTask[i];
                }
            }

            // 每次确实发生控制轮转时，把环起点向前移动 maxCommands 个
            // active node。m_waitTime 负责“谁已经等得更久”，cursor 负责
            // 同等待时间/同优先级节点之间不固定偏向低 nodeId。
            if (activeControlNodeIds.size() > maxCommands) {
                const size_t nextStart =
                    (ringStart + maxCommands) %
                    activeControlNodeIds.size();
                m_controlCursor = activeControlNodeIds[nextStart];
            }
            else if (!activeControlNodeIds.empty()) {
                m_controlCursor = activeControlNodeIds.front();
            }

            m_lastCriticalTaskNodeCount = 0;
            for (const auto& laneEntry : laneGroups) {
                for (const auto& candidate : laneEntry.second[0]) {
                    if (candidate.controlSelected) {
                        ++m_lastCriticalTaskNodeCount;
                    }
                }
            }
            m_criticalGuaranteeAttempts += m_lastCriticalTaskNodeCount;

            // frameResourceShortage 现在只表示真正的 lane/slot 资源不足。
            // “本帧只有 200 条控制命令而有节点被轮转到下一帧”由上面的
            // m_controlDeferred* 单独记录，不再污染该指标。
            bool frameResourceShortage = false;
            bool frameCriticalMinimumUnmet = false;
            bool frameSurveillanceMinimumUnmet = false;
            std::vector<ScheduleCandidate*> commandOrder;

            for (auto& laneEntry : laneGroups) {
                PriorityGroups& groups = laneEntry.second;
                const auto allocation = LaneAllocator::Allocate(groups, m_criticalReservationEnabled);
                const uint16_t remainingSlots = allocation.remainingSlots;
                const bool laneResourceShortage = allocation.resourceShortage;
                const bool criticalMinimumUnmet = allocation.criticalMinimumUnmet;
                const bool surveillanceMinimumUnmet = allocation.surveillanceMinimumUnmet;

                // 原始调度完成后再记录紧急候选结果；该调用不参与调度。
                for (auto& group : groups) {
                    for (auto& candidate : group) {
                        if (candidate.latencyUrgent) {
                            LatencyGuard::RecordUrgentResourceOutcome(
                                candidate.task,
                                candidate.projectedOldestAgeUs,
                                candidate.controlSelected,
                                candidate.controlSelected &&
                                    candidate.allocatedSlots > 0,
                                candidate.urgentExtraSlotsGranted,
                                candidate.urgentLaneSlotsExhausted);
                        }
                        if (candidate.controlSelected) {
                            commandOrder.push_back(&candidate);
                        }
                    }
                }

                m_totalUnusedSlots += remainingSlots;
                m_totalAvailableLaneSlots += totalSlotsPerLane;
                frameResourceShortage =
                    frameResourceShortage || laneResourceShortage;
                frameCriticalMinimumUnmet =
                    frameCriticalMinimumUnmet || criticalMinimumUnmet;
                frameSurveillanceMinimumUnmet =
                    frameSurveillanceMinimumUnmet ||
                    surveillanceMinimumUnmet;
            }

            const uint32_t activeLaneCount =
                static_cast<uint32_t>(laneGroups.size());
            m_totalActiveResourceLanes += activeLaneCount;
            m_peakActiveResourceLanes = std::max(
                m_peakActiveResourceLanes,
                activeLaneCount);

            std::vector<uint16_t> scheduledThisFrame;
            std::array<uint32_t, 3> frameBandScheduledNodes{};
            for (ScheduleCandidate* candidate : commandOrder) {
                // 正常情况下 commandOrder 已经过控制面准入，
                // 长度不应超过 maxCommands。保留这里作为最后一道协议安全
                // 防线：若未来代码改动破坏准入约束，只记录“硬溢出”并停止
                // 序列化，绝不写越界，也不把它误报成 lane 资源不足。
                if (frame.control.cmdCount >= maxCommands) {
                    ++m_controlHardOverflowFrames;
                    break;
                }

                UAVState& state = g_uavStates[candidate->nodeId];
                if (candidate->latencyUrgent) {
                    LatencyGuard::RecordCenterUrgentCandidate(
                        candidate->task,
                        candidate->projectedOldestAgeUs,
                        candidate->allocatedSlots > 0);
                }
                // 每10个超帧由超算重新作出一次路径与目标寻址决策，
                // 保持30/70等业务路径比例，同时避免UAV本地随机寻址。
                if (((frame.header.superframeNum + candidate->nodeId) % 10u)
                    == 0u) {
                    RefreshTrafficPolicy(
                        candidate->nodeId, state, candidate->task, true);
                }
                auto& cmd = frame.control.commands[frame.control.cmdCount];
                memset(&cmd, 0, sizeof(cmd));

                cmd.cmdType = 1;
                cmd.priority = candidate->qos.priority;
                cmd.nodeId = candidate->nodeId;
                cmd.paramLen = 20;
                cmd.params[0] = candidate->startSlot;
                cmd.params[1] = candidate->bandId;
                cmd.params[2] = candidate->channelId;
                cmd.params[3] = candidate->mcs;
                cmd.params[4] = std::max(
                    DynamicPowerController::GetCurrentPowerLevel(
                        candidate->nodeId),
                    candidate->minimumPower);
                const uint8_t beamId = static_cast<uint8_t>(
                    s_mimoProcessor.GetNodeBeam(candidate->nodeId)) &
                    UtcThresholds::RESOURCE_BEAM_ID_MASK;
                cmd.params[5] = static_cast<uint8_t>(
                    beamId |
                    (candidate->distributedSlots
                        ? UtcThresholds::RESOURCE_DISTRIBUTED_SLOT_FLAG
                        : 0));
                // 重复码冗余由中心根据掌握的链路质量统一决定。
                // UAV 只执行该命令，避免把链路策略下沉到终端。
                double codingSnr = 20.0;
                double codingFer = 0.0;
                const auto codingLqIt = g_linkQualities.find(candidate->nodeId);
                if (codingLqIt != g_linkQualities.end() &&
                    codingLqIt->second.hasMeasuredSnr) {
                    codingSnr = codingLqIt->second.snr;
                    codingFer = codingLqIt->second.fer;
                }
                // 第一级：以中心维护的 SNR/FER 作为正常链路的基础冗余决策。
                // 注意这里必须使用可修改的 auto，而不是 const auto，因为在明确的
                // 抗干扰保护窗口内，中心还会施加“最低冗余等级”约束。
                auto codingRedundancy = g_adaptiveRedundancyEnabled
                    ? LinkQualityMonitor::SuggestRedundancy(codingSnr, codingFer)
                    : RepetitionCoder::FromUint8(g_fixedRedundancyLevel);

                // 第二级：干扰感知的最低保护等级。
                //
                // 0 dB BER 专项使用独立 InterferenceBerModel 在指定频段/信道/时间窗
                // 内向编码后的业务负载施加比特误差。该误差路径并不等同于普通
                // g_errorRate，因此如果只依赖历史 SNR/FER，中心可能来不及把冗余
                // 从 NONE 提升。DSSS 模块已经准确知道“当前资源是否处于受保护干扰
                // 窗口”，因此中心将其作为第二个风险输入：对监视/指控关键业务，
                // 一旦命中 DSSS 保护资源，冗余至少提升到 MEDIUM(r=3)。
                //
                // 这不是为了某个测试写死 HIGH，也不是 UAV 自主决策；它是一般化的
                // 中心侧风险下限。正常无干扰场景仍由 SNR/FER 自适应选择 NONE/LOW，
                // 所以不会把全网永久退化成固定 r=3。
                if (g_adaptiveRedundancyEnabled) {
                    const bool criticalProtectedTraffic =
                        candidate->task == TASK_COMMAND ||
                        candidate->task == TASK_SURVEILLANCE;
                    const bool protectedByDsss =
                        criticalProtectedTraffic &&
                        DsssSpreading::ShouldProtect(
                            currentTimeUs,
                            candidate->bandId,
                            candidate->channelId,
                            candidate->nodeId);
                    const auto interferenceFloor =
                        RepetitionCoder::REDUNDANCY_MEDIUM;
                    if (protectedByDsss &&
                        static_cast<uint8_t>(codingRedundancy) <
                            static_cast<uint8_t>(interferenceFloor)) {
                        codingRedundancy = interferenceFloor;
                    }
                }

                const uint8_t redundancyValue =
                    static_cast<uint8_t>(codingRedundancy);
                cmd.params[6] = redundancyValue;
                if (redundancyValue < m_redundancyCommandDecisions.size()) {
                    m_redundancyCommandDecisions[redundancyValue]++;
                }
                const auto previousRedundancy =
                    m_lastRedundancyByNode.find(candidate->nodeId);
                if (previousRedundancy != m_lastRedundancyByNode.end() &&
                    previousRedundancy->second != redundancyValue) {
                    m_redundancyLevelChanges++;
                }
                m_lastRedundancyByNode[candidate->nodeId] = redundancyValue;
                cmd.params[7] = static_cast<uint8_t>(candidate->task);
                cmd.params[8] = candidate->allocatedSlots;
                cmd.params[9] = state.taskVersion;

                const bool retryDue =
                    state.taskCommandSendCount == 0 ||
                    currentTimeUs >=
                        state.lastTaskCommandTime +
                        UtcThresholds::TASK_COMMAND_RETRY_INTERVAL_US;
                const bool includeTaskSwitch =
                    state.taskSwitchPending && retryDue;
                cmd.params[10] = includeTaskSwitch ? 1 : 0;
                cmd.params[11] = candidate->resourceClass;

                // 超算业务流策略与资源授权原子下发。
                memcpy(cmd.params + 12, &state.trafficIntervalUs, 4);
                memcpy(cmd.params + 16, &state.trafficDstNodeId, 2);
                cmd.params[18] =
                    state.trafficDirectToCenter ? 1 : 0;
                cmd.params[19] = state.trafficFlowVersion;
                m_trafficPoliciesIssued++;

                ResourceGrantRecord grant;
                grant.superframeNum = frame.header.superframeNum;
                grant.superframeStartUs = currentTimeUs;
                grant.startSlot = cmd.params[0];
                grant.slotCount = cmd.params[8];
                grant.distributedSlots = candidate->distributedSlots;
                grant.power = cmd.params[4];
                grant.resourceClass = cmd.params[11];
                grant.task = candidate->task;
                grant.valid = candidate->allocatedSlots > 0;
                auto previousIt =
                    m_lastResourceGrants.find(candidate->nodeId);
                if (previousIt != m_lastResourceGrants.end()) {
                    m_previousResourceGrants[candidate->nodeId] =
                        previousIt->second;
                }
                m_lastResourceGrants[candidate->nodeId] = grant;


                if (includeTaskSwitch) {
                    state.lastTaskCommandTime = currentTimeUs;
                    state.taskCommandSendCount++;
                    m_taskSwitchCommandCount++;
                }

                if (candidate->allocatedSlots > 0) {
                    scheduledThisFrame.push_back(candidate->nodeId);
                    const uint8_t bandIndex = std::min<uint8_t>(
                        candidate->bandId, 2);
                    const uint8_t channelIndex = static_cast<uint8_t>(
                        candidate->channelId %
                        UtcThresholds::MULTI_CHANNEL_COUNT);
                    m_totalBandAllocatedSlots[bandIndex] +=
                        candidate->allocatedSlots;
                    m_totalBandScheduledGrants[bandIndex]++;
                    m_totalBandChannelSlots[bandIndex][channelIndex] +=
                        candidate->allocatedSlots;
                    frameBandScheduledNodes[bandIndex]++;
                    if (candidate->task == TASK_COMMAND &&
                        candidate->distributedSlots) {
                        m_distributedCommandGrants++;
                    }
                }

                if (candidate->task == TASK_COMMAND &&
                    candidate->allocatedSlots >= candidate->qos.minSlots &&
                    cmd.params[4] >= candidate->qos.minPower) {
                    m_criticalGuaranteeSuccesses++;
                }

                if (candidate->resourceClass ==
                        UtcThresholds::RESOURCE_CLASS_COMMAND ||
                    candidate->resourceClass ==
                        UtcThresholds::RESOURCE_CLASS_SURVEILLANCE) {
                    m_totalReservedSlots += candidate->allocatedSlots;
                }
                else {
                    m_totalOrdinarySlots += candidate->allocatedSlots;
                }

                const uint8_t minimumGranted = std::min<uint8_t>(
                    candidate->allocatedSlots,
                    candidate->qos.minSlots);
                const uint8_t extraGranted = static_cast<uint8_t>(
                    candidate->allocatedSlots - minimumGranted);

                if (candidate->task == TASK_COMMAND) {
                    m_totalCriticalMinimumSlots += minimumGranted;
                    m_totalCriticalExtraSlots += extraGranted;
                }
                else if (candidate->task == TASK_SURVEILLANCE) {
                    m_totalSurveillanceMinimumSlots += minimumGranted;
                    m_totalSurveillanceExtraSlots += extraGranted;
                }
                else if (candidate->task == TASK_RECONNAISSANCE) {
                    m_totalReconnaissanceSlots += candidate->allocatedSlots;
                }
                else {
                    m_totalIdleSlots += candidate->allocatedSlots;
                }

                frame.control.cmdCount++;
            }

            for (uint8_t bandIndex = 0; bandIndex < 3; ++bandIndex) {
                m_peakBandScheduledNodes[bandIndex] = std::max(
                    m_peakBandScheduledNodes[bandIndex],
                    frameBandScheduledNodes[bandIndex]);
            }

            // NOMA仍由中心PHY瞬时配对，不向轻量化UAV下发静态簇摘要。
            // 调度命令 params[6] 承载中心确定的重复码冗余等级。

            for (const auto& kv : m_nodeToSerial) {
                const uint16_t nodeId = kv.first;
                const bool scheduled =
                    std::find(
                        scheduledThisFrame.begin(),
                        scheduledThisFrame.end(),
                        nodeId) != scheduledThisFrame.end();

                if (scheduled) {
                    m_waitTime[nodeId] = 0;
                }
                else if (m_waitTime[nodeId] <
                         UtcThresholds::SCHED_WAIT_COUNTER_MAX) {
                    m_waitTime[nodeId]++;
                }
            }

            if (frameCriticalMinimumUnmet) {
                m_criticalMinimumShortageFrames++;
            }
            if (frameSurveillanceMinimumUnmet) {
                m_surveillanceMinimumShortageFrames++;
            }
            if (frameResourceShortage) {
                m_resourceShortageCount++;
            }
        }

        // 8. 业务数据（无）
        frame.dataLen = 0;
        frame.crc16 = 0;

        uint8_t buffer[BufferConfig::MAX_MESSAGE_SIZE];
        const uint8_t generatedCommandCount = frame.control.cmdCount;
        uint32_t len = frame.ToBuffer(buffer, sizeof(buffer));
        if (len > 0) {
            UnifiedFrame serializedFrame{};
            const bool parsed = serializedFrame.FromBuffer(buffer, len);
            const uint8_t serializedCommandCount =
                parsed ? serializedFrame.control.cmdCount : 0;

            m_totalGeneratedControlCommands += generatedCommandCount;
            m_totalSerializedControlCommands += serializedCommandCount;
            if (!parsed ||
                serializedCommandCount != generatedCommandCount) {
                m_controlCommandMismatchCount++;
                printf(
                    "[错误] 控制命令数量不一致: SF=%u 生成=%u 序列化=%u\n",
                    frame.header.superframeNum,
                    generatedCommandCount,
                    serializedCommandCount);
            }

            SendFrame(buffer, len);
            m_totalBeaconsSent++;
        }
    }

double CenterNode::CalculateSchedulingScore(uint16_t nodeId){
        double score = 0;
        // ===== 任务权重 =====
        TaskType task = TASK_IDLE;
        auto stateIt = g_uavStates.find(nodeId);
        if(stateIt != g_uavStates.end())
        {
            task = stateIt->second.taskSwitchPending
                ? stateIt->second.targetTask
                : stateIt->second.currentTask;
        }
        switch(task)
        {
            case TASK_COMMAND:
                score += UtcThresholds::SCHED_SCORE_COMMAND_WEIGHT;
                break;

            case TASK_SURVEILLANCE:
                score += UtcThresholds::SCHED_SCORE_SURVEILLANCE_WEIGHT;
                break;

            case TASK_RECONNAISSANCE:
                score += UtcThresholds::SCHED_SCORE_RECON_WEIGHT;
                break;

            default:
                break;
        }

        // ===== 链路质量 =====
        double snr = UtcThresholds::SCHED_SCORE_DEFAULT_SNR_DB;
        auto lqIt=g_linkQualities.find(nodeId);
        if(lqIt!=g_linkQualities.end() && lqIt->second.hasMeasuredSnr)
        {
            snr=lqIt->second.snr;
        }
        score += snr * UtcThresholds::SCHED_SCORE_SNR_WEIGHT;

        // ===== 队列：使用终端上报副本，不访问UAV对象内存 =====
        if (stateIt != g_uavStates.end())
        {
            score += stateIt->second.reportedPendingPackets *
                UtcThresholds::SCHED_SCORE_QUEUE_WEIGHT;
        }
        return score;
    }

uint32_t CenterNode::GetPendingTaskSwitchCount(){
        uint32_t count = 0;
        for (const auto& kv : g_uavStates) {
            if (kv.second.taskSwitchPending) count++;
        }
        return count;
    }

bool CenterNode::IsReportInsideGrant(
        const ResourceGrantRecord& grant,
        uint64_t reportTimeUs){
        if (!grant.valid || grant.startSlot == 0xFF ||
            grant.slotCount == 0 ||
            reportTimeUs < grant.superframeStartUs) {
            return false;
        }

        const uint64_t elapsedUs =
            reportTimeUs - grant.superframeStartUs;
        if (elapsedUs >=
            UtcThresholds::SCHED_SUPERFRAME_DURATION_US) {
            return false;
        }

        const uint16_t slotId = static_cast<uint16_t>(
            elapsedUs / UtcThresholds::SCHED_SLOT_DURATION_US);
        if (grant.distributedSlots) {
            const uint16_t stride = std::max<uint16_t>(
                1,
                UtcThresholds::SCHED_TOTAL_SLOTS / grant.slotCount);
            const uint16_t lastSlot = static_cast<uint16_t>(
                grant.startSlot + (grant.slotCount - 1) * stride);
            return slotId >= grant.startSlot &&
                   slotId <= lastSlot &&
                   (slotId - grant.startSlot) % stride == 0;
        }
        const uint16_t endSlot = static_cast<uint16_t>(
            grant.startSlot + grant.slotCount);
        return slotId >= grant.startSlot && slotId < endSlot;
    }

bool CenterNode::ShouldAdjustResources(uint16_t nodeId, double& outNewSnr){
        auto it = g_channelHistory.find(nodeId);
        if (it == g_channelHistory.end() || it->second.Size() < UtcThresholds::LINK_MONITOR_MIN_SAMPLES) {
            outNewSnr = UtcThresholds::LINK_MONITOR_RECOVERY_SNR_DB;
            return false;
        }

        auto& history = it->second;
        ChannelSample latest = history.GetLatest();

        double avgSnr = history.GetAverageSnr(UtcThresholds::LINK_MONITOR_AVERAGE_SAMPLES);
        double trend = history.GetSnrTrend();

        bool needAdjust = false;
        double targetSnr = avgSnr;
        const uint64_t nowUs = latest.timestampUs;
        LinkMonitorLogState& logState = m_linkMonitorLogStates[nodeId];

        if (avgSnr < UtcThresholds::LINK_MONITOR_LOW_SNR_DB) {
            needAdjust = true;
            targetSnr = UtcThresholds::LINK_MONITOR_RECOVERY_SNR_DB;
            if (!logState.lowSnrActive) {
                logState.lowSnrActive = true;
                logState.lowSnrStartUs = nowUs;
                logState.lastLogUs = nowUs;
                ++m_linkMonitorEntryLogs;
                printf("[信道监控] Node %u 进入低SNR状态: %.1fdB\n",
                       nodeId, avgSnr);
            }
            else if (nowUs >= logState.lastLogUs +
                                  UtcThresholds::LINK_MONITOR_LOG_INTERVAL_US) {
                logState.lastLogUs = nowUs;
                ++m_linkMonitorPeriodicLogs;
                printf("[信道监控] Node %u 持续低SNR: %.1fdB 持续%.3fs\n",
                       nodeId,
                       avgSnr,
                       static_cast<double>(nowUs - logState.lowSnrStartUs) /
                           1e6);
            }
            else {
                ++m_linkMonitorSuppressedLogs;
            }
        }
        else if (logState.lowSnrActive &&
                 avgSnr >= UtcThresholds::LINK_MONITOR_LOG_RECOVERY_SNR_DB) {
            logState.lowSnrActive = false;
            ++m_linkMonitorRecoveryLogs;
            printf("[信道监控] Node %u SNR恢复: %.1fdB 低SNR持续%.3fs\n",
                   nodeId,
                   avgSnr,
                   static_cast<double>(nowUs - logState.lowSnrStartUs) / 1e6);
        }

        if (trend < UtcThresholds::LINK_MONITOR_TREND_THRESHOLD &&
            avgSnr < UtcThresholds::LINK_MONITOR_TREND_GUARD_SNR_DB) {
            needAdjust = true;
            targetSnr = avgSnr +
                UtcThresholds::LINK_MONITOR_TREND_COMPENSATION_DB;
            //printf("[信道监控] Node %u SNR恶化: %.2f\n", nodeId, trend);
        }

        if (latest.fer > UtcThresholds::LINK_MONITOR_HIGH_FER_PERCENT) {
            needAdjust = true;
            //printf("[信道监控] Node %u FER过高: %.1f%%\n", nodeId, latest.fer);
        }

        outNewSnr = targetSnr;
        return needAdjust;
    }

bool CenterNode::ApplyResourceAdjustment(
        uint16_t nodeId,
        const ChannelSample& sample){

        bool adjusted = false;

        double timestamp =
            static_cast<double>(sample.timestampUs) / 1000.0;

        // 尝试调整发射功率
        auto result = DynamicPowerController::UpdatePower(
            nodeId,
            sample.snr,
            timestamp
        );

        if (result.first) {
            adjusted = true;

            // printf(
            //     "[自愈] Node %u 功率调整为 Level=%u\n",
            //     nodeId,
            //     result.second
            // );
        }

        // 毫米波或太赫兹链路恶化时切换到Sub-6 GHz
        if (sample.bandId == BAND_MMWAVE ||
            sample.bandId == BAND_THZ) {

            bool switched =
                s_bandManager.ForceSwitchNodeBand(
                    nodeId,
                    BAND_SUB6,
                    sample.timestampUs);

            if (switched) {
                adjusted = true;

                // printf(
                //     "[自愈] Node %u 频段切换为 Sub-6GHz\n",
                //     nodeId
                // );
            }
        }

        return adjusted;
    }

} // namespace utc
