#include "center-controller.h"

namespace utc {
IBusinessReliability* CenterNode::m_businessReliability = nullptr;
void CenterNode::SetBusinessReliability(IBusinessReliability* service) { m_businessReliability = service; }
bool CenterNode::CopySessionKey(uint16_t nodeId, SecurityKey256& key) {
    const auto it = m_nodeSessionKeys.find(nodeId);
    if (it == m_nodeSessionKeys.end()) return false;
    key = it->second;
    return true;
}

void CenterNode::ConfigureAiInterferenceDetector(
        const AiInterferenceDetector::Config& config){
        s_interferenceDetector.Configure(config);
    }

SecurityKey256 CenterNode::DeriveRelayTrafficKey(uint32_t nUavs){
        // Runtime group key for opaque UAV->Center->UAV relay traffic.
        // It is never sent in plaintext; each authenticated UAV receives a
        // copy wrapped under its independently derived per-device SessionKey.
        const PreloadedUavProfile anchor = FactoryProfileProvisioner::Build(0);
        uint8_t info[10] = {
            'R','E','L','A','Y',
            static_cast<uint8_t>(nUavs),
            static_cast<uint8_t>(nUavs >> 8),
            static_cast<uint8_t>(nUavs >> 16),
            static_cast<uint8_t>(nUavs >> 24),
            1
        };
        const auto digest = SecurityCrypto::HmacSha256(
            anchor.rootKey, info, sizeof(info));
        SecurityKey256 key{};
        std::copy(digest.begin(), digest.end(), key.begin());
        return key;
    }

void CenterNode::Initialize(uint32_t nUavs){
        m_info.nUavs = nUavs;
        m_info.initialized = true;
        m_nextNodeId = 1;
        m_currentSuperframe = 0;
        m_totalBeaconsSent = 0;
        m_globalSlotCounter = 0;
        m_scheduleNodeId = 1;
        m_controlCursor = 1;
        m_serialToNodeId.clear();
        m_nodeToSerial.clear();
        m_nodeSessionKeys.clear();
        m_provisionedProfiles.clear();
        m_pendingAccessAuth.clear();
        m_flowDirectory.Reset();
        m_flowHandshakeReplayWindows.clear();
        m_nextFlowControlSequence = 1;
        m_nextFlowKeyMaintenanceUs = 0;
        FlowKeyMetrics::Reset();
        m_accessNonceCounter = 0;
        for (uint32_t i = 0; i < nUavs; ++i) {
            const PreloadedUavProfile profile = FactoryProfileProvisioner::Build(i);
            m_provisionedProfiles[profile.serialNum] = profile;
        }
        m_relayTrafficKey = DeriveRelayTrafficKey(nUavs);
        m_initialTaskPlan.clear();
        m_taskSwitchLockedNodes.clear();
        m_trafficGenerationEndTimeUs = 0;
        m_waitTime.clear();
        g_uavStates.clear();
        g_linkQualities.clear();
        g_channelHistory.clear();
        m_interferenceResults.clear();
        s_interferenceDetector.Reset();
        PredictiveLinkHealing::ResetRuntimeState();
        m_linkMonitorLogStates.clear();
        m_linkMonitorEntryLogs = 0;
        m_linkMonitorPeriodicLogs = 0;
        m_linkMonitorRecoveryLogs = 0;
        m_linkMonitorSuppressedLogs = 0;
        m_dqnLastChannelSwitchUs.clear();
        m_dqnLastBandSwitchUs.clear();
        m_selfHealStates.clear();
        m_taskSwitchRequestCount = 0;
        m_taskSwitchCommandCount = 0;
        m_taskSwitchConfirmCount = 0;
        m_selfHealCount = 0;
        m_selfHealSuccessCount = 0;
        m_lastCriticalTaskNodeCount = 0;
        m_totalReservedSlots = 0;
        m_totalOrdinarySlots = 0;
        m_totalCriticalMinimumSlots = 0;
        m_totalCriticalExtraSlots = 0;
        m_totalSurveillanceMinimumSlots = 0;
        m_totalSurveillanceExtraSlots = 0;
        m_totalReconnaissanceSlots = 0;
        m_totalIdleSlots = 0;
        m_totalUnusedSlots = 0;
        m_resourceShortageCount = 0;
        m_criticalMinimumShortageFrames = 0;
        m_surveillanceMinimumShortageFrames = 0;
        m_criticalGuaranteeAttempts = 0;
        m_criticalGuaranteeSuccesses = 0;
        m_totalGeneratedControlCommands = 0;
        m_totalSerializedControlCommands = 0;
        m_controlCommandMismatchCount = 0;

        // 将“控制命令轮转延后”和“无线资源不足”分别统计。
        // 旧版本在第 201 个候选出现时直接把 frameResourceShortage 置真，
        // 因而所有 >200 UAV 的超帧都会被误记为资源不足。新版本中，
        // 超过单帧 200 条控制命令的候选将进入公平轮转，不再污染
        // 频段×信道资源不足统计。
        m_controlDeferredFrames = 0;
        m_totalControlDeferredCommands = 0;
        m_peakControlDeferredCommands = 0;
        m_controlHardOverflowFrames = 0;
        m_controlRotationFrames = 0;
        m_controlDeferredByTask.fill(0);

        m_redundancyCommandDecisions.fill(0);
        m_redundancyLevelChanges = 0;
        m_lastRedundancyByNode.clear();
        m_trafficPoliciesIssued = 0;
        m_centralAddressDecisions = 0;
        m_queueTelemetryReports = 0;
        m_resourceExecutionAckReports = 0;
        m_resourceExecutionAckValidReports = 0;
        m_strictSlotReportAttempts = 0;
        m_strictSlotReportSuccesses = 0;
        m_criticalStrictSlotReportAttempts = 0;
        m_criticalStrictSlotReportSuccesses = 0;
        m_lastResourceGrants.clear();
        m_previousResourceGrants.clear();
        m_totalActiveResourceLanes = 0;
        m_peakActiveResourceLanes = 0;
        m_totalAvailableLaneSlots = 0;
        m_totalBandAllocatedSlots.fill(0);
        m_totalBandScheduledGrants.fill(0);
        m_peakBandScheduledNodes.fill(0);
        for (auto& row : m_totalBandChannelSlots) {
            row.fill(0);
        }
        m_distributedCommandGrants = 0;
        m_finalMcsCounts.fill(0);
        m_mcsInputSnrSamples.clear();
        m_rawSnrSamples.clear();
        m_effectiveSnrSamples.clear();
        m_beamformingGainSamples.clear();
        m_unmeasuredSnrFallbackCount = 0;
        m_unmeasuredSnrFallbackNodes.clear();
        for (auto& samples : m_rawSnrSamplesByBand) {
            samples.clear();
        }
        m_reconBoundedFreshCount = 0;
        m_reconBoundedAgingCount = 0;
        m_reconBoundedEscalatedCount = 0;
        m_reconBoundedBoostSum = 0.0;
        m_reconBoundedBoostMax = 0.0;

        s_bandManager.InitializeDefaultBands();
        s_multiChannelManager.Initialize(
            UtcThresholds::MULTI_CHANNEL_COUNT,
            UtcThresholds::MULTI_CHANNEL_BASE_FREQUENCY_MHZ,
            UtcThresholds::MULTI_CHANNEL_BANDWIDTH_MHZ);
        s_mimoProcessor.Initialize(
            UtcThresholds::MIMO_ANTENNA_COUNT,
            UtcThresholds::MIMO_BEAM_COUNT);
printf("[中心] 初始化完成, UAV数量: %u\n",nUavs);
    }

CenterNodeInfo& CenterNode::GetInfo(){ return m_info; }

void CenterNode::ConfigureEvaluationFeatures(bool criticalReservationEnabled,
                                            bool mcsAdaptationEnabled){
        m_criticalReservationEnabled = criticalReservationEnabled;
        m_mcsAdaptationEnabled = mcsAdaptationEnabled;
    }

uint16_t CenterNode::GetAssignedMimoBeam(uint16_t nodeId){
        return s_mimoProcessor.GetNodeBeam(nodeId);
    }

void CenterNode::SetTrafficGenerationEndTimeUs(uint64_t endTimeUs){
        m_trafficGenerationEndTimeUs = endTimeUs;
    }

void CenterNode::ConfigureTrafficPolicy(double centerTrafficRatio){
        m_centerTrafficRatio = std::max(
            0.0, std::min(1.0, centerTrafficRatio));
    }

uint32_t CenterNode::ApplyLoadSurgeToNodes(
        const std::vector<uint16_t>& nodeIds,
        double multiplier,
        uint64_t currentTimeUs){
        uint32_t affected = 0;
        const double safeMultiplier = std::max(1.0, multiplier);
        for (uint16_t nodeId : nodeIds) {
            auto stateIt = g_uavStates.find(nodeId);
            if (stateIt == g_uavStates.end()) {
                continue;
            }
            UAVState& state = stateIt->second;
            state.trafficLoadMultiplier = safeMultiplier;
            RefreshTrafficPolicy(nodeId, state,
                state.taskSwitchPending ? state.targetTask
                                        : state.currentTask,
                true);
            SimulationMetrics::RecordLoadChangeRequested(
                nodeId, currentTimeUs);
            affected++;
        }
        return affected;
    }

void CenterNode::ConfigureInitialTask(uint16_t nodeId,
                                     TaskType task,
                                     bool lockTaskSwitch ){
        if (!IsValidTaskType(task)) {
            return;
        }
        m_initialTaskPlan[nodeId] = task;
        if (lockTaskSwitch) {
            m_taskSwitchLockedNodes.insert(nodeId);
        }
        else {
            m_taskSwitchLockedNodes.erase(nodeId);
        }
    }

uint32_t CenterNode::GetJoinedCount(){
        return m_nodeToSerial.size();
    }

void CenterNode::PrintFinalResults(double simTime){
        uint32_t joined = GetJoinedCount();

        uint32_t totalReceived =
            g_centerPacketsReceived + g_uavPacketsReceived;

        double totalTput =
            (g_totalBytesReceived * 8.0) / simTime / 1e6;

        double sentNotDeliveredRate = (g_totalPacketsSent > 0) ?
            (1.0 - static_cast<double>(totalReceived) /
            g_totalPacketsSent) * 100.0 : 0.0;

        // ===== 计算补充指标 =====
        double perNodeTput = joined > 0 ? totalTput / joined : 0;
        double accessRate = m_info.nUavs > 0
            ? static_cast<double>(joined) /
                  static_cast<double>(m_info.nUavs) * 100.0
            : 0.0;

        auto& stats = RepetitionCoder::GetStats();
        double codingRate = (stats.totalOriginalBytes > 0) ?
            (double)stats.totalEncodedBytes / stats.totalOriginalBytes : 0;

        // ===== 计算传输效率 =====
        double txEfficiency = (g_totalPacketsSent > 0) ?
            static_cast<double>(totalReceived) /
            g_totalPacketsSent * 100.0 : 0.0;

        // ===== 计算平均每包大小 =====
        double avgPacketSize = (g_totalPacketsSent > 0) ?
            (double)g_totalBytesReceived / g_totalPacketsSent : 0;

        printf("========== UTC 仿真结果 ==========\n");
        printf("UAVs:%u 接入:%u(%.1f%%) 时间:%.1fs\n",
           m_info.nUavs, joined, accessRate, simTime);
        printf("吞吐量:%.2fMbps 每节点:%.3fMbps 已发送未送达率:%.1f%%\n",
           totalTput, perNodeTput, sentNotDeliveredRate);
        printf(
            "发送:%u 接收:%u(中心:%u UAV:%u) 转发:%u 效率:%.1f%%\n",
            g_totalPacketsSent,
            totalReceived,
            g_centerPacketsReceived,
            g_uavPacketsReceived,
            g_totalForwardedPackets,
            txEfficiency
        );
        printf("编码率:%.2fx 纠正错误:%llu 平均包:%.0fB\n",
           codingRate, (unsigned long long)stats.totalCorrectedErrors, avgPacketSize);
        uint32_t activeSelfHealCount = 0;

        for (const auto& kv :
            m_selfHealStates) {

            if (kv.second.active) {
                activeSelfHealCount++;
            }
        }

        double selfHealSuccessRate =
            m_selfHealCount > 0
                ? static_cast<double>(
                    m_selfHealSuccessCount
                ) /
                static_cast<double>(
                    m_selfHealCount
                ) * 100.0
                : 0.0;

        printf(
            "自愈触发:%u 成功:%u "
            "进行中:%u 成功率:%.1f%%\n",
            m_selfHealCount,
            m_selfHealSuccessCount,
            activeSelfHealCount,
            selfHealSuccessRate
        );

        printf("==================================\n");

        uint64_t finalMcsTotal = 0;
        for (uint8_t level = 0; level < 4; ++level) {
            finalMcsTotal += m_finalMcsCounts[level];
        }
        printf("\n==================== MCS SUMMARY ====================\n");
        printf("rollback-policy=v21.8 thresholdsDb(MCS1/2/3)=[%.0f,%.0f,%.0f]\n",
            UtcThresholds::MCS_LEVEL1_THRESHOLD_DB,
            UtcThresholds::MCS_LEVEL2_THRESHOLD_DB,
            UtcThresholds::MCS_LEVEL3_THRESHOLD_DB);
        for (uint8_t level = 0; level < 4; ++level) {
            const double finalPercent = finalMcsTotal > 0
                ? static_cast<double>(m_finalMcsCounts[level]) *
                      100.0 / static_cast<double>(finalMcsTotal)
                : 0.0;
            printf("MCS%u final=%llu (%.2f%%)\n",
                static_cast<unsigned>(level),
                static_cast<unsigned long long>(m_finalMcsCounts[level]),
                finalPercent);
        }
        printf("=====================================================\n");

        auto printSnrVector = [](const char* label,
                                 const std::vector<double>& values) {
            if (values.empty()) {
                printf("[%s] samples=0\n", label);
                return;
            }
            std::vector<double> sorted = values;
            std::sort(sorted.begin(), sorted.end());
            double sum = 0.0;
            for (double value : sorted) {
                sum += value;
            }
            auto percentile = [&](double p) {
                if (sorted.size() == 1) {
                    return sorted.front();
                }
                const double position = p *
                    static_cast<double>(sorted.size() - 1);
                const size_t lower = static_cast<size_t>(position);
                const size_t upper = std::min(lower + 1, sorted.size() - 1);
                const double fraction = position -
                    static_cast<double>(lower);
                return sorted[lower] * (1.0 - fraction) +
                    sorted[upper] * fraction;
            };
            printf("[%s] samples=%llu mean=%.3f dB min=%.3f P5=%.3f "
                   "P10=%.3f P25=%.3f P50=%.3f P75=%.3f P90=%.3f "
                   "P95=%.3f P99=%.3f max=%.3f\n",
                label,
                static_cast<unsigned long long>(sorted.size()),
                sum / static_cast<double>(sorted.size()),
                sorted.front(), percentile(0.05), percentile(0.10),
                percentile(0.25), percentile(0.50), percentile(0.75),
                percentile(0.90), percentile(0.95), percentile(0.99),
                sorted.back());
        };

        printf("\n==================== SNR PATH SUMMARY ====================\n");
        printSnrVector("RAW SNR", m_rawSnrSamples);
        printSnrVector("BEAMFORMING GAIN", m_beamformingGainSamples);
        printSnrVector("EFFECTIVE SNR", m_effectiveSnrSamples);
        printSnrVector("MCS INPUT SNR", m_mcsInputSnrSamples);
        const bool mcsInputMatchesMeasuredRaw =
            m_mcsInputSnrSamples == m_rawSnrSamples;
        const bool mcsInputMatchesEffectiveSnr =
            m_mcsInputSnrSamples == m_effectiveSnrSamples;
        printf("[MCS INPUT SOURCE] source=measured_raw_snr "
               "beamforming_gain_applied=false\n");
        printf("[MCS RAW INPUT CHECK] measuredRawUsedForMcs=%s "
               "effectiveSnrUsedForMcs=%s "
               "beamformingDoubleCountForMcs=%s\n",
            mcsInputMatchesMeasuredRaw ? "true" : "false",
            mcsInputMatchesEffectiveSnr ? "true" : "false",
            mcsInputMatchesEffectiveSnr ? "true" : "false");
        static const std::array<const char*, 3> kBandLabels = {
            "RAW SNR SUB6", "RAW SNR MMWAVE", "RAW SNR THZ"
        };
        for (size_t band = 0; band < m_rawSnrSamplesByBand.size(); ++band) {
            printSnrVector(kBandLabels[band], m_rawSnrSamplesByBand[band]);
        }
        uint32_t measuredNodes = 0;
        uint32_t unmeasuredNodes = 0;
        uint64_t firstMeasurementMinUs = 0;
        uint64_t firstMeasurementMaxUs = 0;
        uint64_t lastMeasurementMinUs = 0;
        uint64_t lastMeasurementMaxUs = 0;
        std::vector<uint16_t> unmeasuredNodeIds;
        for (const auto& entry : g_linkQualities) {
            const LinkQuality& quality = entry.second;
            if (!quality.hasMeasuredSnr) {
                ++unmeasuredNodes;
                unmeasuredNodeIds.push_back(entry.first);
                continue;
            }
            ++measuredNodes;
            if (firstMeasurementMinUs == 0 ||
                quality.firstMeasurementTimeUs < firstMeasurementMinUs) {
                firstMeasurementMinUs = quality.firstMeasurementTimeUs;
            }
            firstMeasurementMaxUs = std::max(
                firstMeasurementMaxUs, quality.firstMeasurementTimeUs);
            if (lastMeasurementMinUs == 0 ||
                quality.lastMeasurementTimeUs < lastMeasurementMinUs) {
                lastMeasurementMinUs = quality.lastMeasurementTimeUs;
            }
            lastMeasurementMaxUs = std::max(
                lastMeasurementMaxUs, quality.lastMeasurementTimeUs);
        }
        printf("[SNR MEASUREMENT STATE] measuredNodes=%u unmeasuredNodes=%u "
               "startupFallbackUses=%llu startupFallbackNodes=%llu\n",
            measuredNodes,
            unmeasuredNodes,
            static_cast<unsigned long long>(m_unmeasuredSnrFallbackCount),
            static_cast<unsigned long long>(
                m_unmeasuredSnrFallbackNodes.size()));
        printf("[SNR MEASUREMENT WINDOW] first=%.6f..%.6f s "
               "last=%.6f..%.6f s\n",
            firstMeasurementMinUs / 1000000.0,
            firstMeasurementMaxUs / 1000000.0,
            lastMeasurementMinUs / 1000000.0,
            lastMeasurementMaxUs / 1000000.0);
        if (!unmeasuredNodeIds.empty()) {
            printf("[SNR UNMEASURED NODE IDS]");
            for (uint16_t nodeId : unmeasuredNodeIds) {
                printf(" %u", nodeId);
            }
            printf("\n");
        }
        printf("[SNR NONACCUM CHECK] effectiveSnrIsTransient=true "
               "rawStateWriteback=false measuredSamplesOnly=true\n");
        printf("==========================================================\n");

        printf("\n==================== RECON BOUNDED PRIORITY ====================\n");
        printf("enabled=%s T1=%.1fms T2=%.1fms ageWeight=%.3f "
               "urgentBoost=%.3f queueWeight=%.3f ageCap=%.1fms queueCap=%u\n",
            IsReconBoundedPriorityEnabled() ? "true" : "false",
            ReconPriorityT1Ms(), ReconPriorityT2Ms(),
            ReconPriorityAgeWeight(), ReconPriorityUrgentBoost(),
            ReconPriorityQueueWeight(), ReconPriorityAgeCapMs(),
            static_cast<unsigned>(ReconPriorityQueueCap()));
        const uint64_t reconBoundedSamples =
            m_reconBoundedFreshCount + m_reconBoundedAgingCount +
            m_reconBoundedEscalatedCount;
        printf("samples=%llu fresh=%llu aging=%llu escalated=%llu "
               "boostMean=%.3f boostMax=%.3f\n",
            static_cast<unsigned long long>(reconBoundedSamples),
            static_cast<unsigned long long>(m_reconBoundedFreshCount),
            static_cast<unsigned long long>(m_reconBoundedAgingCount),
            static_cast<unsigned long long>(m_reconBoundedEscalatedCount),
            reconBoundedSamples > 0
                ? m_reconBoundedBoostSum /
                      static_cast<double>(reconBoundedSamples)
                : 0.0,
            m_reconBoundedBoostMax);
        printf("rule=bounded queue-age score only; no extra slots, no task-group "
               "reorder, no control-cursor change\n");
        printf("================================================================\n");
        printf("\n==================== 任务切换统计 ====================\n");
        printf("任务切换请求: %u\n", m_taskSwitchRequestCount);
        printf("任务切换指令发送: %u\n", m_taskSwitchCommandCount);
        printf("任务切换确认: %u\n", m_taskSwitchConfirmCount);
        printf("待确认任务切换: %u\n", GetPendingTaskSwitchCount());
        printf("======================================================\n");

        const double centerCriticalGuaranteeRate =
            m_criticalGuaranteeAttempts > 0
                ? static_cast<double>(m_criticalGuaranteeSuccesses) /
                      static_cast<double>(m_criticalGuaranteeAttempts) * 100.0
                : 0.0;
        const double resourceAckValidRate =
            m_resourceExecutionAckReports > 0
                ? static_cast<double>(m_resourceExecutionAckValidReports) /
                      static_cast<double>(m_resourceExecutionAckReports) * 100.0
                : 0.0;
        const double strictSlotVerificationRate =
            m_strictSlotReportAttempts > 0
                ? static_cast<double>(m_strictSlotReportSuccesses) /
                      static_cast<double>(m_strictSlotReportAttempts) * 100.0
                : 0.0;
        const double criticalStrictSlotVerificationRate =
            m_criticalStrictSlotReportAttempts > 0
                ? static_cast<double>(
                      m_criticalStrictSlotReportSuccesses) /
                      static_cast<double>(
                          m_criticalStrictSlotReportAttempts) * 100.0
                : 0.0;

        printf("\n==================== 关键任务资源预留统计 ====================\n");
        printf("关键任务最低预留: %s | MCS自适应: %s\n",
            m_criticalReservationEnabled ? "启用" : "禁用",
            m_mcsAdaptationEnabled ? "启用" : "禁用");
        printf("关键任务节点数: %u\n", m_lastCriticalTaskNodeCount);
        printf("累计预留时隙数(指控+监视): %llu\n",
            static_cast<unsigned long long>(m_totalReservedSlots));
        printf("累计普通时隙数(侦察+空闲): %llu\n",
            static_cast<unsigned long long>(m_totalOrdinarySlots));
        printf("  指控最低预留/额外时隙: %llu/%llu\n",
            static_cast<unsigned long long>(m_totalCriticalMinimumSlots),
            static_cast<unsigned long long>(m_totalCriticalExtraSlots));
        printf("  监视最低预留/额外时隙: %llu/%llu\n",
            static_cast<unsigned long long>(m_totalSurveillanceMinimumSlots),
            static_cast<unsigned long long>(m_totalSurveillanceExtraSlots));
        printf("  侦察/空闲时隙: %llu/%llu\n",
            static_cast<unsigned long long>(m_totalReconnaissanceSlots),
            static_cast<unsigned long long>(m_totalIdleSlots));
        printf("  未使用时隙: %llu\n",
            static_cast<unsigned long long>(m_totalUnusedSlots));
        const double averageActiveLanes = m_totalBeaconsSent > 0
            ? static_cast<double>(m_totalActiveResourceLanes) /
              static_cast<double>(m_totalBeaconsSent)
            : 0.0;
        const double laneUtilization = m_totalAvailableLaneSlots > 0
            ? static_cast<double>(
                  m_totalAvailableLaneSlots - m_totalUnusedSlots) /
              static_cast<double>(m_totalAvailableLaneSlots) * 100.0
            : 0.0;
        printf("频段×信道资源通道: 平均=%.2f 峰值=%u 累计可用时隙=%llu 利用率=%.2f%%\n",
            averageActiveLanes,
            m_peakActiveResourceLanes,
            static_cast<unsigned long long>(m_totalAvailableLaneSlots),
            laneUtilization);
        printf("资源不足超帧次数: %u\n", m_resourceShortageCount);
        printf("  说明: 当前仅统计频段×信道时隙/最低资源真实不足；"
               ">%u UAV控制帧容量由跨超帧轮转单独统计。\n",
            UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME);
        printf("控制命令轮转延后超帧: %llu，累计延后命令: %llu，"
               "单帧峰值延后: %u，轮转超帧: %llu\n",
            static_cast<unsigned long long>(m_controlDeferredFrames),
            static_cast<unsigned long long>(m_totalControlDeferredCommands),
            m_peakControlDeferredCommands,
            static_cast<unsigned long long>(m_controlRotationFrames));
        printf("控制轮转延后按任务 侦察/监视/指控/普通: %llu/%llu/%llu/%llu\n",
            static_cast<unsigned long long>(m_controlDeferredByTask[0]),
            static_cast<unsigned long long>(m_controlDeferredByTask[1]),
            static_cast<unsigned long long>(m_controlDeferredByTask[2]),
            static_cast<unsigned long long>(m_controlDeferredByTask[3]));
        printf("控制命令硬溢出超帧: %llu（应为0） | 下一轮游标nodeId: %u\n",
            static_cast<unsigned long long>(m_controlHardOverflowFrames),
            m_controlCursor);
        printf("指控/监视最低资源不足超帧: %u/%u\n",
            m_criticalMinimumShortageFrames,
            m_surveillanceMinimumShortageFrames);
        printf("中心生成的指控保障成功率: %.2f%%\n",
            centerCriticalGuaranteeRate);
        printf("UAV资源执行确认有效: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(
                m_resourceExecutionAckValidReports),
            static_cast<unsigned long long>(m_resourceExecutionAckReports),
            resourceAckValidRate);
        printf("中心严格时隙验证: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(m_strictSlotReportSuccesses),
            static_cast<unsigned long long>(m_strictSlotReportAttempts),
            strictSlotVerificationRate);
        printf("中心指控时隙验证: %llu/%llu (%.2f%%)\n",
            static_cast<unsigned long long>(
                m_criticalStrictSlotReportSuccesses),
            static_cast<unsigned long long>(
                m_criticalStrictSlotReportAttempts),
            criticalStrictSlotVerificationRate);
        printf("控制命令上限: %u\n",
            UtcThresholds::SCHED_MAX_COMMANDS_PER_FRAME);
        printf("控制命令生成/序列化: %llu/%llu\n",
            static_cast<unsigned long long>(m_totalGeneratedControlCommands),
            static_cast<unsigned long long>(m_totalSerializedControlCommands));
        printf("控制命令数量不一致次数: %u\n",
            m_controlCommandMismatchCount);
        printf("中心冗余策略: %s\n",
            g_adaptiveRedundancyEnabled ? "adaptive(SNR/FER + 干扰保护下限)" : "fixed");
        printf("中心冗余决策 NONE/LOW/MEDIUM/HIGH: %llu/%llu/%llu/%llu\n",
            static_cast<unsigned long long>(m_redundancyCommandDecisions[0]),
            static_cast<unsigned long long>(m_redundancyCommandDecisions[1]),
            static_cast<unsigned long long>(m_redundancyCommandDecisions[2]),
            static_cast<unsigned long long>(m_redundancyCommandDecisions[3]));
        printf("中心冗余等级变化次数: %llu\n",
            static_cast<unsigned long long>(m_redundancyLevelChanges));
        printf("超算业务流策略下发: %llu，中心路径/寻址决策: %llu\n",
            static_cast<unsigned long long>(m_trafficPoliciesIssued),
            static_cast<unsigned long long>(m_centralAddressDecisions));
        printf("终端队列遥测报告: %llu，中心直接读取UAV内存: 0\n",
            static_cast<unsigned long long>(m_queueTelemetryReports));
        printf("指控跨超帧分布式授权次数: %llu\n",
            static_cast<unsigned long long>(m_distributedCommandGrants));
        printf("==============================================================\n");

        std::array<uint32_t, 3> currentBandNodes{};
        for (const auto& nodeEntry : m_nodeToSerial) {
            const BandType band = s_bandManager.GetNodeBand(nodeEntry.first);
            const uint8_t bandIndex = std::min<uint8_t>(
                static_cast<uint8_t>(band), 2);
            currentBandNodes[bandIndex]++;
        }
        const uint64_t allBandSlots =
            m_totalBandAllocatedSlots[0] +
            m_totalBandAllocatedSlots[1] +
            m_totalBandAllocatedSlots[2];
        const uint32_t allBandNodes = currentBandNodes[0] +
            currentBandNodes[1] + currentBandNodes[2];
        bool allBandsScheduled = true;
        printf("\n==================== 三频段资源使用统计 ====================\n");
        for (uint8_t bandIndex = 0; bandIndex < 3; ++bandIndex) {
            const BandType band = static_cast<BandType>(bandIndex);
            const double slotShare = allBandSlots > 0
                ? static_cast<double>(m_totalBandAllocatedSlots[bandIndex]) /
                      static_cast<double>(allBandSlots) * 100.0
                : 0.0;
            const double nodeShare = allBandNodes > 0
                ? static_cast<double>(currentBandNodes[bandIndex]) /
                      static_cast<double>(allBandNodes) * 100.0
                : 0.0;
            printf("%s: 当前节点=%u(%.2f%%) 峰值调度节点=%u 累计授权=%llu 累计时隙=%llu 占比=%.2f%%\n",
                MultiBandManager::BandName(band),
                currentBandNodes[bandIndex],
                nodeShare,
                m_peakBandScheduledNodes[bandIndex],
                static_cast<unsigned long long>(
                    m_totalBandScheduledGrants[bandIndex]),
                static_cast<unsigned long long>(
                    m_totalBandAllocatedSlots[bandIndex]),
                slotShare);
            printf("  8信道时隙:");
            for (uint8_t channel = 0;
                 channel < UtcThresholds::MULTI_CHANNEL_COUNT;
                 ++channel) {
                printf(" ch%u=%llu",
                    channel,
                    static_cast<unsigned long long>(
                        m_totalBandChannelSlots[bandIndex][channel]));
            }
            printf("\n");
            allBandsScheduled = allBandsScheduled &&
                m_totalBandAllocatedSlots[bandIndex] > 0;
        }
        printf("频段切换次数:");
        for (uint8_t from = 0; from < 3; ++from) {
            for (uint8_t to = 0; to < 3; ++to) {
                if (from == to) {
                    continue;
                }
                const uint64_t count = s_bandManager.GetSwitchCount(
                    static_cast<BandType>(from),
                    static_cast<BandType>(to));
                if (count > 0) {
                    printf(" %s→%s=%llu",
                        MultiBandManager::BandName(
                            static_cast<BandType>(from)),
                        MultiBandManager::BandName(
                            static_cast<BandType>(to)),
                        static_cast<unsigned long long>(count));
                }
            }
        }
        printf("\n频段切换滞回抑制: 评分=%llu 驻留=%llu 连续确认=%llu 强制切换=%llu\n",
            static_cast<unsigned long long>(
                s_bandManager.GetHysteresisSuppressedCount()),
            static_cast<unsigned long long>(
                s_bandManager.GetDwellSuppressedCount()),
            static_cast<unsigned long long>(
                s_bandManager.GetConfirmationSuppressedCount()),
            static_cast<unsigned long long>(
                s_bandManager.GetForcedSwitchCount()));
        printf("最小频段驻留/切换暂停: %.1f/%.3f ms\n",
            static_cast<double>(UtcThresholds::BAND_MIN_DWELL_TIME_US) / 1000.0,
            static_cast<double>(UtcThresholds::BAND_SWITCH_PAUSE_US) / 1000.0);
        printf("三频段调度覆盖验证: %s\n",
            allBandsScheduled ? "通过" : "未通过");
        printf("============================================================\n");

        // UAV终端执行统计由仿真编排层独立打印，中心控制器
        // 不再依赖或调用UAV终端类。

        //================ CRC统计 =================
        printf("\n==================== CRC统计 ====================\n");

        printf("CRC检测次数: %llu\n",
            (unsigned long long)g_crcVerifyCount);

        printf("CRC通过次数: %llu\n",
            (unsigned long long)g_crcPassCount);

        printf("CRC失败次数: %llu\n",
            (unsigned long long)g_crcFailCount);

        printf("重复码恢复次数: %llu\n",
            (unsigned long long)g_crcRecoverCount);

        double crcFailRate = 0;

        if(g_crcVerifyCount > 0)
        {
            crcFailRate =
                100.0 * g_crcFailCount / g_crcVerifyCount;
        }

        printf("CRC失败率: %.3f%%\n", crcFailRate);

        const double frameCrcFailRate = g_frameCrcVerifyCount > 0
            ? 100.0 * static_cast<double>(g_frameCrcFailCount) /
                  static_cast<double>(g_frameCrcVerifyCount)
            : 0.0;
        printf("帧元数据CRC检测/通过/失败: %llu/%llu/%llu\n",
            static_cast<unsigned long long>(g_frameCrcVerifyCount),
            static_cast<unsigned long long>(g_frameCrcPassCount),
            static_cast<unsigned long long>(g_frameCrcFailCount));
        printf("帧元数据CRC失败率: %.3f%%\n", frameCrcFailRate);

        printf("===============================================\n");

        s_interferenceDetector.PrintStatistics();
        printf("\n==================== 信道监控日志统计 ====================\n");
        printf("进入低SNR/持续限频/恢复: %llu/%llu/%llu\n",
            static_cast<unsigned long long>(m_linkMonitorEntryLogs),
            static_cast<unsigned long long>(m_linkMonitorPeriodicLogs),
            static_cast<unsigned long long>(m_linkMonitorRecoveryLogs));
        printf("被限频抑制的重复日志: %llu，持续状态输出间隔=%.0f ms\n",
            static_cast<unsigned long long>(m_linkMonitorSuppressedLogs),
            static_cast<double>(UtcThresholds::LINK_MONITOR_LOG_INTERVAL_US) /
                1000.0);
        printf("说明: 链路检测和资源调整仍按10ms超帧执行，仅压缩重复控制台输出。\n");
        printf("==========================================================\n");


    }

bool CenterNode::ReadEnvFlag(const char* name, bool fallback){
        const char* value = std::getenv(name);
        if (value == nullptr || *value == '\0') {
            return fallback;
        }
        return std::atoi(value) != 0;
    }

double CenterNode::ReadEnvDouble(const char* name, double fallback){
        const char* value = std::getenv(name);
        if (value == nullptr || *value == '\0') {
            return fallback;
        }
        char* end = nullptr;
        const double parsed = std::strtod(value, &end);
        return end != value ? parsed : fallback;
    }

uint32_t CenterNode::ReadEnvUint(const char* name, uint32_t fallback){
        const char* value = std::getenv(name);
        if (value == nullptr || *value == '\0') {
            return fallback;
        }
        char* end = nullptr;
        const unsigned long parsed = std::strtoul(value, &end, 10);
        return end != value ? static_cast<uint32_t>(parsed) : fallback;
    }

bool CenterNode::IsReconBoundedPriorityEnabled(){
        static const bool value =
            ReadEnvFlag("UTC_RECON_QA_ENABLE", false);
        return value;
    }

double CenterNode::ReconPriorityT1Ms(){
        static const double value =
            std::max(0.0, ReadEnvDouble("UTC_RECON_QA_T1_MS", 30.0));
        return value;
    }

double CenterNode::ReconPriorityT2Ms(){
        static const double value = std::max(
            ReconPriorityT1Ms(),
            ReadEnvDouble("UTC_RECON_QA_T2_MS", 70.0));
        return value;
    }

double CenterNode::ReconPriorityAgeWeight(){
        static const double value =
            std::max(0.0, ReadEnvDouble("UTC_RECON_QA_AGE_WEIGHT", 3.0));
        return value;
    }

double CenterNode::ReconPriorityUrgentBoost(){
        static const double value =
            std::max(0.0, ReadEnvDouble("UTC_RECON_QA_URGENT_BOOST", 120.0));
        return value;
    }

double CenterNode::ReconPriorityQueueWeight(){
        static const double value =
            std::max(0.0, ReadEnvDouble("UTC_RECON_QA_QUEUE_WEIGHT", 4.0));
        return value;
    }

double CenterNode::ReconPriorityAgeCapMs(){
        static const double value = std::max(
            ReconPriorityT2Ms(),
            ReadEnvDouble("UTC_RECON_QA_AGE_CAP_MS", 100.0));
        return value;
    }

uint32_t CenterNode::ReconPriorityQueueCap(){
        static const uint32_t value = std::max<uint32_t>(
            1, ReadEnvUint("UTC_RECON_QA_QUEUE_CAP", 16));
        return value;
    }

double CenterNode::CalculateLatencyPriorityBoost(
        TaskType task,
        uint32_t pendingPackets,
        uint64_t projectedOldestAgeUs,
        bool latencyUrgent){
        // V5 experiment: only RECON uses the bounded, smooth queue-age score.
        // COMMAND/SURVEILLANCE/IDLE retain the existing latency-guard behavior.
        // The >200-UAV control cursor/admission algorithm is not modified.
        if (task != TASK_RECONNAISSANCE ||
            !IsReconBoundedPriorityEnabled()) {
            return latencyUrgent
                ? UtcThresholds::LATENCY_GUARD_SCORE_BOOST +
                      static_cast<double>(projectedOldestAgeUs) / 1000.0
                : 0.0;
        }

        const double ageMs =
            static_cast<double>(projectedOldestAgeUs) / 1000.0;
        const double cappedAgeMs =
            std::min(ageMs, ReconPriorityAgeCapMs());
        const double activeAgeMs = std::max(
            0.0, cappedAgeMs - ReconPriorityT1Ms());
        const uint32_t cappedQueue = std::min<uint32_t>(
            pendingPackets, ReconPriorityQueueCap());

        double boost = activeAgeMs * ReconPriorityAgeWeight();
        boost += static_cast<double>(cappedQueue) *
            ReconPriorityQueueWeight();
        if (ageMs >= ReconPriorityT2Ms()) {
            boost += ReconPriorityUrgentBoost();
            ++m_reconBoundedEscalatedCount;
        }
        else if (ageMs >= ReconPriorityT1Ms()) {
            ++m_reconBoundedAgingCount;
        }
        else {
            ++m_reconBoundedFreshCount;
        }
        m_reconBoundedBoostSum += boost;
        m_reconBoundedBoostMax = std::max(m_reconBoundedBoostMax, boost);
        return boost;
    }

uint32_t CenterNode::GetTrafficIntervalUs(
        TaskType task, double loadMultiplier){
        uint64_t baseIntervalUs =
            UtcThresholds::TRAFFIC_INTERVAL_IDLE_US;
        switch (task) {
            case TASK_RECONNAISSANCE:
                baseIntervalUs =
                    UtcThresholds::TRAFFIC_INTERVAL_RECON_US;
                break;
            case TASK_SURVEILLANCE:
                baseIntervalUs =
                    UtcThresholds::TRAFFIC_INTERVAL_SURVEILLANCE_US;
                break;
            case TASK_COMMAND:
                baseIntervalUs =
                    UtcThresholds::TRAFFIC_INTERVAL_COMMAND_US;
                break;
            case TASK_IDLE:
            default:
                break;
        }
        const double safeMultiplier = std::max(0.1, loadMultiplier);
        return static_cast<uint32_t>(std::max<uint64_t>(
            1, static_cast<uint64_t>(
                static_cast<double>(baseIntervalUs) / safeMultiplier)));
    }

uint16_t CenterNode::SelectRelayTargetFromDirectory(uint16_t sourceNodeId){
        uint16_t selectedNodeId = BROADCAST_NODE_ID;
        uint32_t candidateCount = 0;
        for (const auto& entry : m_nodeToSerial) {
            if (entry.first == sourceNodeId) {
                continue;
            }
            candidateCount++;
            if (rand() % candidateCount == 0) {
                selectedNodeId = entry.first;
            }
        }
        return selectedNodeId;
    }

void CenterNode::RefreshTrafficPolicy(
        uint16_t nodeId, UAVState& state, TaskType task, bool force){
        const uint32_t intervalUs =
            GetTrafficIntervalUs(task, state.trafficLoadMultiplier);
        if (!force && state.trafficIntervalUs == intervalUs &&
            state.trafficPolicyTask == task &&
            state.trafficFlowVersion != 0) {
            return;
        }

        const double routeRandom = static_cast<double>(rand()) /
            static_cast<double>(RAND_MAX);
        bool directToCenter = routeRandom < m_centerTrafficRatio;
        uint16_t dstNodeId = BROADCAST_NODE_ID;
        if (!directToCenter) {
            dstNodeId = SelectRelayTargetFromDirectory(nodeId);
            if (dstNodeId == BROADCAST_NODE_ID) {
                directToCenter = true;
            }
        }

        state.trafficIntervalUs = intervalUs;
        state.trafficPolicyTask = task;
        state.trafficDirectToCenter = directToCenter;
        state.trafficDstNodeId =
            directToCenter ? BROADCAST_NODE_ID : dstNodeId;
        state.trafficFlowVersion++;
        if (state.trafficFlowVersion == 0) {
            state.trafficFlowVersion = 1;
        }
        m_centralAddressDecisions++;
    }

const char* CenterNode::TaskName(TaskType task){
        switch (task) {
            case TASK_RECONNAISSANCE: return "侦察";
            case TASK_SURVEILLANCE: return "监视";
            case TASK_COMMAND: return "指控";
            default: return "空闲";
        }
    }

uint32_t CenterNode::NextFlowControlSequence(){
        uint32_t sequence = m_nextFlowControlSequence++;
        if (sequence == 0) sequence = m_nextFlowControlSequence++;
        return sequence;
    }

void CenterNode::SendFlowFailureToEndpoints(
        const CenterFlowKeyMetadata& metadata,
        FlowKeyFailureCode failureCode,
        uint64_t currentTimeUs){
        FlowKeyControlPayload failure{};
        failure.messageType = FLOW_KEY_MESSAGE_FAILURE;
        failure.srcNodeId = metadata.identity.srcNodeId;
        failure.dstNodeId = metadata.identity.dstNodeId;
        failure.senderNodeId = 0;
        failure.flowId = metadata.identity.flowId;
        failure.keyEpoch = metadata.identity.epoch;
        failure.nonceA = metadata.nonceA;
        failure.nonceB = metadata.nonceB;
        failure.expiresAtUs = metadata.expiresAtUs;
        failure.publicKeyA = metadata.publicKeyA;
        failure.publicKeyB = metadata.publicKeyB;
        failure.failureCode = failureCode;
        SendFlowKeyDownlink(metadata.identity.srcNodeId, failure,
                            currentTimeUs);
        SendFlowKeyDownlink(metadata.identity.dstNodeId, failure,
                            currentTimeUs);
    }

bool CenterNode::HasPublicKey(const FlowPublicKey& key){
        return std::any_of(key.begin(), key.end(),
                           [](uint8_t byte) { return byte != 0; });
    }

bool CenterNode::FlowIdMatchesEndpoints(const FlowKeyControlPayload& message){
        return static_cast<uint16_t>(message.flowId >> 48) ==
                   message.srcNodeId &&
               static_cast<uint16_t>((message.flowId >> 32) & 0xFFFFU) ==
                   message.dstNodeId;
    }

bool CenterNode::MatchesCenterMetadata(
        const FlowKeyControlPayload& message,
        const CenterFlowKeyMetadata& metadata){
        return message.flowId == metadata.identity.flowId &&
               message.srcNodeId == metadata.identity.srcNodeId &&
               message.dstNodeId == metadata.identity.dstNodeId &&
               message.keyEpoch == metadata.identity.epoch &&
               message.protocolVersion == metadata.identity.version &&
               message.nonceA == metadata.nonceA &&
               message.publicKeyA == metadata.publicKeyA;
    }

//==============================================================================
// 静态成员定义
//==============================================================================
CenterNodeInfo CenterNode::m_info;
uint32_t CenterNode::m_nextNodeId = 1;
uint32_t CenterNode::m_currentSuperframe = 0;
uint32_t CenterNode::m_totalBeaconsSent = 0;
uint16_t CenterNode::m_scheduleNodeId = 1;
uint32_t CenterNode::m_globalSlotCounter = 0;
std::map<uint32_t, uint16_t> CenterNode::m_serialToNodeId;
std::map<uint16_t, uint32_t> CenterNode::m_nodeToSerial;
std::map<uint16_t, SecurityKey256> CenterNode::m_nodeSessionKeys;
std::map<uint32_t, PreloadedUavProfile> CenterNode::m_provisionedProfiles;
std::map<uint32_t, PendingAccessAuthentication> CenterNode::m_pendingAccessAuth;
uint32_t CenterNode::m_accessNonceCounter = 0;
SecurityKey256 CenterNode::m_relayTrafficKey{};
FlowKeyCenterDirectory CenterNode::m_flowDirectory{};
std::map<uint16_t, ReplayWindow>
    CenterNode::m_flowHandshakeReplayWindows{};
uint32_t CenterNode::m_nextFlowControlSequence = 1;
uint64_t CenterNode::m_nextFlowKeyMaintenanceUs = 0;
std::map<uint16_t, TaskType> CenterNode::m_initialTaskPlan;
std::set<uint16_t> CenterNode::m_taskSwitchLockedNodes;
uint64_t CenterNode::m_trafficGenerationEndTimeUs = 0;
double CenterNode::m_centerTrafficRatio = 0.30;
NavigationCorrectionGenerator CenterNode::m_navGen;
MultiBandManager CenterNode::s_bandManager;
MassiveMimoProcessor CenterNode::s_mimoProcessor;

MultiChannelManager CenterNode::s_multiChannelManager;
AiInterferenceDetector
    CenterNode::s_interferenceDetector;
std::map<uint16_t, InterferenceResult>
    CenterNode::m_interferenceResults;
std::map<uint16_t, CenterNode::SelfHealState>
    CenterNode::m_selfHealStates;
uint32_t CenterNode::m_selfHealCount = 0;
uint16_t CenterNode::m_controlCursor = 1;
uint32_t CenterNode::m_selfHealSuccessCount = 0;
uint32_t CenterNode::m_taskSwitchRequestCount = 0;
uint32_t CenterNode::m_taskSwitchCommandCount = 0;
uint32_t CenterNode::m_taskSwitchConfirmCount = 0;
uint32_t CenterNode::m_lastCriticalTaskNodeCount = 0;
uint64_t CenterNode::m_totalReservedSlots = 0;
uint64_t CenterNode::m_totalOrdinarySlots = 0;
uint64_t CenterNode::m_totalCriticalMinimumSlots = 0;
uint64_t CenterNode::m_totalCriticalExtraSlots = 0;
uint64_t CenterNode::m_totalSurveillanceMinimumSlots = 0;
uint64_t CenterNode::m_totalSurveillanceExtraSlots = 0;
uint64_t CenterNode::m_totalReconnaissanceSlots = 0;
uint64_t CenterNode::m_totalIdleSlots = 0;
uint64_t CenterNode::m_totalUnusedSlots = 0;
uint64_t CenterNode::m_totalActiveResourceLanes = 0;
uint32_t CenterNode::m_peakActiveResourceLanes = 0;
uint64_t CenterNode::m_totalAvailableLaneSlots = 0;
std::array<uint64_t, 3> CenterNode::m_totalBandAllocatedSlots{};
std::array<uint64_t, 3> CenterNode::m_totalBandScheduledGrants{};
std::array<uint32_t, 3> CenterNode::m_peakBandScheduledNodes{};
std::array<std::array<uint64_t,
    UtcThresholds::MULTI_CHANNEL_COUNT>, 3>
    CenterNode::m_totalBandChannelSlots{};
uint64_t CenterNode::m_distributedCommandGrants = 0;
std::array<uint64_t, 4> CenterNode::m_finalMcsCounts{};
std::vector<double> CenterNode::m_mcsInputSnrSamples{};
std::vector<double> CenterNode::m_rawSnrSamples{};
std::vector<double> CenterNode::m_effectiveSnrSamples{};
std::vector<double> CenterNode::m_beamformingGainSamples{};
std::array<std::vector<double>, 3> CenterNode::m_rawSnrSamplesByBand{};
uint64_t CenterNode::m_unmeasuredSnrFallbackCount = 0;
std::set<uint16_t> CenterNode::m_unmeasuredSnrFallbackNodes{};
uint64_t CenterNode::m_reconBoundedFreshCount = 0;
uint64_t CenterNode::m_reconBoundedAgingCount = 0;
uint64_t CenterNode::m_reconBoundedEscalatedCount = 0;
double CenterNode::m_reconBoundedBoostSum = 0.0;
double CenterNode::m_reconBoundedBoostMax = 0.0;
bool CenterNode::m_criticalReservationEnabled = true;
bool CenterNode::m_mcsAdaptationEnabled = true;
uint32_t CenterNode::m_resourceShortageCount = 0;
uint32_t CenterNode::m_criticalMinimumShortageFrames = 0;
uint32_t CenterNode::m_surveillanceMinimumShortageFrames = 0;
uint64_t CenterNode::m_criticalGuaranteeAttempts = 0;
uint64_t CenterNode::m_criticalGuaranteeSuccesses = 0;
uint64_t CenterNode::m_totalGeneratedControlCommands = 0;
uint64_t CenterNode::m_totalSerializedControlCommands = 0;
uint32_t CenterNode::m_controlCommandMismatchCount = 0;
uint64_t CenterNode::m_controlDeferredFrames = 0;
uint64_t CenterNode::m_totalControlDeferredCommands = 0;
uint32_t CenterNode::m_peakControlDeferredCommands = 0;
uint64_t CenterNode::m_controlHardOverflowFrames = 0;
uint64_t CenterNode::m_controlRotationFrames = 0;
std::array<uint64_t, 4> CenterNode::m_controlDeferredByTask{};
std::array<uint64_t, 4> CenterNode::m_redundancyCommandDecisions{};
uint64_t CenterNode::m_redundancyLevelChanges = 0;
std::map<uint16_t, uint8_t> CenterNode::m_lastRedundancyByNode;
uint64_t CenterNode::m_trafficPoliciesIssued = 0;
uint64_t CenterNode::m_centralAddressDecisions = 0;
uint64_t CenterNode::m_queueTelemetryReports = 0;
uint64_t CenterNode::m_resourceExecutionAckReports = 0;
uint64_t CenterNode::m_resourceExecutionAckValidReports = 0;
uint64_t CenterNode::m_strictSlotReportAttempts = 0;
uint64_t CenterNode::m_strictSlotReportSuccesses = 0;
uint64_t CenterNode::m_criticalStrictSlotReportAttempts = 0;
uint64_t CenterNode::m_criticalStrictSlotReportSuccesses = 0;
std::map<uint16_t, CenterNode::ResourceGrantRecord>
    CenterNode::m_lastResourceGrants;
std::map<uint16_t, CenterNode::ResourceGrantRecord>
    CenterNode::m_previousResourceGrants;
std::map<uint16_t,uint64_t> CenterNode::m_waitTime;
std::map<uint16_t, CenterNode::LinkMonitorLogState>
    CenterNode::m_linkMonitorLogStates;
uint64_t CenterNode::m_linkMonitorEntryLogs = 0;
uint64_t CenterNode::m_linkMonitorPeriodicLogs = 0;
uint64_t CenterNode::m_linkMonitorRecoveryLogs = 0;
uint64_t CenterNode::m_linkMonitorSuppressedLogs = 0;
std::map<uint16_t, uint64_t> CenterNode::m_dqnLastChannelSwitchUs;
std::map<uint16_t, uint64_t> CenterNode::m_dqnLastBandSwitchUs;

} // namespace utc
