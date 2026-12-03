#ifndef NOMA_H
#define NOMA_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <numeric>
#include <set>
#include <vector>

#include "utc-thresholds.h"

namespace utc {



/**
 * v17.1 功率域上行 NOMA / SIC 系统级模型。
 *
 * - 两个 UAV 在同一频段、信道和中心配对窗口内同时占用一次空口；
 * - 使用当前链路 SNR 与实际离散功率等级估算中心接收功率；
 * - 先解码接收功率较强用户，再以非零残余干扰执行 SIC；
 * - 任一级不满足 MCS 所需 SINR 时，调用方必须退回 OMA；
 * - targeted 模式执行同时传播；full 模式由调用方退回共享 PHY 的 OMA。
 */
class NomaSicEngine {
public:
    enum class RejectReason : uint8_t {
        NONE = 0,
        INVALID_NODE,
        SAME_NODE,
        POWER_GAP,
        FIRST_DECODE,
        SECOND_DECODE
    };

    struct User {
        uint16_t nodeId = 0;
        double channelSnrDb = 0.0;
        uint8_t powerLevel = 1;
        uint8_t mcs = 1;
        uint32_t frameBytes = 0;
        double rateMbps = 1.0;
    };

    struct Evaluation {
        bool candidateAccepted = false;
        bool firstDecoded = false;
        bool secondDecoded = false;
        bool sicSuccess = false;
        RejectReason rejectReason = RejectReason::NONE;
        uint16_t firstDecodedNodeId = 0;
        uint16_t secondDecodedNodeId = 0;
        double firstRxPowerDb = 0.0;
        double secondRxPowerDb = 0.0;
        double receivedPowerGapDb = 0.0;
        double firstSinrDb = -100.0;
        double secondSinrDb = -100.0;
        double residualInterferenceFactor = 0.0;
    };

    static void Configure(bool enabled,
                          uint64_t pairWindowUs,
                          double minimumReceivedPowerGapDb,
                          double residualInterferenceFactor)
    {
        s_enabled = enabled;
        s_pairWindowUs = std::max<uint64_t>(1, pairWindowUs);
        s_minimumReceivedPowerGapDb = std::max(
            0.0, minimumReceivedPowerGapDb);
        s_residualInterferenceFactor = std::clamp(
            residualInterferenceFactor, 0.0, 1.0);
        ResetStatistics();
    }

    static bool IsEnabled() { return s_enabled; }
    static uint64_t GetPairWindowUs() { return s_pairWindowUs; }
    static double GetResidualInterferenceFactor()
    {
        return s_residualInterferenceFactor;
    }

    static Evaluation Evaluate(const User& first,
                               const User& second,
                               uint64_t decisionTimeUs,
                               bool recordStatistics = true)
    {
        Evaluation result;
        result.residualInterferenceFactor = s_residualInterferenceFactor;
        if (!s_enabled) {
            return result;
        }

        if (recordStatistics) {
            ++s_pairRequests;
        }
        if (first.nodeId == 0 || second.nodeId == 0) {
            result.rejectReason = RejectReason::INVALID_NODE;
            if (recordStatistics) {
                ++s_invalidNodePairs;
            }
            return result;
        }
        if (first.nodeId == second.nodeId) {
            result.rejectReason = RejectReason::SAME_NODE;
            if (recordStatistics) {
                ++s_sameNodePairs;
            }
            return result;
        }

        const uint8_t lowPower = std::min<uint8_t>(
            std::min<uint8_t>(first.powerLevel, 3),
            std::min<uint8_t>(second.powerLevel, 3));
        const uint8_t highPower = std::max<uint8_t>(
            std::min<uint8_t>(first.powerLevel, 3),
            std::min<uint8_t>(second.powerLevel, 3));
        if (recordStatistics) {
            ++s_powerComboAttempts[lowPower][highPower];
        }

        const double firstRxDb = EstimateReceivedPowerDb(first,
                                                         decisionTimeUs);
        const double secondRxDb = EstimateReceivedPowerDb(second,
                                                          decisionTimeUs);
        const User* strongUser = &first;
        const User* weakUser = &second;
        double strongRxDb = firstRxDb;
        double weakRxDb = secondRxDb;
        if (secondRxDb > firstRxDb) {
            strongUser = &second;
            weakUser = &first;
            strongRxDb = secondRxDb;
            weakRxDb = firstRxDb;
        }

        result.firstDecodedNodeId = strongUser->nodeId;
        result.secondDecodedNodeId = weakUser->nodeId;
        result.firstRxPowerDb = strongRxDb;
        result.secondRxPowerDb = weakRxDb;
        result.receivedPowerGapDb = strongRxDb - weakRxDb;

        if (result.receivedPowerGapDb + 1e-9 <
            s_minimumReceivedPowerGapDb) {
            result.rejectReason = RejectReason::POWER_GAP;
            if (recordStatistics) {
                ++s_rejectedPowerGap;
            }
            return result;
        }

        result.candidateAccepted = true;
        const double strongLinear = DbToLinear(strongRxDb);
        const double weakLinear = DbToLinear(weakRxDb);
        const double firstSinrLinear = strongLinear / (weakLinear + 1.0);
        const double secondSinrLinear = weakLinear /
            (1.0 + s_residualInterferenceFactor * strongLinear);
        result.firstSinrDb = LinearToDb(firstSinrLinear);
        result.secondSinrDb = LinearToDb(secondSinrLinear);
        result.firstDecoded = result.firstSinrDb >=
            RequiredSinrDb(strongUser->mcs);
        result.secondDecoded = result.firstDecoded &&
            result.secondSinrDb >= RequiredSinrDb(weakUser->mcs);
        result.sicSuccess = result.firstDecoded && result.secondDecoded;
        if (!result.firstDecoded) {
            result.rejectReason = RejectReason::FIRST_DECODE;
        }
        else if (!result.secondDecoded) {
            result.rejectReason = RejectReason::SECOND_DECODE;
        }

        if (recordStatistics) {
            s_receivedPowerGapSumDb += result.receivedPowerGapDb;
            s_firstSinrSumDb += result.firstSinrDb;
            s_secondSinrSumDb += result.secondSinrDb;
            ++s_evaluatedPairs;
            ++s_powerComboEnteredSic[lowPower][highPower];
            if (result.firstDecoded) {
                ++s_firstDecodeSuccesses;
            }
            else {
                ++s_firstDecodeFailures;
            }
            if (result.firstDecoded) {
                if (result.secondDecoded) {
                    ++s_secondDecodeSuccesses;
                }
                else {
                    ++s_secondDecodeFailures;
                }
            }
            if (result.sicSuccess) {
                ++s_sicSuccessPairs;
                ++s_powerComboSicSuccess[lowPower][highPower];
            }
            else {
                ++s_sicFailedPairs;
            }
        }
        return result;
    }

    static void RecordPairTransmitted(uint64_t orthogonalAirtimeUs,
                                      uint64_t nomaAirtimeUs,
                                      uint8_t bandId,
                                      uint8_t channelId,
                                      uint8_t firstPowerLevel,
                                      uint8_t secondPowerLevel,
                                      uint16_t firstNodeId,
                                      uint32_t firstSequence,
                                      uint16_t secondNodeId,
                                      uint32_t secondSequence)
    {
        ++s_nomaPairsTransmitted;
        s_pairedUserFrames += 2;
        s_orthogonalAirtimeUs += orthogonalAirtimeUs;
        s_nomaAirtimeUs += nomaAirtimeUs;
        if (orthogonalAirtimeUs > nomaAirtimeUs) {
            s_airtimeSavedUs += orthogonalAirtimeUs - nomaAirtimeUs;
        }

        const uint8_t safeBand = std::min<uint8_t>(bandId, 2);
        const uint8_t safeChannel = static_cast<uint8_t>(channelId % 8);
        ++s_bandChannelSuccess[safeBand][safeChannel];

        const uint8_t lowPower = std::min<uint8_t>(
            std::min<uint8_t>(firstPowerLevel, 3),
            std::min<uint8_t>(secondPowerLevel, 3));
        const uint8_t highPower = std::max<uint8_t>(
            std::min<uint8_t>(firstPowerLevel, 3),
            std::min<uint8_t>(secondPowerLevel, 3));
        ++s_powerComboTransmitted[lowPower][highPower];

        MarkNomaBusinessFrame(firstNodeId, firstSequence);
        MarkNomaBusinessFrame(secondNodeId, secondSequence);
    }

    static void RecordEvaluationFallback(const Evaluation& evaluation)
    {
        if (evaluation.sicSuccess) {
            return;
        }
        ++s_omaFallbackPairs;
    }

    static void RecordTimeoutFlush() { ++s_pairTimeoutFlushes; }

    static void RecordBackendFallback()
    {
        ++s_backendFallbackPairs;
        ++s_omaFallbackPairs;
    }

    static void RecordBusinessDelivered(uint16_t sourceNodeId,
                                        uint32_t sequence,
                                        uint64_t generationTimeUs,
                                        uint64_t receiveTimeUs)
    {
        if (receiveTimeUs < generationTimeUs) {
            return;
        }
        const double latencyMs = static_cast<double>(
            receiveTimeUs - generationTimeUs) / 1000.0;
        const uint64_t key = MakeBusinessKey(sourceNodeId, sequence);
        auto it = s_nomaBusinessKeys.find(key);
        if (it != s_nomaBusinessKeys.end()) {
            s_nomaLatencyMs.push_back(latencyMs);
            s_nomaBusinessKeys.erase(it);
            ++s_nomaDeliveredFrames;
        }
        else {
            s_omaLatencyMs.push_back(latencyMs);
            ++s_omaDeliveredFrames;
        }
    }


    static void ResetStatistics()
    {
        s_pairRequests = 0;
        s_invalidNodePairs = 0;
        s_sameNodePairs = 0;
        s_evaluatedPairs = 0;
        s_rejectedPowerGap = 0;
        s_firstDecodeSuccesses = 0;
        s_firstDecodeFailures = 0;
        s_secondDecodeSuccesses = 0;
        s_secondDecodeFailures = 0;
        s_sicSuccessPairs = 0;
        s_sicFailedPairs = 0;
        s_nomaPairsTransmitted = 0;
        s_omaFallbackPairs = 0;
        s_backendFallbackPairs = 0;
        s_pairTimeoutFlushes = 0;
        s_pairedUserFrames = 0;
        s_receivedPowerGapSumDb = 0.0;
        s_firstSinrSumDb = 0.0;
        s_secondSinrSumDb = 0.0;
        s_orthogonalAirtimeUs = 0;
        s_nomaAirtimeUs = 0;
        s_airtimeSavedUs = 0;
        s_nomaBusinessKeys.clear();
        s_nomaFramesMarked = 0;
        s_nomaDeliveredFrames = 0;
        s_omaDeliveredFrames = 0;
        s_nomaLatencyMs.clear();
        s_omaLatencyMs.clear();
        for (auto& row : s_bandChannelSuccess) {
            row.fill(0);
        }
        for (auto& row : s_powerComboAttempts) {
            row.fill(0);
        }
        for (auto& row : s_powerComboEnteredSic) {
            row.fill(0);
        }
        for (auto& row : s_powerComboSicSuccess) {
            row.fill(0);
        }
        for (auto& row : s_powerComboTransmitted) {
            row.fill(0);
        }
    }

    static void PrintStatistics()
    {
        const double averageGapDb = s_evaluatedPairs > 0
            ? s_receivedPowerGapSumDb /
                  static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double averageFirstSinrDb = s_evaluatedPairs > 0
            ? s_firstSinrSumDb / static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double averageSecondSinrDb = s_evaluatedPairs > 0
            ? s_secondSinrSumDb / static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double sicSuccessRate = s_evaluatedPairs > 0
            ? 100.0 * static_cast<double>(s_sicSuccessPairs) /
                  static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double airtimeSavingRate = s_orthogonalAirtimeUs > 0
            ? 100.0 * static_cast<double>(s_airtimeSavedUs) /
                  static_cast<double>(s_orthogonalAirtimeUs)
            : 0.0;
        const uint64_t requestAccounted = s_invalidNodePairs +
            s_sameNodePairs + s_rejectedPowerGap + s_evaluatedPairs;
        const uint64_t fallbackAccounted = s_invalidNodePairs +
            s_sameNodePairs + s_rejectedPowerGap + s_firstDecodeFailures +
            s_secondDecodeFailures + s_backendFallbackPairs;

        std::printf("\n==================== 功率域NOMA与SIC统计 ====================\n");
        std::printf("状态: %s，中心配对窗口=%llu us，最小接收功率差=%.2f dB\n",
                    s_enabled ? "启用" : "禁用",
                    static_cast<unsigned long long>(s_pairWindowUs),
                    s_minimumReceivedPowerGapDb);
        std::printf("非理想SIC残余干扰系数: %.4f（理想SIC应为0，本模型不取0）\n",
                    s_residualInterferenceFactor);
        std::printf("配对请求/进入SIC/功率差拒绝/同节点拒绝/无效节点: %llu/%llu/%llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s_pairRequests),
                    static_cast<unsigned long long>(s_evaluatedPairs),
                    static_cast<unsigned long long>(s_rejectedPowerGap),
                    static_cast<unsigned long long>(s_sameNodePairs),
                    static_cast<unsigned long long>(s_invalidNodePairs));
        std::printf("配对请求对账: %llu/%llu (%s)\n",
                    static_cast<unsigned long long>(requestAccounted),
                    static_cast<unsigned long long>(s_pairRequests),
                    requestAccounted == s_pairRequests ? "一致" : "不一致");
        const double firstFailureRate = s_evaluatedPairs > 0
            ? 100.0 * static_cast<double>(s_firstDecodeFailures) /
                  static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double secondFailureRate = s_firstDecodeSuccesses > 0
            ? 100.0 * static_cast<double>(s_secondDecodeFailures) /
                  static_cast<double>(s_firstDecodeSuccesses)
            : 0.0;
        std::printf("第一级用户解码成功/失败: %llu/%llu，失败率=%.2f%%；第二级用户尝试成功/失败: %llu/%llu，失败率=%.2f%%\n",
                    static_cast<unsigned long long>(s_firstDecodeSuccesses),
                    static_cast<unsigned long long>(s_firstDecodeFailures),
                    firstFailureRate,
                    static_cast<unsigned long long>(s_secondDecodeSuccesses),
                    static_cast<unsigned long long>(s_secondDecodeFailures),
                    secondFailureRate);
        std::printf("SIC成功/失败=%llu/%llu，成功率=%.2f%%\n",
                    static_cast<unsigned long long>(s_sicSuccessPairs),
                    static_cast<unsigned long long>(s_sicFailedPairs),
                    sicSuccessRate);
        std::printf("平均接收功率差/第一级SINR/消除后第二级SINR: %.3f/%.3f/%.3f dB\n",
                    averageGapDb,
                    averageFirstSinrDb,
                    averageSecondSinrDb);
        std::printf("实际NOMA并发对/用户帧: %llu/%llu，失败或条件不满足退回OMA=%llu\n",
                    static_cast<unsigned long long>(s_nomaPairsTransmitted),
                    static_cast<unsigned long long>(s_pairedUserFrames),
                    static_cast<unsigned long long>(s_omaFallbackPairs));
        std::printf("回退分类: 同节点=%llu 无效节点=%llu 功率差=%llu 第一级失败=%llu 第二级失败=%llu 后端失败=%llu\n",
                    static_cast<unsigned long long>(s_sameNodePairs),
                    static_cast<unsigned long long>(s_invalidNodePairs),
                    static_cast<unsigned long long>(s_rejectedPowerGap),
                    static_cast<unsigned long long>(s_firstDecodeFailures),
                    static_cast<unsigned long long>(s_secondDecodeFailures),
                    static_cast<unsigned long long>(s_backendFallbackPairs));
        std::printf("OMA回退对账: %llu/%llu (%s)；等待配对超时单发=%llu\n",
                    static_cast<unsigned long long>(fallbackAccounted),
                    static_cast<unsigned long long>(s_omaFallbackPairs),
                    fallbackAccounted == s_omaFallbackPairs ? "一致" : "不一致",
                    static_cast<unsigned long long>(s_pairTimeoutFlushes));
        std::printf("统一空口口径 OMA估算/NOMA实际: %llu/%llu us，节省=%llu us (%.2f%%)\n",
                    static_cast<unsigned long long>(s_orthogonalAirtimeUs),
                    static_cast<unsigned long long>(s_nomaAirtimeUs),
                    static_cast<unsigned long long>(s_airtimeSavedUs),
                    airtimeSavingRate);

        std::printf("各频段/信道实际NOMA成功对:\n");
        for (uint8_t band = 0; band < 3; ++band) {
            uint64_t bandTotal = 0;
            for (uint8_t channel = 0; channel < 8; ++channel) {
                bandTotal += s_bandChannelSuccess[band][channel];
            }
            std::printf("  band%u 总计=%llu:",
                        band,
                        static_cast<unsigned long long>(bandTotal));
            for (uint8_t channel = 0; channel < 8; ++channel) {
                std::printf(" ch%u=%llu",
                            channel,
                            static_cast<unsigned long long>(
                                s_bandChannelSuccess[band][channel]));
            }
            std::printf("\n");
        }

        std::printf("功率等级组合统计（L0=Low,L1=Med,L2=High,L3=Max）:\n");
        for (uint8_t low = 0; low < 4; ++low) {
            for (uint8_t high = low; high < 4; ++high) {
                const uint64_t attempts = s_powerComboAttempts[low][high];
                if (attempts == 0) {
                    continue;
                }
                const uint64_t entered = s_powerComboEnteredSic[low][high];
                const uint64_t sicPassed = s_powerComboSicSuccess[low][high];
                const uint64_t transmitted =
                    s_powerComboTransmitted[low][high];
                const double successRate = entered > 0
                    ? 100.0 * static_cast<double>(sicPassed) /
                          static_cast<double>(entered)
                    : 0.0;
                std::printf("  L%u-L%u 尝试=%llu 进入SIC=%llu SIC成功=%llu 实际并发=%llu 成功率=%.2f%%\n",
                            low,
                            high,
                            static_cast<unsigned long long>(attempts),
                            static_cast<unsigned long long>(entered),
                            static_cast<unsigned long long>(sicPassed),
                            static_cast<unsigned long long>(transmitted),
                            successRate);
            }
        }

        PrintLatencySummary("NOMA用户端到端", s_nomaLatencyMs);
        PrintLatencySummary("OMA用户端到端", s_omaLatencyMs);
        std::printf("NOMA业务分类: 标记=%llu 最终送达=%llu 尚未最终送达=%zu；OMA最终送达=%llu\n",
                    static_cast<unsigned long long>(s_nomaFramesMarked),
                    static_cast<unsigned long long>(s_nomaDeliveredFrames),
                    s_nomaBusinessKeys.size(),
                    static_cast<unsigned long long>(s_omaDeliveredFrames));
        std::printf("说明: 仅targeted数据面执行系统级同时传播；full共享PHY当前安全退回OMA。\n");
        std::printf("============================================================\n");
    }

private:
    static void MarkNomaBusinessFrame(uint16_t sourceNodeId,
                                      uint32_t sequence)
    {
        if (sourceNodeId == 0) {
            return;
        }
        if (s_nomaBusinessKeys.insert(
                MakeBusinessKey(sourceNodeId, sequence)).second) {
            ++s_nomaFramesMarked;
        }
    }

    static uint64_t MakeBusinessKey(uint16_t sourceNodeId,
                                    uint32_t sequence)
    {
        return (static_cast<uint64_t>(sourceNodeId) << 32) |
               static_cast<uint64_t>(sequence);
    }

    static double Percentile(std::vector<double> samples,
                             double percentile)
    {
        if (samples.empty()) {
            return 0.0;
        }
        std::sort(samples.begin(), samples.end());
        const double position = percentile *
            static_cast<double>(samples.size() - 1);
        const size_t lower = static_cast<size_t>(std::floor(position));
        const size_t upper = static_cast<size_t>(std::ceil(position));
        if (lower == upper) {
            return samples[lower];
        }
        const double fraction = position - static_cast<double>(lower);
        return samples[lower] * (1.0 - fraction) +
               samples[upper] * fraction;
    }

    static void PrintLatencySummary(const char* label,
                                    const std::vector<double>& samples)
    {
        double sum = 0.0;
        double maximum = 0.0;
        uint64_t over100Ms = 0;
        for (double sample : samples) {
            sum += sample;
            maximum = std::max(maximum, sample);
            if (sample > 100.0) {
                ++over100Ms;
            }
        }
        const double average = samples.empty()
            ? 0.0
            : sum / static_cast<double>(samples.size());
        std::printf("%s 包数=%zu 平均=%.3fms P95=%.3fms P99=%.3fms 最大=%.3fms 超过100ms=%llu\n",
                    label,
                    samples.size(),
                    average,
                    Percentile(samples, 0.95),
                    Percentile(samples, 0.99),
                    maximum,
                    static_cast<unsigned long long>(over100Ms));
    }

    static double PowerOffsetDb(uint8_t powerLevel)
    {
        switch (std::min<uint8_t>(powerLevel, 3)) {
            case 0: return -3.0;
            case 1: return 0.0;
            case 2: return 3.0;
            case 3:
            default: return 6.0;
        }
    }

    static double DeterministicFadingDb(uint16_t nodeId,
                                        uint64_t decisionTimeUs)
    {
        const uint64_t hash =
            static_cast<uint64_t>(nodeId) * 1103515245ULL +
            decisionTimeUs * 12345ULL + 0x9E3779B97F4A7C15ULL;
        const double normalized = static_cast<double>(hash % 2001ULL) /
            1000.0 - 1.0;
        return normalized * UtcThresholds::NOMA_DETERMINISTIC_FADING_DB;
    }

    static double EstimateReceivedPowerDb(const User& user,
                                          uint64_t decisionTimeUs)
    {
        return user.channelSnrDb + PowerOffsetDb(user.powerLevel) +
               DeterministicFadingDb(user.nodeId, decisionTimeUs);
    }

    static double RequiredSinrDb(uint8_t mcs)
    {
        static constexpr double required[] = {
            UtcThresholds::NOMA_MCS0_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS1_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS2_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS3_REQUIRED_SINR_DB
        };
        return required[std::min<uint8_t>(mcs, 3)];
    }

    static double DbToLinear(double valueDb)
    {
        return std::pow(10.0, valueDb / 10.0);
    }

    static double LinearToDb(double valueLinear)
    {
        return 10.0 * std::log10(std::max(1e-15, valueLinear));
    }

    inline static bool s_enabled = false;
    inline static uint64_t s_pairWindowUs = 50;
    inline static double s_minimumReceivedPowerGapDb = 5.0;
    inline static double s_residualInterferenceFactor = 0.05;

    inline static uint64_t s_pairRequests = 0;
    inline static uint64_t s_invalidNodePairs = 0;
    inline static uint64_t s_sameNodePairs = 0;
    inline static uint64_t s_evaluatedPairs = 0;
    inline static uint64_t s_rejectedPowerGap = 0;
    inline static uint64_t s_firstDecodeSuccesses = 0;
    inline static uint64_t s_firstDecodeFailures = 0;
    inline static uint64_t s_secondDecodeSuccesses = 0;
    inline static uint64_t s_secondDecodeFailures = 0;
    inline static uint64_t s_sicSuccessPairs = 0;
    inline static uint64_t s_sicFailedPairs = 0;
    inline static uint64_t s_nomaPairsTransmitted = 0;
    inline static uint64_t s_omaFallbackPairs = 0;
    inline static uint64_t s_backendFallbackPairs = 0;
    inline static uint64_t s_pairTimeoutFlushes = 0;
    inline static uint64_t s_pairedUserFrames = 0;
    inline static double s_receivedPowerGapSumDb = 0.0;
    inline static double s_firstSinrSumDb = 0.0;
    inline static double s_secondSinrSumDb = 0.0;
    inline static uint64_t s_orthogonalAirtimeUs = 0;
    inline static uint64_t s_nomaAirtimeUs = 0;
    inline static uint64_t s_airtimeSavedUs = 0;
    inline static std::array<std::array<uint64_t, 8>, 3>
        s_bandChannelSuccess{};
    inline static std::array<std::array<uint64_t, 4>, 4>
        s_powerComboAttempts{};
    inline static std::array<std::array<uint64_t, 4>, 4>
        s_powerComboEnteredSic{};
    inline static std::array<std::array<uint64_t, 4>, 4>
        s_powerComboSicSuccess{};
    inline static std::array<std::array<uint64_t, 4>, 4>
        s_powerComboTransmitted{};
    inline static std::set<uint64_t> s_nomaBusinessKeys;
    inline static uint64_t s_nomaFramesMarked = 0;
    inline static uint64_t s_nomaDeliveredFrames = 0;
    inline static uint64_t s_omaDeliveredFrames = 0;
    inline static std::vector<double> s_nomaLatencyMs;
    inline static std::vector<double> s_omaLatencyMs;
};

} // namespace utc

#endif // NOMA_H
