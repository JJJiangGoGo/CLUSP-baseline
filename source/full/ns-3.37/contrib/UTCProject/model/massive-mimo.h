#ifndef MASSIVE_MIMO_H
#define MASSIVE_MIMO_H

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <map>
#include <set>
#include <vector>

#include "utc-thresholds.h"

namespace utc {

class MassiveMimoProcessor {
    static constexpr double kPi = 3.14159265358979323846;
public:
    MassiveMimoProcessor()
        : m_numAntennas(UtcThresholds::MIMO_ANTENNA_COUNT),
          m_numBeams(UtcThresholds::MIMO_BEAM_COUNT),
          m_initialized(false) {}

    void Initialize(uint16_t numAntennas, uint16_t numBeams) {
        m_numAntennas = std::max<uint16_t>(1, numAntennas);
        m_numBeams = std::max<uint16_t>(1, numBeams);
        m_initialized = true;
        GenerateBeamCodebook();
        printf("[MassiveMIMO] 初始化: %u天线, %u波束\n",
               m_numAntennas, m_numBeams);
    }

    void GenerateBeamCodebook() {
        m_beamCodebook.clear();
        for (uint16_t beamIdx = 0; beamIdx < m_numBeams; beamIdx++) {
            std::vector<std::complex<double>> beam(m_numAntennas);
            for (uint16_t antIdx = 0; antIdx < m_numAntennas; antIdx++) {
                const double phase = 2.0 * kPi * beamIdx * antIdx /
                    static_cast<double>(m_numAntennas);
                beam[antIdx] = std::complex<double>(std::cos(phase),
                                                    std::sin(phase));
                beam[antIdx] /= std::sqrt(static_cast<double>(m_numAntennas));
            }
            m_beamCodebook.push_back(beam);
        }
    }

    uint16_t SelectBeam(uint16_t nodeId,
                        double azimuthDeg) {
        if (!m_initialized) {
            return 0;
        }
        const double azimuthRad = azimuthDeg * kPi / 180.0;
        uint16_t beamIdx = static_cast<uint16_t>(
            (std::sin(azimuthRad) * 0.5 + 0.5) * m_numBeams);
        beamIdx = std::min(beamIdx,
                           static_cast<uint16_t>(m_numBeams - 1));
        m_nodeBeam[nodeId] = beamIdx;
        return beamIdx;
    }

    double GetBeamformingGain(uint16_t nodeId, double snrDb) {
        auto it = m_nodeBeam.find(nodeId);
        if (it == m_nodeBeam.end()) {
            return snrDb;
        }
        const double arrayGain = 10.0 * std::log10(
            static_cast<double>(m_numAntennas));
        const double alignmentFactor =
            UtcThresholds::MIMO_ALIGNMENT_MIN_FACTOR +
            UtcThresholds::MIMO_ALIGNMENT_RANDOM_RANGE *
                static_cast<double>(rand() % 100) / 100.0;
        return snrDb + arrayGain * alignmentFactor;
    }

    double GetSpatialDirectivity(uint16_t nodeIdA, uint16_t nodeIdB) const {
        auto itA = m_nodeBeam.find(nodeIdA);
        auto itB = m_nodeBeam.find(nodeIdB);
        if (itA == m_nodeBeam.end() || itB == m_nodeBeam.end()) {
            return 0.0;
        }
        return CalculateIsolationDb(itA->second, itB->second, m_numBeams);
    }

    void AssignBeam(uint16_t nodeId, uint16_t beamIdx) {
        if (beamIdx < m_numBeams) {
            m_nodeBeam[nodeId] = beamIdx;
        }
    }

    uint16_t GetNodeBeam(uint16_t nodeId) const {
        auto it = m_nodeBeam.find(nodeId);
        return (it != m_nodeBeam.end()) ? it->second : 0;
    }

    uint16_t GetNumBeams() const { return m_numBeams; }
    uint16_t GetNumAntennas() const { return m_numAntennas; }

    static uint16_t CalculateBeamSeparation(uint16_t beamA,
                                            uint16_t beamB,
                                            uint16_t numBeams) {
        if (numBeams == 0) {
            return 0;
        }
        beamA = static_cast<uint16_t>(beamA % numBeams);
        beamB = static_cast<uint16_t>(beamB % numBeams);
        const uint16_t direct = beamA > beamB ? beamA - beamB
                                              : beamB - beamA;
        return std::min<uint16_t>(direct,
                                  static_cast<uint16_t>(numBeams - direct));
    }

    static double CalculateIsolationDb(uint16_t beamA,
                                       uint16_t beamB,
                                       uint16_t numBeams) {
        const uint16_t separation = CalculateBeamSeparation(
            beamA, beamB, numBeams);
        if (separation == 0) {
            return 0.0;
        }
        const double isolation = 10.0 * std::log10(
            1.0 + static_cast<double>(separation) *
                UtcThresholds::MIMO_ISOLATION_SEPARATION_FACTOR);
        return std::min(UtcThresholds::MIMO_MAX_ISOLATION_DB, isolation);
    }

private:
    uint16_t m_numAntennas;
    uint16_t m_numBeams;
    bool m_initialized;
    std::vector<std::vector<std::complex<double>>> m_beamCodebook;
    std::map<uint16_t, uint16_t> m_nodeBeam;
};

/**
 * v18 两流上行 MU-MIMO 空间复用信道矩阵模型。
 *
 * 该模型不再用“不同波束 + 固定隔离度”直接判定成功，而是：
 * - 根据 UAV 实际方位角/俯仰角构造 64 元阵列复数信道向量；
 * - 使用 Rician LOS + 多径分量形成 H=[h1,h2]；
 * - 计算 H^H H、信道相关系数、行列式和条件数；
 * - 中心采用 ZF 合并，计算两条空间流的后合并 SINR；
 * - 加入非零信道估计误差与残余流间干扰；
 * - 两条流均达到各自 MCS 门限后才执行一次共享空口传播；
 * - 条件不满足时由调用方回退到 NOMA 或 OMA。
 *
 * 这是包级/信号级信道矩阵模型，不宣称逐采样 I/Q 基带仿真。
 */
class MimoSpatialMultiplexingEngine {
public:
    enum class RejectReason : uint8_t {
        NONE = 0,
        INVALID_NODE,
        SAME_NODE,
        SAME_BEAM,
        SPATIAL_CORRELATION,
        ILL_CONDITIONED,
        FIRST_STREAM_DECODE,
        SECOND_STREAM_DECODE
    };

    struct User {
        uint16_t nodeId = 0;
        // 单天线、未计入阵列增益的链路 SNR。
        double channelSnrDb = 0.0;
        double azimuthDeg = 0.0;
        double elevationDeg = 0.0;
        uint8_t beamId = 0;
        uint8_t mcs = 1;
        uint32_t frameBytes = 0;
        double rateMbps = 1.0;
    };

    struct Evaluation {
        bool candidateAccepted = false;
        bool firstStreamDecoded = false;
        bool secondStreamDecoded = false;
        bool spatialSuccess = false;
        RejectReason rejectReason = RejectReason::NONE;
        uint16_t firstNodeId = 0;
        uint16_t secondNodeId = 0;
        uint8_t firstBeamId = 0;
        uint8_t secondBeamId = 0;
        uint16_t beamSeparation = 0;
        double spatialSeparationDb = 0.0;
        double channelCorrelation = 1.0;
        double gramDeterminant = 0.0;
        double conditionNumber = 1e12;
        double firstStreamSinrDb = -100.0;
        double secondStreamSinrDb = -100.0;
        double residualInterStreamFactor = 0.0;
    };

    static void Configure(bool enabled,
                          uint64_t pairWindowUs,
                          double minimumSpatialSeparationDb,
                          double residualInterStreamFactor,
                          double channelEstimationErrorFactor =
                              UtcThresholds::MIMO_CHANNEL_ESTIMATION_ERROR_FACTOR,
                          bool correlationStress = false) {
        s_enabled = enabled;
        s_pairWindowUs = std::max<uint64_t>(1, pairWindowUs);
        s_minimumSpatialSeparationDb = std::max(
            0.0, minimumSpatialSeparationDb);
        s_residualInterStreamFactor = std::clamp(
            residualInterStreamFactor, 0.0, 1.0);
        s_channelEstimationErrorFactor = std::clamp(
            channelEstimationErrorFactor, 0.0, 1.0);
        s_correlationStress = correlationStress;
        ResetStatistics();
    }

    static bool IsEnabled() { return s_enabled; }
    static uint64_t GetPairWindowUs() { return s_pairWindowUs; }
    // 为兼容原命令行名称保留接口，含义已改为最小空间分离度。
    static double GetMinimumIsolationDb() {
        return s_minimumSpatialSeparationDb;
    }
    static double GetResidualInterStreamFactor() {
        return s_residualInterStreamFactor;
    }
    static double GetChannelEstimationErrorFactor() {
        return s_channelEstimationErrorFactor;
    }

    static Evaluation Evaluate(const User& first,
                               const User& second,
                               uint64_t decisionTimeUs,
                               bool recordStatistics = true) {
        Evaluation result;
        result.residualInterStreamFactor = s_residualInterStreamFactor;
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

        const uint8_t beamCount = static_cast<uint8_t>(
            std::max<uint16_t>(1, UtcThresholds::MIMO_BEAM_COUNT));
        result.firstNodeId = first.nodeId;
        result.secondNodeId = second.nodeId;
        result.firstBeamId = static_cast<uint8_t>(first.beamId % beamCount);
        result.secondBeamId = static_cast<uint8_t>(second.beamId % beamCount);
        result.beamSeparation = MassiveMimoProcessor::CalculateBeamSeparation(
            result.firstBeamId, result.secondBeamId, beamCount);
        if (result.beamSeparation == 0) {
            result.rejectReason = RejectReason::SAME_BEAM;
            if (recordStatistics) {
                ++s_sameBeamPairs;
            }
            return result;
        }

        const auto firstChannel = BuildChannelVector(first, decisionTimeUs);
        const auto secondChannel = BuildChannelVector(second, decisionTimeUs);
        const std::complex<double> g12 = InnerProduct(
            firstChannel, secondChannel);
        const double g11 = NormSquared(firstChannel);
        const double g22 = NormSquared(secondChannel);
        const double crossPower = std::norm(g12);
        const double normProduct = std::max(1e-18, g11 * g22);
        const double correlationSquared = std::clamp(
            crossPower / normProduct, 0.0, 1.0);
        result.channelCorrelation = std::sqrt(correlationSquared);
        result.spatialSeparationDb = -10.0 * std::log10(
            std::max(1e-12, correlationSquared));
        result.gramDeterminant = std::max(0.0, normProduct - crossPower);

        const double trace = g11 + g22;
        const double discriminant = std::sqrt(std::max(
            0.0, (g11 - g22) * (g11 - g22) + 4.0 * crossPower));
        const double lambdaMax = 0.5 * (trace + discriminant);
        const double lambdaMin = 0.5 * (trace - discriminant);
        result.conditionNumber = lambdaMin > 1e-15
            ? lambdaMax / lambdaMin
            : 1e12;

        if (result.spatialSeparationDb + 1e-9 <
            s_minimumSpatialSeparationDb) {
            result.rejectReason = RejectReason::SPATIAL_CORRELATION;
            if (recordStatistics) {
                ++s_spatialCorrelationRejectedPairs;
            }
            return result;
        }
        if (result.gramDeterminant < UtcThresholds::MIMO_MIN_GRAM_DETERMINANT ||
            result.conditionNumber > UtcThresholds::MIMO_MAX_CONDITION_NUMBER) {
            result.rejectReason = RejectReason::ILL_CONDITIONED;
            if (recordStatistics) {
                ++s_illConditionedPairs;
            }
            return result;
        }

        result.candidateAccepted = true;
        // ZF: inv(H^H H) 对角线决定噪声增强。
        const double idealFirstSnr = result.gramDeterminant /
            std::max(1e-18, g22);
        const double idealSecondSnr = result.gramDeterminant /
            std::max(1e-18, g11);
        const double estimationError =
            s_channelEstimationErrorFactor;
        const double firstResidual =
            (s_residualInterStreamFactor * correlationSquared +
             estimationError * estimationError) * g22;
        const double secondResidual =
            (s_residualInterStreamFactor * correlationSquared +
             estimationError * estimationError) * g11;
        result.firstStreamSinrDb = LinearToDb(
            idealFirstSnr / (1.0 + firstResidual));
        result.secondStreamSinrDb = LinearToDb(
            idealSecondSnr / (1.0 + secondResidual));
        result.firstStreamDecoded = result.firstStreamSinrDb >=
            RequiredSinrDb(first.mcs);
        result.secondStreamDecoded = result.secondStreamSinrDb >=
            RequiredSinrDb(second.mcs);
        result.spatialSuccess = result.firstStreamDecoded &&
            result.secondStreamDecoded;
        if (!result.firstStreamDecoded) {
            result.rejectReason = RejectReason::FIRST_STREAM_DECODE;
        }
        else if (!result.secondStreamDecoded) {
            result.rejectReason = RejectReason::SECOND_STREAM_DECODE;
        }

        if (recordStatistics) {
            ++s_evaluatedPairs;
            s_beamSeparationSum += result.beamSeparation;
            s_spatialSeparationSumDb += result.spatialSeparationDb;
            s_channelCorrelationSum += result.channelCorrelation;
            s_conditionNumberSum += result.conditionNumber;
            s_gramDeterminantSum += result.gramDeterminant;
            s_firstSinrSumDb += result.firstStreamSinrDb;
            s_secondSinrSumDb += result.secondStreamSinrDb;
            if (result.firstStreamDecoded) {
                ++s_firstStreamDecodeSuccesses;
            }
            else {
                ++s_firstStreamDecodeFailures;
            }
            if (result.secondStreamDecoded) {
                ++s_secondStreamDecodeSuccesses;
            }
            else {
                ++s_secondStreamDecodeFailures;
            }
            if (result.spatialSuccess) {
                ++s_spatialSuccessPairs;
            }
            else {
                ++s_spatialFailedPairs;
            }
        }
        return result;
    }

    static void RecordPairTransmitted(uint64_t orthogonalAirtimeUs,
                                      uint64_t mimoAirtimeUs,
                                      uint8_t bandId,
                                      uint8_t channelId,
                                      uint8_t firstBeamId,
                                      uint8_t secondBeamId,
                                      uint16_t firstNodeId,
                                      uint32_t firstSequence,
                                      uint16_t secondNodeId,
                                      uint32_t secondSequence) {
        ++s_mimoPairsTransmitted;
        s_spatialUserFrames += 2;
        s_orthogonalAirtimeUs += orthogonalAirtimeUs;
        s_mimoAirtimeUs += mimoAirtimeUs;
        if (orthogonalAirtimeUs > mimoAirtimeUs) {
            s_airtimeSavedUs += orthogonalAirtimeUs - mimoAirtimeUs;
        }
        const uint8_t safeBand = std::min<uint8_t>(bandId, 2);
        const uint8_t safeChannel = static_cast<uint8_t>(channelId % 8);
        ++s_bandChannelSuccess[safeBand][safeChannel];
        const uint8_t beamCount = static_cast<uint8_t>(
            std::max<uint16_t>(1, UtcThresholds::MIMO_BEAM_COUNT));
        uint8_t beamA = static_cast<uint8_t>(firstBeamId % beamCount);
        uint8_t beamB = static_cast<uint8_t>(secondBeamId % beamCount);
        if (beamA > beamB) {
            std::swap(beamA, beamB);
        }
        ++s_beamPairSuccess[beamA][beamB];
        MarkMimoBusinessFrame(firstNodeId, firstSequence);
        MarkMimoBusinessFrame(secondNodeId, secondSequence);
    }

    static void RecordEvaluationFallback(const Evaluation& evaluation) {
        if (!evaluation.spatialSuccess) {
            ++s_fallbackPairs;
        }
    }
    static void RecordBackendFallback() {
        ++s_backendFallbackPairs;
        ++s_fallbackPairs;
    }
    static void RecordTimeoutFlush() { ++s_pairTimeoutFlushes; }

    static void RecordBusinessDelivered(uint16_t sourceNodeId,
                                        uint32_t sequence,
                                        uint64_t generationTimeUs,
                                        uint64_t receiveTimeUs) {
        if (receiveTimeUs < generationTimeUs) {
            return;
        }
        const double latencyMs = static_cast<double>(
            receiveTimeUs - generationTimeUs) / 1000.0;
        const uint64_t key = MakeBusinessKey(sourceNodeId, sequence);
        auto it = s_mimoBusinessKeys.find(key);
        if (it != s_mimoBusinessKeys.end()) {
            s_mimoLatencyMs.push_back(latencyMs);
            s_mimoBusinessKeys.erase(it);
            ++s_mimoDeliveredFrames;
        }
        else {
            s_nonMimoLatencyMs.push_back(latencyMs);
            ++s_nonMimoDeliveredFrames;
        }
    }


    static void ResetStatistics() {
        s_pairRequests = 0;
        s_invalidNodePairs = 0;
        s_sameNodePairs = 0;
        s_sameBeamPairs = 0;
        s_spatialCorrelationRejectedPairs = 0;
        s_illConditionedPairs = 0;
        s_evaluatedPairs = 0;
        s_firstStreamDecodeSuccesses = 0;
        s_firstStreamDecodeFailures = 0;
        s_secondStreamDecodeSuccesses = 0;
        s_secondStreamDecodeFailures = 0;
        s_spatialSuccessPairs = 0;
        s_spatialFailedPairs = 0;
        s_mimoPairsTransmitted = 0;
        s_fallbackPairs = 0;
        s_backendFallbackPairs = 0;
        s_pairTimeoutFlushes = 0;
        s_spatialUserFrames = 0;
        s_beamSeparationSum = 0;
        s_spatialSeparationSumDb = 0.0;
        s_channelCorrelationSum = 0.0;
        s_conditionNumberSum = 0.0;
        s_gramDeterminantSum = 0.0;
        s_firstSinrSumDb = 0.0;
        s_secondSinrSumDb = 0.0;
        s_orthogonalAirtimeUs = 0;
        s_mimoAirtimeUs = 0;
        s_airtimeSavedUs = 0;
        s_mimoBusinessKeys.clear();
        s_mimoFramesMarked = 0;
        s_mimoDeliveredFrames = 0;
        s_nonMimoDeliveredFrames = 0;
        s_mimoLatencyMs.clear();
        s_nonMimoLatencyMs.clear();
        for (auto& row : s_bandChannelSuccess) row.fill(0);
        for (auto& row : s_beamPairSuccess) row.fill(0);
    }

    static void PrintStatistics() {
        const uint64_t requestAccounted = s_invalidNodePairs +
            s_sameNodePairs + s_sameBeamPairs +
            s_spatialCorrelationRejectedPairs + s_illConditionedPairs +
            s_evaluatedPairs;
        const uint64_t fallbackAccounted = s_invalidNodePairs +
            s_sameNodePairs + s_sameBeamPairs +
            s_spatialCorrelationRejectedPairs + s_illConditionedPairs +
            s_firstStreamDecodeFailures + s_secondStreamDecodeFailures +
            s_backendFallbackPairs;
        const double successRate = s_evaluatedPairs > 0
            ? 100.0 * static_cast<double>(s_spatialSuccessPairs) /
                  static_cast<double>(s_evaluatedPairs)
            : 0.0;
        const double savingRate = s_orthogonalAirtimeUs > 0
            ? 100.0 * static_cast<double>(s_airtimeSavedUs) /
                  static_cast<double>(s_orthogonalAirtimeUs)
            : 0.0;
        const double denom = s_evaluatedPairs > 0
            ? static_cast<double>(s_evaluatedPairs) : 1.0;
        const double firstFailureRate = s_evaluatedPairs > 0
            ? 100.0 * static_cast<double>(s_firstStreamDecodeFailures) / denom
            : 0.0;
        const double secondFailureRate = s_evaluatedPairs > 0
            ? 100.0 * static_cast<double>(s_secondStreamDecodeFailures) / denom
            : 0.0;

        std::printf("\n==================== Massive-MIMO空间复用统计 ====================\n");
        std::printf("状态: %s，%u天线/%u波束/%u空间流，接收机=ZF\n",
                    s_enabled ? "启用" : "禁用",
                    UtcThresholds::MIMO_ANTENNA_COUNT,
                    UtcThresholds::MIMO_BEAM_COUNT,
                    UtcThresholds::MIMO_MAX_SPATIAL_STREAMS);
        std::printf("信道模型: 复数H矩阵 + Rician多径，最小空间分离=%.2f dB，最大条件数=%.1f，信道估计误差=%.3f，残余流间耦合=%.4f，相关压力=%s\n",
                    s_minimumSpatialSeparationDb,
                    UtcThresholds::MIMO_MAX_CONDITION_NUMBER,
                    s_channelEstimationErrorFactor,
                    s_residualInterStreamFactor,
                    s_correlationStress ? "启用" : "禁用");
        std::printf("配对请求/进入H矩阵ZF/同波束/相关过高/病态矩阵/同节点/无效节点: %llu/%llu/%llu/%llu/%llu/%llu/%llu\n",
                    static_cast<unsigned long long>(s_pairRequests),
                    static_cast<unsigned long long>(s_evaluatedPairs),
                    static_cast<unsigned long long>(s_sameBeamPairs),
                    static_cast<unsigned long long>(s_spatialCorrelationRejectedPairs),
                    static_cast<unsigned long long>(s_illConditionedPairs),
                    static_cast<unsigned long long>(s_sameNodePairs),
                    static_cast<unsigned long long>(s_invalidNodePairs));
        std::printf("配对请求对账: %llu/%llu (%s)\n",
                    static_cast<unsigned long long>(requestAccounted),
                    static_cast<unsigned long long>(s_pairRequests),
                    requestAccounted == s_pairRequests ? "一致" : "不一致");
        std::printf("流1解码成功/失败: %llu/%llu，失败率=%.2f%%；流2解码成功/失败: %llu/%llu，失败率=%.2f%%\n",
                    static_cast<unsigned long long>(s_firstStreamDecodeSuccesses),
                    static_cast<unsigned long long>(s_firstStreamDecodeFailures),
                    firstFailureRate,
                    static_cast<unsigned long long>(s_secondStreamDecodeSuccesses),
                    static_cast<unsigned long long>(s_secondStreamDecodeFailures),
                    secondFailureRate);
        std::printf("空间复用成功/失败=%llu/%llu，成功率=%.2f%%\n",
                    static_cast<unsigned long long>(s_spatialSuccessPairs),
                    static_cast<unsigned long long>(s_spatialFailedPairs),
                    successRate);
        std::printf("平均波束间隔/信道相关系数/空间分离/条件数/Gram行列式: %.3f/%.6f/%.3f dB/%.3f/%.6e\n",
                    s_beamSeparationSum / denom,
                    s_channelCorrelationSum / denom,
                    s_spatialSeparationSumDb / denom,
                    s_conditionNumberSum / denom,
                    s_gramDeterminantSum / denom);
        std::printf("ZF后流1/流2平均SINR: %.3f/%.3f dB\n",
                    s_firstSinrSumDb / denom,
                    s_secondSinrSumDb / denom);
        std::printf("实际MIMO并发对/空间流用户帧: %llu/%llu，失败或条件不满足回退=%llu\n",
                    static_cast<unsigned long long>(s_mimoPairsTransmitted),
                    static_cast<unsigned long long>(s_spatialUserFrames),
                    static_cast<unsigned long long>(s_fallbackPairs));
        std::printf("回退分类: 同波束=%llu 相关过高=%llu 病态矩阵=%llu 同节点=%llu 无效节点=%llu 流1失败=%llu 流2失败=%llu 后端失败=%llu\n",
                    static_cast<unsigned long long>(s_sameBeamPairs),
                    static_cast<unsigned long long>(s_spatialCorrelationRejectedPairs),
                    static_cast<unsigned long long>(s_illConditionedPairs),
                    static_cast<unsigned long long>(s_sameNodePairs),
                    static_cast<unsigned long long>(s_invalidNodePairs),
                    static_cast<unsigned long long>(s_firstStreamDecodeFailures),
                    static_cast<unsigned long long>(s_secondStreamDecodeFailures),
                    static_cast<unsigned long long>(s_backendFallbackPairs));
        std::printf("MIMO回退对账: %llu/%llu (%s)；等待配对超时单发=%llu\n",
                    static_cast<unsigned long long>(fallbackAccounted),
                    static_cast<unsigned long long>(s_fallbackPairs),
                    fallbackAccounted == s_fallbackPairs ? "一致" : "不一致",
                    static_cast<unsigned long long>(s_pairTimeoutFlushes));
        std::printf("统一空口口径 单流估算/MIMO实际: %llu/%llu us，节省=%llu us (%.2f%%)\n",
                    static_cast<unsigned long long>(s_orthogonalAirtimeUs),
                    static_cast<unsigned long long>(s_mimoAirtimeUs),
                    static_cast<unsigned long long>(s_airtimeSavedUs),
                    savingRate);

        std::printf("各频段/信道实际MIMO成功对:\n");
        for (uint8_t band = 0; band < 3; ++band) {
            uint64_t total = 0;
            for (uint8_t channel = 0; channel < 8; ++channel)
                total += s_bandChannelSuccess[band][channel];
            std::printf("  band%u 总计=%llu:", band,
                        static_cast<unsigned long long>(total));
            for (uint8_t channel = 0; channel < 8; ++channel) {
                std::printf(" ch%u=%llu", channel,
                            static_cast<unsigned long long>(
                                s_bandChannelSuccess[band][channel]));
            }
            std::printf("\n");
        }

        std::printf("波束组合实际MIMO成功对:\n");
        const uint8_t beamCount = static_cast<uint8_t>(
            std::min<uint16_t>(UtcThresholds::MIMO_BEAM_COUNT, 8));
        for (uint8_t firstBeam = 0; firstBeam < beamCount; ++firstBeam) {
            bool printed = false;
            for (uint8_t secondBeam = firstBeam + 1;
                 secondBeam < beamCount; ++secondBeam) {
                if (s_beamPairSuccess[firstBeam][secondBeam] == 0) continue;
                if (!printed) {
                    std::printf("  beam%u:", firstBeam);
                    printed = true;
                }
                std::printf(" b%u=%llu", secondBeam,
                            static_cast<unsigned long long>(
                                s_beamPairSuccess[firstBeam][secondBeam]));
            }
            if (printed) std::printf("\n");
        }

        PrintLatencySummary("MIMO用户端到端", s_mimoLatencyMs);
        PrintLatencySummary("非MIMO用户端到端", s_nonMimoLatencyMs);
        std::printf("MIMO业务分类: 标记=%llu 最终送达=%llu 尚未最终送达=%zu；非MIMO最终送达=%llu\n",
                    static_cast<unsigned long long>(s_mimoFramesMarked),
                    static_cast<unsigned long long>(s_mimoDeliveredFrames),
                    s_mimoBusinessKeys.size(),
                    static_cast<unsigned long long>(s_nonMimoDeliveredFrames));
        std::printf("说明: 当前为64x2上行MU-MIMO复数信道矩阵与ZF接收模型；targeted执行并发空口，full共享PHY安全回退单流。\n");
        std::printf("================================================================\n");
    }

private:
    using ChannelVector = std::vector<std::complex<double>>;

    static ChannelVector BuildChannelVector(const User& user,
                                             uint64_t decisionTimeUs) {
        const uint16_t antennaCount = std::max<uint16_t>(
            1, UtcThresholds::MIMO_ANTENNA_COUNT);
        ChannelVector channel(antennaCount);
        const double pi = std::acos(-1.0);
        const double azimuthRad = user.azimuthDeg * pi / 180.0;
        const double elevationRad = user.elevationDeg * pi / 180.0;
        const double spatialFrequency = s_correlationStress
            ? 0.15
            : std::sin(azimuthRad) * std::cos(elevationRad);
        const double kLinear = DbToLinear(UtcThresholds::MIMO_RICIAN_K_DB);
        const double losWeight = std::sqrt(kLinear / (kLinear + 1.0));
        const double nlosWeight = std::sqrt(1.0 / (kLinear + 1.0));
        const uint8_t pathCount = std::max<uint8_t>(
            1, UtcThresholds::MIMO_NLOS_PATH_COUNT);
        const double spacing =
            UtcThresholds::MIMO_ELEMENT_SPACING_WAVELENGTH;

        for (uint16_t antenna = 0; antenna < antennaCount; ++antenna) {
            const double losPhase = 2.0 * pi * spacing * antenna *
                spatialFrequency;
            std::complex<double> nlos(0.0, 0.0);
            for (uint8_t path = 0; path < pathCount; ++path) {
                const uint64_t hash = ChannelHash(
                    user.nodeId, antenna, path, decisionTimeUs);
                const double offsetDeg = s_correlationStress
                    ? (static_cast<double>(hash % 101ULL) / 100.0 - 0.5)
                    : (static_cast<double>(hash % 5001ULL) / 100.0 - 25.0);
                const double pathAzimuth = azimuthRad + offsetDeg * pi / 180.0;
                const double pathSpatialFrequency = std::sin(pathAzimuth) *
                    std::cos(elevationRad);
                const double randomPhase = 2.0 * pi *
                    static_cast<double>((hash >> 13) % 100000ULL) / 100000.0;
                const double phase = 2.0 * pi * spacing * antenna *
                    pathSpatialFrequency + randomPhase;
                nlos += std::polar(1.0, phase);
            }
            nlos /= std::sqrt(static_cast<double>(pathCount));
            channel[antenna] = losWeight * std::polar(1.0, losPhase) +
                nlosWeight * nlos;
        }

        const double rawNorm = std::sqrt(std::max(1e-18,
            NormSquared(channel)));
        const double singleAntennaSnr = DbToLinear(
            user.channelSnrDb + DeterministicChannelVariationDb(
                user.nodeId, decisionTimeUs));
        // 64 元接收阵列的总通道能量包含阵列增益。
        const double targetNorm = std::sqrt(std::max(
            1e-18, singleAntennaSnr * static_cast<double>(antennaCount)));
        for (auto& value : channel) value *= targetNorm / rawNorm;
        return channel;
    }

    static std::complex<double> InnerProduct(const ChannelVector& first,
                                             const ChannelVector& second) {
        const size_t count = std::min(first.size(), second.size());
        std::complex<double> result(0.0, 0.0);
        for (size_t i = 0; i < count; ++i)
            result += std::conj(first[i]) * second[i];
        return result;
    }

    static double NormSquared(const ChannelVector& channel) {
        double result = 0.0;
        for (const auto& value : channel) result += std::norm(value);
        return result;
    }

    static uint64_t ChannelHash(uint16_t nodeId,
                                uint16_t antenna,
                                uint8_t path,
                                uint64_t decisionTimeUs) {
        uint64_t value = static_cast<uint64_t>(nodeId) * 0x9E3779B185EBCA87ULL;
        value ^= static_cast<uint64_t>(antenna + 1) * 0xC2B2AE3D27D4EB4FULL;
        value ^= static_cast<uint64_t>(path + 1) * 0x165667B19E3779F9ULL;
        value ^= (decisionTimeUs / 1000ULL + 1) * 0x85EBCA77C2B2AE63ULL;
        value ^= value >> 33;
        value *= 0xff51afd7ed558ccdULL;
        value ^= value >> 33;
        return value;
    }

    static void MarkMimoBusinessFrame(uint16_t sourceNodeId,
                                      uint32_t sequence) {
        if (sourceNodeId == 0) return;
        if (s_mimoBusinessKeys.insert(
                MakeBusinessKey(sourceNodeId, sequence)).second)
            ++s_mimoFramesMarked;
    }
    static uint64_t MakeBusinessKey(uint16_t sourceNodeId,
                                    uint32_t sequence) {
        return (static_cast<uint64_t>(sourceNodeId) << 32) |
               static_cast<uint64_t>(sequence);
    }
    static double DeterministicChannelVariationDb(uint16_t nodeId,
                                                   uint64_t decisionTimeUs) {
        const uint64_t hash = static_cast<uint64_t>(nodeId) * 2654435761ULL +
            decisionTimeUs * 2246822519ULL + 0x9E3779B97F4A7C15ULL;
        const double normalized = static_cast<double>(hash % 2001ULL) /
            1000.0 - 1.0;
        return normalized *
            UtcThresholds::MIMO_DETERMINISTIC_CHANNEL_VARIATION_DB;
    }
    static double RequiredSinrDb(uint8_t mcs) {
        static constexpr double required[] = {
            UtcThresholds::NOMA_MCS0_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS1_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS2_REQUIRED_SINR_DB,
            UtcThresholds::NOMA_MCS3_REQUIRED_SINR_DB
        };
        return required[std::min<uint8_t>(mcs, 3)];
    }
    static double DbToLinear(double valueDb) {
        return std::pow(10.0, valueDb / 10.0);
    }
    static double LinearToDb(double valueLinear) {
        return 10.0 * std::log10(std::max(1e-15, valueLinear));
    }
    static double Percentile(std::vector<double> samples,
                             double percentile) {
        if (samples.empty()) return 0.0;
        std::sort(samples.begin(), samples.end());
        const double position = percentile *
            static_cast<double>(samples.size() - 1);
        const size_t lower = static_cast<size_t>(std::floor(position));
        const size_t upper = static_cast<size_t>(std::ceil(position));
        if (lower == upper) return samples[lower];
        const double fraction = position - static_cast<double>(lower);
        return samples[lower] * (1.0 - fraction) +
               samples[upper] * fraction;
    }
    static void PrintLatencySummary(const char* label,
                                    const std::vector<double>& samples) {
        double sum = 0.0, maximum = 0.0;
        uint64_t over100Ms = 0;
        for (double sample : samples) {
            sum += sample;
            maximum = std::max(maximum, sample);
            if (sample > 100.0) ++over100Ms;
        }
        const double average = samples.empty()
            ? 0.0 : sum / static_cast<double>(samples.size());
        std::printf("%s 包数=%zu 平均=%.3fms P95=%.3fms P99=%.3fms 最大=%.3fms 超过100ms=%llu\n",
                    label, samples.size(), average,
                    Percentile(samples, 0.95),
                    Percentile(samples, 0.99), maximum,
                    static_cast<unsigned long long>(over100Ms));
    }

    inline static bool s_enabled = false;
    inline static uint64_t s_pairWindowUs = 50;
    inline static double s_minimumSpatialSeparationDb = 6.0;
    inline static double s_residualInterStreamFactor = 0.10;
    inline static double s_channelEstimationErrorFactor =
        UtcThresholds::MIMO_CHANNEL_ESTIMATION_ERROR_FACTOR;
    inline static bool s_correlationStress = false;
    inline static uint64_t s_pairRequests = 0;
    inline static uint64_t s_invalidNodePairs = 0;
    inline static uint64_t s_sameNodePairs = 0;
    inline static uint64_t s_sameBeamPairs = 0;
    inline static uint64_t s_spatialCorrelationRejectedPairs = 0;
    inline static uint64_t s_illConditionedPairs = 0;
    inline static uint64_t s_evaluatedPairs = 0;
    inline static uint64_t s_firstStreamDecodeSuccesses = 0;
    inline static uint64_t s_firstStreamDecodeFailures = 0;
    inline static uint64_t s_secondStreamDecodeSuccesses = 0;
    inline static uint64_t s_secondStreamDecodeFailures = 0;
    inline static uint64_t s_spatialSuccessPairs = 0;
    inline static uint64_t s_spatialFailedPairs = 0;
    inline static uint64_t s_mimoPairsTransmitted = 0;
    inline static uint64_t s_fallbackPairs = 0;
    inline static uint64_t s_backendFallbackPairs = 0;
    inline static uint64_t s_pairTimeoutFlushes = 0;
    inline static uint64_t s_spatialUserFrames = 0;
    inline static uint64_t s_beamSeparationSum = 0;
    inline static double s_spatialSeparationSumDb = 0.0;
    inline static double s_channelCorrelationSum = 0.0;
    inline static double s_conditionNumberSum = 0.0;
    inline static double s_gramDeterminantSum = 0.0;
    inline static double s_firstSinrSumDb = 0.0;
    inline static double s_secondSinrSumDb = 0.0;
    inline static uint64_t s_orthogonalAirtimeUs = 0;
    inline static uint64_t s_mimoAirtimeUs = 0;
    inline static uint64_t s_airtimeSavedUs = 0;
    inline static std::array<std::array<uint64_t, 8>, 3>
        s_bandChannelSuccess{};
    inline static std::array<std::array<uint64_t, 8>, 8>
        s_beamPairSuccess{};
    inline static std::set<uint64_t> s_mimoBusinessKeys;
    inline static uint64_t s_mimoFramesMarked = 0;
    inline static uint64_t s_mimoDeliveredFrames = 0;
    inline static uint64_t s_nonMimoDeliveredFrames = 0;
    inline static std::vector<double> s_mimoLatencyMs;
    inline static std::vector<double> s_nonMimoLatencyMs;
};

} // namespace utc

#endif // MASSIVE_MIMO_H
