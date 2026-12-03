#ifndef MULTI_BAND_H
#define MULTI_BAND_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>

#include "link-budget-model.h"
#include "utc-thresholds.h"

namespace utc {

enum BandType : uint8_t {
    BAND_SUB6 = 0,
    BAND_MMWAVE = 1,
    BAND_THZ = 2
};

struct BandConfig {
    BandType type;
    double centerFreqGHz;
    double bandwidthMHz;
    double coverageKm;
    // 配置兼容字段；当前活动链路预算采用 link-budget-model.h 的自由空间
    // 损耗公式，本字段不参与当前运行路径，避免被误认为已生效的传播参数。
    double pathLossExponent;
    double maxTxPower_dBm;
    bool isActive;

    BandConfig()
        : type(BAND_SUB6),
          centerFreqGHz(UtcThresholds::SUB6_CENTER_FREQUENCY_GHZ),
          bandwidthMHz(UtcThresholds::SUB6_BANDWIDTH_MHZ),
          coverageKm(UtcThresholds::SUB6_COVERAGE_KM),
          pathLossExponent(UtcThresholds::SUB6_PATH_LOSS_EXPONENT),
          maxTxPower_dBm(UtcThresholds::SUB6_MAX_TX_POWER_DBM),
          isActive(true)
    {
    }
};

class MultiBandManager {
private:
    struct BandSelectionState {
        BandType pendingBand = BAND_SUB6;
        uint8_t consecutiveSelections = 0;
        uint64_t lastSwitchTimeUs = 0;
    };

public:
    MultiBandManager()
    {
        InitializeDefaultBands();
    }

    void InitializeDefaultBands()
    {
        m_bands.clear();
        m_nodeBand.clear();
        m_selectionStates.clear();
        m_hysteresisSuppressed = 0;
        m_dwellSuppressed = 0;
        m_confirmationSuppressed = 0;
        m_forcedSwitches = 0;
        for (auto& row : m_switchCounts) {
            row.fill(0);
        }

        BandConfig sub6;
        sub6.type = BAND_SUB6;
        sub6.centerFreqGHz = UtcThresholds::SUB6_CENTER_FREQUENCY_GHZ;
        sub6.bandwidthMHz = UtcThresholds::SUB6_BANDWIDTH_MHZ;
        sub6.coverageKm = UtcThresholds::SUB6_COVERAGE_KM;
        sub6.pathLossExponent = UtcThresholds::SUB6_PATH_LOSS_EXPONENT;
        sub6.maxTxPower_dBm = UtcThresholds::SUB6_MAX_TX_POWER_DBM;
        m_bands[BAND_SUB6] = sub6;

        BandConfig mmwave;
        mmwave.type = BAND_MMWAVE;
        mmwave.centerFreqGHz = UtcThresholds::MMWAVE_CENTER_FREQUENCY_GHZ;
        mmwave.bandwidthMHz = UtcThresholds::MMWAVE_BANDWIDTH_MHZ;
        mmwave.coverageKm = UtcThresholds::MMWAVE_COVERAGE_KM;
        mmwave.pathLossExponent = UtcThresholds::MMWAVE_PATH_LOSS_EXPONENT;
        mmwave.maxTxPower_dBm = UtcThresholds::MMWAVE_MAX_TX_POWER_DBM;
        m_bands[BAND_MMWAVE] = mmwave;

        BandConfig thz;
        thz.type = BAND_THZ;
        thz.centerFreqGHz = UtcThresholds::THZ_CENTER_FREQUENCY_GHZ;
        thz.bandwidthMHz = UtcThresholds::THZ_BANDWIDTH_MHZ;
        thz.coverageKm = UtcThresholds::THZ_COVERAGE_KM;
        thz.pathLossExponent = UtcThresholds::THZ_PATH_LOSS_EXPONENT;
        thz.maxTxPower_dBm = UtcThresholds::THZ_MAX_TX_POWER_DBM;
        m_bands[BAND_THZ] = thz;
    }

    BandType SelectBand(uint16_t nodeId,
                        double measuredSnrDb,
                        bool hasMeasuredSnr,
                        double distanceKm,
                        uint8_t powerLevel) const
    {
        BandType bestBand = BAND_SUB6;
        double bestScore = -std::numeric_limits<double>::infinity();
        for (const auto& kv : m_bands) {
            const double score = CalculateBandScore(
                kv.first,
                nodeId,
                measuredSnrDb,
                hasMeasuredSnr,
                distanceKm,
                powerLevel);
            if (score > bestScore) {
                bestScore = score;
                bestBand = kv.first;
            }
        }
        return bestBand;
    }

    // Compatibility helper for non-scenario unit callers.  It deliberately
    // treats the supplied SNR as uncalibrated because no current-band identity
    // is available; the formal controller uses the overload above.
    BandType SelectBand(double snrDb, double distanceKm) const
    {
        return SelectBand(0,
                          snrDb,
                          false,
                          distanceKm,
                          1);
    }

    BandType UpdateNodeBand(uint16_t nodeId,
                            double measuredSnrDb,
                            bool hasMeasuredSnr,
                            double distanceKm,
                            uint8_t powerLevel,
                            uint64_t currentTimeUs)
    {
        const BandType candidate = SelectBand(nodeId,
                                              measuredSnrDb,
                                              hasMeasuredSnr,
                                              distanceKm,
                                              powerLevel);
        auto currentIt = m_nodeBand.find(nodeId);
        if (currentIt == m_nodeBand.end()) {
            m_nodeBand[nodeId] = candidate;
            BandSelectionState& state = m_selectionStates[nodeId];
            state.pendingBand = candidate;
            state.consecutiveSelections = 0;
            state.lastSwitchTimeUs = currentTimeUs;
            return candidate;
        }

        const BandType current = currentIt->second;
        BandSelectionState& state = m_selectionStates[nodeId];
        if (candidate == current) {
            state.pendingBand = current;
            state.consecutiveSelections = 0;
            return current;
        }

        const double candidateScore =
            CalculateBandScore(candidate,
                               nodeId,
                               measuredSnrDb,
                               hasMeasuredSnr,
                               distanceKm,
                               powerLevel);
        const double currentScore =
            CalculateBandScore(current,
                               nodeId,
                               measuredSnrDb,
                               hasMeasuredSnr,
                               distanceKm,
                               powerLevel);
        const bool currentUnavailable = !std::isfinite(currentScore);
        if (!currentUnavailable &&
            candidateScore < currentScore +
                UtcThresholds::BAND_SWITCH_SCORE_HYSTERESIS) {
            m_hysteresisSuppressed++;
            state.pendingBand = current;
            state.consecutiveSelections = 0;
            return current;
        }

        if (currentTimeUs < state.lastSwitchTimeUs +
                                UtcThresholds::BAND_MIN_DWELL_TIME_US) {
            m_dwellSuppressed++;
            return current;
        }

        if (state.pendingBand != candidate) {
            state.pendingBand = candidate;
            state.consecutiveSelections = 1;
        }
        else if (state.consecutiveSelections < 0xFFu) {
            state.consecutiveSelections++;
        }

        if (state.consecutiveSelections <
            UtcThresholds::BAND_SWITCH_CONFIRM_COUNT) {
            m_confirmationSuppressed++;
            return current;
        }

        ApplySwitch(nodeId, candidate, currentTimeUs, false);
        return candidate;
    }

    bool ForceSwitchNodeBand(uint16_t nodeId,
                             BandType newBand,
                             uint64_t currentTimeUs)
    {
        const bool switched = ApplySwitch(
            nodeId, newBand, currentTimeUs, true);
        if (switched) {
            m_forcedSwitches++;
        }
        return switched;
    }

    // 保留旧接口供非时序辅助代码调用；正式调度应优先使用
    // UpdateNodeBand或ForceSwitchNodeBand。
    bool SwitchNodeBand(uint16_t nodeId, BandType newBand)
    {
        return ApplySwitch(nodeId, newBand, 0, true);
    }

    const BandConfig& GetBandConfig(BandType type) const
    {
        static BandConfig empty;
        auto it = m_bands.find(type);
        return it != m_bands.end() ? it->second : empty;
    }

    BandType GetNodeBand(uint16_t nodeId) const
    {
        auto it = m_nodeBand.find(nodeId);
        return it != m_nodeBand.end() ? it->second : BAND_SUB6;
    }

    const std::map<uint16_t, BandType>& GetNodeBandMap() const
    {
        return m_nodeBand;
    }

    static const char* BandName(BandType type)
    {
        switch (type) {
            case BAND_SUB6: return "Sub-6GHz";
            case BAND_MMWAVE: return "毫米波";
            case BAND_THZ: return "太赫兹";
            default: return "未知频段";
        }
    }

    uint64_t GetSwitchCount(BandType from, BandType to) const
    {
        const uint8_t fromIndex = static_cast<uint8_t>(from);
        const uint8_t toIndex = static_cast<uint8_t>(to);
        if (fromIndex >= m_switchCounts.size() ||
            toIndex >= m_switchCounts[fromIndex].size()) {
            return 0;
        }
        return m_switchCounts[fromIndex][toIndex];
    }

    uint64_t GetHysteresisSuppressedCount() const
    {
        return m_hysteresisSuppressed;
    }

    uint64_t GetDwellSuppressedCount() const
    {
        return m_dwellSuppressed;
    }

    uint64_t GetConfirmationSuppressedCount() const
    {
        return m_confirmationSuppressed;
    }

    uint64_t GetForcedSwitchCount() const
    {
        return m_forcedSwitches;
    }

    double GetBandwidthMbps(BandType type) const
    {
        auto it = m_bands.find(type);
        if (it == m_bands.end()) {
            return UtcThresholds::SUB6_BANDWIDTH_MHZ;
        }
        return it->second.bandwidthMHz *
               UtcThresholds::BANDWIDTH_TO_RATE_FACTOR;
    }

private:
    static double ClampUnit(double value)
    {
        return std::max(0.0, std::min(1.0, value));
    }

    double GetBandLoadFraction(BandType type, uint16_t excludedNodeId) const
    {
        uint32_t total = 0;
        uint32_t onBand = 0;
        for (const auto& entry : m_nodeBand) {
            if (entry.first == excludedNodeId) {
                continue;
            }
            ++total;
            if (entry.second == type) {
                ++onBand;
            }
        }
        return total > 0
            ? static_cast<double>(onBand) / static_cast<double>(total)
            : 0.0;
    }

    double EstimateCandidateSnrDb(BandType type,
                                  uint16_t nodeId,
                                  double measuredSnrDb,
                                  bool hasMeasuredSnr,
                                  double distanceKm,
                                  uint8_t powerLevel) const
    {
        const double distanceMeters = std::max(1.0, distanceKm * 1000.0);
        double predictedSnrDb = LinkBudgetModel::EstimateSnrDb(
            distanceMeters,
            static_cast<uint8_t>(type),
            powerLevel);

        // The current-band measurement is not reused as if it were a
        // measurement of every candidate.  Instead, it only supplies a bounded
        // common calibration residual for the existing link-budget estimator.
        const auto currentIt = m_nodeBand.find(nodeId);
        if (hasMeasuredSnr && currentIt != m_nodeBand.end()) {
            const double currentPredictionDb =
                LinkBudgetModel::EstimateSnrDb(
                    distanceMeters,
                    static_cast<uint8_t>(currentIt->second),
                    powerLevel);
            const double residualDb = std::max(
                -UtcThresholds::BAND_SELECTION_SNR_RESIDUAL_LIMIT_DB,
                std::min(
                    UtcThresholds::BAND_SELECTION_SNR_RESIDUAL_LIMIT_DB,
                    measuredSnrDb - currentPredictionDb));
            predictedSnrDb += residualDb;
        }
        return predictedSnrDb;
    }

    double CalculateBandScore(BandType type,
                              uint16_t nodeId,
                              double measuredSnrDb,
                              bool hasMeasuredSnr,
                              double distanceKm,
                              uint8_t powerLevel) const
    {
        auto it = m_bands.find(type);
        if (it == m_bands.end() || !it->second.isActive) {
            return -std::numeric_limits<double>::infinity();
        }
        const BandConfig& cfg = it->second;
        // The configured coverage is already the usable system coverage.
        // Do not silently shrink 5.0/0.8/0.1 km by an additional margin.
        const double effectiveCoverageKm = cfg.coverageKm;
        if (distanceKm > effectiveCoverageKm) {
            return -std::numeric_limits<double>::infinity();
        }

        const double normalizedBandwidth = cfg.bandwidthMHz /
            UtcThresholds::BAND_SELECTION_BANDWIDTH_REFERENCE_MHZ;
        const double maximumNormalizedBandwidth =
            UtcThresholds::THZ_BANDWIDTH_MHZ /
            UtcThresholds::BAND_SELECTION_BANDWIDTH_REFERENCE_MHZ;
        const double capacityUtility = ClampUnit(
            std::log1p(normalizedBandwidth) /
            std::log1p(maximumNormalizedBandwidth));
        const double predictedSnrDb = EstimateCandidateSnrDb(
            type,
            nodeId,
            measuredSnrDb,
            hasMeasuredSnr,
            distanceKm,
            powerLevel);
        const double linkQualityUtility = ClampUnit(
            (predictedSnrDb - UtcThresholds::BAND_SELECTION_SNR_MIN_DB) /
            (UtcThresholds::BAND_SELECTION_SNR_REFERENCE_DB -
             UtcThresholds::BAND_SELECTION_SNR_MIN_DB));
        const double coverageUtility = ClampUnit(
            1.0 - distanceKm / effectiveCoverageKm);
        const double loadPenalty = GetBandLoadFraction(type, nodeId);
        return capacityUtility *
                   UtcThresholds::BAND_SELECTION_CAPACITY_WEIGHT +
               linkQualityUtility *
                   UtcThresholds::BAND_SELECTION_SNR_WEIGHT +
               coverageUtility *
                   UtcThresholds::BAND_SELECTION_COVERAGE_WEIGHT -
               loadPenalty *
                   UtcThresholds::BAND_SELECTION_LOAD_PENALTY_WEIGHT;
    }

    bool ApplySwitch(uint16_t nodeId,
                     BandType newBand,
                     uint64_t currentTimeUs,
                     bool resetPending)
    {
        if (m_bands.find(newBand) == m_bands.end()) {
            return false;
        }

        auto oldIt = m_nodeBand.find(nodeId);
        if (oldIt == m_nodeBand.end()) {
            m_nodeBand[nodeId] = newBand;
            BandSelectionState& state = m_selectionStates[nodeId];
            state.pendingBand = newBand;
            state.consecutiveSelections = 0;
            state.lastSwitchTimeUs = currentTimeUs;
            return false;
        }

        const BandType oldBand = oldIt->second;
        if (oldBand == newBand) {
            if (resetPending) {
                BandSelectionState& state = m_selectionStates[nodeId];
                state.pendingBand = newBand;
                state.consecutiveSelections = 0;
            }
            return false;
        }

        oldIt->second = newBand;
        BandSelectionState& state = m_selectionStates[nodeId];
        state.pendingBand = newBand;
        state.consecutiveSelections = 0;
        state.lastSwitchTimeUs = currentTimeUs;

        const uint8_t oldIndex = static_cast<uint8_t>(oldBand);
        const uint8_t newIndex = static_cast<uint8_t>(newBand);
        if (oldIndex < m_switchCounts.size() &&
            newIndex < m_switchCounts[oldIndex].size()) {
            m_switchCounts[oldIndex][newIndex]++;
        }
        return true;
    }

    std::map<BandType, BandConfig> m_bands;
    std::map<uint16_t, BandType> m_nodeBand;
    std::map<uint16_t, BandSelectionState> m_selectionStates;
    std::array<std::array<uint64_t, 3>, 3> m_switchCounts{};
    uint64_t m_hysteresisSuppressed = 0;
    uint64_t m_dwellSuppressed = 0;
    uint64_t m_confirmationSuppressed = 0;
    uint64_t m_forcedSwitches = 0;
};

} // namespace utc

#endif // MULTI_BAND_H
