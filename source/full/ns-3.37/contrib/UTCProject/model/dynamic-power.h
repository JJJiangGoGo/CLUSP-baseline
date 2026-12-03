// dynamic-power.h
#ifndef DYNAMIC_POWER_H
#define DYNAMIC_POWER_H

#include <cstdint>
#include <cstdio>
#include <map>
#include <utility>
#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 动态功率控制器
//==============================================================================
class DynamicPowerController {
public:
    static constexpr uint8_t POWER_LEVEL_LOW = 0;
    static constexpr uint8_t POWER_LEVEL_MEDIUM = 1;
    static constexpr uint8_t POWER_LEVEL_HIGH = 2;
    static constexpr uint8_t POWER_LEVEL_MAX = 3;

    static void Configure(
        uint32_t tLowMs = UtcThresholds::POWER_T_LOW_MS,
        uint32_t tHighMs = UtcThresholds::POWER_T_HIGH_MS,
        double lowSnrThreshold = UtcThresholds::POWER_UP_THRESHOLD,
        double highSnrThreshold = UtcThresholds::POWER_DOWN_THRESHOLD) {
        m_tLowMs = tLowMs;
        m_tHighMs = tHighMs;
        m_lowSnrThreshold = lowSnrThreshold;
        m_highSnrThreshold = highSnrThreshold;
        printf("[动态功率] 配置: T_low=%ums, T_high=%ums, LowThresh=%.1fdB, HighThresh=%.1fdB\n",
               m_tLowMs, m_tHighMs, m_lowSnrThreshold, m_highSnrThreshold);
    }

    static void SetEnabled(bool enabled) { m_enabled = enabled; }
    static bool IsEnabled() { return m_enabled; }

    static void UpdateSnr(uint16_t nodeId, double snr, double timestamp);

    static uint8_t GetCurrentPowerLevel(uint16_t nodeId);

    static void SetInitialPowerLevel(uint16_t nodeId, uint8_t level);

    static std::pair<bool, uint8_t> UpdatePower(uint16_t nodeId, double currentSnr, double timestamp);

    static std::map<uint16_t, uint8_t> UpdateAllPowers(
        const std::map<uint16_t, double>& nodeSnrMap, double timestam);

    static void ResetNode(uint16_t nodeId);

    static void PrintSummary();

    static const char* PowerLevelToString(uint8_t level);

private:
    struct NodePowerState {
        uint8_t currentPower;
        double currentSnr;
        double snrUpdateTime;
        double lowSnrStartTime;
        double highSnrStartTime;
        uint32_t powerUpCount;
        uint32_t powerDownCount;

        NodePowerState()
            : currentPower(POWER_LEVEL_MEDIUM),
              currentSnr(20.0),
              snrUpdateTime(0.0),
              lowSnrStartTime(-1.0),
              highSnrStartTime(-1.0),
              powerUpCount(0),
              powerDownCount(0) {}
    };

    static std::map<uint16_t, NodePowerState> m_states;
    static uint32_t m_tLowMs;
    static uint32_t m_tHighMs;
    static double m_lowSnrThreshold;
    static double m_highSnrThreshold;
    static bool m_enabled;

    static int8_t ClassifySnrState(double snr);
    static uint8_t AdjustPower(uint16_t nodeId, int8_t direction);
};

} // namespace utc

#endif // DYNAMIC_POWER_H