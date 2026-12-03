// dynamic-power.cc
#include "dynamic-power.h"
#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 静态成员定义
//==============================================================================
std::map<uint16_t, DynamicPowerController::NodePowerState> DynamicPowerController::m_states;
uint32_t DynamicPowerController::m_tLowMs =UtcThresholds::POWER_T_LOW_MS;
uint32_t DynamicPowerController::m_tHighMs =UtcThresholds::POWER_T_HIGH_MS;
double DynamicPowerController::m_lowSnrThreshold =UtcThresholds::POWER_UP_THRESHOLD;
double DynamicPowerController::m_highSnrThreshold =UtcThresholds::POWER_DOWN_THRESHOLD;
bool DynamicPowerController::m_enabled = true;

//==============================================================================
// UpdateSnr
//==============================================================================
void DynamicPowerController::UpdateSnr(uint16_t nodeId, double snr, double timestamp) {
    auto& state = m_states[nodeId];
    double oldSnr = state.currentSnr;
    state.currentSnr = snr;
    state.snrUpdateTime = timestamp;

    int8_t newState = ClassifySnrState(snr);
    int8_t oldState = ClassifySnrState(oldSnr);

    if (newState != oldState) {
        if (newState == 1) {
            state.lowSnrStartTime = timestamp;
            state.highSnrStartTime = -1.0;
        } else if (newState == 2) {
            state.highSnrStartTime = timestamp;
            state.lowSnrStartTime = -1.0;
        } else {
            state.lowSnrStartTime = -1.0;
            state.highSnrStartTime = -1.0;
        }
    }
}

//==============================================================================
// GetCurrentPowerLevel
//==============================================================================
uint8_t DynamicPowerController::GetCurrentPowerLevel(uint16_t nodeId) {
    auto it = m_states.find(nodeId);
    return it == m_states.end() ? POWER_LEVEL_MEDIUM : it->second.currentPower;
}

//==============================================================================
// SetInitialPowerLevel
//==============================================================================
void DynamicPowerController::SetInitialPowerLevel(uint16_t nodeId, uint8_t level) {
    m_states[nodeId].currentPower = (level > POWER_LEVEL_MAX) ? POWER_LEVEL_MAX : level;
}

//==============================================================================
// ClassifySnrState
//==============================================================================
int8_t DynamicPowerController::ClassifySnrState(double snr) {
    if (snr < m_lowSnrThreshold) return 1;
    if (snr > m_highSnrThreshold) return 2;
    return 0;
}

//==============================================================================
// AdjustPower
//==============================================================================
uint8_t DynamicPowerController::AdjustPower(uint16_t nodeId, int8_t direction) {
    auto& state = m_states[nodeId];
    int newPower = static_cast<int>(state.currentPower) + direction;

    if (newPower < 0) newPower = 0;
    if (newPower > POWER_LEVEL_MAX) newPower = POWER_LEVEL_MAX;

    if (newPower != static_cast<int>(state.currentPower)) {
        if (direction > 0) {
            state.powerUpCount++;
            // printf("[动态功率] Node %u 功率提升: level %u -> %d (低SNR持续%ums)\n",
            //        nodeId, state.currentPower, newPower, m_tLowMs);
        } else if (direction < 0) {
            state.powerDownCount++;
            // printf("[动态功率] Node %u 功率降低: level %u -> %d (高SNR持续%ums)\n",
            //        nodeId, state.currentPower, newPower, m_tHighMs);
        }
        state.currentPower = static_cast<uint8_t>(newPower);
    }

    return state.currentPower;
}

//==============================================================================
// UpdatePower
//==============================================================================
std::pair<bool, uint8_t> DynamicPowerController::UpdatePower(uint16_t nodeId, double currentSnr, double timestamp) {
    if (!m_enabled) {
        return {false, GetCurrentPowerLevel(nodeId)};
    }
    auto it = m_states.find(nodeId);
    if (it == m_states.end()) {
        NodePowerState defaultState;
        if (currentSnr > 0) {
            defaultState.currentSnr = currentSnr;
        }
        m_states[nodeId] = defaultState;
        it = m_states.find(nodeId);
    }

    auto& state = it->second;

    if (currentSnr > 0) {
        UpdateSnr(nodeId, currentSnr, timestamp);
    }

    int8_t snrState = ClassifySnrState(state.currentSnr);
    bool needAdjust = false;
    int8_t adjustDirection = 0;

    if (snrState == 1 && state.lowSnrStartTime > 0 && state.currentPower < POWER_LEVEL_MAX) {
        needAdjust = true;
        adjustDirection = 1;
    } else if (snrState == 2 && state.highSnrStartTime > 0 && state.currentPower > POWER_LEVEL_LOW) {
        needAdjust = true;
        adjustDirection = -1;
    }

    uint8_t newPower = state.currentPower;
    if (needAdjust) {
        newPower = AdjustPower(nodeId, adjustDirection);
    }

    return {needAdjust, newPower};
}

//==============================================================================
// UpdateAllPowers
//==============================================================================
std::map<uint16_t, uint8_t> DynamicPowerController::UpdateAllPowers(
    const std::map<uint16_t, double>& nodeSnrMap, double timestam) {
    std::map<uint16_t, uint8_t> adjustments;
    for (const auto& kv : nodeSnrMap) {
        auto result = UpdatePower(kv.first, kv.second, timestam);
        if (result.first) {
            adjustments[kv.first] = result.second;
        }
    }
    return adjustments;
}

//==============================================================================
// ResetNode
//==============================================================================
void DynamicPowerController::ResetNode(uint16_t nodeId) {
    m_states.erase(nodeId);
}

//==============================================================================
// PrintSummary
//==============================================================================
void DynamicPowerController::PrintSummary() {
    uint32_t lowCount = 0, medCount = 0, highCount = 0;
    uint32_t totalUp = 0, totalDown = 0;

    for (const auto& kv : m_states) {
        switch (kv.second.currentPower) {
            case POWER_LEVEL_LOW: lowCount++; break;
            case POWER_LEVEL_MEDIUM: medCount++; break;
            case POWER_LEVEL_HIGH: highCount++; break;
            default: break;
        }
        totalUp += kv.second.powerUpCount;
        totalDown += kv.second.powerDownCount;
    }

    printf("[动态功率] 状态=%s 功率分布: Low=%u, Med=%u, High=%u | 调整: Up=%u, Down=%u\n",
           m_enabled ? "启用" : "禁用",
           lowCount, medCount, highCount, totalUp, totalDown);
}

//==============================================================================
// PowerLevelToString
//==============================================================================
const char* DynamicPowerController::PowerLevelToString(uint8_t level) {
    switch (level) {
        case POWER_LEVEL_LOW: return "LOW";
        case POWER_LEVEL_MEDIUM: return "MEDIUM";
        case POWER_LEVEL_HIGH: return "HIGH";
        default: return "UNKNOWN";
    }
}

} // namespace utc