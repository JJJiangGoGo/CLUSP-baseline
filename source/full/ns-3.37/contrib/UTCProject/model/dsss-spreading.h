#ifndef UTC_DSSS_SPREADING_H
#define UTC_DSSS_SPREADING_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <map>

#include "utc-thresholds.h"
#include "dqn-scheduler.h"

namespace utc {

/**
 * System-level direct-sequence spread-spectrum abstraction.
 *
 * The project Spectrum PHY transports packets rather than individual chips.
 * This class models both despreading processing gain and the information-rate
 * penalty caused by chip expansion.  DSSS can operate in either:
 *   - always-on mode; or
 *   - interference-scoped mode, where only frames inside the configured
 *     time/band/channel/node scope are spread.
 */
class DsssSpreading {
public:
    struct Config {
        bool enabled = false;
        uint16_t spreadingFactor = UtcThresholds::DSSS_DEFAULT_SPREADING_FACTOR;
        bool interferenceScoped = false;
        bool adaptiveDetectionScoped = false;
        uint64_t startUs = 0;
        uint64_t endUs = std::numeric_limits<uint64_t>::max();
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        uint16_t targetNodeId = 0;
    };

    static void Configure(bool enabled,
                          uint16_t spreadingFactor,
                          bool interferenceScoped = false,
                          uint64_t startUs = 0,
                          uint64_t endUs = std::numeric_limits<uint64_t>::max(),
                          uint8_t bandId = 0,
                          uint8_t channelId = 0,
                          uint16_t targetNodeId = 0,
                          bool adaptiveDetectionScoped = false)
    {
        Config& config = GetConfig();
        config.enabled = enabled;
        config.spreadingFactor = NormalizeFactor(spreadingFactor);
        config.interferenceScoped = interferenceScoped;
        config.adaptiveDetectionScoped = adaptiveDetectionScoped;
        config.startUs = startUs;
        config.endUs = endUs;
        if (config.endUs < config.startUs) {
            std::swap(config.startUs, config.endUs);
        }
        config.bandId = std::min<uint8_t>(bandId, 2);
        config.channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        config.targetNodeId = targetNodeId;
        GetStats() = Stats{};
        GetAdaptiveScopes().clear();
    }

    static bool IsEnabled()
    {
        return GetConfig().enabled && GetConfig().spreadingFactor > 1;
    }

    static bool IsInterferenceScoped()
    {
        return IsStaticInterferenceScoped() || IsAdaptiveDetectionScoped();
    }

    static bool IsStaticInterferenceScoped()
    {
        return IsEnabled() && GetConfig().interferenceScoped;
    }

    static bool IsAdaptiveDetectionScoped()
    {
        return IsEnabled() && GetConfig().adaptiveDetectionScoped;
    }

    static uint16_t GetSpreadingFactor()
    {
        return IsEnabled() ? GetConfig().spreadingFactor : 1;
    }

    static uint64_t GetProtectedStartUs()
    {
        return GetConfig().startUs;
    }

    static uint64_t GetProtectedEndUs()
    {
        return GetConfig().endUs;
    }

    static uint8_t GetProtectedBandId()
    {
        return GetConfig().bandId;
    }

    static uint8_t GetProtectedChannelId()
    {
        return GetConfig().channelId;
    }

    static uint16_t GetProtectedTargetNodeId()
    {
        return GetConfig().targetNodeId;
    }

    static double GetProcessingGainLinear()
    {
        return static_cast<double>(GetSpreadingFactor());
    }

    static double GetProcessingGainDb()
    {
        return 10.0 * std::log10(GetProcessingGainLinear());
    }

    /**
     * Feed the existing center-side AI interference verdict into DSSS scope.
     * The short hold interval preserves the detector/self-heal hysteresis and
     * avoids protection flapping between adjacent superframes.
     */
    static void ReportInterferenceDetection(uint64_t timeUs,
                                            uint16_t nodeId,
                                            uint8_t bandId,
                                            uint8_t channelId,
                                            bool formalDetected)
    {
        if (!IsAdaptiveDetectionScoped()) {
            return;
        }
        auto& scopes = GetAdaptiveScopes();
        auto it = scopes.find(nodeId);
        if (!formalDetected) {
            if (it != scopes.end() && timeUs >= it->second.expiresUs) {
                scopes.erase(it);
                ++GetStats().adaptiveScopeExpirations;
            }
            return;
        }
        const uint64_t holdUs =
            UtcThresholds::SCHED_SUPERFRAME_DURATION_US *
            static_cast<uint64_t>(UtcThresholds::SELF_HEAL_CONFIRM_COUNT + 1u);
        ActiveScope& scope = scopes[nodeId];
        if (scope.expiresUs <= timeUs) {
            ++GetStats().adaptiveScopeActivations;
        }
        scope.bandId = std::min<uint8_t>(bandId, 2);
        scope.channelId = static_cast<uint8_t>(
            channelId % UtcThresholds::MULTI_CHANNEL_COUNT);
        scope.expiresUs = timeUs > UINT64_MAX - holdUs
            ? UINT64_MAX
            : timeUs + holdUs;
    }

    static bool IsDynamicProtectionActive(uint64_t timeUs,
                                          uint16_t nodeId,
                                          uint8_t bandId,
                                          uint8_t channelId)
    {
        if (!IsAdaptiveDetectionScoped()) {
            return false;
        }
        auto& scopes = GetAdaptiveScopes();
        auto it = scopes.find(nodeId);
        if (it == scopes.end()) {
            return false;
        }
        if (timeUs >= it->second.expiresUs) {
            scopes.erase(it);
            ++GetStats().adaptiveScopeExpirations;
            return false;
        }
        return bandId == it->second.bandId &&
               channelId == it->second.channelId;
    }

    static bool ShouldProtect(uint64_t timeUs,
                              uint8_t bandId,
                              uint8_t channelId,
                              uint16_t nodeId)
    {
        if (!IsEnabled()) {
            return false;
        }
        const Config& config = GetConfig();
        if (DqnScheduler::RequestDsss(nodeId)) {
            return true;
        }
        if (config.adaptiveDetectionScoped) {
            return IsDynamicProtectionActive(
                timeUs, nodeId, bandId, channelId);
        }
        if (!config.interferenceScoped) {
            return true;
        }
        if (timeUs < config.startUs || timeUs >= config.endUs ||
            bandId != config.bandId ||
            channelId != config.channelId) {
            return false;
        }
        return config.targetNodeId == 0 || nodeId == config.targetNodeId;
    }

    static double ApplyInformationRatePenalty(double rateMbps,
                                               bool businessFrame,
                                               uint64_t timeUs,
                                               uint8_t bandId,
                                               uint8_t channelId,
                                               uint16_t nodeId,
                                               bool recordStatistics = true)
    {
        if (!businessFrame || !IsEnabled()) {
            return rateMbps;
        }
        if (!ShouldProtect(timeUs, bandId, channelId, nodeId)) {
            if (recordStatistics) {
                ++GetStats().bypassedBusinessFrames;
            }
            return rateMbps;
        }
        if (recordStatistics) {
            ++GetStats().rateLimitedFrames;
        }
        return std::max(UtcThresholds::DSSS_MIN_INFORMATION_RATE_MBPS,
                        rateMbps / GetProcessingGainLinear());
    }

    static double CalculatePostDespreadBer(double jammerToSignalDb,
                                           double baselineSnrDb)
    {
        const double jammerToSignal = std::pow(10.0,
                                               jammerToSignalDb / 10.0);
        const double noiseToSignal = std::pow(10.0,
                                             -baselineSnrDb / 10.0);
        const double residualJammer = jammerToSignal /
            GetProcessingGainLinear();
        const double sinrLinear = 1.0 /
            std::max(1e-30, residualJammer + noiseToSignal);
        return 0.5 * std::erfc(std::sqrt(std::max(0.0, sinrLinear)));
    }

    static void RecordAffectedFrame(uint64_t encodedBits)
    {
        if (!IsEnabled()) {
            return;
        }
        ++GetStats().affectedFrames;
        GetStats().informationBits += encodedBits;
        GetStats().transmittedChips +=
            encodedBits * static_cast<uint64_t>(GetSpreadingFactor());
    }

    static void PrintStatistics()
    {
        const Config& config = GetConfig();
        const Stats& stats = GetStats();
        std::printf("\n==================== DSSS扩频统计 ====================\n");
        const char* modeName = !IsEnabled()
            ? "未启用"
            : (IsAdaptiveDetectionScoped()
                ? "AI检测自适应"
                : (IsStaticInterferenceScoped()
                    ? "BER静态干扰窗口"
                    : "全程扩频"));
        std::printf("状态: %s，扩频因子=%u，处理增益=%.2f dB，模式=%s\n",
                    IsEnabled() ? "启用" : "禁用",
                    GetSpreadingFactor(),
                    GetProcessingGainDb(),
                    modeName);
        if (IsStaticInterferenceScoped()) {
            std::printf("保护范围: %.3f~%.3f s，频段=%u 信道=%u 目标节点=%u\n",
                        static_cast<double>(config.startUs) / 1e6,
                        static_cast<double>(config.endUs) / 1e6,
                        config.bandId,
                        config.channelId,
                        config.targetNodeId);
        }
        std::printf("受保护干扰帧: %llu，信息比特/等效发送码片: %llu/%llu\n",
                    static_cast<unsigned long long>(stats.affectedFrames),
                    static_cast<unsigned long long>(stats.informationBits),
                    static_cast<unsigned long long>(stats.transmittedChips));
        std::printf("空口速率折算/正常旁路业务帧: %llu/%llu\n",
                    static_cast<unsigned long long>(stats.rateLimitedFrames),
                    static_cast<unsigned long long>(stats.bypassedBusinessFrames));
        if (IsAdaptiveDetectionScoped()) {
            std::printf("AI保护范围激活/到期: %llu/%llu，当前活动节点=%zu\n",
                        static_cast<unsigned long long>(
                            stats.adaptiveScopeActivations),
                        static_cast<unsigned long long>(
                            stats.adaptiveScopeExpirations),
                        GetAdaptiveScopes().size());
        }
        std::printf("说明: 仅被保护范围命中的业务帧承担码片空口开销；范围外业务保持原PHY速率。\n");
        std::printf("======================================================\n");
    }

private:
    struct ActiveScope {
        uint8_t bandId = 0;
        uint8_t channelId = 0;
        uint64_t expiresUs = 0;
    };

    struct Stats {
        uint64_t affectedFrames = 0;
        uint64_t informationBits = 0;
        uint64_t transmittedChips = 0;
        uint64_t rateLimitedFrames = 0;
        uint64_t bypassedBusinessFrames = 0;
        uint64_t adaptiveScopeActivations = 0;
        uint64_t adaptiveScopeExpirations = 0;
    };

    static Config& GetConfig()
    {
        static Config config;
        return config;
    }

    static Stats& GetStats()
    {
        static Stats stats;
        return stats;
    }

    static std::map<uint16_t, ActiveScope>& GetAdaptiveScopes()
    {
        static std::map<uint16_t, ActiveScope> scopes;
        return scopes;
    }

    static uint16_t NormalizeFactor(uint16_t factor)
    {
        factor = std::max<uint16_t>(1, std::min<uint16_t>(
            factor, UtcThresholds::DSSS_MAX_SPREADING_FACTOR));
        uint16_t normalized = 1;
        while (static_cast<uint16_t>(normalized << 1u) <= factor) {
            normalized = static_cast<uint16_t>(normalized << 1u);
        }
        return normalized;
    }
};

} // namespace utc

#endif // UTC_DSSS_SPREADING_H
