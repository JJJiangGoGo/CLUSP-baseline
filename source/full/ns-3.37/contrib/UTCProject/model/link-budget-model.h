#ifndef LINK_BUDGET_MODEL_H
#define LINK_BUDGET_MODEL_H

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "utc-thresholds.h"

namespace utc {

// Shared free-space link budget used by both terminal SNR reports and the
// Spectrum backend's reliable-rate limiter.  It intentionally models S/N,
// not SINR: co-channel interference is handled by separate project modules.
class LinkBudgetModel {
public:
    static double EstimateSnrDb(double distanceMeters,
                                uint8_t bandId,
                                uint8_t powerLevel)
    {
        distanceMeters = std::max(1.0, distanceMeters);
        const double frequencyHz = GetBandCenterHz(bandId);
        const double wavelengthMeters =
            UtcThresholds::SPEED_OF_LIGHT_MPS / frequencyHz;
        const double pathLossLinear = std::pow(
            4.0 * std::acos(-1.0) * distanceMeters / wavelengthMeters,
            2.0);
        const double effectiveTxDbm =
            GetBandMaxTxDbm(bandId) + GetBandLinkGainDb(bandId) -
            GetPowerBackoffDb(powerLevel);
        const double receivedPowerW = DbmToW(effectiveTxDbm) /
            std::max(1.0, pathLossLinear);
        const double noiseFigureLinear = std::pow(
            10.0, UtcThresholds::SPECTRUM_NOISE_FIGURE_DB / 10.0);
        const double noisePowerW =
            UtcThresholds::SPECTRUM_BOLTZMANN_CONSTANT *
            UtcThresholds::SPECTRUM_THERMAL_TEMPERATURE_K *
            noiseFigureLinear * GetBandBandwidthHz(bandId);
        const double snrLinear = receivedPowerW /
            std::max(1e-30, noisePowerW);
        return 10.0 * std::log10(std::max(1e-30, snrLinear));
    }

    static double EstimateReliableRateMbps(double distanceMeters,
                                           uint8_t bandId,
                                           uint8_t powerLevel,
                                           bool controlFrame)
    {
        const double snrDb = EstimateSnrDb(
            distanceMeters, bandId, powerLevel);
        const double snrLinear = std::pow(10.0, snrDb / 10.0);
        const double bandwidthHz = GetBandBandwidthHz(bandId);
        const double capacityMbps = bandwidthHz *
            std::log2(1.0 + snrLinear) / 1e6;
        const double safeCapacityMbps = capacityMbps *
            UtcThresholds::SPECTRUM_RELIABLE_RATE_SAFETY_FACTOR;
        const double configuredLimitMbps = controlFrame
            ? UtcThresholds::SPECTRUM_SHARED_CONTROL_PHY_RATE_MBPS
            : GetBandRateLimitMbps(bandId);
        return std::max(
            UtcThresholds::SPECTRUM_MIN_RELIABLE_PHY_RATE_MBPS,
            std::min(configuredLimitMbps, safeCapacityMbps));
    }

    static double GetBandCenterHz(uint8_t bandId)
    {
        switch (std::min<uint8_t>(bandId, 2)) {
            case 1:
                return UtcThresholds::MMWAVE_CENTER_FREQUENCY_GHZ * 1e9;
            case 2:
                return UtcThresholds::THZ_CENTER_FREQUENCY_GHZ * 1e9;
            case 0:
            default:
                return UtcThresholds::SUB6_CENTER_FREQUENCY_GHZ * 1e9;
        }
    }

    static double GetBandBandwidthHz(uint8_t bandId)
    {
        switch (std::min<uint8_t>(bandId, 2)) {
            case 1:
                return UtcThresholds::MMWAVE_BANDWIDTH_MHZ * 1e6;
            case 2:
                return UtcThresholds::THZ_BANDWIDTH_MHZ * 1e6;
            case 0:
            default:
                return UtcThresholds::SUB6_BANDWIDTH_MHZ * 1e6;
        }
    }

    static double GetBandMaxTxDbm(uint8_t bandId)
    {
        switch (std::min<uint8_t>(bandId, 2)) {
            case 1:
                return UtcThresholds::MMWAVE_MAX_TX_POWER_DBM;
            case 2:
                return UtcThresholds::THZ_MAX_TX_POWER_DBM;
            case 0:
            default:
                return UtcThresholds::SUB6_MAX_TX_POWER_DBM;
        }
    }

    static double GetBandLinkGainDb(uint8_t bandId)
    {
        switch (std::min<uint8_t>(bandId, 2)) {
            case 1:
                return UtcThresholds::SPECTRUM_MMWAVE_COMBINED_LINK_GAIN_DB;
            case 2:
                return UtcThresholds::SPECTRUM_THZ_COMBINED_LINK_GAIN_DB;
            case 0:
            default:
                return UtcThresholds::SPECTRUM_SUB6_COMBINED_LINK_GAIN_DB;
        }
    }

    static double GetPowerBackoffDb(uint8_t powerLevel)
    {
        switch (std::min<uint8_t>(powerLevel, 3)) {
            case 0:
                return UtcThresholds::SPECTRUM_LOW_POWER_BACKOFF_DB;
            case 1:
                return UtcThresholds::SPECTRUM_MEDIUM_POWER_BACKOFF_DB;
            case 2:
                return UtcThresholds::SPECTRUM_HIGH_POWER_BACKOFF_DB;
            case 3:
            default:
                return UtcThresholds::SPECTRUM_MAX_POWER_BACKOFF_DB;
        }
    }

    static double GetBandRateLimitMbps(uint8_t bandId)
    {
        switch (std::min<uint8_t>(bandId, 2)) {
            case 1:
                return UtcThresholds::SPECTRUM_MMWAVE_MAX_PHY_RATE_MBPS;
            case 2:
                return UtcThresholds::SPECTRUM_THZ_MAX_PHY_RATE_MBPS;
            case 0:
            default:
                return UtcThresholds::SPECTRUM_SUB6_MAX_PHY_RATE_MBPS;
        }
    }

private:
    static double DbmToW(double dbm)
    {
        return std::pow(10.0, (dbm - 30.0) / 10.0);
    }
};

} // namespace utc

#endif // LINK_BUDGET_MODEL_H
