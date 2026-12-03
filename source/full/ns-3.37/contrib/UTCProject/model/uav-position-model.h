#ifndef UAV_POSITION_MODEL_H
#define UAV_POSITION_MODEL_H

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "utc-thresholds.h"

namespace utc {

enum class UavDistanceModel : uint8_t {
    LEGACY_BUCKETS = 0,
    UNIFORM_AREA = 1,
    MULTIBAND_VALIDATION = 2,
    CLUSTERED_AREA = 3
};

enum class UavMobilityMode : uint8_t {
    STATIC = 0,
    LINEAR = 1
};

struct UavPosition2d {
    double xKm = 0.0;
    double yKm = 0.0;
    // The existing position record is also the single runtime ground-truth
    // state.  Navigation estimates remain in UavNode and are intentionally
    // separate from these radio/world coordinates.
    uint16_t nodeId = 0;
    double zMeters = UtcThresholds::SPECTRUM_CENTER_ALTITUDE_M;
    double vxMps = 0.0;
    double vyMps = 0.0;
    double vzMps = 0.0;
    uint64_t lastUpdateTimeUs = 0;
    // Linear mobility is locally bounded around the initial formation point.
    // This preserves the clustered deployment instead of allowing ballistic
    // straight-line motion to diffuse every node toward the scene boundary.
    double mobilityAnchorXKm = 0.0;
    double mobilityAnchorYKm = 0.0;
    double mobilityRadiusMeters = 0.0;
};

struct UavPositionMeters {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct UavVelocityMps {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct UavDistanceSummary {
    double minimumKm = 0.0;
    double meanKm = 0.0;
    double p10Km = 0.0;
    double p25Km = 0.0;
    double medianKm = 0.0;
    double p75Km = 0.0;
    double p90Km = 0.0;
    double p99Km = 0.0;
    double maximumKm = 0.0;
    uint32_t withinThzCoverage = 0;
    uint32_t withinMmwaveCoverage = 0;
    uint32_t outsideMmwaveCoverage = 0;
    uint64_t positionFingerprint = 0;
};

// A single, reproducible two-dimensional position source shared by band
// selection, legacy propagation timing, ns-3 Mobility and MIMO geometry.
// Positions are generated once during scenario initialization and never
// re-randomized by a distance query.
class UavPositionModel {
public:
    static bool Configure(const std::string& modelName,
                          uint32_t nodeCount,
                          double scenarioRadiusKm,
                          double minimumRadiusKm,
                          double clusterSigmaKm,
                          uint32_t positionSeed,
                          std::string* error = nullptr)
    {
        UavDistanceModel model = UavDistanceModel::CLUSTERED_AREA;
        if (!ParseModel(modelName, model)) {
            SetError(error,
                "distanceModel must be legacy_buckets, clustered_area, "
                "uniform_area or multiband_validation");
            return false;
        }
        if (nodeCount == 0) {
            SetError(error, "distance model requires at least one UAV");
            return false;
        }
        if (!(minimumRadiusKm >= 0.0) ||
            !(scenarioRadiusKm > minimumRadiusKm)) {
            SetError(error,
                "scenarioRadiusKm must be greater than minRadiusKm >= 0");
            return false;
        }
        if (!(clusterSigmaKm > 0.0)) {
            SetError(error, "clusterSigmaKm must be greater than zero");
            return false;
        }
        if (model == UavDistanceModel::MULTIBAND_VALIDATION &&
            scenarioRadiusKm < UtcThresholds::MMWAVE_COVERAGE_KM) {
            SetError(error,
                "multiband_validation requires scenarioRadiusKm >= "
                "mmWave coverage");
            return false;
        }

        State& state = MutableState();
        state.model = model;
        state.scenarioRadiusKm = scenarioRadiusKm;
        state.minimumRadiusKm = minimumRadiusKm;
        state.clusterSigmaKm = clusterSigmaKm;
        state.positionSeed = positionSeed;
        state.clusterCount = 0;
        state.positions.clear();
        state.positions.reserve(nodeCount);

        std::mt19937 random(positionSeed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        const double twoPi = 2.0 * std::acos(-1.0);

        if (model == UavDistanceModel::LEGACY_BUCKETS) {
            for (uint32_t index = 0; index < nodeCount; ++index) {
                const uint16_t nodeId = static_cast<uint16_t>(index + 1);
                const double radiusKm =
                    UtcThresholds::GetNodeDistanceKm(nodeId);
                const double angle = twoPi * static_cast<double>(index) /
                    static_cast<double>(nodeCount);
                state.positions.push_back({
                    radiusKm * std::cos(angle),
                    radiusKm * std::sin(angle)
                });
            }
        }
        else if (model == UavDistanceModel::UNIFORM_AREA) {
            for (uint32_t index = 0; index < nodeCount; ++index) {
                state.positions.push_back(GenerateAreaUniformPosition(
                    minimumRadiusKm,
                    scenarioRadiusKm,
                    unit(random),
                    twoPi * unit(random)));
            }
        }
        else if (model == UavDistanceModel::CLUSTERED_AREA) {
            struct Cluster {
                UavPosition2d center;
                double sigmaKm = 0.0;
                double weight = 0.0;
            };
            std::vector<Cluster> clusters;
            const double nearUpperKm = std::min(
                scenarioRadiusKm,
                std::max(minimumRadiusKm,
                         UtcThresholds::THZ_COVERAGE_KM));
            const double middleUpperKm = std::min(
                scenarioRadiusKm,
                std::max(nearUpperKm,
                         UtcThresholds::MMWAVE_COVERAGE_KM));

            // Keep local clustering, but distribute the cluster centres around
            // the complete scene instead of drawing every azimuth independently.
            // With only seven centres, independent draws can legitimately bunch
            // into one or two directions for a fixed seed and make the entire
            // 2-D scenario look like a horizontal corridor.  A seeded global
            // rotation plus golden-angle spacing preserves reproducibility and
            // randomness without assigning any node (or band) to a direction.
            const double clusterBaseAngle = twoPi * unit(random);
            constexpr double goldenAngle = 2.39996322972865332;
            uint32_t clusterOrdinal = 0;

            auto addCluster = [&](double lowerKm,
                                  double upperKm,
                                  double radialFraction,
                                  double sigmaScale,
                                  double weight) {
                if (!(upperKm > lowerKm + 1e-9)) {
                    return;
                }
                const double radiusKm = lowerKm + radialFraction *
                    (upperKm - lowerKm);
                const double angularJitter =
                    (unit(random) - 0.5) * (twoPi / 36.0);
                const double angle = std::fmod(
                    clusterBaseAngle +
                        goldenAngle * static_cast<double>(clusterOrdinal++) +
                        angularJitter,
                    twoPi);
                const double sigmaKm = std::max(
                    1e-5,
                    std::min(clusterSigmaKm * sigmaScale,
                             (upperKm - lowerKm) * 0.12));
                clusters.push_back({
                    {radiusKm * std::cos(angle),
                     radiusKm * std::sin(angle)},
                    sigmaKm,
                    weight
                });
            };

            // A spatial mixture, not a band quota: cluster membership is
            // sampled from positionSeed and every position remains continuous.
            // A spatial mixture, not a band quota: cluster membership is
            // sampled from positionSeed and every position remains continuous.
            // The three radial regions ensure the scenario contains local
            // near/middle/far groups while retaining random overlap at edges.
            addCluster(minimumRadiusKm, nearUpperKm, 0.25, 0.02, 0.10);
            addCluster(minimumRadiusKm, nearUpperKm, 0.70, 0.02, 0.10);
            addCluster(nearUpperKm, middleUpperKm, 0.30, 0.12, 0.175);
            addCluster(nearUpperKm, middleUpperKm, 0.75, 0.12, 0.175);
            addCluster(middleUpperKm, scenarioRadiusKm, 0.20, 1.00, 0.15);
            addCluster(middleUpperKm, scenarioRadiusKm, 0.52, 1.00, 0.15);
            addCluster(middleUpperKm, scenarioRadiusKm, 0.82, 1.00, 0.15);
            if (clusters.empty()) {
                const double radiusKm =
                    (minimumRadiusKm + scenarioRadiusKm) * 0.5;
                clusters.push_back({
                    {radiusKm, 0.0},
                    std::max(1e-5, std::min(
                        clusterSigmaKm,
                        (scenarioRadiusKm - minimumRadiusKm) / 6.0)),
                    1.0
                });
            }
            state.clusterCount = static_cast<uint32_t>(clusters.size());
            std::vector<double> clusterWeights;
            clusterWeights.reserve(clusters.size());
            for (const auto& cluster : clusters) {
                clusterWeights.push_back(cluster.weight);
            }
            std::discrete_distribution<size_t> chooseCluster(
                clusterWeights.begin(), clusterWeights.end());
            std::normal_distribution<double> standardNormal(0.0, 1.0);
            constexpr uint32_t maxAttemptsPerNode = 100000;
            for (uint32_t index = 0; index < nodeCount; ++index) {
                bool accepted = false;
                for (uint32_t attempt = 0;
                     attempt < maxAttemptsPerNode;
                     ++attempt) {
                    const Cluster& cluster = clusters[chooseCluster(random)];
                    const double xKm = cluster.center.xKm +
                        standardNormal(random) * cluster.sigmaKm;
                    const double yKm = cluster.center.yKm +
                        standardNormal(random) * cluster.sigmaKm;
                    const double radiusKm = std::sqrt(
                        xKm * xKm + yKm * yKm);
                    if (radiusKm >= minimumRadiusKm &&
                        radiusKm <= scenarioRadiusKm) {
                        state.positions.push_back({xKm, yKm});
                        accepted = true;
                        break;
                    }
                }
                if (!accepted) {
                    state.positions.clear();
                    SetError(error,
                        "clustered_area rejection sampling did not converge; "
                        "check radius and sigma");
                    return false;
                }
            }
        }
        else {
            // This profile exists only to exercise all three band mechanisms.
            // Each zone remains continuous and area-uniform; no node is pinned
            // to one representative distance.
            const uint32_t nearCount = static_cast<uint32_t>(
                std::lround(static_cast<double>(nodeCount) * 0.20));
            const uint32_t middleCount = static_cast<uint32_t>(
                std::lround(static_cast<double>(nodeCount) * 0.30));
            std::vector<uint8_t> zones(nodeCount, 2);
            for (uint32_t index = 0;
                 index < std::min(nodeCount, nearCount);
                 ++index) {
                zones[index] = 0;
            }
            for (uint32_t index = nearCount;
                 index < std::min(nodeCount, nearCount + middleCount);
                 ++index) {
                zones[index] = 1;
            }
            std::shuffle(zones.begin(), zones.end(), random);

            for (uint8_t zone : zones) {
                double lowerKm = std::max(minimumRadiusKm, 0.70);
                double upperKm = scenarioRadiusKm;
                if (zone == 0) {
                    lowerKm = minimumRadiusKm;
                    upperKm = std::min(0.08, scenarioRadiusKm);
                }
                else if (zone == 1) {
                    lowerKm = std::max(minimumRadiusKm, 0.10);
                    upperKm = std::min(0.60, scenarioRadiusKm);
                }
                if (!(upperKm > lowerKm)) {
                    lowerKm = minimumRadiusKm;
                    upperKm = scenarioRadiusKm;
                }
                state.positions.push_back(GenerateAreaUniformPosition(
                    lowerKm,
                    upperKm,
                    unit(random),
                    twoPi * unit(random)));
            }
        }

        state.configured = true;
        for (uint32_t index = 0; index < state.positions.size(); ++index) {
            UavPosition2d& position = state.positions[index];
            position.nodeId = static_cast<uint16_t>(index + 1);
            position.zMeters = model == UavDistanceModel::LEGACY_BUCKETS
                ? UtcThresholds::SPECTRUM_UAV_ALTITUDE_M
                : UtcThresholds::SPECTRUM_CENTER_ALTITUDE_M;
            position.vxMps = 0.0;
            position.vyMps = 0.0;
            position.vzMps = 0.0;
            position.lastUpdateTimeUs = 0;
        }
        state.mobilityMode = UavMobilityMode::STATIC;
        state.mobilitySeed = positionSeed;
        state.minimumSpeedMps = 8.0;
        state.maximumSpeedMps = 15.0;
        state.positionUpdateMs = 100;
        state.boundaryReflections = 0;
        state.mobilityRoamingRadiusMeters = clusterSigmaKm * 1000.0 * 0.20;
        state.summary = CalculateSummary(state.positions);
        return true;
    }

    static bool ConfigureMobility(const std::string& modeName,
                                  uint32_t mobilitySeed,
                                  double minimumSpeedMps,
                                  double maximumSpeedMps,
                                  uint32_t positionUpdateMs,
                                  std::string* error = nullptr)
    {
        State& state = MutableState();
        if (!state.configured) {
            SetError(error, "position model must be configured first");
            return false;
        }
        UavMobilityMode mode = UavMobilityMode::STATIC;
        if (modeName == "static") {
            mode = UavMobilityMode::STATIC;
        }
        else if (modeName == "linear") {
            mode = UavMobilityMode::LINEAR;
        }
        else {
            SetError(error, "mobilityMode must be static or linear");
            return false;
        }
        if (!(minimumSpeedMps >= 0.0) ||
            !(maximumSpeedMps >= minimumSpeedMps)) {
            SetError(error,
                "speed range must satisfy 0 <= minSpeedMps <= maxSpeedMps");
            return false;
        }
        if (positionUpdateMs == 0) {
            SetError(error, "positionUpdateMs must be greater than zero");
            return false;
        }

        state.mobilityMode = mode;
        state.mobilitySeed = mobilitySeed;
        state.minimumSpeedMps = minimumSpeedMps;
        state.maximumSpeedMps = maximumSpeedMps;
        state.positionUpdateMs = positionUpdateMs;
        state.boundaryReflections = 0;
        state.mobilityRoamingRadiusMeters =
            state.clusterSigmaKm * 1000.0 * 0.20;
        std::mt19937 random(mobilitySeed);
        std::uniform_real_distribution<double> speed(
            minimumSpeedMps, maximumSpeedMps);
        std::uniform_real_distribution<double> heading(
            0.0, 2.0 * std::acos(-1.0));
        for (auto& position : state.positions) {
            const double nodeSpeed = mode == UavMobilityMode::LINEAR
                ? speed(random)
                : 0.0;
            const double nodeHeading = heading(random);
            position.vxMps = nodeSpeed * std::cos(nodeHeading);
            position.vyMps = nodeSpeed * std::sin(nodeHeading);
            position.vzMps = 0.0;
            position.lastUpdateTimeUs = 0;
            position.mobilityAnchorXKm = position.xKm;
            position.mobilityAnchorYKm = position.yKm;
            const double initialRadiusMeters =
                std::hypot(position.xKm, position.yKm) * 1000.0;
            const double boundaryClearanceMeters = std::max(
                0.0,
                std::min(initialRadiusMeters -
                             state.minimumRadiusKm * 1000.0,
                         state.scenarioRadiusKm * 1000.0 -
                             initialRadiusMeters));
            position.mobilityRadiusMeters = std::min(
                state.mobilityRoamingRadiusMeters,
                boundaryClearanceMeters * 0.90);
            if (position.mobilityRadiusMeters <= 1e-6) {
                position.vxMps = 0.0;
                position.vyMps = 0.0;
            }
        }
        return true;
    }

    static bool IsConfigured()
    {
        return MutableState().configured;
    }

    static bool IsLegacyBuckets()
    {
        return MutableState().model == UavDistanceModel::LEGACY_BUCKETS;
    }

    static const char* ModelName()
    {
        switch (MutableState().model) {
            case UavDistanceModel::LEGACY_BUCKETS:
                return "legacy_buckets";
            case UavDistanceModel::MULTIBAND_VALIDATION:
                return "multiband_validation";
            case UavDistanceModel::CLUSTERED_AREA:
                return "clustered_area";
            case UavDistanceModel::UNIFORM_AREA:
            default:
                return "uniform_area";
        }
    }

    static UavPosition2d GetPosition(uint16_t nodeId)
    {
        const State& state = MutableState();
        if (nodeId > 0 && nodeId <= state.positions.size()) {
            return state.positions[nodeId - 1];
        }

        // Compatibility fallback for unit helpers that construct a UAV without
        // running the scenario-level Configure step. The formal executable
        // always configures the new default before creating any UAV.
        if (nodeId > 0) {
            const double radiusKm = UtcThresholds::GetNodeDistanceKm(nodeId);
            const double angle = 2.0 * std::acos(-1.0) *
                static_cast<double>((nodeId - 1) % 360) / 360.0;
            return {radiusKm * std::cos(angle), radiusKm * std::sin(angle)};
        }
        return {};
    }

    static UavPositionMeters GetPositionMeters(uint16_t nodeId)
    {
        const UavPosition2d position = GetPosition(nodeId);
        return {position.xKm * 1000.0,
                position.yKm * 1000.0,
                position.zMeters};
    }

    static UavVelocityMps GetVelocityMps(uint16_t nodeId)
    {
        const UavPosition2d position = GetPosition(nodeId);
        return {position.vxMps, position.vyMps, position.vzMps};
    }

    static double GetDistanceToCenterMeters(uint16_t nodeId)
    {
        const UavPositionMeters position = GetPositionMeters(nodeId);
        const double dz = position.z -
            UtcThresholds::SPECTRUM_CENTER_ALTITUDE_M;
        return std::sqrt(position.x * position.x +
                         position.y * position.y + dz * dz);
    }

    static bool SetPositionMeters(uint16_t nodeId,
                                  const UavPositionMeters& value)
    {
        State& state = MutableState();
        if (nodeId == 0 || nodeId > state.positions.size()) {
            return false;
        }
        UavPosition2d& position = state.positions[nodeId - 1];
        position.xKm = value.x / 1000.0;
        position.yKm = value.y / 1000.0;
        position.zMeters = value.z;
        return true;
    }

    static bool SetVelocityMps(uint16_t nodeId,
                               const UavVelocityMps& value)
    {
        State& state = MutableState();
        if (nodeId == 0 || nodeId > state.positions.size()) {
            return false;
        }
        UavPosition2d& position = state.positions[nodeId - 1];
        position.vxMps = value.x;
        position.vyMps = value.y;
        position.vzMps = 0.0;
        return true;
    }

    static void Update(uint64_t currentTimeUs)
    {
        State& state = MutableState();
        for (auto& position : state.positions) {
            if (currentTimeUs <= position.lastUpdateTimeUs) {
                continue;
            }
            const double dtSeconds = static_cast<double>(
                currentTimeUs - position.lastUpdateTimeUs) / 1e6;
            position.lastUpdateTimeUs = currentTimeUs;
            if (state.mobilityMode != UavMobilityMode::LINEAR ||
                dtSeconds <= 0.0) {
                continue;
            }
            AdvanceWithinMobilityAnchor(position,
                                        dtSeconds,
                                        state.boundaryReflections);
        }
    }

    static double GetDistanceKm(uint16_t nodeId)
    {
        const UavPosition2d position = GetPosition(nodeId);
        return std::sqrt(position.xKm * position.xKm +
                         position.yKm * position.yKm);
    }

    static double GetScenarioRadiusKm()
    {
        return MutableState().scenarioRadiusKm;
    }

    static double GetMinimumRadiusKm()
    {
        return MutableState().minimumRadiusKm;
    }

    static double GetClusterSigmaKm()
    {
        return MutableState().clusterSigmaKm;
    }

    static uint32_t GetPositionSeed()
    {
        return MutableState().positionSeed;
    }

    static uint32_t GetNodeCount()
    {
        return static_cast<uint32_t>(MutableState().positions.size());
    }

    static bool IsDynamic()
    {
        return MutableState().mobilityMode == UavMobilityMode::LINEAR;
    }

    static const char* MobilityModeName()
    {
        return IsDynamic() ? "linear" : "static";
    }

    static uint32_t GetMobilitySeed()
    {
        return MutableState().mobilitySeed;
    }

    static double GetMinimumSpeedMps()
    {
        return MutableState().minimumSpeedMps;
    }

    static double GetMaximumSpeedMps()
    {
        return MutableState().maximumSpeedMps;
    }

    static uint32_t GetPositionUpdateMs()
    {
        return MutableState().positionUpdateMs;
    }

    static double GetMobilityRoamingRadiusMeters()
    {
        return MutableState().mobilityRoamingRadiusMeters;
    }

    static uint64_t GetBoundaryReflectionCount()
    {
        return MutableState().boundaryReflections;
    }

    static uint32_t GetMovingNodeCount()
    {
        uint32_t count = 0;
        for (const auto& position : MutableState().positions) {
            if (std::hypot(position.vxMps, position.vyMps) > 1e-9) {
                ++count;
            }
        }
        return count;
    }

    static const UavDistanceSummary& GetSummary()
    {
        return MutableState().summary;
    }

    static void PrintConfigurationAndSummary()
    {
        const State& state = MutableState();
        const UavDistanceSummary& summary = state.summary;
        std::printf(
            "[DISTANCE MODEL] model=%s radiusKm=%.3f minRadiusKm=%.3f "
            "clusterSigmaKm=%.3f positionSeed=%u nodes=%zu clusters=%u\n",
            ModelName(),
            state.scenarioRadiusKm,
            state.minimumRadiusKm,
            state.clusterSigmaKm,
            state.positionSeed,
            state.positions.size(),
            state.clusterCount);
        std::printf(
            "[DISTANCE SUMMARY] min=%.6f mean=%.6f P10=%.6f P25=%.6f P50=%.6f "
            "P75=%.6f P90=%.6f P99=%.6f max=%.6f km\n",
            summary.minimumKm,
            summary.meanKm,
            summary.p10Km,
            summary.p25Km,
            summary.medianKm,
            summary.p75Km,
            summary.p90Km,
            summary.p99Km,
            summary.maximumKm);
        std::printf(
            "[DISTANCE BINS] %.3f~%.2fkm=%u %.2f~%.2fkm=%u "
            "%.2f~%.3fkm=%u\n",
            state.minimumRadiusKm,
            UtcThresholds::THZ_COVERAGE_KM,
            summary.withinThzCoverage,
            UtcThresholds::THZ_COVERAGE_KM,
            UtcThresholds::MMWAVE_COVERAGE_KM,
            summary.withinMmwaveCoverage,
            UtcThresholds::MMWAVE_COVERAGE_KM,
            state.scenarioRadiusKm,
            summary.outsideMmwaveCoverage);
        std::printf(
            "[POSITION FINGERPRINT] fnv1a64=%016llx\n",
            static_cast<unsigned long long>(
                summary.positionFingerprint));
        std::printf(
            "[MOBILITY] mode=%s update=%u ms speed=%.3f~%.3f m/s seed=%u "
            "anchorRadius=%.3f m\n",
            MobilityModeName(),
            state.positionUpdateMs,
            state.minimumSpeedMps,
            state.maximumSpeedMps,
            state.mobilitySeed,
            state.mobilityRoamingRadiusMeters);
    }

private:
    struct State {
        bool configured = false;
        UavDistanceModel model = UavDistanceModel::CLUSTERED_AREA;
        double scenarioRadiusKm = 3.5;
        double minimumRadiusKm = 0.05;
        double clusterSigmaKm = 0.55;
        uint32_t positionSeed = UtcThresholds::DEFAULT_RANDOM_SEED;
        uint32_t clusterCount = 0;
        std::vector<UavPosition2d> positions;
        UavDistanceSummary summary;
        UavMobilityMode mobilityMode = UavMobilityMode::STATIC;
        uint32_t mobilitySeed = UtcThresholds::DEFAULT_RANDOM_SEED;
        double minimumSpeedMps = 8.0;
        double maximumSpeedMps = 15.0;
        uint32_t positionUpdateMs = 100;
        uint64_t boundaryReflections = 0;
        double mobilityRoamingRadiusMeters = 110.0;
    };

    static State& MutableState()
    {
        static State state;
        return state;
    }

    static void SetError(std::string* error, const char* text)
    {
        if (error != nullptr) {
            *error = text;
        }
    }

    static bool ParseModel(const std::string& value, UavDistanceModel& model)
    {
        std::string normalized;
        normalized.reserve(value.size());
        for (char ch : value) {
            if (ch == '-') {
                normalized.push_back('_');
            }
            else {
                normalized.push_back(static_cast<char>(
                    std::tolower(static_cast<unsigned char>(ch))));
            }
        }
        if (normalized == "legacy_buckets") {
            model = UavDistanceModel::LEGACY_BUCKETS;
            return true;
        }
        if (normalized == "uniform_area") {
            model = UavDistanceModel::UNIFORM_AREA;
            return true;
        }
        if (normalized == "clustered_area") {
            model = UavDistanceModel::CLUSTERED_AREA;
            return true;
        }
        if (normalized == "multiband_validation") {
            model = UavDistanceModel::MULTIBAND_VALIDATION;
            return true;
        }
        return false;
    }

    static UavPosition2d GenerateAreaUniformPosition(double lowerRadiusKm,
                                                     double upperRadiusKm,
                                                     double unitRadius,
                                                     double angle)
    {
        const double radiusKm = std::sqrt(
            lowerRadiusKm * lowerRadiusKm + unitRadius *
            (upperRadiusKm * upperRadiusKm -
             lowerRadiusKm * lowerRadiusKm));
        return {radiusKm * std::cos(angle), radiusKm * std::sin(angle)};
    }

    static void AdvanceWithinMobilityAnchor(UavPosition2d& position,
                                            double dtSeconds,
                                            uint64_t& reflectionCount)
    {
        double x = position.xKm * 1000.0;
        double y = position.yKm * 1000.0;
        const double anchorX = position.mobilityAnchorXKm * 1000.0;
        const double anchorY = position.mobilityAnchorYKm * 1000.0;
        const double maximumRadiusMeters = position.mobilityRadiusMeters;
        double vx = position.vxMps;
        double vy = position.vyMps;
        double remaining = dtSeconds;
        constexpr double epsilonSeconds = 1e-9;

        if (maximumRadiusMeters <= 1e-6) {
            position.xKm = position.mobilityAnchorXKm;
            position.yKm = position.mobilityAnchorYKm;
            position.vxMps = 0.0;
            position.vyMps = 0.0;
            position.vzMps = 0.0;
            return;
        }

        for (uint8_t bounce = 0; bounce < 16 && remaining > epsilonSeconds;
             ++bounce) {
            const double nextX = x + vx * remaining;
            const double nextY = y + vy * remaining;
            const double nextRadius =
                std::hypot(nextX - anchorX, nextY - anchorY);
            if (nextRadius <= maximumRadiusMeters + 1e-7) {
                x = nextX;
                y = nextY;
                remaining = 0.0;
                break;
            }

            const double relativeX = x - anchorX;
            const double relativeY = y - anchorY;
            const double a = vx * vx + vy * vy;
            const double b = 2.0 * (relativeX * vx + relativeY * vy);
            const double c = relativeX * relativeX +
                relativeY * relativeY -
                maximumRadiusMeters * maximumRadiusMeters;
            const double discriminant = std::max(0.0, b * b - 4.0 * a * c);
            double hitSeconds = remaining;
            if (a > 1e-18) {
                const double root = std::sqrt(discriminant);
                const double first = (-b - root) / (2.0 * a);
                const double second = (-b + root) / (2.0 * a);
                hitSeconds = remaining;
                if (first >= -epsilonSeconds && first <= remaining) {
                    hitSeconds = std::max(0.0, first);
                }
                if (second >= -epsilonSeconds && second <= remaining &&
                    second < hitSeconds) {
                    hitSeconds = std::max(0.0, second);
                }
            }
            x += vx * hitSeconds;
            y += vy * hitSeconds;
            const double radius = std::max(
                1e-12,
                std::hypot(x - anchorX, y - anchorY));
            const double nx = (x - anchorX) / radius;
            const double ny = (y - anchorY) / radius;
            const double normalProjection = vx * nx + vy * ny;
            vx -= 2.0 * normalProjection * nx;
            vy -= 2.0 * normalProjection * ny;
            remaining = std::max(0.0, remaining - hitSeconds);
            ++reflectionCount;
            if (hitSeconds <= epsilonSeconds) {
                const double nudge = std::min(remaining, 1e-7);
                x += vx * nudge;
                y += vy * nudge;
                remaining -= nudge;
            }
        }

        const double radius = std::hypot(x - anchorX, y - anchorY);
        if (radius > maximumRadiusMeters && radius > 0.0) {
            x = anchorX + (x - anchorX) *
                maximumRadiusMeters / radius;
            y = anchorY + (y - anchorY) *
                maximumRadiusMeters / radius;
        }
        position.xKm = x / 1000.0;
        position.yKm = y / 1000.0;
        position.vxMps = vx;
        position.vyMps = vy;
        position.vzMps = 0.0;
    }

    static double Percentile(const std::vector<double>& sorted,
                             double fraction)
    {
        if (sorted.empty()) {
            return 0.0;
        }
        const double position = fraction *
            static_cast<double>(sorted.size() - 1);
        const size_t lower = static_cast<size_t>(std::floor(position));
        const size_t upper = static_cast<size_t>(std::ceil(position));
        const double weight = position - static_cast<double>(lower);
        return sorted[lower] * (1.0 - weight) + sorted[upper] * weight;
    }

    static UavDistanceSummary CalculateSummary(
        const std::vector<UavPosition2d>& positions)
    {
        UavDistanceSummary summary;
        std::vector<double> distances;
        distances.reserve(positions.size());
        long double distanceSumKm = 0.0;
        uint64_t fingerprint = 1469598103934665603ULL;
        auto hashSigned = [&](int64_t value) {
            uint64_t bits = static_cast<uint64_t>(value);
            for (uint8_t index = 0; index < 8; ++index) {
                fingerprint ^= static_cast<uint8_t>(bits & 0xFFu);
                fingerprint *= 1099511628211ULL;
                bits >>= 8;
            }
        };
        for (const auto& position : positions) {
            const double distanceKm = std::sqrt(
                position.xKm * position.xKm +
                position.yKm * position.yKm);
            distances.push_back(distanceKm);
            distanceSumKm += distanceKm;
            hashSigned(static_cast<int64_t>(
                std::llround(position.xKm * 1e9)));
            hashSigned(static_cast<int64_t>(
                std::llround(position.yKm * 1e9)));
            if (distanceKm < UtcThresholds::THZ_COVERAGE_KM) {
                ++summary.withinThzCoverage;
            }
            else if (distanceKm < UtcThresholds::MMWAVE_COVERAGE_KM) {
                ++summary.withinMmwaveCoverage;
            }
            else {
                ++summary.outsideMmwaveCoverage;
            }
        }
        std::sort(distances.begin(), distances.end());
        if (!distances.empty()) {
            summary.minimumKm = distances.front();
            summary.meanKm = static_cast<double>(
                distanceSumKm / static_cast<long double>(distances.size()));
            summary.p10Km = Percentile(distances, 0.10);
            summary.p25Km = Percentile(distances, 0.25);
            summary.medianKm = Percentile(distances, 0.50);
            summary.p75Km = Percentile(distances, 0.75);
            summary.p90Km = Percentile(distances, 0.90);
            summary.p99Km = Percentile(distances, 0.99);
            summary.maximumKm = distances.back();
        }
        summary.positionFingerprint = fingerprint;
        return summary;
    }
};

} // namespace utc

#endif // UAV_POSITION_MODEL_H
