#ifndef LINK_PREDICTION_H
#define LINK_PREDICTION_H

#include <cstdint>
#include <deque>
#include <map>
#include <functional>

#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 链路质量预测器
//==============================================================================

class LinkPredictor {
public:
    struct PredictionResult {
        double predictedSnr;
        double predictedFer;
        double confidence;
        double degradationRate;
        bool needHandover;
        int32_t timeToHandoverMs;
        
        PredictionResult()
            : predictedSnr(UtcThresholds::LINK_PREDICTION_DEFAULT_SNR_DB),
              predictedFer(UtcThresholds::LINK_PREDICTION_DEFAULT_FER_PERCENT),
              confidence(UtcThresholds::LINK_PREDICTION_DEFAULT_CONFIDENCE),
              degradationRate(0), needHandover(false), timeToHandoverMs(-1) {}
    };
    
    static void AddSnrSample(uint16_t nodeId, double snr, double timestamp);
    static void AddFerSample(uint16_t nodeId, double fer, double timestamp);
    static PredictionResult Predict(uint16_t nodeId, double lookAheadSeconds = UtcThresholds::LINK_PREDICTION_LOOKAHEAD_S);
    static bool ShouldHandover(
        uint16_t nodeId,
        double snrThreshold = UtcThresholds::LINK_PREDICTION_HANDOVER_SNR_DB,
        double ferThreshold = UtcThresholds::LINK_PREDICTION_HANDOVER_FER_PERCENT);
    static uint8_t GetRecommendedBand(uint16_t nodeId);
    static void ClearHistory(uint16_t nodeId);
    
private:
    struct HistoryData {
        std::deque<std::pair<double, double>> snrHistory;
        std::deque<std::pair<double, double>> ferHistory;
        double lastPredictionTime;
        uint32_t handoverCount;
        
        HistoryData() : lastPredictionTime(0), handoverCount(0) {}
    };
    
    static std::map<uint16_t, HistoryData> m_history;
    static uint32_t HISTORY_WINDOW_SIZE;
    
    static double LinearRegressionPrediction(const std::deque<std::pair<double, double>>& history,
                                             double lookAhead);
    static double CalculateSlope(const std::deque<std::pair<double, double>>& history);
};

//==============================================================================
// 链路自愈管理器
//==============================================================================

class LinkSelfHealing {
public:
    // 回调函数类型
    typedef std::function<void(uint16_t nodeId, uint8_t oldBand, uint8_t newBand)> HandoverCallback;
    typedef std::function<void(uint16_t nodeId, uint8_t oldPower, uint8_t newPower)> PowerAdjustCallback;
    
    static void SetHandoverCallback(HandoverCallback callback);
    static void SetPowerAdjustCallback(PowerAdjustCallback callback);
    static void CheckAndHeal(uint16_t nodeId, double currentSnr, double currentFer,
                             uint8_t currentBand, uint8_t currentPower);
    static uint8_t GetCurrentBand(uint16_t nodeId);
    static uint8_t GetCurrentPowerLevel(uint16_t nodeId);
    
private:
    static HandoverCallback m_handoverCallback;
    static PowerAdjustCallback m_powerCallback;
    static std::map<uint16_t, uint8_t> m_nodeBand;
    static std::map<uint16_t, uint8_t> m_nodePower;
};


//==============================================================================
// v19 中心超算预测式链路自愈与风险感知调度
//==============================================================================
class PredictiveLinkHealing {
public:
    enum RiskLevel : uint8_t {
        RISK_LOW = 0,
        RISK_MEDIUM = 1,
        RISK_HIGH = 2,
        RISK_CRITICAL = 3
    };

    struct Sample {
        uint64_t timestampUs = 0;
        double snrDb = UtcThresholds::LINK_PREDICTION_DEFAULT_SNR_DB;
        double ferPercent = 0.0;
        uint64_t ferTxSamples = 0;
        double interferenceScore = 0.0;
        uint32_t pendingPackets = 0;
        uint64_t oldestPendingAgeUs = 0;
        uint8_t bandId = 0;
        uint8_t mcs = 0;
        uint8_t powerLevel = 1;
    };

    struct SummarySnapshot {
        bool enabled = false;
        bool stressScenario = false;
        uint64_t truePositive = 0;
        uint64_t falsePositive = 0;
        uint64_t falseNegative = 0;
        double precisionPercent = 0.0;
        double recallPercent = 0.0;
        double f1Percent = 0.0;
        uint64_t adverseEpisodes = 0;
        uint64_t warnedAdverseEpisodes = 0;
        uint64_t missedAdverseEpisodes = 0;
        double episodeRecallPercent = 0.0;
        double episodeLeadAverageMs = 0.0;
        double episodeLeadMinMs = 0.0;
        double episodeLeadMaxMs = 0.0;
        uint64_t earlyProtectionActions = 0;
    };

    struct Prediction {
        bool valid = false;
        uint64_t issueTimeUs = 0;
        uint64_t targetTimeUs = 0;
        double predictedSnrDb = UtcThresholds::LINK_PREDICTION_DEFAULT_SNR_DB;
        double predictedFerPercent = 0.0;
        double predictedInterferenceScore = 0.0;
        double predictedPendingPackets = 0.0;
        double predictedOldestAgeUs = 0.0;
        double snrSlopeDbPerSecond = 0.0;
        double ferSlopePercentPerSecond = 0.0;
        double interferenceSlopePerSecond = 0.0;
        double queueSlopePacketsPerSecond = 0.0;
        double riskScore = 0.0;
        double confidence = 0.0;
        RiskLevel riskLevel = RISK_LOW;
        bool recommendSub6 = false;
        uint8_t recommendedMinPower = 0;
        uint8_t recommendedMaxMcs = 3;
        uint8_t recommendedExtraSlots = 0;
        bool allowMimo = true;
        bool allowNoma = true;
        bool recommendDsss = false;
        bool earlyWarning = false;
    };

    static void Configure(bool enabled,
                          uint64_t lookAheadUs,
                          uint32_t historyWindow,
                          bool stressScenario = false);
    static void ResetRuntimeState();
    static Prediction ObserveAndPredict(uint16_t nodeId,
                                        const Sample& sample);
    static Prediction GetLatestPrediction(uint16_t nodeId);
    static bool IsEnabled();
    static uint64_t GetLookAheadUs();
    static bool IsStressScenarioEnabled();

    static bool AllowMimo(uint16_t nodeId, bool recordBlock = false);
    static bool AllowNoma(uint16_t nodeId, bool recordBlock = false);
    static void RecordBandAction(bool switched);
    static void RecordPowerAction();
    static void RecordMcsAction();
    static void RecordSlotAction();
    static void RecordEarlyProtectionAction();

    static double ApplyStressSnr(uint16_t nodeId,
                                 uint64_t timeUs,
                                 double baseSnrDb);
    static double ApplyStressFer(uint16_t nodeId,
                                 uint64_t timeUs,
                                 double baseFerPercent);
    static double GetStressInterferenceScore(uint16_t nodeId,
                                             uint64_t timeUs);

    static const char* RiskName(RiskLevel level);
    static SummarySnapshot GetSummarySnapshot();
    static void PrintStatistics();

private:
    struct MetricPoint {
        uint64_t timeUs = 0;
        double value = 0.0;
    };

    struct PendingForecast {
        uint64_t issueTimeUs = 0;
        uint64_t targetTimeUs = 0;
        bool predictedAdverse = false;
        bool observedAdverseInWindow = false;
        uint64_t firstAdverseTimeUs = 0;
        double riskScore = 0.0;
    };

    struct NodeHistory {
        std::deque<MetricPoint> snr;
        std::deque<MetricPoint> fer;
        std::deque<MetricPoint> interference;
        std::deque<MetricPoint> queue;
        std::deque<MetricPoint> oldestAge;
        std::deque<PendingForecast> pendingForecasts;
        Prediction latest;
        bool previousObservedAdverse = false;
    };

    struct Statistics {
        uint64_t observations = 0;
        uint64_t predictions = 0;
        uint64_t warmupPredictions = 0;
        uint64_t lowRisk = 0;
        uint64_t mediumRisk = 0;
        uint64_t highRisk = 0;
        uint64_t criticalRisk = 0;
        uint64_t predictedAdverse = 0;
        uint64_t validated = 0;
        uint64_t truePositive = 0;
        uint64_t falsePositive = 0;
        uint64_t trueNegative = 0;
        uint64_t falseNegative = 0;
        uint64_t leadTimeTotalUs = 0;
        uint64_t leadTimeMinUs = 0;
        uint64_t leadTimeMaxUs = 0;
        uint64_t adverseEpisodes = 0;
        uint64_t warnedAdverseEpisodes = 0;
        uint64_t missedAdverseEpisodes = 0;
        uint64_t episodeLeadTimeTotalUs = 0;
        uint64_t episodeLeadTimeMinUs = 0;
        uint64_t episodeLeadTimeMaxUs = 0;
        uint64_t sub6Recommendations = 0;
        uint64_t dsssRecommendations = 0;
        uint64_t bandActions = 0;
        uint64_t powerActions = 0;
        uint64_t mcsActions = 0;
        uint64_t slotActions = 0;
        uint64_t earlyWarningPredictions = 0;
        uint64_t earlyProtectionActions = 0;
        uint64_t mimoBlocks = 0;
        uint64_t nomaBlocks = 0;
        uint64_t stressSamples = 0;
    };

    static std::map<uint16_t, NodeHistory> s_histories;
    static Statistics s_stats;
    static bool s_enabled;
    static bool s_stressScenario;
    static uint64_t s_lookAheadUs;
    static uint32_t s_historyWindow;

    static void AddPoint(std::deque<MetricPoint>& history,
                         uint64_t timeUs,
                         double value);
    static double PredictMetric(const std::deque<MetricPoint>& history,
                                uint64_t lookAheadUs);
    static double CalculateMetricSlope(
        const std::deque<MetricPoint>& history);
    static bool IsAdverse(const NodeHistory& history,
                          const Sample& sample);
    static void ValidateForecasts(NodeHistory& history,
                                  const Sample& sample);
    static double Clamp(double value, double low, double high);
};

} // namespace utc

#endif // LINK_PREDICTION_H