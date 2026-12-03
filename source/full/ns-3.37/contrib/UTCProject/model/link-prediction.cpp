#include "link-prediction.h"
#include <cmath>
#include <cstdio>

namespace utc {

//==============================================================================
// LinkPredictor 静态成员
//==============================================================================

std::map<uint16_t, LinkPredictor::HistoryData> LinkPredictor::m_history;
uint32_t LinkPredictor::HISTORY_WINDOW_SIZE = UtcThresholds::LINK_PREDICTION_HISTORY_WINDOW;

//==============================================================================
// AddSnrSample
//==============================================================================

void LinkPredictor::AddSnrSample(uint16_t nodeId, double snr, double timestamp)
{
    auto& hist = m_history[nodeId];
    hist.snrHistory.push_back({timestamp, snr});
    while (hist.snrHistory.size() > HISTORY_WINDOW_SIZE) {
        hist.snrHistory.pop_front();
    }
}

//==============================================================================
// AddFerSample
//==============================================================================

void LinkPredictor::AddFerSample(uint16_t nodeId, double fer, double timestamp)
{
    auto& hist = m_history[nodeId];
    hist.ferHistory.push_back({timestamp, fer});
    while (hist.ferHistory.size() > HISTORY_WINDOW_SIZE) {
        hist.ferHistory.pop_front();
    }
}

//==============================================================================
// LinearRegressionPrediction
//==============================================================================

double LinkPredictor::LinearRegressionPrediction(const std::deque<std::pair<double, double>>& history,
                                                  double lookAhead)
{
    if (history.size() < 3) {
        return history.empty() ? 20.0 : history.back().second;
    }
    
    double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
    double t0 = history.front().first;
    
    for (const auto& sample : history) {
        double x = sample.first - t0;
        double y = sample.second;
        sumX += x;
        sumY += y;
        sumXY += x * y;
        sumX2 += x * x;
    }
    
    size_t n = history.size();
    double denominator = n * sumX2 - sumX * sumX;
    if (std::abs(denominator) < 1e-9) {
        return history.back().second;
    }
    
    double slope = (n * sumXY - sumX * sumY) / denominator;
    double intercept = (sumY - slope * sumX) / n;
    double lastX = history.back().first - t0;
    return intercept + slope * (lastX + lookAhead);
}

//==============================================================================
// CalculateSlope
//==============================================================================

double LinkPredictor::CalculateSlope(const std::deque<std::pair<double, double>>& history)
{
    if (history.size() < 2) return 0;
    
    double sumX = 0, sumY = 0, sumXY = 0, sumX2 = 0;
    double t0 = history.front().first;
    
    for (const auto& sample : history) {
        double x = sample.first - t0;
        double y = sample.second;
        sumX += x;
        sumY += y;
        sumXY += x * y;
        sumX2 += x * x;
    }
    
    size_t n = history.size();
    double denominator = n * sumX2 - sumX * sumX;
    if (std::abs(denominator) < 1e-9) return 0;
    return (n * sumXY - sumX * sumY) / denominator;
}

//==============================================================================
// Predict
//==============================================================================

LinkPredictor::PredictionResult LinkPredictor::Predict(uint16_t nodeId, double lookAheadSeconds)
{
    PredictionResult result;
    
    auto it = m_history.find(nodeId);
    if (it == m_history.end()) {
        return result;
    }
    
    auto& hist = it->second;
    result.predictedSnr = LinearRegressionPrediction(hist.snrHistory, lookAheadSeconds);
    result.predictedFer = LinearRegressionPrediction(hist.ferHistory, lookAheadSeconds);
    result.degradationRate = CalculateSlope(hist.snrHistory);
    result.confidence = std::min(
        UtcThresholds::LINK_PREDICTION_MAX_CONFIDENCE,
        UtcThresholds::LINK_PREDICTION_MIN_CONFIDENCE +
            hist.snrHistory.size() /
                UtcThresholds::LINK_PREDICTION_CONFIDENCE_SAMPLE_SCALE);
    
    if (result.predictedSnr < UtcThresholds::LINK_PREDICTION_PREDICTED_HANDOVER_SNR_DB) {
        result.needHandover = true;
        double currentSnr = hist.snrHistory.empty() ? 20.0 : hist.snrHistory.back().second;
        if (result.degradationRate < UtcThresholds::LINK_PREDICTION_DEGRADATION_RATE) {
            double timeToHandover = (currentSnr - UtcThresholds::LINK_PREDICTION_PREDICTED_HANDOVER_SNR_DB) / std::abs(result.degradationRate);
            result.timeToHandoverMs = static_cast<int32_t>(timeToHandover * 1000);
        }
    }
    
    return result;
}

//==============================================================================
// ShouldHandover
//==============================================================================

bool LinkPredictor::ShouldHandover(uint16_t nodeId, double snrThreshold, double ferThreshold)
{
    auto it = m_history.find(nodeId);
    if (it == m_history.end()) return false;
    
    auto& hist = it->second;
    if (hist.snrHistory.empty()) return false;
    
    double currentSnr = hist.snrHistory.back().second;
    double currentFer = hist.ferHistory.empty() ? 0 : hist.ferHistory.back().second;
    
    if (currentSnr < snrThreshold || currentFer > ferThreshold) {
        return true;
    }
    
    PredictionResult pred = Predict(nodeId, 0.5);
    if (pred.predictedSnr < snrThreshold || pred.predictedFer > ferThreshold) {
        return true;
    }
    
    return false;
}

//==============================================================================
// GetRecommendedBand
//==============================================================================

uint8_t LinkPredictor::GetRecommendedBand(uint16_t nodeId)
{
    auto it = m_history.find(nodeId);
    if (it == m_history.end()) return 0;
    
    auto& hist = it->second;
    if (hist.snrHistory.empty()) return 0;
    
    double currentSnr = hist.snrHistory.back().second;
    double slope = CalculateSlope(hist.snrHistory);
    
    if (currentSnr > UtcThresholds::LINK_PREDICTION_STABLE_SNR_DB &&
        slope > UtcThresholds::LINK_PREDICTION_STABLE_SLOPE) return 0;
    if (slope < -2 || currentSnr < 8) return 1;
    if (currentSnr < 5) return 2;
    return 0;
}

//==============================================================================
// ClearHistory
//==============================================================================

void LinkPredictor::ClearHistory(uint16_t nodeId)
{
    m_history.erase(nodeId);
}

//==============================================================================
// LinkSelfHealing 静态成员
//==============================================================================

LinkSelfHealing::HandoverCallback LinkSelfHealing::m_handoverCallback = nullptr;
LinkSelfHealing::PowerAdjustCallback LinkSelfHealing::m_powerCallback = nullptr;
std::map<uint16_t, uint8_t> LinkSelfHealing::m_nodeBand;
std::map<uint16_t, uint8_t> LinkSelfHealing::m_nodePower;

//==============================================================================
// LinkSelfHealing 实现
//==============================================================================

void LinkSelfHealing::SetHandoverCallback(HandoverCallback callback)
{
    m_handoverCallback = callback;
}

void LinkSelfHealing::SetPowerAdjustCallback(PowerAdjustCallback callback)
{
    m_powerCallback = callback;
}

void LinkSelfHealing::CheckAndHeal(uint16_t nodeId, double currentSnr, double currentFer,
                                   uint8_t currentBand, uint8_t currentPower)
{
    double now = 0.0; // timestamp由调用者管理
    
    LinkPredictor::AddSnrSample(nodeId, currentSnr, now);
    LinkPredictor::AddFerSample(nodeId, currentFer, now);
    m_nodeBand[nodeId] = currentBand;
    m_nodePower[nodeId] = currentPower;
    
    bool needHandover = LinkPredictor::ShouldHandover(
        nodeId,
        UtcThresholds::LINK_PREDICTION_HANDOVER_SNR_DB,
        UtcThresholds::LINK_PREDICTION_HANDOVER_FER_PERCENT);
    if (needHandover) {
        uint8_t recommendedBand = LinkPredictor::GetRecommendedBand(nodeId);
        if (recommendedBand != currentBand && m_handoverCallback) {
            printf("[自愈] Node %u 预测链路恶化, 主动切换: band %u -> %u\n",
                   nodeId, currentBand, recommendedBand);
            m_handoverCallback(nodeId, currentBand, recommendedBand);
        }
    }
    
    auto pred = LinkPredictor::Predict(nodeId, UtcThresholds::LINK_PREDICTION_HEAL_LOOKAHEAD_S);
    if (pred.predictedSnr < UtcThresholds::LINK_PREDICTION_POWER_UP_SNR_DB &&
        currentPower < 2 && m_powerCallback) {
        printf("[自愈] Node %u 预测SNR下降至%.1fdB, 提升功率: level %u -> %u\n",
               nodeId, pred.predictedSnr, currentPower, currentPower + 1);
        m_powerCallback(nodeId, currentPower, currentPower + 1);
    } else if (pred.predictedSnr > UtcThresholds::LINK_PREDICTION_POWER_DOWN_SNR_DB &&
               currentPower > 0 && m_powerCallback) {
        printf("[自愈] Node %u 预测SNR充足, 降低功率: level %u -> %u\n",
               nodeId, currentPower, currentPower - 1);
        m_powerCallback(nodeId, currentPower, currentPower - 1);
    }
}

uint8_t LinkSelfHealing::GetCurrentBand(uint16_t nodeId)
{
    auto it = m_nodeBand.find(nodeId);
    return it == m_nodeBand.end() ? 0 : it->second;
}

uint8_t LinkSelfHealing::GetCurrentPowerLevel(uint16_t nodeId)
{
    auto it = m_nodePower.find(nodeId);
    return it == m_nodePower.end() ? 1 : it->second;
}

} // namespace utc
namespace utc {

std::map<uint16_t, PredictiveLinkHealing::NodeHistory>
    PredictiveLinkHealing::s_histories;
PredictiveLinkHealing::Statistics PredictiveLinkHealing::s_stats;
bool PredictiveLinkHealing::s_enabled =
    UtcThresholds::PREDICTIVE_HEALING_ENABLED_DEFAULT;
bool PredictiveLinkHealing::s_stressScenario = false;
uint64_t PredictiveLinkHealing::s_lookAheadUs =
    UtcThresholds::PREDICTIVE_LOOKAHEAD_US;
uint32_t PredictiveLinkHealing::s_historyWindow =
    UtcThresholds::PREDICTIVE_HISTORY_WINDOW;

void PredictiveLinkHealing::Configure(bool enabled,
                                      uint64_t lookAheadUs,
                                      uint32_t historyWindow,
                                      bool stressScenario)
{
    s_enabled = enabled;
    s_lookAheadUs = std::max<uint64_t>(10000, lookAheadUs);
    s_historyWindow = std::max<uint32_t>(4, historyWindow);
    s_stressScenario = stressScenario;
    ResetRuntimeState();
}

void PredictiveLinkHealing::ResetRuntimeState()
{
    s_histories.clear();
    s_stats = Statistics{};
}

bool PredictiveLinkHealing::IsEnabled()
{
    return s_enabled;
}

uint64_t PredictiveLinkHealing::GetLookAheadUs()
{
    return s_lookAheadUs;
}

bool PredictiveLinkHealing::IsStressScenarioEnabled()
{
    return s_stressScenario;
}

double PredictiveLinkHealing::Clamp(double value,
                                    double low,
                                    double high)
{
    return std::max(low, std::min(high, value));
}

void PredictiveLinkHealing::AddPoint(std::deque<MetricPoint>& history,
                                     uint64_t timeUs,
                                     double value)
{
    if (!history.empty() && history.back().timeUs == timeUs) {
        history.back().value = value;
        return;
    }
    history.push_back({timeUs, value});
    while (history.size() > s_historyWindow) {
        history.pop_front();
    }
}

double PredictiveLinkHealing::CalculateMetricSlope(
    const std::deque<MetricPoint>& history)
{
    if (history.size() < 2) {
        return 0.0;
    }
    const double t0 = static_cast<double>(history.front().timeUs) / 1e6;
    double sumX = 0.0;
    double sumY = 0.0;
    double sumXY = 0.0;
    double sumX2 = 0.0;
    for (const auto& point : history) {
        const double x = static_cast<double>(point.timeUs) / 1e6 - t0;
        sumX += x;
        sumY += point.value;
        sumXY += x * point.value;
        sumX2 += x * x;
    }
    const double n = static_cast<double>(history.size());
    const double denominator = n * sumX2 - sumX * sumX;
    if (std::abs(denominator) < 1e-12) {
        return 0.0;
    }
    return (n * sumXY - sumX * sumY) / denominator;
}

double PredictiveLinkHealing::PredictMetric(
    const std::deque<MetricPoint>& history,
    uint64_t lookAheadUs)
{
    if (history.empty()) {
        return 0.0;
    }
    if (history.size() < 3) {
        return history.back().value;
    }
    const double slope = CalculateMetricSlope(history);
    return history.back().value + slope *
        static_cast<double>(lookAheadUs) / 1e6;
}

bool PredictiveLinkHealing::IsAdverse(const NodeHistory& history,
                                      const Sample& sample)
{
    if (sample.snrDb < UtcThresholds::PREDICTIVE_BAD_SNR_DB ||
        sample.interferenceScore >=
            UtcThresholds::PREDICTIVE_BAD_INTERFERENCE_SCORE ||
        sample.pendingPackets >= UtcThresholds::PREDICTIVE_BAD_QUEUE_PACKETS ||
        sample.oldestPendingAgeUs >=
            UtcThresholds::PREDICTIVE_BAD_QUEUE_AGE_US) {
        return true;
    }

    // A raw FER ratio from only a handful of packets is not a reliable link
    // degradation label. Require enough packet observations plus persistence.
    if (sample.ferTxSamples <
            UtcThresholds::PREDICTIVE_MIN_FER_TX_SAMPLES ||
        sample.ferPercent <= UtcThresholds::PREDICTIVE_BAD_FER_PERCENT ||
        history.fer.size() < 4) {
        return false;
    }
    const size_t n = std::min<size_t>(4, history.fer.size());
    double sum = sample.ferPercent;
    for (size_t i = history.fer.size() - n; i < history.fer.size(); ++i) {
        sum += history.fer[i].value;
    }
    const double mean = sum / static_cast<double>(n + 1);
    const double slope = CalculateMetricSlope(history.fer);
    return mean > UtcThresholds::PREDICTIVE_BAD_FER_PERCENT &&
        slope >= -1.0;
}

void PredictiveLinkHealing::ValidateForecasts(NodeHistory& history,
                                              const Sample& sample)
{
    const bool adverse = IsAdverse(history, sample);

    // 除逐预测样本统计外，额外按 adverse 事件统计最早预警提前量。
    // 旧口径会把同一异常事件前的每个10 ms预测都当成一个TP，因此越靠近
    // 事件的重复预测会把平均提前量显著拉低。事件级口径只在
    // false->true 边沿记录一次，并取过去预测窗口内最早的有效预警。
    if (adverse && !history.previousObservedAdverse) {
        ++s_stats.adverseEpisodes;
        uint64_t earliestWarningUs = 0;
        for (const auto& forecast : history.pendingForecasts) {
            if (!forecast.predictedAdverse ||
                forecast.issueTimeUs >= sample.timestampUs ||
                forecast.targetTimeUs < sample.timestampUs) {
                continue;
            }
            if (earliestWarningUs == 0 ||
                forecast.issueTimeUs < earliestWarningUs) {
                earliestWarningUs = forecast.issueTimeUs;
            }
        }
        if (earliestWarningUs != 0) {
            ++s_stats.warnedAdverseEpisodes;
            const uint64_t leadUs = sample.timestampUs - earliestWarningUs;
            s_stats.episodeLeadTimeTotalUs += leadUs;
            if (s_stats.episodeLeadTimeMinUs == 0 ||
                leadUs < s_stats.episodeLeadTimeMinUs) {
                s_stats.episodeLeadTimeMinUs = leadUs;
            }
            s_stats.episodeLeadTimeMaxUs = std::max(
                s_stats.episodeLeadTimeMaxUs, leadUs);
        } else {
            ++s_stats.missedAdverseEpisodes;
        }
    }
    history.previousObservedAdverse = adverse;

    for (auto& forecast : history.pendingForecasts) {
        if (sample.timestampUs > forecast.issueTimeUs &&
            sample.timestampUs <= forecast.targetTimeUs && adverse) {
            forecast.observedAdverseInWindow = true;
            if (forecast.firstAdverseTimeUs == 0) {
                forecast.firstAdverseTimeUs = sample.timestampUs;
            }
        }
    }
    while (!history.pendingForecasts.empty() &&
           history.pendingForecasts.front().targetTimeUs <= sample.timestampUs) {
        const PendingForecast forecast = history.pendingForecasts.front();
        history.pendingForecasts.pop_front();
        const bool adverseInWindow = forecast.observedAdverseInWindow;
        ++s_stats.validated;
        if (forecast.predictedAdverse && adverseInWindow) {
            ++s_stats.truePositive;
            const uint64_t eventTimeUs = forecast.firstAdverseTimeUs != 0
                ? forecast.firstAdverseTimeUs : forecast.targetTimeUs;
            const uint64_t leadUs = eventTimeUs >= forecast.issueTimeUs
                ? eventTimeUs - forecast.issueTimeUs : 0;
            s_stats.leadTimeTotalUs += leadUs;
            if (s_stats.leadTimeMinUs == 0 || leadUs < s_stats.leadTimeMinUs)
                s_stats.leadTimeMinUs = leadUs;
            s_stats.leadTimeMaxUs = std::max(s_stats.leadTimeMaxUs, leadUs);
        } else if (forecast.predictedAdverse && !adverseInWindow) {
            ++s_stats.falsePositive;
        } else if (!forecast.predictedAdverse && adverseInWindow) {
            ++s_stats.falseNegative;
        } else {
            ++s_stats.trueNegative;
        }
    }
}

PredictiveLinkHealing::Prediction
PredictiveLinkHealing::ObserveAndPredict(uint16_t nodeId,
                                         const Sample& sample)
{
    Prediction result;
    if (!s_enabled || nodeId == 0) {
        return result;
    }

    NodeHistory& history = s_histories[nodeId];
    ValidateForecasts(history, sample);
    AddPoint(history.snr, sample.timestampUs, sample.snrDb);
    AddPoint(history.fer, sample.timestampUs, sample.ferPercent);
    AddPoint(history.interference, sample.timestampUs,
             sample.interferenceScore);
    AddPoint(history.queue, sample.timestampUs,
             static_cast<double>(sample.pendingPackets));
    AddPoint(history.oldestAge, sample.timestampUs,
             static_cast<double>(sample.oldestPendingAgeUs));
    ++s_stats.observations;

    result.valid = history.snr.size() >= 6;
    result.issueTimeUs = sample.timestampUs;
    result.targetTimeUs = sample.timestampUs + s_lookAheadUs;
    const double latestSnr = history.snr.back().value;
    const double latestFer = history.fer.back().value;
    const double latestInterference = history.interference.back().value;
    const double latestQueue = history.queue.back().value;
    const double latestAge = history.oldestAge.back().value;
    result.predictedSnrDb = Clamp(
        PredictMetric(history.snr, s_lookAheadUs),
        std::max(-20.0, latestSnr - 6.0),
        std::min(60.0, latestSnr + 6.0));
    result.predictedFerPercent = Clamp(
        PredictMetric(history.fer, s_lookAheadUs),
        std::max(0.0, latestFer - 15.0),
        std::min(100.0, latestFer + 15.0));
    result.predictedInterferenceScore = Clamp(
        PredictMetric(history.interference, s_lookAheadUs),
        std::max(0.0, latestInterference - 25.0),
        std::min(100.0, latestInterference + 25.0));
    result.predictedPendingPackets = Clamp(
        PredictMetric(history.queue, s_lookAheadUs),
        std::max(0.0, latestQueue - 20.0),
        latestQueue + 20.0);
    result.predictedOldestAgeUs = Clamp(
        PredictMetric(history.oldestAge, s_lookAheadUs),
        0.0,
        latestAge + static_cast<double>(s_lookAheadUs) * 1.5);
    result.snrSlopeDbPerSecond = CalculateMetricSlope(history.snr);
    result.ferSlopePercentPerSecond = CalculateMetricSlope(history.fer);
    result.interferenceSlopePerSecond =
        CalculateMetricSlope(history.interference);
    result.queueSlopePacketsPerSecond = CalculateMetricSlope(history.queue);
    result.confidence = Clamp(
        0.25 + 0.70 * static_cast<double>(history.snr.size()) /
            static_cast<double>(s_historyWindow),
        0.25, 0.95);

    const double snrRisk = Clamp(
        (UtcThresholds::PREDICTIVE_WARN_SNR_DB -
         result.predictedSnrDb) / 10.0,
        0.0, 1.0);
    const double ferRisk = Clamp(
        result.predictedFerPercent /
            UtcThresholds::PREDICTIVE_BAD_FER_PERCENT,
        0.0, 1.0);
    const double interferenceRisk = Clamp(
        result.predictedInterferenceScore /
            UtcThresholds::PREDICTIVE_BAD_INTERFERENCE_SCORE,
        0.0, 1.0);
    const double queueRisk = Clamp(
        result.predictedPendingPackets /
            UtcThresholds::PREDICTIVE_BAD_QUEUE_PACKETS,
        0.0, 1.0);
    const double ageRisk = Clamp(
        result.predictedOldestAgeUs /
            UtcThresholds::PREDICTIVE_BAD_QUEUE_AGE_US,
        0.0, 1.0);
    const double trendRisk = Clamp(
        -result.snrSlopeDbPerSecond / 15.0, 0.0, 0.12);
    result.riskScore = Clamp(
        0.32 * snrRisk + 0.12 * ferRisk +
        0.20 * interferenceRisk + 0.12 * queueRisk +
        0.20 * ageRisk + trendRisk,
        0.0, 1.0);

    // Early warning override only for statistically reliable FER trends or
    // strongly rising interference. Do not use raw noisy SNR extrapolation as
    // a standalone override. High/critical thresholds remain unchanged.
    const bool reliableFerTrend =
        sample.ferTxSamples >= UtcThresholds::PREDICTIVE_MIN_FER_TX_SAMPLES &&
        sample.ferPercent >=
            UtcThresholds::PREDICTIVE_FER_EARLY_OBS_PERCENT &&
        result.predictedFerPercent > UtcThresholds::PREDICTIVE_BAD_FER_PERCENT &&
        result.ferSlopePercentPerSecond >= 1.0;
    const bool interferenceTrend =
        result.predictedInterferenceScore >=
            UtcThresholds::PREDICTIVE_BAD_INTERFERENCE_SCORE &&
        result.interferenceSlopePerSecond >= 5.0;
    result.earlyWarning =
        result.valid && (reliableFerTrend || interferenceTrend);
    if (result.earlyWarning) {
        ++s_stats.earlyWarningPredictions;
    }
    if (result.earlyWarning &&
        result.riskScore < UtcThresholds::PREDICTIVE_RISK_MEDIUM) {
        result.riskScore = UtcThresholds::PREDICTIVE_RISK_MEDIUM;
    }

    if (result.riskScore >= UtcThresholds::PREDICTIVE_RISK_CRITICAL) {
        result.riskLevel = RISK_CRITICAL;
        result.recommendedMinPower =
            UtcThresholds::PREDICTIVE_CRITICAL_MIN_POWER;
        result.recommendedMaxMcs =
            UtcThresholds::PREDICTIVE_CRITICAL_MAX_MCS;
        result.recommendedExtraSlots =
            UtcThresholds::PREDICTIVE_CRITICAL_EXTRA_SLOTS;
        ++s_stats.criticalRisk;
    }
    else if (result.riskScore >= UtcThresholds::PREDICTIVE_RISK_HIGH) {
        result.riskLevel = RISK_HIGH;
        result.recommendedMinPower =
            UtcThresholds::PREDICTIVE_HIGH_MIN_POWER;
        result.recommendedMaxMcs =
            UtcThresholds::PREDICTIVE_HIGH_MAX_MCS;
        result.recommendedExtraSlots =
            UtcThresholds::PREDICTIVE_HIGH_EXTRA_SLOTS;
        ++s_stats.highRisk;
    }
    else if (result.riskScore >= UtcThresholds::PREDICTIVE_RISK_MEDIUM) {
        result.riskLevel = RISK_MEDIUM;
        result.recommendedMinPower =
            UtcThresholds::PREDICTIVE_MEDIUM_MIN_POWER;
        result.recommendedMaxMcs =
            UtcThresholds::PREDICTIVE_MEDIUM_MAX_MCS;
        result.recommendedExtraSlots =
            UtcThresholds::PREDICTIVE_MEDIUM_EXTRA_SLOTS;
        ++s_stats.mediumRisk;
    }
    else {
        result.riskLevel = RISK_LOW;
        result.recommendedMinPower = 0;
        result.recommendedMaxMcs = 3;
        result.recommendedExtraSlots = 0;
        ++s_stats.lowRisk;
    }

    result.recommendSub6 =
        (result.riskLevel >= RISK_HIGH ||
         (result.riskLevel >= RISK_MEDIUM &&
          (result.predictedSnrDb < 6.0 ||
           result.predictedInterferenceScore >= 75.0))) &&
        (result.predictedSnrDb < UtcThresholds::PREDICTIVE_WARN_SNR_DB ||
         result.predictedInterferenceScore >=
             UtcThresholds::PREDICTIVE_BAD_INTERFERENCE_SCORE);
    result.recommendDsss =
        result.predictedInterferenceScore >=
            UtcThresholds::PREDICTIVE_BAD_INTERFERENCE_SCORE;
    result.allowMimo =
        result.riskScore < UtcThresholds::PREDICTIVE_MIMO_MAX_RISK &&
        result.predictedSnrDb >=
            UtcThresholds::PREDICTIVE_MIMO_MIN_SNR_DB &&
        !(result.recommendDsss && result.riskLevel >= RISK_HIGH);
    result.allowNoma =
        result.riskScore < UtcThresholds::PREDICTIVE_NOMA_MAX_RISK &&
        result.predictedSnrDb >=
            UtcThresholds::PREDICTIVE_NOMA_MIN_SNR_DB;

    ++s_stats.predictions;
    if (!result.valid) {
        ++s_stats.warmupPredictions;
    }
    if (result.riskLevel >= RISK_MEDIUM) {
        ++s_stats.predictedAdverse;
    }
    if (result.recommendSub6) {
        ++s_stats.sub6Recommendations;
    }
    if (result.recommendDsss) {
        ++s_stats.dsssRecommendations;
    }
    if (result.valid) {
        history.pendingForecasts.push_back({
            result.issueTimeUs,
            result.targetTimeUs,
            result.riskLevel >= RISK_MEDIUM,
            false,
            0,
            result.riskScore});
        while (history.pendingForecasts.size() > 64) {
            history.pendingForecasts.pop_front();
        }
    }
    history.latest = result;
    return result;
}

PredictiveLinkHealing::Prediction
PredictiveLinkHealing::GetLatestPrediction(uint16_t nodeId)
{
    const auto it = s_histories.find(nodeId);
    if (!s_enabled || it == s_histories.end()) {
        return Prediction{};
    }
    return it->second.latest;
}

bool PredictiveLinkHealing::AllowMimo(uint16_t nodeId, bool recordBlock)
{
    const Prediction prediction = GetLatestPrediction(nodeId);
    const bool allowed = !prediction.valid ||
        prediction.riskLevel < RISK_HIGH || prediction.allowMimo;
    if (!allowed && recordBlock) {
        ++s_stats.mimoBlocks;
    }
    return allowed;
}

bool PredictiveLinkHealing::AllowNoma(uint16_t nodeId, bool recordBlock)
{
    const Prediction prediction = GetLatestPrediction(nodeId);
    const bool allowed = !prediction.valid ||
        prediction.riskLevel < RISK_HIGH || prediction.allowNoma;
    if (!allowed && recordBlock) {
        ++s_stats.nomaBlocks;
    }
    return allowed;
}

void PredictiveLinkHealing::RecordBandAction(bool switched)
{
    if (switched) {
        ++s_stats.bandActions;
    }
}

void PredictiveLinkHealing::RecordPowerAction()
{
    ++s_stats.powerActions;
}

void PredictiveLinkHealing::RecordMcsAction()
{
    ++s_stats.mcsActions;
}

void PredictiveLinkHealing::RecordSlotAction()
{
    ++s_stats.slotActions;
}

void PredictiveLinkHealing::RecordEarlyProtectionAction()
{
    ++s_stats.earlyProtectionActions;
}

double PredictiveLinkHealing::ApplyStressSnr(uint16_t nodeId,
                                             uint64_t timeUs,
                                             double baseSnrDb)
{
    if (!s_enabled || !s_stressScenario ||
        nodeId == 0 ||
        nodeId % UtcThresholds::PREDICTIVE_STRESS_NODE_MODULO != 0 ||
        timeUs < UtcThresholds::PREDICTIVE_STRESS_START_US ||
        timeUs >= UtcThresholds::PREDICTIVE_STRESS_END_US) {
        return baseSnrDb;
    }
    ++s_stats.stressSamples;
    const double phase = Clamp(
        static_cast<double>(timeUs -
            UtcThresholds::PREDICTIVE_STRESS_START_US) /
            static_cast<double>(UtcThresholds::PREDICTIVE_STRESS_END_US -
                                UtcThresholds::PREDICTIVE_STRESS_START_US),
        0.0, 1.0);
    return std::max(2.0, baseSnrDb - 22.0 * phase);
}

double PredictiveLinkHealing::ApplyStressFer(uint16_t nodeId,
                                             uint64_t timeUs,
                                             double baseFerPercent)
{
    if (!s_enabled || !s_stressScenario ||
        nodeId == 0 ||
        nodeId % UtcThresholds::PREDICTIVE_STRESS_NODE_MODULO != 0 ||
        timeUs < UtcThresholds::PREDICTIVE_STRESS_START_US ||
        timeUs >= UtcThresholds::PREDICTIVE_STRESS_END_US) {
        return baseFerPercent;
    }
    const double phase = Clamp(
        static_cast<double>(timeUs -
            UtcThresholds::PREDICTIVE_STRESS_START_US) /
            static_cast<double>(UtcThresholds::PREDICTIVE_STRESS_END_US -
                                UtcThresholds::PREDICTIVE_STRESS_START_US),
        0.0, 1.0);
    return std::min(45.0, baseFerPercent + 30.0 * phase);
}

double PredictiveLinkHealing::GetStressInterferenceScore(
    uint16_t nodeId,
    uint64_t timeUs)
{
    if (!s_enabled || !s_stressScenario ||
        nodeId == 0 ||
        nodeId % UtcThresholds::PREDICTIVE_STRESS_NODE_MODULO != 0 ||
        timeUs < UtcThresholds::PREDICTIVE_STRESS_START_US ||
        timeUs >= UtcThresholds::PREDICTIVE_STRESS_END_US) {
        return 0.0;
    }
    const double phase = Clamp(
        static_cast<double>(timeUs -
            UtcThresholds::PREDICTIVE_STRESS_START_US) /
            static_cast<double>(UtcThresholds::PREDICTIVE_STRESS_END_US -
                                UtcThresholds::PREDICTIVE_STRESS_START_US),
        0.0, 1.0);
    return 20.0 + 70.0 * phase;
}

const char* PredictiveLinkHealing::RiskName(RiskLevel level)
{
    switch (level) {
        case RISK_MEDIUM: return "中";
        case RISK_HIGH: return "高";
        case RISK_CRITICAL: return "严重";
        case RISK_LOW:
        default: return "低";
    }
}

PredictiveLinkHealing::SummarySnapshot
PredictiveLinkHealing::GetSummarySnapshot()
{
    SummarySnapshot snapshot;
    snapshot.enabled = s_enabled;
    snapshot.stressScenario = s_stressScenario;
    snapshot.truePositive = s_stats.truePositive;
    snapshot.falsePositive = s_stats.falsePositive;
    snapshot.falseNegative = s_stats.falseNegative;
    const double precisionDen = static_cast<double>(
        s_stats.truePositive + s_stats.falsePositive);
    const double recallDen = static_cast<double>(
        s_stats.truePositive + s_stats.falseNegative);
    snapshot.precisionPercent = precisionDen > 0.0
        ? static_cast<double>(s_stats.truePositive) / precisionDen * 100.0
        : 0.0;
    snapshot.recallPercent = recallDen > 0.0
        ? static_cast<double>(s_stats.truePositive) / recallDen * 100.0
        : 0.0;
    const double p = snapshot.precisionPercent / 100.0;
    const double r = snapshot.recallPercent / 100.0;
    snapshot.f1Percent = (p + r) > 0.0
        ? 2.0 * p * r / (p + r) * 100.0
        : 0.0;
    snapshot.adverseEpisodes = s_stats.adverseEpisodes;
    snapshot.warnedAdverseEpisodes = s_stats.warnedAdverseEpisodes;
    snapshot.missedAdverseEpisodes = s_stats.missedAdverseEpisodes;
    snapshot.episodeRecallPercent = s_stats.adverseEpisodes > 0
        ? static_cast<double>(s_stats.warnedAdverseEpisodes) /
              static_cast<double>(s_stats.adverseEpisodes) * 100.0
        : 0.0;
    snapshot.episodeLeadAverageMs = s_stats.warnedAdverseEpisodes > 0
        ? static_cast<double>(s_stats.episodeLeadTimeTotalUs) /
              static_cast<double>(s_stats.warnedAdverseEpisodes) / 1000.0
        : 0.0;
    snapshot.episodeLeadMinMs = static_cast<double>(
        s_stats.episodeLeadTimeMinUs) / 1000.0;
    snapshot.episodeLeadMaxMs = static_cast<double>(
        s_stats.episodeLeadTimeMaxUs) / 1000.0;
    snapshot.earlyProtectionActions = s_stats.earlyProtectionActions;
    return snapshot;
}

void PredictiveLinkHealing::PrintStatistics()
{
    std::printf("\n==================== 预测式链路自愈统计 ====================\n");
    std::printf("状态: %s，预测提前量=%llu us，历史窗口=%u，压力场景=%s\n",
        s_enabled ? "启用" : "禁用",
        static_cast<unsigned long long>(s_lookAheadUs),
        s_historyWindow,
        s_stressScenario ? "启用" : "禁用");
    std::printf("观测/预测: %llu/%llu，风险分布 低/中/高/严重=%llu/%llu/%llu/%llu\n",
        static_cast<unsigned long long>(s_stats.observations),
        static_cast<unsigned long long>(s_stats.predictions),
        static_cast<unsigned long long>(s_stats.lowRisk),
        static_cast<unsigned long long>(s_stats.mediumRisk),
        static_cast<unsigned long long>(s_stats.highRisk),
        static_cast<unsigned long long>(s_stats.criticalRisk));
    const double accuracy = s_stats.validated > 0
        ? 100.0 * static_cast<double>(s_stats.truePositive +
                                     s_stats.trueNegative) /
            static_cast<double>(s_stats.validated)
        : 0.0;
    const double precisionDen = static_cast<double>(
        s_stats.truePositive + s_stats.falsePositive);
    const double recallDen = static_cast<double>(
        s_stats.truePositive + s_stats.falseNegative);
    const double precision = precisionDen > 0.0
        ? 100.0 * static_cast<double>(s_stats.truePositive) /
            precisionDen
        : 0.0;
    const double recall = recallDen > 0.0
        ? 100.0 * static_cast<double>(s_stats.truePositive) /
            recallDen
        : 0.0;
    uint64_t pendingValidation = 0;
    for (const auto& entry : s_histories) {
        pendingValidation += entry.second.pendingForecasts.size();
    }
    const uint64_t accountingTotal = s_stats.validated + pendingValidation +
        s_stats.warmupPredictions;
    std::printf("预测验证样本: 已验证/预测窗尾待验证/预热期排除=%llu/%llu/%llu，对账=%llu/%llu (%s)\n",
        static_cast<unsigned long long>(s_stats.validated),
        static_cast<unsigned long long>(pendingValidation),
        static_cast<unsigned long long>(s_stats.warmupPredictions),
        static_cast<unsigned long long>(accountingTotal),
        static_cast<unsigned long long>(s_stats.predictions),
        accountingTotal == s_stats.predictions ? "一致" : "不一致");
    const double f1 = (precisionDen > 0.0 && recallDen > 0.0 &&
                       (precision + recall) > 0.0)
        ? 2.0 * precision * recall / (precision + recall)
        : 0.0;
    const double specificityDen = static_cast<double>(
        s_stats.trueNegative + s_stats.falsePositive);
    const double specificity = specificityDen > 0.0
        ? 100.0 * static_cast<double>(s_stats.trueNegative) /
            specificityDen
        : 0.0;
    const double balancedAccuracy = recallDen > 0.0
        ? 0.5 * (recall + specificity)
        : 0.0;
    if (recallDen > 0.0) {
        std::printf("预测验证 TP/FP/TN/FN=%llu/%llu/%llu/%llu，准确率=%.2f%% 精确率=%.2f%% 召回率=%.2f%% F1=%.2f%% 平衡准确率=%.2f%%\n",
            static_cast<unsigned long long>(s_stats.truePositive),
            static_cast<unsigned long long>(s_stats.falsePositive),
            static_cast<unsigned long long>(s_stats.trueNegative),
            static_cast<unsigned long long>(s_stats.falseNegative),
            accuracy, precision, recall, f1, balancedAccuracy);
    } else {
        std::printf("预测验证 TP/FP/TN/FN=%llu/%llu/%llu/%llu，准确率=%.2f%% 精确率=%s 召回率=%s F1=%s（本场景无可信adverse正样本）\n",
            static_cast<unsigned long long>(s_stats.truePositive),
            static_cast<unsigned long long>(s_stats.falsePositive),
            static_cast<unsigned long long>(s_stats.trueNegative),
            static_cast<unsigned long long>(s_stats.falseNegative),
            accuracy, precisionDen > 0.0 ? "0.00%" : "N/A",
            "N/A", "N/A");
    }
    const double averageLeadMs = s_stats.truePositive > 0
        ? static_cast<double>(s_stats.leadTimeTotalUs) /
            static_cast<double>(s_stats.truePositive) / 1000.0
        : 0.0;
    std::printf("逐预测TP提前量 平均/最小/最大=%.3f/%.3f/%.3f ms\n",
        averageLeadMs,
        static_cast<double>(s_stats.leadTimeMinUs) / 1000.0,
        static_cast<double>(s_stats.leadTimeMaxUs) / 1000.0);
    const double episodeLeadAverageMs = s_stats.warnedAdverseEpisodes > 0
        ? static_cast<double>(s_stats.episodeLeadTimeTotalUs) /
            static_cast<double>(s_stats.warnedAdverseEpisodes) / 1000.0
        : 0.0;
    const double episodeRecall = s_stats.adverseEpisodes > 0
        ? 100.0 * static_cast<double>(s_stats.warnedAdverseEpisodes) /
            static_cast<double>(s_stats.adverseEpisodes)
        : 0.0;
    std::printf("事件级首报: adverse事件/已提前预警/漏报=%llu/%llu/%llu，事件召回率=%.2f%%\n",
        static_cast<unsigned long long>(s_stats.adverseEpisodes),
        static_cast<unsigned long long>(s_stats.warnedAdverseEpisodes),
        static_cast<unsigned long long>(s_stats.missedAdverseEpisodes),
        episodeRecall);
    std::printf("事件级最早预警提前量 平均/最小/最大=%.3f/%.3f/%.3f ms\n",
        episodeLeadAverageMs,
        static_cast<double>(s_stats.episodeLeadTimeMinUs) / 1000.0,
        static_cast<double>(s_stats.episodeLeadTimeMaxUs) / 1000.0);
    std::printf("趋势型提前预警/已执行轻度预保护=%llu/%llu\n",
        static_cast<unsigned long long>(s_stats.earlyWarningPredictions),
        static_cast<unsigned long long>(s_stats.earlyProtectionActions));
    std::printf("预测建议 Sub-6/DSSS=%llu/%llu，实际动作 频段/功率/MCS/时隙=%llu/%llu/%llu/%llu\n",
        static_cast<unsigned long long>(s_stats.sub6Recommendations),
        static_cast<unsigned long long>(s_stats.dsssRecommendations),
        static_cast<unsigned long long>(s_stats.bandActions),
        static_cast<unsigned long long>(s_stats.powerActions),
        static_cast<unsigned long long>(s_stats.mcsActions),
        static_cast<unsigned long long>(s_stats.slotActions));
    std::printf("风险门控跳过 MIMO/NOMA候选=%llu/%llu，压力注入样本=%llu\n",
        static_cast<unsigned long long>(s_stats.mimoBlocks),
        static_cast<unsigned long long>(s_stats.nomaBlocks),
        static_cast<unsigned long long>(s_stats.stressSamples));
    std::printf("验证口径: 未来%llu us窗口内出现任一可信adverse事件即为正样本；FER需>=30个TX样本且具持续性。\n",
        static_cast<unsigned long long>(s_lookAheadUs));
    std::printf("说明: 使用风险融合与FER可信度门控，并统计事件级首报提前量，避免同一异常的重复10ms预测拉低真实预警提前量。\n");
    std::printf("==============================================================\n");
}

} // namespace utc
