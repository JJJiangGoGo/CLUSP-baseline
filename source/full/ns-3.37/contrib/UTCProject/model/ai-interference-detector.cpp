#include "ai-interference-detector.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <numeric>
#include <vector>
#include "utc-thresholds.h"

namespace utc {

//==============================================================================
// 规则兜底检测器，用于 AI 检测低置信度时的确定性回退。
//==============================================================================
RuleBasedInterferenceDetector::RuleBasedInterferenceDetector()
{
    Reset();
}

void RuleBasedInterferenceDetector::Reset()
{
    m_lastResults.clear();
    m_detectionCount = 0;
    m_interferenceCount = 0;
    m_narrowbandCount = 0;
    m_widebandCount = 0;
    m_pulseCount = 0;
    m_sweepCount = 0;
    m_unknownCount = 0;
}

double RuleBasedInterferenceDetector::Clamp(
    double value,
    double minValue,
    double maxValue)
{
    return std::max(minValue, std::min(value, maxValue));
}

InterferenceResult RuleBasedInterferenceDetector::Detect(
    uint16_t nodeId,
    const NodeChannelHistory& history)
{
    InterferenceResult result;
    m_detectionCount++;

    if (history.IsEmpty()) {
        m_lastResults[nodeId] = result;
        return result;
    }

    const std::vector<ChannelSample> recent =
        history.GetRecent(UtcThresholds::INTERFERENCE_HISTORY_SAMPLES);
    const ChannelSample latest = history.GetLatest();

    double snrSum = 0.0;
    double ferSum = 0.0;

    for (const auto& sample : recent) {
        snrSum += sample.snr;
        ferSum += sample.fer;
    }

    result.averageSnr = recent.empty()
        ? latest.snr
        : snrSum / static_cast<double>(recent.size());

    result.averageFer = recent.empty()
        ? latest.fer
        : ferSum / static_cast<double>(recent.size());

    result.snrTrend = history.GetSnrTrend();

    double score = 0.0;

    if (result.averageSnr <
        UtcThresholds::INTERFERENCE_SCORE_SNR_REFERENCE_DB) {
        score +=
            (UtcThresholds::INTERFERENCE_SCORE_SNR_REFERENCE_DB -
             result.averageSnr) *
            UtcThresholds::INTERFERENCE_SCORE_SNR_WEIGHT;
    }

    score += result.averageFer *
        UtcThresholds::INTERFERENCE_SCORE_FER_WEIGHT;

    if (result.snrTrend < 0.0) {
        score += (-result.snrTrend) *
            UtcThresholds::INTERFERENCE_SCORE_TREND_WEIGHT;
    }

    if (latest.rssi >= UtcThresholds::INTERFERENCE_HIGH_RSSI_DB &&
        latest.snr < UtcThresholds::INTERFERENCE_LOW_SNR_DB) {
        score += UtcThresholds::INTERFERENCE_RSSI_SNR_SCORE;
    }

    result.score = Clamp(score, 0.0, 100.0);

    if (latest.fer >=
            UtcThresholds::INTERFERENCE_PULSE_LATEST_FER_PERCENT &&
        result.averageFer <
            UtcThresholds::INTERFERENCE_PULSE_AVERAGE_FER_PERCENT) {
        result.detected = true;
        result.type = INTERFERENCE_PULSE;
    }
    else if (result.averageSnr <
                 UtcThresholds::INTERFERENCE_WIDEBAND_SNR_DB &&
             result.averageFer >=
                 UtcThresholds::INTERFERENCE_WIDEBAND_FER_PERCENT) {
        result.detected = true;
        result.type = INTERFERENCE_WIDEBAND;
    }
    else if (latest.rssi >= UtcThresholds::INTERFERENCE_HIGH_RSSI_DB &&
             latest.snr < UtcThresholds::INTERFERENCE_LOW_SNR_DB &&
             latest.fer >=
                 UtcThresholds::INTERFERENCE_NARROWBAND_FER_PERCENT) {
        result.detected = true;
        result.type = INTERFERENCE_NARROWBAND;
    }
    else if (result.snrTrend <=
                 UtcThresholds::INTERFERENCE_SWEEP_TREND &&
             latest.fer >=
                 UtcThresholds::INTERFERENCE_SWEEP_FER_PERCENT) {
        result.detected = true;
        result.type = INTERFERENCE_SWEEP;
    }
    else if (result.score >=
             UtcThresholds::INTERFERENCE_DETECTION_SCORE) {
        result.detected = true;
        result.type = INTERFERENCE_UNKNOWN;
    }

    if (result.detected) {
        if (result.score >= UtcThresholds::INTERFERENCE_HIGH_SCORE) {
            result.level = INTERFERENCE_LEVEL_HIGH;
        }
        else if (result.score >=
                 UtcThresholds::INTERFERENCE_MEDIUM_SCORE) {
            result.level = INTERFERENCE_LEVEL_MEDIUM;
        }
        else {
            result.level = INTERFERENCE_LEVEL_LOW;
        }

        m_interferenceCount++;

        switch (result.type) {
            case INTERFERENCE_NARROWBAND:
                m_narrowbandCount++;
                break;
            case INTERFERENCE_WIDEBAND:
                m_widebandCount++;
                break;
            case INTERFERENCE_PULSE:
                m_pulseCount++;
                break;
            case INTERFERENCE_SWEEP:
                m_sweepCount++;
                break;
            case INTERFERENCE_UNKNOWN:
                m_unknownCount++;
                break;
            default:
                break;
        }
    }

    m_lastResults[nodeId] = result;
    return result;
}

InterferenceResult RuleBasedInterferenceDetector::GetLastResult(
    uint16_t nodeId) const
{
    auto it = m_lastResults.find(nodeId);
    if (it == m_lastResults.end()) {
        return InterferenceResult();
    }

    return it->second;
}

const char* RuleBasedInterferenceDetector::TypeName(InterferenceType type)
{
    switch (type) {
        case INTERFERENCE_NARROWBAND:
            return "窄带干扰";
        case INTERFERENCE_WIDEBAND:
            return "宽带干扰";
        case INTERFERENCE_PULSE:
            return "脉冲干扰";
        case INTERFERENCE_SWEEP:
            return "扫频干扰";
        case INTERFERENCE_UNKNOWN:
            return "疑似干扰";
        case INTERFERENCE_NONE:
        default:
            return "无干扰";
    }
}

const char* RuleBasedInterferenceDetector::LevelName(InterferenceLevel level)
{
    switch (level) {
        case INTERFERENCE_LEVEL_LOW:
            return "低";
        case INTERFERENCE_LEVEL_MEDIUM:
            return "中";
        case INTERFERENCE_LEVEL_HIGH:
            return "高";
        case INTERFERENCE_LEVEL_NONE:
        default:
            return "无";
    }
}

void RuleBasedInterferenceDetector::PrintStatistics() const
{
    const double rate = m_detectionCount > 0
        ? 100.0 * static_cast<double>(m_interferenceCount) /
          static_cast<double>(m_detectionCount)
        : 0.0;

    printf("\n==================== 规则干扰检测兜底统计 ====================\n");
    printf("检测调用次数: %llu\n",
           static_cast<unsigned long long>(m_detectionCount));
    printf("判定存在干扰: %llu (%.2f%%)\n",
           static_cast<unsigned long long>(m_interferenceCount), rate);
    printf("窄带/宽带/脉冲/扫频/疑似: %llu/%llu/%llu/%llu/%llu\n",
           static_cast<unsigned long long>(m_narrowbandCount),
           static_cast<unsigned long long>(m_widebandCount),
           static_cast<unsigned long long>(m_pulseCount),
           static_cast<unsigned long long>(m_sweepCount),
           static_cast<unsigned long long>(m_unknownCount));
    printf("==============================================================\n");
}

//==============================================================================
// Tiny MLP AI detector
//==============================================================================
AiInterferenceDetector::AiInterferenceDetector()
    : m_modelLoaded(false),
      m_detectionCount(0),
      m_aiDecisionCount(0),
      m_ruleFallbackCount(0),
      m_lowConfidenceFallbackCount(0),
      m_interferenceCount(0),
      m_narrowbandCount(0),
      m_widebandCount(0),
      m_pulseCount(0),
      m_sweepCount(0),
      m_unknownCount(0),
      m_confidenceSum(0.0)
{
}

void AiInterferenceDetector::Configure(const Config& config)
{
    m_config = config;
    m_config.confidenceThreshold = Clamp(
        m_config.confidenceThreshold, 0.0, 1.0);

    m_modelLoaded = false;
    m_loadedModelPath.clear();
    if (m_config.enabled) {
        if (!LoadModel(m_config.modelPath)) {
            std::fprintf(stderr,
                "[AI干扰检测] 模型加载失败: %s；%s\n",
                m_config.modelPath.c_str(),
                m_config.allowRuleFallback
                    ? "将使用规则检测兜底"
                    : "AI检测将返回无干扰");
        }
    }
    Reset();
}

void AiInterferenceDetector::Reset()
{
    m_lastResults.clear();
    m_ruleFallback.Reset();
    m_detectionCount = 0;
    m_aiDecisionCount = 0;
    m_ruleFallbackCount = 0;
    m_lowConfidenceFallbackCount = 0;
    m_interferenceCount = 0;
    m_narrowbandCount = 0;
    m_widebandCount = 0;
    m_pulseCount = 0;
    m_sweepCount = 0;
    m_unknownCount = 0;
    m_confidenceSum = 0.0;
}

bool AiInterferenceDetector::LoadModel(const std::string& path)
{
    std::ifstream input(path);
    if (!input.is_open()) {
        return false;
    }

    std::string magic;
    std::size_t inputDim = 0;
    std::size_t h1Dim = 0;
    std::size_t h2Dim = 0;
    std::size_t classCount = 0;
    input >> magic;
    input >> inputDim >> h1Dim >> h2Dim >> classCount;

    if (!input.good() || magic != "UTC_AI_INTERFERENCE_MLP_V1" ||
        inputDim != FEATURE_DIM || h1Dim != HIDDEN1_DIM ||
        h2Dim != HIDDEN2_DIM || classCount != CLASS_COUNT) {
        return false;
    }

    Model candidate;
    const auto readArray = [&input](auto& values) -> bool {
        for (auto& value : values) {
            if (!(input >> value)) {
                return false;
            }
        }
        return true;
    };

    if (!readArray(candidate.mean) ||
        !readArray(candidate.stddev) ||
        !readArray(candidate.w1) ||
        !readArray(candidate.b1) ||
        !readArray(candidate.w2) ||
        !readArray(candidate.b2) ||
        !readArray(candidate.w3) ||
        !readArray(candidate.b3)) {
        return false;
    }

    for (double& value : candidate.stddev) {
        if (!std::isfinite(value) || std::abs(value) < 1e-9) {
            value = 1.0;
        }
    }

    m_model = candidate;
    m_modelLoaded = true;
    m_loadedModelPath = path;
    return true;
}

bool AiInterferenceDetector::IsModelLoaded() const
{
    return m_modelLoaded;
}

const AiInterferenceDetector::Config& AiInterferenceDetector::GetConfig() const
{
    return m_config;
}

double AiInterferenceDetector::Clamp(
    double value,
    double minValue,
    double maxValue)
{
    return std::max(minValue, std::min(value, maxValue));
}

AiInterferenceDetector::Features AiInterferenceDetector::ExtractFeatures(
    const NodeChannelHistory& history)
{
    Features features{};
    if (history.IsEmpty()) {
        return features;
    }

    const std::vector<ChannelSample> recent =
        history.GetRecent(UtcThresholds::INTERFERENCE_HISTORY_SAMPLES);
    const std::size_t count = recent.size();
    if (count == 0) {
        return features;
    }

    double snrSum = 0.0;
    double snrSqSum = 0.0;
    double snrMin = std::numeric_limits<double>::max();
    double snrMax = std::numeric_limits<double>::lowest();
    double rssiSum = 0.0;
    double rssiSqSum = 0.0;
    double ferSum = 0.0;
    double ferMax = 0.0;

    for (const auto& sample : recent) {
        snrSum += sample.snr;
        snrSqSum += sample.snr * sample.snr;
        snrMin = std::min(snrMin, sample.snr);
        snrMax = std::max(snrMax, sample.snr);
        rssiSum += sample.rssi;
        rssiSqSum += sample.rssi * sample.rssi;
        ferSum += sample.fer;
        ferMax = std::max(ferMax, sample.fer);
    }

    const double invCount = 1.0 / static_cast<double>(count);
    const double averageSnr = snrSum * invCount;
    const double averageRssi = rssiSum * invCount;
    const double averageFer = ferSum * invCount;
    const double snrVariance = std::max(
        0.0, snrSqSum * invCount - averageSnr * averageSnr);
    const double rssiVariance = std::max(
        0.0, rssiSqSum * invCount - averageRssi * averageRssi);

    const std::size_t half = count / 2;
    double ferTrend = 0.0;
    if (half > 0 && count - half > 0) {
        double first = 0.0;
        double second = 0.0;
        for (std::size_t i = 0; i < half; ++i) {
            first += recent[i].fer;
        }
        for (std::size_t i = half; i < count; ++i) {
            second += recent[i].fer;
        }
        ferTrend = second / static_cast<double>(count - half) -
                   first / static_cast<double>(half);
    }

    const ChannelSample& latest = recent.back();
    features[0] = latest.snr;
    features[1] = averageSnr;
    features[2] = std::sqrt(snrVariance);
    features[3] = snrMin;
    features[4] = snrMax - snrMin;
    features[5] = history.GetSnrTrend();
    features[6] = latest.rssi;
    features[7] = averageRssi;
    features[8] = std::sqrt(rssiVariance);
    features[9] = latest.fer;
    features[10] = averageFer;
    features[11] = ferMax;
    features[12] = ferTrend;
    features[13] = static_cast<double>(latest.bandId);
    features[14] = static_cast<double>(latest.powerLevel);
    features[15] = std::min(
        1.0,
        static_cast<double>(count) /
            static_cast<double>(UtcThresholds::INTERFERENCE_HISTORY_SAMPLES));
    return features;
}

double AiInterferenceDetector::ComputeRiskScore(
    const NodeChannelHistory& history)
{
    if (history.IsEmpty()) {
        return 0.0;
    }

    const std::vector<ChannelSample> recent =
        history.GetRecent(UtcThresholds::INTERFERENCE_HISTORY_SAMPLES);
    const ChannelSample latest = history.GetLatest();
    double averageSnr = 0.0;
    double averageFer = 0.0;
    for (const auto& sample : recent) {
        averageSnr += sample.snr;
        averageFer += sample.fer;
    }
    const double count = static_cast<double>(std::max<std::size_t>(1, recent.size()));
    averageSnr /= count;
    averageFer /= count;
    const double snrTrend = history.GetSnrTrend();

    double score = 0.0;
    if (averageSnr < UtcThresholds::INTERFERENCE_SCORE_SNR_REFERENCE_DB) {
        score += (UtcThresholds::INTERFERENCE_SCORE_SNR_REFERENCE_DB -
                  averageSnr) *
                 UtcThresholds::INTERFERENCE_SCORE_SNR_WEIGHT;
    }
    score += averageFer * UtcThresholds::INTERFERENCE_SCORE_FER_WEIGHT;
    if (snrTrend < 0.0) {
        score += (-snrTrend) * UtcThresholds::INTERFERENCE_SCORE_TREND_WEIGHT;
    }
    if (latest.rssi >= UtcThresholds::INTERFERENCE_HIGH_RSSI_DB &&
        latest.snr < UtcThresholds::INTERFERENCE_LOW_SNR_DB) {
        score += UtcThresholds::INTERFERENCE_RSSI_SNR_SCORE;
    }
    return Clamp(score, 0.0, 100.0);
}

AiInterferenceDetector::Probabilities AiInterferenceDetector::Forward(
    const Features& rawFeatures) const
{
    std::array<double, FEATURE_DIM> x{};
    std::array<double, HIDDEN1_DIM> h1{};
    std::array<double, HIDDEN2_DIM> h2{};
    std::array<double, CLASS_COUNT> logits{};
    Probabilities probabilities{};

    for (std::size_t i = 0; i < FEATURE_DIM; ++i) {
        x[i] = (rawFeatures[i] - m_model.mean[i]) / m_model.stddev[i];
    }

    for (std::size_t row = 0; row < HIDDEN1_DIM; ++row) {
        double value = m_model.b1[row];
        for (std::size_t col = 0; col < FEATURE_DIM; ++col) {
            value += m_model.w1[row * FEATURE_DIM + col] * x[col];
        }
        h1[row] = std::max(0.0, value);
    }

    for (std::size_t row = 0; row < HIDDEN2_DIM; ++row) {
        double value = m_model.b2[row];
        for (std::size_t col = 0; col < HIDDEN1_DIM; ++col) {
            value += m_model.w2[row * HIDDEN1_DIM + col] * h1[col];
        }
        h2[row] = std::max(0.0, value);
    }

    double maximumLogit = std::numeric_limits<double>::lowest();
    for (std::size_t row = 0; row < CLASS_COUNT; ++row) {
        double value = m_model.b3[row];
        for (std::size_t col = 0; col < HIDDEN2_DIM; ++col) {
            value += m_model.w3[row * HIDDEN2_DIM + col] * h2[col];
        }
        logits[row] = value;
        maximumLogit = std::max(maximumLogit, value);
    }

    double denominator = 0.0;
    for (std::size_t i = 0; i < CLASS_COUNT; ++i) {
        probabilities[i] = std::exp(logits[i] - maximumLogit);
        denominator += probabilities[i];
    }
    denominator = std::max(denominator, 1e-12);
    for (double& probability : probabilities) {
        probability /= denominator;
    }
    return probabilities;
}

InterferenceResult AiInterferenceDetector::MakeAiResult(
    const NodeChannelHistory& history,
    const Probabilities& probabilities) const
{
    InterferenceResult result;
    result.modelLoaded = m_modelLoaded;
    result.usedAi = true;

    const std::vector<ChannelSample> recent =
        history.GetRecent(UtcThresholds::INTERFERENCE_HISTORY_SAMPLES);
    if (!recent.empty()) {
        result.averageSnr = std::accumulate(
            recent.begin(), recent.end(), 0.0,
            [](double sum, const ChannelSample& sample) {
                return sum + sample.snr;
            }) / static_cast<double>(recent.size());
        result.averageFer = std::accumulate(
            recent.begin(), recent.end(), 0.0,
            [](double sum, const ChannelSample& sample) {
                return sum + sample.fer;
            }) / static_cast<double>(recent.size());
    }
    result.snrTrend = history.GetSnrTrend();

    const auto best = std::max_element(
        probabilities.begin(), probabilities.end());
    const std::size_t classIndex = static_cast<std::size_t>(
        std::distance(probabilities.begin(), best));
    result.confidence = *best;
    result.type = static_cast<InterferenceType>(classIndex);
    result.detected = result.type != INTERFERENCE_NONE;

    const double interferenceProbability = Clamp(
        1.0 - probabilities[0], 0.0, 1.0);
    result.score = ComputeRiskScore(history) * interferenceProbability;

    if (result.detected) {
        if (result.score >= UtcThresholds::INTERFERENCE_HIGH_SCORE) {
            result.level = INTERFERENCE_LEVEL_HIGH;
        }
        else if (result.score >= UtcThresholds::INTERFERENCE_MEDIUM_SCORE) {
            result.level = INTERFERENCE_LEVEL_MEDIUM;
        }
        else {
            result.level = INTERFERENCE_LEVEL_LOW;
        }
    }
    return result;
}

InterferenceResult AiInterferenceDetector::MakeFallbackResult(
    uint16_t nodeId,
    const NodeChannelHistory& history)
{
    InterferenceResult result;
    if (m_config.allowRuleFallback) {
        result = m_ruleFallback.Detect(nodeId, history);
        result.usedRuleFallback = true;
    }
    result.modelLoaded = m_modelLoaded;
    result.confidence = 0.0;
    result.usedAi = false;
    return result;
}

void AiInterferenceDetector::RegisterResult(
    uint16_t nodeId,
    const InterferenceResult& result)
{
    ++m_detectionCount;
    if (result.usedAi) {
        ++m_aiDecisionCount;
        m_confidenceSum += result.confidence;
    }
    if (result.usedRuleFallback) {
        ++m_ruleFallbackCount;
    }
    if (result.detected) {
        ++m_interferenceCount;
        switch (result.type) {
            case INTERFERENCE_NARROWBAND:
                ++m_narrowbandCount;
                break;
            case INTERFERENCE_WIDEBAND:
                ++m_widebandCount;
                break;
            case INTERFERENCE_PULSE:
                ++m_pulseCount;
                break;
            case INTERFERENCE_SWEEP:
                ++m_sweepCount;
                break;
            case INTERFERENCE_UNKNOWN:
                ++m_unknownCount;
                break;
            default:
                break;
        }
    }
    m_lastResults[nodeId] = result;
}

InterferenceResult AiInterferenceDetector::Detect(
    uint16_t nodeId,
    const NodeChannelHistory& history)
{
    if (history.IsEmpty()) {
        InterferenceResult result;
        result.modelLoaded = m_modelLoaded;
        RegisterResult(nodeId, result);
        return result;
    }

    if (!m_config.enabled || !m_modelLoaded) {
        InterferenceResult result = MakeFallbackResult(nodeId, history);
        RegisterResult(nodeId, result);
        return result;
    }

    const Features features = ExtractFeatures(history);
    const Probabilities probabilities = Forward(features);
    const double confidence = *std::max_element(
        probabilities.begin(), probabilities.end());

    if (confidence < m_config.confidenceThreshold) {
        ++m_lowConfidenceFallbackCount;
        InterferenceResult result = MakeFallbackResult(nodeId, history);
        RegisterResult(nodeId, result);
        return result;
    }

    InterferenceResult result = MakeAiResult(history, probabilities);
    RegisterResult(nodeId, result);
    return result;
}

InterferenceResult AiInterferenceDetector::GetLastResult(
    uint16_t nodeId) const
{
    const auto it = m_lastResults.find(nodeId);
    if (it == m_lastResults.end()) {
        return InterferenceResult();
    }
    return it->second;
}

const char* AiInterferenceDetector::TypeName(InterferenceType type)
{
    return RuleBasedInterferenceDetector::TypeName(type);
}

const char* AiInterferenceDetector::LevelName(InterferenceLevel level)
{
    return RuleBasedInterferenceDetector::LevelName(level);
}

void AiInterferenceDetector::PrintStatistics() const
{
    const double interferenceRate = m_detectionCount > 0
        ? 100.0 * static_cast<double>(m_interferenceCount) /
              static_cast<double>(m_detectionCount)
        : 0.0;
    const double averageConfidence = m_aiDecisionCount > 0
        ? m_confidenceSum / static_cast<double>(m_aiDecisionCount)
        : 0.0;

    std::printf("\n==================== AI干扰检测统计 ====================\n");
    std::printf("AI状态: %s | 模型: %s\n",
        m_config.enabled ? "启用" : "禁用",
        m_modelLoaded ? "已加载" : "未加载");
    std::printf("网络结构: 16-32-16-5 | 置信度门限: %.2f | 规则兜底: %s\n",
        m_config.confidenceThreshold,
        m_config.allowRuleFallback ? "启用" : "禁用");
    if (m_modelLoaded) {
        std::printf("模型路径: %s\n", m_loadedModelPath.c_str());
    }
    std::printf("检测调用: %llu | AI决策: %llu | 规则回退: %llu | 低置信度回退: %llu\n",
        static_cast<unsigned long long>(m_detectionCount),
        static_cast<unsigned long long>(m_aiDecisionCount),
        static_cast<unsigned long long>(m_ruleFallbackCount),
        static_cast<unsigned long long>(m_lowConfidenceFallbackCount));
    std::printf("AI平均分类置信度: %.4f\n", averageConfidence);
    std::printf("判定存在干扰: %llu (%.2f%%)\n",
        static_cast<unsigned long long>(m_interferenceCount),
        interferenceRate);
    std::printf("窄带/宽带/脉冲/扫频/疑似: %llu/%llu/%llu/%llu/%llu\n",
        static_cast<unsigned long long>(m_narrowbandCount),
        static_cast<unsigned long long>(m_widebandCount),
        static_cast<unsigned long long>(m_pulseCount),
        static_cast<unsigned long long>(m_sweepCount),
        static_cast<unsigned long long>(m_unknownCount));
    std::printf("========================================================\n");
}

} // namespace utc
