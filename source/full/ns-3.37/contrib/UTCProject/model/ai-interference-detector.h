#ifndef AI_INTERFERENCE_DETECTOR_H
#define AI_INTERFERENCE_DETECTOR_H

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include "uav-common.h"

namespace utc {

// 干扰类型。AI分类器输出前5类；UNKNOWN仅用于规则回退无法明确分类时。
enum InterferenceType : uint8_t {
    INTERFERENCE_NONE = 0,
    INTERFERENCE_NARROWBAND = 1,
    INTERFERENCE_WIDEBAND = 2,
    INTERFERENCE_PULSE = 3,
    INTERFERENCE_SWEEP = 4,
    INTERFERENCE_UNKNOWN = 5
};

// 干扰严重程度
enum InterferenceLevel : uint8_t {
    INTERFERENCE_LEVEL_NONE = 0,
    INTERFERENCE_LEVEL_LOW = 1,
    INTERFERENCE_LEVEL_MEDIUM = 2,
    INTERFERENCE_LEVEL_HIGH = 3
};

struct InterferenceResult {
    bool detected;
    InterferenceType type;
    InterferenceLevel level;
    // 0~100：面向后续链路自愈/DQN的干扰风险分数，不等同于分类置信度。
    double score;
    double averageSnr;
    double averageFer;
    double snrTrend;

    // AI分类器输出置信度（0~1）。规则回退时为0。
    double confidence;
    bool usedAi;
    bool usedRuleFallback;
    bool modelLoaded;

    InterferenceResult()
        : detected(false),
          type(INTERFERENCE_NONE),
          level(INTERFERENCE_LEVEL_NONE),
          score(0.0),
          averageSnr(20.0),
          averageFer(0.0),
          snrTrend(0.0),
          confidence(0.0),
          usedAi(false),
          usedRuleFallback(false),
          modelLoaded(false) {}
};

// 旧版规则检测器保留为安全兜底。它不再作为默认主检测器。
class RuleBasedInterferenceDetector {
public:
    RuleBasedInterferenceDetector();

    void Reset();

    InterferenceResult Detect(
        uint16_t nodeId,
        const NodeChannelHistory& history);

    InterferenceResult GetLastResult(uint16_t nodeId) const;

    void PrintStatistics() const;

    static const char* TypeName(InterferenceType type);
    static const char* LevelName(InterferenceLevel level);

private:
    static double Clamp(double value, double minValue, double maxValue);

    std::map<uint16_t, InterferenceResult> m_lastResults;
    uint64_t m_detectionCount;
    uint64_t m_interferenceCount;
    uint64_t m_narrowbandCount;
    uint64_t m_widebandCount;
    uint64_t m_pulseCount;
    uint64_t m_sweepCount;
    uint64_t m_unknownCount;
};

//==============================================================================
// 中心侧轻量AI干扰检测器：16-32-16-5 Tiny MLP
//==============================================================================
// 输入来自 NodeChannelHistory，不依赖外部深度学习框架。训练在 Python
// 离线完成，运行时 C++ 仅加载权重并执行前向推理。AI置信度不足、模型
// 文件缺失或禁用AI时，自动回退到上面的规则检测器。
class AiInterferenceDetector {
public:
    static constexpr std::size_t FEATURE_DIM = 16;
    static constexpr std::size_t HIDDEN1_DIM = 32;
    static constexpr std::size_t HIDDEN2_DIM = 16;
    static constexpr std::size_t CLASS_COUNT = 5;

    struct Config {
        bool enabled = true;
        bool allowRuleFallback = true;
        double confidenceThreshold = 0.65;
        std::string modelPath =
            "contrib/UTCProject/models/ai_interference_mlp.model";
    };

    AiInterferenceDetector();

    void Configure(const Config& config);
    void Reset();

    bool LoadModel(const std::string& path);
    bool IsModelLoaded() const;
    const Config& GetConfig() const;

    InterferenceResult Detect(
        uint16_t nodeId,
        const NodeChannelHistory& history);

    InterferenceResult GetLastResult(uint16_t nodeId) const;

    void PrintStatistics() const;

    static const char* TypeName(InterferenceType type);
    static const char* LevelName(InterferenceLevel level);

private:
    using Features = std::array<double, FEATURE_DIM>;
    using Probabilities = std::array<double, CLASS_COUNT>;

    struct Model {
        std::array<double, FEATURE_DIM> mean{};
        std::array<double, FEATURE_DIM> stddev{};
        std::array<double, HIDDEN1_DIM * FEATURE_DIM> w1{};
        std::array<double, HIDDEN1_DIM> b1{};
        std::array<double, HIDDEN2_DIM * HIDDEN1_DIM> w2{};
        std::array<double, HIDDEN2_DIM> b2{};
        std::array<double, CLASS_COUNT * HIDDEN2_DIM> w3{};
        std::array<double, CLASS_COUNT> b3{};
    };

    static double Clamp(double value, double minValue, double maxValue);
    static Features ExtractFeatures(const NodeChannelHistory& history);
    static double ComputeRiskScore(const NodeChannelHistory& history);
    Probabilities Forward(const Features& rawFeatures) const;
    InterferenceResult MakeAiResult(
        const NodeChannelHistory& history,
        const Probabilities& probabilities) const;
    InterferenceResult MakeFallbackResult(
        uint16_t nodeId,
        const NodeChannelHistory& history);
    void RegisterResult(uint16_t nodeId, const InterferenceResult& result);

    Config m_config;
    Model m_model;
    bool m_modelLoaded;
    std::string m_loadedModelPath;
    RuleBasedInterferenceDetector m_ruleFallback;
    std::map<uint16_t, InterferenceResult> m_lastResults;

    uint64_t m_detectionCount;
    uint64_t m_aiDecisionCount;
    uint64_t m_ruleFallbackCount;
    uint64_t m_lowConfidenceFallbackCount;
    uint64_t m_interferenceCount;
    uint64_t m_narrowbandCount;
    uint64_t m_widebandCount;
    uint64_t m_pulseCount;
    uint64_t m_sweepCount;
    uint64_t m_unknownCount;
    double m_confidenceSum;
};

} // namespace utc

#endif // AI_INTERFERENCE_DETECTOR_H
