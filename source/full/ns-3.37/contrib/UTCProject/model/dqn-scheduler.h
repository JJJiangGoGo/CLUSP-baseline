#ifndef DQN_SCHEDULER_H
#define DQN_SCHEDULER_H

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace utc {

//==============================================================================
// 中心侧轻量 DQN 资源调度器
//==============================================================================
// 该模块不依赖外部深度学习框架。中心使用一个 18-24-12 的全连接
// Q 网络，在现有规则调度结果上选择有限增量动作。所有动作必须通过
// SafetyContext 约束；不安全动作立即回退规则专家动作。
class DqnScheduler {
public:
    static constexpr std::size_t STATE_DIM = 18;
    static constexpr std::size_t HIDDEN_DIM = 24;
    static constexpr std::size_t ACTION_COUNT = 12;

    using State = std::array<double, STATE_DIM>;

    enum class Mode : uint8_t {
        RULE_ONLY = 0,
        EXPERT_COLLECT = 1,
        TRAIN = 2,
        INFERENCE = 3
    };

    enum class Action : uint8_t {
        KEEP_RULE = 0,
        ADD_ONE_SLOT = 1,
        ADD_TWO_SLOTS = 2,
        LOWER_MCS = 3,
        RAISE_POWER = 4,
        LOW_LOAD_CHANNEL = 5,
        SWITCH_SUB6 = 6,
        PREFER_MIMO = 7,
        PREFER_NOMA = 8,
        FORCE_OMA = 9,
        REQUEST_DSSS = 10,
        EMERGENCY_SERVICE = 11
    };

    struct Config {
        bool enabled = false;
        Mode mode = Mode::RULE_ONLY;
        uint32_t randomSeed = 20260805u;
        double epsilonStart = 0.08;
        double epsilonMinimum = 0.01;
        double epsilonDecay = 0.99995;
        double learningRate = 0.002;
        double discount = 0.95;
        uint32_t replayCapacity = 4096;
        uint32_t batchSize = 8;
        uint32_t trainEveryDecisions = 32;
        uint32_t targetSyncEverySteps = 200;
        uint32_t expertWarmupDecisions = 1200;
        double minimumQMargin = 0.03;
        bool loadModel = false;
        bool saveModel = true;
        std::string modelPath = "models/dqn_normal_seed12345.model";
    };

    struct SafetyContext {
        uint8_t taskType = 0;
        uint8_t currentBand = 0;
        uint8_t currentChannel = 0;
        uint8_t currentMcs = 0;
        uint8_t minimumMcs = 0;
        uint8_t currentPower = 0;
        uint8_t minimumPower = 0;
        uint8_t desiredSlots = 0;
        uint8_t minimumSlots = 0;
        uint8_t maximumSlots = 8;
        uint8_t predictionRisk = 0;
        bool latencyUrgent = false;
        bool criticalTask = false;
        bool surveillanceTask = false;
        bool predictiveMimoAllowed = true;
        bool predictiveNomaAllowed = true;
        bool dsssGloballyEnabled = false;
        bool bandSwitchAllowed = true;
        bool channelSwitchAllowed = true;
        double channelLoadFraction = 0.0;
    };

    struct Decision {
        bool valid = false;
        Action requested = Action::KEEP_RULE;
        Action executed = Action::KEEP_RULE;
        Action expert = Action::KEEP_RULE;
        bool explored = false;
        bool safetyFiltered = false;
        bool ruleFallback = false;
        bool usedNetwork = false;
        double selectedQ = 0.0;
        double qMargin = 0.0;
    };

    struct ValidationSnapshot {
        bool enabled = false;
        Mode mode = Mode::RULE_ONLY;
        double epsilon = 0.0;
        std::size_t replaySize = 0;
        uint64_t decisions = 0;
        uint64_t networkDecisions = 0;
        uint64_t ruleDecisions = 0;
        uint64_t explorationDecisions = 0;
        uint64_t exploitationDecisions = 0;
        uint64_t transitions = 0;
        uint64_t trainingSteps = 0;
        uint64_t expertTrainingSteps = 0;
        uint64_t modelLoadAttempts = 0;
        uint64_t modelLoadSuccess = 0;
        uint64_t modelSaveAttempts = 0;
        uint64_t modelSaveSuccess = 0;
        uint64_t safetyFiltered = 0;
        uint64_t ruleFallbacks = 0;
        uint64_t unsafeExecutedActions = 0;
        uint64_t inferenceMutationViolations = 0;
    };

    static void Configure(const Config& config);
    static void ResetRuntimeState();
    static bool IsEnabled();
    static Mode GetMode();
    static const char* ModeName(Mode mode);
    static const char* ActionName(Action action);
    static Mode ParseMode(const std::string& text);

    static State BuildState(uint8_t taskType,
                            double currentSnrDb,
                            double predictedSnrDb,
                            double snrSlopeDbPerSecond,
                            double ferPercent,
                            double interferenceScore,
                            uint32_t pendingPackets,
                            uint64_t oldestAgeUs,
                            uint8_t currentBand,
                            uint8_t currentChannel,
                            uint8_t currentMcs,
                            uint8_t currentPower,
                            uint8_t desiredSlots,
                            uint8_t predictionRisk,
                            uint32_t waitCounter,
                            double channelLoadFraction,
                            bool latencyUrgent,
                            bool criticalTask);

    static Action SelectExpertAction(const State& state,
                                     const SafetyContext& context);
    static Decision Decide(uint16_t nodeId,
                           const State& state,
                           const SafetyContext& context,
                           Action expertAction);
    static Action EnforceSafety(Action requested,
                                Action expert,
                                const SafetyContext& context,
                                bool* filtered = nullptr,
                                bool* fallback = nullptr);
    static std::size_t GetReplaySize();
    static uint64_t GetSafetyFilteredCount();
    static uint64_t GetTrainingStepCount();
    static ValidationSnapshot GetValidationSnapshot();

    // 由下一超帧状态生成代理奖励并完成上一条经验。
    static void ObserveNextState(uint16_t nodeId,
                                 const State& nextState,
                                 const SafetyContext& nextContext);
    static void FinalizeEpisode();

    // PHY 配对层读取中心最近一次动作偏好。
    static bool AllowMimo(uint16_t nodeId);
    static bool AllowNoma(uint16_t nodeId);
    static bool RequestDsss(uint16_t nodeId);
    static bool ForceEmergency(uint16_t nodeId);

    static bool SaveModel(const std::string& path = "");
    static bool LoadModel(const std::string& path = "");
    static void PrintStatistics();

private:
    struct Network {
        std::array<double, HIDDEN_DIM * STATE_DIM> w1{};
        std::array<double, HIDDEN_DIM> b1{};
        std::array<double, ACTION_COUNT * HIDDEN_DIM> w2{};
        std::array<double, ACTION_COUNT> b2{};
    };

    struct Transition {
        State state{};
        Action action = Action::KEEP_RULE;
        double reward = 0.0;
        State nextState{};
        bool terminal = false;
    };

    struct PendingTransition {
        bool valid = false;
        State state{};
        Action action = Action::KEEP_RULE;
        Action expert = Action::KEEP_RULE;
        SafetyContext context{};
    };

    struct NodePreference {
        Action action = Action::KEEP_RULE;
        bool allowMimo = true;
        bool allowNoma = true;
        bool requestDsss = false;
        bool emergency = false;
    };

    struct Statistics {
        uint64_t decisions = 0;
        uint64_t networkDecisions = 0;
        uint64_t ruleDecisions = 0;
        uint64_t explorationDecisions = 0;
        uint64_t exploitationDecisions = 0;
        uint64_t expertMatches = 0;
        uint64_t safetyFiltered = 0;
        uint64_t ruleFallbacks = 0;
        uint64_t unsafeExecutedActions = 0;
        uint64_t inferenceMutationViolations = 0;
        uint64_t criticalDecisions = 0;
        uint64_t criticalSafe = 0;
        uint64_t transitions = 0;
        uint64_t trainingSteps = 0;
        uint64_t expertTrainingSteps = 0;
        uint64_t targetSyncs = 0;
        uint64_t modelLoadAttempts = 0;
        uint64_t modelLoadSuccess = 0;
        uint64_t modelSaveAttempts = 0;
        uint64_t modelSaveSuccess = 0;
        uint64_t qSamples = 0;
        uint64_t inferenceCalls = 0;
        uint64_t inferenceTotalNs = 0;
        uint64_t inferenceMaximumNs = 0;
        double qSum = 0.0;
        double qMaximum = 0.0;
        double lossSum = 0.0;
        double lastLoss = 0.0;
        double cumulativeReward = 0.0;
        double rewardMinimum = 0.0;
        double rewardMaximum = 0.0;
        std::array<uint64_t, ACTION_COUNT> requestedActions{};
        std::array<uint64_t, ACTION_COUNT> executedActions{};
        std::array<uint64_t, ACTION_COUNT> filteredActions{};
    };

    static Config s_config;
    static Network s_online;
    static Network s_target;
    static std::deque<Transition> s_replay;
    static std::map<uint16_t, PendingTransition> s_pending;
    static std::map<uint16_t, NodePreference> s_preferences;
    static Statistics s_stats;
    static std::vector<uint64_t> s_inferenceLatenciesNs;
    static std::mt19937 s_rng;
    static double s_epsilon;
    static uint64_t s_trainDecisionCounter;

    static void InitializeNetwork(Network& network);
    static std::array<double, ACTION_COUNT> Forward(
        const Network& network,
        const State& state,
        std::array<double, HIDDEN_DIM>* hidden = nullptr);
    static Action ArgMax(const std::array<double, ACTION_COUNT>& qValues);
    static bool IsSafe(Action action, const SafetyContext& context);
    static Action FilterAction(Action requested,
                               Action expert,
                               const SafetyContext& context,
                               bool& filtered,
                               bool& fallback);
    static void UpdatePreference(uint16_t nodeId,
                                 Action action,
                                 const SafetyContext& context);
    static double CalculateReward(const State& previous,
                                  Action action,
                                  Action expert,
                                  const State& next,
                                  const SafetyContext& nextContext);
    static void StoreTransition(const Transition& transition);
    static void TrainFromReplay();
    static double TrainTransition(const Transition& transition);
    static double TrainExpert(const State& state, Action expertAction);
    static void SyncTarget();
    static double Clamp(double value, double low, double high);
    static double Normalize(double value, double low, double high);
    static double Uniform01();
    static uint32_t RandomIndex(uint32_t upperExclusive);
};

} // namespace utc

#endif // DQN_SCHEDULER_H
