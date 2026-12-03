#include "dqn-scheduler.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>

namespace utc {

DqnScheduler::Config DqnScheduler::s_config{};
DqnScheduler::Network DqnScheduler::s_online{};
DqnScheduler::Network DqnScheduler::s_target{};
std::deque<DqnScheduler::Transition> DqnScheduler::s_replay{};
std::map<uint16_t, DqnScheduler::PendingTransition> DqnScheduler::s_pending{};
std::map<uint16_t, DqnScheduler::NodePreference> DqnScheduler::s_preferences{};
DqnScheduler::Statistics DqnScheduler::s_stats{};
std::vector<uint64_t> DqnScheduler::s_inferenceLatenciesNs{};
std::mt19937 DqnScheduler::s_rng{20260805u};
double DqnScheduler::s_epsilon = 0.0;
uint64_t DqnScheduler::s_trainDecisionCounter = 0;

namespace {
constexpr double kWeightInitializationScale = 0.08;
constexpr double kGradientClip = 2.0;
constexpr uint32_t kModelVersion = 20;

std::string Lowercase(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return text;
}
} // namespace

void DqnScheduler::Configure(const Config& config)
{
    s_config = config;
    s_config.epsilonStart = Clamp(s_config.epsilonStart, 0.0, 1.0);
    s_config.epsilonMinimum = Clamp(s_config.epsilonMinimum, 0.0, 1.0);
    s_config.epsilonDecay = Clamp(s_config.epsilonDecay, 0.90, 1.0);
    s_config.learningRate = Clamp(s_config.learningRate, 1e-5, 0.1);
    s_config.discount = Clamp(s_config.discount, 0.0, 0.9999);
    s_config.replayCapacity = std::max<uint32_t>(128, s_config.replayCapacity);
    s_config.batchSize = std::max<uint32_t>(1, s_config.batchSize);
    s_config.trainEveryDecisions = std::max<uint32_t>(1,
                                                       s_config.trainEveryDecisions);
    s_config.targetSyncEverySteps = std::max<uint32_t>(1,
                                                       s_config.targetSyncEverySteps);
    if (s_config.mode == Mode::INFERENCE) {
        // Formal acceptance: fixed-model inference is strictly frozen.
        s_config.epsilonStart = 0.0;
        s_config.epsilonMinimum = 0.0;
        s_config.minimumQMargin = 0.0;
        s_config.saveModel = false;
    }
    s_rng.seed(s_config.randomSeed);
    s_epsilon = s_config.epsilonStart;
    InitializeNetwork(s_online);
    s_target = s_online;
    ResetRuntimeState();
    if (s_config.enabled && s_config.loadModel) {
        ++s_stats.modelLoadAttempts;
        if (LoadModel(s_config.modelPath)) {
            ++s_stats.modelLoadSuccess;
        }
    }
}

void DqnScheduler::ResetRuntimeState()
{
    s_replay.clear();
    s_pending.clear();
    s_preferences.clear();
    s_inferenceLatenciesNs.clear();
    s_stats = Statistics{};
    s_epsilon = s_config.epsilonStart;
    s_trainDecisionCounter = 0;
}

bool DqnScheduler::IsEnabled()
{
    return s_config.enabled && s_config.mode != Mode::RULE_ONLY;
}

DqnScheduler::Mode DqnScheduler::GetMode()
{
    return s_config.mode;
}

const char* DqnScheduler::ModeName(Mode mode)
{
    switch (mode) {
        case Mode::RULE_ONLY: return "rule";
        case Mode::EXPERT_COLLECT: return "expert";
        case Mode::TRAIN: return "train";
        case Mode::INFERENCE: return "inference";
        default: return "unknown";
    }
}

const char* DqnScheduler::ActionName(Action action)
{
    switch (action) {
        case Action::KEEP_RULE: return "保持规则";
        case Action::ADD_ONE_SLOT: return "增加1时隙";
        case Action::ADD_TWO_SLOTS: return "增加2时隙";
        case Action::LOWER_MCS: return "降低MCS";
        case Action::RAISE_POWER: return "提高功率";
        case Action::LOW_LOAD_CHANNEL: return "切低负载信道";
        case Action::SWITCH_SUB6: return "切Sub-6";
        case Action::PREFER_MIMO: return "优先MIMO";
        case Action::PREFER_NOMA: return "优先NOMA";
        case Action::FORCE_OMA: return "强制OMA";
        case Action::REQUEST_DSSS: return "请求DSSS";
        case Action::EMERGENCY_SERVICE: return "时延紧急服务";
        default: return "未知动作";
    }
}

DqnScheduler::Mode DqnScheduler::ParseMode(const std::string& text)
{
    const std::string value = Lowercase(text);
    if (value == "expert" || value == "collect") {
        return Mode::EXPERT_COLLECT;
    }
    if (value == "train" || value == "training") {
        return Mode::TRAIN;
    }
    if (value == "inference" || value == "infer") {
        return Mode::INFERENCE;
    }
    return Mode::RULE_ONLY;
}

DqnScheduler::State DqnScheduler::BuildState(
    uint8_t taskType,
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
    bool criticalTask)
{
    State state{};
    state[0] = Normalize(taskType, 0.0, 3.0);
    state[1] = Normalize(currentSnrDb, -5.0, 35.0);
    state[2] = Normalize(predictedSnrDb, -5.0, 35.0);
    state[3] = Normalize(snrSlopeDbPerSecond, -30.0, 30.0);
    state[4] = Normalize(ferPercent, 0.0, 30.0);
    state[5] = Normalize(interferenceScore, 0.0, 100.0);
    state[6] = Normalize(static_cast<double>(pendingPackets), 0.0, 128.0);
    state[7] = Normalize(static_cast<double>(oldestAgeUs), 0.0, 100000.0);
    state[8] = Normalize(currentBand, 0.0, 2.0);
    state[9] = Normalize(currentChannel, 0.0, 7.0);
    state[10] = Normalize(currentMcs, 0.0, 3.0);
    state[11] = Normalize(currentPower, 0.0, 3.0);
    state[12] = Normalize(desiredSlots, 0.0, 8.0);
    state[13] = Normalize(predictionRisk, 0.0, 3.0);
    state[14] = Normalize(static_cast<double>(waitCounter), 0.0, 20.0);
    state[15] = Clamp(channelLoadFraction, 0.0, 1.0);
    state[16] = latencyUrgent ? 1.0 : 0.0;
    state[17] = criticalTask ? 1.0 : 0.0;
    return state;
}

DqnScheduler::Action DqnScheduler::SelectExpertAction(
    const State& state,
    const SafetyContext& context)
{
    if (context.latencyUrgent) {
        return Action::EMERGENCY_SERVICE;
    }
    if (context.predictionRisk >= 3) {
        if (context.currentBand != 0 && context.bandSwitchAllowed) {
            return Action::SWITCH_SUB6;
        }
        if (context.currentPower < 3) {
            return Action::RAISE_POWER;
        }
        if (context.currentMcs > context.minimumMcs) {
            return Action::LOWER_MCS;
        }
        return Action::ADD_TWO_SLOTS;
    }
    if (context.predictionRisk >= 2) {
        if (context.currentPower < std::max<uint8_t>(context.minimumPower, 2)) {
            return Action::RAISE_POWER;
        }
        if (context.currentMcs > context.minimumMcs) {
            return Action::LOWER_MCS;
        }
        return Action::ADD_TWO_SLOTS;
    }
    if (state[7] >= 0.60 || state[6] >= 0.35) {
        return Action::ADD_TWO_SLOTS;
    }
    if (state[1] < 0.30 && context.currentPower < 3) {
        return Action::RAISE_POWER;
    }
    if (state[4] > 0.30 && context.currentMcs > context.minimumMcs) {
        return Action::LOWER_MCS;
    }
    if (context.channelLoadFraction > 1.25 &&
        context.channelSwitchAllowed) {
        return Action::LOW_LOAD_CHANNEL;
    }
    return Action::KEEP_RULE;
}

DqnScheduler::Decision DqnScheduler::Decide(
    uint16_t nodeId,
    const State& state,
    const SafetyContext& context,
    Action expertAction)
{
    Decision decision;
    decision.valid = true;
    decision.expert = expertAction;

    if (!s_config.enabled || s_config.mode == Mode::RULE_ONLY) {
        decision.requested = Action::KEEP_RULE;
        decision.executed = Action::KEEP_RULE;
        ++s_stats.decisions;
        ++s_stats.ruleDecisions;
        ++s_stats.requestedActions[static_cast<std::size_t>(
            Action::KEEP_RULE)];
        ++s_stats.executedActions[static_cast<std::size_t>(
            Action::KEEP_RULE)];
        if (expertAction == Action::KEEP_RULE) {
            ++s_stats.expertMatches;
        }
        if (context.criticalTask || context.surveillanceTask) {
            ++s_stats.criticalDecisions;
            ++s_stats.criticalSafe;
        }
        NodePreference neutral;
        neutral.allowMimo = context.predictiveMimoAllowed;
        neutral.allowNoma = context.predictiveNomaAllowed;
        neutral.emergency = context.latencyUrgent;
        s_preferences[nodeId] = neutral;
        return decision;
    }

    // Only training mode is allowed to create or complete replay transitions.
    // Inference must remain bitwise model-frozen and replay-frozen.
    const std::size_t replayBeforeDecision = s_replay.size();
    const uint64_t trainingBeforeDecision = s_stats.trainingSteps;
    const uint64_t expertTrainingBeforeDecision = s_stats.expertTrainingSteps;
    const uint64_t transitionsBeforeDecision = s_stats.transitions;
    if (s_config.mode == Mode::TRAIN) {
        ObserveNextState(nodeId, state, context);
    }

    Action requested = expertAction;
    bool useNetwork = false;
    bool explored = false;
    std::array<double, ACTION_COUNT> qValues{};

    if (s_config.mode == Mode::EXPERT_COLLECT) {
        requested = expertAction;
        const double loss = TrainExpert(state, expertAction);
        s_stats.lastLoss = loss;
        s_stats.lossSum += loss;
        ++s_stats.expertTrainingSteps;
    }
    else {
        const auto inferenceStart = std::chrono::steady_clock::now();
        qValues = Forward(s_online, state);
        const auto inferenceEnd = std::chrono::steady_clock::now();
        const uint64_t inferenceNs = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                inferenceEnd - inferenceStart).count());
        ++s_stats.inferenceCalls;
        s_stats.inferenceTotalNs += inferenceNs;
        s_stats.inferenceMaximumNs = std::max(
            s_stats.inferenceMaximumNs, inferenceNs);
        s_inferenceLatenciesNs.push_back(inferenceNs);
        const Action greedy = ArgMax(qValues);
        const std::size_t greedyIndex = static_cast<std::size_t>(greedy);
        double secondBest = -std::numeric_limits<double>::infinity();
        for (std::size_t index = 0; index < qValues.size(); ++index) {
            if (index != greedyIndex) {
                secondBest = std::max(secondBest, qValues[index]);
            }
        }
        decision.selectedQ = qValues[greedyIndex];
        decision.qMargin = qValues[greedyIndex] - secondBest;
        useNetwork = true;

        if (s_config.mode == Mode::TRAIN &&
            s_stats.decisions < s_config.expertWarmupDecisions) {
            requested = expertAction;
            useNetwork = false;
            const double loss = TrainExpert(state, expertAction);
            s_stats.lastLoss = loss;
            s_stats.lossSum += loss;
            ++s_stats.expertTrainingSteps;
        }
        else if (s_config.mode == Mode::TRAIN && Uniform01() < s_epsilon) {
            requested = static_cast<Action>(RandomIndex(ACTION_COUNT));
            explored = true;
        }
        else if (decision.qMargin < s_config.minimumQMargin) {
            requested = expertAction;
            useNetwork = false;
        }
        else {
            requested = greedy;
        }
    }

    bool filtered = false;
    bool fallback = false;
    const Action executed = FilterAction(
        requested, expertAction, context, filtered, fallback);

    decision.requested = requested;
    decision.executed = executed;
    decision.explored = explored;
    decision.safetyFiltered = filtered;
    decision.ruleFallback = fallback;
    decision.usedNetwork = useNetwork;

    ++s_stats.decisions;
    ++s_stats.requestedActions[static_cast<std::size_t>(requested)];
    ++s_stats.executedActions[static_cast<std::size_t>(executed)];
    if (executed == expertAction) {
        ++s_stats.expertMatches;
    }
    if (filtered) {
        ++s_stats.safetyFiltered;
        ++s_stats.filteredActions[static_cast<std::size_t>(requested)];
    }
    if (fallback) {
        ++s_stats.ruleFallbacks;
    }
    if (!IsSafe(executed, context)) {
        ++s_stats.unsafeExecutedActions;
    }
    if (useNetwork) {
        ++s_stats.networkDecisions;
    }
    else {
        ++s_stats.ruleDecisions;
    }
    if (explored) {
        ++s_stats.explorationDecisions;
    }
    else if (useNetwork) {
        ++s_stats.exploitationDecisions;
    }
    if (context.criticalTask || context.surveillanceTask) {
        ++s_stats.criticalDecisions;
        if (!filtered || IsSafe(executed, context)) {
            ++s_stats.criticalSafe;
        }
    }
    if (useNetwork) {
        ++s_stats.qSamples;
        s_stats.qSum += decision.selectedQ;
        s_stats.qMaximum = std::max(s_stats.qMaximum, decision.selectedQ);
    }

    UpdatePreference(nodeId, executed, context);
    if (s_config.mode == Mode::TRAIN) {
        PendingTransition pending;
        pending.valid = true;
        pending.state = state;
        pending.action = executed;
        pending.expert = expertAction;
        pending.context = context;
        s_pending[nodeId] = pending;
    }

    if (s_config.mode == Mode::TRAIN) {
        s_epsilon = std::max(s_config.epsilonMinimum,
                             s_epsilon * s_config.epsilonDecay);
        ++s_trainDecisionCounter;
        if (s_trainDecisionCounter % s_config.trainEveryDecisions == 0) {
            TrainFromReplay();
        }
    }
    if (s_config.mode == Mode::INFERENCE &&
        (s_replay.size() != replayBeforeDecision ||
         s_stats.trainingSteps != trainingBeforeDecision ||
         s_stats.expertTrainingSteps != expertTrainingBeforeDecision ||
         s_stats.transitions != transitionsBeforeDecision)) {
        ++s_stats.inferenceMutationViolations;
    }
    return decision;
}

DqnScheduler::Action DqnScheduler::EnforceSafety(
    Action requested,
    Action expert,
    const SafetyContext& context,
    bool* filtered,
    bool* fallback)
{
    bool localFiltered = false;
    bool localFallback = false;
    const Action result = FilterAction(
        requested, expert, context, localFiltered, localFallback);
    if (filtered != nullptr) {
        *filtered = localFiltered;
    }
    if (fallback != nullptr) {
        *fallback = localFallback;
    }
    return result;
}

std::size_t DqnScheduler::GetReplaySize()
{
    return s_replay.size();
}

uint64_t DqnScheduler::GetSafetyFilteredCount()
{
    return s_stats.safetyFiltered;
}

uint64_t DqnScheduler::GetTrainingStepCount()
{
    return s_stats.trainingSteps;
}

DqnScheduler::ValidationSnapshot DqnScheduler::GetValidationSnapshot()
{
    ValidationSnapshot snapshot;
    snapshot.enabled = s_config.enabled;
    snapshot.mode = s_config.mode;
    snapshot.epsilon = s_epsilon;
    snapshot.replaySize = s_replay.size();
    snapshot.decisions = s_stats.decisions;
    snapshot.networkDecisions = s_stats.networkDecisions;
    snapshot.ruleDecisions = s_stats.ruleDecisions;
    snapshot.explorationDecisions = s_stats.explorationDecisions;
    snapshot.exploitationDecisions = s_stats.exploitationDecisions;
    snapshot.transitions = s_stats.transitions;
    snapshot.trainingSteps = s_stats.trainingSteps;
    snapshot.expertTrainingSteps = s_stats.expertTrainingSteps;
    snapshot.modelLoadAttempts = s_stats.modelLoadAttempts;
    snapshot.modelLoadSuccess = s_stats.modelLoadSuccess;
    snapshot.modelSaveAttempts = s_stats.modelSaveAttempts;
    snapshot.modelSaveSuccess = s_stats.modelSaveSuccess;
    snapshot.safetyFiltered = s_stats.safetyFiltered;
    snapshot.ruleFallbacks = s_stats.ruleFallbacks;
    snapshot.unsafeExecutedActions = s_stats.unsafeExecutedActions;
    snapshot.inferenceMutationViolations = s_stats.inferenceMutationViolations;
    return snapshot;
}

void DqnScheduler::ObserveNextState(
    uint16_t nodeId,
    const State& nextState,
    const SafetyContext& nextContext)
{
    auto it = s_pending.find(nodeId);
    if (it == s_pending.end() || !it->second.valid) {
        return;
    }
    const PendingTransition previous = it->second;
    const double reward = CalculateReward(previous.state,
                                          previous.action,
                                          previous.expert,
                                          nextState,
                                          nextContext);
    Transition transition;
    transition.state = previous.state;
    transition.action = previous.action;
    transition.reward = reward;
    transition.nextState = nextState;
    transition.terminal = false;
    StoreTransition(transition);
    it->second.valid = false;

    s_stats.cumulativeReward += reward;
    if (s_stats.transitions == 1) {
        s_stats.rewardMinimum = reward;
        s_stats.rewardMaximum = reward;
    }
    else {
        s_stats.rewardMinimum = std::min(s_stats.rewardMinimum, reward);
        s_stats.rewardMaximum = std::max(s_stats.rewardMaximum, reward);
    }
}

void DqnScheduler::FinalizeEpisode()
{
    if (s_config.mode == Mode::TRAIN) {
        for (auto& entry : s_pending) {
            if (!entry.second.valid) {
                continue;
            }
            Transition transition;
            transition.state = entry.second.state;
            transition.action = entry.second.action;
            transition.reward = 0.0;
            transition.nextState = entry.second.state;
            transition.terminal = true;
            StoreTransition(transition);
            entry.second.valid = false;
        }
    }
    if (s_config.enabled && s_config.saveModel &&
        (s_config.mode == Mode::TRAIN ||
         s_config.mode == Mode::EXPERT_COLLECT)) {
        ++s_stats.modelSaveAttempts;
        if (SaveModel(s_config.modelPath)) {
            ++s_stats.modelSaveSuccess;
        }
    }
}

bool DqnScheduler::AllowMimo(uint16_t nodeId)
{
    auto it = s_preferences.find(nodeId);
    return it == s_preferences.end() ? true : it->second.allowMimo;
}

bool DqnScheduler::AllowNoma(uint16_t nodeId)
{
    auto it = s_preferences.find(nodeId);
    return it == s_preferences.end() ? true : it->second.allowNoma;
}

bool DqnScheduler::RequestDsss(uint16_t nodeId)
{
    auto it = s_preferences.find(nodeId);
    return it != s_preferences.end() && it->second.requestDsss;
}

bool DqnScheduler::ForceEmergency(uint16_t nodeId)
{
    auto it = s_preferences.find(nodeId);
    return it != s_preferences.end() && it->second.emergency;
}

bool DqnScheduler::SaveModel(const std::string& path)
{
    const std::string actualPath = path.empty() ? s_config.modelPath : path;
    std::error_code directoryError;
    const std::filesystem::path modelPath(actualPath);
    if (modelPath.has_parent_path()) {
        std::filesystem::create_directories(
            modelPath.parent_path(), directoryError);
        if (directoryError) {
            return false;
        }
    }
    std::ofstream output(actualPath, std::ios::trunc);
    if (!output) {
        return false;
    }
    output << "UTC_DQN_MODEL " << kModelVersion << ' '
           << STATE_DIM << ' ' << HIDDEN_DIM << ' ' << ACTION_COUNT << '\n';
    output << std::setprecision(17);
    auto writeArray = [&](const auto& values) {
        for (double value : values) {
            output << value << '\n';
        }
    };
    writeArray(s_online.w1);
    writeArray(s_online.b1);
    writeArray(s_online.w2);
    writeArray(s_online.b2);
    return static_cast<bool>(output);
}

bool DqnScheduler::LoadModel(const std::string& path)
{
    const std::string actualPath = path.empty() ? s_config.modelPath : path;
    std::ifstream input(actualPath);
    if (!input) {
        return false;
    }
    std::string magic;
    uint32_t version = 0;
    std::size_t stateDim = 0;
    std::size_t hiddenDim = 0;
    std::size_t actionCount = 0;
    input >> magic >> version >> stateDim >> hiddenDim >> actionCount;
    if (!input || magic != "UTC_DQN_MODEL" || version != kModelVersion ||
        stateDim != STATE_DIM || hiddenDim != HIDDEN_DIM ||
        actionCount != ACTION_COUNT) {
        return false;
    }
    auto readArray = [&](auto& values) {
        for (double& value : values) {
            input >> value;
            if (!input || !std::isfinite(value)) {
                return false;
            }
        }
        return true;
    };
    Network loaded;
    if (!readArray(loaded.w1) || !readArray(loaded.b1) ||
        !readArray(loaded.w2) || !readArray(loaded.b2)) {
        return false;
    }
    s_online = loaded;
    s_target = loaded;
    return true;
}

void DqnScheduler::PrintStatistics()
{
    const double expertMatchRate = s_stats.decisions > 0
        ? 100.0 * static_cast<double>(s_stats.expertMatches) /
              static_cast<double>(s_stats.decisions)
        : 0.0;
    const double criticalSafeRate = s_stats.criticalDecisions > 0
        ? 100.0 * static_cast<double>(s_stats.criticalSafe) /
              static_cast<double>(s_stats.criticalDecisions)
        : 0.0;
    const double averageReward = s_stats.transitions > 0
        ? s_stats.cumulativeReward / static_cast<double>(s_stats.transitions)
        : 0.0;
    const double averageLoss =
        (s_stats.trainingSteps + s_stats.expertTrainingSteps) > 0
        ? s_stats.lossSum /
              static_cast<double>(s_stats.trainingSteps +
                                  s_stats.expertTrainingSteps)
        : 0.0;
    const double averageQ = s_stats.qSamples > 0
        ? s_stats.qSum / static_cast<double>(s_stats.qSamples)
        : 0.0;
    const double averageInferenceUs = s_stats.inferenceCalls > 0
        ? static_cast<double>(s_stats.inferenceTotalNs) /
              static_cast<double>(s_stats.inferenceCalls) / 1000.0
        : 0.0;
    const double maximumInferenceUs =
        static_cast<double>(s_stats.inferenceMaximumNs) / 1000.0;
    double p95InferenceUs = 0.0;
    double p99InferenceUs = 0.0;
    if (!s_inferenceLatenciesNs.empty()) {
        std::vector<uint64_t> sorted = s_inferenceLatenciesNs;
        std::sort(sorted.begin(), sorted.end());
        const auto percentileUs = [&sorted](double percentile) {
            const double scaled = percentile *
                static_cast<double>(sorted.size() - 1);
            const std::size_t lower = static_cast<std::size_t>(std::floor(scaled));
            const std::size_t upper = static_cast<std::size_t>(std::ceil(scaled));
            const double fraction = scaled - static_cast<double>(lower);
            const double valueNs =
                static_cast<double>(sorted[lower]) * (1.0 - fraction) +
                static_cast<double>(sorted[upper]) * fraction;
            return valueNs / 1000.0;
        };
        p95InferenceUs = percentileUs(0.95);
        p99InferenceUs = percentileUs(0.99);
    }

    std::printf("\n==================== 轻量DQN中心调度统计 ====================\n");
    std::printf("状态: %s，模式=%s，网络=%zux%zux%zu，epsilon=%.5f\n",
        s_config.enabled ? "启用" : "禁用",
        ModeName(s_config.mode),
        STATE_DIM, HIDDEN_DIM, ACTION_COUNT,
        s_epsilon);
    std::printf("决策/网络/规则: %llu/%llu/%llu，探索/利用=%llu/%llu\n",
        static_cast<unsigned long long>(s_stats.decisions),
        static_cast<unsigned long long>(s_stats.networkDecisions),
        static_cast<unsigned long long>(s_stats.ruleDecisions),
        static_cast<unsigned long long>(s_stats.explorationDecisions),
        static_cast<unsigned long long>(s_stats.exploitationDecisions));
    std::printf("与规则专家一致: %llu/%llu (%.2f%%)，安全过滤/规则回退=%llu/%llu\n",
        static_cast<unsigned long long>(s_stats.expertMatches),
        static_cast<unsigned long long>(s_stats.decisions),
        expertMatchRate,
        static_cast<unsigned long long>(s_stats.safetyFiltered),
        static_cast<unsigned long long>(s_stats.ruleFallbacks));
    std::printf("关键任务安全决策: %llu/%llu (%.2f%%)\n",
        static_cast<unsigned long long>(s_stats.criticalSafe),
        static_cast<unsigned long long>(s_stats.criticalDecisions),
        criticalSafeRate);
    std::printf("不安全动作实际执行/推理状态变更违规: %llu/%llu\n",
        static_cast<unsigned long long>(s_stats.unsafeExecutedActions),
        static_cast<unsigned long long>(s_stats.inferenceMutationViolations));
    std::printf("经验池/累计经验: %zu/%llu，训练/专家预训练/目标同步=%llu/%llu/%llu\n",
        s_replay.size(),
        static_cast<unsigned long long>(s_stats.transitions),
        static_cast<unsigned long long>(s_stats.trainingSteps),
        static_cast<unsigned long long>(s_stats.expertTrainingSteps),
        static_cast<unsigned long long>(s_stats.targetSyncs));
    std::printf("奖励 平均/最小/最大/累计=%.5f/%.5f/%.5f/%.5f\n",
        averageReward,
        s_stats.rewardMinimum,
        s_stats.rewardMaximum,
        s_stats.cumulativeReward);
    std::printf("训练损失 平均/最近=%.8f/%.8f，Q值 平均/最大=%.5f/%.5f\n",
        averageLoss,
        s_stats.lastLoss,
        averageQ,
        s_stats.qMaximum);
    std::printf("中心单次DQN推理耗时 平均/P95/P99/最大=%.3f/%.3f/%.3f/%.3f us，最大值低于10ms超帧=%s\n",
        averageInferenceUs,
        p95InferenceUs,
        p99InferenceUs,
        maximumInferenceUs,
        maximumInferenceUs < 10000.0 ? "是" : "否");
    std::printf("模型加载 成功/尝试=%llu/%llu，保存 成功/尝试=%llu/%llu，路径=%s\n",
        static_cast<unsigned long long>(s_stats.modelLoadSuccess),
        static_cast<unsigned long long>(s_stats.modelLoadAttempts),
        static_cast<unsigned long long>(s_stats.modelSaveSuccess),
        static_cast<unsigned long long>(s_stats.modelSaveAttempts),
        s_config.modelPath.c_str());
    std::printf("动作 请求/执行/过滤:\n");
    for (std::size_t index = 0; index < ACTION_COUNT; ++index) {
        const Action action = static_cast<Action>(index);
        std::printf("  A%zu %-14s %llu/%llu/%llu\n",
            index,
            ActionName(action),
            static_cast<unsigned long long>(s_stats.requestedActions[index]),
            static_cast<unsigned long long>(s_stats.executedActions[index]),
            static_cast<unsigned long long>(s_stats.filteredActions[index]));
    }
    std::printf("说明: DQN仅在中心对规则结果做有限增量调整；所有动作经硬约束过滤，不安全时回退规则调度。\n");
    std::printf("================================================================\n");
}

void DqnScheduler::InitializeNetwork(Network& network)
{
    std::uniform_real_distribution<double> distribution(
        -kWeightInitializationScale, kWeightInitializationScale);
    for (double& value : network.w1) value = distribution(s_rng);
    for (double& value : network.b1) value = 0.0;
    for (double& value : network.w2) value = distribution(s_rng);
    for (double& value : network.b2) value = 0.0;
}

std::array<double, DqnScheduler::ACTION_COUNT> DqnScheduler::Forward(
    const Network& network,
    const State& state,
    std::array<double, HIDDEN_DIM>* hidden)
{
    std::array<double, HIDDEN_DIM> localHidden{};
    for (std::size_t row = 0; row < HIDDEN_DIM; ++row) {
        double sum = network.b1[row];
        for (std::size_t column = 0; column < STATE_DIM; ++column) {
            sum += network.w1[row * STATE_DIM + column] * state[column];
        }
        localHidden[row] = std::max(0.0, sum);
    }
    std::array<double, ACTION_COUNT> output{};
    for (std::size_t row = 0; row < ACTION_COUNT; ++row) {
        double sum = network.b2[row];
        for (std::size_t column = 0; column < HIDDEN_DIM; ++column) {
            sum += network.w2[row * HIDDEN_DIM + column] * localHidden[column];
        }
        output[row] = sum;
    }
    if (hidden != nullptr) {
        *hidden = localHidden;
    }
    return output;
}

DqnScheduler::Action DqnScheduler::ArgMax(
    const std::array<double, ACTION_COUNT>& qValues)
{
    std::size_t best = 0;
    for (std::size_t index = 1; index < qValues.size(); ++index) {
        if (qValues[index] > qValues[best]) {
            best = index;
        }
    }
    return static_cast<Action>(best);
}

bool DqnScheduler::IsSafe(Action action, const SafetyContext& context)
{
    switch (action) {
        case Action::KEEP_RULE:
            return true;
        case Action::ADD_ONE_SLOT:
        case Action::ADD_TWO_SLOTS:
            return context.desiredSlots < context.maximumSlots;
        case Action::LOWER_MCS:
            return context.currentMcs > context.minimumMcs;
        case Action::RAISE_POWER:
            return context.currentPower < 3;
        case Action::LOW_LOAD_CHANNEL:
            return context.channelSwitchAllowed &&
                   context.channelLoadFraction > 1.25 &&
                   !context.latencyUrgent;
        case Action::SWITCH_SUB6:
            return context.bandSwitchAllowed && context.currentBand != 0 &&
                   context.predictionRisk >= 2;
        case Action::PREFER_MIMO:
            return context.predictiveMimoAllowed &&
                   context.predictionRisk < 2 &&
                   !context.latencyUrgent &&
                   !context.dsssGloballyEnabled;
        case Action::PREFER_NOMA:
            return context.predictiveNomaAllowed &&
                   context.predictionRisk < 3 &&
                   !context.latencyUrgent &&
                   !context.dsssGloballyEnabled;
        case Action::FORCE_OMA:
            return true;
        case Action::REQUEST_DSSS:
            return context.dsssGloballyEnabled;
        case Action::EMERGENCY_SERVICE:
            return context.latencyUrgent;
        default:
            return false;
    }
}

DqnScheduler::Action DqnScheduler::FilterAction(
    Action requested,
    Action expert,
    const SafetyContext& context,
    bool& filtered,
    bool& fallback)
{
    filtered = false;
    fallback = false;
    if (IsSafe(requested, context)) {
        return requested;
    }
    filtered = true;
    fallback = true;
    if (IsSafe(expert, context)) {
        return expert;
    }
    return Action::KEEP_RULE;
}

void DqnScheduler::UpdatePreference(
    uint16_t nodeId,
    Action action,
    const SafetyContext& context)
{
    NodePreference preference;
    preference.action = action;
    preference.allowMimo = context.predictiveMimoAllowed;
    preference.allowNoma = context.predictiveNomaAllowed;
    preference.requestDsss = false;
    preference.emergency = context.latencyUrgent;
    switch (action) {
        case Action::PREFER_MIMO:
            preference.allowMimo = true;
            preference.allowNoma = false;
            break;
        case Action::PREFER_NOMA:
            preference.allowMimo = false;
            preference.allowNoma = true;
            break;
        case Action::FORCE_OMA:
            preference.allowMimo = false;
            preference.allowNoma = false;
            break;
        case Action::REQUEST_DSSS:
            preference.allowMimo = false;
            preference.allowNoma = false;
            preference.requestDsss = true;
            break;
        case Action::EMERGENCY_SERVICE:
            preference.allowMimo = false;
            preference.allowNoma = false;
            preference.emergency = true;
            break;
        default:
            break;
    }
    s_preferences[nodeId] = preference;
}

double DqnScheduler::CalculateReward(
    const State& previous,
    Action action,
    Action expert,
    const State& next,
    const SafetyContext& nextContext)
{
    const double queueImprovement = (previous[6] - next[6]) * 1.5;
    const double ageImprovement = (previous[7] - next[7]) * 2.5;
    const double snrImprovement = (next[1] - previous[1]) * 0.8;
    const double ferImprovement = (previous[4] - next[4]) * 0.8;
    const double delayPenalty = next[7] * 1.8;
    const double riskPenalty = next[13] * 0.7;
    const double powerPenalty = next[11] * 0.08;
    const double switchingPenalty =
        (action == Action::LOW_LOAD_CHANNEL || action == Action::SWITCH_SUB6)
        ? 0.08 : 0.0;
    const double expertBonus = action == expert ? 0.12 : 0.0;
    double criticalBonus = 0.0;
    if (nextContext.criticalTask || nextContext.surveillanceTask) {
        criticalBonus = next[7] < 0.80 ? 0.35 : -2.0;
    }
    const double deadlinePenalty = next[7] >= 1.0 ? 5.0 : 0.0;
    return Clamp(0.2 + queueImprovement + ageImprovement + snrImprovement +
                 ferImprovement + expertBonus + criticalBonus - delayPenalty -
                 riskPenalty - powerPenalty - switchingPenalty - deadlinePenalty,
                 -8.0, 4.0);
}

void DqnScheduler::StoreTransition(const Transition& transition)
{
    if (s_replay.size() >= s_config.replayCapacity) {
        s_replay.pop_front();
    }
    s_replay.push_back(transition);
    ++s_stats.transitions;
}

void DqnScheduler::TrainFromReplay()
{
    if (s_replay.empty() || s_config.mode != Mode::TRAIN) {
        return;
    }
    const uint32_t batch = std::min<uint32_t>(
        s_config.batchSize, static_cast<uint32_t>(s_replay.size()));
    double loss = 0.0;
    for (uint32_t sample = 0; sample < batch; ++sample) {
        loss += TrainTransition(s_replay[RandomIndex(
            static_cast<uint32_t>(s_replay.size()))]);
    }
    loss /= static_cast<double>(batch);
    s_stats.lastLoss = loss;
    s_stats.lossSum += loss;
    ++s_stats.trainingSteps;
    if (s_stats.trainingSteps % s_config.targetSyncEverySteps == 0) {
        SyncTarget();
    }
}

double DqnScheduler::TrainTransition(const Transition& transition)
{
    std::array<double, HIDDEN_DIM> hidden{};
    const auto qValues = Forward(s_online, transition.state, &hidden);
    const auto nextQ = Forward(s_target, transition.nextState);
    const double maxNext = *std::max_element(nextQ.begin(), nextQ.end());
    const std::size_t actionIndex = static_cast<std::size_t>(transition.action);
    const double target = transition.reward +
        (transition.terminal ? 0.0 : s_config.discount * maxNext);
    const double error = Clamp(qValues[actionIndex] - target,
                               -kGradientClip, kGradientClip);

    std::array<double, HIDDEN_DIM> hiddenGradient{};
    for (std::size_t column = 0; column < HIDDEN_DIM; ++column) {
        hiddenGradient[column] = error *
            s_online.w2[actionIndex * HIDDEN_DIM + column];
        s_online.w2[actionIndex * HIDDEN_DIM + column] -=
            s_config.learningRate * error * hidden[column];
    }
    s_online.b2[actionIndex] -= s_config.learningRate * error;

    for (std::size_t row = 0; row < HIDDEN_DIM; ++row) {
        if (hidden[row] <= 0.0) {
            continue;
        }
        const double gradient = Clamp(hiddenGradient[row],
                                      -kGradientClip, kGradientClip);
        for (std::size_t column = 0; column < STATE_DIM; ++column) {
            s_online.w1[row * STATE_DIM + column] -=
                s_config.learningRate * gradient * transition.state[column];
        }
        s_online.b1[row] -= s_config.learningRate * gradient;
    }
    return 0.5 * error * error;
}

double DqnScheduler::TrainExpert(const State& state, Action expertAction)
{
    std::array<double, HIDDEN_DIM> hidden{};
    const auto output = Forward(s_online, state, &hidden);
    std::array<double, ACTION_COUNT> errors{};
    double loss = 0.0;
    for (std::size_t action = 0; action < ACTION_COUNT; ++action) {
        const double target = action == static_cast<std::size_t>(expertAction)
            ? 1.0 : 0.0;
        errors[action] = Clamp(output[action] - target,
                               -kGradientClip, kGradientClip);
        loss += 0.5 * errors[action] * errors[action];
    }
    std::array<double, HIDDEN_DIM> hiddenGradient{};
    for (std::size_t action = 0; action < ACTION_COUNT; ++action) {
        for (std::size_t column = 0; column < HIDDEN_DIM; ++column) {
            hiddenGradient[column] +=
                errors[action] * s_online.w2[action * HIDDEN_DIM + column];
            s_online.w2[action * HIDDEN_DIM + column] -=
                s_config.learningRate * 0.25 * errors[action] * hidden[column];
        }
        s_online.b2[action] -=
            s_config.learningRate * 0.25 * errors[action];
    }
    for (std::size_t row = 0; row < HIDDEN_DIM; ++row) {
        if (hidden[row] <= 0.0) {
            continue;
        }
        const double gradient = Clamp(hiddenGradient[row],
                                      -kGradientClip, kGradientClip);
        for (std::size_t column = 0; column < STATE_DIM; ++column) {
            s_online.w1[row * STATE_DIM + column] -=
                s_config.learningRate * 0.25 * gradient * state[column];
        }
        s_online.b1[row] -=
            s_config.learningRate * 0.25 * gradient;
    }
    return loss / static_cast<double>(ACTION_COUNT);
}

void DqnScheduler::SyncTarget()
{
    s_target = s_online;
    ++s_stats.targetSyncs;
}

double DqnScheduler::Clamp(double value, double low, double high)
{
    return std::max(low, std::min(high, value));
}

double DqnScheduler::Normalize(double value, double low, double high)
{
    if (high <= low) {
        return 0.0;
    }
    return Clamp((value - low) / (high - low), 0.0, 1.0);
}

double DqnScheduler::Uniform01()
{
    return std::generate_canonical<double, 53>(s_rng);
}

uint32_t DqnScheduler::RandomIndex(uint32_t upperExclusive)
{
    if (upperExclusive <= 1) {
        return 0;
    }
    std::uniform_int_distribution<uint32_t> distribution(0,
                                                          upperExclusive - 1);
    return distribution(s_rng);
}

} // namespace utc
