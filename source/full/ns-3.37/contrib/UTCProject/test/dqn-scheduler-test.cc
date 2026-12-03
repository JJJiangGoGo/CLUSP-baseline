#include "../model/dqn-scheduler.h"

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

using utc::DqnScheduler;

namespace {

void Require(bool condition, const char* message)
{
    if (!condition) {
        std::fprintf(stderr, "DQN_TEST_FAIL: %s\n", message);
        std::exit(1);
    }
}

DqnScheduler::SafetyContext MakeContext()
{
    DqnScheduler::SafetyContext context;
    context.taskType = 2;
    context.currentBand = 0;
    context.currentChannel = 1;
    context.currentMcs = 2;
    context.minimumMcs = 1;
    context.currentPower = 2;
    context.minimumPower = 2;
    context.desiredSlots = 3;
    context.minimumSlots = 2;
    context.maximumSlots = 8;
    context.predictionRisk = 1;
    context.criticalTask = true;
    context.surveillanceTask = false;
    context.predictiveMimoAllowed = true;
    context.predictiveNomaAllowed = true;
    context.dsssGloballyEnabled = true;
    context.bandSwitchAllowed = true;
    context.channelSwitchAllowed = true;
    context.channelLoadFraction = 0.25;
    return context;
}

DqnScheduler::State MakeState(unsigned index)
{
    return DqnScheduler::BuildState(
        2, 18.0 - (index % 4), 17.5 - (index % 3), -0.5,
        0.2, 5.0, 3 + (index % 4), 2000 + index * 10,
        0, 1, 2, 2, 3, 1, index % 3, 0.25, false, true);
}

} // namespace

int main()
{
    const std::filesystem::path model =
        std::filesystem::temp_directory_path() / "dqn_scheduler_unit.model";
    std::error_code error;
    std::filesystem::remove(model, error);

    DqnScheduler::Config train;
    train.enabled = true;
    train.mode = DqnScheduler::Mode::TRAIN;
    train.randomSeed = 12345;
    train.epsilonStart = 0.05;
    train.epsilonMinimum = 0.01;
    train.expertWarmupDecisions = 16;
    train.trainEveryDecisions = 1;
    train.batchSize = 4;
    train.replayCapacity = 256;
    train.saveModel = false;
    train.modelPath = model.string();
    DqnScheduler::Configure(train);

    auto context = MakeContext();
    for (unsigned i = 0; i < 160; ++i) {
        const auto state = MakeState(i);
        const auto expert = DqnScheduler::SelectExpertAction(state, context);
        (void)DqnScheduler::Decide(1, state, context, expert);
        DqnScheduler::ObserveNextState(1, MakeState(i + 1), context);
    }
    DqnScheduler::FinalizeEpisode();
    const auto trained = DqnScheduler::GetValidationSnapshot();
    Require(trained.trainingSteps > 0, "training mode did not update the network");
    Require(trained.replaySize > 0, "training mode did not populate replay");
    Require(trained.transitions > 0, "training mode did not record transitions");
    Require(DqnScheduler::SaveModel(model.string()), "model save failed");
    Require(std::filesystem::exists(model), "model file was not created");

    DqnScheduler::Config inference;
    inference.enabled = true;
    inference.mode = DqnScheduler::Mode::INFERENCE;
    inference.randomSeed = 12345;
    inference.epsilonStart = 0.90; // Configure must force this to zero.
    inference.epsilonMinimum = 0.50;
    inference.loadModel = true;
    inference.saveModel = true; // Configure must disable saving in inference.
    inference.modelPath = model.string();
    DqnScheduler::Configure(inference);

    for (unsigned i = 0; i < 100; ++i) {
        const auto state = MakeState(i);
        const auto expert = DqnScheduler::SelectExpertAction(state, context);
        (void)DqnScheduler::Decide(2, state, context, expert);
        // This call is intentionally made to prove the inference guard is frozen.
        DqnScheduler::ObserveNextState(2, MakeState(i + 1), context);
    }
    DqnScheduler::FinalizeEpisode();
    const auto frozen = DqnScheduler::GetValidationSnapshot();
    Require(frozen.modelLoadAttempts == 1, "inference load attempts must equal one");
    Require(frozen.modelLoadSuccess == 1, "inference model load must succeed");
    Require(frozen.networkDecisions > 0, "inference made no network decisions");
    Require(frozen.explorationDecisions == 0, "inference exploration must be zero");
    Require(frozen.trainingSteps == 0, "inference continued training");
    Require(frozen.expertTrainingSteps == 0, "inference continued expert training");
    Require(frozen.replaySize == 0, "inference mutated replay memory");
    Require(frozen.transitions == 0, "inference recorded transitions");
    Require(frozen.modelSaveAttempts == 0, "inference attempted to save a model");
    Require(frozen.unsafeExecutedActions == 0, "an unsafe action was executed");
    Require(frozen.inferenceMutationViolations == 0,
            "inference-state mutation guard detected a violation");
    Require(frozen.epsilon == 0.0, "inference epsilon was not forced to zero");

    std::filesystem::remove(model, error);
    std::puts("DQN_TEST_PASS");
    return 0;
}
