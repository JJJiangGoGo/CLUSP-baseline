#include <cstdio>

#include "flow-key-security.h"

using namespace utc;

int main()
{
    EndpointFlowKeyState endpoint{};
    endpoint.identity = {0x19005a0000000001ULL, 25, 90, 1, 1};
    endpoint.state = FlowKeyState::ESTABLISHING;
    endpoint.privateKeyValid = true;
    endpoint.flowKeyValid = true;
    endpoint.localPrivateKey.fill(0x11);
    endpoint.flowKey.fill(0x22);
    endpoint.EraseSecrets();
    if (endpoint.privateKeyValid || endpoint.flowKeyValid ||
        endpoint.localPrivateKey[0] != 0 || endpoint.flowKey[0] != 0) {
        std::fprintf(stderr, "endpoint secret erasure failed\n");
        return 1;
    }

    CenterFlowKeyMetadata metadata{};
    metadata.identity = endpoint.identity;
    metadata.state = FlowKeyState::ESTABLISHING;
    metadata.publicKeyA.fill(0x31);
    metadata.publicKeyB.fill(0x42);
    metadata.nonceA = 10;
    metadata.nonceB = 20;
    metadata.sourceAuthenticated = true;

    FlowKeyCenterDirectory primary;
    if (!primary.InsertOrAssign(metadata) || primary.Size() != 1 ||
        primary.ContainsSecretMaterial()) {
        std::fprintf(stderr, "center metadata invariant failed\n");
        return 2;
    }
    metadata.state = FlowKeyState::ACTIVE;
    metadata.destinationAuthenticated = true;
    primary.InsertOrAssign(metadata);
    if (primary.Count(FlowKeyState::ACTIVE) != 1) {
        std::fprintf(stderr, "flow state transition failed\n");
        return 3;
    }

    FlowKeyCenterDirectory standby;
    standby.ApplyReplicaSnapshot(primary.BuildReplicaSnapshot());
    const auto* replicated = standby.Find(metadata.identity.flowId);
    if (replicated == nullptr || replicated->state != FlowKeyState::ACTIVE ||
        standby.ContainsSecretMaterial()) {
        std::fprintf(stderr, "public metadata failover replication failed\n");
        return 4;
    }

    const uint64_t activeRevision = primary.Revision();
    metadata.state = FlowKeyState::EXPIRED;
    metadata.expiresAtUs = 100;
    primary.InsertOrAssign(metadata);
    FlowKeyReplicaDelta expiryDelta =
        primary.BuildReplicaDelta(activeRevision);
    standby.ApplyReplicaDelta(expiryDelta);
    replicated = standby.Find(metadata.identity.flowId);
    if (replicated == nullptr ||
        replicated->state != FlowKeyState::EXPIRED) {
        std::fprintf(stderr, "flow expiry delta replication failed\n");
        return 5;
    }

    const uint64_t expiryRevision = expiryDelta.revision;
    if (primary.RemoveTerminalFlows(200, 50) != 1 ||
        primary.Size() != 0) {
        std::fprintf(stderr, "terminal flow cleanup failed\n");
        return 6;
    }
    FlowKeyReplicaDelta removalDelta =
        primary.BuildReplicaDelta(expiryRevision);
    if (removalDelta.removedFlowIds.size() != 1 ||
        removalDelta.removedFlowIds.front() != metadata.identity.flowId) {
        std::fprintf(stderr, "flow removal tombstone missing\n");
        return 7;
    }
    standby.ApplyReplicaDelta(removalDelta);
    if (standby.Find(metadata.identity.flowId) != nullptr) {
        std::fprintf(stderr, "standby retained removed flow\n");
        return 8;
    }

    // An authoritative empty snapshot must also remove stale standby data.
    standby.InsertOrAssign(metadata);
    standby.ApplyReplicaSnapshot(primary.BuildReplicaSnapshot());
    if (standby.Size() != 0) {
        std::fprintf(stderr, "authoritative snapshot retained stale flow\n");
        return 9;
    }

    std::printf("FLOW_KEY_STATE_TEST_PASS states=5 center_secret_material=0 "
                "cleanup=PASS tombstone_sync=PASS\n");
    return 0;
}
