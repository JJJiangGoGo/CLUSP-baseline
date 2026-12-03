# CLUSP FlowKey protocol

## Participants

- A: source UAV.
- B: destination UAV.
- Center: authenticated control-plane relay and opaque data-plane forwarder.
- `SessionKey_A` and `SessionKey_B`: existing access-derived keys between each UAV and the Center.

## On-demand handshake

1. A creates `flowId`, epoch, `nonceA` and ephemeral X25519 key pair, enters `ESTABLISHING`, queues the business packet and sends `INIT` authenticated with `SessionKey_A`.
2. Center verifies A's access state, message HMAC, sequence, flow identity and authorization. It stores public-only metadata and sends `OFFER` to B authenticated with `SessionKey_B`.
3. B verifies the offer, creates `nonceB` and an ephemeral key pair, derives the FlowKey with X25519/HKDF, and sends `RESPONSE` with public key B and B's end-to-end key confirmation. The uplink is authenticated with `SessionKey_B`.
4. Center verifies B's SessionKey authentication and immutable transcript, then relays the response to A using `SessionKey_A` without calculating or verifying the final FlowKey.
5. A derives the same FlowKey, verifies B's key confirmation and sends A's `CONFIRM`, authenticated with `SessionKey_A`.
6. Center relays A's confirmation to B with `SessionKey_B`. B verifies it and sends its final `CONFIRM` to Center.
7. Center marks the public metadata `ACTIVE` and sends `ACTIVATE` to B then A, each authenticated with that UAV's SessionKey. Both endpoints erase their ephemeral private keys and release queued packets.

Any validation, authorization, key-derivation, confirmation, replay or timeout failure sends/records `FAILURE`; no UAV-to-UAV packet is sent under `RelayTrafficKey`.

## Control message

`FlowKeyControlPayload` is 148 bytes. The first 132 bytes are authenticated; the final 16 bytes are the truncated SessionKey HMAC.

| Field | Purpose |
| --- | --- |
| message type / protocol version | INIT, OFFER, RESPONSE, CONFIRM, ACTIVATE or FAILURE |
| source / destination / sender IDs | directed flow identity and current authenticated sender |
| flow ID / key epoch / handshake sequence | uniqueness, lifecycle and control replay protection |
| nonce A / nonce B | KDF salt and transcript freshness |
| expiry time | common key-lifetime boundary |
| public key A / public key B | X25519 ephemeral public material |
| key confirmation | endpoint proof of identical final FlowKey |
| failure code | explicit failure class |
| session authentication tag | HMAC under the relevant per-UAV SessionKey |

## Data packet

The outer `UnifiedFrameHeader` is 32 bytes and carries frame type, source ID, destination ID, packet sequence, timestamp, flow ID and key epoch. The Center may read these fields for routing, authorization, expiry and scheduling.

The fixed 300-byte business wire payload contains 284 bytes of ChaCha20-Poly1305 ciphertext followed by the 16-byte authentication tag. The Center does not decode this payload. The destination reconstructs the AEAD nonce and AAD from the authorized outer header, verifies/decrypts, checks the flow-local replay window and only then records delivery.

The Center changes the outer frame type from uplink report to downlink forward. AEAD binds the logical destination-delivery frame type, so this permitted relay transformation does not alter AAD. Any change to source ID, destination ID, flow ID, sequence, epoch or protocol version makes authentication fail.

## Lifecycle constants

- Handshake timeout: 250 ms.
- FlowKey lifetime: 120 s.
- Sequence zero: reserved.
- Sequence exhaustion: expire and rekey before nonce reuse.
- Default fallback to the legacy shared relay key: prohibited.

## Failover

The standby Center receives only `CenterFlowKeyMetadata`. Existing endpoint keys continue through a Center switch. If the standby lacks current public authorization metadata for a flow, it rejects forwarding rather than requesting or reconstructing the endpoint secret.

