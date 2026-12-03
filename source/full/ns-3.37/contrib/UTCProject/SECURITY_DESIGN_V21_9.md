# CLUSP per-flow end-to-end security design

## Scope and invariants

The centralized star remains unchanged: UAV A sends through the active Center and the Center forwards to UAV B. The Center continues to own access authentication, identity, scheduling, QoS, radio-resource allocation, task/destination control, routing and dual-center failover.

The security boundary changes only for UAV-to-UAV business payloads:

- UAV-to-Center traffic keeps the existing per-UAV `SessionKey` protection.
- Each active directed UAV-to-UAV flow establishes its own on-demand `FlowKey`.
- The Center authenticates and forwards the exchange, but its flow directory has no field for an endpoint private key, ECDH shared secret or final `FlowKey`.
- Normal UAV-to-UAV traffic has no fallback to the deprecated `RelayTrafficKey` path.
- `CenterNode::ForwardData()` validates public authorization metadata and forwards the encoded ciphertext unchanged. `center_relay_decrypt_count` must remain zero.

## Cryptographic construction

The implementation uses OpenSSL EVP from the MSYS2 MinGW64 `mingw-w64-x86_64-openssl` package. No elliptic-curve arithmetic is implemented locally.

- Key agreement: X25519 with fresh endpoint ephemeral key pairs.
- KDF: HKDF-SHA256.
- Domain label: `UTC-E2E-FLOW-v21.9`.
- HKDF salt: `nonceA || nonceB`.
- HKDF info: label, source ID, destination ID, flow ID, both nonces, both ephemeral public keys, key epoch and protocol version in canonical big-endian encoding.
- Data protection: ChaCha20-Poly1305 with a 128-bit tag.
- AEAD nonce: key epoch (32 bits) and per-flow packet sequence (64 bits).
- AAD: source ID, destination ID, flow ID, packet sequence, key epoch, protocol version and logical destination-delivery frame type.
- Key confirmation: HMAC-SHA256 under the derived `FlowKey`, truncated to 128 bits and bound to the complete derivation context plus the confirming node ID.
- Handshake authentication: every control message is HMAC-SHA256 authenticated with the sending/receiving UAV's existing `SessionKey`, truncated to 128 bits.

The X25519 shared secret is held only in a function-local buffer and is cleansed immediately after HKDF. An endpoint erases its ephemeral private key when the flow becomes active, and erases both private and final key material on failure or expiry.

## State and key ownership

Endpoint state is one of `PENDING`, `ESTABLISHING`, `ACTIVE`, `EXPIRED` or `FAILED`. Endpoint-only state contains the ephemeral private key while establishing, the final `FlowKey` while active, per-flow sequence state and replay windows.

Center metadata contains only flow ID, source/destination IDs, epoch/version, public keys, nonces, state, expiry, authentication/confirmation flags and authorization version. The same public-only structure is used for dual-center replication.

## Queue and failure behavior

The first queued packet for a new directed pair triggers a handshake. Packets for that flow remain in the existing business queue until the state becomes `ACTIVE`. A handshake has a 250 ms deadline. Failure, authentication error, replay or timeout changes the flow state to `FAILED`, removes endpoint secrets and records the failure metric. Key lifetime is 120 seconds; expiry changes the state to `EXPIRED`, erases the key and causes the next packet to initiate a new epoch. Sequence wrap also forces rekey before a nonce can repeat.

## Replay protection

Handshake replay protection is separate from data replay protection. Data replay state belongs to the destination endpoint's specific flow and key epoch, avoiding the former global-source-window collision between packets delivered to different UAVs. Authentication is verified before the replay window is advanced.

## Dual-center failover

Center A periodically captures revisioned public `CenterFlowKeyMetadata` deltas. Center B merges those deltas and applies a complete public snapshot during takeover. Replication can include flow ID, endpoints, public keys, state, expiry and authorization metadata; it cannot include endpoint private keys, shared secrets or final keys. Incremental replication prevents repeatedly copying every historical flow in a large swarm. Endpoints retain active keys across Center failover and continue to protect and decrypt payloads end to end.

## Metrics

The detailed log exports:

- `flow_handshake_started`, `flow_handshake_success`, `flow_handshake_failed`, `flow_handshake_timeout`
- `flow_handshake_latency_ms`, `active_flow_keys`, `expired_flow_keys`
- `e2e_encrypt_count`, `e2e_decrypt_count`, `opaque_forward_count`, `center_relay_decrypt_count`
- `security_queue_packets`, `security_queue_wait_ms`
- ciphertext/AAD tamper rejects, data replay rejects and handshake replay rejects
- dual-center FlowKey snapshot capture/apply/record counts and replicated-secret count

## Verification completed

- Existing SessionKey test passed.
- Both endpoints derive the same FlowKey.
- Center directory exposes no final FlowKey.
- A third UAV cannot decrypt.
- Ciphertext tampering, AAD tampering, data replay and old-handshake replay are rejected.
- Rekey creates a different key.
- Integrated all-UAV-to-UAV run completed with equal encrypt/decrypt/opaque-forward counts and zero Center decrypts.
- A 122-second expiry/rekey run completed with 24/24 handshakes, 12 expired old keys, 12 active replacement keys, 150110 encrypted/decrypted packets and zero packet loss.
- Dual-center takeover completed in 20 ms with public metadata replication and zero secret replication.

## Known risks and follow-up

- UnifiedFrame and control-payload serialization inherits the project's native-endian wire format. The cryptographic HKDF/AAD encoding is canonical, but a future cross-architecture wire protocol should version and convert every outer field explicitly.
- The implementation relies on the OpenSSL runtime shipped by the selected MSYS2 MinGW64 environment. The Windows environment checker now verifies `libcrypto-3-x64.dll`.
- Flow authorization currently follows the Center's existing source/destination policy. Production deployments should bind authorization versions to a persistent policy store and define explicit revocation propagation.
- Key material is cleansed on logical lifecycle transitions, but process memory, crash dumps and compiler optimization behavior still require platform hardening for deployment outside simulation.
