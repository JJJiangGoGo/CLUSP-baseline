# CLUSP UTCProject change log

## 2026-09-14 - current verified Windows state

This entry defines the currently active implementation.  Older entries below
remain as development history and must not be read as overriding this state.

### FlowKey lifecycle hardening

- Center opaque forwarding now checks FlowKey expiry against the Center's
  actual frame receive time, not the packet generation timestamp.
- Expired/failed endpoint state and Center public metadata are removed after a
  five-second terminal audit-retention period.
- FlowKey deletion tombstones are included in revisioned dual-center deltas so
  a standby takeover cannot resurrect purged metadata.  Acknowledged
  tombstones are garbage-collected.
- No endpoint private key, ECDH shared secret or final FlowKey is added to
  Center or standby state.

### Current MCS and three-band policy

- The active rollback policy is the v21.8 four-level system abstraction with
  MCS1/MCS2/MCS3 thresholds `[10,18,25] dB` and relative rate factors
  `[0.65,1.0,1.5,2.0]`.
- MCS selection uses measured RAW SNR only.  `raw SNR + beamforming gain` is
  retained for Massive-MIMO diagnostics and is not an MCS input.
- Startup fallback is separately counted and excluded from measured RAW/MCS
  input statistics.
- The 2026-09-09 parameterized `[4,7,10,12]` baseline/profile implementation
  documented later in this file is historical and is not active.
- `clustered_area` remains the normal default; `uniform_area` is wide-area
  stress, `legacy_buckets` is historical reproduction, and
  `multiband_validation` is the three-band functional scenario.
- Nominal coverage remains Sub-6/mmWave/100 GHz = `5/0.8/0.1 km`, with the
  retained `coverage * 0.8` selection guard.  Thus ordinary selection gates
  are currently `4/0.64/0.08 km`.

### Validation

- MinGW64 full build passed and regenerated the UTCProject DLL and utc-sim
  executable.
- Four security tests passed, including X25519/HKDF/ChaCha20-Poly1305,
  tamper/replay rejection, terminal cleanup and standby deletion sync.
- 240-UAV 10 s `clustered_area` run: 240/240 access, 119.12 Mbps effective
  throughput, 1.98% generated-to-delivered incomplete rate, 94.354 ms maximum
  E2E latency, zero packets above 100 ms, and zero Center relay decrypts.
- Clustered final band nodes were Sub-6/mmWave/100 GHz = `127/109/4`; final
  MCS0/MCS1/MCS2/MCS3 selections were `19/12/51940/128029`.
- A 24-UAV `multiband_validation` smoke produced `12/7/5` active nodes and
  real traffic on all three bands, with exit code 0.

## 2026-09-09 - clustered formal scenario and shared RF link budget

### Added

- Reproducible `clustered_area` position model using independent truncated
  Gaussian X/Y coordinates; defaults: sigma 0.55 km, inner radius 0.05 km,
  outer radius 3.5 km.
- `--clusterSigmaKm` executable and GUI parameter.
- Shared `LinkBudgetModel` for free-space SNR and reliable-rate estimation.
- Distance startup summary now includes P99 in addition to P10/P25/P50/P75/P90.
- Controlled 240-UAV legacy/uniform/clustered comparison evidence in
  `DISTANCE_MODEL_AUDIT_AND_VALIDATION.md`.

### Changed

- Formal executable and GUI default position model is now `clustered_area`.
  `uniform_area` remains available as the wide-area stress profile.
- UAV link-quality reports and MCS selection no longer start from a random
  15-24 dB SNR. They use the same distance/band/power/frequency/bandwidth/gain/
  noise link budget that limits Spectrum reliable rate.
- The Windows 240-UAV runner now pins the clustered geometry, seed and baseline
  MCS profile explicitly for reproducibility.
- Coverage limits remain 5/0.8/0.1 km and band selection retains the existing
  `coverage * 0.8` guard.

### Validation

- MinGW64 ns-3/UTCProject build passed.
- Same-parameter 240-UAV 10 s runs completed for `legacy_buckets`,
  `uniform_area` and `clustered_area`, all with 240/240 access and exit code 0.
- Clustered run measured 4/109/127 nodes in the near/middle/far distance bins,
  127/109/4 current Sub-6/mmWave/THz nodes, 119.11 Mbps effective throughput,
  1.70% loss, 1,391 pending packets and 61 resource-shortage superframes.
- The clustered maximum E2E latency was 287.587 ms, so the 100 ms acceptance
  item remains FAIL. No slot, traffic, QoS, queue, bandwidth, power or threshold
  parameter was changed to conceal that result.

## 2026-09-09 - reproducible two-dimensional UAV position model

### Added

- Scenario-level `UavPositionModel`, generated once and shared by Center band
  selection, propagation timing, ns-3 Mobility, MIMO geometry and UAV
  navigation initialization.
- Default area-uniform annulus model: `--distanceModel uniform_area`,
  `--scenarioRadiusKm 3.5`, `--minRadiusKm 0.05`.
- Independently configurable `--positionSeed`; `auto` follows the scenario
  `--seed` and is the GUI default.
- `legacy_buckets` reproduction mode and continuous 20/30/50
  `multiband_validation` functional-test mode.
- Startup distance model, percentile and coverage-bin summaries.
- GUI controls for the distance model and MCS profile; advanced parameter
  count is now derived from the parameter table.
- `DISTANCE_MODEL_AUDIT_AND_VALIDATION.md` with the old call-chain audit,
  model formulas, compatibility boundary and test evidence.

### Changed

- New models use a common two-dimensional RF plane, removing the old hidden
  80 m vertical delta between band selection and Spectrum path loss.
- The default realistic-area scenario no longer maps node IDs cyclically to
  only 0.05/0.40/1.20 km.
- GUI Spectrum propagation choices now match the executable's accepted
  `targeted` and `full` values.

### Validation

- Full MinGW64 build and GUI Python syntax check passed.
- Fixed-seed `uniform_area` was reproduced exactly in two independent runs.
- `legacy_buckets`, `uniform_area` and `multiband_validation` smokes completed.
- `multiband_validation` produced 5/7/12 near/middle/far nodes for 24 UAVs and
  exercised Sub-6, mmWave and THz allocations.
- An 8-UAV Spectrum/MIMO/NOMA smoke completed with 8/8 access and zero
  Spectrum routing-resolution failures.

## 2026-09-09 - parameterized system-level MCS model

### Added

- Central `McsSystemModel` with optimistic `[2,5,8,10]`, baseline
  `[4,7,10,12]` and conservative `[6,9,12,14]` dB profiles.
- `--mcsThresholdProfile` runtime option; baseline is the default.
- Link-selected and final MCS0..3 distributions, below-gamma0 decisions and
  protection-reduction counts in the final log.
- `MCS_AUDIT_AND_VALIDATION.md` with the verified main path, implementation
  boundary and controlled sensitivity results.

### Changed

- Task `minMcs` remains in the compatibility data structure but no longer
  forces the selected PHY abstraction above current link capability.
- UAV command execution now applies the Center's bounded MCS directly instead
  of reapplying the task `minMcs` lower bound.
- Relative rate factors now follow the normalized reference spectral
  efficiencies: `[0.6603,1.0000,1.4412,1.9324]`.
- NOMA post-SIC and Massive-MIMO per-stream SINR feasibility checks use the
  active centralized MCS profile.

### Validation

- Full MinGW64 build passed.
- Baseline normal legacy smoke passed (12/12 access, no crash, 0 MCS overflow).
- Baseline Spectrum/MIMO/NOMA smoke passed (8/8 access, no crash).
- Controlled optimistic/baseline/conservative sensitivity runs completed with
  legal MCS distributions and zero resource-shortage superframes.

## 2026-09-09 - per-flow end-to-end security

### Added

- On-demand directed FlowKey state and Center public metadata directory.
- SessionKey-authenticated INIT/OFFER/RESPONSE/CONFIRM/ACTIVATE/FAILURE messages.
- OpenSSL EVP X25519, HKDF-SHA256 and ChaCha20-Poly1305 implementation.
- Context-bound key derivation, endpoint key confirmation and per-flow replay protection.
- Flow waiting behavior, 250 ms handshake timeout, 120 s expiry and automatic rekey.
- Opaque Center forwarding enforcement and requested FlowKey metrics.
- Public-only FlowKey metadata replication for dual-center failover.
- Revisioned metadata-delta replication and a destination-to-current-flow index for large-swarm runtime scalability.
- Four Windows-native security test executables and `windows\06_RUN_FLOWKEY_SECURITY_TESTS.cmd`.
- Security design and protocol documents.
- Explicit OpenSSL dependency installation and runtime check in Windows scripts.

### Changed

- `UnifiedFrameHeader` now carries `flowId` and `flowKeyEpoch` and is 32 bytes.
- UAV-to-Center packets continue to use the existing per-UAV SessionKey.
- UAV-to-UAV packets use per-flow ChaCha20-Poly1305; the Center routes ciphertext without payload decryption.
- UAV-to-UAV replay state is isolated per flow instead of using the legacy process-global source window.

### Deprecated

- `RelayTrafficKey` remains in the legacy access package and compatibility test surface for auditability. Normal UAV-to-UAV traffic neither selects nor accepts it.

### Compatibility

- Access, UnifiedFrame control fields, scheduler, QoS, task switching, adaptive redundancy, CRC/repetition coding, MIMO/NOMA, interference detection, predictive healing, DQN, dual-center failover, logging and the acceptance path remain connected.
- `scratch\utc-sim.cc` and `contrib\UTCProject\test\utc-sim.cc` are kept byte-identical.
