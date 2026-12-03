# UTCProject UAV distance and position audit

Date: 2026-09-09  
Status: implemented and short-regression validated on Windows MinGW64

## 1. Result

The normal scenario now uses one reproducible, two-dimensional UAV position
registry. Positions are generated once before node construction and reused by
all radio-related consumers. The formal default is a truncated two-dimensional
Gaussian cluster with `sigma=0.55 km`, a 3.5 km outer radius and a 0.05 km
inner radius.

The former node-ID buckets remain available only through
`--distanceModel legacy_buckets`. They are no longer the normal default.

## 2. Old behavior audit

The old `UtcThresholds::GetNodeDistanceKm()` returned one of only three fixed
values based on `nodeId % 10`:

| Bucket | Distance | Intended band share |
| --- | ---: | ---: |
| THz test | 0.05 km | 20% |
| mmWave test | 0.40 km | 40% |
| Sub-6 test | 1.20 km | 40% |

The function was read independently by:

- `CenterNode::BuildControlFrame()` for band selection;
- `GetLegacyPropagationDelayUs()` for event-channel delay;
- `GetMimoNodeGeometry()` for MIMO elevation;
- `UavNode::CreateUavNodes()` for navigation X/Y initialization;
- `UtcSpectrumRadio::InstallMobility()` for ns-3 Mobility positions.

Spectrum then calculated a three-dimensional distance with Center altitude
20 m and UAV altitude 100 m, while Center band selection used only the fixed
horizontal scalar. Thus the old code did not have one common distance truth.

Dynamic power, interference detection and predictive healing do not directly
query distance. They continue to consume their existing SNR/FER, queue and
latency observations. MCS selection likewise remains SNR-profile based;
distance influences it through the selected band and Spectrum link budget,
not through a newly invented direct distance-to-MCS rule.

## 3. New models

### 3.1 Formal default: `clustered_area`

For each UAV, the model draws independent coordinates:

```text
x ~ Normal(0, sigma^2)
y ~ Normal(0, sigma^2)
```

The point is accepted only when `r_min <= sqrt(x^2+y^2) <= r_max`; otherwise
it is redrawn. Defaults are `sigma=0.55 km`, `r_min=0.05 km`, `r_max=3.5 km`.
This is a deterministic truncated Gaussian for a fixed `positionSeed` and does
not preassign bands or distances from the node ID.

### 3.2 Wide-area stress: `uniform_area`

For each UAV, two independent uniform random values are drawn. Radius is:

```text
r = sqrt(r_min^2 + u * (r_max^2 - r_min^2))
theta = Uniform(0, 2*pi)
x = r*cos(theta)
y = r*sin(theta)
```

This is uniform by physical area rather than uniform by radius. It is retained
as a wide-area capacity and coverage stress profile, not the formal default.
The defaults are `r_min=0.05 km`, `r_max=3.5 km`, and `positionSeed=auto`,
where `auto` uses the scenario seed.

### 3.3 Compatibility: `legacy_buckets`

This reproduces the old 0.05/0.40/1.20 km sequence and deterministic angular
placement. For Spectrum/MIMO only, it also preserves the old 80 m altitude
difference so historical runs can be reproduced as closely as possible.

### 3.4 Functional test: `multiband_validation`

This mode is not a capacity model. It creates continuous, area-uniform
positions in three zones:

- 20% at 0.03-0.08 km;
- 30% at 0.10-0.60 km;
- 50% at 0.70-3.5 km.

The zone order is shuffled by `positionSeed`. It exists to prove that all
three band mechanisms remain executable without returning to fixed point
distances.

## 4. Shared call chain

```text
main: UavPositionModel::Configure()
  -> one immutable position per UAV
  -> Center band selection: GetDistanceKm()
  -> legacy propagation delay: GetDistanceKm()
  -> Spectrum Mobility X/Y: GetPosition()
  -> terminal SNR report: shared LinkBudgetModel(distance/band/power)
  -> Spectrum path loss and rate limiter: same shared LinkBudgetModel inputs
  -> MIMO azimuth/elevation: GetPosition()/GetDistanceKm()
  -> UAV navigation initial X/Y: GetPosition()
```

For the new models, Center and every RF consumer operate on the same 2D
position. Coverage thresholds remain unchanged: Sub-6 5 km, mmWave 0.8 km,
THz 0.1 km, with the existing selection guard at `coverage * 0.8`. The terminal
no longer reports a random 15-24 dB value: MCS input SNR and Spectrum reliable
rate now share the same free-space link budget, band, transmit power, antenna
gain, bandwidth, noise figure and distance. This value remains SNR, not SINR.

## 5. Runtime options and log evidence

```text
--distanceModel clustered_area|uniform_area|legacy_buckets|multiband_validation
--scenarioRadiusKm 3.5
--minRadiusKm 0.05
--clusterSigmaKm 0.55
--positionSeed auto|<uint32>
```

Startup logs include:

```text
[DISTANCE MODEL] model=... radiusKm=... minRadiusKm=... seed=... nodes=...
[DISTANCE SUMMARY] min=... P10=... P25=... P50=... P75=... P90=... P99=... max=... km
[DISTANCE BINS] <0.08km=... 0.08~0.64km=... 0.64~Rkm=...
```

## 6. Validation results

All commands used the same executable built by MinGW64.

| Test | Result |
| --- | --- |
| Full ns-3 build | PASS; UTCProject and `utc-sim` linked |
| GUI Python syntax | PASS |
| Default model smoke | PASS; omitted `distanceModel` selected `clustered_area` and logged P99 |
| Uniform reproducibility | PASS; two 24-UAV runs with position seed 24680 produced identical distance summaries |
| Legacy smoke | PASS; 24/24 access, range 0.05-1.20 km |
| Uniform smoke | PASS; 24/24 access, range 0.873399-3.465071 km for seed 24680 |
| Multiband validation smoke | PASS; bins 5/7/12 and all three bands allocated |
| Spectrum uniform smoke | PASS; 8/8 access, completed, Spectrum route-resolution failures 0 |
| `positionSeed=auto` | PASS; scenario seed 54321 appeared as distance seed 54321 |
| Scratch/test mirror | PASS; SHA-256 identical after changes |

Evidence logs:

- `logs/distance_smoke_legacy.log`
- `logs/distance_smoke_uniform_a.log`
- `logs/distance_smoke_uniform_b.log`
- `logs/distance_smoke_multiband.log`
- `logs/distance_spectrum_uniform.log`
- `logs/distance_auto_seed.log`
- `logs/default_clustered_smoke.log`
- `logs/compare_A_legacy_240_10s.log`
- `logs/compare_B_uniform_240_10s.log`
- `logs/compare_D_clustered_240_10s.log`

### 6.1 Controlled 240-UAV comparison

All three runs used the same 10 s Spectrum scenario, seed 12345, formal traffic,
security, DQN, dual-center and scheduler parameters. Only `distanceModel`
changed. No slot, traffic period, queue, QoS, packet size, bandwidth, power or
acceptance threshold was tuned.

| Metric | legacy_buckets | uniform_area | clustered_area |
| --- | ---: | ---: | ---: |
| Distance min/P50/P90/P99/max (km) | 0.050/0.400/1.200/1.200/1.200 | 0.230/2.480/3.345/3.479/3.495 | 0.055/0.672/1.196/1.681/1.778 |
| Distance bins `<0.08 / 0.08-0.64 / >=0.64` | 48/96/96 | 0/7/233 | 4/109/127 |
| Current Sub-6/mmWave/THz nodes | 96/96/48 | 233/7/0 | 127/109/4 |
| Cumulative Sub-6/mmWave/THz allocation (%) | 40.11/39.45/20.44 | 96.49/3.51/0.00 | 55.92/41.83/2.25 |
| Link-selected MCS0/1/2/3 | 0/0/0/179,993 | 0/0/0/179,967 | 0/0/0/179,993 |
| Final MCS0/1/2/3 | 25/7/91/179,870 | 47/2/100/179,818 | 7/8/159/179,819 |
| Resource-shortage superframes | 3 | 599 | 61 |
| Effective throughput (Mbps) | 119.13 | 107.18 | 119.11 |
| Overall completion: delivered/generated (%) | 97.960 | 88.210 | 98.020 |
| Overall sent-delivery rate (%) | 98.27 | 98.21 | 98.30 |
| End pending packets | 1,575 | 54,325 | 1,391 |
| Oldest pending age (ms) | 88.370 | 2037.750 | 89.956 |
| Loss rate (%) | 1.73 | 1.79 | 1.70 |
| E2E mean/P95/P99/max (ms) | 26.564/90.534/134.970/209.509 | 365.568/1112.557/1565.994/2051.315 | 29.049/107.465/185.953/287.587 |
| Access | 240/240 | 240/240 | 240/240 |

The comparison confirms that `uniform_area` is a valid but severe wide-area
stress case: 233 nodes are outside the 0.64 km mmWave selection guard and must
share Sub-6 resources. `clustered_area` removes that geometry-induced collapse
without returning to fixed node-ID buckets. It does not by itself make the
100 ms maximum-delay acceptance pass: the clustered run's remaining tail is
dominated by reconnaissance scheduling wait (P95 161.894 ms, max 280.065 ms),
not random link SNR. That remaining scheduler/traffic issue is deliberately not
hidden by parameter tuning in this change.

Short tests below 200 UAVs intentionally do not use the 100 Mbps capacity
criterion; a throughput `FAIL` in their global six-item summary is therefore
not a distance-model failure.

## 7. Interpretation and compatibility

An area-uniform 3.5 km disk naturally places most UAVs outside 0.64 km, so a
sample can legitimately use almost only Sub-6. That is a consequence of the
declared stress geometry and unchanged coverage thresholds, not a scheduler
failure. Use `multiband_validation` only when a test must exercise all bands.

Results previously reported for 200/300/400 UAVs under the old fixed buckets
must be labeled `legacy_buckets`; they are not evidence for the new default.
New capacity conclusions require new controlled runs. No acceptance threshold,
traffic logic, cryptographic behavior or communication algorithm was altered
to make the geometry results look better.
