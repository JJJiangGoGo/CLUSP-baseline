# CLUSP Learning and Full Application Refactor

An incremental learning extraction from the user's CLUSP source snapshot. The incremental course is preserved at V1. Active work has moved to the full application refactor with authenticated business ACK and bounded retransmission.

Code lives in `E:\ForC\CLUSP_Learning`. English study notes live in `E:\NOTE\CLUSP\Incremental_Build`. The original release is read-only during this extraction.

## Start with the full application

The active application is under `full/ns-3.37/contrib/UTCProject`, composed by `full/ns-3.37/scratch/utc-sim.cc`. Its native build uses the existing MSYS2 toolchain at `C:\CLUSP\runtime\msys64` and the real ns-3/Spectrum backend.

```powershell
.\prepare-ns3.ps1
.\build-ns3.ps1
.\run-full.ps1
.\run-full.ps1 -Scenario ack-loss
.\run-full.ps1 -Scenario relay-ack-loss
.\verify-full.ps1
```

The refactor separates 103 controller method definitions, independent lane allocation, event runtime, and a reliability domain service with injected endpoint adapters. ACKs follow final validation; retries retain protected ciphertext, respect current grants, deduplicate receiver delivery, and terminate at an attempt limit or the original task deadline.

The application coalesces normal ACK records for up to 20 ms (or half the configured base timeout), and command ACKs for up to 500 microseconds. Batches flush at sixteen records. Downlink batches use the existing shared control broadcast; each source independently authenticates its records. Logical 48-byte receipts can share repeated identity fields in a bounded grouped container, preserving every member's original 128-bit MAC. Earlier ACK implementations cannot parse this container. Use one revision across all endpoints.

Retained records awaiting confirmation are separate from demand for transmission slots. Only eligible retries due within the next scheduling frame contribute retry demand. The application caps the original delivery budget at 100 ms and reserves up to 20 ms (at most one quarter of that record's budget) for a retry to reach its final receiver. Retention allows another 100 ms for confirmation without extending retry admission. This reserve is not a guarantee about future queueing. End-to-end latency includes every delivered record's time since original generation, including late deliveries.

Current regression evidence is under `verification/ack-batching`; original-versus-refactor comparisons are under `verification/baseline-comparison`. The initial evidence in `verification/full` remains associated with tag `full-refactor-arq-v1`. Run `python tests/compare_full_baseline.py` to repeat the matched comparison, with ARQ both disabled and enabled.

**Protocol change:** full-application frames now use explicit wire version 2 with a 40-byte header. The original crypto timestamp and the current attempt timestamp are separate. This version cannot be mixed with the old release's wire version 1. The archived V1 teaching example is a separate protocol and remains unchanged.

New English architecture and protocol notes are under `E:\NOTE\CLUSP\Full_Refactor`. Verified scenario evidence is in `verification/full`. Run `tests/verify_full.py` after a native build to repeat the integration checks. Local Git tags preserve the original full source baseline and the validated refactor; no remote is used.

## Archived incremental V1


From PowerShell in this directory:

```powershell
.\build.ps1
.\run-v01.ps1
.\run-v01.ps1 -Scenario overload
.\run-v01.ps1 -Scenario no-grant
```

The build script locates GCC on PATH, the original MSYS2 path, or the installed Rtools45 compiler. To select another GCC C++17 compiler:

```powershell
.\build.ps1 -Compiler 'C:\path\to\g++.exe'
```

No ns-3, OpenSSL, model checkpoint, or network download is needed for this V1. It uses the **compatibility event-queue implementation extracted from the actual CLUSP entry point**, not the ns-3 runtime. This is a source-derived teaching reduction, not a feature-equivalent build of the original simulator.

## Verify

```powershell
.\build\v01-unit-tests.exe
& 'C:\Users\jianggougou\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe' .\tests\verify_v01.py
```

The verifier uses Python's standard library. A normal Python 3 installation can run it as well. It checks grant ownership, real airtime containment, shared-channel exclusion, receiver accounting, FIFO ordering, overload, a no-grant negative control, a fixed-horizon in-flight case, deterministic replay, parser boundaries, and invalid CLI inputs. `verification/v01_verified.json` is the recorded verification result; fresh test outputs go into ignored `results/verification`.

## What V1 contains

One center, two UAVs by default, bounded source FIFOs, delayed reliable demand reports, round-robin grants, local slot checks, one fixed-rate shared data channel, delayed receive callbacks, and receiver-side content validation. The frame payload is 300 bytes; the educational 21-byte header makes 321 serialized bytes. At 100 Mbps that occupies 26 microseconds after rounding up.

Superframes are 10 ms and slots 50 microseconds, matching the source constants. Timer visits occur 20 microseconds into each slot. Slot zero is reserved as an abstract control guard. The remaining 30 microseconds must accommodate the full data transmission. Control uses a separate idealized reliable callback path with 5 microseconds of delay; its airtime and congestion are not modeled. Propagation does not reserve transmitter airtime.

The run ends at a fixed horizon of 30 ms by default. Future callbacks are discarded only after the snapshot is written. **There is no drain phase in V1**; pending and in-flight work are reported explicitly. V2 will add cutoff and draining. There is no ARQ retention or business ACK; that is planned for V25.

## Expected default result

```text
generated=58 submitted=38 delivered=38 queue_drops=0 pending=20 in_flight=0
```

Each UAV generates 29 records and delivers 19. The 20 queued records at the stop time are not counted as delivered or labeled as radio loss. These are fresh V1 teaching-run results, not performance results of the full CLUSP release.

## Read the code in this order

1. `versions/v01/main.cpp` — CLI and explicit run configuration.
2. `versions/v01/runtime.h` and `runtime.cpp` — schedule a function now, execute it later.
3. `versions/v01/model.h` — records, serialization, terminal queue/grant state, center allocation.
4. `versions/v01/simulation.cpp` — BeaconEvent, UavTimerEvent, PhyTx, DeliverFrame, snapshot.
5. `versions/v01/unit_tests.cpp` and `tests/verify_v01.py` — behavior contracts and independent trace checks.

The default run produces `summary.json` and `trace.csv` under `results/v01-normal`. In the trace, `value` means count for generation/drop/report events, serialized bytes for SUBMIT, and useful payload bytes for DELIVER. A GRANT row names one assigned slot. Its frame is determined by `time_us / 10000` because control delivery is constrained to precede the first data slot.

## Source identity and adaptation

`provenance.json` records 24 original file hashes, the extracted runtime hash, and the key adaptations. `tools/extract_runtime.py --check` verifies them without writing to the original release. Running that script without `--check` is an explicit regeneration operation.

The runtime body is extracted. Terminal lifecycle and metrics are adapted into smaller objects. Round-robin allocation and the compact educational wire format are new baseline code. The original UnifiedFrame includes authentication and FlowKey dependencies, so importing it unchanged would pull later lessons into V1. This teaching header is not interoperable with the original wire format.

See the [version roadmap](<E:/NOTE/CLUSP/Incremental_Build/00 Version Roadmap.md>) and the [V1 walkthrough](<E:/NOTE/CLUSP/Incremental_Build/01 V1 Walkthrough.md>).
