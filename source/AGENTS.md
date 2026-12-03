# CLUSP engineering conventions

- The active application is `full/ns-3.37/contrib/UTCProject`, composed by `full/ns-3.37/scratch/utc-sim.cc`. Preserve the archived V1 under `versions/v01`.
- Keep the original release checkout read-only. Prepare upstream ns-3 dependencies with `prepare-ns3.ps1`; never overwrite the refactored application from the original release.
- Put independent policy in small components with explicit input/output structures. A resource allocator must not depend on radio, cryptography, controller globals, filesystem output, or the simulator clock.
- Reliability owns bounded retention, retry policy, ACK authentication, and receipt deduplication. Terminal adapters own grant authorization; receiver adapters own payload validation. Inject dependencies through domain ports rather than accessing endpoint classes from the reliability component.
- Avoid adding new mutable global state outside the composition root. Existing static controller APIs are compatibility facades; do not spread their state into new domain services.
- Distinguish immutable business identity, encryption timestamp, current attempt timestamp, and unique-record versus attempt counters. Preserve original deadlines across retries. Never re-encrypt a retry under a reused nonce.
- Every new cache/window requires a size bound and expiry policy. Keep callback byte ownership explicit. Document single-threaded event-loop assumptions.
- Use the existing MSYS2 toolchain at `C:\CLUSP\runtime\msys64` when available. Prefer `build-ns3.ps1` for full integration. The compatibility build is a separate fallback and must be labeled accurately.
- New domain unit tests compile with `-Wall -Wextra -Werror`. Run native integration, fault-injection negative controls, existing security tests, and parser regressions for reliability/protocol changes.
- Commit each verified delivery locally and add a descriptive Git tag. Do not configure a remote or push unless the user requests it.
- New learning notes belong under `E:\NOTE\CLUSP` and are written in English. Keep manuscript-writing content confined to the dedicated paper folder.
