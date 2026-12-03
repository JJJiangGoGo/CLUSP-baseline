# Validation scope

This sandbox does not contain `/home/abc/ns-allinone-3.37/ns-3.37`; therefore no claim is made that the delivered validation logs are real ns-3 Spectrum runs.

Performed here:

- complete v20 archive extraction and inventory;
- strict standalone compatibility-backend compilation with `-Wall -Wextra -Wpedantic -Werror`;
- DQN train/save/load/frozen-inference smoke test;
- C++ and Python unit tests;
- ASan+UBSan compile and execution;
- parser, matrix-generator and plot-tool smoke tests;
- package re-extraction and strict recompilation;
- DOCX render and visual inspection.

Required on the user's machine:

- ns-3.37 integration build;
- Spectrum/NetDevice targeted normal and stress training;
- fixed-model Spectrum inference;
- five-seed DQN comparison;
- capacity, ablation and stress suites;
- final report-number and figure insertion.
