# UTCProject model directory

## AI interference detector

`ai_interference_mlp.model` is the default lightweight interference-classification model.

- architecture: **16-32-16-5 Tiny MLP**
- classes: normal / narrowband / wideband / pulse / sweep
- runtime: framework-free C++ forward inference
- training: `scripts/train_ai_interference_detector.py`
- labels: generated from the simulated interference scenario itself, **not** from the legacy rule detector
- safety: low-confidence or missing-model cases can fall back to the preserved rule detector

Retrain from the project root with:

```bash
python3 scripts/train_ai_interference_detector.py \
  --output models/ai_interference_mlp.model
```

The shipped model is intended as a reproducible simulation model. For a paper or final
acceptance study, regenerate/augment the dataset using the final ns-3 jammer scenarios and
report train/validation/test splits and a confusion matrix.

## DQN models

DQN models remain separated by scenario and random seed. The experiment runner uses paths such as:

- `models/dqn_normal_seed12345.model`
- `models/dqn_predictive_stress_seed12345.model`
- `models/dqn_normal_seed23456.model`

DQN models use the current 18-24-12 network format.
Place compatible trained `.model` files in this directory when required.
