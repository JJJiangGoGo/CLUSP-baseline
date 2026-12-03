#!/usr/bin/env python3
"""Train the lightweight 16-32-16-5 interference classifier used by UTCProject.

The training set is generated from five labelled interference *scenarios* rather
than from the legacy rule detector.  The labels therefore come from the
simulated jammer condition (normal/narrowband/wideband/pulse/sweep), while the
network only sees derived link-history features.

The exported text model is intentionally framework-free so ns-3/C++ can load it
without PyTorch/TensorFlow at runtime.
"""

from __future__ import annotations

import argparse
from pathlib import Path
import numpy as np

FEATURE_DIM = 16
H1 = 32
H2 = 16
CLASS_COUNT = 5
CLASS_NAMES = ["normal", "narrowband", "wideband", "pulse", "sweep"]
MAGIC = "UTC_AI_INTERFERENCE_MLP_V1"


def half_trend(values: np.ndarray) -> float:
    half = len(values) // 2
    if half == 0:
        return 0.0
    return float(values[half:].mean() - values[:half].mean())


def extract_features(snr: np.ndarray, rssi: np.ndarray, fer: np.ndarray,
                     band: int, power: int) -> np.ndarray:
    return np.array([
        snr[-1],
        snr.mean(),
        snr.std(),
        snr.min(),
        snr.max() - snr.min(),
        half_trend(snr),
        rssi[-1],
        rssi.mean(),
        rssi.std(),
        fer[-1],
        fer.mean(),
        fer.max(),
        half_trend(fer),
        float(band),
        float(power),
        min(1.0, len(snr) / 10.0),
    ], dtype=np.float64)


def clip_sequence(snr: np.ndarray, rssi: np.ndarray, fer: np.ndarray):
    return (np.clip(snr, -5.0, 35.0),
            np.clip(rssi, 45.0, 110.0),
            np.clip(fer, 0.0, 100.0))


def generate_sequence(label: int, rng: np.random.Generator, n: int = 10):
    band = int(rng.integers(0, 3))
    power = int(rng.integers(0, 3))
    t = np.linspace(0.0, 1.0, n)

    if label == 0:  # normal link
        base = rng.uniform(16.0, 24.5)
        snr = base + rng.normal(0.0, 1.2, n)
        rssi = 60.0 + 1.5 * snr + rng.normal(0.0, 2.0, n)
        fer_base = rng.uniform(1.0, 6.0)
        fer = fer_base + np.maximum(0.0, 15.0 - snr) * 0.25 + rng.normal(0.0, 1.0, n)

    elif label == 1:  # narrowband: strong unwanted energy, localised degradation
        base = rng.uniform(7.0, 13.0)
        snr = base + rng.normal(0.0, 1.5, n)
        jammer_energy = rng.uniform(8.0, 18.0)
        rssi = 60.0 + 1.5 * snr + jammer_energy + rng.normal(0.0, 2.5, n)
        fer = rng.uniform(8.0, 18.0) + np.maximum(0.0, 12.0 - snr) * 1.2 + rng.normal(0.0, 2.0, n)

    elif label == 2:  # wideband: sustained SNR collapse and elevated FER
        base = rng.uniform(1.0, 8.5)
        snr = base + rng.normal(0.0, 1.1, n)
        rssi = rng.uniform(62.0, 79.0) + rng.normal(0.0, 2.2, n)
        fer = rng.uniform(18.0, 38.0) + np.maximum(0.0, 8.0 - snr) * 2.0 + rng.normal(0.0, 3.0, n)

    elif label == 3:  # pulse: mostly healthy history with one/two sharp bursts at the end
        base = rng.uniform(17.0, 24.0)
        snr = base + rng.normal(0.0, 1.0, n)
        rssi = 60.0 + 1.5 * snr + rng.normal(0.0, 1.5, n)
        fer = rng.uniform(1.0, 6.0) + rng.normal(0.0, 0.8, n)
        burst = int(rng.integers(1, 3))
        snr[-burst:] = rng.uniform(1.0, 9.0, burst) + rng.normal(0.0, 0.8, burst)
        rssi[-burst:] = rng.uniform(82.0, 103.0, burst) + rng.normal(0.0, 2.0, burst)
        fer[-burst:] = rng.uniform(38.0, 85.0, burst) + rng.normal(0.0, 3.0, burst)

    else:  # sweep: monotonic degradation across the observation window
        start = rng.uniform(19.0, 27.0)
        end = rng.uniform(2.0, 10.0)
        snr = start + (end - start) * t + rng.normal(0.0, 1.0, n)
        jammer_growth = rng.uniform(3.0, 12.0) * t
        rssi = 60.0 + 1.2 * snr + jammer_growth + rng.normal(0.0, 2.0, n)
        fer_start = rng.uniform(2.0, 7.0)
        fer_end = rng.uniform(25.0, 55.0)
        fer = fer_start + (fer_end - fer_start) * t + rng.normal(0.0, 2.0, n)

    snr, rssi, fer = clip_sequence(snr, rssi, fer)
    return extract_features(snr, rssi, fer, band, power)


def make_dataset(samples_per_class: int, seed: int):
    rng = np.random.default_rng(seed)
    xs = []
    ys = []
    for label in range(CLASS_COUNT):
        for _ in range(samples_per_class):
            xs.append(generate_sequence(label, rng))
            ys.append(label)
    x = np.vstack(xs)
    y = np.asarray(ys, dtype=np.int64)
    order = rng.permutation(len(y))
    return x[order], y[order]


def relu(x):
    return np.maximum(x, 0.0)


def softmax(logits):
    z = logits - logits.max(axis=1, keepdims=True)
    e = np.exp(z)
    return e / e.sum(axis=1, keepdims=True)


def init_params(rng):
    return {
        "w1": rng.normal(0.0, np.sqrt(2.0 / FEATURE_DIM), (H1, FEATURE_DIM)),
        "b1": np.zeros(H1),
        "w2": rng.normal(0.0, np.sqrt(2.0 / H1), (H2, H1)),
        "b2": np.zeros(H2),
        "w3": rng.normal(0.0, np.sqrt(2.0 / H2), (CLASS_COUNT, H2)),
        "b3": np.zeros(CLASS_COUNT),
    }


def forward(params, x):
    z1 = x @ params["w1"].T + params["b1"]
    a1 = relu(z1)
    z2 = a1 @ params["w2"].T + params["b2"]
    a2 = relu(z2)
    logits = a2 @ params["w3"].T + params["b3"]
    return z1, a1, z2, a2, logits


def train(x_train, y_train, seed: int, epochs: int, batch_size: int, lr: float):
    rng = np.random.default_rng(seed + 1)
    params = init_params(rng)
    m = {k: np.zeros_like(v) for k, v in params.items()}
    v = {k: np.zeros_like(vv) for k, vv in params.items()}
    beta1, beta2, eps = 0.9, 0.999, 1e-8
    step = 0

    for epoch in range(epochs):
        order = rng.permutation(len(y_train))
        for start in range(0, len(order), batch_size):
            idx = order[start:start + batch_size]
            xb = x_train[idx]
            yb = y_train[idx]
            z1, a1, z2, a2, logits = forward(params, xb)
            probs = softmax(logits)
            n = len(yb)
            dlogits = probs
            dlogits[np.arange(n), yb] -= 1.0
            dlogits /= n

            grads = {}
            grads["w3"] = dlogits.T @ a2
            grads["b3"] = dlogits.sum(axis=0)
            da2 = dlogits @ params["w3"]
            dz2 = da2 * (z2 > 0.0)
            grads["w2"] = dz2.T @ a1
            grads["b2"] = dz2.sum(axis=0)
            da1 = dz2 @ params["w2"]
            dz1 = da1 * (z1 > 0.0)
            grads["w1"] = dz1.T @ xb
            grads["b1"] = dz1.sum(axis=0)

            step += 1
            for k in params:
                m[k] = beta1 * m[k] + (1.0 - beta1) * grads[k]
                v[k] = beta2 * v[k] + (1.0 - beta2) * (grads[k] * grads[k])
                mhat = m[k] / (1.0 - beta1 ** step)
                vhat = v[k] / (1.0 - beta2 ** step)
                params[k] -= lr * mhat / (np.sqrt(vhat) + eps)

        if epoch in {0, epochs - 1} or (epoch + 1) % 10 == 0:
            pred = np.argmax(forward(params, x_train)[-1], axis=1)
            acc = float((pred == y_train).mean())
            print(f"epoch={epoch + 1:03d} train_acc={acc:.4f}")
    return params


def evaluate(params, x, y):
    logits = forward(params, x)[-1]
    probs = softmax(logits)
    pred = np.argmax(probs, axis=1)
    acc = float((pred == y).mean())
    matrix = np.zeros((CLASS_COUNT, CLASS_COUNT), dtype=np.int64)
    for truth, guess in zip(y, pred):
        matrix[truth, guess] += 1
    print(f"validation_accuracy={acc:.4f}")
    print("confusion_matrix rows=true cols=pred")
    print(matrix)
    for i, name in enumerate(CLASS_NAMES):
        denom = max(1, matrix[i].sum())
        print(f"  {name:10s} recall={matrix[i, i] / denom:.4f}")
    return acc


def write_values(f, arr):
    flat = np.asarray(arr, dtype=np.float64).ravel()
    for i in range(0, len(flat), 8):
        f.write(" ".join(f"{v:.17g}" for v in flat[i:i + 8]))
        f.write("\n")


def export_model(path: Path, mean, std, params):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        f.write(MAGIC + "\n")
        f.write(f"{FEATURE_DIM} {H1} {H2} {CLASS_COUNT}\n")
        write_values(f, mean)
        write_values(f, std)
        for name in ("w1", "b1", "w2", "b2", "w3", "b3"):
            write_values(f, params[name])
    print(f"model_written={path}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="models/ai_interference_mlp.model")
    parser.add_argument("--samples-per-class", type=int, default=2500)
    parser.add_argument("--epochs", type=int, default=45)
    parser.add_argument("--batch-size", type=int, default=128)
    parser.add_argument("--learning-rate", type=float, default=0.002)
    parser.add_argument("--seed", type=int, default=20260901)
    args = parser.parse_args()

    x, y = make_dataset(args.samples_per_class, args.seed)
    split = int(len(y) * 0.8)
    x_train_raw, x_val_raw = x[:split], x[split:]
    y_train, y_val = y[:split], y[split:]

    mean = x_train_raw.mean(axis=0)
    std = x_train_raw.std(axis=0)
    std[std < 1e-9] = 1.0
    x_train = (x_train_raw - mean) / std
    x_val = (x_val_raw - mean) / std

    params = train(x_train, y_train, args.seed, args.epochs,
                   args.batch_size, args.learning_rate)
    acc = evaluate(params, x_val, y_val)
    if acc < 0.95:
        raise SystemExit(f"validation accuracy {acc:.4f} below required 0.95")
    export_model(Path(args.output), mean, std, params)


if __name__ == "__main__":
    main()
