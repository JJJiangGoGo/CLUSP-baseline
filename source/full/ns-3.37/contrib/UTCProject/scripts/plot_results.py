#!/usr/bin/env python3
"""Generate report-ready CLUSP figures from parsed metrics.json files."""
from __future__ import annotations

import argparse
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path
from typing import Any, Iterable

import matplotlib.pyplot as plt


def load_records(root: Path) -> list[dict[str, Any]]:
    records = []
    for path in sorted(root.rglob("metrics.json")):
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        if not record.get("simulation_completed"):
            continue
        record["_path"] = str(path)
        records.append(record)
    return records


def p(record: dict[str, Any], name: str, default=None):
    return (record.get("parameters") or {}).get(name, default)


def mean(values: Iterable[float]) -> float:
    items = list(values)
    return statistics.fmean(items) if items else math.nan


def save(fig, output_dir: Path, stem: str) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    fig.tight_layout()
    fig.savefig(output_dir / f"{stem}.png", dpi=180, bbox_inches="tight")
    fig.savefig(output_dir / f"{stem}.svg", bbox_inches="tight")
    plt.close(fig)


def plot_capacity_throughput(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "capacity" and float(p(r, "load_multiplier", -1)) == 1]
    groups: dict[tuple[str, str], dict[int, list[float]]] = defaultdict(lambda: defaultdict(list))
    for r in selected:
        value = r.get("effective_throughput_mbps")
        if value is None:
            continue
        groups[(str(p(r, "phy_mode")), str(r.get("scheduler") or p(r, "scheduler")))][int(r.get("n_uavs") or p(r, "n_uavs", 0))].append(float(value))
    if not groups:
        return False
    fig, ax = plt.subplots()
    for label, points in sorted(groups.items()):
        xs = sorted(points)
        ys = [mean(points[x]) for x in xs]
        ax.plot(xs, ys, marker="o", label=f"{label[0]} / {label[1]}")
    ax.axhline(100.0, linestyle="--", linewidth=1, label="100 Mbps target")
    ax.set_xlabel("UAV nodes")
    ax.set_ylabel("Effective throughput (Mbps)")
    ax.set_title("Capacity scan: throughput at load multiplier 1")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize="small")
    save(fig, output_dir, "capacity_throughput_vs_nodes")
    return True


def plot_capacity_latency(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "capacity" and int(r.get("n_uavs") or p(r, "n_uavs", 0)) == 200]
    groups: dict[tuple[str, str], dict[float, list[float]]] = defaultdict(lambda: defaultdict(list))
    for r in selected:
        value = r.get("latency_p99_ms")
        if value is None:
            continue
        groups[(str(p(r, "phy_mode")), str(r.get("scheduler") or p(r, "scheduler")))][float(p(r, "load_multiplier", 0))].append(float(value))
    if not groups:
        return False
    fig, ax = plt.subplots()
    for label, points in sorted(groups.items()):
        xs = sorted(points)
        ys = [mean(points[x]) for x in xs]
        ax.plot(xs, ys, marker="o", label=f"{label[0]} / {label[1]}")
    ax.axhline(100.0, linestyle="--", linewidth=1, label="100 ms target")
    ax.set_xlabel("Ordinary-traffic load multiplier")
    ax.set_ylabel("P99 end-to-end latency (ms)")
    ax.set_title("Capacity scan: P99 latency at 200 UAVs")
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize="small")
    save(fig, output_dir, "capacity_p99_latency_vs_load")
    return True


def plot_capacity_boundaries(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "capacity"]
    groups: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
    for r in selected:
        groups[(str(p(r, "phy_mode")), str(r.get("scheduler") or p(r, "scheduler")))].append(r)
    rows = []
    for key, values in sorted(groups.items()):
        nodes = [int(r.get("n_uavs") or 0) for r in values if float(r.get("effective_throughput_mbps") or 0) >= 100.0]
        loads = [float(p(r, "load_multiplier", 0)) for r in values if r.get("latency_over_100ms_packets") == 0]
        rows.append((f"{key[0]}\n{key[1]}", max(nodes) if nodes else 0, max(loads) if loads else 0))
    if not rows:
        return False
    fig, ax = plt.subplots()
    labels = [row[0] for row in rows]
    values = [row[1] for row in rows]
    ax.bar(labels, values)
    ax.set_ylabel("Maximum UAV nodes meeting ≥100 Mbps")
    ax.set_title("100 Mbps capacity boundary")
    ax.tick_params(axis="x", labelrotation=45)
    save(fig, output_dir, "capacity_boundary_100mbps")

    fig, ax = plt.subplots()
    values = [row[2] for row in rows]
    ax.bar(labels, values)
    ax.set_ylabel("Maximum load multiplier with zero >100 ms packets")
    ax.set_title("100 ms latency boundary")
    ax.tick_params(axis="x", labelrotation=45)
    save(fig, output_dir, "capacity_boundary_100ms")
    return True


def plot_ablation(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "ablation"]
    baseline = [r for r in selected if p(r, "scenario") == "ablation_baseline_all_enabled" or r.get("scenario") == "ablation_baseline_all_enabled"]
    if not selected or not baseline:
        return False
    base_by_seed = {int(r.get("seed") or p(r, "seed", 0)): r for r in baseline}
    deltas: dict[str, list[float]] = defaultdict(list)
    delay_deltas: dict[str, list[float]] = defaultdict(list)
    for r in selected:
        scenario = str(r.get("scenario") or p(r, "scenario"))
        if scenario == "ablation_baseline_all_enabled":
            continue
        seed = int(r.get("seed") or p(r, "seed", 0))
        base = base_by_seed.get(seed)
        if not base:
            continue
        if r.get("effective_throughput_mbps") is not None and base.get("effective_throughput_mbps") is not None:
            deltas[scenario].append(float(r["effective_throughput_mbps"]) - float(base["effective_throughput_mbps"]))
        if r.get("latency_p99_ms") is not None and base.get("latency_p99_ms") is not None:
            delay_deltas[scenario].append(float(r["latency_p99_ms"]) - float(base["latency_p99_ms"]))
    if deltas:
        fig, ax = plt.subplots()
        labels = sorted(deltas)
        ax.bar([x.replace("ablation_without_", "") for x in labels], [mean(deltas[x]) for x in labels])
        ax.axhline(0.0, linewidth=1)
        ax.set_ylabel("Effective-throughput change (Mbps)")
        ax.set_title("Ablation impact relative to all-enabled baseline")
        ax.tick_params(axis="x", labelrotation=55)
        save(fig, output_dir, "ablation_throughput_delta")
    if delay_deltas:
        fig, ax = plt.subplots()
        labels = sorted(delay_deltas)
        ax.bar([x.replace("ablation_without_", "") for x in labels], [mean(delay_deltas[x]) for x in labels])
        ax.axhline(0.0, linewidth=1)
        ax.set_ylabel("P99-latency change (ms)")
        ax.set_title("Ablation latency impact relative to all-enabled baseline")
        ax.tick_params(axis="x", labelrotation=55)
        save(fig, output_dir, "ablation_p99_latency_delta")
    return bool(deltas or delay_deltas)


def plot_stress(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "stress"]
    groups: dict[str, list[float]] = defaultdict(list)
    timeout_groups: dict[str, list[float]] = defaultdict(list)
    for r in selected:
        scenario = str(r.get("scenario") or p(r, "scenario"))
        if r.get("effective_throughput_mbps") is not None:
            groups[scenario].append(float(r["effective_throughput_mbps"]))
        if r.get("latency_over_100ms_packets") is not None:
            timeout_groups[scenario].append(float(r["latency_over_100ms_packets"]))
    if not groups:
        return False
    labels = sorted(groups)
    fig, ax = plt.subplots()
    ax.bar([x.replace("stress_", "") for x in labels], [mean(groups[x]) for x in labels])
    ax.axhline(100.0, linestyle="--", linewidth=1)
    ax.set_ylabel("Effective throughput (Mbps)")
    ax.set_title("Stress experiments")
    ax.tick_params(axis="x", labelrotation=65)
    save(fig, output_dir, "stress_effective_throughput")
    if timeout_groups:
        labels = sorted(timeout_groups)
        fig, ax = plt.subplots()
        ax.bar([x.replace("stress_", "") for x in labels], [mean(timeout_groups[x]) for x in labels])
        ax.set_ylabel("Packets exceeding 100 ms")
        ax.set_title("Stress experiments: deadline violations")
        ax.tick_params(axis="x", labelrotation=65)
        save(fig, output_dir, "stress_packets_over_100ms")
    return True


def plot_dqn_comparison(records: list[dict[str, Any]], output_dir: Path) -> bool:
    selected = [r for r in records if p(r, "suite") == "dqn_acceptance"]
    groups: dict[str, list[float]] = defaultdict(list)
    for r in selected:
        scenario = str(r.get("scenario") or p(r, "scenario"))
        if r.get("effective_throughput_mbps") is not None:
            groups[scenario].append(float(r["effective_throughput_mbps"]))
    if not groups:
        return False
    labels = sorted(groups)
    fig, ax = plt.subplots()
    ax.bar(labels, [mean(groups[x]) for x in labels])
    ax.set_ylabel("Effective throughput (Mbps)")
    ax.set_title("Rule, DQN training and fixed-model inference comparison")
    ax.tick_params(axis="x", labelrotation=55)
    save(fig, output_dir, "dqn_mode_throughput_comparison")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results-root", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    args = parser.parse_args()
    output = args.output_dir or args.results_root / "figures"
    records = load_records(args.results_root)
    generators = (
        plot_capacity_throughput,
        plot_capacity_latency,
        plot_capacity_boundaries,
        plot_ablation,
        plot_stress,
        plot_dqn_comparison,
    )
    produced = sum(bool(generator(records, output)) for generator in generators)
    manifest = {
        "record_count": len(records),
        "figure_groups_produced": produced,
        "output_directory": str(output.resolve()),
        "note": "No figures are fabricated when matching real metrics are absent.",
    }
    output.mkdir(parents=True, exist_ok=True)
    (output / "figure_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(manifest, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
