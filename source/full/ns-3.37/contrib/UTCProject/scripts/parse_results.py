#!/usr/bin/env python3
"""Parse CLUSP logs and aggregate reproducible experiment results."""
from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
from pathlib import Path
from typing import Any, Iterable

NUMBER = r"[-+]?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?"


def _search(text: str, pattern: str, cast=float, default=None, flags=0):
    match = re.search(pattern, text, flags)
    if not match:
        return default
    try:
        return cast(match.group(1))
    except (ValueError, TypeError):
        return default


def _search_groups(text: str, pattern: str, casts: tuple = (), flags=0):
    match = re.search(pattern, text, flags)
    if not match:
        return None
    values = list(match.groups())
    result = []
    for index, value in enumerate(values):
        cast = casts[index] if index < len(casts) else str
        try:
            result.append(cast(value))
        except (ValueError, TypeError):
            result.append(None)
    return tuple(result)


def parse_log_text(text: str, params: dict[str, Any] | None = None) -> dict[str, Any]:
    params = params or {}
    arq_match = re.search(r"\[BUSINESS ARQ\]\s+([^\r\n]+)", text)
    metrics: dict[str, Any] = {
        "schema_version": "clusp.metrics.1",
        "scenario": params.get("scenario"),
        "scheduler": params.get("scheduler"),
        "seed": params.get("seed"),
        "parameters": params,
    }
    if arq_match:
        metrics["business_arq"] = {name: int(value) for name, value in re.findall(r"(\w+)=(\d+)", arq_match.group(1))}

    scenario = _search(text, r"实验场景:\s*([^|\n]+)", str)
    if scenario:
        metrics["scenario_reported"] = scenario.strip()
    metrics["n_uavs"] = _search(text, r"拓扑:.*节点:\s*(\d+)\s*UAV", int)
    metrics["sim_time_s"] = _search(text, rf"仿真时间:\s*({NUMBER})\s*s", float)
    metrics["seed_reported"] = _search(text, r"随机种子:\s*(\d+)", int)
    metrics["radio_backend"] = _search(text, r"无线后端请求/实际:\s*[^/\n]+/([^\n]+)", str)
    metrics["spectrum_propagation_mode"] = _search(text, r"Spectrum传播模式:\s*([^\n]+)", str)

    throughput = _search_groups(
        text,
        rf"系统提供/有效吞吐量:\s*({NUMBER})/({NUMBER})\s*Mbps",
        (float, float),
    )
    if throughput:
        metrics["offered_throughput_mbps"], metrics["effective_throughput_mbps"] = throughput
    else:
        metrics["effective_throughput_mbps"] = _search(text, rf"总吞吐量:\s*({NUMBER})\s*Mbps", float)

    completion = _search_groups(
        text,
        rf"系统总体完成率/已发送链路送达率:\s*({NUMBER})%/({NUMBER})%",
        (float, float),
    )
    if completion:
        metrics["system_completion_rate_pct"], metrics["sent_delivery_rate_pct"] = completion

    system_counts = _search_groups(
        text,
        r"系统生成/发送/送达/结束待发/队列满丢弃/任务切换丢弃:\s*(\d+)/(\d+)/(\d+)/(\d+)/(\d+)/(\d+)",
        (int, int, int, int, int, int),
    )
    if system_counts:
        keys = ("generated_packets", "sent_packets", "delivered_packets", "final_pending_packets", "queue_full_drops", "task_switch_drops")
        metrics.update(dict(zip(keys, system_counts)))

    latency = _search_groups(
        text,
        rf"全部业务\s+包数=(\d+)\s+平均=({NUMBER})ms\s+P95=({NUMBER})ms\s+P(99(?:\.99)?)=({NUMBER})ms\s+最大=({NUMBER})ms\s+超过100ms=(\d+)",
        (int, float, float, str, float, float, int),
    )
    if latency:
        packets, mean, p95, percentile_label, tail, maximum, over = latency
        metrics.update(latency_packets=packets, latency_mean_ms=mean,
                       latency_p95_ms=p95, latency_max_ms=maximum,
                       latency_over_100ms_packets=over)
        metrics['latency_p99_ms' if percentile_label == '99' else 'latency_p9999_ms'] = tail
    explicit_percentiles = _search_groups(text, rf"\[E2E_PERCENTILES\]\s+samples=\d+ P99=({NUMBER})ms P99\.99=({NUMBER})ms", (float, float))
    if explicit_percentiles:
        metrics['latency_p99_ms'], metrics['latency_p9999_ms'] = explicit_percentiles

    queue_line = _search_groups(
        text,
        rf"中心下行队列:.*结束待发=(\d+).*平均/最大等待=({NUMBER})/({NUMBER})\s*ms",
        (int, float, float),
    )
    if queue_line:
        metrics["downlink_final_pending_packets"], metrics["downlink_wait_mean_ms"], metrics["downlink_wait_max_ms"] = queue_line
    metrics["terminal_oldest_pending_ms"] = _search(text, rf"仿真结束待发队列总包数:\s*\d+，最老待发包等待:\s*({NUMBER})\s*ms", float)
    metrics["downlink_oldest_pending_ms"] = _search(
        text, rf"中心下行最老业务总年龄:\s*({NUMBER})\s*ms", float)
    if metrics["downlink_oldest_pending_ms"] is None:
        metrics["downlink_oldest_pending_ms"] = _search(
            text, rf"中心下行队列最老待发等待:\s*({NUMBER})\s*ms", float)
    metrics["downlink_oldest_queue_wait_ms"] = _search(
        text, rf"中心下行队列最老等待:\s*({NUMBER})\s*ms", float)

    metrics["resource_utilization_pct"] = _search(text, rf"累计可用时隙=\d+\s+利用率=({NUMBER})%", float)
    metrics["resource_shortage_superframes"] = _search(text, r"资源不足超帧次数:\s*(\d+)", int)
    metrics["control_deferred_superframes"] = _search(
        text, r"控制命令轮转延后超帧:\s*(\d+)", int)
    control_deferred = _search_groups(
        text,
        r"控制命令轮转延后超帧:\s*\d+，累计延后命令:\s*(\d+)，单帧峰值延后:\s*(\d+)，轮转超帧:\s*(\d+)",
        (int, int, int),
    )
    if control_deferred:
        (metrics["control_deferred_commands"],
         metrics["control_deferred_peak_per_frame"],
         metrics["control_rotation_superframes"]) = control_deferred
    metrics["control_hard_overflow_superframes"] = _search(
        text, r"控制命令硬溢出超帧:\s*(\d+)", int)
    critical_shortage = _search_groups(text, r"指控/监视最低资源不足超帧:\s*(\d+)/(\d+)", (int, int))
    if critical_shortage:
        metrics["command_minimum_shortage_superframes"], metrics["surveillance_minimum_shortage_superframes"] = critical_shortage
    metrics["command_guarantee_rate_pct"] = _search(text, rf"中心生成的指控保障成功率:\s*({NUMBER})%", float)
    metrics["strict_slot_validation_pct"] = _search(text, rf"中心严格时隙验证:\s*\d+/\d+\s*\(({NUMBER})%\)", float)
    metrics["command_strict_slot_validation_pct"] = _search(text, rf"中心指控时隙验证:\s*\d+/\d+\s*\(({NUMBER})%\)", float)

    command_line = _search_groups(
        text,
        rf"指控任务\s+生成=\d+\s+发送=\d+\s+送达=\d+.*提供/有效吞吐=({NUMBER})/({NUMBER})Mbps\s+总体完成/已发送送达=({NUMBER})/({NUMBER})%",
        (float, float, float, float),
    )
    if command_line:
        (metrics["command_offered_throughput_mbps"], metrics["command_effective_throughput_mbps"],
         metrics["command_completion_rate_pct"], metrics["command_sent_delivery_rate_pct"]) = command_line
    surveillance_line = _search_groups(
        text,
        rf"监视任务\s+生成=\d+\s+发送=\d+\s+送达=\d+.*总体完成/已发送送达=({NUMBER})/({NUMBER})%",
        (float, float),
    )
    if surveillance_line:
        metrics["surveillance_completion_rate_pct"], metrics["surveillance_sent_delivery_rate_pct"] = surveillance_line

    mimo = _search_groups(
        text,
        r"实际MIMO并发对/空间流用户帧:\s*(\d+)/(\d+).*",
        (int, int),
    )
    if mimo:
        metrics["mimo_concurrent_pairs"], metrics["mimo_user_frames"] = mimo
    mimo_air = _search_groups(
        text,
        rf"统一空口口径 单流估算/MIMO实际:\s*(\d+)/(\d+)\s*us，节省=(\d+)\s*us\s*\(({NUMBER})%\)",
        (int, int, int, float),
    )
    if mimo_air:
        metrics["mimo_oma_airtime_us"], metrics["mimo_actual_airtime_us"], metrics["mimo_airtime_saved_us"], metrics["mimo_airtime_saved_pct"] = mimo_air

    noma = _search_groups(text, r"实际NOMA并发对/用户帧:\s*(\d+)/(\d+)", (int, int))
    if noma:
        metrics["noma_concurrent_pairs"], metrics["noma_user_frames"] = noma
    noma_air = _search_groups(
        text,
        rf"统一空口口径 OMA估算/NOMA实际:\s*(\d+)/(\d+)\s*us，节省=(\d+)\s*us\s*\(({NUMBER})%\)",
        (int, int, int, float),
    )
    if noma_air:
        metrics["noma_oma_airtime_us"], metrics["noma_actual_airtime_us"], metrics["noma_airtime_saved_us"], metrics["noma_airtime_saved_pct"] = noma_air

    power = _search_groups(
        text,
        r"\[UAV实际功率\]\s*已接入=(\d+)\s+Low=(\d+)\s+Med=(\d+)\s+High=(\d+)\s+Max=(\d+)",
        (int, int, int, int, int),
    )
    if power:
        joined, low, med, high, maximum = power
        metrics.update({"joined_uavs": joined, "power_low_nodes": low, "power_medium_nodes": med, "power_high_nodes": high, "power_max_nodes": maximum})
        metrics["high_power_use_ratio_pct"] = 100.0 * (high + maximum) / joined if joined else 0.0
    power_adjust = _search_groups(text, r"调整:\s*Up=(\d+),\s*Down=(\d+)", (int, int))
    if power_adjust:
        metrics["power_up_adjustments"], metrics["power_down_adjustments"] = power_adjust

    switch_line = re.search(r"频段切换次数:\s*([^\n]+)", text)
    if switch_line:
        counts = [int(value) for value in re.findall(r"=(\d+)", switch_line.group(1))]
        metrics["band_switch_count"] = sum(counts)

    metrics["wall_clock_s"] = _search(text, rf"墙钟运行时间:\s*({NUMBER})\s*s", float)
    not_delivered = _search(
        text, rf"未最终送达率（旧口径）:\s*({NUMBER})\s*%", float)
    if not_delivered is None:
        # Historical-log compatibility; the old label mixed pending and drops.
        not_delivered = _search(text, rf"丢包率:\s*({NUMBER})\s*%", float)
    metrics["not_finally_delivered_rate_pct"] = not_delivered
    metrics["loss_rate_pct"] = not_delivered
    metrics["explicit_drop_rate_pct"] = _search(
        text, rf"明确丢弃率:\s*({NUMBER})\s*%", float)
    metrics["edf_deadline_missed_packets"] = _search(text, r"中心转发端到端.*按时/超时=\d+/(\d+)", int)
    metrics["decrypt_plaintext_failures"] = _search(text, r"解密后明文验证成功/失败:\s*\d+/(\d+)", int)
    metrics["uav_local_path_decisions"] = _search(text, r"本地路径/寻址决策:\s*(\d+)", int)
    metrics["center_direct_uav_memory_reads"] = _search(text, r"中心直接读取UAV内存:\s*(\d+)", int)
    metrics["prediction_accounting_consistent"] = "预测验证样本:" in text and "对账=" in text and "(一致)" in text
    metrics["mimo_accounting_consistent"] = "MIMO回退对账:" in text and "(一致)" in text
    metrics["noma_accounting_consistent"] = "OMA回退对账:" in text and "(一致)" in text

    dqn = _search_groups(
        text,
        r"\[DQN_ACCEPTANCE\]\s*mode=(\w+)\s+pass=(true|false)\s+load=(\d+)/(\d+)\s+network=(\d+)\s+exploration=(\d+)\s+training=(\d+)\s+expertTraining=(\d+)\s+replay=(\d+)\s+transitions=(\d+)\s+save=(\d+)/(\d+)\s+unsafeExecuted=(\d+)\s+inferenceMutation=(\d+)",
        (str, str, int, int, int, int, int, int, int, int, int, int, int, int),
    )
    if dqn:
        (mode, passed, load_success, load_attempts, network, exploration, training,
         expert_training, replay, transitions, save_success, save_attempts,
         unsafe, mutation) = dqn
        metrics.update({
            "dqn_mode": mode,
            "dqn_acceptance_pass": passed == "true",
            "dqn_model_load_success": load_success,
            "dqn_model_load_attempts": load_attempts,
            "dqn_network_decisions": network,
            "dqn_exploration_decisions": exploration,
            "dqn_training_steps": training,
            "dqn_expert_training_steps": expert_training,
            "dqn_replay_size": replay,
            "dqn_transitions": transitions,
            "dqn_model_save_success": save_success,
            "dqn_model_save_attempts": save_attempts,
            "dqn_unsafe_executed_actions": unsafe,
            "dqn_inference_mutation_violations": mutation,
        })
    inference_time = _search_groups(
        text,
        rf"中心单次DQN推理耗时 平均/最大=({NUMBER})/({NUMBER})\s*us",
        (float, float),
    )
    if inference_time:
        metrics["dqn_inference_mean_us"], metrics["dqn_inference_max_us"] = inference_time
    metrics["dqn_critical_safety_rate_pct"] = _search(text, rf"关键任务安全决策:\s*\d+/\d+\s*\(({NUMBER})%\)", float)

    metrics["simulation_completed"] = "仿真完成!" in text
    metrics["throughput_target_pass"] = (metrics.get("effective_throughput_mbps") or 0.0) >= 100.0
    metrics["latency_target_pass"] = (metrics.get("latency_over_100ms_packets") == 0)
    return metrics


def flatten(data: dict[str, Any], prefix: str = "") -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in data.items():
        name = f"{prefix}.{key}" if prefix else key
        if isinstance(value, dict):
            result.update(flatten(value, name))
        elif isinstance(value, (list, tuple)):
            result[name] = json.dumps(value, ensure_ascii=False)
        else:
            result[name] = value
    return result


def write_metrics(metrics: dict[str, Any], json_path: Path, csv_path: Path) -> None:
    json_path.parent.mkdir(parents=True, exist_ok=True)
    json_path.write_text(json.dumps(metrics, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    row = flatten(metrics)
    with csv_path.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=sorted(row))
        writer.writeheader()
        writer.writerow(row)


def percentile(values: list[float], p: float) -> float:
    if not values:
        return math.nan
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = (len(ordered) - 1) * p
    lower = math.floor(position)
    upper = math.ceil(position)
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def aggregate(root: Path, output_json: Path, output_csv: Path, group_by: list[str]) -> dict[str, Any]:
    records: list[dict[str, Any]] = []
    for path in sorted(root.rglob("metrics.json")):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            continue
        data["metrics_path"] = str(path)
        records.append(data)

    groups: dict[tuple[Any, ...], list[dict[str, Any]]] = {}
    for record in records:
        key = tuple(record.get(name) for name in group_by)
        groups.setdefault(key, []).append(record)

    numeric_keys = sorted({
        key for record in records for key, value in record.items()
        if isinstance(value, (int, float)) and not isinstance(value, bool)
    })
    rows: list[dict[str, Any]] = []
    for group_key, group_records in sorted(groups.items(), key=lambda item: tuple(str(v) for v in item[0])):
        row: dict[str, Any] = {name: value for name, value in zip(group_by, group_key)}
        row["run_count"] = len(group_records)
        for metric in numeric_keys:
            values = [float(record[metric]) for record in group_records if isinstance(record.get(metric), (int, float)) and not isinstance(record.get(metric), bool)]
            if not values:
                continue
            row[f"{metric}.mean"] = statistics.fmean(values)
            row[f"{metric}.std"] = statistics.stdev(values) if len(values) > 1 else 0.0
            row[f"{metric}.min"] = min(values)
            row[f"{metric}.max"] = max(values)
            row[f"{metric}.p95"] = percentile(values, 0.95)
            row[f"{metric}.p99"] = percentile(values, 0.99)
        rows.append(row)

    boundaries = compute_capacity_boundaries(records)
    payload = {"schema_version": "clusp.aggregate.1", "group_by": group_by, "run_count": len(records), "groups": rows, "capacity_boundaries": boundaries}
    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_json.write_text(json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    fieldnames = sorted({key for row in rows for key in row})
    with output_csv.open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return payload


def compute_capacity_boundaries(records: Iterable[dict[str, Any]]) -> dict[str, Any]:
    """Compute boundaries from multi-seed means, while requiring zero deadline
    violations in every available seed for the 100 ms boundary.
    """
    capacity = [record for record in records if (record.get("parameters") or {}).get("suite") == "capacity"]
    cells: dict[tuple[Any, Any, int, float], list[dict[str, Any]]] = {}
    for record in capacity:
        params = record.get("parameters") or {}
        phy = params.get("phy_mode")
        scheduler = record.get("scheduler") or params.get("scheduler")
        nodes = int(record.get("n_uavs") or params.get("n_uavs") or 0)
        load = float(params.get("load_multiplier") or 0)
        if phy is None or scheduler is None or nodes <= 0:
            continue
        cells.setdefault((phy, scheduler, nodes, load), []).append(record)

    summarized = []
    for (phy, scheduler, nodes, load), values in sorted(cells.items(), key=lambda item: str(item[0])):
        throughputs = [float(v["effective_throughput_mbps"]) for v in values if v.get("effective_throughput_mbps") is not None]
        timeout_counts = [int(v["latency_over_100ms_packets"]) for v in values if v.get("latency_over_100ms_packets") is not None]
        summarized.append({
            "phy_mode": phy,
            "scheduler": scheduler,
            "n_uavs": nodes,
            "load_multiplier": load,
            "seed_count": len(values),
            "effective_throughput_mean_mbps": statistics.fmean(throughputs) if throughputs else None,
            "all_seeds_zero_over_100ms": bool(timeout_counts) and all(value == 0 for value in timeout_counts),
        })

    node_boundaries = []
    node_groups: dict[tuple[Any, Any, float], list[dict[str, Any]]] = {}
    for cell in summarized:
        node_groups.setdefault((cell["phy_mode"], cell["scheduler"], cell["load_multiplier"]), []).append(cell)
    for (phy, scheduler, load), values in sorted(node_groups.items(), key=lambda item: str(item[0])):
        passing = [v["n_uavs"] for v in values if (v["effective_throughput_mean_mbps"] or 0.0) >= 100.0]
        node_boundaries.append({
            "phy_mode": phy,
            "scheduler": scheduler,
            "load_multiplier": load,
            "max_nodes_at_100mbps_mean": max(passing) if passing else None,
        })

    load_boundaries = []
    load_groups: dict[tuple[Any, Any, int], list[dict[str, Any]]] = {}
    for cell in summarized:
        load_groups.setdefault((cell["phy_mode"], cell["scheduler"], cell["n_uavs"]), []).append(cell)
    for (phy, scheduler, nodes), values in sorted(load_groups.items(), key=lambda item: str(item[0])):
        passing = [v["load_multiplier"] for v in values if v["all_seeds_zero_over_100ms"]]
        load_boundaries.append({
            "phy_mode": phy,
            "scheduler": scheduler,
            "n_uavs": nodes,
            "max_load_with_zero_over_100ms_all_seeds": max(passing) if passing else None,
        })
    return {
        "cell_count": len(summarized),
        "node_boundaries": node_boundaries,
        "load_boundaries": load_boundaries,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", nargs="?", type=Path, help="single run log")
    parser.add_argument("--params", type=Path, help="params.json for the run")
    parser.add_argument("--output-json", type=Path)
    parser.add_argument("--output-csv", type=Path)
    parser.add_argument("--aggregate-root", type=Path)
    parser.add_argument("--group-by", default="scenario,scheduler", help="comma-separated aggregation keys")
    args = parser.parse_args()

    if args.aggregate_root:
        output_json = args.output_json or args.aggregate_root / "clusp_summary.json"
        output_csv = args.output_csv or args.aggregate_root / "clusp_summary.csv"
        aggregate(args.aggregate_root, output_json, output_csv, [item.strip() for item in args.group_by.split(",") if item.strip()])
        return 0

    if not args.log:
        parser.error("log is required unless --aggregate-root is used")
    params = {}
    if args.params and args.params.exists():
        params = json.loads(args.params.read_text(encoding="utf-8"))
    text = args.log.read_text(encoding="utf-8", errors="replace")
    metrics = parse_log_text(text, params)
    output_json = args.output_json or args.log.with_name("metrics.json")
    output_csv = args.output_csv or args.log.with_name("metrics.csv")
    write_metrics(metrics, output_json, output_csv)
    print(json.dumps(metrics, ensure_ascii=False, indent=2, sort_keys=True))
    return 0 if metrics.get("simulation_completed") else 2


if __name__ == "__main__":
    raise SystemExit(main())
