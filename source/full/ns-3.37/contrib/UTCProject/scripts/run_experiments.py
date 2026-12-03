#!/usr/bin/env python3
"""Generate, run and resume the CLUSP final-evaluation matrix.

The script never reuses a result directory for different parameters.  Every run
stores its command, parameters, source identity, log, parsed metrics and status.
By default it only materializes the manifest and runnable shell script; pass
--execute to invoke ns-3 sequentially.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime as dt
import hashlib
import json
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Iterable

SEEDS = (12345, 23456, 34567, 45678, 56789)
NODES = (50, 100, 200, 300, 400)
LOADS = (1, 3, 5, 8, 10)
PHY_MODES = ("oma", "noma", "mimo", "mimo_noma")
CAPACITY_SCHEDULERS = ("rule", "dqn_inference")

PROJECT_ROOT = Path(__file__).resolve().parents[1]
PARSER = PROJECT_ROOT / "scripts" / "parse_results.py"


@dataclasses.dataclass(frozen=True)
class Experiment:
    suite: str
    scenario: str
    scheduler: str
    seed: int
    n_uavs: int = 200
    sim_time_s: float = 10.0
    load_multiplier: float = 3.0
    phy_mode: str = "mimo_noma"
    predictive_stress: bool = False
    extra_args: tuple[tuple[str, Any], ...] = ()
    model_profile: str = "normal"

    def key(self) -> str:
        return "/".join((self.suite, self.scenario, self.scheduler, f"seed_{self.seed}"))

    def params(self) -> dict[str, Any]:
        return {
            "schema_version": "clusp.experiment.1",
            "suite": self.suite,
            "scenario": self.scenario,
            "scheduler": self.scheduler,
            "seed": self.seed,
            "n_uavs": self.n_uavs,
            "sim_time_s": self.sim_time_s,
            "load_multiplier": self.load_multiplier,
            "phy_mode": self.phy_mode,
            "predictive_stress": self.predictive_stress,
            "model_profile": self.model_profile,
            "extra_args": dict(self.extra_args),
        }


def slug(value: Any) -> str:
    text = str(value).strip().lower()
    return "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in text).strip("_") or "run"


def phy_args(mode: str) -> dict[str, Any]:
    mapping = {
        "oma": {"enableMimo": 0, "enableNoma": 0},
        "noma": {"enableMimo": 0, "enableNoma": 1},
        "mimo": {"enableMimo": 1, "enableNoma": 0},
        "mimo_noma": {"enableMimo": 1, "enableNoma": 1},
    }
    if mode not in mapping:
        raise ValueError(f"unknown phy mode: {mode}")
    return dict(mapping[mode])


def scheduler_args(exp: Experiment, model_path: Path) -> dict[str, Any]:
    if exp.scheduler in {"rule", "predictive_rule"}:
        return {
            "enableDqn": 0,
            "dqnMode": "rule",
            "dqnLoadModel": 0,
            "dqnSaveModel": 0,
            "dqnModelPath": model_path,
        }
    if exp.scheduler in {"dqn_train", "predictive_dqn_train"}:
        return {
            "enableDqn": 1,
            "dqnMode": "train",
            "dqnEpsilon": 0.05,
            "dqnLoadModel": 0,
            "dqnSaveModel": 1,
            "dqnModelPath": model_path,
        }
    if exp.scheduler in {"dqn_inference", "predictive_dqn_inference"}:
        return {
            "enableDqn": 1,
            "dqnMode": "inference",
            "dqnEpsilon": 0.0,
            "dqnLoadModel": 1,
            "dqnSaveModel": 0,
            "dqnModelPath": model_path,
        }
    raise ValueError(f"unknown scheduler: {exp.scheduler}")


def model_path_for(exp: Experiment, project_root: Path) -> Path:
    profile = slug(exp.model_profile)
    return (project_root / "models" / f"dqn_{profile}_seed{exp.seed}.model").resolve()


def result_dir_for(exp: Experiment, results_root: Path) -> Path:
    return results_root / slug(exp.scenario) / slug(exp.scheduler) / f"seed_{exp.seed}"


def ns3_arguments(exp: Experiment, project_root: Path) -> list[str]:
    model_path = model_path_for(exp, project_root)
    args: dict[str, Any] = {
        "nUavs": exp.n_uavs,
        "simTime": exp.sim_time_s,
        "errorRate": 0.01,
        "centerTrafficRatio": 0.30,
        "seed": exp.seed,
        "radioMode": "spectrum",
        "spectrumPropagationMode": "targeted",
        "loadSurgeMultiplier": exp.load_multiplier,
        "scenarioName": exp.scenario,
        "enablePredictiveHealing": 1,
        "predictionLookAheadMs": 200,
        "predictionHistoryWindow": 12,
        "predictiveStress": int(exp.predictive_stress),
        "enableLatencyGuard": 1,
        "enableEdf": 1,
        "enableCriticalReservation": 1,
        "enableDynamicPower": 1,
        "enableMcsAdaptive": 1,
        "enableInterferenceBer": 0,
        "enableDsss": 0,
    }
    args.update(phy_args(exp.phy_mode))
    args.update(scheduler_args(exp, model_path))
    args.update(dict(exp.extra_args))
    rendered: list[str] = []
    for key, value in args.items():
        rendered.extend((f"--{key}", str(value)))
    return rendered


def ns3_command(exp: Experiment, ns3_root: Path, project_root: Path) -> list[str]:
    run_spec = "scratch/utc-sim " + " ".join(shlex.quote(item) for item in ns3_arguments(exp, project_root))
    return [str(ns3_root / "ns3"), "run", run_spec]


def shell_command(command: list[str], cwd: Path, log_path: Path) -> str:
    return f"cd {shlex.quote(str(cwd))} && {shlex.join(command)} 2>&1 | tee {shlex.quote(str(log_path))}"


def source_identity(project_root: Path) -> dict[str, Any]:
    files = sorted(
        path for path in project_root.rglob("*")
        if path.is_file()
        and ".git" not in path.parts
        and "results" not in path.parts
        and path.name not in {"source_manifest.json"}
        and path.suffix not in {".pyc", ".model"}
    )
    digest = hashlib.sha256()
    entries = []
    for path in files:
        relative = path.relative_to(project_root).as_posix()
        content = path.read_bytes()
        file_hash = hashlib.sha256(content).hexdigest()
        digest.update(relative.encode("utf-8"))
        digest.update(b"\0")
        digest.update(file_hash.encode("ascii"))
        digest.update(b"\n")
        entries.append({"path": relative, "sha256": file_hash, "bytes": len(content)})
    git_commit = None
    try:
        result = subprocess.run(
            ["git", "-C", str(project_root), "rev-parse", "HEAD"],
            check=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
        git_commit = result.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        pass
    return {
        "schema_version": "clusp.source.1",
        "project_root": str(project_root.resolve()),
        "project_sha256": digest.hexdigest(),
        "git_commit": git_commit,
        "files": entries,
    }


def dqn_acceptance_matrix(seeds: Iterable[int], sim_time: float) -> list[Experiment]:
    runs: list[Experiment] = []
    for seed in seeds:
        # Training precedes inference in sort order by scenario prefix.
        runs.extend([
            Experiment("dqn_acceptance", "01_normal_rule", "rule", seed, sim_time_s=sim_time, predictive_stress=False),
            Experiment("dqn_acceptance", "02_normal_dqn_train", "dqn_train", seed, sim_time_s=sim_time, predictive_stress=False, model_profile="normal"),
            Experiment("dqn_acceptance", "03_normal_dqn_inference", "dqn_inference", seed, sim_time_s=sim_time, predictive_stress=False, model_profile="normal"),
            Experiment("dqn_acceptance", "04_stress_predictive_rule", "predictive_rule", seed, sim_time_s=sim_time, predictive_stress=True, model_profile="stress"),
            Experiment("dqn_acceptance", "05_stress_dqn_train", "predictive_dqn_train", seed, sim_time_s=sim_time, predictive_stress=True, model_profile="stress"),
            Experiment("dqn_acceptance", "06_stress_dqn_inference", "predictive_dqn_inference", seed, sim_time_s=sim_time, predictive_stress=True, model_profile="stress"),
        ])
    return runs


def capacity_matrix(seeds: Iterable[int], sim_time: float) -> list[Experiment]:
    runs = []
    for nodes in NODES:
        for load in LOADS:
            for phy in PHY_MODES:
                for scheduler in CAPACITY_SCHEDULERS:
                    for seed in seeds:
                        scenario = f"capacity_n{nodes}_load{load}_{phy}"
                        runs.append(Experiment(
                            "capacity", scenario, scheduler, seed,
                            n_uavs=nodes, sim_time_s=sim_time,
                            load_multiplier=load, phy_mode=phy,
                            model_profile="normal",
                        ))
    return runs


def ablation_matrix(seeds: Iterable[int], sim_time: float) -> list[Experiment]:
    # A common 0 dB interference window makes the DSSS ablation observable;
    # every variant keeps the same offered load and interference realization.
    common = {"enableInterferenceBer": 1, "interferenceJsrDb": 0, "enableDsss": 1}
    variants: list[tuple[str, str, dict[str, Any]]] = [
        ("baseline_all_enabled", "dqn_inference", {}),
        ("without_dqn", "rule", {}),
        ("without_predictive_healing", "dqn_inference", {"enablePredictiveHealing": 0}),
        ("without_edf", "dqn_inference", {"enableEdf": 0}),
        ("without_latency_guard", "dqn_inference", {"enableLatencyGuard": 0}),
        ("without_dsss", "dqn_inference", {"enableDsss": 0}),
        ("without_noma", "dqn_inference", {"enableNoma": 0}),
        ("without_mimo", "dqn_inference", {"enableMimo": 0}),
        ("without_critical_reservation", "dqn_inference", {"enableCriticalReservation": 0}),
        ("without_dynamic_power", "dqn_inference", {"enableDynamicPower": 0}),
        ("without_mcs_adaptive", "dqn_inference", {"enableMcsAdaptive": 0}),
    ]
    runs = []
    for seed in seeds:
        for name, scheduler, overrides in variants:
            extras = dict(common)
            extras.update(overrides)
            runs.append(Experiment(
                "ablation", f"ablation_{name}", scheduler, seed,
                n_uavs=200, sim_time_s=sim_time, load_multiplier=3,
                phy_mode="mimo_noma", extra_args=tuple(extras.items()),
                model_profile="normal",
            ))
    return runs


def stress_matrix(seeds: Iterable[int], sim_time: float) -> list[Experiment]:
    variants: list[tuple[str, dict[str, Any], bool]] = [
        ("predictive_snr_degradation", {}, True),
        ("interference_0db_with_dsss", {
            "enableInterferenceBer": 1, "interferenceJsrDb": 0,
            "enableDsss": 1, "dsssSpreadingFactor": 16,
        }, False),
        ("mimo_high_correlation", {"mimoCorrelationStress": 1}, False),
        ("mimo_csi_error_0p10", {"mimoChannelEstimationError": 0.10}, False),
        ("mimo_csi_error_0p20", {"mimoChannelEstimationError": 0.20}, False),
        ("noma_residual_sic_0p01", {"nomaResidualSic": 0.01}, False),
        ("noma_residual_sic_0p10", {"nomaResidualSic": 0.10}, False),
        ("noma_residual_sic_0p20", {"nomaResidualSic": 0.20}, False),
        ("ordinary_load_surge_x10", {"loadSurgeMultiplier": 10}, False),
        ("center_downlink_queue_pressure", {"downlinkRateMbps": 100}, False),
        ("high_band_link_degradation", {"mmWaveDegradationDb": 8, "terahertzDegradationDb": 12}, False),
        ("multi_node_simultaneous_healing", {"predictiveStress": 1}, True),
    ]
    runs = []
    for seed in seeds:
        for name, extras, predictive in variants:
            load = float(extras.get("loadSurgeMultiplier", 3))
            runs.append(Experiment(
                "stress", f"stress_{name}", "predictive_dqn_inference", seed,
                n_uavs=200, sim_time_s=sim_time, load_multiplier=load,
                phy_mode="mimo_noma", predictive_stress=predictive,
                extra_args=tuple(extras.items()), model_profile="stress",
            ))
    return runs


def build_matrix(suite: str, seeds: Iterable[int], sim_time: float) -> list[Experiment]:
    builders = {
        "dqn_acceptance": dqn_acceptance_matrix,
        "capacity": capacity_matrix,
        "ablation": ablation_matrix,
        "stress": stress_matrix,
    }
    if suite == "all":
        result: list[Experiment] = []
        for name in builders:
            result.extend(builders[name](seeds, sim_time))
        return result
    return builders[suite](seeds, sim_time)


def write_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def is_complete(run_dir: Path) -> bool:
    status_path = run_dir / "status.json"
    metrics_path = run_dir / "metrics.json"
    if not status_path.exists() or not metrics_path.exists():
        return False
    try:
        status = json.loads(status_path.read_text(encoding="utf-8"))
        metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return False
    return status.get("state") == "completed" and status.get("return_code") == 0 and metrics.get("simulation_completed") is True


def materialize(exp: Experiment, ns3_root: Path, project_root: Path, results_root: Path, identity: dict[str, Any]) -> tuple[Path, list[str]]:
    run_dir = result_dir_for(exp, results_root)
    run_dir.mkdir(parents=True, exist_ok=True)
    params = exp.params()
    params.update({
        "result_directory": str(run_dir.resolve()),
        "model_path": str(model_path_for(exp, project_root)),
        "ns3_root": str(ns3_root.resolve()),
        "project_root": str(project_root.resolve()),
        "source_sha256": identity["project_sha256"],
        "git_commit": identity.get("git_commit"),
    })
    command = ns3_command(exp, ns3_root, project_root)
    write_json(run_dir / "params.json", params)
    write_json(run_dir / "source_manifest.json", identity)
    (run_dir / "command.txt").write_text(shell_command(command, ns3_root, run_dir / "run.log") + "\n", encoding="utf-8")
    return run_dir, command


def execute_one(exp: Experiment, run_dir: Path, command: list[str], ns3_root: Path,
                project_root: Path, resume: bool) -> int:
    if resume and is_complete(run_dir):
        print(f"[SKIP completed] {exp.key()}")
        return 0
    model_path = model_path_for(exp, project_root)
    if "inference" in exp.scheduler and not model_path.exists():
        write_json(run_dir / "status.json", {
            "state": "blocked", "reason": "model_missing",
            "model_path": str(model_path), "return_code": None,
            "updated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
        })
        print(f"[BLOCKED model missing] {model_path}", file=sys.stderr)
        return 20
    started = dt.datetime.now(dt.timezone.utc)
    write_json(run_dir / "status.json", {
        "state": "running", "started_at": started.isoformat(),
        "pid": os.getpid(), "return_code": None,
    })
    wall_start = time.monotonic()
    with (run_dir / "run.log").open("w", encoding="utf-8") as log:
        process = subprocess.run(command, cwd=ns3_root, stdout=log, stderr=subprocess.STDOUT, text=True)
    wall_seconds = time.monotonic() - wall_start
    parse_command = [
        sys.executable, str(PARSER), str(run_dir / "run.log"),
        "--params", str(run_dir / "params.json"),
        "--output-json", str(run_dir / "metrics.json"),
        "--output-csv", str(run_dir / "metrics.csv"),
    ]
    parsed = subprocess.run(parse_command, cwd=project_root,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True)
    (run_dir / "parse.log").write_text(parsed.stdout, encoding="utf-8")
    return_code = process.returncode if process.returncode != 0 else parsed.returncode
    state = "completed" if return_code == 0 else "failed"
    write_json(run_dir / "status.json", {
        "state": state,
        "started_at": started.isoformat(),
        "finished_at": dt.datetime.now(dt.timezone.utc).isoformat(),
        "wall_clock_runner_s": wall_seconds,
        "simulation_return_code": process.returncode,
        "parser_return_code": parsed.returncode,
        "return_code": return_code,
    })
    print(f"[{state.upper()} rc={return_code}] {exp.key()}")
    return return_code


def write_generated_shell(entries: list[tuple[Experiment, Path, list[str]]], ns3_root: Path, output: Path) -> None:
    lines = [
        "#!/usr/bin/env bash",
        "set -uo pipefail",
        "FAILED=0",
        "",
    ]
    for exp, run_dir, command in entries:
        status = run_dir / "status.json"
        metrics = run_dir / "metrics.json"
        parser_cmd = [
            "python3", str(PARSER), str(run_dir / "run.log"),
            "--params", str(run_dir / "params.json"),
            "--output-json", str(metrics), "--output-csv", str(run_dir / "metrics.csv"),
        ]
        lines.extend([
            f"# {exp.key()}",
            f"if python3 - {shlex.quote(str(status))} {shlex.quote(str(metrics))} <<'PY'",
            "import json, pathlib, sys",
            "s, m = map(pathlib.Path, sys.argv[1:])",
            "ok = False",
            "try:",
            "    ok = json.loads(s.read_text()).get('state') == 'completed' and json.loads(m.read_text()).get('simulation_completed') is True",
            "except Exception:",
            "    pass",
            "raise SystemExit(0 if ok else 1)",
            "PY",
            "then",
            f"  echo '[SKIP completed] {exp.key()}'",
            "else",
            f"  mkdir -p {shlex.quote(str(run_dir))}",
            f"  (cd {shlex.quote(str(ns3_root))} && {shlex.join(command)}) > {shlex.quote(str(run_dir / 'run.log'))} 2>&1",
            "  RC=$?",
            f"  {shlex.join(parser_cmd)} > {shlex.quote(str(run_dir / 'parse.log'))} 2>&1 || RC=$?",
            f"  python3 - {shlex.quote(str(status))} \"$RC\" <<'PY'",
            "import datetime, json, pathlib, sys",
            "path, rc = pathlib.Path(sys.argv[1]), int(sys.argv[2])",
            "path.write_text(json.dumps({'state':'completed' if rc == 0 else 'failed','return_code':rc,'updated_at':datetime.datetime.now(datetime.timezone.utc).isoformat()}, indent=2) + '\\n')",
            "PY",
            "  if [[ $RC -ne 0 ]]; then FAILED=1; fi",
            "fi",
            "",
        ])
    lines.append("exit $FAILED")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text("\n".join(lines) + "\n", encoding="utf-8")
    output.chmod(0o755)


def parse_seed_list(value: str) -> tuple[int, ...]:
    seeds = tuple(int(item.strip()) for item in value.split(",") if item.strip())
    if not seeds:
        raise argparse.ArgumentTypeError("at least one seed is required")
    return seeds


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("dqn_acceptance", "capacity", "ablation", "stress", "all"), default="all")
    parser.add_argument("--ns3-root", type=Path, default=Path("/home/abc/ns-allinone-3.37/ns-3.37"))
    parser.add_argument("--project-root", type=Path, default=PROJECT_ROOT)
    parser.add_argument("--results-root", type=Path)
    parser.add_argument("--seeds", type=parse_seed_list, default=SEEDS)
    parser.add_argument("--sim-time", type=float, default=10.0)
    parser.add_argument("--execute", action="store_true", help="run ns-3; default only writes manifests and shell")
    parser.add_argument("--no-resume", action="store_true", help="rerun completed cases")
    parser.add_argument("--fail-fast", action="store_true")
    parser.add_argument("--generated-shell", type=Path)
    parser.add_argument("--limit", type=int, help="materialize/run only the first N cases (testing)")
    args = parser.parse_args()

    project_root = args.project_root.resolve()
    results_root = (args.results_root or project_root / "results" / "runs").resolve()
    generated_shell = args.generated_shell or results_root / f"run_{args.suite}.sh"
    matrix = build_matrix(args.suite, args.seeds, args.sim_time)
    if args.limit is not None:
        matrix = matrix[: max(0, args.limit)]
    identity = source_identity(project_root)
    entries = [materialize(exp, args.ns3_root.resolve(), project_root, results_root, identity) for exp in matrix]
    shell_entries = [(exp, run_dir, command) for exp, (run_dir, command) in zip(matrix, entries)]
    write_generated_shell(shell_entries, args.ns3_root.resolve(), generated_shell)
    manifest = {
        "schema_version": "clusp.matrix.1",
        "suite": args.suite,
        "generated_at": dt.datetime.now(dt.timezone.utc).isoformat(),
        "case_count": len(matrix),
        "seeds": list(args.seeds),
        "ns3_root": str(args.ns3_root.resolve()),
        "project_root": str(project_root),
        "results_root": str(results_root),
        "source_sha256": identity["project_sha256"],
        "generated_shell": str(generated_shell.resolve()),
        "cases": [exp.params() | {"result_directory": str(result_dir_for(exp, results_root))} for exp in matrix],
    }
    write_json(results_root / f"matrix_{args.suite}.json", manifest)
    print(f"Generated {len(matrix)} cases: {results_root / f'matrix_{args.suite}.json'}")
    print(f"Runnable shell: {generated_shell}")
    if not args.execute:
        return 0
    if not (args.ns3_root / "ns3").exists():
        print(f"ns-3 launcher not found: {args.ns3_root / 'ns3'}", file=sys.stderr)
        return 2
    overall = 0
    for exp, run_dir, command in shell_entries:
        rc = execute_one(exp, run_dir, command, args.ns3_root.resolve(),
                         project_root, not args.no_resume)
        if rc != 0:
            overall = rc
            if args.fail_fast:
                break
    return overall


if __name__ == "__main__":
    raise SystemExit(main())
