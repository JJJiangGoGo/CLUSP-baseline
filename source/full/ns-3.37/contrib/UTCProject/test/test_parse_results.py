#!/usr/bin/env python3
from __future__ import annotations

import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("clusp_parser", ROOT / "scripts" / "parse_results.py")
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class ParseResultsTest(unittest.TestCase):
    def test_latency_percentile_labels_remain_distinct(self) -> None:
        template = '全部业务 包数=7 平均=2.000ms P95=3.000ms {}=4.000ms 最大=5.000ms 超过100ms=0\n'
        p99 = MODULE.parse_log_text(template.format('P99'))
        p9999 = MODULE.parse_log_text(template.format('P99.99'))
        self.assertEqual(p99['latency_p99_ms'], 4.0)
        self.assertNotIn('latency_p9999_ms', p99)
        self.assertEqual(p9999['latency_p9999_ms'], 4.0)
        self.assertNotIn('latency_p99_ms', p9999)
        self.assertEqual(p9999['latency_over_100ms_packets'], 0)
        exact = MODULE.parse_log_text(template.format('P99.99') +
                                      '[E2E_PERCENTILES] samples=7 P99=3.700ms P99.99=4.000ms\n')
        self.assertEqual(exact['latency_p99_ms'], 3.7)
        self.assertEqual(exact['latency_p9999_ms'], 4.0)

    def test_smoke_log_and_dqn_acceptance(self) -> None:
        log = (
            "仿真完成!\n"
            "[DQN_ACCEPTANCE] mode=inference pass=true load=1/1 "
            "network=1400 exploration=0 training=0 expertTraining=0 "
            "replay=0 transitions=0 save=0/0 unsafeExecuted=0 "
            "inferenceMutation=0\n"
        )
        metrics = MODULE.parse_log_text(log, {"scenario": "unit", "scheduler": "dqn_inference", "seed": 12345})
        self.assertTrue(metrics["simulation_completed"])
        self.assertEqual(metrics["dqn_model_load_success"], 1)
        self.assertEqual(metrics["dqn_model_load_attempts"], 1)
        self.assertGreater(metrics["dqn_network_decisions"], 0)
        self.assertEqual(metrics["dqn_exploration_decisions"], 0)
        self.assertEqual(metrics["dqn_training_steps"], 0)
        self.assertEqual(metrics["dqn_replay_size"], 0)
        self.assertEqual(metrics["dqn_unsafe_executed_actions"], 0)
        self.assertTrue(metrics["dqn_acceptance_pass"])

    def test_write_round_trip(self) -> None:
        metrics = {"schema_version": "clusp.metrics.1", "simulation_completed": True, "parameters": {"seed": 1}}
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            MODULE.write_metrics(metrics, root / "metrics.json", root / "metrics.csv")
            self.assertEqual(json.loads((root / "metrics.json").read_text())["schema_version"], "clusp.metrics.1")
            self.assertIn("simulation_completed", (root / "metrics.csv").read_text(encoding="utf-8-sig"))


if __name__ == "__main__":
    unittest.main()
