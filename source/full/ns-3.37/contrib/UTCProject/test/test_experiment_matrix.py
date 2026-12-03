#!/usr/bin/env python3
from __future__ import annotations

import importlib.util
import unittest
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("clusp_runner", ROOT / "scripts" / "run_experiments.py")
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class ExperimentMatrixTest(unittest.TestCase):
    def test_capacity_matrix_is_complete_and_unique(self) -> None:
        matrix = MODULE.capacity_matrix(MODULE.SEEDS, 10.0)
        self.assertEqual(len(matrix), 5 * 5 * 4 * 2 * 5)
        keys = [item.key() for item in matrix]
        self.assertEqual(len(keys), len(set(keys)))
        self.assertEqual({item.n_uavs for item in matrix}, set(MODULE.NODES))
        self.assertEqual({item.load_multiplier for item in matrix}, set(MODULE.LOADS))
        self.assertEqual({item.phy_mode for item in matrix}, set(MODULE.PHY_MODES))

    def test_required_ablation_modules_are_present(self) -> None:
        matrix = MODULE.ablation_matrix((12345,), 10.0)
        scenarios = {item.scenario for item in matrix}
        required = {
            "ablation_without_dqn", "ablation_without_predictive_healing",
            "ablation_without_edf", "ablation_without_latency_guard",
            "ablation_without_dsss", "ablation_without_noma",
            "ablation_without_mimo", "ablation_without_critical_reservation",
            "ablation_without_dynamic_power", "ablation_without_mcs_adaptive",
        }
        self.assertTrue(required.issubset(scenarios))

    def test_models_are_seed_and_profile_isolated(self) -> None:
        normal = MODULE.Experiment("x", "x", "dqn_inference", 12345, model_profile="normal")
        stress = MODULE.Experiment("x", "x", "dqn_inference", 12345, model_profile="stress")
        other = MODULE.Experiment("x", "x", "dqn_inference", 23456, model_profile="normal")
        paths = {MODULE.model_path_for(item, ROOT) for item in (normal, stress, other)}
        self.assertEqual(len(paths), 3)

    def test_stress_coverage(self) -> None:
        scenarios = {item.scenario for item in MODULE.stress_matrix((12345,), 10.0)}
        fragments = (
            "predictive_snr", "interference_0db", "mimo_high_correlation",
            "mimo_csi_error", "noma_residual_sic", "ordinary_load_surge",
            "center_downlink_queue", "high_band_link", "multi_node_simultaneous",
        )
        for fragment in fragments:
            self.assertTrue(any(fragment in scenario for scenario in scenarios), fragment)


if __name__ == "__main__":
    unittest.main()
