"""Keep historical P99 imports distinct from the current P99.99 KPI."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest

class GuiPercentileTest(unittest.TestCase):
    def test_historical_and_current_percentile_labels(self):
        try:
            import tkinter  # noqa: F401
        except ImportError:
            self.skipTest('Optional Tkinter dependency unavailable')
        path = Path(__file__).resolve().parents[1]/'gui/utc_acceptance_gui.py'
        spec = importlib.util.spec_from_file_location('clusp_gui_metric_test', path)
        gui = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = gui
        spec.loader.exec_module(gui)
        header = '==================== 端到端时延指标 ====================\n'
        footer = '==================== 业务调度等待时间 ====================\n'
        template = '全部业务 包数=7 平均=15.000ms P95=79.000ms {}=84.000ms 最大=94.000ms 超过100ms=0\n'
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory)/'metrics.log'
            log.write_text(header+template.format('P99')+footer, encoding='utf-8')
            historical = gui.parse_main_log(log)
            self.assertEqual(historical.latency_p99_ms, 84)
            self.assertIsNone(historical.latency_p9999_ms)
            self.assertEqual(historical.latency_avg_ms, 15)
            log.write_text(header+template.format('P99.99')+
                           '[E2E_PERCENTILES] samples=7 P99=83.000ms P99.99=84.000ms\n'+footer, encoding='utf-8')
            current = gui.parse_main_log(log)
            self.assertEqual(current.latency_p99_ms, 83)
            self.assertEqual(current.latency_p9999_ms, 84)

if __name__ == '__main__':
    unittest.main()
