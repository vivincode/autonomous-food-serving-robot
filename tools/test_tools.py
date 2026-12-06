import os
import tempfile
import unittest

import analyze_logs
import log_collector


class TestRobotTools(unittest.TestCase):
    def test_analyze_detects_injected_faults(self):
        lines = [
            '{"t":10,"seq":0,"lvl":"INFO","type":"session_header","reset_reason":"brownout"}',
            '{"t":20,"seq":1,"lvl":"WARN","type":"us","status":"timeout"}',
            '{"t":30,"seq":2,"lvl":"INFO","type":"motor","left_target":0.2,"left_meas":0.1}',
            '{"t":50,"seq":3,"lvl":"INFO","type":"motor","left_target":0.2,"left_meas":0.25}',
            '{"t":70,"seq":4,"lvl":"INFO","type":"enc","left_ticks":50,"right_ticks":10,"straight":true}',
            '{"t":90,"seq":7,"lvl":"WARN","type":"ir_tray","raw":1,"fault":"stuck_high","debounce":"rejected"}',
            '{"t":100,"seq":8,"lvl":"WARN","type":"event","msg":"mid_transit_item_removed"}',
        ]
        with tempfile.TemporaryDirectory() as td:
            p = os.path.join(td, "sample.jsonl")
            with open(p, "w", encoding="utf-8") as f:
                f.write("\n".join(lines) + "\n")
            stats = analyze_logs.analyze_jsonl_file(p)
            self.assertEqual(stats["reset_reasons"], ["brownout"])
            self.assertEqual(stats["us_status_counts"].get("timeout"), 1)
            self.assertEqual(stats["pid_oscillations"], 1)
            self.assertEqual(stats["encoder_mismatches"], 1)
            self.assertEqual(len(stats["seq_gaps"]), 1)
            self.assertEqual(stats["seq_gaps"][0]["missing"], 2)
            self.assertEqual(len(stats["ir_tray_faults"]), 1)
            self.assertEqual(stats["mid_transit_removals"], 1)

    def test_collector_stamps_laptop_time(self):
        stamped = log_collector.stamp_and_format_line('{"t":1,"seq":1,"type":"event"}')
        self.assertIn('"laptop_ts"', stamped)
        self.assertIn('"seq":1', stamped)


if __name__ == "__main__":
    unittest.main()
