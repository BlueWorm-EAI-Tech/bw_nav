"""Offline checks for the passive cloud-to-costmap observer."""

import importlib.util
import sys
import unittest
from pathlib import Path


PATH = Path(__file__).resolve().parents[1] / 'costmap_latency_probe.py'
SPEC = importlib.util.spec_from_file_location('costmap_latency_probe', PATH)
PROBE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = PROBE
SPEC.loader.exec_module(PROBE)

MS = 1_000_000


def event(stamp_ms, receive_ms, points=10):
    return PROBE.Event(stamp_ms * MS, receive_ms * MS, points)


class CostmapLatencyProbeTests(unittest.TestCase):
    def test_exact_fov_stamp_and_next_costmap_publish_are_distinct_metrics(self):
        events = {
            'livox': [event(1000, 1010), event(1100, 1110)],
            'body': [event(1100, 1040), event(1200, 1140)],
            'fov': [event(1100, 1050), event(1200, 1150)],
            'local': [event(9000, 1080), event(9100, 1180)],
            'global': [event(9999, 1200)],
        }
        rows, summary = PROBE.analyze_events(events, max_wait_ns=500 * MS)
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]['livox_to_body_ms'], 30)
        self.assertEqual(rows[0]['body_to_fov_ms'], 10)
        self.assertEqual(rows[0]['fov_to_local_publish_ms'], 30)
        self.assertEqual(rows[0]['livox_to_local_publish_ms'], 70)
        self.assertEqual(rows[1]['fov_to_local_publish_ms'], 30)
        self.assertEqual(rows[1]['fov_to_global_publish_ms'], 50)
        # Costmap header stamps are not source-cloud identifiers.
        self.assertEqual(summary['matched_local'], 2)
        self.assertEqual(summary['local_messages'], 2)

    def test_one_costmap_publish_may_follow_multiple_clouds(self):
        events = {
            'livox': [],
            'body': [event(1100, 100), event(1200, 200)],
            'fov': [event(1100, 110), event(1200, 210)],
            'local': [event(5555, 300)],
            'global': [],
        }
        rows, summary = PROBE.analyze_events(events, max_wait_ns=200 * MS)
        self.assertEqual([r['fov_to_local_publish_ms'] for r in rows], [190, 90])
        self.assertEqual(summary['matched_local'], 2)
        self.assertEqual(summary['local_messages'], 1)
        self.assertIsNone(rows[0]['fov_to_global_publish_ms'])

    def test_invalid_stamp_out_of_order_and_publish_timeout_are_not_successes(self):
        events = {
            'livox': [event(1000, 120)],
            'body': [event(1100, 100), event(0, 140)],
            'fov': [event(1100, 90), event(0, 150)],
            'local': [event(1234, 600)],
            'global': [],
        }
        rows, summary = PROBE.analyze_events(events, max_wait_ns=200 * MS)
        self.assertEqual(len(rows), 1)
        self.assertIsNone(rows[0]['body_to_fov_ms'])
        self.assertIsNone(rows[0]['livox_to_body_ms'])
        self.assertIsNone(rows[0]['fov_to_local_publish_ms'])
        self.assertEqual(summary['invalid_stamp']['body'], 1)
        self.assertEqual(summary['invalid_stamp']['fov'], 1)
        self.assertEqual(summary['out_of_order']['body_to_fov'], 1)
        self.assertEqual(summary['out_of_order']['livox_to_body'], 1)

    def test_missing_fov_cannot_be_guessed_from_nearby_cloud_stamps(self):
        events = {
            'livox': [],
            'body': [event(1100, 100)],
            'fov': [event(1101, 150)],
            'local': [event(1234, 200)],
            'global': [],
        }
        rows, summary = PROBE.analyze_events(events)
        self.assertEqual(len(rows), 1)
        self.assertIsNone(rows[0]['body_to_fov_ms'])
        self.assertIsNone(rows[0]['fov_to_local_publish_ms'])
        self.assertEqual(summary['unmatched_fov'], 1)


if __name__ == '__main__':
    unittest.main()
