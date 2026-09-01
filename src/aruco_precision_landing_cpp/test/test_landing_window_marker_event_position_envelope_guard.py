#!/usr/bin/env python3
"""ROS-free tests for accepted-marker causal position max-envelope qualification."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from evaluate_landing_window_marker_event_position_envelope_guard import (  # noqa: E402
    ENVELOPE_WINDOW_S,
    EnvelopeEvent,
    causal_max_envelope,
    latest_envelope_before,
)


class MarkerEventPositionEnvelopeGuardTest(unittest.TestCase):
    def test_envelope_is_causal_max_over_frozen_window(self) -> None:
        events = [(0.00, 0.14), (0.05, 0.16), (0.10, 0.13), (0.15, 0.17)]
        envelope = causal_max_envelope(events)
        self.assertEqual(ENVELOPE_WINDOW_S, 0.10)
        self.assertEqual([round(item.envelope_error_m, 3) for item in envelope], [0.14, 0.16, 0.16, 0.17])

    def test_boundary_at_exactly_point_one_seconds_is_included(self) -> None:
        envelope = causal_max_envelope([(0.00, 0.20), (0.10, 0.10)])
        self.assertAlmostEqual(envelope[-1].envelope_error_m, 0.20)

    def test_old_event_falls_out_after_window(self) -> None:
        envelope = causal_max_envelope([(0.00, 0.20), (0.1001, 0.10)])
        self.assertAlmostEqual(envelope[-1].envelope_error_m, 0.10)

    def test_latest_before_never_uses_future_event(self) -> None:
        events = [EnvelopeEvent(1.0, 0.1, 0.1), EnvelopeEvent(1.1, 0.2, 0.2)]
        item = latest_envelope_before(events, 1.05)
        self.assertIsNotNone(item)
        assert item is not None
        self.assertEqual(item.time_s, 1.0)

    def test_invalid_window_rejected(self) -> None:
        with self.assertRaises(ValueError):
            causal_max_envelope([(0.0, 0.1)], -0.1)

    def test_nonmonotonic_events_rejected(self) -> None:
        with self.assertRaises(ValueError):
            causal_max_envelope([(1.0, 0.1), (0.9, 0.2)])


if __name__ == "__main__":
    unittest.main()
