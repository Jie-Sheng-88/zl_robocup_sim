#!/usr/bin/env python3
"""Unit tests for the YOLO view helpers (no ROS, no sim): python3 tools/test_yolo_view.py"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from yolo_common import (CvRng, RateGate, class_color, draw_detections, filter_class_floors, label_text,  # noqa: E402
                         letterbox_params, unletterbox_box)

# Printed by a compiled OpenCV program: cv::RNG rng(id); (rng.uniform(0,256) x 3) -> B, G, R
OPENCV_COLORS = {
    0: (246, 165, 231), 1: (10, 100, 125), 2: (20, 201, 250), 3: (30, 46, 119), 4: (40, 147, 245),
    5: (50, 248, 114), 6: (60, 93, 239), 7: (70, 194, 108), 8: (80, 39, 234),
}
NAMES = ["Ball", "Goalpost", "LCross", "TCross", "XCross", "PenaltyPoint", "Opponent", "Person", "BRMarker"]


class ColorTests(unittest.TestCase):
    def test_matches_opencv(self):
        for cid, bgr in OPENCV_COLORS.items():
            self.assertEqual(class_color(cid), bgr, f"class {cid}")

    def test_zero_seed_uses_default_state(self):
        self.assertEqual(CvRng(0).state, 0xFFFFFFFF)


class LabelTests(unittest.TestCase):
    def test_format(self):
        self.assertEqual(label_text("Ball", 0.8731), "Ball: 87.31")
        self.assertEqual(label_text("Person", 0.6), "Person: 60.00")
        self.assertEqual(label_text("Goalpost", 1.0), "Goalpost: 100.00")


class LetterboxTests(unittest.TestCase):
    SIZE = 640

    def test_params(self):
        self.assertEqual(letterbox_params(640, 360, self.SIZE, "center"), (1.0, 0, 140, 640, 360))
        self.assertEqual(letterbox_params(640, 360, self.SIZE, "top_left"), (1.0, 0, 0, 640, 360))
        s, ox, oy, nw, nh = letterbox_params(1280, 720, self.SIZE, "center")
        self.assertEqual((s, ox, oy, nw, nh), (0.5, 0, 140, 640, 360))
        s, ox, oy, nw, nh = letterbox_params(720, 1280, self.SIZE, "top_left")
        self.assertEqual((s, ox, oy, nw, nh), (0.5, 0, 0, 360, 640))

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            letterbox_params(640, 360, self.SIZE, "middle")

    def _roundtrip(self, w, h, mode, box):
        """A source box, forward-mapped into the network input, must map back to itself."""
        s, ox, oy, _, _ = letterbox_params(w, h, self.SIZE, mode)
        x0, y0, x1, y1 = box
        net = (x0 * s + ox, y0 * s + oy, x1 * s + ox, y1 * s + oy)
        back = unletterbox_box(net, s, ox, oy)
        for a, b in zip(back, box):
            self.assertAlmostEqual(a, b, places=6)

    def test_box_backmapping(self):
        for mode in ("center", "top_left"):
            for w, h in ((640, 360), (1280, 720), (480, 640)):
                self._roundtrip(w, h, mode, (10.0, 20.0, 110.5, 90.25))

    def test_known_values(self):
        # 640x360 into 640: centered pads 140 rows top and bottom, top_left pads none on top
        self.assertEqual(unletterbox_box((100, 240, 200, 340), 1.0, 0, 140), (100, 100, 200, 200))
        self.assertEqual(unletterbox_box((100, 100, 200, 200), 1.0, 0, 0), (100, 100, 200, 200))
        # 1280x720 halved
        self.assertEqual(unletterbox_box((50, 70, 100, 120), 0.5, 0, 0), (100, 140, 200, 240))


class FloorTests(unittest.TestCase):
    FLOORS = {"Ball": 0.7, "Goalpost": 0.4, "Opponent": 0.6}

    def test_filters_per_class(self):
        dets = [
            (0, 0, 1, 1, 0.65, 0),    # Ball below 0.7 -> dropped
            (0, 0, 1, 1, 0.70, 0),    # Ball at the floor -> kept
            (0, 0, 1, 1, 0.45, 1),    # Goalpost above 0.4 -> kept
            (0, 0, 1, 1, 0.59, 6),    # Opponent below 0.6 -> dropped
            (0, 0, 1, 1, 0.25, 2),    # LCross has no floor -> kept
        ]
        kept = filter_class_floors(dets, NAMES, self.FLOORS)
        self.assertEqual([(d[4], d[5]) for d in kept], [(0.70, 0), (0.45, 1), (0.25, 2)])

    def test_no_floors_keeps_all(self):
        dets = [(0, 0, 1, 1, 0.3, 0)]
        self.assertEqual(filter_class_floors(dets, NAMES, {}), dets)


class RateGateTests(unittest.TestCase):
    def _passed(self, fps, target, seconds=10.0, jitter=0.0015):
        gate, n, t = RateGate(1.0 / target), 0, 0.0
        i = 0
        while t < seconds:
            t = i / fps + (jitter if i % 2 else -jitter)
            if gate.due(t):
                gate.fire(t)
                n += 1
            i += 1
        return n / seconds

    def test_30fps_camera_to_15(self):
        self.assertAlmostEqual(self._passed(30, 15), 15.0, delta=0.6)

    def test_10fps_to_5_and_slower_stream_passes_all(self):
        self.assertAlmostEqual(self._passed(10, 5), 5.0, delta=0.3)
        self.assertAlmostEqual(self._passed(10, 15), 10.0, delta=0.3)


class DrawTests(unittest.TestCase):
    def test_box_pixels_use_class_color(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy not installed")
        img = np.zeros((120, 200, 3), np.uint8)
        draw_detections(img, [(40.0, 50.0, 100.0, 100.0, 0.9, 1)], NAMES)
        # left edge of the box, mid-height (below the label text), thickness 2 -> x = 40, 41
        self.assertEqual(tuple(int(v) for v in img[80, 40]), OPENCV_COLORS[1])
        self.assertEqual(tuple(int(v) for v in img[80, 41]), OPENCV_COLORS[1])
        self.assertEqual(tuple(int(v) for v in img[80, 60]), (0, 0, 0))


if __name__ == "__main__":
    unittest.main()
