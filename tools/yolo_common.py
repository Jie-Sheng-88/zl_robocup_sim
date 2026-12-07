"""Pure helpers of tools/yolo_perception.py (no ROS): letterboxing, class floors and the debug-image drawing.

The drawing mirrors the robot vision node's annotated debug image, so boxes can be compared with
an on-robot recording: ``cv::rectangle(img, bbox, color(class_id), 2)`` and the label
``"<Label>: <conf*100, 2 decimals>"`` at (bbox.x, bbox.y + 5), FONT_HERSHEY_SIMPLEX 0.5, white, thickness 2.
"""
from __future__ import annotations

LETTERBOX_MODES = ("center", "top_left")


class CvRng:
    """cv::RNG (multiply-with-carry), enough for ``uniform(int, int)``."""

    def __init__(self, seed: int):
        self.state = (seed & 0xFFFFFFFFFFFFFFFF) or 0xFFFFFFFF

    def next(self) -> int:
        self.state = ((self.state & 0xFFFFFFFF) * 4164903690 + (self.state >> 32)) & 0xFFFFFFFFFFFFFFFF
        return self.state & 0xFFFFFFFF

    def uniform(self, a: int, b: int) -> int:
        return a + self.next() % (b - a)


def class_color(class_id: int) -> tuple[int, int, int]:
    """Box colour of a class, B, G, R order: cv::RNG rng(class_id); Scalar(3 x rng.uniform(0, 256))."""
    rng = CvRng(class_id)
    return (rng.uniform(0, 256), rng.uniform(0, 256), rng.uniform(0, 256))


def label_text(name: str, confidence: float) -> str:
    return f"{name}: {confidence * 100:.2f}"


def letterbox_params(w: int, h: int, size: int, mode: str = "center"):
    """(scale, pad_x, pad_y, new_w, new_h): the long side becomes ``size``; centered or top-left anchored."""
    if mode not in LETTERBOX_MODES:
        raise ValueError(f"letterbox must be one of {LETTERBOX_MODES}, got {mode!r}")
    s = size / max(w, h)
    nw, nh = int(round(w * s)), int(round(h * s))
    if mode == "top_left":
        return s, 0, 0, nw, nh
    return s, (size - nw) // 2, (size - nh) // 2, nw, nh


def unletterbox_box(box, scale: float, pad_x: int, pad_y: int):
    """Model-input (x0, y0, x1, y1) -> source-image pixels."""
    x0, y0, x1, y1 = box
    return ((x0 - pad_x) / scale, (y0 - pad_y) / scale, (x1 - pad_x) / scale, (y1 - pad_y) / scale)


def filter_class_floors(dets, names, floors):
    """Drop detections below their class's own confidence floor.

    dets: (x0, y0, x1, y1, score, class_idx) tuples; floors: {class name: min score}.
    """
    if not floors:
        return list(dets)
    out = []
    for d in dets:
        c = d[5]
        name = names[c] if 0 <= c < len(names) else None
        if d[4] >= floors.get(name, 0.0):
            out.append(d)
    return out


def draw_detections(img, dets, names):
    """Annotate a BGR image in place like the robot's debug image; returns it."""
    import cv2
    h, w = img.shape[:2]
    for x0, y0, x1, y1, score, c in dets:
        x, y = int(round(x0)), int(round(y0))
        bw, bh = int(round(x1 - x0)), int(round(y1 - y0))
        # cv::rectangle(img, Rect) covers tl .. br - (1, 1)
        cv2.rectangle(img, (x, y), (x + bw - 1, y + bh - 1), class_color(c), 2)
        name = names[c] if 0 <= c < len(names) else f"Class{c}"
        cv2.putText(img, label_text(name, score), (x, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 2)
    return img


class RateGate:
    """Pass about one frame per ``period`` s from a faster, jittery stream (30 fps camera -> 15 fps).

    Scheduled rather than "at least period since the last one", so a 66.5 ms gap does not skip a frame and
    the rate does not fall to a third of the target.
    """

    def __init__(self, period: float):
        self.period = period
        self.next = 0.0

    def due(self, now: float) -> bool:
        return now >= self.next - 0.25 * self.period

    def fire(self, now: float) -> None:
        on_time = 0 <= now - self.next < self.period
        self.next = (self.next if on_time else now) + self.period
