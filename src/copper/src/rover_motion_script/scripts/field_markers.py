"""Track distinct ArUco IDs passing the camera centre during one wall pass."""

import math


class MarkerCrossings:
    def __init__(self, center_band=0.08, max_gap_s=0.40):
        if not 0 < center_band < 1:
            raise ValueError('center_band must be between 0 and 1')
        if not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError('max_gap_s must be finite and positive')
        self.center_band = center_band
        self.max_gap_s = max_gap_s
        self.passed = []
        self.first_seen = []
        self.final_slowdown = False
        self._seen = set()
        self._previous = {}
        self._last_stamp = -math.inf

    def clear_history(self):
        """Discard positions before a turn while preserving counted IDs."""
        self._previous.clear()

    def update(self, markers, stamp):
        """Return newly centred IDs in crossing order for one fresh camera frame.

        markers maps integer IDs to (cx, cy) normalised about the image centre.
        stamp is the monotonically increasing timestamp of this observation.
        A brief loss of detection can be bridged, up to max_gap_s seconds.
        """
        self.first_seen = []
        if not math.isfinite(stamp) or stamp <= self._last_stamp:
            return []
        self._last_stamp = stamp
        hits = []
        visible = set()
        for marker_id, (cx, cy) in markers.items():
            if marker_id in self.passed or not (-1 <= cx <= 1 and -1 <= cy <= 1):
                continue
            visible.add(marker_id)
            if marker_id not in self._seen:
                self._seen.add(marker_id)
                self.first_seen.append(marker_id)
            previous = self._previous.get(marker_id)
            self._previous[marker_id] = (stamp, cx)
            crossing_time = stamp
            if previous and stamp - previous[0] <= self.max_gap_s and cx * previous[1] < 0:
                # Interpolate centre time if multiple markers crossed in this frame.
                fraction = previous[1] / (previous[1] - cx)
                crossing_time = previous[0] + fraction * (stamp - previous[0])
            elif abs(cx) > self.center_band:
                continue
            hits.append((crossing_time, abs(cx), marker_id))
        newly_passed = [marker_id for _, _, marker_id in sorted(hits)]
        self.passed.extend(newly_passed)
        if len(self.passed) >= 3 and visible.difference(self.passed[:3]):
            self.final_slowdown = True
        return newly_passed
