"""Track geometry: arc length, segmentation and point projection.

Deliberately free of ROS imports so the geometry can be unit tested offline,
without a simulator or a running graph.

Two resolutions live here and must not be confused:

* the *polyline*, resampled to a fine uniform spacing, used for accurate
  projection of the car onto the path;
* the *segments*, a coarser uniform division of the same closed loop, which is
  the resolution at which speed memory is stored.
"""

import csv
import math


class Track:
    """A closed reference path with uniform arc-length parameterisation.

    The input CSV is resampled to exactly uniform spacing on load. Both
    ``MCI = integral |delta v_mem| ds`` and the profile smoothing term
    ``||D^2 v||^2`` assume a constant ``ds``, so normalising once here keeps a
    bias out of the headline metric rather than relying on the exporter.
    """

    def __init__(self, points, segment_length_m=8.0, resample_spacing_m=2.0):
        if len(points) < 3:
            raise ValueError("track needs at least 3 points")

        self.xy = self._resample_closed(points, resample_spacing_m)
        self.n = len(self.xy)

        # Arc length at each resampled vertex. Spacing is uniform by
        # construction, so this is exact rather than a running sum of noise.
        self.spacing = self._closed_length(self.xy) / self.n
        self.length = self.spacing * self.n
        self.s_at_index = [i * self.spacing for i in range(self.n)]

        # Segments divide the same loop; the division is exact so that segment
        # 0 always starts at s = 0 and the last segment closes the loop.
        self.n_segments = max(1, round(self.length / segment_length_m))
        self.segment_length = self.length / self.n_segments

    # ------------------------------------------------------------------
    # Construction
    # ------------------------------------------------------------------

    @classmethod
    def from_csv(cls, path, segment_length_m=8.0, resample_spacing_m=2.0):
        with open(path, newline="", encoding="utf-8") as handle:
            points = [
                (float(row["x_east_m"]), float(row["y_north_m"]))
                for row in csv.DictReader(handle)
            ]
        return cls(points, segment_length_m, resample_spacing_m)

    @staticmethod
    def _closed_length(points):
        n = len(points)
        return sum(
            math.dist(points[i], points[(i + 1) % n]) for i in range(n)
        )

    @classmethod
    def _resample_closed(cls, points, spacing_m):
        """Resample a closed polyline to uniform spacing.

        The number of output points is chosen so the spacing divides the loop
        exactly, which makes the path close without a short final segment.
        """
        n_in = len(points)
        cumulative = [0.0]
        for i in range(n_in):
            cumulative.append(
                cumulative[-1] + math.dist(points[i], points[(i + 1) % n_in])
            )
        total = cumulative[-1]

        n_out = max(3, round(total / spacing_m))
        step = total / n_out

        resampled = []
        j = 0
        for k in range(n_out):
            target = k * step
            while j + 1 < len(cumulative) - 1 and cumulative[j + 1] <= target:
                j += 1
            span = cumulative[j + 1] - cumulative[j]
            t = 0.0 if span <= 0.0 else (target - cumulative[j]) / span
            ax, ay = points[j % n_in]
            bx, by = points[(j + 1) % n_in]
            resampled.append((ax + t * (bx - ax), ay + t * (by - ay)))
        return resampled

    # ------------------------------------------------------------------
    # Queries
    # ------------------------------------------------------------------

    def segment_of(self, s):
        return int(s % self.length / self.segment_length) % self.n_segments

    def s_of_segment_start(self, segment):
        return (segment % self.n_segments) * self.segment_length

    def wrap_delta(self, s_from, s_to):
        """Forward arc-length distance from ``s_from`` to ``s_to``.

        Always in [0, length). Gap and lookahead arithmetic on a closed loop is
        wrong without this; the symptom is one corrupted segment per lap, which
        is easy to miss and painful to find later.
        """
        return (s_to - s_from) % self.length

    def point_at(self, s):
        s = s % self.length
        i = int(s / self.spacing) % self.n
        t = (s - self.s_at_index[i]) / self.spacing
        ax, ay = self.xy[i]
        bx, by = self.xy[(i + 1) % self.n]
        return (ax + t * (bx - ax), ay + t * (by - ay))

    def heading_at(self, s):
        s = s % self.length
        i = int(s / self.spacing) % self.n
        ax, ay = self.xy[i]
        bx, by = self.xy[(i + 1) % self.n]
        return math.atan2(by - ay, bx - ax)

    def curvature_at(self, s, window_m=8.0):
        """Estimate signed path curvature with a wrapped heading difference.

        A multi-metre baseline suppresses GNSS/polyline noise while remaining
        local enough for the speed planner. The query wraps across the lap seam.
        """
        half = max(self.spacing, float(window_m) * 0.5)
        before = self.heading_at(s - half)
        after = self.heading_at(s + half)
        delta = (after - before + math.pi) % (2.0 * math.pi) - math.pi
        return delta / (2.0 * half)

    def nearest_index(self, x, y, hint=None, window=60):
        """Index of the closest polyline vertex.

        With a hint, only a window around the previous result is searched. A
        global ``min`` eventually snaps to the opposite side of an oval or
        across the start/finish line, which is a hard failure the window avoids.
        """
        if hint is None:
            return min(
                range(self.n),
                key=lambda j: (self.xy[j][0] - x) ** 2 + (self.xy[j][1] - y) ** 2,
            )
        return min(
            ((hint + off) % self.n for off in range(-window, window + 1)),
            key=lambda j: (self.xy[j][0] - x) ** 2 + (self.xy[j][1] - y) ** 2,
        )

    def project(self, x, y, hint=None, window=60):
        """Project a point onto the path.

        Returns ``(s, lateral_m, heading, index)`` where ``lateral_m`` is signed
        positive to the left of the direction of travel.

        The projection is onto the line segments adjacent to the nearest vertex,
        not onto the vertex itself. Snapping to vertices would quantise lateral
        error by half the spacing, which is the same magnitude as the error
        being measured.
        """
        i = self.nearest_index(x, y, hint, window)

        best = None
        for base in (i - 1, i):
            j = base % self.n
            k = (j + 1) % self.n
            ax, ay = self.xy[j]
            bx, by = self.xy[k]
            dx, dy = bx - ax, by - ay
            span2 = dx * dx + dy * dy
            if span2 <= 0.0:
                continue

            t = ((x - ax) * dx + (y - ay) * dy) / span2
            t = max(0.0, min(1.0, t))
            cx, cy = ax + t * dx, ay + t * dy
            d2 = (x - cx) ** 2 + (y - cy) ** 2

            if best is None or d2 < best[0]:
                cross = dx * (y - ay) - dy * (x - ax)
                best = (
                    d2,
                    (self.s_at_index[j] + t * math.sqrt(span2)) % self.length,
                    math.copysign(math.sqrt(d2), cross),
                    math.atan2(dy, dx),
                    j,
                )

        _, s, lateral, heading, index = best
        return s, lateral, heading, index
