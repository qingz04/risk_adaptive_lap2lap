"""Offline geometry tests. No ROS graph, no simulator.

Everything downstream is indexed by ``s`` or by segment, so an error here is
silently inherited by risk, attribution, memory and every metric in the paper.
"""

import math
import os

import pytest

from racing_reference.track import Track

CSV = os.path.join(os.path.dirname(__file__), "..", "data", "lvms_track.csv")


@pytest.fixture(scope="module")
def track():
    return Track.from_csv(CSV, segment_length_m=8.0, resample_spacing_m=2.0)


def test_lvms_length_is_plausible(track):
    # LVMS is a 1.5 mile oval; the exported racing line should be close to it.
    assert 2300.0 < track.length < 2600.0


def test_segments_tile_the_loop_exactly(track):
    assert track.n_segments * track.segment_length == pytest.approx(track.length, abs=1e-9)
    assert track.segment_of(0.0) == 0
    assert track.segment_of(track.length - 1e-6) == track.n_segments - 1
    # Wrapping past the line must return to the first segment, not overflow.
    assert track.segment_of(track.length) == 0
    assert track.segment_of(track.length + 1.0) == track.segment_of(1.0)


def test_resampled_spacing_is_uniform(track):
    spans = [
        math.dist(track.xy[i], track.xy[(i + 1) % track.n]) for i in range(track.n)
    ]
    # Residual variation is chord-versus-arc only, not exporter spacing.
    assert max(spans) / min(spans) < 1.01


def test_projection_round_trip(track):
    """point_at(s) then project() must recover s and report zero lateral."""
    for k in range(1000):
        s = track.length * k / 1000.0
        x, y = track.point_at(s)
        s_back, lateral, _, _ = track.project(x, y)
        half = track.length / 2.0
        error = abs(((s_back - s + half) % track.length) - half)
        assert error < 0.05, f"s={s:.1f} recovered as {s_back:.1f}"
        assert abs(lateral) < 0.01


def test_lateral_sign_is_positive_to_the_left(track):
    offset = 1.75
    for k in range(200):
        s = track.length * k / 200.0
        x, y = track.point_at(s)
        heading = track.heading_at(s)
        # Left of the direction of travel.
        xl = x - offset * math.sin(heading)
        yl = y + offset * math.cos(heading)
        _, lateral, _, _ = track.project(xl, yl)
        assert lateral == pytest.approx(offset, abs=0.05)

        xr = x + offset * math.sin(heading)
        yr = y - offset * math.cos(heading)
        _, lateral, _, _ = track.project(xr, yr)
        assert lateral == pytest.approx(-offset, abs=0.05)


def test_wrap_delta_is_forward_and_short_across_the_line(track):
    assert track.wrap_delta(10.0, 20.0) == pytest.approx(10.0)
    assert track.wrap_delta(track.length - 5.0, 5.0) == pytest.approx(10.0)
    assert track.wrap_delta(20.0, 10.0) == pytest.approx(track.length - 10.0)
    for a in (0.0, 100.0, track.length - 1.0):
        for b in (0.0, 100.0, track.length - 1.0):
            assert 0.0 <= track.wrap_delta(a, b) < track.length


def test_hinted_search_tracks_a_lap_without_jumping(track):
    """A windowed search must follow the car around the loop monotonically.

    A global nearest-vertex search eventually snaps across the start/finish line
    or to the opposite side of an oval; that failure is what the hint prevents.
    """
    hint = None
    previous_s = None
    advanced = 0.0
    for k in range(600):
        s = track.length * k / 600.0
        x, y = track.point_at(s)
        s_back, _, _, hint = track.project(x, y, hint)
        if previous_s is not None:
            advanced += track.wrap_delta(previous_s, s_back)
        previous_s = s_back
    # One lap of forward progress, no backward snaps.
    assert advanced == pytest.approx(track.length, rel=0.01)
