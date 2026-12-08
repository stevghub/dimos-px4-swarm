import math

import pytest

from dimos_swarm import altitude_layers, geo


def test_north_east_round_trip():
    lat0, lon0 = 47.397742, 8.545594
    lat, lon = geo.to_lat_lon(120.0, -75.0, lat0, lon0)
    north, east = geo.to_north_east(lat, lon, lat0, lon0)
    assert north == pytest.approx(120.0, abs=1e-6)
    assert east == pytest.approx(-75.0, abs=1e-6)


def test_one_degree_of_latitude_is_about_111_km():
    north, east = geo.to_north_east(1.0, 0.0, 0.0, 0.0)
    assert north == pytest.approx(111_320, rel=0.001)
    assert east == pytest.approx(0.0)


def test_longitude_shrinks_with_latitude():
    _, east_equator = geo.to_north_east(0.0, 0.001, 0.0, 0.0)
    _, east_60 = geo.to_north_east(60.0, 0.001, 60.0, 0.0)
    assert east_60 == pytest.approx(east_equator / 2, rel=0.001)   # cos(60 deg) = 0.5


@pytest.mark.parametrize(
    "heading, expected",
    [(0, (10, 0)), (90, (0, 10)), (180, (-10, 0)), (270, (0, -10))],
)
def test_forward_points_along_the_heading(heading, expected):
    north, east = geo.rotate_to_north_east(10.0, 0.0, heading)
    assert north == pytest.approx(expected[0], abs=1e-9)
    assert east == pytest.approx(expected[1], abs=1e-9)


def test_right_of_north_is_east():
    north, east = geo.rotate_to_north_east(0.0, 5.0, 0.0)
    assert (north, east) == pytest.approx((0.0, 5.0), abs=1e-9)


def test_bearing_is_a_compass_bearing():
    assert geo.bearing_deg(0, 0, 10, 0) == pytest.approx(0)      # due north
    assert geo.bearing_deg(0, 0, 0, 10) == pytest.approx(90)     # due east
    assert geo.bearing_deg(0, 0, -10, 0) == pytest.approx(180)
    assert geo.bearing_deg(0, 0, 0, -10) == pytest.approx(270)


def test_wrap_takes_the_short_way_round():
    assert geo.wrap_180(350 - 10) == pytest.approx(-20)
    assert geo.wrap_180(10 - 350) == pytest.approx(20)
    assert abs(geo.wrap_180(180)) == pytest.approx(180)


def test_stacked_layers():
    assert altitude_layers.stacked(10, 3, 3) == [10, 13, 16]
    assert altitude_layers.stacked(30, -5, 3) == [30, 25, 20]


def test_layer_checks():
    assert altitude_layers.check([10, 13, 16], 3) == (True, "")
    ok, message = altitude_layers.check([10, 13], 3)
    assert not ok and "3 altitudes" in message
    ok, message = altitude_layers.check([10, 500, 16], 3)
    assert not ok and "Drone 2" in message
    ok, message = altitude_layers.check([1, 13, 16], 3)
    assert not ok
    # Same height is allowed, but the caller is warned that height no longer separates them.
    ok, message = altitude_layers.check([10, 10, 10], 3)
    assert ok and message.startswith("Warning")
    assert math.isclose(altitude_layers.SAFE_GAP_M, 2.0)
