"""How the swarm is drawn in Rerun. Needs the Rerun SDK; skipped without it."""
from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

rr = pytest.importorskip("rerun")

from dimos_swarm import rerun_view  # noqa: E402


def pose(x, y, z, heading_deg=0.0):
    """A stand-in for a DimOS Pose, facing a compass heading."""
    yaw = math.radians(90.0 - heading_deg)
    return SimpleNamespace(x=x, y=y, z=z, orientation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))


def poses(*items):
    return SimpleNamespace(poses=list(items))


@pytest.fixture(autouse=True)
def fresh_trails(monkeypatch):
    monkeypatch.setattr(rerun_view, "TRAIL_SEND_EVERY_S", 0.0)   # tests do not wait a second between frames
    rerun_view.reset()
    yield
    rerun_view.reset()


def test_drones_get_a_dot_an_arrow_and_a_height_line_each():
    first = rerun_view.render_drones(poses(pose(0, 0, 10), pose(3, 0, 13), pose(6, 0, 16)))
    # The first frame also names and colours the three chart lines, once.
    assert sum(isinstance(entry[1], rr.SeriesLines) for entry in first) == 3
    again = rerun_view.render_drones(poses(pose(0, 0, 10), pose(3, 0, 13), pose(6, 0, 16)))
    assert not any(isinstance(entry[1], rr.SeriesLines) for entry in again)
    out = {entry[0]: entry[1] for entry in again}
    assert set(out) == {
        "world/swarm/drones", "world/swarm/heading", "world/swarm/height", "world/swarm/camera_footprint",
        "plots/altitude/drone_1", "plots/altitude/drone_2", "plots/altitude/drone_3",
        "world/swarm/track/drone_1", "world/swarm/track/drone_2", "world/swarm/track/drone_3", "world/swarm/track/swarm",
    }
    assert isinstance(out["plots/altitude/drone_2"], rr.Scalars)
    assert isinstance(out["world/swarm/drones"], rr.Points3D)
    assert isinstance(out["world/swarm/heading"], rr.Arrows3D)
    assert isinstance(out["world/swarm/height"], rr.LineStrips3D)


def test_nose_arrow_points_the_way_the_drone_faces():
    # x is east and y is north, so heading 0 (north) is +y and heading 90 (east) is +x.
    north = rerun_view._heading_vector(pose(0, 0, 10, heading_deg=0.0), 1.0)
    east = rerun_view._heading_vector(pose(0, 0, 10, heading_deg=90.0), 1.0)
    assert north == pytest.approx([0.0, 1.0, 0.0], abs=1e-9)
    assert east == pytest.approx([1.0, 0.0, 0.0], abs=1e-9)


def test_a_trail_appears_once_a_drone_has_moved():
    rerun_view.render_drones(poses(pose(0, 0, 10), pose(3, 0, 13)))
    still = dict(rerun_view.render_drones(poses(pose(0.1, 0, 10), pose(3, 0, 13))))
    assert "world/swarm/trails" not in still            # 0.1 m is not worth a trail point
    moved = dict(rerun_view.render_drones(poses(pose(5, 0, 10), pose(3, 0, 13))))
    assert isinstance(moved["world/swarm/trails"], rr.LineStrips3D)
    assert [len(t) for t in rerun_view._trails] == [2, 1]
    hovering = dict(rerun_view.render_drones(poses(pose(5, 0, 10), pose(3, 0, 13))))
    assert "world/swarm/trails" not in hovering         # nothing moved, so the trail is not sent again


def test_a_moving_trail_is_sent_at_most_once_a_second(monkeypatch):
    monkeypatch.setattr(rerun_view, "TRAIL_SEND_EVERY_S", 1.0)
    clock = [100.0]
    monkeypatch.setattr(rerun_view.time, "monotonic", lambda: clock[0])
    rerun_view.render_drones(poses(pose(0, 0, 10)))
    sent = 0
    for step in range(1, 26):                 # five seconds of frames at 5 Hz, always moving
        clock[0] += 0.2
        sent += "world/swarm/trails" in dict(rerun_view.render_drones(poses(pose(step * 1.0, 0, 10))))
    assert 4 <= sent <= 6


def test_a_big_jump_restarts_the_trail():
    for x in (0, 1, 2):
        rerun_view.render_drones(poses(pose(x, 0, 10)))   # 1 m steps
    assert len(rerun_view._trails[0]) == 3
    rerun_view.render_drones(poses(pose(500, 0, 10)))   # the simulator was restarted somewhere else
    assert list(rerun_view._trails[0]) == [(500.0, 0.0, 10.0)]


def test_trails_do_not_grow_without_limit():
    for step in range(rerun_view.TRAIL_POINTS + 200):
        rerun_view.render_drones(poses(pose(step * 1.0, 0, 10)))
    assert len(rerun_view._trails[0]) == rerun_view.TRAIL_POINTS


def test_targets_and_map_dots():
    targets = dict(rerun_view.render_targets(poses(pose(0, 0, 10), pose(3, 0, 13))))
    assert isinstance(targets["world/swarm/targets"], rr.Points3D)
    # Frame wgs84: x is longitude, y is latitude.
    on_map = dict(rerun_view.render_gps(poses(pose(8.5455938, 47.3977431, 498.0), pose(8.5456340, 47.3977431, 501.0))))
    assert isinstance(on_map["map/drones"], rr.GeoPoints)
    assert list(rerun_view._map_trails[0]) == [(47.3977431, 8.5455938)]   # stored as (latitude, longitude)


def test_nothing_is_drawn_before_there_are_drones():
    assert rerun_view.render_drones(poses()) == []
    assert rerun_view.render_targets(poses()) == []
    assert rerun_view.render_gps(poses()) == []


def test_layout_and_settings_are_what_the_bridge_expects():
    assert rerun_view.swarm_rerun_layout() is not None
    overrides = rerun_view.swarm_rerun_config["visual_override"]
    assert set(overrides) == {"world/drone_poses", "world/drone_targets", "world/drone_gps"}
    assert all(callable(fn) for fn in overrides.values())


def test_the_bridge_accepts_what_the_renderers_return():
    bridge = pytest.importorskip("dimos.visualization.rerun.bridge")
    assert bridge.is_rerun_multi(rerun_view.render_drones(poses(pose(0, 0, 10))))
    assert bridge.is_rerun_multi(rerun_view.render_gps(poses(pose(8.5, 47.4, 500.0))))


# ---- the downward-looking camera's footprint ------------------------------------------------------

def test_a_camera_looking_straight_down_sees_a_wider_patch_from_higher_up():
    low = rerun_view.camera_footprint(0.0, 0.0, 10.0, 0.0)
    high = rerun_view.camera_footprint(0.0, 0.0, 30.0, 0.0)
    width = lambda c: abs(c[1][0] - c[0][0]) + abs(c[1][1] - c[0][1])
    assert width(high) == pytest.approx(3.0 * width(low))


def test_the_footprint_matches_the_cameras_field_of_view_and_shape():
    corners = rerun_view.camera_footprint(0.0, 0.0, 10.0, math.pi / 2.0)   # nose pointing north
    across = 2.0 * 10.0 * math.tan(1.74 / 2.0)                                 # the 100 degree field of view
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    assert max(xs) - min(xs) == pytest.approx(across)                        # picture width runs east-west
    assert max(ys) - min(ys) == pytest.approx(across * 0.75)                 # 1280 x 960: height is 3/4 of width
    assert all(c[2] == 0.0 for c in corners)                                 # on the ground


def test_the_top_of_the_picture_is_where_the_nose_points():
    corners = rerun_view.camera_footprint(5.0, 5.0, 10.0, math.pi / 2.0)     # facing north
    front = corners[:2]
    assert all(c[1] > 5.0 for c in front)                                    # the first two corners are the far (north) edge


def test_every_drone_gets_a_footprint_drawn():
    out = {entry[0] for entry in rerun_view.render_drones(poses(pose(0, 0, 10), pose(3, 0, 13), pose(6, 0, 16)))}
    assert "world/swarm/camera_footprint" in out


# ---- the cameras follow a drone by themselves --------------------------------------------------

def test_every_drone_and_the_group_has_something_for_the_camera_to_follow():
    out = rerun_view.render_drones(poses(pose(0, 0, 10), pose(3, 0, 13), pose(6, 0, 16)))
    moves = {entry[0]: entry[1] for entry in out if isinstance(entry[1], rr.Transform3D)}
    assert set(moves) == {f"world/swarm/track/{n}" for n in ("drone_1", "drone_2", "drone_3", "swarm")}
    assert [float(v) for v in moves["world/swarm/track/drone_2"].translation.as_arrow_array()[0].as_py()] == [3.0, 0.0, 13.0]
    assert [float(v) for v in moves["world/swarm/track/swarm"].translation.as_arrow_array()[0].as_py()] == [3.0, 0.0, 13.0]


def test_the_follow_setting_picks_the_drone_and_defaults_to_drone_one(monkeypatch):
    monkeypatch.delenv("DIMOS_SWARM_FOLLOW", raising=False)
    assert rerun_view.follow_entity() == "world/swarm/track/drone_1"
    for value, want in (("2", "world/swarm/track/drone_2"), ("swarm", "world/swarm/track/swarm"),
                        ("none", None), ("off", None), ("nonsense", "world/swarm/track/drone_1")):
        monkeypatch.setenv("DIMOS_SWARM_FOLLOW", value)
        assert rerun_view.follow_entity() == want, value


def test_the_layout_tells_the_3d_views_to_track_the_followed_drone(monkeypatch):
    def tracked():
        layout = rerun_view.swarm_rerun_layout()
        views = [layout.root_container.contents[0], layout.root_container.contents[1].contents[0]]   # main 3D, top-down
        return [str(v.properties["EyeControls3D"]) for v in views]

    monkeypatch.setenv("DIMOS_SWARM_FOLLOW", "2")
    assert all("world/swarm/track/drone_2" in text for text in tracked())
    monkeypatch.setenv("DIMOS_SWARM_FOLLOW", "none")
    assert not any("world/swarm/track" in text for text in tracked())
