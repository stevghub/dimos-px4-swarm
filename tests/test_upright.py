"""Upright formations: a shape standing in ONE vertical plane, such as a perfect triangle with drone 1 on top.

No simulator. The geometry is checked on the targets the real Formation behaviour produces; the staging (separate
heights, fly, then the final heights) on a Fleet that is never connected; the refusals on the fleet module.
"""
import math

import pytest

from conftest import FakeFleet
from dimos_swarm.behaviors import Formation
from dimos_swarm.behaviors.formation import upright_heights
from test_levelling import fleet_module, make_fleet, sim_module, wait_for


def upright_targets(shape="ring", spacing=6.0, heading=0.0, base=30.0, count=3, centre=(0.0, 0.0)):
    heights = [base + u for u in upright_heights(shape, count, spacing)]
    fleet = FakeFleet([(0.0, 3.0 * i) for i in range(count)], heights)
    fleet.refs = [type("R", (), {"north": centre[0], "east": centre[1], "alt": h})() for h in heights]
    formation = Formation(shape, spacing, heading, center=centre, upright=True)
    formation.start(fleet)
    return formation.targets(fleet, 0.0)


def edges(targets):
    pts = [(t.north, t.east, t.alt) for t in targets]
    return [math.dist(pts[i], pts[j]) for i in range(len(pts)) for j in range(i + 1, len(pts))]


# ---- the triangle -------------------------------------------------------------------------

def test_three_drones_in_a_ring_stand_as_a_perfect_equilateral_triangle():
    targets = upright_targets("ring", spacing=6.0)
    assert edges(targets) == pytest.approx([6.0, 6.0, 6.0], abs=1e-9)


def test_drone_one_is_on_top_and_the_other_two_are_level_below_it():
    targets = upright_targets("ring", spacing=6.0, base=30.0)
    assert targets[0].alt == pytest.approx(30.0 + 6.0 * math.sqrt(3) / 2)
    assert targets[1].alt == pytest.approx(30.0) and targets[2].alt == pytest.approx(30.0)
    assert (targets[0].north, targets[0].east) == pytest.approx((0.0, 0.0))     # directly over the middle of the base


def test_facing_north_the_triangle_spans_east_and_west_with_nobody_ahead_or_behind():
    targets = upright_targets("ring", spacing=6.0, heading=0.0, centre=(100.0, 50.0))
    assert all(t.north == pytest.approx(100.0) for t in targets)                # one north coordinate: one plane
    assert sorted(t.east - 50.0 for t in targets) == pytest.approx([-3.0, 0.0, 3.0])


@pytest.mark.parametrize("heading", [0.0, 45.0, 90.0, 180.0, 270.0, 333.0])
def test_for_any_heading_every_drone_is_in_the_one_vertical_plane_facing_it(heading):
    centre = (10.0, -20.0)
    targets = upright_targets("ring", spacing=8.0, heading=heading, centre=centre)
    ahead = (math.cos(math.radians(heading)), math.sin(math.radians(heading)))      # north, east of the way it faces
    for t in targets:
        assert (t.north - centre[0]) * ahead[0] + (t.east - centre[1]) * ahead[1] == pytest.approx(0.0, abs=1e-9)
        assert t.yaw == pytest.approx(heading)
    assert edges(targets) == pytest.approx([8.0, 8.0, 8.0], abs=1e-9)


def test_other_shapes_stand_up_too_a_column_becomes_a_tower():
    targets = upright_targets("column", spacing=5.0, count=3)
    assert all((t.north, t.east) == pytest.approx((0.0, 0.0)) for t in targets)
    assert [t.alt for t in targets] == pytest.approx([40.0, 35.0, 30.0])        # drone 1 on top


def test_the_heights_start_at_zero_for_the_lowest_drone():
    assert min(upright_heights("ring", 3, 6.0)) == 0.0
    assert upright_heights("ring", 3, 6.0)[0] == pytest.approx(6.0 * math.sqrt(3) / 2)


# ---- the skill: what it checks and what it starts -------------------------------------------

def fleet_module_with_upright(count=3, altitudes=(30.0, 33.0, 36.0)):
    module = fleet_module(count)
    module.fleet.altitudes = list(altitudes)
    module._clearance_problem = lambda low: None
    module.fleet.uprights = []
    module.fleet.form_upright = lambda formation, final: module.fleet.uprights.append((formation, final)) or "upright"
    return module


def test_upright_needs_no_horizontal_or_vertical_question_and_stands_the_ring_up():
    module = fleet_module_with_upright()
    answer = module.fleet_formation("ring", 6.0, 0.0, "upright", 0.0)
    assert answer.startswith("Forming 'ring' standing upright")
    formation, final = module.fleet.uprights[0]
    assert formation.upright and formation.shape == "ring" and formation.spacing == 6.0
    assert final == pytest.approx([30.0 + 6.0 * math.sqrt(3) / 2, 30.0, 30.0], abs=0.01)     # base = the lowest drone now


def test_wall_is_another_word_for_upright_and_an_altitude_sets_the_base():
    module = fleet_module_with_upright()
    module.fleet_formation("ring", 6.0, 90.0, "wall", 40.0)
    assert module.fleet.uprights[0][1][1:] == [40.0, 40.0]


def test_upright_is_refused_below_four_metres_because_the_base_drones_share_a_height():
    module = fleet_module_with_upright()
    assert module.fleet_formation("ring", 3.0, 0.0, "upright", 0.0).startswith("Refused:")
    assert module.fleet.uprights == []


def test_upright_keeps_the_lowest_drone_clear_of_the_tallest_point():
    module = sim_module(tallest=40.0)
    module.fleet.count = 3
    module.fleet.altitudes = [30.0, 33.0, 36.0]
    module.fleet.form_upright = lambda *a: pytest.fail("must not start")
    answer = module.fleet_formation("ring", 6.0, 0.0, "upright", 0.0)
    assert answer.startswith("Refused:") and "45 m" in answer


def test_upright_refuses_a_top_drone_above_the_ceiling():
    module = fleet_module_with_upright()
    answer = module.fleet_formation("column", 40.0, 0.0, "upright", 100.0)
    assert answer.startswith("Refused:") and "ceiling" in answer


def test_a_missing_plane_still_gets_the_question_and_mentions_upright():
    module = fleet_module_with_upright()
    answer = module.fleet_formation("ring", 6.0, 0.0, "", 0.0)
    assert answer.startswith("Refused:") and "horizontal or vertical" in answer and "upright" in answer


# ---- the staging on a fleet ------------------------------------------------------------------

def test_the_final_heights_are_set_only_after_everyone_has_arrived():
    fleet = make_fleet(altitudes=(30.0, 33.0, 36.0))
    final = [35.2, 30.0, 30.0]
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    assert fleet.form_upright(Formation("ring", 6.0, upright=True), final) == "upright"
    assert wait_for(lambda: isinstance(fleet.behavior, Formation))       # already flying to its places
    assert fleet.altitudes == [30.0, 33.0, 36.0]                         # still at separate heights
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    assert wait_for(lambda: fleet.altitudes == final, 10.0)


def test_drones_that_share_a_height_are_separated_before_flying_an_upright_shape():
    fleet = make_fleet(altitudes=(20.0, 20.0, 20.0))
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    fleet._at_layers = lambda: True                            # type: ignore[method-assign]
    fleet.form_upright(Formation("ring", 6.0, upright=True), [25.2, 20.0, 20.0])
    assert wait_for(lambda: len(set(fleet.altitudes)) == 3)


def test_a_new_command_cancels_standing_up():
    from dimos_swarm.behaviors import Hold
    fleet = make_fleet(altitudes=(30.0, 33.0, 36.0))
    fleet.settled = lambda **kw: False                         # type: ignore[method-assign]
    fleet.form_upright(Formation("ring", 6.0, upright=True), [35.2, 30.0, 30.0])
    wait_for(lambda: isinstance(fleet.behavior, Formation))
    fleet.set_behavior(Hold())
    fleet.settled = lambda **kw: True                          # type: ignore[method-assign]
    import time
    time.sleep(0.6)
    assert fleet.altitudes == [30.0, 33.0, 36.0]
