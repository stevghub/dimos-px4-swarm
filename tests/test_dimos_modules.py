"""Checks on the DimOS layer. Skipped automatically where DimOS is not installed.

Run them with the DimOS environment's Python:
    ~/dimos/.venv/bin/python -m pytest tests/test_dimos_modules.py
"""
import inspect

import pytest

pytest.importorskip("dimos", reason="DimOS is not installed in this Python")

from dimos.core.coordination.blueprints import MetaBlueprint
from dimos.core.stream import In, Out
from dimos.mapping.models import LatLon
from dimos.spec.utils import spec_structural_compliance

from dimos_swarm import blueprint
from dimos_swarm.messages import SwarmState
from dimos_swarm.modules import (
    AltitudeLayersModule,
    FollowLeaderModule,
    FormationModule,
    GpsNavigationModule,
    OrbitModule,
    PlacesModule,
    SwarmFleetModule,
)
from dimos_swarm.spec import SwarmFleetSpec, refused

BEHAVIOUR_MODULES = [
    FormationModule, FollowLeaderModule, AltitudeLayersModule, OrbitModule, GpsNavigationModule, PlacesModule,
]
ALL_MODULES = [SwarmFleetModule, *BEHAVIOUR_MODULES]

EXPECTED_SKILLS = {
    SwarmFleetModule: {
        "swarm_connect", "swarm_status", "swarm_wait", "swarm_set_tallest_point", "swarm_takeoff", "swarm_move", "swarm_hold", "swarm_return_home", "swarm_land",
    },
    FormationModule: {"swarm_formation", "swarm_turn"},
    FollowLeaderModule: {"swarm_follow_leader", "swarm_follow_layout", "swarm_follow_slot"},
    AltitudeLayersModule: {"swarm_set_altitudes", "swarm_set_drone_altitude"},
    OrbitModule: {"swarm_orbit", "swarm_orbit_gps"},
    GpsNavigationModule: {"swarm_gps", "swarm_goto_gps"},
    PlacesModule: {"swarm_find_place", "swarm_goto_place", "swarm_orbit_place", "swarm_street_view"},
}


def stream_types(module):
    """{name: (In or Out, message type)} for the streams a module class declares."""
    found = {}
    for klass in reversed(module.__mro__):
        for name, annotation in getattr(klass, "__annotations__", {}).items():
            if isinstance(annotation, str):
                annotation = eval(annotation, vars(inspect.getmodule(klass)))
            origin = getattr(annotation, "__origin__", None)
            if origin in (In, Out):
                found[name] = (origin, annotation.__args__[0])
    return found


def skills_of(module):
    return {name for name in dir(module) if name.startswith("swarm_") and callable(getattr(module, name))}


def test_both_blueprints_build():
    assert isinstance(blueprint.swarm_skills, MetaBlueprint)
    assert isinstance(blueprint.swarm_agentic, MetaBlueprint)
    assert len(blueprint.swarm_modules) == 7


def test_only_the_fleet_module_publishes():
    from dimos.msgs.geometry_msgs.PoseArray import PoseArray
    from dimos.msgs.std_msgs.String import String

    assert stream_types(SwarmFleetModule) == {
        "swarm_state": (Out, SwarmState),
        "gps_location": (Out, LatLon),
        # The four streams for viewing use DimOS's own message types, so the Rerun
        # bridge and `dimos topic echo` can read them.
        "drone_poses": (Out, PoseArray),
        "drone_targets": (Out, PoseArray),
        "drone_gps": (Out, PoseArray),
        "swarm_events": (Out, String),
    }
    for module in BEHAVIOUR_MODULES:
        ins = {name: kind for name, (kind, _) in stream_types(module).items() if kind is In}
        outs = {name for name, (kind, _) in stream_types(module).items() if kind is Out}
        assert outs == ({"street_view"} if module is PlacesModule else set()), module.__name__
        assert ins, module.__name__


@pytest.mark.parametrize("module", BEHAVIOUR_MODULES)
def test_every_behaviour_module_receives_the_swarm_state(module):
    assert stream_types(module)["swarm_state"] == (In, SwarmState)


def test_places_module_also_receives_the_gps_location():
    assert stream_types(PlacesModule)["gps_location"] == (In, LatLon)


def test_in_streams_match_the_out_streams_by_name_and_type():
    """autoconnect joins streams on (name, type); a mismatch here would leave a module deaf."""
    published = {(name, kind) for name, (_, kind) in stream_types(SwarmFleetModule).items()}
    for module in BEHAVIOUR_MODULES:
        for name, (direction, kind) in stream_types(module).items():
            if direction is Out:
                continue   # an output has nothing to connect to; the viewer listens for it
            assert (name, kind) in published, f"{module.__name__}.{name} has nothing to connect to"


def test_the_fleet_module_provides_everything_the_spec_asks_for():
    assert spec_structural_compliance(SwarmFleetModule, SwarmFleetSpec)


@pytest.mark.parametrize("module", BEHAVIOUR_MODULES)
def test_no_behaviour_module_could_be_mistaken_for_the_fleet(module):
    assert not spec_structural_compliance(module, SwarmFleetSpec)


@pytest.mark.parametrize("module", ALL_MODULES)
def test_each_module_offers_exactly_its_skills(module):
    assert skills_of(module) == EXPECTED_SKILLS[module]


def test_skill_names_are_unique_across_modules():
    names = [name for module in ALL_MODULES for name in skills_of(module)]
    assert len(names) == len(set(names)) == 24


@pytest.mark.parametrize("module", ALL_MODULES)
def test_every_skill_is_described_and_typed_for_the_agent(module):
    """DimOS drops a skill with no docstring, and the agent needs a type for every argument."""
    for name in skills_of(module):
        method = getattr(module, name)
        assert (method.__doc__ or "").strip(), f"{name} has no docstring"
        signature = inspect.signature(method)
        for parameter in list(signature.parameters.values())[1:]:
            assert parameter.annotation is not inspect.Parameter.empty, f"{name}({parameter.name}) is untyped"
            assert parameter.default is not inspect.Parameter.empty, f"{name}({parameter.name}) has no default"
        assert signature.return_annotation in (str, "str"), f"{name} must return text for the agent"


def test_refusals_are_recognised():
    assert refused("Refused: radius must be at least 5 m.")
    assert refused("Not ready: the drones are on the ground. Use swarm_takeoff first.")
    assert not refused("Forming 'x' with 6 m spacing, facing 0.")


def test_the_agents_instructions_mention_every_skill_family():
    prompt = blueprint.SWARM_SYSTEM_PROMPT
    for word in ("swarm_formation", "swarm_follow_leader", "swarm_orbit", "swarm_set_altitudes",
                 "swarm_goto_gps", "swarm_goto_place", "swarm_orbit_place", "swarm_street_view", "HEIGHT UNKNOWN", "SAFETY STOP",
                 "swarm_follow_layout", "swarm_follow_slot", "swarm_wait"):
        assert word in prompt


def test_the_agent_is_told_to_run_a_multi_step_request_without_asking_between_steps():
    prompt = blueprint.SWARM_SYSTEM_PROMPT
    assert "without" in prompt and "confirmation between steps" in prompt
    for blocker in ("SAFETY STOP", "battery is under", "refused", "outside the allowed range"):
        assert blocker in prompt
