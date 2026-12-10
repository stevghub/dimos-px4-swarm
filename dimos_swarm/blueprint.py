"""DimOS blueprints for the swarm.

A blueprint is the recipe for a running system: which modules to start and how
they are configured. `autoconnect` wires them together, joining every Out
stream to the In streams with the same name and type, and filling in each
module's Spec references.

Two are registered (see pyproject.toml), and `dimos list` shows them under
external blueprints:

  dimos-px4-swarm.swarm-agentic   the seven swarm modules + skill server + LLM agent.
                                  Talk to it with `dimos humancli`.
  dimos-px4-swarm.swarm-skills    the seven swarm modules + skill server, no LLM.
                                  Call skills by hand: `dimos mcp call swarm_takeoff`.
                                  Needs no API key, so it is the one to debug with.

Settings (environment variables):
  DIMOS_SWARM_COUNT          number of drones (default 3)
  DIMOS_SWARM_BASE_PORT      first drone's MAVLink UDP port (default 14540)
  DIMOS_SWARM_MAX_RANGE      metres from the takeoff area the swarm may go (default 1000)
  DIMOS_SWARM_PLACES_FILE    your own named places, JSON (default ~/.config/dimos-px4-swarm/places.json)
  GOOGLE_MAPS_API_KEY        lets place lookups use Google Maps; without it OpenStreetMap is used
  DIMOS_SWARM_AGENT_MODEL    LLM for the agent, e.g. anthropic:claude-sonnet-5-5 or gpt-4o.
                             Unset: Claude if ANTHROPIC_API_KEY is set, else DimOS's default.
  DIMOS_SWARM_MODEL_FIXTURE  path to a recorded-answers file, for tests without an LLM
"""
from __future__ import annotations

import os

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.global_config import global_config
from dimos.visualization.vis_module import vis_module

from .modules import (
    AltitudeLayersModule,
    FollowLeaderModule,
    FormationModule,
    GpsNavigationModule,
    OrbitModule,
    PlacesModule,
    SimulatorModule,
    SwarmFleetModule,
)
from .rerun_view import swarm_rerun_config

_COUNT = int(os.environ.get("DIMOS_SWARM_COUNT", "3"))
_BASE_PORT = int(os.environ.get("DIMOS_SWARM_BASE_PORT", "14540"))
_MAX_RANGE = float(os.environ.get("DIMOS_SWARM_MAX_RANGE", "1000"))
# This package flies a simulator unless told otherwise. A simulator cannot show the drones what is around
# them, so the swarm asks the user for the tallest point in the area. On real drones set DIMOS_SWARM_SIMULATION=0.
_SIMULATION = os.environ.get("DIMOS_SWARM_SIMULATION", "1").strip().lower() not in ("0", "false", "no", "off")

_SIMULATION_RULE = (
    """- This is a SIMULATION: the drones cannot see buildings, trees or hills. Before the FIRST takeoff, if the
  user has not already said it, ask ONE short question: "What is the tallest point in the area (building,
  tree, tower or hill), in metres?" Then call swarm_set_tallest_point with their number (0 if nothing is
  tall) and take off. Never guess it. The swarm refuses any height within 5 m of that point; when it does,
  say so and use the height it names. Ask again only if the user changes the place.
"""
    if _SIMULATION
    else ""
)

SWARM_SYSTEM_PROMPT = f"""\
You fly a group of {_COUNT} PX4 quadcopters in a simulator as one swarm. Talk naturally
with the user and fly with the swarm_* skills.

How the swarm works:
- Positions are in metres north and east of where drone 1 took off. Headings are compass
  degrees (0 north, 90 east, 180 south, 270 west).
- Drones normally fly at their own altitude layer (a "vertical" arrangement). That is what keeps them apart
  when their paths cross. They may share one height (a "horizontal" arrangement) only in a formation that has
  arrived, in an orbit, or hovering; swarm_set_altitudes refuses otherwise and says why.
- swarm_formation holds a rigid shape (line, column, vee, echelon, ring, x). Move it with
  swarm_move and turn it with swarm_turn. With three drones, 'x' gives the centre and
  two arms; say so if the user asks for an X.
- A formation can also be UPRIGHT: the shape stands in the air in one vertical plane facing a heading, like a
  wall seen from the front. If the user wants a "vertical triangle", a shape "standing up", or one drone on top
  of the others, call swarm_formation with plane='upright' (shape 'ring' makes a perfect triangle with three
  drones, drone 1 on top). Do not ask the horizontal-or-vertical question for that. Tell them the heights used.
  Otherwise, every formation is either VERTICAL (each drone at its own height) or HORIZONTAL (all drones at
  one height, flat when seen from above). The user chooses. If their message asks for a
  formation and does not say which, ask ONE short question before doing anything, in these words:
  "Horizontal or vertical?" (you may add a few words saying what each means). Then wait for the
  answer. If they say "same as before", reuse the last choice. "Stacked" means vertical and
  "level" means horizontal. Never guess, and never call swarm_formation with plane empty. This is the only question to ask first;
  every other missing detail gets a sensible default.
- swarm_follow_leader makes one drone lead; the others fly the same path it flies, in a
  layout (column, vee, echelon, line). swarm_move then moves the leader. Change where the
  followers sit at any time with swarm_follow_layout, or place one drone with
  swarm_follow_slot (metres behind the leader's path, metres to its right).
- The Rerun window has a top-down view (north up) that shows each formation as its flat shape.
- swarm_orbit_place circles an address or building. It works out what to do itself: the
  radius from the building's outline, climbing above the roof first when the roof height is
  known, and a Street View photo of the address in the viewer for the user to check. Use it
  whenever the user names a building or an address. Do NOT pick the radius or heights
  yourself. swarm_orbit circles a bare point and needs a radius; use the place skills for
  anything with an address. swarm_street_view only shows the photo.
- GPS: swarm_gps reports every drone's latitude and longitude and how good its GPS fix is.
  swarm_goto_gps flies the group to a latitude and longitude, and swarm_orbit_gps circles
  one. Use these whenever the user gives or asks for real-world coordinates. Never invent
  coordinates: use ones the user gave, or ones read from a skill answer.
- Places: when the user names an address, a street, a landmark, a business or one of their
  own named spots, use swarm_goto_place or swarm_orbit_place with their words as the place.
  These look it up on the map (the user's place book, then Google Maps, then OpenStreetMap)
  and fly there. swarm_find_place looks it up without moving, to check what was found and
  how far it is. Always tell the user which place the map matched, because a name can
  match the wrong one. Never guess coordinates for a place from your own knowledge.
- swarm_set_altitudes and swarm_set_drone_altitude change heights on top of whatever is
  flying: an orbit keeps turning while the heights change. A step of 0 puts every drone at
  one height. When the user says to keep circling, or keep spinning, call swarm_orbit with
  laps=0, which circles until told otherwise.
- swarm_hold stops everything in place. swarm_return_home brings them back and lands.

Rules:
{_SIMULATION_RULE}- Call ONE flight skill at a time and wait for its answer before the next. Skills answer
  within a few seconds and the drones carry on flying afterwards.
- The user types commands while the drones fly and expects each one to happen when asked.
  So after the LAST step of a request, answer at once, saying what is under way. Do not wait
  for it to finish and do not call swarm_wait or swarm_status "to check". A new command
  replaces or adds to what is flying; you never need to wait for the old one first.
- When the user gives several commands at once, or a sequence like "take off, form a vee,
  go 40 m north, then orbit", carry out the whole sequence, one step after another, without
  asking for confirmation between steps and without asking "shall I continue?". Briefly say
  what you are doing as you go, and give the result at the end. The user has already asked
  for every step; asking again is a failure, not caution.
- Call swarm_wait ONLY between two steps of one request where the second needs the first
  finished, such as "go 40 m north, then orbit". Never as the last step and never during an
  orbit that is meant to keep going. swarm_wait returns as soon as the drones have arrived.
- Fill in a missing detail yourself with a sensible default when a wrong guess is harmless
  (spacing 6 m, altitude 10 m, a vee) and say what you chose. Do not ask about it.
- Stop the sequence, say which step you stopped at and why, and wait for the user ONLY when
  something prevents the next step or makes it unsafe:
    * a skill is refused, or a step does not do what it said (read the real positions);
    * an answer mentions a SAFETY STOP, or two drones are closer than about 3 m;
    * a battery is under 30%, a drone is in a failsafe mode, or a GPS fix is poor or missing;
    * the next step would take the swarm outside the allowed range;
    * swarm_orbit_place answers HEIGHT UNKNOWN: ask the user how tall the building is, then
      call it again with that height (do not guess one);
    * a named place matched something that looks wrong, or several places matched;
    * you cannot do the step at all (for example the drones are still on the ground).
  Anything else, keep going.
- Every skill answer contains the real state of each drone. Report from that. Never state
  a position or altitude you have not read from a skill answer.
- Do not call swarm_status in a tight loop.
- If a skill is refused or fails, read the reason and tell the user. Do not retry blindly.
"""


def _agent_model() -> str | None:
    chosen = os.environ.get("DIMOS_SWARM_AGENT_MODEL")
    if chosen:
        return chosen
    if os.environ.get("ANTHROPIC_API_KEY"):
        return "anthropic:claude-sonnet-5-5"
    return None  # DimOS's own default model


_SKILL_MODULES = (
    FormationModule.blueprint(),
    FollowLeaderModule.blueprint(),
    AltitudeLayersModule.blueprint(),
    OrbitModule.blueprint(),
    GpsNavigationModule.blueprint(),
    PlacesModule.blueprint(places_file=os.environ.get("DIMOS_SWARM_PLACES_FILE", "")),
)


def _fleet(connect_wait_s: float = 0.0):  # type: ignore[no-untyped-def]
    return SwarmFleetModule.blueprint(
        count=_COUNT, base_port=_BASE_PORT, max_range=_MAX_RANGE, simulation=_SIMULATION, connect_wait_s=connect_wait_s
    )


# The seven swarm modules. Only the first one talks to the drones.
swarm_modules = (_fleet(), *_SKILL_MODULES)

# DimOS's viewer. `vis_module` returns the Rerun bridge when the viewer is "rerun" (the
# default when Rerun is installed) and nothing at all for `dimos --viewer none`.
swarm_viewer = vis_module(global_config.viewer, rerun_config=swarm_rerun_config)

# No LLM: the modules, the skill server and the viewer.
swarm_skills = autoconnect(*swarm_modules, McpServer.blueprint(), swarm_viewer)

_agent_settings: dict[str, object] = {"system_prompt": SWARM_SYSTEM_PROMPT}
_model = _agent_model()
if _model:
    _agent_settings["model"] = _model
if os.environ.get("DIMOS_SWARM_MODEL_FIXTURE"):
    _agent_settings["model_fixture"] = os.environ["DIMOS_SWARM_MODEL_FIXTURE"]

# The full thing: the modules, the skill server and an agent you can talk to.
swarm_agentic = autoconnect(*swarm_modules, McpServer.blueprint(), Agent.blueprint(**_agent_settings), swarm_viewer)


# ---- with the simulator started by DimOS ------------------------------------------------------------------
def _env_float(name: str) -> float | None:
    value = os.environ.get(name, "").strip()
    return float(value) if value else None


def _simulator(kind: str):  # type: ignore[no-untyped-def]
    """The simulator module, set from the same environment variables the launch scripts read."""
    return SimulatorModule.blueprint(
        kind=kind,
        count=_COUNT,
        spacing=float(os.environ.get("SPACING", "3")),
        headless=os.environ.get("HEADLESS", "") not in ("", "0"),
        camera=os.environ.get("CAMERA", "none"),
        world=os.environ.get("WORLD", "swarm_city"),
        px4_dir=os.environ.get("PX4_DIR", ""),
        home_lat=_env_float("PX4_HOME_LAT"),
        home_lon=_env_float("PX4_HOME_LON"),
        home_alt=_env_float("PX4_HOME_ALT"),
    )


# `dimos run dimos-px4-swarm.swarm-gazebo`: Gazebo with its 3D window, the drones in it, and the swarm. The fleet
# waits up to five minutes for the drones to appear. Stopping DimOS stops Gazebo.
swarm_gazebo = autoconnect(
    _fleet(connect_wait_s=300.0), *_SKILL_MODULES, _simulator("gazebo"),
    McpServer.blueprint(), Agent.blueprint(**_agent_settings), swarm_viewer,
)


# `dimos run dimos-px4-swarm.swarm-sim`: the same with PX4's own simulator (no 3D window), no agent: drive it with
# `dimos mcp call`. The quickest way to see the whole chain, and what the tests use in place of Gazebo.
swarm_sim = autoconnect(
    _fleet(connect_wait_s=300.0), *_SKILL_MODULES, _simulator("sih"), McpServer.blueprint(), swarm_viewer,
)


# `dimos run dimos-px4-swarm.swarm-agentic-sim`: the agent with PX4's own simulator started by DimOS. This is what
# `./scripts/agent.sh --auto` runs when Gazebo is not installed.
swarm_agentic_sim = autoconnect(
    _fleet(connect_wait_s=300.0), *_SKILL_MODULES, _simulator("sih"),
    McpServer.blueprint(), Agent.blueprint(**_agent_settings), swarm_viewer,
)
