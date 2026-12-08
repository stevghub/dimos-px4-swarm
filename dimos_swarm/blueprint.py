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
    SwarmFleetModule,
)
from .rerun_view import swarm_rerun_config

_COUNT = int(os.environ.get("DIMOS_SWARM_COUNT", "3"))
_BASE_PORT = int(os.environ.get("DIMOS_SWARM_BASE_PORT", "14540"))
_MAX_RANGE = float(os.environ.get("DIMOS_SWARM_MAX_RANGE", "1000"))

SWARM_SYSTEM_PROMPT = f"""\
You fly a group of {_COUNT} PX4 quadcopters in a simulator as one swarm. Talk naturally
with the user and fly with the swarm_* skills.

How the swarm works:
- Positions are in metres north and east of where drone 1 took off. Headings are compass
  degrees (0 north, 90 east, 180 south, 270 west).
- Every drone flies at its own altitude layer. That is what keeps them apart when their
  paths cross, so keep the layers at least 2 m apart unless the user insists.
- swarm_formation holds a rigid shape (line, column, vee, echelon, ring, x). Move it with
  swarm_move and turn it with swarm_turn. With three drones, 'x' gives the centre and
  two arms; say so if the user asks for an X.
- swarm_follow_leader makes one drone lead and the others trail it. swarm_move then
  moves the leader.
- swarm_orbit circles a point such as a building. Ask for the radius if the user has not
  given one and you cannot tell how big the building is.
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
- Before circling a building, check that the altitude layers are above its height. If you
  do not know the height, ask.
- swarm_set_altitudes and swarm_set_drone_altitude change heights in any mode.
- swarm_hold stops everything in place. swarm_return_home brings them back and lands.

Rules:
- Call ONE flight skill at a time and wait for its answer before the next.
- Every skill answer contains the real state of each drone. Report from that. Never state
  a position or altitude you have not read from a skill answer.
- Long moves and orbits return before they finish. Use swarm_status to follow progress;
  do not call it in a tight loop.
- If an answer mentions a SAFETY STOP, tell the user what it says and wait for instructions.
- If a skill is refused or fails, read the reason and tell the user. Do not retry blindly.
"""


def _agent_model() -> str | None:
    chosen = os.environ.get("DIMOS_SWARM_AGENT_MODEL")
    if chosen:
        return chosen
    if os.environ.get("ANTHROPIC_API_KEY"):
        return "anthropic:claude-sonnet-5-5"
    return None  # DimOS's own default model


# The seven swarm modules. Only the first one talks to the drones.
swarm_modules = (
    SwarmFleetModule.blueprint(count=_COUNT, base_port=_BASE_PORT, max_range=_MAX_RANGE),
    FormationModule.blueprint(),
    FollowLeaderModule.blueprint(),
    AltitudeLayersModule.blueprint(),
    OrbitModule.blueprint(),
    GpsNavigationModule.blueprint(),
    PlacesModule.blueprint(places_file=os.environ.get("DIMOS_SWARM_PLACES_FILE", "")),
)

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
