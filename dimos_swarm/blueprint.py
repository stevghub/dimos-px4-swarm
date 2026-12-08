"""DimOS blueprints for the swarm.

Two are registered (see pyproject.toml), and `dimos list` shows them under
external blueprints:

  dimos-px4-swarm.swarm-agentic   the fleet + skill server + LLM agent.
                                  Talk to it with `dimos humancli`.
  dimos-px4-swarm.swarm-skills    the fleet + skill server, no LLM.
                                  Call skills by hand: `dimos mcp call swarm_takeoff`.
                                  Needs no API key, so it is the one to debug with.

Settings (environment variables):
  DIMOS_SWARM_COUNT          number of drones (default 3)
  DIMOS_SWARM_BASE_PORT      first drone's MAVLink UDP port (default 14540)
  DIMOS_SWARM_AGENT_MODEL    LLM for the agent, e.g. anthropic:claude-sonnet-5-5 or gpt-4o.
                             Unset: Claude if ANTHROPIC_API_KEY is set, else DimOS's default.
  DIMOS_SWARM_MODEL_FIXTURE  path to a recorded-answers file, for tests without an LLM
"""
from __future__ import annotations

import os

from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect

from .swarm_module import SwarmModule

_COUNT = int(os.environ.get("DIMOS_SWARM_COUNT", "3"))
_BASE_PORT = int(os.environ.get("DIMOS_SWARM_BASE_PORT", "14540"))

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


_swarm = SwarmModule.blueprint(count=_COUNT, base_port=_BASE_PORT)

# No LLM: skills only.
swarm_skills = autoconnect(_swarm, McpServer.blueprint())

_agent_settings: dict[str, object] = {"system_prompt": SWARM_SYSTEM_PROMPT}
_model = _agent_model()
if _model:
    _agent_settings["model"] = _model
if os.environ.get("DIMOS_SWARM_MODEL_FIXTURE"):
    _agent_settings["model_fixture"] = os.environ["DIMOS_SWARM_MODEL_FIXTURE"]

# The full thing: skills plus an agent you can talk to.
swarm_agentic = autoconnect(_swarm, McpServer.blueprint(), Agent.blueprint(**_agent_settings))
