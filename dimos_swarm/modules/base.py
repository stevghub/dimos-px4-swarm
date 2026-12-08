"""What every behaviour module has in common.

A behaviour module (formation, follow the leader, altitude layers, orbit, GPS,
places) never touches a drone. It has two connections to the fleet module:

  In stream   `swarm_state: In[SwarmState]`. DimOS connects it to the fleet
              module's `swarm_state` Out because the name and the type match.
              This is how the module knows where the drones are.
  Spec        `_fleet: SwarmFleetSpec`. DimOS injects a proxy for the fleet
              module, and calling it is an RPC. This is how the module asks
              for something to happen.

So data flows one way on the stream and commands go the other way by RPC,
which is the usual split in DimOS: streams for what keeps changing, RPC for
"do this and tell me whether you did".
"""
from __future__ import annotations

import time
from typing import Any

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.utils.logging_config import setup_logger
from reactivex.disposable import Disposable

from ..messages import SwarmState
from ..spec import SwarmFleetSpec, refused

logger = setup_logger()

SETTLE_WAIT_S = 3.0    # how long a skill waits for the drones before answering; they keep flying after it


class SwarmSkillModule(Module):
    """Base class: receives the swarm's state on a stream and can call the fleet module."""

    swarm_state: In[SwarmState]

    _fleet: SwarmFleetSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._state: SwarmState | None = None
        self._state_messages = 0     # how many snapshots have arrived on the stream

    @rpc
    def start(self) -> None:
        super().start()
        # In.subscribe returns an "unsubscribe" function; wrapping it in a Disposable
        # lets DimOS call it for us when the module stops.
        self.register_disposable(Disposable(self.swarm_state.subscribe(self._on_state)))

    @rpc
    def stop(self) -> None:
        super().stop()

    def _on_state(self, state: SwarmState) -> None:
        if self._state_messages == 0:
            # Said once, so the log shows the stream really is wired to this module.
            logger.info(f"{type(self).__name__}: receiving swarm_state")
        self._state_messages += 1
        self._state = state

    # ---- helpers for skills -------------------------------------------------------

    def _latest(self) -> SwarmState:
        """The newest swarm state: from the stream if one has arrived, otherwise asked for by RPC."""
        state = self._state
        if state is None or time.time() - state.stamp > 2.0:
            state = self._fleet.fleet_state()
            self._state = state
        return state

    def _report(self, answer: str, wait: bool = True, timeout: float = SETTLE_WAIT_S) -> str:
        """Finish a skill: pass a refusal straight back, otherwise wait for the drones and describe them.

        The waiting is done by watching the `swarm_state` stream for a snapshot,
        newer than the command, that says every drone has arrived.
        """
        if refused(answer):
            return answer
        sent = time.time()
        note = ""
        if wait:
            deadline = sent + timeout
            arrived = False
            while time.time() < deadline:
                state = self._state
                if state is not None and state.stamp > sent + 0.5 and state.settled:
                    arrived = True
                    break
                time.sleep(0.1)
            if not arrived:
                note = " Under way; the drones keep flying while you give the next command."
        else:
            time.sleep(0.5)   # let one fresh snapshot arrive, so the report shows the new behaviour
        state = self._state if self._state is not None and self._state.stamp >= sent else self._fleet.fleet_state()
        return f"{answer}{note}\n{state.text}"
