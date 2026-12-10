"""SimulatorModule: starts the simulator (Gazebo with its 3D window, or PX4's SIH) with DimOS and stops it with DimOS.

Add it to a blueprint beside SwarmFleetModule and `dimos run` brings the whole thing up: the simulator, the drones
inside it and the swarm. Stopping DimOS stops the simulator too. It talks to nothing on a stream: the fleet module
finds the drones on their UDP ports as soon as they exist (see `connect_wait_s` on SwarmFleetConfig).
"""
from __future__ import annotations

from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.utils.logging_config import setup_logger

from ..simulator import SimulatorProcess, SimulatorSettings

logger = setup_logger()


class SimulatorConfig(ModuleConfig):
    kind: str = "sih"                   # "sih" (PX4's own, no 3D, the default) or "gazebo" (optional, unverified)
    count: int = 3
    spacing: float = 3.0                # metres between start points, east to west
    headless: bool = False              # Gazebo without its window
    camera: str = "none"                # Gazebo: "down" puts a camera under every drone
    world: str = "swarm_city"           # Gazebo: a world in worlds/, or "default" for PX4's own empty one
    px4_dir: str = ""
    log_dir: str = ""
    home_lat: float | None = None       # where the drones start (needed together with home_lon)
    home_lon: float | None = None
    home_alt: float | None = None
    ready_timeout: float = 240.0
    script: str = ""
    check_tool: str | None = None


class SimulatorModule(Module):
    """Runs one of the scripts in scripts/ for as long as DimOS runs."""

    config: SimulatorConfig

    def __init__(self, **kwargs) -> None:  # type: ignore[no-untyped-def]
        super().__init__(**kwargs)
        c = self.config
        self._sim = SimulatorProcess(
            SimulatorSettings(
                kind=c.kind, count=c.count, spacing=c.spacing, headless=c.headless, camera=c.camera, world=c.world,
                px4_dir=c.px4_dir, log_dir=c.log_dir, home_lat=c.home_lat, home_lon=c.home_lon, home_alt=c.home_alt,
                ready_timeout=c.ready_timeout, script=c.script, check_tool=c.check_tool,
            )
        )

    @rpc
    def start(self) -> None:
        super().start()
        problem = self._sim.start()
        if problem:
            logger.error(f"Simulator: {problem}")
        else:
            logger.info(f"Simulator: starting {self.config.kind} with {self.config.count} drone(s) ...")

    @rpc
    def stop(self) -> None:
        self._sim.stop()
        super().stop()

    @skill
    def simulator_status(self) -> str:
        """Say whether the simulator is starting, running or stopped, and why."""
        return self._sim.status_text()

    @skill
    def simulator_world(self) -> str:
        """Say what is in the Gazebo world and which building is the tallest. Offer the answer to the person as a
        suggestion for the tallest point; their own answer to swarm_set_tallest_point still decides."""
        return self._sim.world_text() or "This simulator has no world file to read."
