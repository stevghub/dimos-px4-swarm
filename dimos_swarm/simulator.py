"""Start and stop a simulator (PX4 in Gazebo, or PX4's own SIH) from Python, without DimOS.

`SimulatorProcess` runs one of this repo's launch scripts the way you would in a terminal: it passes the
settings as environment variables, keeps the script's output in a log, notices when the script says the drones
are up, and stops everything, the 3D window included, when asked. The DimOS module in
`modules/simulator_module.py` is a thin wrapper around it.
"""
from __future__ import annotations

import os
import shutil
import signal
import subprocess
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

from . import gazebo_world

SCRIPTS = Path(__file__).resolve().parent.parent / "scripts"
KINDS = {"gazebo": "sim_gazebo.sh", "sih": "sim_sih.sh"}
READY_TEXT = "drone(s) running"      # printed by both launch scripts once every instance is up
TOOL_FOR = {"gazebo": "gz", "sih": ""}   # a program the kind needs on the PATH, checked before starting


@dataclass
class SimulatorSettings:
    kind: str = "sih"               # PX4's own simulator; "gazebo" is optional and unverified
    count: int = 3
    spacing: float = 3.0
    headless: bool = False
    camera: str = "none"            # Gazebo only: "none" or "down"
    world: str = "swarm_city"       # Gazebo only: a file in worlds/ (without .sdf), or "default" for PX4's own empty world
    px4_dir: str = ""               # "" = the script's own default (~/PX4-Autopilot)
    log_dir: str = ""
    home_lat: float | None = None
    home_lon: float | None = None
    home_alt: float | None = None
    ready_timeout: float = 240.0
    script: str = ""                # "" = the script that goes with `kind`; set to run another one
    check_tool: str | None = None   # None = the tool that goes with `kind`; "" = check nothing


@dataclass
class SimulatorProcess:
    settings: SimulatorSettings = field(default_factory=SimulatorSettings)

    def __post_init__(self) -> None:
        self._proc: subprocess.Popen | None = None
        self._log_path = ""
        self._ready = threading.Event()
        self._started_at = 0.0
        self._problem = ""
        self._lock = threading.Lock()

    # ---- what would be run -------------------------------------------------------------

    def script_path(self) -> Path:
        s = self.settings
        return Path(s.script) if s.script else SCRIPTS / KINDS[s.kind]

    def environment(self) -> dict[str, str]:
        s = self.settings
        env = dict(os.environ)
        env.update(COUNT=str(s.count), SPACING=f"{s.spacing:g}", ASK_START="0", READY_TIMEOUT=str(int(s.ready_timeout)))
        if s.headless:
            env["HEADLESS"] = "1"
        if s.kind == "gazebo":
            env["CAMERA"] = s.camera
            env["WORLD"] = s.world
        if s.px4_dir:
            env["PX4_DIR"] = s.px4_dir
        if s.log_dir:
            env["LOG_DIR"] = s.log_dir
        for name, value in (("PX4_HOME_LAT", s.home_lat), ("PX4_HOME_LON", s.home_lon), ("PX4_HOME_ALT", s.home_alt)):
            if value is not None:
                env[name] = f"{value:g}" if name == "PX4_HOME_ALT" else f"{value:.7f}"
        return env

    def preflight(self) -> str:
        """Why the simulator cannot be started, or "" if nothing is in the way."""
        s = self.settings
        if s.kind not in KINDS and not s.script:
            return f"Unknown simulator '{s.kind}'. Use one of: {', '.join(KINDS)}."
        if s.count < 1 or s.count > 10:
            return "The number of drones must be between 1 and 10."
        if s.kind == "gazebo" and s.camera not in ("none", "down"):
            return "camera must be 'none' or 'down'."
        if s.kind == "gazebo" and s.world != "default" and not (gazebo_world.WORLDS_DIR / f"{s.world}.sdf").is_file():
            return f"World '{s.world}' not found in {gazebo_world.WORLDS_DIR}. Use one of: {', '.join(worlds()) or 'default'}, default."
        if not self.script_path().is_file():
            return f"Launch script not found: {self.script_path()}."
        tool = TOOL_FOR.get(s.kind, "") if s.check_tool is None else s.check_tool
        if tool and shutil.which(tool) is None:
            return f"'{tool}' is not installed, so {s.kind} cannot start. Install it, or choose another simulator."
        if s.kind == "gazebo" and not s.headless and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
            return "There is no screen to open the Gazebo window on. Set headless=True, or run this from the desktop."
        return ""

    # ---- running it -------------------------------------------------------------------

    def start(self, cancel: threading.Event | None = None) -> str:
        """Launch the simulator in the background. Returns "" or the reason it did not start.

        `cancel` follows DimOS's `DimSimProcess.start(cancel=...)`: set before the launch, nothing is launched.
        """
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return ""
            if cancel is not None and cancel.is_set():
                return "Start cancelled."
            problem = self.preflight()
            if problem:
                self._problem = problem
                return problem
            log_dir = Path(self.settings.log_dir or Path.home() / ".px4-swarm-logs")
            log_dir.mkdir(parents=True, exist_ok=True)
            self._log_path = str(log_dir / f"simulator_{self.settings.kind}.log")
            self._ready.clear()
            self._problem = ""
            with open(self._log_path, "wb") as log:
                self._proc = subprocess.Popen(
                    ["bash", str(self.script_path())],
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                    env=self.environment(), cwd=str(self.script_path().parent.parent),
                    start_new_session=True,    # its own process group, so stopping it stops every child
                )
            self._started_at = time.monotonic()
            threading.Thread(target=self._watch, name="simulator-watch", daemon=True).start()
            return ""

    def _watch(self) -> None:
        proc = self._proc
        while proc is not None and proc.poll() is None:
            if READY_TEXT in self.log_text():
                self._ready.set()
                return
            time.sleep(0.5)
        if READY_TEXT in self.log_text():     # it said so and then ended
            self._ready.set()
        elif proc is not None:
            self._problem = f"The simulator exited with code {proc.returncode} before it was ready."

    def wait_ready(self, timeout: float | None = None, cancel: threading.Event | None = None) -> bool:
        """Wait until every drone is up. `cancel` set ends the wait early (False), as in DimOS's `DimSimProcess`."""
        end = time.monotonic() + (self.settings.ready_timeout if timeout is None else timeout)
        while time.monotonic() < end:
            if self._ready.wait(0.2):
                return True
            if cancel is not None and cancel.is_set():
                return False
        return self._ready.is_set()

    def running(self) -> bool:
        return self._proc is not None and self._proc.poll() is None

    def ready(self) -> bool:
        return self._ready.is_set() and self.running()

    def log_text(self, last_lines: int = 0) -> str:
        try:
            text = Path(self._log_path).read_text(errors="replace")
        except OSError:
            return ""
        return "\n".join(text.splitlines()[-last_lines:]) if last_lines else text

    def stop(self, grace: float = 20.0) -> None:
        """Stop the simulator and everything it started. Ctrl+C first (the script cleans up after itself), then force."""
        with self._lock:
            proc = self._proc
            self._proc = None
        if proc is None:
            return
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
                proc.wait(timeout=grace)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass
        # Whatever the script left behind (programs started in the background ignore Ctrl+C): stop the whole group.
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        self._ready.clear()

    def status_text(self) -> str:
        s = self.settings
        if self._problem and not self.running():
            return f"Simulator ({s.kind}) is not running: {self._problem}"
        if self.ready():
            return f"Simulator ({s.kind}) is running with {s.count} drone(s){self._world_text()}. Log: {self._log_path}"
        if self.running():
            waited = time.monotonic() - self._started_at
            return f"Simulator ({s.kind}) is starting ({waited:.0f} s so far). Log: {self._log_path}"
        return f"Simulator ({s.kind}) has not been started."

    def world_text(self) -> str:
        """What the world file says about its tallest building ("" for PX4's empty world or another simulator)."""
        s = self.settings
        if s.kind != "gazebo" or s.world == "default":
            return ""
        try:
            return gazebo_world.load(s.world).tallest_text()
        except (OSError, ValueError) as exc:
            return f"World '{s.world}' could not be read: {exc}"

    def _world_text(self) -> str:
        return f" in world '{self.settings.world}'" if self.settings.kind == "gazebo" and self.settings.world != "default" else ""


def worlds() -> list[str]:
    """The worlds this repo ships, by name."""
    return sorted(p.stem for p in gazebo_world.WORLDS_DIR.glob("*.sdf"))
