"""SimulatorProcess: starting, noticing ready, and stopping a simulator script (a stand-in script, no Gazebo needed)."""
import os
import stat
import time

import pytest

from dimos_swarm.simulator import SimulatorProcess, SimulatorSettings


def script(tmp_path, body):
    path = tmp_path / "fake_sim.sh"
    path.write_text("#!/usr/bin/env bash\n" + body)
    path.chmod(path.stat().st_mode | stat.S_IEXEC)
    return str(path)


def settings(tmp_path, body, **kw):
    return SimulatorSettings(kind="sih", script=script(tmp_path, body), log_dir=str(tmp_path / "logs"), check_tool="", **kw)


def wait_for(check, seconds=10.0):
    end = time.time() + seconds
    while time.time() < end:
        if check():
            return True
        time.sleep(0.1)
    return False


def test_it_starts_notices_ready_and_stops_the_whole_process_group(tmp_path):
    pidfile = tmp_path / "child.pid"
    body = f'sleep 300 & echo $! > {pidfile}; echo "[swarm] 3 drone(s) running"; wait\n'
    sim = SimulatorProcess(settings(tmp_path, body))
    assert sim.start() == ""
    assert sim.wait_ready(10) and sim.ready()
    assert "running with 3 drone(s)" in sim.status_text()
    child = int(pidfile.read_text())
    os.kill(child, 0)             # the child exists
    sim.stop(grace=5)
    assert wait_for(lambda: not _alive(child)), "the script's child was left running"
    assert not sim.running()


def _alive(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    try:    # a finished child nobody has collected yet still answers kill 0
        return "Z" not in open(f"/proc/{pid}/stat").read().split(")")[-1][:3]
    except OSError:
        return False


def test_the_settings_reach_the_script_as_environment_variables(tmp_path):
    out = tmp_path / "env.txt"
    body = f'env | grep -E "^(COUNT|SPACING|HEADLESS|CAMERA|PX4_HOME_LAT|PX4_HOME_LON|ASK_START)=" | sort > {out}; echo "drone(s) running"\n'
    sim = SimulatorProcess(settings(tmp_path, body, count=5, spacing=4.0, headless=True, home_lat=37.78097, home_lon=-122.40688))
    sim.settings.kind = "gazebo"
    sim.settings.camera = "down"
    assert sim.start() == ""
    assert sim.wait_ready(10)
    assert wait_for(out.exists)
    lines = set(out.read_text().split())
    assert {"COUNT=5", "SPACING=4", "HEADLESS=1", "CAMERA=down", "ASK_START=0",
            "PX4_HOME_LAT=37.7809700", "PX4_HOME_LON=-122.4068800"} <= lines


def test_a_script_that_dies_before_it_is_ready_is_reported(tmp_path):
    sim = SimulatorProcess(settings(tmp_path, 'echo "PX4 not found"; exit 3\n'))
    assert sim.start() == ""
    assert wait_for(lambda: not sim.running())
    assert wait_for(lambda: "code 3" in sim.status_text())
    assert not sim.ready()


def test_missing_gazebo_is_reported_without_starting_anything(tmp_path):
    s = SimulatorSettings(kind="gazebo", log_dir=str(tmp_path), headless=True, check_tool="definitely-not-a-program")
    sim = SimulatorProcess(s)
    problem = sim.start()
    assert "not installed" in problem and not sim.running()
    assert "not running" in sim.status_text()


@pytest.mark.parametrize("bad, text", [
    (dict(kind="mujoco"), "Unknown simulator"),
    (dict(count=0), "between 1 and 10"),
    (dict(kind="gazebo", camera="up", headless=True, check_tool=""), "camera"),
])
def test_bad_settings_are_refused_with_the_reason(bad, text):
    assert text in SimulatorProcess(SimulatorSettings(**bad)).preflight()


def test_gazebo_without_a_screen_asks_for_headless(monkeypatch):
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)
    problem = SimulatorProcess(SimulatorSettings(kind="gazebo", check_tool="")).preflight()
    assert "headless" in problem


def test_starting_twice_does_not_launch_a_second_simulator(tmp_path):
    sim = SimulatorProcess(settings(tmp_path, 'echo "drone(s) running"; sleep 300\n'))
    sim.start()
    first = sim._proc.pid
    sim.start()
    assert sim._proc.pid == first
    sim.stop(grace=5)


# ---- PX4's own simulator is the default; Gazebo is only used when asked for --------------------

def test_the_default_simulator_is_px4s_own_not_gazebo():
    pytest.importorskip("dimos", reason="DimOS is not installed in this Python")
    from dimos_swarm.modules.simulator_module import SimulatorConfig
    assert SimulatorSettings().kind == "sih"
    assert SimulatorConfig().kind == "sih"


def test_agent_auto_starts_the_px4_simulator_even_when_gazebo_is_installed(tmp_path):
    import subprocess
    from pathlib import Path
    venv = tmp_path / "venv"
    (venv / "bin").mkdir(parents=True)
    fake_dimos = venv / "bin" / "dimos"
    fake_dimos.write_text('#!/usr/bin/env bash\necho "DIMOS ARGS: $*"\n')
    fake_dimos.chmod(0o755)
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    fake_gz = bin_dir / "gz"
    fake_gz.write_text("#!/usr/bin/env bash\nexit 0\n")
    fake_gz.chmod(0o755)
    env = dict(os.environ, DIMOS_VENV=str(venv), PATH=f"{bin_dir}:{os.environ['PATH']}", ASK_START="0",
               ANTHROPIC_API_KEY="test", HOME=str(tmp_path), DIMOS_SWARM_VIEWER="none")
    script = Path(__file__).resolve().parent.parent / "scripts" / "agent.sh"
    done = subprocess.run(["bash", str(script), "--auto"], env=env, capture_output=True, text=True, timeout=30)
    assert "swarm-agentic-sim" in done.stdout and "swarm-gazebo" not in done.stdout, done.stdout + done.stderr
    assert "PX4's own" in done.stdout
