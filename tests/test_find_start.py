"""The simulator's start-point lookup (scripts/find_start.py): a name in, coordinates out, no network."""
import importlib.util
import json
from pathlib import Path

SCRIPT = Path(__file__).resolve().parent.parent / "scripts" / "find_start.py"


def load():
    spec = importlib.util.spec_from_file_location("find_start", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def fake_osm(results):
    def fetch(request):
        assert "nominatim" in request.full_url
        return json.dumps(results).encode()
    return fetch


def test_a_name_comes_back_as_tab_separated_coordinates(capsys, monkeypatch):
    monkeypatch.setenv("DIMOS_SWARM_PLACES_FILE", "/nonexistent.json")
    monkeypatch.delenv("GOOGLE_MAPS_API_KEY", raising=False)
    fetch = fake_osm([{"lat": "37.8199", "lon": "-122.4783", "name": "Golden Gate Bridge",
                       "display_name": "Golden Gate Bridge, San Francisco, California"}])
    assert load().main(["Golden", "Gate", "Bridge"], fetch=fetch) == 0
    lat, lon, source, name = capsys.readouterr().out.rstrip("\n").split("\t")
    assert (float(lat), float(lon)) == (37.8199, -122.4783)
    assert source == "OpenStreetMap" and "San Francisco" in name


def test_nothing_found_says_so_and_fails(capsys, monkeypatch):
    monkeypatch.setenv("DIMOS_SWARM_PLACES_FILE", "/nonexistent.json")
    monkeypatch.delenv("GOOGLE_MAPS_API_KEY", raising=False)
    assert load().main(["Atlantis"], fetch=fake_osm([])) == 1
    assert "Could not find 'Atlantis'" in capsys.readouterr().err


def test_no_network_is_reported_not_a_crash(capsys, monkeypatch):
    monkeypatch.setenv("DIMOS_SWARM_PLACES_FILE", "/nonexistent.json")
    monkeypatch.delenv("GOOGLE_MAPS_API_KEY", raising=False)

    def broken(request):
        raise OSError("network unreachable")
    assert load().main(["Zurich"], fetch=broken) == 1
    assert "network unreachable" in capsys.readouterr().err


def test_it_does_not_pull_in_the_flying_code():
    """Run in a fresh Python: the simulator script uses the system Python, which has no MAVLink library."""
    import subprocess
    import sys
    code = (
        "import importlib.util, sys; "
        f"s = importlib.util.spec_from_file_location('fs', {str(SCRIPT)!r}); m = importlib.util.module_from_spec(s); "
        "s.loader.exec_module(m); m.load_places(); "
        "print('dimos_swarm.fleet' in sys.modules or 'dimos_swarm.px4_link' in sys.modules)"
    )
    out = subprocess.run([sys.executable, "-I", "-c", code], capture_output=True, text=True, check=True).stdout.strip()
    assert out == "False"
