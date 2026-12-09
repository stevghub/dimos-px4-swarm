"""Circling a building: the outline and roof height from OpenStreetMap, and the Street View photo.

No network. The replies are in the formats the services document: Nominatim's `jsonv2`
reverse lookup with `extratags` and `polygon_geojson`, and Google's Street View Static API
(a JSON metadata reply, then a JPEG).
"""
import json
import math
from types import SimpleNamespace

import pytest

from dimos_swarm import places, streetview

CENTRE = (37.8024, -122.4058)


def square_around(lat, lon, half_m):
    """A square outline, half_m from the centre to each side, as GeoJSON [lon, lat] points."""
    d_lat = half_m / 111_320.0
    d_lon = half_m / (111_320.0 * math.cos(math.radians(lat)))
    ring = [[lon - d_lon, lat - d_lat], [lon + d_lon, lat - d_lat], [lon + d_lon, lat + d_lat],
            [lon - d_lon, lat + d_lat], [lon - d_lon, lat - d_lat]]
    return {"type": "Polygon", "coordinates": [ring]}


def reverse_reply(extratags=None, half_m=20.0, category="building"):
    return {
        "category": category, "type": "yes", "lat": str(CENTRE[0]), "lon": str(CENTRE[1]),
        "extratags": extratags or {}, "geojson": square_around(*CENTRE, half_m),
    }


class Net:
    def __init__(self, reply=None, error=None):
        self.reply, self.error, self.requests = reply, error, []

    def __call__(self, request):
        self.requests.append(request)
        if self.error:
            raise self.error
        return json.dumps(self.reply).encode()


# ---- the building's outline and height ---------------------------------------------------

def test_the_outline_gives_how_far_the_building_reaches():
    info = places.building_at(*CENTRE, fetch=Net(reverse_reply(half_m=20.0)))
    assert info["reach_m"] == pytest.approx(20.0 * math.sqrt(2.0), rel=0.02)   # corner of a 40 m square


def test_a_height_tag_is_used_as_it_is():
    info = places.building_at(*CENTRE, fetch=Net(reverse_reply({"height": "45"})))
    assert (info["height_m"], info["height_source"]) == (45.0, "OpenStreetMap height tag")


@pytest.mark.parametrize("tag,metres", [("45 m", 45.0), ("12,5", 12.5), ("150 ft", 45.72)])
def test_heights_are_read_however_openstreetmap_writes_them(tag, metres):
    assert places.building_at(*CENTRE, fetch=Net(reverse_reply({"height": tag})))["height_m"] == pytest.approx(metres)


def test_floors_are_turned_into_an_estimated_height_and_say_so():
    info = places.building_at(*CENTRE, fetch=Net(reverse_reply({"building:levels": "10"})))
    assert info["height_m"] == pytest.approx(32.0)
    assert "estimated from 10 floors" in info["height_source"]


def test_a_missing_height_is_unknown_not_zero():
    info = places.building_at(*CENTRE, fetch=Net(reverse_reply({})))
    assert info["height_m"] is None and info["reach_m"] is not None


def test_nonsense_heights_are_ignored():
    for bad in ("tall", "-3", "0", "5000", ""):
        assert places.building_at(*CENTRE, fetch=Net(reverse_reply({"height": bad})))["height_m"] is None


def test_a_road_is_not_a_building():
    assert places.building_at(*CENTRE, fetch=Net(reverse_reply(category="highway"))) is None
    assert places.building_at(*CENTRE, fetch=Net({"error": "Unable to geocode"})) is None


def test_the_lookup_asks_for_the_building_outline_and_tags():
    net = Net(reverse_reply())
    places.building_at(*CENTRE, fetch=net)
    url = net.requests[0].full_url
    assert url.startswith(places.OSM_REVERSE_URL) and "polygon_geojson=1" in url and "extratags=1" in url


def test_a_failed_building_lookup_leaves_the_place_as_it_was():
    place = places.Place("Tower", *CENTRE, "Google Maps", size_m=30.0)
    places.add_building_info(place, fetch=Net(error=OSError("offline")))
    assert (place.reach_m, place.height_m) == (None, None) and place.size_m == 30.0


def test_the_radius_comes_from_the_outline_when_there_is_one():
    outline = places.Place("T", *CENTRE, "x", size_m=10.0, reach_m=40.0)
    assert outline.suggested_orbit_radius() == 52            # 40 m reach + 12 m margin
    box_only = places.Place("T", *CENTRE, "x", size_m=40.0)
    assert box_only.suggested_orbit_radius() == 32           # old rule: half the size + margin


def test_a_building_lookup_is_only_made_when_asked_for():
    net = Net(reverse_reply({"height": "30"}))
    plain = places.find_place("47.1, 8.2", fetch=net)
    assert plain.height_m is None and not net.requests
    built = places.find_place("47.1, 8.2", fetch=net, building=True)
    assert built.height_m == 30.0 and len(net.requests) == 1


def test_the_description_mentions_the_height_and_where_it_came_from():
    text = places.Place("T", *CENTRE, "x", height_m=45.0, height_source="OpenStreetMap height tag").describe()
    assert "roof about 45 m high (OpenStreetMap height tag)" in text


# ---- Street View ------------------------------------------------------------------------------

JPEG = b"\xff\xd8\xff\xe0" + b"fake picture" + b"\xff\xd9"


class GoogleNet:
    def __init__(self, meta, image=JPEG, error=None):
        self.meta, self.image, self.error, self.requests = meta, image, error, []

    def __call__(self, request):
        self.requests.append(request)
        if self.error:
            raise self.error
        if "/metadata" in request.full_url:
            return json.dumps(self.meta).encode()
        return self.image


OK_META = {"status": "OK", "pano_id": "PANO1", "date": "2023-05", "copyright": "© Google",
           "location": {"lat": CENTRE[0] - 0.0004, "lng": CENTRE[1]}}   # about 44 m south of the address


def test_the_photo_is_taken_from_the_street_and_turned_to_face_the_address(tmp_path):
    net = GoogleNet(OK_META)
    view = streetview.fetch_street_view(*CENTRE, "KEY", fetch=net, out_dir=str(tmp_path))
    assert view.heading == pytest.approx(0.0, abs=1.0)            # the camera is south of it, so it faces north
    assert view.distance_m == pytest.approx(44.5, abs=1.5)
    assert (tmp_path / "latest.jpg").read_bytes() == JPEG
    assert "heading=0" in net.requests[1].full_url and "pano=PANO1" in net.requests[1].full_url


def test_a_new_photo_replaces_the_last_one(tmp_path):
    streetview.fetch_street_view(*CENTRE, "KEY", fetch=GoogleNet(OK_META, image=JPEG + b"1"), out_dir=str(tmp_path))
    streetview.fetch_street_view(*CENTRE, "KEY", fetch=GoogleNet(OK_META, image=JPEG + b"2"), out_dir=str(tmp_path))
    assert [p.name for p in tmp_path.iterdir()] == ["latest.jpg"]
    assert (tmp_path / "latest.jpg").read_bytes().endswith(b"2")


@pytest.mark.parametrize("status,words", [
    ("ZERO_RESULTS", "no Street View imagery"), ("REQUEST_DENIED", "Street View Static API"),
    ("OVER_QUERY_LIMIT", "quota"),
])
def test_when_google_says_no_the_reason_is_in_words(status, words, tmp_path):
    with pytest.raises(streetview.StreetViewError, match=words):
        streetview.fetch_street_view(*CENTRE, "KEY", fetch=GoogleNet({"status": status}), out_dir=str(tmp_path))


def test_an_error_page_instead_of_a_picture_is_refused(tmp_path):
    with pytest.raises(streetview.StreetViewError, match="did not return a picture"):
        streetview.fetch_street_view(*CENTRE, "KEY", fetch=GoogleNet(OK_META, image=b"<html>error</html>"),
                                     out_dir=str(tmp_path))


def test_the_api_key_never_appears_in_an_error(tmp_path):
    boom = OSError("could not reach https://maps.googleapis.com/maps/api/streetview/metadata?key=SECRETKEY")
    with pytest.raises(streetview.StreetViewError) as caught:
        streetview.fetch_street_view(*CENTRE, "SECRETKEY", fetch=GoogleNet(OK_META, error=boom), out_dir=str(tmp_path))
    assert "SECRETKEY" not in str(caught.value)


def test_no_key_means_no_request():
    net = GoogleNet(OK_META)
    with pytest.raises(streetview.StreetViewError, match="GOOGLE_MAPS_API_KEY"):
        streetview.fetch_street_view(*CENTRE, "", fetch=net)
    assert not net.requests


# ---- the skill: what "circle that building" does ------------------------------------------------

pytest.importorskip("dimos", reason="DimOS is not installed in this Python")
from dimos_swarm.modules import PlacesModule  # noqa: E402

ORIGIN = (37.8024, -122.4060)


class StubFleet:
    def __init__(self, set_altitudes_answer="Altitude layers set."):
        self.calls = []
        self.answer = set_altitudes_answer

    def fleet_set_altitudes(self, layers):
        self.calls.append(("altitudes", list(layers)))
        return self.answer

    def fleet_orbit(self, north, east, radius, laps, speed, clockwise, climb_first=None):
        self.calls.append(("orbit", round(radius), None if climb_first is None else list(climb_first)))
        return f"Circling at {radius:g} m."


def make_module(place, layers=(10.0, 13.0, 16.0), flying=True, settled=True, tallest=None):
    module = object.__new__(PlacesModule)
    state = SimpleNamespace(origin=ORIGIN, center=ORIGIN, flying=flying, settled=settled, altitudes=list(layers),
                            text="state text", max_range=1000.0, tallest=tallest)
    module._fleet = StubFleet()
    module._latest = lambda: state
    module._find = lambda text, building=False: place
    module._report = lambda lead, wait=True: lead
    module._show_street_view = lambda found: "Street view shown."
    return module


def tower(height, reach=30.0):
    return places.Place("Tower", *CENTRE, "OpenStreetMap", reach_m=reach, height_m=height,
                        height_source="OpenStreetMap height tag")


def test_a_tall_building_makes_the_drones_climb_before_the_circle_starts():
    module = make_module(tower(40.0))
    answer = module.swarm_orbit_place("Tower")
    # One call: the fleet climbs to 40 m roof + 10 m (same 3 m steps) and starts the circle once there,
    # so the agent is not held up for the climb.
    assert module._fleet.calls == [("orbit", 42, [50.0, 53.0, 56.0])]      # 30 m reach + 12 m margin
    assert "Street view shown" in answer
    assert "Climbing to 50-56 m first" in answer


def test_layers_that_already_clear_the_roof_are_left_alone():
    module = make_module(tower(12.0), layers=(30.0, 33.0, 36.0))
    answer = module.swarm_orbit_place("Tower")
    assert module._fleet.calls == [("orbit", 42, None)]
    assert "already clear the roof" in answer


def test_an_unknown_height_stops_the_circle_until_a_person_gives_one():
    """It used to say HEIGHT UNKNOWN and start the circle anyway, at whatever heights the drones had."""
    module = make_module(tower(None))
    answer = module.swarm_orbit_place("Tower")
    assert "HEIGHT UNKNOWN" in answer and "NOT started" in answer
    assert module._fleet.calls == []                       # nothing was flown
    module.swarm_orbit_place("Tower", height=25.0)        # the user answers; now it goes, above the roof
    assert module._fleet.calls == [("orbit", 42, [35.0, 38.0, 41.0])]


def test_an_unknown_height_uses_the_tallest_point_the_user_gave_for_the_area():
    module = make_module(tower(None), layers=(25.0, 28.0, 31.0), tallest=20.0)
    answer = module.swarm_orbit_place("Tower")
    assert "HEIGHT UNKNOWN" not in answer and "tallest point you gave (20 m)" in answer
    assert module._fleet.calls == [("orbit", 42, [30.0, 33.0, 36.0])]    # 20 m + 10 m clear


def test_a_height_from_the_user_beats_the_map():
    module = make_module(tower(8.0))
    module.swarm_orbit_place("Tower", height=60.0)
    assert module._fleet.calls[0][2] == [70.0, 73.0, 76.0]


def test_a_roof_too_high_to_clear_is_refused_and_nothing_moves():
    module = make_module(tower(115.0))
    answer = module.swarm_orbit_place("Tower")
    assert answer.startswith("Refused") or "Refused:" in answer
    assert module._fleet.calls == []


def test_nothing_is_changed_while_the_drones_are_on_the_ground():
    module = make_module(tower(40.0), flying=False)
    assert module.swarm_orbit_place("Tower").startswith("Not ready:")
    assert module._fleet.calls == []
