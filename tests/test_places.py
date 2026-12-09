"""Map knowledge, tested without the network.

The replies below are in the formats the two services document: Google's
Places API (New) text search, and OpenStreetMap's Nominatim `jsonv2`. A `fetch`
function stands in for the network and records what would have been sent.
"""
import json

import pytest

from dimos_swarm import places

GOOGLE_REPLY = {
    "places": [
        {
            "displayName": {"text": "Coit Tower", "languageCode": "en"},
            "formattedAddress": "1 Telegraph Hill Blvd, San Francisco, CA 94133, USA",
            "location": {"latitude": 37.8023949, "longitude": -122.4058222},
            "viewport": {
                "low": {"latitude": 37.8022500, "longitude": -122.4060000},
                "high": {"latitude": 37.8025400, "longitude": -122.4056400},
            },
        }
    ]
}

OSM_REPLY = [
    {
        "place_id": 100149,
        "lat": "37.8024200",
        "lon": "-122.4058400",
        "name": "Coit Tower",
        "display_name": "Coit Tower, 1, Telegraph Hill Boulevard, San Francisco, California, 94133, United States",
        "category": "tourism",
        "type": "attraction",
        "boundingbox": ["37.8022900", "37.8025500", "-122.4060100", "-122.4056700"],   # south, north, west, east
    }
]

BOOK = {
    "the office": {"name": "The Office", "lat": 37.78097, "lon": -122.40688, "size_m": 30},
    "pad a": {"name": "Pad A", "lat": 37.78020, "lon": -122.40771},
}


class FakeNetwork:
    """Answers requests by host, and remembers them."""

    def __init__(self, google=None, osm=None, google_error=None, osm_error=None):
        self.google, self.osm = google, osm
        self.google_error, self.osm_error = google_error, osm_error
        self.requests = []

    def __call__(self, request):
        self.requests.append(request)
        if "googleapis.com" in request.full_url:
            if self.google_error:
                raise self.google_error
            return json.dumps(self.google if self.google is not None else {}).encode()
        if self.osm_error:
            raise self.osm_error
        return json.dumps(self.osm if self.osm is not None else []).encode()


# ---- coordinates typed directly -----------------------------------------------------------

@pytest.mark.parametrize("text", ["47.3980, 8.5460", "47.3980 8.5460", " -33.8568,151.2153 "])
def test_coordinates_are_recognised_and_never_sent_anywhere(text):
    net = FakeNetwork()
    place = places.find_place(text, book={}, google_key="key", fetch=net)
    assert place.source == "coordinates"
    assert net.requests == []


@pytest.mark.parametrize("text", ["454 Natoma Street", "95, 200", "0, 0", "12"])
def test_things_that_are_not_coordinates(text):
    assert places.parse_coordinates(text) is None


# ---- the place book ---------------------------------------------------------------------------

@pytest.mark.parametrize("asked", ["the office", "The Office", "office", "  THE   OFFICE "])
def test_place_book_matches_however_the_name_is_typed(asked):
    net = FakeNetwork(google=GOOGLE_REPLY, osm=OSM_REPLY)
    place = places.find_place(asked, book=BOOK, google_key="key", fetch=net)
    assert (place.name, place.source) == ("The Office", "place book")
    assert (place.lat, place.lon) == (37.78097, -122.40688)
    assert net.requests == []            # your own names never leave the machine


def test_place_book_file(tmp_path):
    path = tmp_path / "places.json"
    path.write_text(json.dumps({"Pad A": {"lat": 37.7802, "lon": -122.40771, "size_m": 12}}))
    book = places.load_place_book(str(path))
    place = places.from_place_book("pad a", book)
    assert place is not None and place.size_m == 12
    assert places.load_place_book(str(tmp_path / "missing.json")) == {}      # no file = empty book


def test_place_book_with_a_bad_coordinate_is_rejected(tmp_path):
    path = tmp_path / "places.json"
    path.write_text(json.dumps({"nowhere": {"lat": 0, "lon": 0}}))
    with pytest.raises(ValueError, match="nowhere"):
        places.load_place_book(str(path))


# ---- Google Maps --------------------------------------------------------------------------------

def test_google_result_and_what_is_sent():
    net = FakeNetwork(google=GOOGLE_REPLY)
    place = places.find_place("Coit Tower", near=(37.78, -122.41), book={}, google_key="SECRET", fetch=net)
    assert (place.name, place.source) == ("Coit Tower", "Google Maps")
    assert (place.lat, place.lon) == pytest.approx((37.8023949, -122.4058222))
    assert "Telegraph Hill" in place.address
    request = net.requests[0]
    assert request.full_url == places.GOOGLE_URL
    assert "SECRET" not in request.full_url                       # the key goes in a header, not the URL
    assert request.get_header("X-goog-api-key") == "SECRET"
    body = json.loads(request.data)
    assert body["textQuery"] == "Coit Tower"
    assert body["locationBias"]["circle"]["center"] == {"latitude": 37.78, "longitude": -122.41}


def test_google_is_preferred_and_openstreetmap_is_not_asked_when_it_answers():
    net = FakeNetwork(google=GOOGLE_REPLY, osm=OSM_REPLY)
    place = places.find_place("Coit Tower", book={}, google_key="key", fetch=net)
    assert place.source == "Google Maps"
    assert len(net.requests) == 1


def test_falls_back_to_openstreetmap_when_google_fails():
    net = FakeNetwork(google_error=OSError("quota exceeded"), osm=OSM_REPLY)
    place = places.find_place("Coit Tower", book={}, google_key="key", fetch=net)
    assert place.source == "OpenStreetMap"


def test_falls_back_to_openstreetmap_when_google_finds_nothing():
    net = FakeNetwork(google={"places": []}, osm=OSM_REPLY)
    assert places.find_place("Coit Tower", book={}, google_key="key", fetch=net).source == "OpenStreetMap"


# ---- OpenStreetMap --------------------------------------------------------------------------------

def test_openstreetmap_result_and_what_is_sent():
    net = FakeNetwork(osm=OSM_REPLY)
    place = places.find_place("Coit Tower", near=(37.78, -122.41), book={}, google_key="", fetch=net)
    assert (place.name, place.source) == ("Coit Tower", "OpenStreetMap")
    assert (place.lat, place.lon) == pytest.approx((37.80242, -122.40584))
    request = net.requests[0]
    assert request.full_url.startswith(places.OSM_URL + "?")
    assert "format=jsonv2" in request.full_url and "q=Coit+Tower" in request.full_url
    assert "viewbox=" in request.full_url                           # biased toward the swarm
    assert request.get_header("User-agent").startswith("dimos-px4-swarm")   # Nominatim requires one


def test_no_google_key_means_google_is_not_contacted():
    net = FakeNetwork(google=GOOGLE_REPLY, osm=OSM_REPLY)
    places.find_place("Coit Tower", book={}, google_key="", fetch=net)
    assert all("googleapis" not in r.full_url for r in net.requests)


# ---- size, and the orbit radius chosen from it ---------------------------------------------------------

def test_size_comes_from_the_maps_outline_of_the_place():
    net = FakeNetwork(osm=OSM_REPLY)
    place = places.find_place("Coit Tower", book={}, google_key="", fetch=net)
    # The box is 0.00026 degrees of latitude tall (about 29 m) and 0.00034 of longitude wide (about 30 m).
    assert place.size_m == pytest.approx(30.0, abs=1.5)
    assert place.suggested_orbit_radius() == pytest.approx(27.0, abs=1.0)    # half the size + 12 m margin


def test_google_viewport_gives_a_size_too():
    net = FakeNetwork(google=GOOGLE_REPLY)
    place = places.find_place("Coit Tower", book={}, google_key="key", fetch=net)
    assert place.size_m == pytest.approx(32.0, abs=1.5)


def test_small_things_still_get_a_safe_minimum_radius():
    place = places.Place("flagpole", 47.0, 8.0, "place book", size_m=1.0)
    assert place.suggested_orbit_radius() == 15.0


def test_a_whole_district_gets_no_suggested_radius():
    assert places.Place("Mission District", 37.76, -122.42, "OpenStreetMap", size_m=2500.0).suggested_orbit_radius() is None
    assert places.Place("somewhere", 37.76, -122.42, "OpenStreetMap").suggested_orbit_radius() is None


# ---- nothing found ----------------------------------------------------------------------------------------

def test_not_found_says_what_each_source_answered():
    net = FakeNetwork(google={"places": []}, osm=[])
    with pytest.raises(places.PlaceLookupError) as error:
        places.find_place("Atlantis Community Centre", book=BOOK, google_key="key", fetch=net)
    message = str(error.value)
    assert "Atlantis Community Centre" in message
    assert "Google Maps found nothing" in message and "OpenStreetMap found nothing" in message


def test_network_failure_is_reported_not_raised_as_a_crash():
    net = FakeNetwork(osm_error=OSError("network unreachable"))
    with pytest.raises(places.PlaceLookupError, match="OpenStreetMap failed"):
        places.find_place("Coit Tower", book={}, google_key="", fetch=net)


def test_empty_request():
    with pytest.raises(places.PlaceLookupError):
        places.find_place("   ", book={}, google_key="")


def test_description_reads_like_a_sentence():
    net = FakeNetwork(osm=OSM_REPLY)
    text = places.find_place("Coit Tower", book={}, google_key="", fetch=net).describe()
    assert text.startswith("Coit Tower (OpenStreetMap) at 37.8024200, -122.4058400")
    assert "about 30 m across" in text or "about 29 m across" in text or "about 31 m across" in text


# ---- found by review ---------------------------------------------------------------------------

def test_two_bare_whole_numbers_are_not_taken_for_a_coordinate():
    """ "12 34" used to parse as latitude 12, longitude 34: a house number is far more likely."""
    assert places.parse_coordinates("12 34") is None
    assert places.parse_coordinates("1 2") is None
    assert places.parse_coordinates("12, 34") is not None            # a comma says "coordinate"
    assert places.parse_coordinates("47.3980 8.5460") is not None    # so does a decimal point
    assert places.parse_coordinates("-33.8568, 151.2153") is not None


def test_openstreetmap_requests_are_a_second_apart_even_inside_one_lookup(monkeypatch):
    """A building lookup is two requests (search, then the building); they used to go out back to back."""
    clock = {"now": 100.0}
    sent = []

    def fake_fetch(request):
        sent.append((clock["now"], "reverse" if "reverse" in request.full_url else "search"))
        if "reverse" in request.full_url:
            return b'{"category":"building","extratags":{"height":"20"},"geojson":{}}'
        return b'[{"lat":"47.4","lon":"8.5","display_name":"Tower, X","name":"Tower"}]'

    monkeypatch.setattr(places, "_fetch", fake_fetch)
    monkeypatch.setattr(places, "_osm_last_request", 0.0)
    monkeypatch.setattr(places.time, "monotonic", lambda: clock["now"])
    monkeypatch.setattr(places.time, "sleep", lambda seconds: clock.__setitem__("now", clock["now"] + seconds))
    found = places.find_place("Tower", book={}, google_key="", building=True)
    assert found.height_m == 20.0
    assert [kind for _, kind in sent] == ["search", "reverse"]
    assert sent[1][0] - sent[0][0] >= places.OSM_MIN_INTERVAL_S
