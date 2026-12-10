# dimos-px4-swarm

Fly three PX4 drones as one group from [DimOS](https://github.com/dimensionalOS/dimos), by typing to its agent.

```
"take off, make an x formation, then circle 454 Natoma Street"

Human CLI ──► Agent (LLM) ──► McpServer ──► 23 swarm_* skills
                                                 │
       ┌───────────┬──────────────┬──────────────┼─────────┬────────────────┬──────────┐
  Formation   FollowLeader   AltitudeLayers    Orbit   GpsNavigation     Places        six behaviour modules:
       └───────────┴──────────────┴──────┬───────┴─────────┴────────────────┴──────────┘   skills only
                 commands: RPC (SwarmFleetSpec) ▼   ▲ state: swarm_state, gps_location streams
                                         SwarmFleetModule          one control loop, 20 Hz,
                                                 │                 the only sender of setpoints
                          MAVLink position, velocity and acceleration setpoints
                       UDP 14540        UDP 14541        UDP 14542
                          ▼                ▼                ▼
                       drone 1          drone 2          drone 3        PX4 SITL
                          └────────────────┼────────────────┘
                                      UDP 14550
                                           ▼
                                  one QGroundControl
```

## Modules

| DimOS module | What it does | Streams | Skills |
|---|---|---|---|
| `SwarmFleetModule` | Owns the drones: MAVLink links and the 20 Hz control loop | Out `swarm_state`, `gps_location`; for viewing: Out `drone_poses`, `drone_targets`, `drone_gps`, `swarm_events` | `swarm_connect`, `swarm_status`, `swarm_wait`, `swarm_takeoff`, `swarm_move`, `swarm_hold`, `swarm_return_home`, `swarm_land` |
| `FormationModule` | Rigid shapes: `line`, `column`, `vee`, `echelon`, `ring`, `x`; turning | In `swarm_state` | `swarm_formation`, `swarm_turn` |
| `FollowLeaderModule` | One drone leads, the others fly the path it flew, in a changeable layout | In `swarm_state` | `swarm_follow_leader`, `swarm_follow_layout`, `swarm_follow_slot` |
| `AltitudeLayersModule` | A different height for every drone, in any behaviour | In `swarm_state` | `swarm_set_altitudes`, `swarm_set_drone_altitude` |
| `OrbitModule` | Circles a point or a GPS coordinate, drones evenly spaced, noses pointed in | In `swarm_state` | `swarm_orbit`, `swarm_orbit_gps` |
| `GpsNavigationModule` | GPS report (coordinates, fix, satellites); fly to a coordinate | In `swarm_state` | `swarm_gps`, `swarm_goto_gps` |
| `PlacesModule` | Map knowledge: fly to, or circle, an address or a named place; building size and height; Street View photo | In `swarm_state`, In `gps_location`; Out `street_view` | `swarm_find_place`, `swarm_goto_place`, `swarm_orbit_place`, `swarm_street_view` |

Both blueprints also include DimOS's own viewer modules (`RerunBridgeModule`, `RerunWebSocketServer`) through `vis_module`, so the simulation is drawn in Rerun; see "Watching it in Rerun".

Only `SwarmFleetModule` talks to the drones. The others send it commands by RPC (through `SwarmFleetSpec`) and read the swarm's state from its `swarm_state` stream. It works for 1 to 10 drones; three is the default.

## The city world, for Gazebo

`worlds/swarm_city.sdf` is a Gazebo world with six buildings around the start point, made for this swarm: five
blocks and towers (12 to 42 m), and a thin radio mast, 55 m, south-east of the start. The mast is the tallest thing
and the trap: a person who only looks at the towers ahead would say 42 m and fly at 47 m into it.
`./scripts/sim_gazebo.sh` loads it by default (`WORLD=default` for PX4's own empty world) by copying the file into
PX4's `Tools/simulation/gz/worlds` and setting `PX4_GZ_WORLD`. The building list lives in one place,
`dimos_swarm/gazebo_world.py` (`swarm_city()`); `python scripts/make_world.py` writes the SDF from it, and a test fails
if the committed file is out of date. The same module reads any world file back and answers "what is the tallest
point" (`SimulatorModule.simulator_world`, which the agent can offer as the suggestion for
`swarm_set_tallest_point`; the answer is still yours) and "does this path clear the buildings".

`python scripts/world_flight.py` flies the swarm in whatever simulator is up (with PX4's own, which is the default, the buildings are not there to be hit, so it checks the track against where they are): climb to tallest + 5 m, one lap round
the 42 m tower, home, land, with every reported position checked against the buildings. **Not verified in Gazebo:**
the world file was written without a Gazebo to load it in (compare with `default.sdf` in your PX4 tree if it will
not load), and `world_flight.py` has been run on PX4's SIH, where the buildings are not there to be hit.

## Status: what has and has not been tested

Tested on 8 December 2026 against **real PX4** (main, commit `6bd500ab`) running PX4's built-in simulator (SIH), and **DimOS** main (commit `5d91102`). See `docs/TEST_REPORT.md` for every number.

| Piece | State |
|---|---|
| Geometry, shapes, behaviours, limits, separation check, GPS, place lookup | **Verified**: unit tests (core suite 149 + building and Street View tests), on the Python versions tested earlier; the new tests were run on 3.12 |
| DimOS layer: streams match, Spec is satisfied, skills are described and typed | **Verified**: 34 more tests, run inside DimOS |
| Every behaviour flown on three PX4 instances | **Verified**: `scripts/swarm_demo.py`, 21 of 21 checks |
| Five drones, including a full X | **Verified**: the same tour with `--count 5` |
| Separation safety stop | **Verified** in flight: `tests/flight/safety_stop.py` |
| A drone lost in mid-flight | **Verified** in flight: `tests/flight/lost_link.py` |
| DimOS: the modules deploy and skills are served and called through `dimos mcp call` | **Verified** on the earlier 19-skill build; the 23-skill build is verified by unit tests and the flight tour, not by a fresh `dimos mcp call` pass |
| Rerun view: drones, targets, trails, map dots, altitude chart and events reach the viewer through DimOS's bridge | **Verified** by flying with the bridge running and reading the saved recording back; the picture in this README is that recording opened in the Rerun viewer. Seen live on the Aorus in flight sim test 001 (`docs/flight-tests/`). The Map panel showed "Unknown view class" in that viewer, so it is now off by default and a top-down view replaces it |
| DimOS agent → skill → drones | **Verified with DimOS's mock model** (recorded answers). This proves the wiring, not an LLM's judgement |
| Place lookup from the place book and from typed coordinates | **Verified** end to end through DimOS |
| All drones arrive on one ground-station port (UDP 14550) | **Verified** (`scripts/check_links.py --gcs`) |
| Place lookup through Google Maps and OpenStreetMap | **Verified against recorded replies only.** The live services could not be reached from where this was built |
| Circling a building by address: outline radius, roof height, climb above the roof, Street View photo | **Verified against mocked replies only** (`tests/test_buildings.py`). No live OpenStreetMap or Google call has been made, and the Street View panel has not been seen in the viewer |
| Follow the leader along the leader's path, with changeable follower positions | Unit tests, and flown on three PX4 instances: see `docs/TEST_REPORT.md` |
| A real LLM flying it (Claude or OpenAI) | **Run once, by Steve, on the Aorus** (flight sim test 001): the agent called `swarm_status` and `swarm_move` and trailing worked over a 100 m leg. It stopped between steps and needed `continue`; the instructions now tell it to run the whole sequence, which I have **not** re-tested with a model |
| Gazebo (`scripts/sim_gazebo.sh`) | **Not verified here.** An earlier version of this launcher started three `gz_x500` on WSL, but drone 1's offboard link gave no heartbeat there and the cause was never found |
| QGroundControl itself showing three vehicles | **Partly seen** on the Aorus in test 001: vehicles 1 and 2 are visible in the screenshot; vehicle 3 is not shown in it. The port check above is the other evidence |
| `scripts/add_building.sh` | **Not verified** |
| `worlds/swarm_city.sdf` loading in Gazebo | **Not verified.** No Gazebo was available. The file parses as XML and matches its generator |
| The swarm's planned paths (layers, orbit, way home) against the world's buildings | **Verified** by unit tests (`tests/test_gazebo_world.py`), geometry only |
| Real aircraft | **Not for real aircraft.** See Safety |

Known behaviour, measured: after a long leg at full speed (4 m/s) the drones run 1.4 to 1.6 m past the stop point and take about 10 s to settle back onto it. After a 29 m formation move at 2.5 m/s it is about 0.8 m. The cause was not pinned down; sending position later than acceleration to allow for tilt lag was tried and made no difference. "Arrived" therefore means close **and** stopped for a full second, never just close.

## What this is, and what it is not

This is **centralized fleet control**: one program decides where every drone goes. A swarm in the strict sense is decentralized: each drone reacts to its neighbours and there is no single brain. Centralized is the right design for three drones under one agent, but call it what it is.

It also does not use DimOS's namespace mechanism (one copy of a robot blueprint per robot). All three links live in one module, because a formation needs every target computed on one clock and only one writer may send setpoints to an aircraft.

## What you need

| Component | How to get it |
|---|---|
| PX4-Autopilot, built for simulation | `git clone https://github.com/PX4/PX4-Autopilot.git --recursive ~/PX4-Autopilot`, then `bash ~/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx`, log out and in, then `cd ~/PX4-Autopilot && make px4_sitl` |
| DimOS | Developer checkout in `~/dimos` with extras `base,drone` |
| QGroundControl | `./scripts/qgc.sh` uses an AppImage you already downloaded, or downloads one on Ubuntu 24.04+. On Ubuntu 22.04 download version 5.0.8 yourself first; newer builds do not run there |
| An LLM key (optional) | `ANTHROPIC_API_KEY` (and `./scripts/install.sh --claude`) or `OPENAI_API_KEY` |
| A Google Maps key (optional) | `GOOGLE_MAPS_API_KEY` with **Places API (New)** enabled. Without it, place lookups use OpenStreetMap |

## Setup

```bash
tar xzf dimos-px4-swarm.tar.gz -C ~ && cd ~/dimos-px4-swarm      # or git clone
./scripts/install.sh            # add --claude if you will use an Anthropic key
```

Paths can be overridden with `PX4_DIR` and `DIMOS_VENV`.

## Let DimOS start the simulator

`./scripts/agent.sh --auto` is the one to use for every trial. It starts DimOS and, with it, **PX4's own simulator**
(SIH: three drones, no 3D window) and the agent, and the swarm waits for the drones to appear. Stopping DimOS stops
the simulator too. It first asks where on the map to start (a city, an address or latitude, longitude). Gazebo is not
used, even when it is installed. It is the `SimulatorModule` (`dimos_swarm/modules/simulator_module.py`), which runs
`scripts/sim_sih.sh` for as long as DimOS runs, so it takes the same settings: `COUNT`, `SPACING`, `PX4_DIR` and the
start point `PX4_HOME_LAT`, `PX4_HOME_LON`. `./scripts/agent.sh --sim` is the same with no LLM, driven by
`./scripts/agent.sh call`.

Gazebo is optional and unverified: `./scripts/agent.sh --gazebo` starts it (`kind="gazebo"` on the module) with the
settings `HEADLESS=1`, `CAMERA=down`, `WORLD` and `PX4_HOME_LAT/LON/ALT`. Nothing in the default path needs it.

Any other blueprint can add the module the same way: `SimulatorModule.blueprint(count=3)` beside a
`SwarmFleetModule.blueprint(connect_wait_s=300)`. It starts only the simulators in `scripts/` (SIH by default, or Gazebo with PX4). It cannot put Gazebo into DimOS's MuJoCo simulations (Unitree, arms): those robots' models live in MuJoCo.

## Simulation: the tallest point

The drones in a simulator cannot see buildings, trees or hills, so the swarm knows it is a simulation
(`DIMOS_SWARM_SIMULATION`, on by default; set it to `0` for real drones) and asks you first. Before the first
takeoff the agent asks "What is the tallest point in the area, in metres?" and records the answer with
`swarm_set_tallest_point`. The fleet module then refuses takeoff until it has an answer, and refuses any
height, altitude layer, level formation or orbit climb within 5 m of that point, naming the height it will accept.
A height you give is a number you know, not one the swarm can check: it has no map of the obstacles.

## Run it

One terminal each, in this order.

```bash
./scripts/sim_sih.sh            # 1. three drones on PX4's built-in simulator (the tested path, no 3D)
                                #    or ./scripts/sim_gazebo.sh for three x500 in one Gazebo world
./scripts/qgc.sh                # 2. ONE QGroundControl; it lists Vehicle 1, 2 and 3 by itself
python scripts/check_links.py   # 3. optional: confirm the plumbing (close QGC first for this one)
```

`sim_sih.sh` asks where on the map the drones should start. Type a city or an address (`Golden Gate Bridge`,
`1 Market St, San Francisco`), or paste `latitude, longitude` (in Google Maps, right-click a spot and click the
numbers to copy them). A name is looked up the way the swarm looks places up (your place book, then Google Maps if
`GOOGLE_MAPS_API_KEY` is set, then OpenStreetMap) and it shows what it matched, so you can say no if it found the
wrong place. Press Enter to reuse the last start point (Zurich the first time). Start near the addresses you want
to fly to, so that they are in range.
To skip the question, give the place up front (this also sets the height above sea level):

```bash
PX4_HOME_LAT=37.78097 PX4_HOME_LON=-122.40688 PX4_HOME_ALT=10 ./scripts/sim_sih.sh
ASK_START=0 ./scripts/sim_sih.sh        # no question; start at Zurich
```

Then pick how to drive it.

**A. No DimOS, no LLM.** The fastest way to see everything work:

```bash
~/dimos/.venv/bin/python scripts/swarm_demo.py            # flies every behaviour and prints PASS/FAIL
~/dimos/.venv/bin/python scripts/swarm_demo.py --quick    # takeoff, one formation, land
```

**B. DimOS skills, no LLM.** No API key needed. Good for debugging:

```bash
./scripts/agent.sh --no-llm
# in another terminal:
./scripts/agent.sh call swarm_takeoff
./scripts/agent.sh call swarm_formation shape=x spacing=6 plane=vertical
./scripts/agent.sh call swarm_gps
./scripts/agent.sh call swarm_find_place place="454 Natoma Street, San Francisco"
./scripts/agent.sh call swarm_orbit_place place="the test tower"
./scripts/agent.sh call swarm_return_home
```

**C. The agent.** Needs `ANTHROPIC_API_KEY` or `OPENAI_API_KEY` in the environment (for Claude, run `./scripts/install.sh --claude` once):

```bash
./scripts/agent.sh              # terminal 3: DimOS, the agent, and the Rerun viewer window
./scripts/agent.sh cli          # terminal 4: the Human CLI, where you type
```

With QGroundControl from step 2 that is the whole demo: you type in the Human CLI, the aircraft move in QGroundControl, and Rerun draws the swarm.

Then talk to it:

```
take off with the drones 4 metres apart in height
make a vee formation facing east and move 30 metres east
switch to follow the leader with drone 2 in front, then go 40 metres north
put drone 3 up at 25 metres
where are the drones, in GPS coordinates?
go to the corner of 5th and Mission
circle 454 Natoma Street twice
come home
```

## Watching it in Rerun

![The swarm in Rerun: three drones circling a point on three altitude layers](docs/rerun_swarm.png)

DimOS's viewer opens by itself when you start either blueprint, if DimOS has Rerun installed (the `base` and `visualization` extras do). It shows:

- **3D view**: every drone as a coloured, labelled dot with a nose arrow, a thin line down to the ground so the altitude layers are visible, and a trail. A small dot marks where each drone is being told to be; a drone sitting on its small dot has arrived. x is east, y is north, z is up, in metres from where drone 1 took off.
- **Camera footprint**: under each drone, what a fixed downward-looking camera would cover (see "A fixed camera on every drone").
- **Top-down**: the same scene seen from straight above, north up and east to the right, so a formation shows as its flat shape. It starts centred on the takeoff point; drag to pan, scroll to zoom. It needs nothing but Rerun's 3D view.
- **Street View**: the photo of the address last given to `swarm_orbit_place` or `swarm_street_view`.
- **Map** (off by default): the drones and their trails on OpenStreetMap. It needs a Rerun viewer built with its `map_view` feature (a viewer without it shows "Unknown view class") and internet for the tiles. Set `DIMOS_SWARM_RERUN_MAP=1` to add it.
- **Altitude chart**: one line per drone.
- **Events**: behaviour changes and safety stops.

How it is wired: the fleet module publishes four streams of standard DimOS message types (`drone_poses`, `drone_targets` and `drone_gps` are `PoseArray`; `swarm_events` is `String`). DimOS's `RerunBridgeModule` listens to every stream, and `dimos_swarm/rerun_view.py` tells it how to draw these four. Because they are standard types, `dimos topic echo drone_poses` works too.

```bash
DIMOS_SWARM_VIEWER=web  ./scripts/agent.sh    # viewer in the browser instead of a window
DIMOS_SWARM_VIEWER=none ./scripts/agent.sh    # no viewer
DIMOS_SWARM_FOLLOW=2    ./scripts/agent.sh    # the 3D and top-down cameras follow drone 2 (default 1, the leader)
DIMOS_SWARM_FOLLOW=swarm ./scripts/agent.sh   # follow the middle of the group
DIMOS_SWARM_FOLLOW=none ./scripts/agent.sh    # do not follow: the cameras stay where you leave them
```

The viewer shows what PX4 reports, not a rendered world: there are no buildings, terrain or aircraft models in it. For that you need Gazebo (`scripts/sim_gazebo.sh`).

## Follow the leader: same path, changeable positions

`swarm_follow_leader(leader, gap, layout)` makes one drone lead. Its real position is recorded as a trail of
breadcrumbs, and each follower is sent to the point on that trail a set distance of path behind the leader, so
it flies through the same corners instead of cutting across them. Where each follower sits is a
(behind, right) offset in metres from the leader's path:

| Layout | Where the followers go |
|---|---|
| `column` | Nose to tail on the path: drone after drone, `gap` apart |
| `vee` | Behind the leader, alternating left and right (the first follower on the left) |
| `echelon` | A diagonal trailing off to the right |
| `line` | Abreast of the leader, alternating left and right |

Change the layout at any time without changing who leads: `swarm_follow_layout(layout, gap)`. Place one drone
exactly: `swarm_follow_slot(drone, behind, right)` (negative `behind` is ahead of the leader, negative `right` is
left). A slot closer than 3 m to the leader or to another follower is refused.

Limits: a sideways offset is measured square to the path, so on a bend tighter than the offset the inside
drone's path folds over itself; keep offsets well below the turn radius. The trail is the leader's real flight, so
its wobble and overshoot are flown by the followers too. Before the leader has moved, followers line up straight
behind the way it faces. Drones on the **same altitude layer** that come close trigger the proximity safety stop,
so keep the layers apart.

## Circling a building by address

`swarm_orbit_place("12 Example Street")` works out what to do:

1. Looks the address up (place book, Google Maps, OpenStreetMap), then asks OpenStreetMap for the building at that point.
2. Radius: how far the building's outline reaches from its centre, plus 12 m (at least 15 m).
3. Roof height: the `height` tag, or the floor count at 3.2 m a floor. If the lowest altitude layer is under the roof plus 10 m, **all drones climb first**, and the circle starts only once they are up. If the map has no height it answers HEIGHT UNKNOWN; tell it the height (`height=`) and it carries on.
4. Fetches a Street View photo of the address, from the nearest street and turned to face it, and shows it in the Rerun **Street View** panel so you can see which building was meant.

Street View gives a picture, not a measurement: nothing here estimates size or height from the photo. Google's terms
limit storing and analysing Street View imagery, so one photo is kept in a temporary file, replaced by the next,
and used only to be looked at. It needs `GOOGLE_MAPS_API_KEY` with the **Street View Static API** enabled (billed per image).
Without the key the circle still happens, without the photo. A "specified location" works too: a place-book name or
"latitude, longitude" skips the address search.

## Several commands at once

The agent is told to run a multi-step request ("take off, form a vee, go 40 m north, then circle the tower") through
to the end without asking between steps. It stops, and says which step and why, only when: a skill is refused, a
safety stop is reported, two drones are closer than about 3 m, a battery is under 30% or a drone is in a failsafe, a
GPS fix is poor, a move would leave the allowed range, a building's height is unknown, a place match looks wrong,
or a step cannot be done at all. These are instructions to the model, so they are followed by judgement, not
enforced in code. `swarm_wait` is for the one case where the next step needs the last one finished ("go 40 m north,
*then* orbit"); it is not used after the last step.

**You can type while the drones fly.** Skills answer within about 3 seconds and the drones carry on, so the Human CLI
is free again straight away. A new command replaces or adds to what is flying. The two that combine rather than
replace are the ones on separate controls: heights (`swarm_set_altitudes`) apply on top of whatever is flying, so an
orbit keeps turning while you change heights. `swarm_orbit` with `laps=0` circles until you say otherwise.
What still takes time is the *model* (a few seconds per message); the agent handles one message at a time, so
messages typed while it is thinking wait their turn. That is how DimOS's agent works, not something this package can
change.

## Horizontal or vertical

Every formation is one of three:

- **vertical**: each drone at its own height (10, 13, 16 m by default). Seen from the side it is a staircase; crossing
  paths pass over and under each other.
- **horizontal**: all drones at one height, so the shape is flat when seen from above.

- **upright**: the shape stands in the air in ONE vertical plane facing a heading, like a wall seen from the front.
  Each shape slot's "forward" becomes height, its "right" stays sideways, and nothing is ahead of or behind anything
  else. `ring` with three drones is a perfect equilateral triangle with drone 1 on top
  (`swarm_formation shape=ring spacing=6 heading=0 plane=upright`; `wall` is another word for it). It needs 4 m or more
  between drones, since the two base drones share a height. `altitude` is the height of the base, and the drones fly
  to their places at separate heights first and go to the final heights once everyone has arrived. Turning
  (`swarm_turn`) swings the plane round the middle. `tests/flight/upright_triangle.py` measures the plane and sides in flight.
  If you ask for a "vertical triangle" or a shape "standing up", the agent uses this without asking.

When you ask for a formation without saying which, the agent asks: *"Horizontal or vertical?"* This is also enforced
in code: `swarm_formation` refuses until `plane` is `vertical` or `horizontal` ("stacked" and "level" are accepted as
older words for the same two).

A horizontal formation is built in steps, because at one height two drones whose straight-line routes cross would
collide (your flight test 001 showed the safety stop firing on exactly this): drones separate in height if they were
at one height, fly to their places at separate heights, and come to one height only when everyone has arrived. Any
command you give meanwhile cancels the levelling. Rules that follow from it:

- Horizontal needs at least 4 m between drones (at one height the safety stop fires when two come within about 2 m).
- One height is allowed only in a formation that has arrived, in an orbit once everyone is on the circle, or hovering.
  Asking for it while following, or before a formation has arrived, is refused with the reason.
- From horizontal, any other behaviour (orbit, follow, a different shape) first moves the drones to separate heights.
- `swarm_set_altitudes step=0` puts all drones at one height. During an orbit that is allowed and the orbit keeps turning.

## A fixed camera on every drone, looking down

PX4's own Gazebo model `x500_mono_cam_down` has a camera bolted under the drone, fixed (no gimbal), pointing
straight at the ground: 1280 x 960 pixels, 30 frames a second, 100 degrees across, with the top of the picture
toward the drone's nose. (These numbers are read from PX4's model files, `mono_cam/model.sdf`.)

```bash
CAMERA=down ./scripts/sim_gazebo.sh      # every drone is an x500_mono_cam_down (airframe 4014)
```

What works and what does not:

- **Not in SIH.** `scripts/sim_sih.sh`, the simulator used for the tests and for flight test 001, has no camera and no
  picture. A camera needs Gazebo.
- **Gazebo itself is unverified here.** The launcher change is checked only for syntax and for PX4's model and airframe
  existing. Gazebo has never been run where this was built, and an earlier Gazebo launch had a drone with no offboard link.
  Try it with `CAMERA=none` first.
- **The picture is not in DimOS or Rerun yet.** Getting Gazebo's image topic into a DimOS `Image` stream needs Gazebo's
  Python bindings (or a bridge) on the machine that runs it, and it could not be built or tested without Gazebo. To
  build it, run `gz topic -l | grep image` on the Aorus with the simulator up and send the topic names.
- **What Rerun does show, in any simulator:** each drone's camera **footprint**, a rectangle on the ground with four lines
  up to the drone, widening as it climbs (about 2.4 times the height across). It is computed from the field of view and the
  drone's height and heading, and assumes flat ground at zero height. It is geometry, not an image.

## GPS

Everything the swarm does is navigated by GPS: each drone's latitude and longitude is what the shared north/east frame is built from.

- `swarm_gps` reports each drone's coordinate, height above sea level, fix type, satellite count and accuracy, plus the swarm's origin and centre.
- `swarm_goto_gps(latitude, longitude)` and `swarm_orbit_gps(latitude, longitude, radius)` take coordinates as a destination.
- Takeoff is refused unless every drone reports a 3D fix or better.
- `swarm_status` shows each drone's coordinate alongside its metres from the origin.

## Map knowledge: addresses and place names

`swarm_goto_place`, `swarm_orbit_place` and `swarm_find_place` take an address, a landmark, a business or one of your own names. The text is looked up in this order:

1. **Coordinates** typed as text (`"47.3980, 8.5460"`) are used as they are.
2. **Your place book**: your own names, in `~/.config/dimos-px4-swarm/places.json` (or `DIMOS_SWARM_PLACES_FILE`). It works offline and always wins:
   ```json
   {
     "the office": {"lat": 37.78097, "lon": -122.40688, "size_m": 30},
     "pad a":      {"lat": 37.78020, "lon": -122.40771}
   }
   ```
3. **Google Maps** (Places API (New) text search), if `GOOGLE_MAPS_API_KEY` is set. Best for businesses, landmarks and street addresses.
4. **OpenStreetMap** (Nominatim). No key needed.

Searches are biased toward where the swarm is, so "the library" means the nearby one. When the map knows the outline of a place, `swarm_orbit_place` chooses a radius that clears it (half its size plus 12 m, at least 15 m).

Things to know:

- **The swarm stays within 1000 m of where it took off** (`DIMOS_SWARM_MAX_RANGE`). A place further away is found and reported, but not flown to. Start the simulator near the places you want to visit.
- **A name can match the wrong place.** Every answer names what the map matched and how far away it is; check it.
- **Many buildings have no height on the map.** `swarm_orbit_place` takes the roof height from OpenStreetMap's `height` tag, or estimates it from the number of floors (3.2 m each) and says so. With neither, it answers HEIGHT UNKNOWN and the agent asks you; tell it the height and it climbs 10 m above the roof before circling. A floor-count estimate can be wrong by several metres.
- **Lookups send data out.** The place text and the swarm's approximate position go to Google or OpenStreetMap. Coordinates and place-book names are never sent anywhere.

## Skills

| Skill | What it does |
|---|---|
| `swarm_takeoff(altitude, step)` | Arm and climb; drone 1 at `altitude`, each next drone `step` metres higher |
| `swarm_formation(shape, spacing, heading, plane, altitude)` | Form a shape around where the group is. `plane` is `vertical` or `horizontal` and is required (the agent asks) |
| `swarm_move(north, east)` | Move the formation, or the leader in follow mode, by metres |
| `swarm_turn(heading)` | Turn the formation to a compass heading |
| `swarm_follow_leader(leader, gap, layout)` | One drone leads, the rest fly the path it flew, in `column`, `vee`, `echelon` or `line` |
| `swarm_follow_layout(layout, gap)` | Change where the followers sit while following |
| `swarm_follow_slot(drone, behind, right)` | Put one follower exactly where you want it: metres behind the leader's path, metres to its right |
| `swarm_set_altitudes(altitude, step)` | New altitude layers for all drones, on top of whatever is flying; `step=0` is one height |
| `swarm_set_drone_altitude(drone, altitude)` | Change one drone's height |
| `swarm_orbit(north, east, radius, laps, speed, clockwise)` | Circle a point given in metres; `laps=0` circles until told otherwise |
| `swarm_orbit_gps(latitude, longitude, radius, ...)` | Circle a GPS coordinate |
| `swarm_orbit_place(place, radius, ..., height)` | Circle an address or building: radius from its outline, climbs above the roof first, shows a Street View photo |
| `swarm_street_view(place)` | Show a Street View photo of an address in the viewer; does not move |
| `swarm_gps()` | Every drone's GPS coordinate and fix quality |
| `swarm_goto_gps(latitude, longitude, speed)` | Fly the group to a GPS coordinate |
| `swarm_goto_place(place, speed)` | Fly the group to an address or a named place |
| `swarm_find_place(place)` | Look a place up without moving |
| `swarm_hold()` | Stop and hover |
| `swarm_return_home()` | Fly back above the takeoff points and land |
| `swarm_land()` | Land where they are |
| `swarm_wait(seconds)` | Wait until every drone has arrived, then report; only between two steps where the second needs the first finished. Blocks the agent while it runs |
| `swarm_status()` | Real position, altitude, mode, battery and coordinate of every drone, and the closest pair |
| `swarm_connect()` | Retry the connection |

Positions are metres north and east of where drone 1 took off. Headings are compass degrees.

**About the `x` formation:** an X needs five aircraft, a centre and four arms. With three, `x` gives the centre and the two front arms. Start the simulator with `COUNT=5` and DimOS with `DIMOS_SWARM_COUNT=5` for a full X.

## How it works

**A shared frame.** PX4 flies in a "local" frame measured from where each drone booted, so every drone thinks it is at zero. The fleet instead reads each drone's latitude and longitude, picks drone 1's start as the origin, and does all its maths in metres north and east of that (`dimos_swarm/geo.py`). `scripts/check_links.py` prints both, side by side.

**One writer.** Only one process may send setpoints to a drone, or they fight. So one module owns the drones and runs one control loop (`dimos_swarm/fleet.py`). Twenty times a second the loop asks the active behaviour "where should each drone be?" and sends the answers. The behaviour modules never talk to a drone.

**Streams one way, RPC the other.** The fleet module publishes the swarm's state on a stream; behaviour modules subscribe to it. To make something happen they call the fleet module by RPC, then watch the stream until the drones arrive before answering the agent.

**Smooth, simultaneous motion.** A behaviour may ask for a 40 m jump. The fleet keeps a *reference* per drone that walks to the target, speeding up and braking within limits, and sends PX4 the reference's position, velocity and acceleration. All references are stepped in the same tick, which is what makes the drones move together. The acceleration matters: with position and velocity only, a drone arrived 0.9 m past its slot and crept back; with acceleration added that fell to 0.05 m.

**The LLM is not in the loop.** The agent decides *what* to do and calls a skill. The 20 Hz loop does the flying. An LLM takes seconds per decision and PX4 drops out of offboard mode if setpoints stop, so it could never fly the drones directly.

## Safety

- **Altitude layers are the collision protection.** When the fleet changes shape each drone flies a straight line to its new slot, and those lines can cross. On separate layers (default 10, 13, 16 m) crossing paths pass over and under each other. Drones may share a height only in the cases under "Horizontal or vertical" above.
- **Separation stop.** If two airborne drones on the same layer get within 2 m, or are closing fast enough to get there within 1.5 s, the whole fleet freezes in place and the next skill answer says `SAFETY STOP`. Give any new command to carry on.
- **Lost drone.** No position from a drone for 2 s freezes the others where they are. Landing then lands the drones it can reach and reports the one it cannot; that drone is left to PX4's own failsafe.
- **GPS.** Takeoff is refused without a 3D fix on every drone.
- **Limits.** Nothing is sent further than 1000 m from the takeoff area, faster than 4 m/s, or outside 2 to 120 m altitude. Formation spacing is 3 to 50 m.
- **Simulator only.** No geofence in PX4 is configured, there is no manual override path, MAVLink here is unauthenticated, and nothing knows about terrain, buildings or airspace on the way to an address. Do not point this at real aircraft. In many countries one pilot flying several aircraft at once also needs specific permission.

## Tests

```bash
~/dimos/.venv/bin/python -m pytest          # 291 tests, most of them on the core; the rest on the DimOS layer, the Rerun view and the building lookup
python scripts/swarm_demo.py                # flight test, simulator running
python scripts/world_flight.py              # climb over the world's tallest point, circle a tower, land; positions checked against the buildings
python scripts/swarm_demo.py --count 5      # the same with five drones (start the simulator with COUNT=5)
python tests/flight/follow_path.py          # followers fly the leader's path through a corner, simulator running
python tests/flight/safety_stop.py          # separation stop, simulator running
python tests/flight/upright_triangle.py     # three drones stand up as a perfect triangle in one vertical plane; plane and sides measured
python tests/flight/lost_link.py            # kills one autopilot in flight; restart the simulator afterwards
```

In a Python without DimOS, `pytest` runs the core tests and skips the rest (the Rerun tests need the Rerun SDK).

Flight sim tests run by hand on real hardware are archived in `docs/flight-tests/`; test 001 is Steve's first run on the Aorus.

The agent path without an LLM, including places and GPS:

```bash
DIMOS_SWARM_PLACES_FILE=tests/fixtures/places_example.json \
DIMOS_SWARM_MODEL_FIXTURE=tests/fixtures/agent_places_gps.json \
  ~/dimos/.venv/bin/dimos --viewer none run dimos-px4-swarm.swarm-agentic
~/dimos/.venv/bin/dimos agent-send "take off"     # then "go to pad b", "circle the test tower", "where are you", "come home"
```

## Settings

| Variable | Default | Purpose |
|---|---|---|
| `PX4_DIR` | `~/PX4-Autopilot` | PX4 checkout |
| `DIMOS_VENV` | `~/dimos/.venv` | DimOS virtual environment |
| `COUNT`, `SPACING` | `3`, `3` | Simulator: number of drones and metres between start points |
| `PX4_HOME_LAT`, `PX4_HOME_LON`, `PX4_HOME_ALT` | Zurich | Simulator: where the drones start. Gazebo needs all three |
| `HEADLESS` | unset | `1` runs Gazebo without the 3D window |
| `DIMOS_SWARM_COUNT` | `3` | Number of drones the fleet module connects to |
| `DIMOS_SWARM_BASE_PORT` | `14540` | Drone 1's MAVLink UDP port; drone N uses the next ones |
| `DIMOS_SWARM_MAX_RANGE` | `1000` | Metres from the takeoff area the swarm may go |
| `DIMOS_SWARM_SIMULATION` | `1` | `1`: a simulator, so the swarm asks for the tallest point in the area before takeoff. `0`: real drones |
| `DIMOS_SWARM_PLACES_FILE` | `~/.config/dimos-px4-swarm/places.json` | Your own named places |
| `GOOGLE_MAPS_API_KEY` | unset | Lets place lookups use Google Maps, and fetches the Street View photo (enable the **Street View Static API** on the key's project; it is billed per image) |
| `DIMOS_SWARM_AGENT_MODEL` | Claude if `ANTHROPIC_API_KEY` is set, else DimOS's default | Agent LLM, e.g. `anthropic:claude-sonnet-5-5`, `gpt-4o` |

## Layout

| Path | What it is |
|---|---|
| `dimos_swarm/modules/` | The seven DimOS modules, and `base.py` which the six behaviour modules share |
| `dimos_swarm/blueprint.py` | `swarm-agentic` and `swarm-skills` blueprints, and the agent's system prompt |
| `dimos_swarm/spec.py` | `SwarmFleetSpec`: the RPCs the behaviour modules call |
| `dimos_swarm/messages.py` | `SwarmState`: the message on the `swarm_state` stream |
| `dimos_swarm/fleet.py` | The control loop: references, limits, setpoints, safety stop |
| `dimos_swarm/px4_link.py` | One MAVLink connection to one PX4 drone |
| `dimos_swarm/behaviors/` | `formation`, `follow_leader`, `orbit`, `go_home`, and `Hold` in `base` |
| `dimos_swarm/altitude_layers.py` | Altitude layers and their checks |
| `dimos_swarm/geo.py` | Latitude/longitude ↔ metres in the shared frame |
| `dimos_swarm/places.py` | Place lookup: place book, Google Maps, OpenStreetMap; building outline and roof height |
| `dimos_swarm/streetview.py` | Street View photo of an address, for a person to check the target |
| `scripts/` | Simulators, QGroundControl, install, agent launcher, demo, link check, building marker |
| `tests/` | Unit tests, flight tests, fixtures |
| `docs/TEST_REPORT.md` | What was tested and what was measured |

`fleet`, `px4_link`, `places` and the behaviours need only `pymavlink` and the standard library. Only `modules/`, `spec.py` and `blueprint.py` import DimOS.

## Troubleshooting

- **`No heartbeat from drone N`**: the simulator is not running, or another program already holds that drone's UDP port (a second DimOS, MAVSDK, `check_links.py`). Only one program can listen on a port. For a deeper look: `~/PX4-Autopilot/build/px4_sitl_default/bin/px4-mavlink --instance 0 status`.
- **Takeoff fails with a message about the GCS**: PX4 refused to arm without a ground station. Start QGroundControl.
- **`Unknown blueprint`**: external blueprints are namespaced: `dimos-px4-swarm.swarm-agentic`. If `dimos list` does not show it, `install.sh` went into a different environment than the one you are running.
- **The agent sits on `thinking...`**: its LLM call is failing. Look at the agent terminal; a missing or unfunded API key is the usual cause. Claude also needs `./scripts/install.sh --claude`.
- **A place is "not found"**: the answer says what each source replied. No `GOOGLE_MAPS_API_KEY` means only OpenStreetMap was asked, which knows fewer businesses. A network error means the machine could not reach the map service.
- **A place is found but refused**: it is further than `DIMOS_SWARM_MAX_RANGE` from where the swarm took off. Start the simulator near it with `PX4_HOME_LAT` and `PX4_HOME_LON`.
- **QGroundControl shows one vehicle**: check `python scripts/check_links.py --gcs` with QGC closed. If that sees three systems, restart QGC.
- **Per-instance PX4 logs**: `~/.px4-swarm-logs/px4_<instance>.log`. The instances run without a `pxh>` console; send console commands with `px4-commander --instance <n> ...`.

## Licence

Apache-2.0, the same as DimOS.
