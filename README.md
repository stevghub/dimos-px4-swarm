# dimos-px4-swarm

Fly three PX4 drones as one group from [DimOS](https://github.com/dimensionalOS/dimos), by typing to its agent.

```
"take off, make an x formation, then circle 454 Natoma Street"

Human CLI ──► Agent (LLM) ──► McpServer ──► 19 swarm_* skills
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
| `SwarmFleetModule` | Owns the drones: MAVLink links and the 20 Hz control loop | Out `swarm_state`, `gps_location`; for viewing: Out `drone_poses`, `drone_targets`, `drone_gps`, `swarm_events` | `swarm_connect`, `swarm_status`, `swarm_takeoff`, `swarm_move`, `swarm_hold`, `swarm_return_home`, `swarm_land` |
| `FormationModule` | Rigid shapes: `line`, `column`, `vee`, `echelon`, `ring`, `x`; turning | In `swarm_state` | `swarm_formation`, `swarm_turn` |
| `FollowLeaderModule` | One drone leads, the others trail its real position | In `swarm_state` | `swarm_follow_leader` |
| `AltitudeLayersModule` | A different height for every drone, in any behaviour | In `swarm_state` | `swarm_set_altitudes`, `swarm_set_drone_altitude` |
| `OrbitModule` | Circles a point or a GPS coordinate, drones evenly spaced, noses pointed in | In `swarm_state` | `swarm_orbit`, `swarm_orbit_gps` |
| `GpsNavigationModule` | GPS report (coordinates, fix, satellites); fly to a coordinate | In `swarm_state` | `swarm_gps`, `swarm_goto_gps` |
| `PlacesModule` | Map knowledge: fly to, or circle, an address or a named place | In `swarm_state`, In `gps_location` | `swarm_find_place`, `swarm_goto_place`, `swarm_orbit_place` |

Both blueprints also include DimOS's own viewer modules (`RerunBridgeModule`, `RerunWebSocketServer`) through `vis_module`, so the simulation is drawn in Rerun; see "Watching it in Rerun".

Only `SwarmFleetModule` talks to the drones. The others send it commands by RPC (through `SwarmFleetSpec`) and read the swarm's state from its `swarm_state` stream. It works for 1 to 10 drones; three is the default.

## Status: what has and has not been tested

Tested on 8 December 2026 against **real PX4** (main, commit `6bd500ab`) running PX4's built-in simulator (SIH), and **DimOS** main (commit `5d91102`). See `docs/TEST_REPORT.md` for every number.

| Piece | State |
|---|---|
| Geometry, shapes, behaviours, limits, separation check, GPS, place lookup | **Verified**: 134 unit tests, on Python 3.10 to 3.13 |
| DimOS layer: streams match, Spec is satisfied, skills are described and typed | **Verified**: 34 more tests, run inside DimOS |
| Every behaviour flown on three PX4 instances | **Verified**: `scripts/swarm_demo.py`, 19 of 19 checks |
| Five drones, including a full X | **Verified**: the same tour with `--count 5` |
| Separation safety stop | **Verified** in flight: `tests/flight/safety_stop.py` |
| A drone lost in mid-flight | **Verified** in flight: `tests/flight/lost_link.py` |
| DimOS: 8 modules deploy, 19 skills served and called through `dimos mcp call` | **Verified** |
| Rerun view: drones, targets, trails, map dots, altitude chart and events reach the viewer through DimOS's bridge | **Verified** by flying with the bridge running and reading the saved recording back; the picture in this README is that recording opened in the Rerun viewer. Not yet seen live on a desktop, and the map tiles could not be downloaded where it was built |
| DimOS agent → skill → drones | **Verified with DimOS's mock model** (recorded answers). This proves the wiring, not an LLM's judgement |
| Place lookup from the place book and from typed coordinates | **Verified** end to end through DimOS |
| All drones arrive on one ground-station port (UDP 14550) | **Verified** (`scripts/check_links.py --gcs`) |
| Place lookup through Google Maps and OpenStreetMap | **Verified against recorded replies only.** The live services could not be reached from where this was built |
| A real LLM flying it (Claude or OpenAI) | **Not verified**: no API key where it was built |
| Gazebo (`scripts/sim_gazebo.sh`) | **Not verified here.** An earlier version of this launcher started three `gz_x500` on WSL, but drone 1's offboard link gave no heartbeat there and the cause was never found |
| QGroundControl itself showing three vehicles | **Not verified** (no display where it was built). The port check above is the evidence |
| `scripts/add_building.sh` | **Not verified** |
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

## Run it

One terminal each, in this order.

```bash
./scripts/sim_sih.sh            # 1. three drones on PX4's built-in simulator (the tested path, no 3D)
                                #    or ./scripts/sim_gazebo.sh for three x500 in one Gazebo world
./scripts/qgc.sh                # 2. ONE QGroundControl; it lists Vehicle 1, 2 and 3 by itself
python scripts/check_links.py   # 3. optional: confirm the plumbing (close QGC first for this one)
```

To start the simulator somewhere real, so that addresses nearby are in range:

```bash
PX4_HOME_LAT=37.78097 PX4_HOME_LON=-122.40688 PX4_HOME_ALT=10 ./scripts/sim_sih.sh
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
./scripts/agent.sh call swarm_formation shape=x spacing=6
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
- **Map**: the drones and their trails on OpenStreetMap, from their GPS coordinates. The viewer downloads the map tiles, so it needs internet.
- **Altitude chart**: one line per drone.
- **Events**: behaviour changes and safety stops.

How it is wired: the fleet module publishes four streams of standard DimOS message types (`drone_poses`, `drone_targets` and `drone_gps` are `PoseArray`; `swarm_events` is `String`). DimOS's `RerunBridgeModule` listens to every stream, and `dimos_swarm/rerun_view.py` tells it how to draw these four. Because they are standard types, `dimos topic echo drone_poses` works too.

```bash
DIMOS_SWARM_VIEWER=web  ./scripts/agent.sh    # viewer in the browser instead of a window
DIMOS_SWARM_VIEWER=none ./scripts/agent.sh    # no viewer
```

The viewer shows what PX4 reports, not a rendered world: there are no buildings, terrain or aircraft models in it. For that you need Gazebo (`scripts/sim_gazebo.sh`).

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
- **The map knows a footprint, not a height.** Set the altitude layers above the building before circling it.
- **Lookups send data out.** The place text and the swarm's approximate position go to Google or OpenStreetMap. Coordinates and place-book names are never sent anywhere.

## Skills

| Skill | What it does |
|---|---|
| `swarm_takeoff(altitude, step)` | Arm and climb; drone 1 at `altitude`, each next drone `step` metres higher |
| `swarm_formation(shape, spacing, heading)` | Form a shape around where the group is |
| `swarm_move(north, east)` | Move the formation, or the leader in follow mode, by metres |
| `swarm_turn(heading)` | Turn the formation to a compass heading |
| `swarm_follow_leader(leader, gap)` | One drone leads, the rest trail it |
| `swarm_set_altitudes(altitude, step)` | New altitude layers for all drones |
| `swarm_set_drone_altitude(drone, altitude)` | Change one drone's height |
| `swarm_orbit(north, east, radius, laps, speed, clockwise)` | Circle a point given in metres |
| `swarm_orbit_gps(latitude, longitude, radius, ...)` | Circle a GPS coordinate |
| `swarm_orbit_place(place, radius, ...)` | Circle an address or a named place |
| `swarm_gps()` | Every drone's GPS coordinate and fix quality |
| `swarm_goto_gps(latitude, longitude, speed)` | Fly the group to a GPS coordinate |
| `swarm_goto_place(place, speed)` | Fly the group to an address or a named place |
| `swarm_find_place(place)` | Look a place up without moving |
| `swarm_hold()` | Stop and hover |
| `swarm_return_home()` | Fly back above the takeoff points and land |
| `swarm_land()` | Land where they are |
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

- **Altitude layers are the collision protection.** When the fleet changes shape each drone flies a straight line to its new slot, and those lines can cross. On separate layers (default 10, 13, 16 m) crossing paths pass over and under each other. If you put drones on the same height, you are told that protection is gone.
- **Separation stop.** If two airborne drones on the same layer get within 2 m, or are closing fast enough to get there within 1.5 s, the whole fleet freezes in place and the next skill answer says `SAFETY STOP`. Give any new command to carry on.
- **Lost drone.** No position from a drone for 2 s freezes the others where they are. Landing then lands the drones it can reach and reports the one it cannot; that drone is left to PX4's own failsafe.
- **GPS.** Takeoff is refused without a 3D fix on every drone.
- **Limits.** Nothing is sent further than 1000 m from the takeoff area, faster than 4 m/s, or outside 2 to 120 m altitude. Formation spacing is 3 to 50 m.
- **Simulator only.** No geofence in PX4 is configured, there is no manual override path, MAVLink here is unauthenticated, and nothing knows about terrain, buildings or airspace on the way to an address. Do not point this at real aircraft. In many countries one pilot flying several aircraft at once also needs specific permission.

## Tests

```bash
~/dimos/.venv/bin/python -m pytest          # 178 tests: 134 core + 34 on the DimOS layer + 10 on the Rerun view
python scripts/swarm_demo.py                # flight test, simulator running
python scripts/swarm_demo.py --count 5      # the same with five drones (start the simulator with COUNT=5)
python tests/flight/safety_stop.py          # separation stop, simulator running
python tests/flight/lost_link.py            # kills one autopilot in flight; restart the simulator afterwards
```

In a Python without DimOS, `pytest` runs the 134 core tests and skips the rest (the Rerun tests need the Rerun SDK).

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
| `DIMOS_SWARM_PLACES_FILE` | `~/.config/dimos-px4-swarm/places.json` | Your own named places |
| `GOOGLE_MAPS_API_KEY` | unset | Lets place lookups use Google Maps |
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
| `dimos_swarm/places.py` | Place lookup: place book, Google Maps, OpenStreetMap |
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
