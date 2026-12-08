# dimos-px4-swarm

Fly three PX4 drones as one group from [DimOS](https://github.com/dimensionalOS/dimos), by typing to its agent.

```
"take off, make an x formation, then circle the building 60 m north"

Human CLI ──► DimOS agent (LLM) ──► swarm_* skills
                                        │
                                   SwarmModule            one DimOS module
                                        │
                                      Fleet               one control loop, 20 Hz
                        ┌───────────────┼───────────────┐
                    behaviours: formation · follow the leader · orbit · go home
                        └───────────────┼───────────────┘     + altitude layers on all of them
                          MAVLink position setpoints
                  UDP 14540        UDP 14541        UDP 14542
                     ▼                ▼                ▼
                  drone 1          drone 2          drone 3        PX4 SITL
                     └────────────────┼────────────────┘
                                 UDP 14550
                                      ▼
                             one QGroundControl
```

What you get:

| Behaviour | What it does | File |
|---|---|---|
| Formation | Holds a rigid shape (`line`, `column`, `vee`, `echelon`, `ring`, `x`), moves it and turns it | `dimos_swarm/behaviors/formation.py` |
| Follow the leader | One drone leads, the others trail its real position | `dimos_swarm/behaviors/follow_leader.py` |
| Altitude layers | Every drone at its own height, in every behaviour | `dimos_swarm/altitude_layers.py` |
| Orbit | Circles a point such as a building, drones evenly spaced, noses pointed in | `dimos_swarm/behaviors/orbit.py` |

It works for any number of drones from 1 to 10; three is the default.

## Status: what has and has not been tested

Tested on 8 December 2026 against **real PX4** (main, commit `6bd500ab`) running three instances of PX4's built-in simulator (SIH), and **DimOS** main (commit `5d91102`).

| Piece | State |
|---|---|
| Geometry, shapes, behaviours, speed limits, separation check | **Verified**: 91 unit tests (`pytest`) |
| All behaviours flown on three PX4 instances | **Verified**: `scripts/swarm_demo.py`, 17 of 17 checks |
| Separation safety stop | **Verified** in flight: `tests/flight/safety_stop.py` |
| DimOS module: blueprint loads, 13 skills served and called through `dimos mcp call` | **Verified** |
| DimOS agent → skill → drones | **Verified with DimOS's mock model** (recorded answers, `tests/fixtures/`). This proves the wiring, not an LLM's judgement |
| All three drones arrive on one ground-station port (UDP 14550) | **Verified** (`scripts/check_links.py --gcs`) |
| A real LLM flying it (Claude or OpenAI) | **Not verified**: no API key where it was built. The system prompt and skill descriptions are untested against a real model |
| Gazebo (`scripts/sim_gazebo.sh`) | **Not verified here.** An earlier version of this launcher started three `gz_x500` on WSL, but drone 1's offboard link gave no heartbeat there and the cause was never found |
| QGroundControl itself showing three vehicles | **Not verified** (no display where it was built). The port check above is the evidence |
| `scripts/add_building.sh` | **Not verified** |
| Real aircraft | **Not for real aircraft.** See Safety |

Measured in the flight test: formations settle within about 0.45 m of their shape, a formation in transit holds its shape within about 0.3 m, an orbit holds its radius within about 0.7 m, followers hold their gap within about 0.5 m on a straight run (they cut the corner by up to 3 m when the leader turns sharply), and drones land within 0.3 m of where they took off. Those are simulator numbers with near-perfect GPS. Expect worse outdoors.

## What this is, and what it is not

This is **centralized fleet control**: one program decides where every drone goes. A swarm in the strict sense is decentralized: each drone reacts to its neighbours and there is no single brain. Centralized is the right design for three drones under one agent, but call it what it is.

## Setup

You need PX4 built for simulation (`~/PX4-Autopilot`, with `make px4_sitl` working) and DimOS installed in a virtual environment (`~/dimos/.venv`).

```bash
git clone https://github.com/stevghub/dimos-px4-swarm ~/dimos-px4-swarm
cd ~/dimos-px4-swarm
./scripts/install.sh            # add --claude if you will use an Anthropic key
```

Paths can be overridden with `PX4_DIR` and `DIMOS_VENV`.

## Run it

One terminal each, in this order.

```bash
./scripts/sim_gazebo.sh         # 1. three x500 in one Gazebo world   (or ./scripts/sim_sih.sh, no 3D)
./scripts/qgc.sh                # 2. ONE QGroundControl; it lists Vehicle 1, 2 and 3 by itself
python scripts/check_links.py   # 3. optional: confirm the plumbing (close QGC first for this one)
```

Then pick how to drive it:

**A. No DimOS, no LLM.** The fastest way to see everything work:

```bash
python scripts/swarm_demo.py            # flies every behaviour and prints PASS/FAIL
python scripts/swarm_demo.py --quick    # takeoff, one formation, land
```

Run it with the DimOS environment's Python (`~/dimos/.venv/bin/python`) or any Python that has `pymavlink`.

**B. DimOS skills, no LLM.** No API key needed. Good for debugging:

```bash
./scripts/agent.sh --no-llm
# in another terminal:
./scripts/agent.sh call swarm_takeoff
./scripts/agent.sh call swarm_formation shape=x spacing=6
./scripts/agent.sh call swarm_orbit north=60 east=0 radius=25
./scripts/agent.sh call swarm_return_home
```

**C. The agent.** Needs `ANTHROPIC_API_KEY` or `OPENAI_API_KEY` in the environment:

```bash
./scripts/agent.sh              # terminal 3
./scripts/agent.sh cli          # terminal 4
```

Then talk to it:

```
take off with the drones 4 metres apart in height
make a vee formation facing east and move 30 metres east
switch to follow the leader with drone 2 in front, then go 40 metres north
put drone 3 up at 25 metres
circle the point 60 metres north of where we started, radius 25, two laps
come home
```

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
| `swarm_orbit(north, east, radius, laps, speed, clockwise)` | Circle a point |
| `swarm_hold()` | Stop and hover |
| `swarm_return_home()` | Fly back above the takeoff points and land |
| `swarm_land()` | Land where they are |
| `swarm_status()` | Real position, altitude, mode and battery of every drone, and the closest pair |
| `swarm_connect()` | Retry the connection |

Positions are metres north and east of where drone 1 took off. Headings are compass degrees.

**About the `x` formation:** an X needs five aircraft, a centre and four arms. With three, `x` gives the centre and the two front arms. Start the simulator with `COUNT=5` and `DIMOS_SWARM_COUNT=5` for a full X.

## How it works

**A shared frame.** PX4 flies in a "local" frame measured from where each drone booted, so every drone thinks it is at zero. The fleet instead reads each drone's latitude and longitude, picks drone 1's start as the origin, and does all its maths in metres north and east of that (`dimos_swarm/geo.py`). `scripts/check_links.py` prints both, side by side.

**One writer.** Only one process may send setpoints to a drone, or they fight. So there is one DimOS module and one control loop (`dimos_swarm/fleet.py`). Behaviours never talk to a drone. Twenty times a second the loop asks the active behaviour "where should each drone be?", and sends the answers. Switching behaviour is swapping one object.

**Smooth, simultaneous motion.** A behaviour may ask for a 40 m jump. The fleet keeps a *reference* per drone that walks to the target, speeding up and braking within limits, and sends PX4 the reference's position, velocity and acceleration. All references are stepped in the same tick, which is what makes the drones move together. The velocity and acceleration are what stop a drone overshooting: with position and velocity only, drones arrived 0.9 m past their slot and crept back; with acceleration added that fell to 0.05 m.

**The LLM is not in the loop.** The agent decides *what* to do and calls a skill. The 20 Hz loop does the flying. An LLM takes seconds per decision and PX4 drops out of offboard mode if setpoints stop, so it could never fly the drones directly.

## Safety

- **Altitude layers are the collision protection.** When the fleet changes shape each drone flies a straight line to its new slot, and those lines can cross. On separate layers (default 10, 13, 16 m) crossing paths pass over and under each other. If you put drones on the same height, you are told that protection is gone.
- **Separation stop.** If two airborne drones on the same layer get within 2 m, or are closing fast enough to get there within 1.5 s, the whole fleet freezes in place and the next skill answer says `SAFETY STOP`. Give any new command to carry on.
- **Lost telemetry.** No position from a drone for 2 s also freezes the fleet.
- **Limits.** Nothing is sent further than 300 m from the takeoff area, faster than 4 m/s, or outside 2 to 120 m altitude. Formation spacing is 3 to 50 m.
- **Simulator only.** No geofence in PX4 is configured, there is no manual override path, and MAVLink here is unauthenticated. Do not point this at real aircraft. In many countries one pilot flying several aircraft at once also needs specific permission.

## Tests

```bash
pip install pytest && pytest                 # 91 unit tests, no simulator needed
python scripts/swarm_demo.py                 # flight test, simulator running
python tests/flight/safety_stop.py           # safety-stop flight test, simulator running
```

The agent path without an LLM:

```bash
DIMOS_SWARM_MODEL_FIXTURE=tests/fixtures/agent_takeoff_x_land.json \
  ~/dimos/.venv/bin/dimos --viewer none run dimos-px4-swarm.swarm-agentic
~/dimos/.venv/bin/dimos agent-send "take off"      # then "make an x formation", then "land"
```

## Settings

| Variable | Default | Purpose |
|---|---|---|
| `PX4_DIR` | `~/PX4-Autopilot` | PX4 checkout |
| `DIMOS_VENV` | `~/dimos/.venv` | DimOS virtual environment |
| `COUNT`, `SPACING` | `3`, `3` | Simulator: number of drones and metres between start points |
| `HEADLESS` | unset | `1` runs Gazebo without the 3D window |
| `DIMOS_SWARM_COUNT` | `3` | Number of drones the DimOS module connects to |
| `DIMOS_SWARM_BASE_PORT` | `14540` | Drone 1's MAVLink UDP port; drone N uses the next ones |
| `DIMOS_SWARM_AGENT_MODEL` | Claude if `ANTHROPIC_API_KEY` is set, else DimOS's default | Agent LLM, e.g. `anthropic:claude-sonnet-5-5`, `gpt-4o` |

## Layout

| Path | What it is |
|---|---|
| `dimos_swarm/geo.py` | Latitude/longitude ↔ metres in the shared frame |
| `dimos_swarm/px4_link.py` | One MAVLink connection to one PX4 drone |
| `dimos_swarm/fleet.py` | The control loop: references, limits, setpoints, safety stop |
| `dimos_swarm/altitude_layers.py` | Altitude layers and their checks |
| `dimos_swarm/behaviors/` | `formation`, `follow_leader`, `orbit`, `go_home`, and `Hold` in `base` |
| `dimos_swarm/swarm_module.py` | The DimOS module and its skills |
| `dimos_swarm/blueprint.py` | `swarm-agentic` and `swarm-skills` blueprints, and the agent's system prompt |
| `scripts/` | Simulators, QGroundControl, install, agent launcher, demo, link check, building marker |
| `tests/` | Unit tests, flight tests, mock-model fixture |

`fleet`, `px4_link` and the behaviours need only `pymavlink`. Only `swarm_module.py` and `blueprint.py` import DimOS.

## Troubleshooting

- **`No heartbeat from drone N`**: the simulator is not running, or another program already holds that drone's UDP port (a second DimOS, MAVSDK, `check_links.py`). Only one program can listen on a port. For a deeper look: `~/PX4-Autopilot/build/px4_sitl_default/bin/px4-mavlink --instance 0 status`.
- **Takeoff fails with a message about the GCS**: PX4 refused to arm without a ground station. Start QGroundControl.
- **`Unknown blueprint`**: external blueprints are namespaced: `dimos-px4-swarm.swarm-agentic`. If `dimos list` does not show it, `install.sh` went into a different environment than the one you are running.
- **The agent sits on `thinking...`**: its LLM call is failing. Look at the agent terminal; a missing or unfunded API key is the usual cause. Claude also needs `./scripts/install.sh --claude`.
- **QGroundControl shows one vehicle**: check `python scripts/check_links.py --gcs` with QGC closed. If that sees three systems, restart QGC.
- **Per-instance PX4 logs**: `~/.px4-swarm-logs/px4_<instance>.log`. The instances run without a `pxh>` console; send console commands with `px4-commander --instance <n> ...`.

## Licence

Apache-2.0, the same as DimOS.
