# Test report

Run on 8 December 2026. Autopilot: PX4 `main`, commit `6bd500ab`, three or five instances of PX4's
built-in simulator (SIH, airframe 10040 `sihsim_quadx`). DimOS: `main`, commit `5d91102` (v0.0.16),
installed with the `agents`, `drone` and `web` extras only. Python 3.12 unless stated.

Every number below is from the simulator. None of it is from Gazebo, QGroundControl, a real LLM,
a live map service or a real aircraft; see "Not tested" at the end.

## Summary

| Test | What it proves | Result |
|---|---|---|
| Unit tests, core (`pytest`, no DimOS) | Geometry, shapes, behaviours, speed and acceleration limits, separation check, GPS conversion, place lookup | 134 passed on Python 3.10, 3.11, 3.12, 3.13 |
| Unit tests, DimOS layer (`pytest` inside DimOS) | Stream names and types match, every behaviour module satisfies `SwarmFleetSpec`, all 23 skills have a description and typed arguments; the Rerun drawing code, camera footprint, building and Street View parsing (mocked replies) | 249 passed, inside DimOS's environment |
| Flight tour, three drones (`scripts/swarm_demo.py`) | Every behaviour on real PX4, now including path-following, the corner, and the vee layout | 21 of 21 checks |
| Flight tour, five drones (`--count 5`) | The same, and a full X | 21 of 21 checks |
| Heights while orbiting, vertical and horizontal formations (`tests/flight/level_orbit.py`) | An orbit with no end keeps turning while all drones come to one height and back; a horizontal formation is built at separate heights and levelled only on arrival; a new shape from level separates first | 15 of 15 checks. Orbit turned 0.43 laps in 16 s during the height change; worst radius error 0.80 m; level at 18.0, 18.0, 18.3 m; no safety stop; closest two drones 3.1 m |
| Skill timing through DimOS (`dimos mcp call`, no LLM) | How long each skill holds the agent up | 0.9 to 4.1 s per call, except `swarm_takeoff` at 18.7 s (it waits for the climb). `swarm_formation` without `plane` refused with the question; `swarm_set_altitudes step=0` refused while the drones were still joining the circle and accepted once they were on it; 0 tracebacks |
| Separation stop (`tests/flight/safety_stop.py`) | Two drones on one layer sent through each other are stopped; on separate layers the same swap completes | Passed |
| Lost drone (`tests/flight/lost_link.py`) | One autopilot killed in flight: the rest freeze, landing reports the lost one | Passed |
| DimOS skills (`dimos mcp call`) | Seven modules plus `McpServer` deploy; 19 skills listed at the time; 12 called against flying drones in the final run | Passed |
| DimOS agent with a scripted model | Message in, skill call out, drones move: takeoff, go to a named place, circle a named place, GPS report, come home | Passed |
| One ground-station port (`scripts/check_links.py --gcs`) | Heartbeats from systems 1, 2 and 3 all arrive on UDP 14550 | Passed |
| Rerun view (`dimos --viewer rerun`, bridge saving its stream) | The four viewing streams are drawn by DimOS's Rerun bridge | Passed: see "Rerun view" below |
| Clean install from the archive | `pip install` of the unpacked archive in a fresh environment, then the unit tests | Passed |

## Flight tour, measured

| Check | Three drones | Five drones | Pass limit |
|---|---|---|---|
| Takeoff altitudes (asked 10 / 13 / 16 ... m) | 10.1, 13.2, 15.5 m | 10.0, 13.0, 16.0, 19.2, 21.5 m | takeoff's own check; see note 1 |
| GPS fix | 3D, 10 satellites each | 3D, 10 satellites each | 3D or better |
| Formation shape error: vee | 0.22 m | 0.30 m | 1.0 m |
| line | 0.31 m | 0.28 m | 1.0 m |
| x | 0.32 m | 0.29 m | 1.0 m |
| column | 0.53 m | 0.62 m | 1.0 m |
| ring | 0.27 m | 0.62 m | 1.0 m |
| echelon | 0.40 m | 0.30 m | 1.0 m |
| Shape error while travelling 29 m | 0.29 m | 0.58 m | 1.5 m |
| Shape error after a 90 degree turn | 0.37 m | 0.71 m | 1.0 m |
| Go to a GPS coordinate: centre off target | 0.28 m | 0.26 m | 1.0 m |
| Follow the leader: distance from the leader's flown path | mean 0.19, worst 1.28 m | mean 0.25, worst 1.07 m | worst under 2.0 m, followers behind; see note 2 |
| Follow the leader: closest a follower came to the corner the leader turned at | 0.16 m | 0.05 m | under 1.0 m |
| Follow the leader: vee layout, sideways offsets | +4.2, -4.3 m | +4.2, -4.3, +8.5, -8.5 m | within the wanted +/-4.2 m steps |
| Altitude layers reversed in flight | 20.1, 16.0, 12.0 m | 28.2, 24.0, 20.0, 16.0, 12.0 m | within 0.7 m |
| Orbit, one lap at 20 m radius: radius error | 0.71 m | 1.03 m | 2.0 m |
| Orbit: spacing error round the circle | 3.0 degrees | 1.5 degrees | 12 degrees |
| Orbit: nose-to-centre error | 2 degrees | 2 degrees | reported only |
| Go home: time, and distance from own takeoff point once stopped | 50 s, 0.35 m | 51 s, 0.39 m | 0.8 m |
| Landing: distance from own takeoff point on the ground | 0.24 m | 0.21 m | 1.5 m |
| Closest any two airborne drones came | 3.3 m | 3.0 m | at least 2.0 m and no safety stop |
| Control loop: slowest tick (budget 50 ms) | 20.1 ms | 29.8 ms | 50 ms |

Note 1. The takeoff check is taken the moment the climb is reported complete, which is why the top
drone reads half a metre low; it finishes the climb within the next seconds.

Note 2. Follow mode was rewritten in this round. Before, each follower chased the leader's current
position, so it cut corners and the error grew down the line (worst 2.2 m with three drones, 6.6 m with
five). Now each follower flies to the point on the leader's recorded path that is its slot's distance
behind, plus its sideways offset. Same-simulator comparison on three drones (`tests/flight/follow_path.py`,
old code against new): off the leader's path, worst 4.04 m old, 0.73 m new; closest to the corner, 1.99 m old,
0.06 m new. The tour measures a follower only once the leader has flown far enough for the path to
reach it, because before that the follower is on the pre-start extension line and the measurement is
meaningless. Thresholds were tightened after the old code scored a pass on the first ones, so the check
now tells old from new.

## Changes after the first archive: what was and was not measured

Measured on the simulator: everything in the two rows above, plus the full three- and five-drone tours rerun
with these changes (21 of 21 each).

Not measured: whether a real model asks "horizontal or vertical?" when it should, and keeps quiet when you have said
which. The code enforces the question (a formation without `plane` is refused, with the question in the
refusal), but whether the model relays it well is untested. The agent also still handles one message at a time
(DimOS design), so a message typed while it is thinking waits for the reply to the previous one; what changed is that
no skill now holds it up for more than a few seconds, apart from takeoff.

## Safety tests, measured

| Event | Measured |
|---|---|
| Two drones at 10 m sent through each other | Stop fired at 7.9 m apart, closing at 4.0 m/s; closest approach 5.52 m |
| The same swap on layers 10 / 14 / 18 m | Completed, no stop |
| Drone 3's autopilot killed in flight | Loss noticed after 2.1 s; the other two moved 0.18 m in the next 4 s; landing brought both down and reported "drone 3: link lost, could not be commanded" |

## DimOS, exercised

`dimos list` shows `dimos-px4-swarm.swarm-agentic` and `dimos-px4-swarm.swarm-skills`.
`dimos mcp list-tools` showed 19 `swarm_*` skills in the run described here; the code now defines 23 (path-following layouts, `swarm_wait`, `swarm_street_view`, building-aware `swarm_orbit_place`). On startup each of the six behaviour modules logs
`receiving swarm_state`, and `PlacesModule` logs `receiving gps_location`, which is the evidence that
`autoconnect` joined the streams.

Called through `dimos mcp call` against flying drones, with the answer checked by eye:
`swarm_takeoff`, `swarm_formation shape=x`, `swarm_move`, `swarm_follow_leader`,
`swarm_set_drone_altitude`, `swarm_gps`, `swarm_find_place`, `swarm_goto_place` (one accepted, one
refused for being 2478 m away against the 1000 m limit), `swarm_orbit_place` (radius 22 m chosen from a
20 m footprint), `swarm_orbit`, `swarm_status`, `swarm_return_home`. The other skills
(`swarm_turn`, `swarm_set_altitudes`, `swarm_orbit_gps`, `swarm_goto_gps`, `swarm_hold`,
`swarm_land`, `swarm_connect`) were called the same way on an earlier build of the same modules.

Agent path: with `DIMOS_SWARM_MODEL_FIXTURE=tests/fixtures/agent_places_gps.json`, five
`dimos agent-send` messages produced the five expected skill calls and the drones took off, flew to
"pad b", circled "the test tower" for half a lap at 22 m, reported GPS, came home and landed. The
model's answers are scripted, so this proves the wiring from message to motor, not an LLM's choice
of skill.

## Rerun view

Added after the flight tests above; those were not re-flown, because this change only adds four
published streams and drawing code and does not touch the control loop. The unit tests were re-run.

Three flights were made with DimOS's `RerunBridgeModule` running and saving its stream
(`rerun_save`), twice through `dimos mcp call` and once through the scripted agent. Reading the saved
recordings back:

- `world/swarm/drones`, `heading`, `height` and `targets`, `map/drones` and the three
  `plots/altitude/drone_N` series each received one entry per published frame (963 in a 3 minute
  flight, which is 5 Hz).
- Positions are x east, y north: the first frame has the drones at x = 0, 3 and 6 m, as the
  simulator starts them; map coordinates match the drones' GPS.
- `world/swarm_events` carried each behaviour change ("now: hold", "now: formation 'vee' ...",
  "now: orbit ...", "now: landing").
- Everything is in one recording (application `dimos`), so the bridge's layout applies to it.
- `dimos topic echo drone_poses` prints `PoseArray(frame_id=world, num_poses=3)`.

The recording was then opened in the Rerun 0.32 viewer on a virtual display with software
rendering, which is where `docs/rerun_swarm.png` comes from: three coloured trails on three
altitude layers, labels, the altitude chart and the event log all draw as intended.

Not verified: the live window on a real desktop (DimOS starts `dimos-viewer`, which is not
installed here), the map's background tiles (the tile server is blocked here; the dots and trails
draw without them), and how it performs with a GPU.

## Bugs found by this testing, and fixed

1. **"Arrived home" was reported while the drones were still flying through.** The go-home check
   only asked "is every drone within 0.8 m of its takeoff point", which is true for an instant as
   a drone passes over it at speed. `swarm_return_home` would then have started the landing early,
   1.2 to 1.5 m off. It now needs close and stopped for one second, and stays true once reached.
2. **"Settled" could be true in the first instant after a move command**, before anything had begun
   to move. Behaviours now report whether they still intend to move (`at_rest`), and "settled"
   respects it.
3. **Status said "on the ground" while drones were still descending.** It now says "landing".
4. Earlier rounds: arrival overshoot of 0.9 m on short moves (fixed with acceleration feed-forward);
   a separation stop that triggered at a fixed 2 m, too late at 8 m/s closing (now uses closing
   speed); landing that hung on a drone whose link was gone (now reported and skipped).

## Known behaviour, not fixed

- After a long leg at 4 m/s the drones run 1.4 to 1.6 m past the stop point and take about 10 s to
  settle back. After 29 m at 2.5 m/s it is about 0.8 m. Gentler braking and sending position 0.3 s
  later than acceleration were both tried; neither changed it. The cause is not established.
- `dimos topic echo` cannot show `swarm_state` or `gps_location`, because they are plain Python
  objects sent pickled rather than LCM message types.
- With three drones the `x` shape is a centre and two front arms.

## Not tested

| Not tested | Why | What stands in for it |
|---|---|---|
| Gazebo with three x500 (`scripts/sim_gazebo.sh`) | Gazebo cannot be downloaded where this was built | The same PX4, the same ports and the same code flown on SIH. Flight dynamics differ |
| QGroundControl showing three vehicles | No display, and its download host is blocked | All three systems' heartbeats arriving on its port |
| A real LLM choosing skills | No API key | A scripted model through the real DimOS agent |
| Live Google Maps, OpenStreetMap, Nominatim building outline and height, Street View | Hosts blocked; no API key here | Parsers tested against replies written to the documented formats (`tests/test_buildings.py`). Many OSM buildings carry no height; the code then asks you for one rather than guessing |
| Gazebo camera (`CAMERA=down`, model `x500_mono_cam_down`) and the camera footprint on real ground | Gazebo cannot run here; SIH has no camera | The footprint is drawn from altitude, attitude and the lens angle, checked on a synthetic recording. It assumes flat ground at 0 m. The camera image is not yet streamed into DimOS or Rerun |
| Several commands in a row with no confirmation, and the horizontal/vertical question | Needs a real LLM | The prompt carries the rules, and `swarm_formation` refuses until `plane` is given. Only a real model run will show whether it obeys the chaining rule or relays the question well. Flight test 001 showed it waiting 60 s in `swarm_wait`, which is why that rule was tightened |
| `scripts/add_building.sh`, `scripts/qgc.sh` | Need Gazebo and a display | `bash -n` and shellcheck only |
| Wind, GPS error, sensor noise beyond SIH defaults, loss of the ground computer | Not simulated | Nothing |
| The X500 V2 airframe itself | No hardware | Nothing. Gains, speeds and the stop behaviour above will differ |
