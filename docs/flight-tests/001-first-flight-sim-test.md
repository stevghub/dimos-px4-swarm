# Flight sim test 001: first run on the Aorus

**Run by Steve (`stevghub`) on 8 December 2026, about 11:19 to 11:37 local time, on the Dimensional
Aorus laptop (Ubuntu 22.04).** This is the first run of the whole chain on his own hardware, and the
first time the swarm was driven by a language model through the Human CLI.

This page records what the screenshot taken at 11:37 shows (`001-aorus-screenshot.png`) and nothing
else. Anything it cannot show is listed at the end as not known, not as passed.

## The chain that ran

| Piece | Evidence in the screenshot |
|---|---|
| PX4 simulator, three drones | Vehicles 1 and 2 listed in QGroundControl, "Offboard"; `swarm_status` lists drones 1, 2 and 3 |
| QGroundControl, one window for all vehicles | "Multi Vehicle Selection" panel; map of Zurich around 47.3974, 8.5482 |
| DimOS swarm modules and agent | Human CLI log shows `swarm_status` and `swarm_move` tool calls and an agent reply |
| Human CLI with a language model | Lines tagged `human`, `tool`, `agent` in the CLI window (the model used is not visible) |
| Rerun, DimOS Viewer (rerun 0.32.0) | 3D view with three trails, altitude chart, events log, recording of about 18 minutes |

## What the screenshot shows

At 11:31:40 `swarm_status` reported, with the swarm following drone 1 (all in the OFFBOARD mode, armed, battery 51%):

| Drone | North | East | Altitude | Heading |
|---|---|---|---|---|
| 1 (leader) | +166.2 m | +117.4 m | 30.0 m | 91 |
| 2 | +166.4 m | +102.3 m | 30.0 m | 91 |
| 3 | +166.6 m | +87.4 m | 30.0 m | 91 |

- Behaviour line: "following drone 1, 15 m gaps, course 91". The closest pair, drones 2 and 3, was 14.9 m
  apart horizontally. So the trailing line held its 15 m gaps while travelling east.
- At 11:31:41 the agent called `swarm_move` with north -150, east 0 ("About 60 s"). At 11:31:43 it reported that
  the 100 m east leg was finished, with drones 2 and 3 trailing drone 1.
- Rerun's events log: 19:29:15 hold, 19:29:25 following drone 1, 19:34:42 going home, 19:35:24 landing,
  19:35:49 on the ground (UTC; 11:29 to 11:35 local). So the run ended with a return home and a landing.
- Rerun's altitude chart shows all three drones at 30 m.

## Findings

1. **The agent stopped between steps.** It said the 150 m south and 50 m west legs were still to come and
   that it would send each once the one before finished, and the user had to type `continue`. The user
   wants multi-step requests to run straight through unless something blocks a step.
2. **Two safety stops, both with the drones on the same altitude layer.** The status text lists
   11:25:35 (drones 1 and 2, 7.2 m apart horizontally, 0.0 m vertically) and 11:25:53 (4.7 m apart, closing at
   1.9 m/s), each followed by "Holding position". Both are before follow mode began at 11:29, so follow mode did not
   cause them. The layers were 30, 30, 30 m. The stop did its job; the cause of the drones converging is not shown.
3. **The Rerun Map panel says "Unknown view class".** This viewer was built without Rerun's `map_view`
   feature, so the panel is empty. The drone positions are not lost; only the street map is not drawn.
4. **QGroundControl showed "Not Ready" for vehicle 1** in its top bar at 11:37. The screenshot is taken after the
   landing, and does not show why. Not investigated.

## Not known from this evidence

- Whether the earlier legs (takeoff, formations, the first legs of the path) behaved as asked.
- Which model drove the agent, and how many requests it handled.
- Whether drone 3 appeared in QGroundControl (the vehicle list shows vehicles 1 and 2 in view).
- Any flight number: no measurement here comes from a log, only from what was on screen.

## What was changed because of this run

- The agent's instructions now say to carry out a multi-step request without asking between steps, and list
  what does stop it. A new `swarm_wait` skill lets the agent wait for a long leg to finish.
- The default Rerun layout no longer includes the Map panel; it has a top-down view that needs no map feature.
  Set `DIMOS_SWARM_RERUN_MAP=1` to put the map back if your viewer has it.
- Follow-the-leader now flies the path the leader flew, with changeable positions for the followers.
  See the README.

## Reproducing it

```
./scripts/sim_sih.sh          # terminal 1, from the repo folder
./scripts/qgc.sh              # terminal 2
DIMOS_SWARM_VIEWER=rerun ./scripts/agent.sh    # terminal 3
~/dimos/.venv/bin/dimos humancli               # terminal 4
```
