English · [한국어](README_KO.md)

# viz artifacts

Files of the central viz app (`srf_engine::App` named `viz`). The engine gives every App the folder
`<artifacts root>/<app name>/`; in this workspace the root is `artifacts`, next to the robot apps (one folder per robot name).

| Path | What |
|---|---|
| `maps/arena_1216_final/` | Shared map handed out to every robot when it connects (srf map folder: `map.yaml`, `map.pgm`, `map.id`) |
| `fleet/graph.yaml` | Traffic graph: home1..4, goal1..4, the clockwise one-way loop and the shared sections (mutex C, E, D, W) |
| `fleet/mission.json` | The lesson 21 mission (four robots, orders J17..J20, backlog, speed, handoff) |
| `runs/` | Records of each mission run (not committed) |

Source: the arena of lessons 20 and 21 (`waffle-mpx-lyrical/lessons/20-task-allocation/arena`): `arena_1216_final.pgm`,
0.025 m per cell, origin (−0.431, −0.782); `graph.yaml` copied unchanged.
