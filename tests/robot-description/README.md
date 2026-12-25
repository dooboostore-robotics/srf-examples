English · [한국어](README_KO.md)

# robot-description

The robot description (URDF · SRDF · meshes) is copied whole into each app. This test checks that the copies are usable and that what must be the same is the same.

## Flow

```mermaid
flowchart LR
    U["URDF of<br/>each app"] --> M["package://<br/>meshes"]
    Y["app.yaml<br/>packages"] --> M
    M --> F{"do the files<br/>exist"}
    O["recycling-ws<br/>original"] --> E{"is the body<br/>the same"}
    C["three copies"] --> E
```

| Test | What it checks |
|---|---|
| Meshes | Whether the `package://` meshes in the URDFs of the 7 apps resolve through `packages` in that app's app.yaml and the files exist |
| Same body | Whether the robots with an arm of rl_recycling · multi-control-ws · points-map-surface are the same as that of recycling-ws: links · joints · limits · collision shapes · meshes · SRDF, wrist camera 30° |

```bash
cd tests && ./run.sh robot_description
```

When it fails, carry the change from the original over to that copy by hand. If a shared fact is wrong, fix all copies together.
