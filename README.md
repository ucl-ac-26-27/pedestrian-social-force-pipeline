# Pedestrian Social Force Simulation Pipeline

**How do pedestrians move through an interior when walls, obstacles and other people push on them, and can we plan, simulate and replay that movement inside Rhino/Grasshopper?**

## Overview

Planning how people move through a building is a question of both route and behaviour. A route says where someone wants to go (through which doors, past which corners, to which exit). Behaviour says what actually happens on the way: people slow down near walls, step around obstacles, keep their distance from strangers and drift towards friends. A shortest-path line captures the first and none of the second.

This repository joins the two. It uses Rhino and Grasshopper to **plan** each pedestrian's route, a modified version of [PySocialForce](https://github.com/yuxiang-gao/PySocialForce) (an implementation of the extended social force model) to **simulate** how each pedestrian follows that route under the forces of walls, obstacles and other pedestrians, and Grasshopper again to **replay** the frame-by-frame trajectories and **analyse** the resulting paths.

The work is split into three stages that never import each other. What passes between them is plain data: arrays copied out of Grasshopper into the Python example, and a trajectory JSON file read back into Grasshopper.

| Stage | Folder | Entry point and data |
| --- | --- | --- |
| 01 · Path planning and data preprocessing | [01-path-planning-and-data-preprocessing](01-path-planning-and-data-preprocessing/) | Group 01 of `获取数据.gh`. Input: exits, pedestrian start points and initial velocities, obstacle lines. Output: initial state, waypoint and wall-line arrays. |
| 02 · Python social force simulation | [02-python-social-force-simulation](02-python-social-force-simulation/) | `examples/example.py` reads the scene arrays written in the file and `example.toml`, runs the local `pysocialforce`, and exports `examples/agent_trajectories.json`. |
| 03 · Simulation playback and spatial analysis | [03-simulation-playback-and-spatial-analysis](03-simulation-playback-and-spatial-analysis/) | Group 03 of the same `获取数据.gh`. Reads the per-frame trajectories, replays them, rebuilds the simulated routes and measures path length. The folder holds `points.json`, the data used for the path analysis. |

### How the pipeline fits together

Each box is one step on the Grasshopper canvas or in the Python script. Grasshopper plans the routes, Python simulates, Grasshopper shows and measures the result.

```mermaid
flowchart LR
    classDef gh fill:#e8f0fe,stroke:#4c78a8,color:#111
    classDef py fill:#fff4d6,stroke:#b8860b,color:#111
    classDef data fill:#e6f4ea,stroke:#2b9348,color:#111

    A["<b>01.1</b><br/>Walkable grid"]:::gh
    B["<b>01.2</b><br/>Snap endpoints"]:::gh
    C["<b>01.3</b><br/>Shortest path"]:::gh
    D["<b>01.4</b><br/>Planned path<br/>optimization"]:::gh
    E["<b>01.5</b><br/>Format and<br/>export arrays"]:::gh
    F["<b>02</b><br/>Python social force<br/>simulation"]:::py
    J1[("agent_trajectories.json")]:::data
    G["<b>03.1</b><br/>Import trajectory JSON"]:::gh
    H["<b>03.2</b><br/>Playback"]:::gh
    I["<b>03.3</b><br/>Reconstruct and<br/>optimize paths"]:::gh
    K["<b>03.4</b><br/>Path analysis"]:::gh

    A --> B --> C --> D --> E --> F --> J1 --> G
    G --> H
    G --> I --> K
```

**Key**

- 🟦 a step in the Grasshopper definition
- 🟨 the Python simulation
- 🟩 the data handed from Python back to Grasshopper
- an arrow is the next step

### What the simulator does with a scene

Stage 02 takes the planned scene and advances it one time step at a time. Each input below is a separate argument of `example.py` (its type is in italics), and the settings in `example.toml` are split into scene settings and one block per force. At every step each pedestrian is pulled towards the current waypoint and pushed by everything around them. The forces are summed, positions and velocities are updated, and the step at which each pedestrian reaches the final goal is recorded.

```mermaid
flowchart TB
    classDef input fill:#fff4d6,stroke:#b8860b,color:#111
    classDef cfg fill:#fdf0e0,stroke:#c77d1a,color:#111
    classDef step fill:#e8f0fe,stroke:#4c78a8,color:#111
    classDef out fill:#e6f4ea,stroke:#2b9348,color:#111

    subgraph IN["Inputs: scene arrays written in example.py"]
        direction LR
        I1["<b>initial_state</b><br/><i>array, one row per pedestrian:<br/>[px, py, vx, vy, gx, gy]</i><br/>start position, start velocity, final goal"]:::input
        I2["<b>waypoints</b><br/><i>list with one list per pedestrian<br/>of [x, y] points, in passing order</i><br/>intermediate stops before the final goal"]:::input
        I3["<b>obs</b><br/><i>list of wall lines,<br/>each [x1, x2, y1, y2]</i><br/>walls and obstacles"]:::input
        I4["<b>start_times</b><br/><i>list of numbers, one per pedestrian<br/>(simulation time units)</i><br/>when each pedestrian starts moving"]:::input
        I5["<b>groups</b><br/><i>list of lists of pedestrian indices</i><br/>who walks together"]:::input
        I6["<b>attraction_pairs</b><br/><i>list of [pedestrian, pedestrian,<br/>strength of friendship]</i><br/>acquaintances who are drawn together"]:::input
    end

    subgraph CF["Settings: example.toml, read once at the start"]
        direction LR
        C1["<b>[scene]</b><br/><i>numbers and one on/off switch</i><br/>agent_radius, step_width (time per step),<br/>max_speed_multiplier (speed cap as a multiple<br/>of start speed), enable_group"]:::cfg
        C2["<b>[desired_force] [social_force]<br/>[obstacle_force]</b><br/><i>numbers per force</i><br/>factor (weight of the force) plus its shape:<br/>relaxation_time, goal_threshold,<br/>lambda_importance, gamma, n, n_prime,<br/>sigma, threshold, fov_phi, out_of_view_factor"]:::cfg
        C3["<b>[group_coherence_force_alt]<br/>[group_repulsive_force]<br/>[group_gaze_force_alt]<br/>[friend_attraction_force]</b><br/><i>numbers per force</i><br/>factor, threshold, sigma, fov_phi,<br/>out_of_view_factor"]:::cfg
    end

    subgraph LOOP["Repeated for every time step"]
        direction TB
        W["<b>Choose each pedestrian's current goal</b><br/>next waypoint, then the final goal;<br/>a pedestrian waits until its start time"]:::step
        subgraph FS["Forces on every pedestrian, summed"]
            direction LR
            F1["DesiredForce<br/>pull towards the goal"]:::step
            F2["SocialForce<br/>avoid other pedestrians"]:::step
            F3["ObstacleForce<br/>keep away from walls"]:::step
            F4["FriendAttractionForce<br/>drawn to acquaintances"]:::step
            F5["Group forces (when enable_group is on):<br/>coherence, repulsion, gaze"]:::step
        end
        U["<b>Update positions and velocities</b><br/>and record the arrival step"]:::step
        W --> FS --> U
    end

    O["<b>agent_trajectories.json</b><br/><i>step_width and a list of agents:</i><br/>id, arrival_step (-1 if never arrived),<br/>xy per frame"]:::out

    IN --> LOOP
    CF --> LOOP
    LOOP --> O
    style IN fill:#fffaf0,stroke:#b8860b
    style CF fill:#fffaf0,stroke:#c77d1a
    style LOOP fill:#f7f7f7,stroke:#777
    style FS fill:#ffffff,stroke:#4c78a8
```

**Key**

- 🟨 a scene input, with its type in italics
- 🟧 a settings block from `example.toml`, with its type in italics
- 🟦 what the simulator does
- 🟩 what comes out
- a large titled box groups the boxes inside it; the one titled "Repeated for every time step" runs once per step

## Quick start (Windows)

The Python example runs on its own. Python 3.12 and PowerShell are recommended. Stages 01 and 03 also need Rhino 8 with Grasshopper. If the definition uses Rhino document references, open the original model or point it at your own geometry.

Run from the repository root, using the project's own copy of PySocialForce.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".\02-python-social-force-simulation[plot]" pillow
.\.venv\Scripts\python.exe .\02-python-social-force-simulation\examples\example.py
```

The example runs the scene built into the file for 600 steps and updates `02-python-social-force-simulation/examples/agent_trajectories.json` and `02-python-social-force-simulation/images/example.gif`. The repository ships a finished sample of both, so you can look at the trajectories and the animation straight away.

### Using your own Rhino scene

1. Prepare simplified plan geometry in Rhino and open [获取数据.gh](01-path-planning-and-data-preprocessing/获取数据.gh). In group 01, build the grid, snap the starts and exits to it, find the shortest path, optimize the path and prepare the arrays for export.
2. Paste the group 01 output into `initial_state`, `waypoints` and `obs` in `example.py`. Each row of the initial state is `[px, py, vx, vy, gx, gy]`. Waypoints are XY pairs per pedestrian, in the order they are passed. Each wall line is a row `[x1, x2, y1, y2]`. Optionally set `start_times`, `groups` and `attraction_pairs`, and change the simulation parameters in `example.toml`. Use the same length and time units for positions, velocities, obstacle lines and parameters.
3. Run `example.py`. The simulator updates the goals step by step, sums the forces, updates positions and velocities and records arrival steps. The exported object has `step_width` and `agents`. Each agent has an `id`, an `arrival_step` and a per-frame `xy` list. For agents that arrive, the points stop at the arrival frame; for agents that do not, `arrival_step` is `-1`.
4. In group 03 of the same Grasshopper definition, point the `File Path` of the trajectory reader at the `agent_trajectories.json` from step 3. Then work through 03.1 import, 03.2 playback, 03.3 path reconstruction and optimization, and 03.4 path analysis. If the canvas does not refresh after the file changes, recompute the definition.
5. [points.json](03-simulation-playback-and-spatial-analysis/points.json) is one export used for the path-length analysis: an ordered list of XY points. The original polyline length is the sum of Euclidean distances between consecutive points, in the units of the exported coordinates. Measuring on the original points avoids the effect that rebuilt curves have on length.

### Alternative entry point

`01-path-planning-and-data-preprocessing/rout_plan/` keeps a second route: a scene exported as JSON, and a Python script that chooses exits automatically. After installing the stage 02 dependencies, run it from the repository root:

```powershell
.\.venv\Scripts\python.exe .\01-path-planning-and-data-preprocessing\rout_plan\rout_plan.py .\01-path-planning-and-data-preprocessing\rout_plan\scene_demo.json
```

`data_collection.py` can be placed in a Grasshopper Python 3 Script component. Connect a closed boundary to `Boundary` and lists of geometry to `Holes`, `Walls`, `Exits` and `Starts`, set an absolute JSON path in `FilePath`, and trigger the export with `Write`. This alternative command reports exit assignment and departure results. The per-frame trajectories of the main pipeline are written by `examples/example.py`.

## The folders

Each numbered folder is one stage of the pipeline. Code and data live side by side inside a stage, and the stages exchange only files.

| Folder | Holds | Scripts that make or run it |
| --- | --- | --- |
| [`01-path-planning-and-data-preprocessing`](01-path-planning-and-data-preprocessing/) | the Grasshopper definition `获取数据.gh` (groups 01 and 03 share this one file) and the alternative planner in `rout_plan/` with a demo scene and a sample trajectory file | `rout_plan/data_collection.py` exports a scene from Rhino; `rout_plan/rout_plan.py` picks exits, simplifies the path and runs the simulation |
| [`02-python-social-force-simulation`](02-python-social-force-simulation/) | the modified PySocialForce 1.1.2 package (`pysocialforce/`), the example and its config (`examples/`), tests, animations (`images/`), the upstream paper material and MIT licence, and upstream CI files (`upstream-config/`) | `examples/example.py` runs the simulation and writes the trajectories and the GIF |
| [`03-simulation-playback-and-spatial-analysis`](03-simulation-playback-and-spatial-analysis/) | `points.json`, the ordered XY points used for path-length analysis | none: read by the Grasshopper definition |
| [`docs`](docs/) | [`provenance.md`](docs/provenance.md): the full file tree, marking each file as authored here, inherited from PySocialForce, or inherited and modified | none: written by hand |
| [`CHANGELOG.md`](CHANGELOG.md) | what was done when the repository was archived, and the development history kept from before | none: written by hand |

## Provenance

The simulation core is a modified copy of [PySocialForce](https://github.com/yuxiang-gao/PySocialForce) (Yuxiang Gao, MIT licence, version 1.1.2), kept in `02-python-social-force-simulation/`. Its licence text, package configuration, tests, paper material and upstream CI files are carried along unchanged in place. The licence is [`02-python-social-force-simulation/LICENSE`](02-python-social-force-simulation/LICENSE).

What was added or changed on top of it for this project is described in [`CHANGELOG.md`](CHANGELOG.md): scene configuration and staggered start times, waypoint-by-waypoint goals, acquaintance attraction, field-of-view decay and wall occlusion, trajectory export and the GIF animation. The default force set is assembled by `Simulator.make_forces()`; the older `PedRepulsiveForce` and `SpaceRepulsiveForce` classes are kept but are not part of it.

The Grasshopper definition `获取数据.gh`, the alternative planner in `01-path-planning-and-data-preprocessing/rout_plan/`, and the sample data were created for this project. The Python example and its configuration were adapted from the upstream examples to run the project scene.

The full file tree, with every file marked as authored here, inherited unchanged, or inherited and modified, is in [`docs/provenance.md`](docs/provenance.md).

The repository was archived from a file snapshot of the original project folder, so the original commit history and the exact dates of individual changes cannot be verified (see [`CHANGELOG.md`](CHANGELOG.md)).

## Code Attribution

The table identifies the source of the Python features. The source comments use **Upstream (PySocialForce)**, **Adapted from PySocialForce** and **Added in this project** at the relevant implementations.

| Source | Feature | Code |
| --- | --- | --- |
| Upstream | PySocialForce provides the goal-directed and obstacle repulsion forces. | [`forces.py`](02-python-social-force-simulation/pysocialforce/forces.py) |
| Adapted from upstream | The pedestrian repulsion calculation now uses field-of-view weights and suppresses interactions when a wall blocks the sightline. | [`forces.py`](02-python-social-force-simulation/pysocialforce/forces.py), [`fieldofview.py`](02-python-social-force-simulation/pysocialforce/fieldofview.py) |
| Adapted from upstream | PySocialForce provides the group cohesion, group repulsion and group gaze terms. The project filters out departed pedestrians before calculating these interactions. | [`forces.py`](02-python-social-force-simulation/pysocialforce/forces.py), [`simulator.py`](02-python-social-force-simulation/pysocialforce/simulator.py) |
| Added in this project | `FriendAttractionForce` models attraction between specified acquaintances. The force depends on familiarity, distance and field of view, and is suppressed by walls. | [`forces.py`](02-python-social-force-simulation/pysocialforce/forces.py) |
| Added in this project | Wall intersection checks use the original line segments to detect blocked sightlines for pedestrian repulsion and acquaintance attraction. | [`scene.py`](02-python-social-force-simulation/pysocialforce/scene.py) |
| Added in this project | Pedestrians can depart at different times, follow the waypoints supplied by Grasshopper and leave the simulation after reaching their final goal. | [`simulator.py`](02-python-social-force-simulation/pysocialforce/simulator.py) |
| Added in this project | The simulation example exports the time step, pedestrian IDs, arrival steps and per-frame XY coordinates for playback in Grasshopper. | [`example.py`](02-python-social-force-simulation/examples/example.py) |
| Adapted from upstream | The Python animation uses the recorded presence of each pedestrian to hide them after arrival. | [`plot.py`](02-python-social-force-simulation/pysocialforce/utils/plot.py) |

The model is based on the social force framework of [Helbing and Molnár (1995)](https://doi.org/10.1103/PhysRevE.51.4282). The group terms draw on the group walking model of [Moussaïd et al. (2010)](https://doi.org/10.1371/journal.pone.0010047). The repository retains the [PySocialForce MIT licence and copyright notice](02-python-social-force-simulation/LICENSE).
