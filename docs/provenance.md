# Provenance

Where every file in this repository came from. The simulation core is PySocialForce by Yuxiang Gao (MIT licence, version 1.1.2, <https://github.com/yuxiang-gao/PySocialForce>). Everything else was written for this project.

The upstream status of each file was checked by comparing it with the upstream repository (ignoring line endings). "Modified" means the file started as the upstream file and was changed.

**Key**

| Mark | Meaning |
| --- | --- |
| **Authored** | written from scratch for this project by the repository author |
| **Inherited** | copied unchanged from PySocialForce |
| **Inherited, modified** | started as the PySocialForce file and was changed for this project |
| **Generated** | produced by running the code in this repository |
| **Moved** | an upstream file kept unchanged but moved to a different path |

## File tree

```text
pedestrian-social-force-pipeline/
├── .gitignore                                          Authored
├── CHANGELOG.md                                        Authored
├── environment.yml                                     Authored (Conda environment)
├── quickstart.md                                       Authored (setup and playback instructions)
├── README.md                                           Authored (rewritten in English for v2, with Claude)
├── docs/
│   └── provenance.md                                   Authored (this file, written with Claude)
├── 01-path-planning-and-data-preprocessing/
│   ├── Residential.3dm                                 Sample Rhino model referenced by the Grasshopper definition
│   ├── 获取数据.gh                                      Authored (Grasshopper definition for groups 01 and 03)
│   └── rout_plan/
│       ├── data_collection.py                          Authored
│       ├── rout_plan.py                                Authored (calls the modified pysocialforce)
│       ├── scene_demo.json                             Authored (sample scene)
│       └── agent_trajectories_example.json             Generated (sample simulation output)
├── 02-python-social-force-simulation/                  (PySocialForce 1.1.2, modified)
│   ├── .gitignore                                      Inherited
│   ├── .pylintrc                                       Inherited
│   ├── LICENSE                                         Inherited (MIT, Copyright (c) 2020 Yuxiang Gao)
│   ├── README.md                                       Inherited (upstream README, unchanged)
│   ├── paper.md                                        Inherited
│   ├── paper.bib                                       Inherited
│   ├── requirements.txt                                Inherited
│   ├── setup.py                                        Inherited
│   ├── examples/
│   │   ├── example.py                                  Inherited, modified (see table below)
│   │   ├── example.toml                                Inherited, modified (see table below)
│   │   └── agent_trajectories.json                     Generated (output of example.py)
│   ├── images/
│   │   ├── example.gif                                 Generated (output of example.py)
│   │   ├── 0.1.gif, 01.gif, 2.gif, 3.gif,
│   │   │   4.gif, 5.gif, 6.gif                         Generated (animations from earlier runs)
│   │   └── 全面迷哦你.gif, 无遮挡.gif                     Generated (animations from earlier runs)
│   ├── pysocialforce/
│   │   ├── __init__.py                                 Inherited
│   │   ├── config/
│   │   │   └── default.toml                            Inherited
│   │   ├── fieldofview.py                              Inherited, modified (see table below)
│   │   ├── forces.py                                   Inherited, modified (see table below)
│   │   ├── potentials.py                               Inherited
│   │   ├── scene.py                                    Inherited, modified (see table below)
│   │   ├── simulator.py                                Inherited, modified (see table below)
│   │   └── utils/
│   │       ├── __init__.py                             Inherited
│   │       ├── config.py                               Inherited
│   │       ├── logging.py                              Inherited
│   │       ├── plot.py                                 Inherited, modified (see table below)
│   │       └── stateutils.py                           Inherited
│   ├── tests/
│   │   ├── test_evacuation.py                          Authored (project regression tests)
│   │   ├── test_fieldofview.py                         Inherited
│   │   ├── test_forces.py                              Inherited, modified (see table below)
│   │   ├── test_pedped_interaction.py                  Inherited
│   │   ├── test_pedpedspace_interaction.py             Inherited
│   │   ├── test_scenarios_groups.py                    Inherited
│   │   ├── test_scenarios_pedped.py                    Inherited
│   │   └── test_scenarios_pedpedspace.py               Inherited
│   └── upstream-config/
│       ├── .travis.yml                                 Moved (upstream's .travis.yml)
│       └── python-publish.yml                          Moved (upstream's .github/workflows/python-publish.yml)
└── 03-simulation-playback-and-spatial-analysis/
    └── points.json                                     Generated (XY points exported by Grasshopper for path analysis)
```

## Modified scripts

Every script that started as a PySocialForce file and was changed here. Paths are inside `02-python-social-force-simulation/`. "Inherited from" is the same path in the upstream repository at release 1.1.2.

| File | Inherited from | What was changed here |
| --- | --- | --- |
| `pysocialforce/simulator.py` | `pysocialforce/simulator.py` | Added the scene inputs `start_times`, `waypoints` and `attraction_pairs`. A pedestrian waits (zero velocity) until its start time, then moves through its waypoints in order and finally to its goal from `initial_state`. Added `present_mask`, `arrival_steps`, `_mark_arrivals()`, `advance_waypoints()` and `get_presence_history()`, so a pedestrian who has reached the final goal is recorded with an arrival step and removed from later force calculations. `make_forces()` now builds the default force set with `FriendAttractionForce` added and the older `PedRepulsiveForce` and `SpaceRepulsiveForce` omitted from the default set. `step()` now advances waypoints, handles arrivals and passes an active mask to the pedestrian update. In v3 the final-goal arrival distance is 0.35. |
| `pysocialforce/forces.py` | `pysocialforce/forces.py` | Added `FriendAttractionForce`: a pull between acquaintance pairs that falls off with distance and with the field of view, and is cancelled when a wall blocks the line of sight. `SocialForce` now skips absent pedestrians, weights each pairwise force by the field of view (`FieldOfView`, with `fov_phi` and `out_of_view_factor`) and sets it to zero when a wall blocks the line of sight. The group forces (coherence, repulsion, gaze) now loop over `interaction_groups()`, which leaves out pedestrians who are no longer present and groups left with fewer than two members. |
| `pysocialforce/scene.py` | `pysocialforce/scene.py` | `EnvState` keeps the exact wall segments and gains `is_line_blocked()` and `line_of_sight_mask()` for line-of-sight tests against walls. `PedState` gains a goal tolerance (0.2), takes an `active_mask` in `step()` so inactive pedestrians do not move, stops a pedestrian by distance to goal instead of a fixed 0.5, and computes the speed cap without dividing by zero. |
| `pysocialforce/fieldofview.py` | `pysocialforce/fieldofview.py` | Bug fix: `phi` and `out_of_view_factor` fall back to their defaults only when they are `None`, so an explicit value of `0` is no longer replaced by the default. |
| `pysocialforce/utils/plot.py` | `pysocialforce/utils/plot.py` | The animation draws only the pedestrians who are present in each frame, and trails and group outlines stop when a pedestrian leaves. Added a check that `agent_colors` matches the number of pedestrians, and fixed the plot axes to x 0 to 15 and y 0 to 21 so every frame has the same view. Removed the upstream code that built the pedestrian and group shapes from every pedestrian each frame. |
| `examples/example.py` | `examples/example.py` | Replaced the 3-pedestrian demo with this project's scene: 20 pedestrians in `initial_state`, their `waypoints`, the wall lines `obs`, and empty `groups` and `attraction_pairs`, with zero departure times. Runs 600 steps, writes `agent_trajectories.json` (step width, then per pedestrian the id, arrival step and xy per frame), and writes the GIF through the Pillow writer to a path relative to the script. |
| `examples/example.toml` | `examples/example.toml` | Retuned values: `agent_radius` 0.35 to 0.23, added `step_width` 0.1, `[desired_force]` factor 1.0 to 2.0, `[social_force]` factor 5.1 to 6, `[obstacle_force]` factor 10.0 to 2.0, `sigma` 0.2 to 0.1 and `threshold` 3.0 to 0.05. Added `fov_phi` and `out_of_view_factor` to `[social_force]`, a new `[friend_attraction_force]` block, and renamed the alternative group coherence and gaze blocks to match the force class names (factor 22); group repulsion threshold is 0.3. |
| `tests/test_forces.py` | `tests/test_forces.py` | Set `out_of_view_factor` to 1.0 only in `test_social_force` to preserve the original expected values and scene. |

## Notes

- **Project tests.** `tests/test_evacuation.py` adds 11 cases for acquaintance attraction, field of view, wall occlusion, departure times, waypoint changes and removal at exits. See [Run the Python tests](../README.md#run-the-python-tests).
- **Unused inherited code.** `PedRepulsiveForce`, `SpaceRepulsiveForce` and `GoalAttractiveForce` in `forces.py` are inherited and are not in the default force set built by `Simulator.make_forces()`.
- **Licence.** The MIT licence in `02-python-social-force-simulation/LICENSE` covers the inherited PySocialForce code and must be kept with it. No licence has been set for the rest of the repository.
- **How this was checked.** Inherited, modified and new status comes from a file-by-file comparison with upstream commit `8c81cd1` (release 1.1.2). The original development history was lost when the project was archived from a file snapshot (see [`../CHANGELOG.md`](../CHANGELOG.md)), so "Authored" for the Grasshopper file, the `rout_plan/` scripts and the sample data rests on the changelog and on those files having no upstream counterpart, not on commit history. Please correct any entry that is wrong.
