# Provenance

Where every file in this repository came from. The simulation core is PySocialForce by Yuxiang Gao (MIT licence, version 1.1.2, <https://github.com/yuxiang-gao/PySocialForce>). Everything else was written for this project.

The upstream status of each file was checked by comparing it with the upstream repository (ignoring line endings). "Modified" means the file started as the upstream file and was changed; the size of the change is the line count from `git diff --numstat` (added / removed).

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
├── README.md                                           Authored (rewritten in English for v2, with Claude)
├── docs/
│   └── provenance.md                                   Authored (this file, written with Claude)
├── 01-path-planning-and-data-preprocessing/
│   ├── 获取数据.gh                                      Authored (Grasshopper definition; groups 01 and 03)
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
│   │   ├── example.py                                  Inherited, modified (upstream example; scene arrays, waypoints,
│   │   │                                               start times, friend pairs, trajectory JSON export and
│   │   │                                               GIF path are this project's)
│   │   ├── example.toml                                Inherited, modified (upstream example config, retuned and with
│   │   │                                               [friend_attraction_force] and field-of-view settings added)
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
│   │   ├── fieldofview.py                              Inherited, modified (2 lines added, 2 removed)
│   │   ├── forces.py                                   Inherited, modified (146 added, 96 removed: adds
│   │   │                                               FriendAttractionForce and the alternative group forces,
│   │   │                                               uses field of view and wall occlusion, handles pedestrians
│   │   │                                               not yet started or already arrived)
│   │   ├── potentials.py                               Inherited
│   │   ├── scene.py                                    Inherited, modified (60 added, 5 removed: wall-occlusion
│   │   │                                               line-of-sight checks and pedestrian presence masks)
│   │   ├── simulator.py                                Inherited, modified (117 added, 4 removed: start times,
│   │   │                                               waypoint routes, arrival steps, friend attraction, default
│   │   │                                               force set)
│   │   └── utils/
│   │       ├── __init__.py                             Inherited
│   │       ├── config.py                               Inherited
│   │       ├── logging.py                              Inherited
│   │       ├── plot.py                                 Inherited, modified (25 added, 40 removed: Pillow GIF writer,
│   │       │                                           drawing only pedestrians that are present)
│   │       └── stateutils.py                           Inherited
│   ├── tests/
│   │   ├── test_fieldofview.py                         Inherited
│   │   ├── test_forces.py                              Inherited
│   │   ├── test_pedped_interaction.py                  Inherited
│   │   ├── test_pedpedspace_interaction.py             Inherited
│   │   ├── test_scenarios_groups.py                    Inherited
│   │   ├── test_scenarios_pedped.py                    Inherited
│   │   └── test_scenarios_pedpedspace.py               Inherited
│   └── upstream-config/
│       ├── .travis.yml                                 Moved (upstream's .travis.yml)
│       └── python-publish.yml                          Moved (upstream's .github/workflows/python-publish.yml)
└── 03-simulation-playback-and-spatial-analysis/
    └── points.json                                     Authored (XY points exported from Grasshopper for the path-length analysis)
```

## Notes

- **Tests were not updated.** The inherited tests are the upstream tests. Several modified files (`forces.py`, `scene.py`, `simulator.py`) have changed behaviour since, so these tests have not been confirmed to pass against the modified code.
- **Unused inherited code.** `PedRepulsiveForce`, `SpaceRepulsiveForce` and `GoalAttractiveForce` in `forces.py` are inherited and are not in the default force set built by `Simulator.make_forces()`.
- **Licence.** The MIT licence in `02-python-social-force-simulation/LICENSE` covers the inherited PySocialForce code and must be kept with it. No licence has been set for the rest of the repository.
- **How this was checked.** Inherited, modified and new status comes from a file-by-file comparison with upstream commit `8c81cd1` (release 1.1.2). The original development history was lost when the project was archived from a file snapshot (see [`../CHANGELOG.md`](../CHANGELOG.md)), so "Authored" for the Grasshopper file, the `rout_plan/` scripts and the sample data rests on the changelog and on those files having no upstream counterpart, not on commit history. Please correct any entry that is wrong.
