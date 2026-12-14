# Quick start

## 1. Set up Python

Open a terminal with Conda available. On Windows, you can use the Miniconda Prompt. Start in the repository root, the folder containing [environment.yml](environment.yml).

```sh
conda env create --file environment.yml
conda activate pedestrian-sfm
```

Conda sets up Python 3.12 and uses pip to install this repository's modified PySocialForce package and its dependencies. The editable install picks up local edits to the package.

## 2. Run the example

From the repository root, with the environment active, run the built-in scene.

```sh
python 02-python-social-force-simulation/examples/example.py
```

The example runs for 600 steps and overwrites these sample outputs.

- [agent_trajectories.json](02-python-social-force-simulation/examples/agent_trajectories.json) contains each pedestrian's XY positions by frame and arrival step.
- [example.gif](02-python-social-force-simulation/images/example.gif) shows the simulation.

## 3. Open the results in Grasshopper

In Rhino 8, open Grasshopper and load [获取数据.gh](01-path-planning-and-data-preprocessing/获取数据.gh). In the Stage 03 group, set the trajectory input's file path to the JSON generated in step 2, then recompute the definition to replay and analyze the paths. Stage 01 in the same definition prepares inputs for your own scene. See the [repository README](README.md) for that workflow.

## Windows setup with Python and venv

If you already have Python 3.12 with the Windows Python Launcher, you can run the example from PowerShell with a local virtual environment.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --editable "./02-python-social-force-simulation[plot]" pillow
.\.venv\Scripts\python.exe 02-python-social-force-simulation/examples/example.py
```
