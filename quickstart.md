# Quick start

Extract the whole repository and keep the three numbered folders together. The project root is the folder containing `environment.yml`.

- **Replay the included sample** in Rhino 8 and Grasshopper by going straight to [step 3](#3-open-the-results-in-grasshopper).
- **Run a new simulation** with Python 3.12 by following steps 1 and 2. You can view the GIF without opening Rhino.

## 1. Set up Python

Open a terminal in the project root. On Windows, use the Miniconda Prompt or follow the [venv instructions](#windows-setup-with-python-and-venv) below.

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
- Python also writes [example.gif](02-python-social-force-simulation/images/example.gif). The GIF bundled with the repository shows an earlier scene. Use the JSON for the residential example.

## 3. Open the results in Grasshopper

1. Open [Residential.3dm](01-path-planning-and-data-preprocessing/Residential.3dm) in Rhino 8 first. The Grasshopper definition references curves in this model.
2. In the same Rhino window, run `Grasshopper` and open [获取数据.gh](01-path-planning-and-data-preprocessing/获取数据.gh) from the same folder.
3. Find **3.1 Trajectory JSON Import**. Its Python component reads [agent_trajectories.json](02-python-social-force-simulation/examples/agent_trajectories.json). The sample produces 20 branches at the `points` output, one per pedestrian.
4. Find **3.2 Simulation Playback**. Right-click the **20 ms Trigger** and select **Enabled** to start playback. This Trigger is disabled when you first open the saved definition. Disable it again to pause.
5. Use **3.3** to reconstruct paths and **3.4** to compare their lengths.

### Load a new run and replay it

1. Pause the **20 ms Trigger** in **3.2**. Run `example.py` and wait for Python to finish writing the trajectory JSON.
2. Leave the **5,000 ms Trigger** in **3.1** enabled to reread the file every five seconds. To refresh immediately, choose **Solution → Recompute** (`F5`) in Grasshopper. You can also disable this Trigger and refresh manually.
3. To start from the beginning, clear the **Data Recorder** (`Rec`) in **3.2** using its **×** button. Reloading the file alone does not reset the counter.
4. Enable the **20 ms Trigger** again to play the new trajectories.

The playback interval controls how often Grasshopper requests a frame. The sample stores **0.1 seconds of simulated time** per step. Changing the Trigger interval changes playback speed only.

### File locations and refresh

Grasshopper finds the project root by going up one level from the folder containing the saved `.gh` file. It reads the trajectory file in `02-python-social-force-simulation/examples/`. The path analysis component writes the selected path’s XY coordinates to [points.json](03-simulation-playback-and-spatial-analysis/points.json), replacing the previous export each time it runs.

If the view still shows the previous run, check that `获取数据.gh` and `example.py` belong to the same copy of the project. To check the data independently of playback, select the Python component in **3.1** and choose **Solution → Preview Selected On**. This displays the recorded points for every frame. Choose **Preview Selected Off** to hide them again.

For a different floor plan, follow [Using your own Rhino scene](README.md#using-your-own-rhino-scene).

## Windows setup with Python and venv

If you already have Python 3.12 with the Windows Python Launcher, you can run the example from PowerShell with a local virtual environment.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --editable "./02-python-social-force-simulation[plot]" pillow
.\.venv\Scripts\python.exe 02-python-social-force-simulation/examples/example.py
```
