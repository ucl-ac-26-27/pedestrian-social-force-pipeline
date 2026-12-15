import json
from pathlib import Path
import numpy as np
import pysocialforce as psf


if __name__ == "__main__":
    # initial states, each entry is the position, velocity and goal of a pedestrian in the form of (px, py, vx, vy, gx, gy)
    initial_state = np.array([[1.8, 7.32, -0.02, 0.61, 2.78, 15.26], [11.56, 5.35, -0.59, -0.15, 6.53, 3.86],
                              [11.02, 14.44, -0.43, -0.43, 2.78, 15.26], [4.13, 14.55, -0.56, 0.25, 2.78, 15.26],
                              [7.58, 9.85, -0.11, -0.6, 6.53, 3.86], [6.06, 4.65, 0.31, -0.52, 6.53, 3.86],
                              [4.23, 10.11, 0.56, -0.25, 6.53, 3.86], [2.21, 3.59, 0.54, 0.29, 6.53, 3.86],
                              [10.81, 10.85, -0.32, -0.52, 6.53, 3.86], [4.8, 1.53, 0.12, 0.6, 6.53, 3.86],
                              [1.49, 12.58, 0.26, 0.55, 2.78, 15.26], [8.15, 6.96, -0.28, -0.54, 6.53, 3.86],
                              [7.99, 12.67, -0.59, 0.14, 2.78, 15.26], [5.29, 12.52, -0.41, 0.45, 2.78, 15.26],
                              [5.89, 7.37, 0.11, -0.6, 6.53, 3.86], [11.25, 8.23, -0.45, -0.41, 6.53, 3.86],
                              [9.2, 4.75, -0.59, -0.15, 6.53, 3.86], [2.29, 1.38, 0.4, 0.46, 6.53, 3.86],
                              [1.34, 9.7, 0.15, 0.59, 2.78, 15.26], [4.2, 5.37, 0.61, 0.07, 6.53, 3.86]])

    # social groups informoation is represented as lists of indices of the state array
    groups = []
    attraction_pairs = [] #悉度参数（谁和谁是朋友no more than 2）
    # [agent, agent, how best of the friends]
    # 每个人的出发时间（模拟时间单位）；分别对应 initial_state 中的行人顺序
    start_times = [0,0] #time to start
    # 每个人依次经过的中间点；最后会自动前往 initial_state 中的最终目标
    waypoints = [[[1.66, 11.43]], [[6.89, 4.14], [6.6, 4.01]], [[9.72, 13.16], [5.45, 13.29]], [[2.85, 15.12]], [], [],
                 [[6.02, 9.31]], [[5.88, 5.57]], [], [[5.58, 5.52], [6.1, 5.33]], [], [], [[4.87, 13.4]], [], [],
                 [[6.6, 4.01]], [[6.89, 4.14], [6.6, 4.01]], [[5.88, 5.57]], [], [[5.88, 5.57]]]

    # list of linear obstacles given in the form of (x_min, x_max, y_min, y_max)

    obs = [[4.58, 4.42, 7.74, 7.25], [4.42, 4.24, 7.25, 7.25], [4.24, 4.07, 7.25, 7.74], [4.58, 4.58, 7.74, 8.03],
           [4.58, 4.07, 8.03, 8.03], [4.07, 4.07, 8.03, 7.74], [5.79, 5.79, 10.42, 11.23], [5.79, 5.79, 6.13, 9.15],
           [2.35, 4.94, 8.95, 8.95], [2.7, 4.71, 6.29, 6.29], [2.35, 2.35, 8.25, 8.95], [4.94, 4.94, 8.95, 9.15],
           [4.94, 5.79, 9.15, 9.15], [5.76, 9.87, 13.51, 13.51], [9.87, 9.87, 13.51, 14.94], [3.8, 11.88, 14.94, 14.94],
           [11.88, 6.98, 4.05, 4.05], [11.88, 11.88, 14.94, 4.05], [5.79, 5.79, 1.0, 5.22], [1.0, 1.0, 1.0, 14.94],
           [5.79, 1.0, 1.0, 1.0], [1.0, 1.26, 8.25, 8.25], [1.0, 1.17, 6.29, 6.29], [1.0, 2.87, 7.01, 7.01],
           [1.0, 1.97, 14.94, 14.94], [2.07, 2.07, 11.23, 10.54], [2.07, 5.79, 10.54, 10.54], [5.79, 2.0, 11.23, 11.23],
           [2.17, 5.79, 8.25, 8.25], [4.82, 5.79, 7.51, 7.51], [5.63, 5.79, 6.29, 6.29], [2.44, 2.44, 7.01, 8.25],
           [3.63, 3.63, 6.29, 8.25], [4.82, 4.82, 8.25, 7.51], [2.87, 3.63, 7.92, 7.92], [2.87, 2.87, 6.29, 7.92],
           [6.06, 5.79, 4.05, 4.05], [5.76, 5.76, 13.51, 14.94]]
    # initiate the simulator,
    s = psf.Simulator(
        initial_state,
        groups=groups,
        obstacles=obs,
        attraction_pairs=attraction_pairs,
        start_times=start_times,
        waypoints=waypoints,
        config_file=Path(__file__).resolve().parent.joinpath("example.toml"),
    )
    # Run the simulation for 600 steps.
    s.step(600)

    # Added in this project: export each pedestrian's trajectory through arrival for Grasshopper.
    states, _ = s.get_states()
    data = {"step_width": float(s.peds.step_width), "agents": []}

    for agent_id, step in enumerate(s.arrival_steps):
        arrival_step = int(step)
        end = arrival_step + 1 if arrival_step >= 0 else len(states)

        data["agents"].append({
            "id": agent_id,
            "arrival_step": arrival_step,
            "xy": states[:end, agent_id, :2].tolist(),
        })

    output_path = Path(__file__).resolve().parent / "agent_trajectories.json"
    output_path.write_text(json.dumps(data, allow_nan=False), encoding="utf-8")

    animation_path = Path(__file__).resolve().parents[1] / "images" / "example"
    with psf.plot.SceneVisualizer(s, str(animation_path), writer="pillow") as sv:
        sv.animate()
