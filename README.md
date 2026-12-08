# Pedestrian Social Force Simulation Pipeline

本项目用 Rhino／Grasshopper 规划室内行人路线，以修改版 PySocialForce 模拟行人在墙体、障碍物和其他行人的影响下如何沿航点移动，再把逐帧轨迹送回 Grasshopper 回放和分析路径。

| 阶段 | 目录 | 入口与数据 |
| --- | --- | --- |
| 01 · 路径规划与数据预处理 | [01-path-planning-and-data-preprocessing](01-path-planning-and-data-preprocessing/) | `获取数据.gh` 中的 01 组。输入出口、行人起点和初速度、障碍线。输出初始状态、航点与墙线数组。 |
| 02 · Python 社会力仿真 | [02-python-social-force-simulation](02-python-social-force-simulation/) | `examples/example.py` 读取代码里的场景数组与 `example.toml`，运行本地 `pysocialforce`，导出 `examples/agent_trajectories.json`。 |
| 03 · 仿真回放与空间分析 | [03-simulation-playback-and-spatial-analysis](03-simulation-playback-and-spatial-analysis/) | 打开同一 `获取数据.gh` 的 03 组。读取逐帧轨迹、回放并重建模拟路线，分析路径长度。该目录保存路径分析所用的 `points.json`。 |

```mermaid
flowchart LR
    A["01.1 Walkable grid"] --> B["01.2 Snap endpoints"]
    B --> C["01.3 Shortest path"]
    C --> D["01.4 Planned path optimization"]
    D --> E["01.5 Format and export arrays"]
    E --> F["02 Python social force simulation"]
    F --> G["03.1 Import trajectory JSON"]
    G --> H["03.2 Playback"]
    G --> I["03.3 Reconstruct and optimize paths"]
    I --> J["03.4 Path analysis"]
```

## Windows 快速开始

Python 示例可单独运行。建议使用 Python 3.12 和 PowerShell。要运行阶段 01 和 03，还需要 Rhino 8 with Grasshopper；如定义中使用了 Rhino 文档引用，请打开原模型或重新指定几何。

从仓库根目录执行，使用项目自己的 PySocialForce 版本。

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -e ".\02-python-social-force-simulation[plot]" pillow
.\.venv\Scripts\python.exe .\02-python-social-force-simulation\examples\example.py
```

示例用文件内置场景运行 600 步，更新 `02-python-social-force-simulation/examples/agent_trajectories.json` 和 `02-python-social-force-simulation/images/example.gif`。仓库自带这两个文件的已有样例，便于直接查看轨迹和动画。

### 使用自己的 Rhino 场景

1. 在 Rhino 中准备简化的平面几何，打开 [获取数据.gh](01-path-planning-and-data-preprocessing/获取数据.gh)。在 01 组依次生成网格、将起点和出口吸附到网格、寻找最短路、优化路径并准备导出数组。
2. 把 01 组输出填入 `example.py` 的 `initial_state`、`waypoints` 和 `obs`。初始状态每行使用 `[px, py, vx, vy, gx, gy]`，航点为每人按通过顺序排列的 XY 对，墙线每行使用 `[x1, x2, y1, y2]`。可按需要设置 `start_times`、`groups` 和 `attraction_pairs`，并在 `example.toml` 修改仿真参数。为位置、速度、障碍线和仿真参数使用一致的长度与时间单位。
3. 运行 `example.py`。仿真器逐步更新目标、合计作用力、更新位置与速度并记录到达步。导出的对象包含 `step_width` 和 `agents`。每个行人有 `id`、`arrival_step` 和逐帧 `xy`。到达者的点列保留到到达帧，未到达者的 `arrival_step` 为 `-1`。
4. 在同一个 Grasshopper 定义的 03 组，将读取轨迹的 `File Path` 指向步骤 3 的 `agent_trajectories.json`。依次查看 03.1 导入、03.2 回放、03.3 路径重建与优化及 03.4 路径分析。若文件更新后画布未刷新，可重新计算定义。
5. [points.json](03-simulation-playback-and-spatial-analysis/points.json) 是路径长度分析的一份导出，内容为按顺序排列的 XY 点。原折线长度是相邻点之间的欧氏距离之和，单位继承自导出坐标。用原点列测量可避开重建曲线对长度产生的影响。

### 备用入口

`01-path-planning-and-data-preprocessing/rout_plan/` 保留了另一套场地 JSON 导出和 Python 自动选出口方案。安装阶段 02 依赖后，可在仓库根目录运行：

```powershell
.\.venv\Scripts\python.exe .\01-path-planning-and-data-preprocessing\rout_plan\rout_plan.py .\01-path-planning-and-data-preprocessing\rout_plan\scene_demo.json
```

`data_collection.py` 可放进 Grasshopper 的 Python 3 Script 组件。为 `Boundary` 接闭合边界，为 `Holes`、`Walls`、`Exits` 和 `Starts` 接对应的几何列表，设置绝对 JSON 路径 `FilePath`，通过 `Write` 触发写出。这个备用命令报告出口分配和离场结果。主流程的逐帧轨迹由 `examples/example.py` 写出。

上游 Python 资料、测试与 MIT 许可证随阶段 02 保留。详见 [CHANGELOG.md](CHANGELOG.md) 和 [PySocialForce 许可证](02-python-social-force-simulation/LICENSE)。
