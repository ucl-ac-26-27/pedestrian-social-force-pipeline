# 变更日志

## 2026-12-15 · v6

- Added `Residential.3dm` alongside `获取数据.gh`. All 99 curve references used by the three direct geometry inputs match objects in the model.
- Updated the Python example and trajectory JSON for a residential plan with 20 pedestrians and three exits. A 600-step rerun reproduced the saved trajectories and arrival steps for all 20 pedestrians.
- Made the Grasshopper trajectory import and `points.json` export relative to the saved definition. Updated the path analysis sample.
- Added a 5,000 ms Trigger for reloading trajectories in 3.1. The separate 20 ms playback Trigger in 3.2 is saved disabled.
- Preserved the upstream social force reference values by disabling field-of-view attenuation only in that baseline test. Added 11 regression cases covering attraction, visibility, walls, departure times, waypoints and exits. All 29 Python tests passed.
- Updated the setup guide, file inventory and playback instructions.

## 2026-12-15 · v5

- Added a Code Attribution section to the README identifying upstream PySocialForce code, project adaptations and new features.
- Annotated six Python files covering simulation steps, forces, field of view, scene updates, trajectory export and animation. The annotations left simulation behaviour unchanged.

## 2026-12-15 · v4

- Updated the shared Grasshopper definition for stages 01 and 03 with the latest canvas annotations.
- Refreshed the stage 03 path-analysis export (`points.json`) with the latest ordered XY points.


## 2026-12-15 · v3

- **Stage 01 and Stage 03 (Grasshopper):** synchronized the updated shared definition (`获取数据.gh`) from the working project, including the latest path-planning and spatial-analysis canvas. Updated the exported ordered XY point list in `points.json`. Grasshopper behavior requires verification in Rhino.
- **Stage 02 (Python):** replaced the example scene with the latest 20-pedestrian, two-goal scenario, including its initial states, waypoints and obstacle lines. Refreshed the example trajectory JSON and GIF.
- Changed the final-goal arrival distance to 0.35, retaining the existing 0.2 waypoint and movement tolerances.
- Retuned the example configuration: social force factor 6, obstacle force factor 2.0, group repulsion threshold 0.3, and the active alternative group coherence/gaze force factors to 22.
- Kept the portable, script-relative GIF output and repository-relative alternate route-planner entry point from the archived project.
- Removed an unused configuration import and obsolete commented-out code from the example, simulator, scene and configuration modules. Retained inherited public force classes and their tests.
- Updated the README configuration diagram and script provenance to reflect the v3 scene and force settings.
- Verified the Python example through 600 steps: all 20 pedestrians arrived, and every exported XY point and arrival step matched the archived trajectory JSON.

## 2026-12-09 · 仓库归档

- 按流程图建立阶段 01、02、03 的独立目录。`获取数据.gh` 保留一份，01 和 03 分别使用画布上的同名分组。仓库根目录提供流程、安装和数据交接说明。
- 归档本地 PySocialForce 1.1.2 修改版、包配置、示例、测试、论文资料、MIT 许可证和现有动画。上游 CI 配置保存在阶段 02 的 `upstream-config/`。
- 归档两个轨迹样例、场地样例及 `points.json`。后者保留路径长度分析所用的 XY 点列。
- 更新移位后的备用规划器默认仿真项目路径，并让 Python 示例的 GIF 路径相对于脚本解析，便于直接从仓库根目录启动。社会力与规划算法保留原有实现。

## 归档前保留的开发记录

以下条目依据当前文件及项目相关的历史讨论整理。原始项目目录来自文件快照，历史提交和各项修改的确切日期不可核实。

- **阶段 01，Grasshopper 规划与预处理。** 根据墙线筛选可步行线网，吸附起终点，沿线网求最短路并优化折线，整理出行人状态、航点及障碍数组。历史讨论保留了一版用空间分桶定位重合节点的 Grasshopper 寻路优化方案，其合成线网测试保持路线和长度一致，归档时未在 Rhino 中判定画布内采用的版本。
- **备用规划入口。** `data_collection.py` 在 Rhino 环境导出平面边界、洞口、墙线、出口和起点，并写入长度换算比例。`rout_plan.py` 根据可达线网距离选择出口，简化路径并调用 SFM，用实际穿越出口线判断离场。备用场景历史试跑记录为 3 人全部离场。
- **阶段 02，场景和步进。** `Simulator` 将场景配置传给 `PedState`，用各行人的错峰出发时间、航点列表和最终目标管理更新。未提供的出发时间默认为零。行人依次切换航点；到达最终目标后，保留其编号、到达步与轨迹，并由活动状态掩码控制后续仿真及显示。
- **阶段 02，行人相互作用。** 增加基于行人对与熟悉度参数的熟人吸引力。避让和熟人吸引计算可使用视野衰减和墙体遮挡。视线与障碍线的相交检查位于 `scene.py`，作用力计算及权重位于 `forces.py`。当前默认作用力由 `Simulator.make_forces()` 组装，保留的旧版 `PedRepulsiveForce` 与 `SpaceRepulsiveForce` 类没有加入默认组合。
- **阶段 02，轨迹导出与动画。** `example.py` 在仿真后读取状态历史，按行人导出 XY、到达步及步长。已到场者的轨迹截到到达帧。动画使用存在状态记录控制行人的显示，并使用 Pillow 写 GIF。原运行日志在 2026-11-16 记录了两次 ImageMagick 不可用、回退到 Pillow 的事件。
- **阶段 03，回放与路径分析。** 历史讨论记录了从轨迹 JSON 取逐帧点、用帧索引回放，以及用 Polyline、Length 和 Sort List 筛选最长路线的接法。还记录了用 Rebuild Curve 重建展示曲线、在重建前测量原折线的做法。最终流程图将路径分析统一列为 03.4。
