# 原实验脚本快照

保留实验时的代码便于核查调用关系。原目录为 `navibridger_reproduction`，包含上游 NaiviBridger、diffusion_policy、CitySim rootfs、Gazebo 桥接与完整数据。这里不包含这些大体积依赖，故不要直接在此目录启动 Gazebo。使用仓库根目录 `scripts/` 中提供的便携分析与 Oracle 推理入口。

`run_citysim_topological_navigation.py` 中还含有早期导航实验逻辑；本报告 A/B/C 的实际入口为 `run_citysim_abc.py`，只导入前者的仿真 I/O 函数，其早期高层策略不参与本次 A/B/C 运行。
