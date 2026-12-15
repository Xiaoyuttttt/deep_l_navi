# NaviBridger 视觉导航课程设计

课程实践主题：**基于 NaviBridger 的视觉导航方法复现与仿真验证**。本仓库围绕 CVPR 2025 论文 *Prior Does Matter: Visual Navigation via Denoising Diffusion Bridge Models*，提供代码核对、Gaussian 预训练模型推理记录、CitySim + Jackal 实验数据摘要和失败分析。

本项目属于公开方法复现与课程实践，不提出新导航算法，也不声称复现论文全部数据集和基准。**本地可编辑报告和 PDF**位于 `report/`，其中个人信息文档默认被 Git 忽略；实验图表和报告说明可随代码提交。

## 主要结果

- **模型范围：**严格加载 NaviBridger Gaussian 权重，约 19.07 M 参数；未重新训练。Rule-based 和 CVAE 先验未在本实践中训练或评估。
- **离线 Oracle Goal：**固定 RGB 历史节点 73–76，Goal 为 78/80/85，各使用种子 0–7。轨迹朝右的次数依次为 8/8、8/8、0/8；距离头输出是模型排序分数，不能解释为米。
- **纯 RGB 在线失败：**原始高层节点选择记录 311 步后偏离路线停止，终点误差 22.61 m。单调非回退组的节点回退数为 0，但 450 步上限内未到达（误差 14.47 m）；对应对照误差 16.22 m。每种设置均只有一次运行，不能视为成功率统计。
- **长路线组合系统：**另一条 Gazebo 路线 950 步，按相邻真值 x-y 位姿计算约 98.85 m，终点误差 0.33 m；但该试验启用了图像车道辅助和额外航向/转弯处理，只能归类为一次组合系统到达，不能归因于 NaviBridger 单独导航。

## 本地核验与统计

在已有推理环境运行：

```bash
python scripts/test_subgoal_manager_abc.py -v
python scripts/analyze_results.py
```

统计脚本从打包的真实日志重算指标和图表，并检查 `data/SHA256SUMS.json`。状态机测试只覆盖课程项目的 A/B/C 扩展逻辑，不是 NaviBridger 模型测试。

## 预训练推理复现

需要 NaviBridger 官方代码、Diffusion Policy 依赖和官方 Gaussian 权重。权重没有放入本仓库；脚本会实际调用上游 `transform_images`、模型编码器、距离头、DDBM `karras_sample` 与 `get_action`。

```bash
python scripts/run_oracle.py \
  --navibridger /path/to/NaiviBridger \
  --diffusion-policy /path/to/diffusion_policy \
  --weights /path/to/navibridger_noise.pth \
  --output generated/new_inference
```

脚本只读取 RGB、节点候选和随机种子，不将真值位姿输入网络。请为新运行指定一个不存在的输出目录，避免覆盖证据。跨硬件/软件版本可能有浮点差异。

## 目录

- `scripts/`：统计、状态机测试、Oracle 推理与报告生成脚本。
- `configs/`：实际使用的 Gaussian 配置。
- `data/oracle/`、`data/rgb/`：固定输入、真实节点图片与 24 次推理输出。
- `data/online/`、`data/replay/`：在线与离线日志的压缩、可审计副本。
- `report/figures/`：报告用图与少量诊断图片；`report/README.md` 说明文档范围。
- `archive/original_scripts/`：上游工作区中的实验脚本快照，保留供审计。

完整 ROS bag、所有在线相机帧、Gazebo 运行环境和模型权重未打包，因此这里可以复算发布的结果并重跑离线 Oracle 推理，但不能一键重现全部在线仿真。路径和来源信息记录在 `data/provenance.json`，权重 SHA-256 已保存；第三方许可见 `licenses/` 与 `ATTRIBUTION.md`。

## 关键实现边界

- `NoMaD` 风格拓扑候选选择是 NaviBridger 网络外部模块。
- 当前控制器是移植的 NoMaD PD 两坐标分支，不是 Pure Pursuit。
- 173 节点拓扑图按 ROS bag 仿真时间约 1.5 s 抽帧，不是官方 `create_topomap.py` 原样运行。
- 记录的真值位姿只用于初始化、离线评估和诊断；不进入纯 RGB 在线节点选择/局部控制。
- 单调子目标和 A/B/C 状态机是补充系统实验，不是论文方法。

## 资料来源

- [NaviBridger 论文](https://arxiv.org/abs/2504.10041) · [官方代码](https://github.com/hren20/NaiviBridger)
- [NoMaD 论文](https://arxiv.org/abs/2310.07896) · [官方代码](https://github.com/robodhruv/visualnav-transformer)
- [OSRF CitySim](https://github.com/osrf/citysim)

AI 编程助手参与数据整理、统计和报告编辑。个人报告 Word/PDF 默认被 `.gitignore` 忽略，避免将姓名和学号意外公开；如需分享报告，请先检查 GitHub 仓库的公开范围和个人信息。
