# NaviBridger 视觉导航课程设计

课程实践主题：**基于 NaviBridger 的视觉导航方法复现与仿真验证**。本仓库围绕 CVPR 2025 论文 *Prior Does Matter: Visual Navigation via Denoising Diffusion Bridge Models*，提供代码核对、Gaussian 预训练模型推理记录、CitySim + Jackal 实验数据摘要和分析。


## 主要结果

- **模型范围：**严格加载 NaviBridger Gaussian 权重，约 19.07 M 参数；未重新训练。Rule-based 和 CVAE 先验未在本实践中训练或评估。
- **离线 Oracle Goal：**固定 RGB 历史节点 73–76，Goal 为 78/80/85，各使用种子 0–7。轨迹朝右的次数依次为 8/8、8/8、0/8；距离头输出是模型排序分数，不能解释为米。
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


## 资料来源

- [NaviBridger 论文](https://arxiv.org/abs/2504.10041) · [官方代码](https://github.com/hren20/NaiviBridger)
- [NoMaD 论文](https://arxiv.org/abs/2310.07896) · [官方代码](https://github.com/robodhruv/visualnav-transformer)
- [OSRF CitySim](https://github.com/osrf/citysim)
