# 来源与改动边界

- 网络结构、预处理、权重、DDBM 采样和 get_action：NaviBridger 官方仓库（MIT）；本项目用导入方式调用，不重新发布权重。
- 候选搜索窗口、argmin 与阈值推进、PD 控制表达式：参考 NoMaD/visualnav-transformer；保留来源链接，不宣称原创算法。
- CitySim RGB：本机在 OSRF CitySim 公开场景中实际采集；地图和材质属于上游项目，见 `licenses/CitySim_LICENSE`。
- 本课程整理实现：状态机 A/B/C、同步日志、候选分数回放、Oracle Goal 对照、统计与报告工具。AI 助手参与编写与核对。
- 原始统计数据不做效果修饰。公开副本仅将绝对文件路径改为文件名以便携带；数值保持不变。
