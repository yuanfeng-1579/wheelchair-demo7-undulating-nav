# Perception

已实现局部道路参考面、正向碎石、负向凹坑/疑似风险、观测风险网格与最多三帧位姿补偿。源代码geometry.py/negative.py/cloud.py/temporal.py，ROS入口scripts/perception_node.py。只消费PointCloud2及采样时TF，不读取离线标签。

单帧默认发布/lidar3d/detections；fusion_mode:=three发布/lidar3d/detections_three，实际使用帧数/观察窗口/补偿状态随输出保存。断帧/缺位姿如实退回当前帧；坐标变换缺失输出不可靠检测和UNKNOWN图。置信度未标定，地图不是安全通行授权。

完整真实结果及未达性能项见reports/PHASE3_STONE_REPORT.md、PHASE4_POTHOLE_REPORT.md、PHASE5_TEMPORAL_REPORT.md。完整统计能力边界仍待阶段6。

### 未知路面与离线轮迹建议

`terrain_evidence.py` 用当前扫描的独立束和路面覆盖决定哪些格具备可通行证据。缺观测、相互矛盾或局部参考面无支撑时保留未知。三帧融合仍支持目标预警，只有当前观测提供足够二维坑底支撑才保留有效深度。缺少扫描束索引时保守保留未知。

`corridor_advice.assess_corridor` 接收同坐标系地图及从当前车身姿态开始的路径，检查扫过的车身范围，并结合数据时效与制动预算给出继续、减速或停车建议。建议是离线研究结果。当前地图前向起点为0.6米，车身近场缺覆盖时会给出停车建议，见[实验报告](../../reports/UNKNOWN_TERRAIN_GUARD_REPORT.md)。
