# 接口契约 v0.1
ScanFrame已有真实Ray桥接发布者与束格校验；GroundPlane/Detection仍仅为契约，无检测发布者。
ScanFrame.sequence用于检查传输缺帧；每条射线保留索引、角度、量程、有效/无效状态；不得用仅含有效点的 PointCloud2 替代。
供应方不能可靠区分的无效量程必须标 INVALID_UNCLASSIFIED，不猜测无回波成因。
GroundPlane 记录区域平面、法向、点数、RMSE 与可靠性。
Detection 输出可观测几何；深度不可测时 depth_valid=false。ScanFrame/Detection 均无真值输入字段。
风险图计划使用 nav_msgs/OccupancyGrid（-1 UNKNOWN、0 FREE、1–100 风险），本阶段不发布。
三帧上限与 300 ms、有限值/数组长度等契约将在后续实现中强制校验，本阶段不能靠消息注释保证。
