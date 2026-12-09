# 独立仿真导航适配

在新工作空间显式启动 `navigation_trial.launch.py nav2:=true` 后，适配器将
`/lidar3d/detections_three` 里的碎石、确认坑洼和疑似负向风险投为
`/lidar3d/nav_sim/risk_cloud`。Nav2 代价地图只用这批点标记占用。没有回波或没有告警的区块依旧需要通过轮迹保护的实测检查。仿真里已标记的代价格保留到成本图重置或离开滚动窗口。

Nav2 控制器发送 `/lidar3d/nav_sim/cmd_vel_request`。保护节点用两路观测、里程计和制动预算检查车体经过的区域，只向独立试验台发布 `/lidar3d/nav_sim/cmd_vel_guarded`。未知、掉线、超时或位姿跳变会撤销行驶许可。当前模型覆盖最高 0.25 m/s 的前进及有限曲率行驶。

试验台低位近场观测来自 Gazebo 碰撞射线，使用无噪声模型。旧 Demo3 的 Nav2 配置当前只订阅 `/scan`，旧车体控制接口尚未接入此适配器。普通障碍原有链路仍需要在后续桥接留用。

复现方式和验收见 [独立导航验证报告](../../reports/NAVIGATION_SIM_VALIDATION_REPORT.md)。
