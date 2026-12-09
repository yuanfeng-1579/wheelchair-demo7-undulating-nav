# Demo 7：起伏路面 3D 激光感知与无效目标拒收自动导航

## 功能简介
在 34 m 长的 **S0–S5 复合起伏坡道**（包含 5° 上/下坡、凹/凸竖曲线、2.5° 横坡、可通行井盖、8 处 5 cm 级真实碎石与浅坑以及侧墙/壁柱）上，运行独立的 2D/3D 里程计桥、坡度感知 2D 激光滤坡器、快速 `patchworkpp_local` 3D 局部曲面感知、墙面回波与斜掠角剔除、视线风险裁剪以及 **无效目标守卫（`goal_guard_node`）**，实现起伏路面安全避障导航。

- **原模块名**：`undulating_nav`（`scripts/run_undulating_nav.sh`）
- **ROS 域**：`85`（自动闭环验收使用隔离域 `87`）｜ **Gazebo 端口**：`http://127.0.0.1:22653`（验收 `22655`）
- **核心亮点**：
  - **零墙脚凸起与零墙外越界**：默认开启 `wall_ray_evidence:=true`、TF 同步、三帧前去墙、斜掠角 3 cm 法向面距与 `visible_free_mask` 视线裁剪，实测 S0→S5 闭环墙边风险格与墙外越界格均为 **0**，8/8 障碍全部避让。
  - **无效目标直接拒绝 + 行驶中压障原地停机**：手动在 RViz 点击墙体、越界区、已识别障碍或封闭墙外时直接拒收不发车；点击远处未看到的 3D 碎石/浅坑而在靠近识别出终点压障时立刻取消导航并原地停稳（零旋转/倒车恢复），同时在 RViz 地图上弹出醒目的红圈 `X` 与 **`INVALID GOAL (...)`** 提示。
  - **快速稳定启动**：道路网格已压缩 8.1×（水密精度不变），MiB 级内存预算防止 `MemoryHigh` 节流卡死，RViz 静态图层已配置 `Transient Local` 与廊道居中视角。

## 启动步骤

**默认双窗口启动（同时查看 Gazebo 三维坡道姿态与 RViz）：**
```bash
bash ./demos/demo7_undulating_road_nav/start.sh
```

**仅看 RViz（更省内存，约 4.59 GiB）：**
```bash
bash ./demos/demo7_undulating_road_nav/start.sh view:=rviz
```

## 操作与复验建议
- 启动约 10–13 秒后 RViz 自动完整显示 34 m 廊道地图、代价地图、轮椅模型、2D 激光及 `3D Terrain Risk`。
- 使用 RViz **`2D Goal Pose`**：
  - 正常全程导航：将终点设在廊道末端约 `(32.0, 0.0)`（朝向 +X），观察井盖不封路、上下坡不把路面扫成墙、8 处碎石/浅坑顺畅绕行并在终点原地对向停稳。
  - 测试无效目标拒收：直接把目标点在侧墙、已检出的近处石块或远处浅坑上，观察即时拒收 / 靠近后原地停下与 RViz 红色 `INVALID GOAL` 告警。
- 自动闭环验收命令（无界面，独立域 87）：
```bash
LIDAR3D_ROS_DOMAIN_ID=87 LIDAR3D_GAZEBO_MASTER_URI=http://127.0.0.1:22655   ./scripts/env.sh /usr/bin/python3 -B scripts/verify_undulating_nav.py   --label verify_suite --surface-backend patchworkpp_local   --enable-slope-filter true --performance desktop --wall-ray-evidence
```
- 详细验收数据见 [UNDULATING_ROAD_NAVIGATION_REPORT.md](../../docs/reports/UNDULATING_ROAD_NAVIGATION_REPORT.md)。
