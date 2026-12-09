# 智能轮椅起伏路面 3D 激光感知与自主导航（Demo 7 独立演示版）

本仓库是从智能轮椅车导航总工程中独立提取的 **Demo 7（起伏路面 3D 激光感知与无效目标拒收自动导航）** 精简可运行版本，基于 **Ubuntu 22.04 + ROS 2 Humble + Gazebo Classic 11 + Nav2 + Patchwork++**，支持拉取后一键编译与独立启动。

---

## 核心特性

- **34 m 复合起伏坡道仿真（S0–S5）**：包含 ±5° 上/下坡、凹/凸竖曲线、2.5° 横坡、可通行井盖、8 处 5 cm 级真实碎石与浅坑以及侧墙/壁柱，网格已压缩 8.1×（水密精度不变）。
- **2D / 3D 里程计分离与坡度感知滤坡**：`liblidar3d_odometry_3d.so` 同步输出平面 2D `odom -> base_footprint` 与真实 3D `odom -> base_footprint_3d`，由 `slope_aware_scan_filter_node` 滤除坡面 2D 伪墙并保护真实墙束。
- **快速 `patchworkpp_local` 3D 路面感知与墙面误报清零**：支持 128 线 3D 激光近场聚焦扫描（`focus_2_3m`）、默认开启 `wall_ray_evidence:=true`、TF 同步、三帧前逐帧去墙、斜掠角 3 cm 墙面法向面距剔除与 `visible_free_mask` 视线裁剪，实测 S0→S5 闭环墙边/墙外风险格均为 0、8/8 碎石与浅坑全部避让。
- **无效目标即时拒收 + 在途压障原地停机（`goal_guard_node`）**：在 RViz 点击墙体、越界区或已识别障碍时直接拒收不发车；行驶中靠近远处未曾观测的障碍并确认终点压障时立即取消导航并原地停稳（零 Spin/BackUp 恢复），并在 RViz 显示红圈 `X` 与 `INVALID GOAL (...)` 告警。
- **独立环境隔离与内存保护**：通过 `scripts/env.sh` 隔离 ROS 域（`85` / `87`）、Gazebo 端口与 CycloneDDS 本机回环；`run_undulating_nav.sh` 使用 `systemd-run --user --scope` 提供 MiB 级内存预算与单实例锁。

---

## 运行环境要求

- **操作系统**：Ubuntu 22.04 LTS（建议可用内存 ≥ 8 GiB）
- **ROS 2 与核心依赖**：
  ```bash
  sudo apt update
  sudo apt install -y \
    ros-humble-desktop \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-xacro \
    libeigen3-dev \
    pybind11-dev \
    python3-numpy \
    python3-scipy \
    python3-yaml \
    python3-pytest
  ```

---

## 快速开始

### 1. 一键编译

```bash
git clone https://github.com/yuanfeng-1579/wheelchair-demo7-undulating-nav.git
cd wheelchair-demo7-undulating-nav
chmod +x build_demo7.sh demos/demo7_undulating_road_nav/start.sh scripts/*.sh
./build_demo7.sh
```

首次编译耗时约 25–35 秒，将自动完成 7 个 ROS 2 功能包、TF2 兼容库以及 Patchwork++ C++ 原生扩展的构建。

### 2. 启动 Demo 7

**默认双窗口启动（同时打开 Gazebo 三维坡道与 RViz）：**

```bash
bash ./demos/demo7_undulating_road_nav/start.sh
```

**仅看 RViz（更省内存，约 4.6 GiB）：**

```bash
bash ./demos/demo7_undulating_road_nav/start.sh view:=rviz
```

> 启动约 10–13 秒后，RViz 会自动加载 34 m 廊道地图、代价地图、轮椅模型、2D 激光与 `3D Terrain Risk`。

### 3. 在 RViz 中体验导航与拒收

使用 RViz 工具栏的 **`2D Goal Pose`**：

- **全程起伏坡道自动避障**：将终点拖放到廊道末端约 `(32.0, 0.0)`（朝向 `+X`），观察车辆通过上下坡、可通行井盖并绕过 8 处 5 cm 级碎石/浅坑，最终在终点原地对向停稳。
- **无效目标拒收与在途急停**：直接把目标点在侧墙、已检出近处石块或远处浅坑上，观察即时拒收 / 靠近后原地停稳以及 RViz 红色 `INVALID GOAL` 标识。

---

## 单元测试与自动化验收

### 运行核心单元测试（pytest + CTest）

```bash
./scripts/env.sh /usr/bin/python3 -B -m pytest -p no:cacheprovider tests -q
ctest --test-dir build/lidar3d_sim --output-on-failure
```

### 运行无界面全闭环自动验收（隔离域 87）

```bash
LIDAR3D_ROS_DOMAIN_ID=87 LIDAR3D_GAZEBO_MASTER_URI=http://127.0.0.1:22655 \
  ./scripts/env.sh /usr/bin/python3 -B scripts/verify_undulating_nav.py \
  --label verify_suite --surface-backend patchworkpp_local \
  --enable-slope-filter true --performance desktop --wall-ray-evidence
```

---

## 目录结构

```text
wheelchair-demo7-undulating-nav/
├── build_demo7.sh                    # 一键编译 7 个 ROS 2 包 + Patchwork++ 原生扩展
├── demos/demo7_undulating_road_nav/  # Demo 7 启动入口与详细说明
├── src/
│   ├── lidar3d_interfaces/           # 自定义 3D 检测与局部曲面 ROS 消息
│   ├── lidar3d_sim/                  # 复合起伏坡道生成、128 线 CPU 射线与 3D 里程计插件
│   ├── lidar3d_perception/           # patchworkpp_local 曲面感知、坑沿/碎石检测与墙面剔除
│   ├── lidar3d_nav_adapter/          # 坡度 2D 滤坡器、Nav2 风险点云桥与无效目标守卫
│   ├── lidar3d_visualization/        # RViz 辅助可视化
│   ├── lidar3d_bringup/              # Demo 7 启动文件、Nav2 参数与 TF2 兼容库
│   └── lidar3d_evaluation/           # 感知与导航评测指标
├── external/                         # Patchwork++ 上游 C++ 源码与 pybind11 适配层
├── config/                           # CycloneDDS、3D 雷达与感知参数配置
├── compat/                           # ROS 2 Humble tf2_ros 版本检查脚本
├── scripts/                          # 隔离环境、构建、受控启动与全闭环验收脚本
├── tests/                            # Demo 7 核心 pytest 回归测试集
└── docs/
    ├── evidence/undulating_road_20261130/patchwork_latency/candidate.yaml
    └── reports/UNDULATING_ROAD_NAVIGATION_REPORT.md
```

---

## 详细验收报告与说明

- Demo 7 操作与复验说明：[demos/demo7_undulating_road_nav/README.md](demos/demo7_undulating_road_nav/README.md)
- 起伏路面全闭环验收数据：[docs/reports/UNDULATING_ROAD_NAVIGATION_REPORT.md](docs/reports/UNDULATING_ROAD_NAVIGATION_REPORT.md)
