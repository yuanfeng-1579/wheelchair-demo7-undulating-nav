# 起伏道路阶段 2 隔离导航验证

**2026-12-01 结论：快速版通过一次完整无界面闭环。** Nav2 宣告成功，实体终点误差 0.160 m，八处障碍均无重叠，护墙候选 190,975 束零误删；仍有控制器短时避障警告，且闭环在线有效输出 2.52 Hz、P95 426.9 ms，未达到先前回放的速度指标。交付人工图形复验，不提交，不外推真车。

在用户确认后，仅以快速版 `patchworkpp_local` 作为升级后端。不涉及真车；历史 1B 配置、Demo3 房间和 0.40 m 改动不变。

## 工程与物理预检

- 开启独立 50 Hz 里程计桥：按 Gazebo 仿真时钟同步发布 2D `odom → base_footprint` 和保留高程、俯仰、横滚的 `base_footprint → base_footprint_3d`。风险点以实际检测高度变换到 `odom`，随后只以固定 0.10 m 高度写入平面代价图。
- 2D 扫坡过滤保留地图墙、缺支持及过期回波；坡前采用时戳对齐的 3D 路面，坡后采用短时缓存。一项专用于本独立地图的附加保护将仿真对齐的 `odom` 和经 AMCL 校正的 `map` 两种位置都与同一张静态墙图查询，任一处邻墙即保留。没有把真值输入感知或过滤。
- 无障碍物理预检：2989 个 Gazebo 位姿；终点 `(31.9893, -0.0007)`，底盘下表面最小计算余量 0.0807 m，轮周与车身纵向速度差 P95 0.0506 m/s，最大俯仰 7.81°。未见持续空转或托底，不修改车体参数。见 [原始预检](../results/undulating_nav_preflight/20261130T134048Z_bcd5c05a/summary.json)。

## 闭环对照与复验

目标为 S0 `(1.5, 0.0)` → S5 `(32.0, 0.0)`。场景包含四块至少 5 cm 碎石和四处 5 cm 深实体坑；对照固定同一地图、几何及 Gazebo 种子。启动就绪判定修正前的三次记录保留；它们只证明动作服务可发现不等于 Nav2 生命周期激活，不计入路线对照。

| 条件 | 到点情况 | 最远 x / 终点误差 m | 护墙疑似误删 / 核查束 | RTF | 内存峰值 GiB | Gazebo 停止 s |
|---|---|---:|---:|---:|---:|---:|
| [快速版、不滤坡](../results/undulating_nav/20261130T171331Z_60a53c9a/summary.json) | 坡脚前不再推进 | 14.257 / 17.747 | 0 / 114342 | 0.271 | 4.77 | 0.87 |
| [冻结单平面](../results/undulating_nav/20261130T171617Z_53274d14/summary.json) | S0 末端中止，未到坡段 | 4.666 / 27.336 | 0 / 116465 | 0.379 | 4.73 | 0.72 |
| [快速版、最初墙保护](../results/undulating_nav/20261130T171800Z_b7302d76/summary.json) | 到点且停稳，墙审计未过 | 32.058 / 0.097 | 2 / 275981 | 0.322 | 4.83 | 0.67 |
| [快速版、附加墙保护](../results/undulating_nav/20261130T172828Z_5497cd61/summary.json) | 坡脚前不再推进 | 14.284 / 17.720 | 0 / 115148 | 0.270 | 4.78 | 0.82 |
| [快速版、附加墙保护与诊断](../results/undulating_nav/20261130T173257Z_7fef2e02/summary.json) | 首个井盖前不再推进 | 12.840 / 19.162 | 0 / 105864 | 0.275 | 4.77 | 0.57 |

第一轮到点的八处障碍最小保守水平分离余量依路段顺序为 **0.227、0.176、0.277、0.478、0.296、0.468、0.247、0.691 m**，无采样位姿重叠；墙审计两束均发生在 x≈17.15 m、车身正在回转时，对应南侧侧墙下缘，不能算零误删。后续多重墙保护的回归包含地图配准偏移；首次复跑零误删但提前停止，因此不能拿它代替一次全程零误删证据。

墙束定义：原始有限回波、滤前后同时间戳且完整长度，使用仿真车身 3D 位姿和静态雷达外参恢复终点；终点近物理墙箱 3 cm 计为候选墙束，滤后变成非有限值计疑点。障碍余量是车身包络与真值平面足迹的保守分离轴距离下界，不以 Nav2 目标状态代替物理核查。上述运行 `gzserver` 均干净退出，无超时。

### 井盖误标诊断与匹配复跑

诊断运行在 x≈12.84 m 停车时，车前 x≈13.18–13.38 m 的 30 个局部代价图致命格均与同时间窗 `odom` 风险点吻合，不是物理侧墙。检测留档在相邻帧中将首个 1.5 cm 井盖缓边估为约 3.02 cm 碎石，连续两帧出现在同一位置，随后成为长期风险标记。此处不依据超出 3D 覆盖或超过 Nav2 标障量程的远坡回波归因。

独立导航入口只让有有效高度证据、估高 ≥4 cm 的碎石写入持久风险点；疑似/确认坑告警规则、传感器、感知配置和告警输出不改。低矮或未测高结果仍在感知告警主题，但未用于长期堵路。纯算法 5 cm 判据不改；低于 4 cm 的实际风险不能凭这一规则认为可通过。Demo3 默认不启用。以相同的最终写入和墙保护设置重新匹配两个对照与快速版；[本批代码与配置指纹](../docs/evidence/undulating_road_20261130/stage2_matched_worktree.json)。

| 匹配条件（终点对向修复前） | 到点情况 | 最远 x / 终点误差 m | 护墙疑似误删 / 核查束 | RTF | 内存峰值 GiB | Gazebo 停止 s |
|---|---|---:|---:|---:|---:|---:|
| [快速版、不滤坡](../results/undulating_nav/20261130T173654Z_721b3558/summary.json) | 坡脚前不再推进 | 16.107 / 16.191 | 0 / 144386 | 0.275 | 4.80 | 0.87 |
| [冻结单平面](../results/undulating_nav/20261130T174030Z_25baa17b/summary.json) | S0 末端 Nav2 中止 | 4.764 / 27.239 | 0 / 99492 | 0.402 | 4.74 | 0.72 |
| [快速版、滤坡](../results/undulating_nav/20261130T174159Z_60ab825b/summary.json) | 全路段通过，终点附近反复回转后取消 | 32.280 / 0.390 | 0 / 301378 | 0.330 | 4.84 | 0.77 |

匹配快速版全程八障碍无重叠，最小保守净距 0.204 m；前向滤除 1600 束、后向 5863 束，452 束因地图墙复核而保留。它到达 S5 并接近物理终点，但 RPP 从反方向靠近时绕小圈，未满足 Nav2 姿态到点；0.390 m 的最终物理误差虽然低于 0.42 m，不算 Nav2 成功。独立配置复用已安装的终点原地对向插件，包裹原 RPP 并保持沿途跟随及原 `0.25 m / 0.40 rad` 容差；两个对照都未到终点区域。

## 最终闭环

[终点对向复验原始汇总](../results/undulating_nav/20261130T174848Z_baf550cc/summary.json) · [路段审计](../results/undulating_nav/20261130T174848Z_baf550cc/terrain_segment_audit.json) · [完整轨迹、扫描和诊断](../results/undulating_nav/20261130T174848Z_baf550cc/trace.json.gz) · [生效导航参数](../results/undulating_nav/20261130T174848Z_baf550cc/nav2.yaml)

- Nav2 成功；物理终点 `(31.8771, 0.1026)`，误差 **0.160 m**，终点线速 0.00030 m/s、角速 0.00089 rad/s；两级 TF 的平面里程计输出在全次审计中保持平面。
- 八处最小保守净距按顺序为 **0.263、0.184、0.247、0.180、0.293、0.254、0.776、0.178 m**，均未发生投影重叠。驱动轮轴投影分别距两处井盖中心最近 0.130、0.142 m，均进入其 0.30 m 半径。完整通过浅波谷、坡脚、坡顶和下坡。行进期间没有观测到 0.7 模拟秒以上的完全静止段（线速 <0.035 m/s 且角速 <0.095 rad/s，排除起点/终点）；日志仍有 261 条短时碰撞预测警告，不能解读为零瞬时减速或频繁告警已解决。控制器没有因等待超过耐心而中止。
- 滤前后配对审计 720 帧，核查物理墙候选 **190,975 束，零误删**。前向 838 束、后向 2770 束判为坡面，522 束因邻墙保留。该结果只说明本轨迹。
- 行进 RTF 0.322，cgroup 峰值 **4.78 GiB**；`gzserver` 干净退出、无超时，停止耗时 0.72 s（启动器 130 为验收主动中断）。闭环可靠输出 **2.52 Hz**，547 个来自原生点云发布到检测发布的配对延迟 P50/P95/P99 **273.3/426.9/590.2 ms**。这是并行运行 Gazebo、AMCL、Nav2、早报和监视的实况，不是阶段 1 的 10 Hz 受控回放，不能混为一个速度结论。
- 7 包构建、193 项 pytest、2 项 CTest 通过；只有已安装 xacro 的 Python 版本警告。[最终保护快照](../docs/evidence/undulating_road_20261130/original_after.json) 显示父目录 1119 个文件/链接和 52 个 Git 元数据一致；原 0.40 m 差异、Demo3、旧滤波、冻结平面后端和旧 Patchwork++ 二进制未改。

## 图形人工复验

```bash
cd /path/to/wheelchair-demo7-undulating-nav
./scripts/run_undulating_nav.sh performance_profile:=desktop view:=rviz surface_backend:=patchworkpp_local
# 需要同时看 Gazebo 三维姿态时，退出上一条再启动：
./scripts/run_undulating_nav.sh performance_profile:=desktop view:=both surface_backend:=patchworkpp_local
```

默认回环 ROS 域 85、Gazebo 端口 22653，至少 8 GiB 可用内存，两个图形档不要同时启动。RViz 用 `2D Goal Pose` 依次设 `(13.5, 0)`、`(21.8, 0)`、`(29.3, 0)`、`(32.0, 0)`，朝向用地图 +X；关注井盖不封路、上/下坡不把整条坡扫成墙、八处风险绕行、终点原地对向及停稳。再重新启动做一次 S0→S5 单目标全程。

这是加入墙面回波算法前的图形复验入口。Task 10 Step 5 的最终图形入口见下方墙面回波章节。

## 图形反馈后的浅坑显色与墙边去重

- 仅在独立起伏道路导航场景将四处实体浅坑的内侧三角面使用高对比蓝青配色，碎石保持橙色。两种视觉面的并集与原碰撞面一致；原道路碰撞 OBJ 逐字节一致（SHA-256 `c6db3095ee22624cd8f3170f85657ae7fbef996d23c95fdf9238dddd256e48cd`），坑深、物理几何、CPU 雷达输入配置不变。已验证生效 SDF 和无界面 Gazebo 加载，未自行操作图形窗口。
- 原运行墙带告警含疑似坑和确认坑，而旧去重只处理碎石；风险框加宽进一步让 RViz 中的标记伸进车道。独立场景使用已对齐的仿真 odom 与静态墙图判别，未加宽的风险轮廓完全贴近墙且有占用格证据时，不再重复写风险云；仍有独立路内部分时只去人为加宽，保留观测范围。离墙真碎石/真坑、未知地图、感知原始诊断及 2D 护墙回波保留，Demo3 默认行为不变。
- [墙带计数](../docs/evidence/undulating_road_20261130/visual_wall_audit.json)：取同一路段 x≤15.1 m 时、墙内侧 |y|∈(1.55, 2.0) m 且 x∈(0.2, 15.1) m 的风险云峰值；旧闭环 1922，新两趟 1449/1626，减少约 15%–25%。不同物理轨迹的对照，不等价于逐帧配对误报率；仍可见剩余风险点和代价地图正常膨胀。
- [第一次](../results/undulating_nav/20261201T090259Z_a06156b4/summary.json) 在实体坑前 x≈15.09 m 停下，未撞障碍，墙束 121366/0。[第二次](../results/undulating_nav/20261201T090646Z_041a1530/summary.json) 达到原目标并停稳，误差 0.186 m，八处最小净距 0.178 m，无重叠；墙束 191897/0。闭环到点仍有运行差异，不宣称稳定通过或消灭所有墙边标记。
- 195 项 pytest、2 项 CTest 通过，[保护快照](../docs/evidence/undulating_road_20261130/original_after_visual_wall.json) 无变化。当时保持提交前暂停。

## 墙面回波剔除与逐束遮挡

墙点混进局部路面拟合时会抬高墙脚的参考路面。真实地面便可能低于错误的参考面，被报为疑似坑。墙体的较高回波也可能被聚成碎石。先比较同步位姿下的实测量程与地图中射线首次进入墙体的量程，允许沿射线 3 cm 的噪声差。匹配的回波和落在占用格内的回波从路面拟合和障碍聚类中剔除。保留原始束格检查坑沿和测深。墙先挡住预期落地点的射线停止投票，遮挡位置保持 UNKNOWN。实验仅用已对齐的 Gazebo 仿真 odom，地图或同时间戳 TF 缺失时按原流程处理。

开发组和独立复验组各采三处位姿，每处分别布置空场、5 cm 高碎石（10 × 10 cm）和 5 cm 深矩形坑（30 × 30 cm），每场采六个连续的原生 128×360 点云。剔除预热的前两帧，按每场余下四帧做配对。真值仅用于离线计分。墙带定义为检测中心距静态墙体平面投影 ≤25 cm。

| 独立复验 | 关闭 | 开启 |
| --- | ---: | ---: |
| 空路早期墙带误警框 | 30 | 1 |
| 空路早期连续三帧误报试验 | 3/3 | 0/3 |
| 空路三帧墙带确认坑／疑似坑 | 2／3 | 0／0 |
| 空路三帧墙带原始碎石框 | 7 | 19 |
| 两路合计空路墙带通过导航输入尺寸、高度门槛的告警框 | 27 | 0 |
| 碎石告警（早期／三帧） | 3/3／3/3 | 3/3／3/3 |
| 浅坑告警（早期／三帧） | 3/3／3/3 | 3/3／3/3 |

两路在每类目标的 12 个配对帧均检出。三帧路径中每个真实目标在四个评分帧均通过导航尺寸和高度门槛，浅坑的早期告警也在四帧均通过。3 个位姿的样本较少，3/3 的 95% Wilson 区间约为 43.9%–100%。三帧剩余的 19 个墙边正回波框高度均超过导航输入上限 14 cm。独立样本中两边都没有缺乏地面回波支持的 FREE 格，也没有落入目标外接框的 FREE 格。三帧开启后 679 个格次新变为 FREE、424 个格次退出 FREE，路面拟合变化会改变地面支持范围。按离线可观测性与深度标准，无效的测深声明仍有 8 次（原 12 次）。开发组另有目标外接框 FREE 39→38 格次，保留原始记录。 [开发组回放](../results/undulating_perception/wall_eval_20261201T093305Z_f974043d/replay_prefit.json) · [独立组回放与原始记录](../results/undulating_perception/wall_holdout_20261201T093907Z_58d5cfd5/)

独立组离线感知核 P95 早期 110.2→89.8 ms，三帧 1724.5→253.5 ms。该组传感器特意朝墙，关闭时大量墙点进入聚类，且部分回放与其他进程并行。闭环端到端延迟另计。试做阶段保留了仅按地图占用或量程匹配事后筛点的中间结果。第一批曾出现 Gazebo 退出超时，第二批因目标尺寸参数格式错误只采到空路。后续两组各 9/9 完成、全部正常退出。 [首次采集](../results/undulating_perception/wall_eval_20261201T093059Z_485c98b8/) · [尺寸参数错误记录](../results/undulating_perception/wall_eval_20261201T093153Z_a883168f/)

启用候选的完整八障碍闭环成功到达 `(32.0, 0)` 并停稳。终点误差 0.122 m，车体与最接近障碍的水平净距 0.187 m。197089 条二维墙束零误删。按前一轮相同口径统计，前半段墙带风险点峰值由此前两趟的 1449／1626 降到 98。该计数来自各自的闭环轨迹，同源误报对比以上表为准。 [闭环摘要](../results/undulating_nav/20261201T094225Z_6783792c/summary.json) · [原始轨迹与风险云](../results/undulating_nav/20261201T094225Z_6783792c/trace.json.gz)

闭环有 527/657 帧使用墙证据，130 帧因相应时间戳的位姿缺失按原流程回退。可靠输出 2.15 Hz，点云原生发布到检测发布的 P95 为 430.2 ms，未达到 3.0 Hz 与 350 ms 的阶段性能目标。主动退出后 Gazebo 正常结束，Python 节点仍打印前一轮也出现过的 ROS 上下文关闭异常。两包重建、203 项 pytest、2 项 CTest 通过。 [闭环日志](../results/undulating_nav/20261201T094225Z_6783792c/launch.log) · [保护核查](../results/undulating_nav_checks/20261201T094224Z_6d77c72e/original_protection.json)

复现采集、回放和闭环的入口如下。采集输出目录取终端 `UNDULATING_RESULT` 行。

```bash
cd /path/to/wheelchair-demo7-undulating-nav
./scripts/env.sh /usr/bin/python3 -B scripts/run_undulating_perception_suite.py --cohort wall_holdout
./scripts/env.sh /usr/bin/env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 -B scripts/evaluate_undulating_wall_rays.py "$run_dir" "$run_dir/replay.json"
LIDAR3D_ROS_DOMAIN_ID=87 LIDAR3D_GAZEBO_MASTER_URI=http://127.0.0.1:22655 ./scripts/env.sh /usr/bin/python3 -B scripts/verify_undulating_nav.py --label wall_ray_prefit --surface-backend patchworkpp_local --enable-slope-filter true --wall-ray-evidence
```

候选保持显式启用。图形复验用下方命令，RViz 查看 `3D Terrain Risk`，在 `(13.5, 0)` 观察前半程墙脚与蓝青色浅坑，再以 `(32.0, 0)` 复验完整路线。用户已确认图形复验通过，并另行明确授权提交，Task 10 Step 5 已完成。

```bash
cd /path/to/wheelchair-demo7-undulating-nav
./scripts/run_undulating_nav.sh performance_profile:=desktop view:=both surface_backend:=patchworkpp_local wall_ray_evidence:=true
```

专项实现记录于 `c595c4c`。Git 保存验收摘要、选定闭环轨迹和配对结果。完整原始点云与生成世界留在工作空间各实验运行目录。

## 2026-12-02 墙角凸起/墙外越界清零与 RViz 启动稳定性优化

### 结论

**两项问题均已定位根因并验证修复，当前工作树可直接用于桌面图形复验（未自动 `git commit`，待用户授权）。**

1. **墙脚凸起与障碍物超出墙体范围**：闭环全程风险云的墙边干扰带（`|y| ≥ 1.25 m` 或廊道两端 `x ≤ 0.75 m / x ≥ 33.25 m`）唯一格数由 `4,418`（未开墙证据）/ `2,726`（旧墙证据）降至 **`0`**，墙外越界格（`|y| ≥ 2.00 m` 或 `x ≥ 34.0 m`）由 `1,379` / `862` 降至 **`0`**，全部风险点收敛在 `x ∈ [3.70, 30.34] m`、`y ∈ [-0.70, 0.82] m`；8/8 真实障碍全部命中且零碰撞（最小水平净距 `0.190–0.547 m`），2D 墙束 `180,663` 条零误删。
2. **RViz 启动无法正常显示画面**：将 34 m 道路网格压缩 **8.1×**（`687,534` 面 / `27.5 MB` → `84,906` 面 / `3.17 MB`，保持封闭水密与井盖/浅坑几何精度）、把启动脚本改为 MiB 级内存预算（避免 `8.0–8.99 GiB` 可用内存下 `MemoryHigh=4.50 GiB` 卡死 `4.59–4.75 GiB` 图形栈），并将 RViz 生成配置中的 `/map`、全局/局部代价地图与 `/robot_description` 改为 `Transient Local` 且视角居中对准廊道。在真实桌面 `DISPLAY=:1` 实测 `view:=both` 与 `view:=rviz` 均在 **2.0–3.8 s** 载入地图、**8–10 s** 就绪 `gzserver`、**12.8 s** 激活全部 Nav2 节点，cgroup `memory.events` 全程 `high=0 / oom=0`，RViz 实拍 31 fps 正常渲染。
3. **在线性能同步改善与剩余边界**：开启 `surface_fast_queries`、`OPENBLAS_NUM_THREADS=1` 及墙点射线去重后，100% 开启 `wall_ray_evidence` 的闭环吞吐由 `2.15 Hz` 提升至 **`3.74 Hz`**（已超过 `3.0 Hz` 目标），端到端中位延迟由 `318.2 ms` 降至 **`246.7 ms`**，但闭环在线 **P95 = `463.4 ms`**（仍高于 `350 ms` 阶段目标，主要受满载仿真下三帧处理 `159–226 ms` 与排队 `66–84 ms` 叠加影响）；该缺口据实保留。

### 根因与改动摘要

- **墙角凸起与墙外越界 5 项根因修复**：
  1. [undulating_nav.launch.py](../src/lidar3d_bringup/launch/undulating_nav.launch.py) 将 `wall_ray_evidence` 默认改为 `true`（仍仅作用于 `patchworkpp_local` 且支持显式关闭），并为 `perception_node.py` 设置 `OPENBLAS_NUM_THREADS=1`、`OMP_NUM_THREADS=1`。
  2. [perception_node.py](../src/lidar3d_perception/scripts/perception_node.py) 在加载静态墙图后，先等待 `odom -> base_footprint_3d` TF 就绪（上限 `0.15 s`）再触发 `publish_early` 与三帧流程，消除旧版 `130/657` 帧 TF 缺失回退；并在三帧融合 `TemporalBuffer.push()` 之前按各帧自身位姿先剔除墙回波，消除运动视差泄漏。
  3. [wall_ray_evidence.py](../src/lidar3d_perception/lidar3d_perception/wall_ray_evidence.py) 新增缓存避免同帧重复射线求交，并对斜掠角可见墙面回波补充 **3 cm 法向面距** 判别（保持近墙 5 cm 真石块不被误剔、墙后遮挡点不被误判），根治轮椅转弯（`20–32 deg/s`）斜扫侧墙时的 2–3 cm 残留点。
  4. [surface_detector.py](../src/lidar3d_perception/lidar3d_perception/surface_detector.py) 将落入占墙格的 `nominal` 落点并入 `blocked`，阻断坑沿检测框跨过墙面向墙外延伸；[local_surface.py](../src/lidar3d_perception/lidar3d_perception/local_surface.py) 启用 `surface.fast_queries`。
  5. [terrain_cache.py](../src/lidar3d_nav_adapter/lidar3d_nav_adapter/terrain_cache.py) 与 [nav2_risk_cloud_node.py](../src/lidar3d_nav_adapter/scripts/nav2_risk_cloud_node.py) 新增 `MappedStructures.visible_free_mask()`，按传感器 2D 视线硬裁剪落在墙格内或墙后的风险标记点，杜绝任何加宽或框投影越过物理墙体。
- **RViz 空白与慢启动 3 项根因修复**：
  1. [undulating_road.py](../src/lidar3d_sim/lidar3d_sim/undulating_road.py) 将长廊导航路面网格改为各向异性采样 `(0.10, 0.20) m`，四处浅坑和两处井盖保持 `0.025 m` 局部加密；碰撞与视觉 OBJ 均缩小约 **8.1×**，仍满足闭合水密（全部边共享数 `{2}`）、井盖高度精确及拱矢误差 `< 2 mm`。
  2. [run_undulating_nav.sh](../scripts/run_undulating_nav.sh) 将预算由整数 GiB 截断（`available_kib/1048576 - 3`，导致可用 `8.0–8.99 GiB` 时 `MemoryHigh=4608 MiB` 低于图形栈 `4.59–4.75 GiB` 常驻 RSS 并在无 Swap 下严重节流）改为 MiB 精度（保留 `2048 MiB` 宿主机余量、`[5632, 7168] MiB` 限额、`MemoryHigh = budget_mib - 256`）。
  3. [undulating_nav_config.py](../src/lidar3d_sim/lidar3d_sim/undulating_nav_config.py) 新增 `undulating_rviz_config()`，把生成的 `navigation.rviz` 中 `/map`、`/global_costmap/costmap`、`/local_costmap/costmap` 和 `/robot_description` 设为 `Transient Local`（消除与 `map_server`/`robot_state_publisher` 一次发布之间的启动竞态），并将初始视口对准起伏廊道 `(16, 0, 0)`。

### 验证数据对照

| 闭环试验 ID（标记） | wall_evidence 帧 | 墙边格 `\|y\|≥1.25` / 墙外格 `\|y\|≥2.0` | 8 障碍命中 / 重叠 | 端到端 P50 / P95 / P99 (ms) | 可靠输出 (Hz) | RTF | 结论 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `20261201T090646Z_12024bfb`（旧默认关闭） | 0 / — | 4,418 / 1,379 | 8/8 / 0 | 290.6 / 537.1 / 757.5 | 2.21 | 0.307 | 墙边严重凸起且越界至 `\|y\|=2.50 m` |
| `20261201T094224Z_6d77c72e`（旧显式开启） | 527 / 657 (80.2%) | 2,726 / 862 | 8/8 / 0 | 318.2 / 430.2 / 551.9 | 2.15 | 0.294 | TF 漏帧与视差仍致墙外越界至 `\|y\|=2.46 m` |
| `20261201T164838Z_6185e896`（修复未提速） | 546 / 546 (100%) | 0 / 0 | 8/8 / 0 | 544.3 / 807.5 / 1289.9 | 2.29 | 0.377 | 墙边清零但 `early_core` 达 242.6 ms |
| `20261201T170226Z_64c83f1e`（提速，未修斜掠角） | 680 / 680 (100%) | 65 / 0 | 8/8 / 0 | 244.0 / 445.1 / 498.7 | 3.72 | 0.379 | 墙外归零；急转斜扫墙角残留 3 处（`\|y\|≤1.98 m`） |
| **`20261201T171308Z_6ea517e0`（最终版）** | **652 / 652 (100%)** | **0 / 0** | **8/8 / 0** | **246.7 / 463.4 / 561.6** | **3.74** | **0.388** | **通过：墙边/墙外全清零，终点误差 0.283 m** |

- **独立近墙离线复放**（[replay_20261202_grazingfix.json](../results/undulating_perception/wall_holdout_20261201T093907Z_58d5cfd5/replay_20261202_grazingfix.json)）：`early` 与 `three` 两路对近墙 5 cm 碎石与 5 cm 浅坑均保持 **3/3 试验（12/12 帧）100% 召回**；空墙误检两路全部归零（`0/12` 帧，类别 1/2/3 均 `0` 个，`empty_wall_nav_eligible = 0`），`free_without_ground = 0`、`free_over_truth = 0`；离线核耗时 `early P50/P95 = 48.0 / 50.0 ms`，`three P50/P95 = 177.9 / 206.7 ms`。
- **真实桌面 `DISPLAY=:1` 图形实测**：
  - `view:=both`（`20261201T171833Z_76e19c5f`）：scope `6768 MiB`（`MemoryHigh=6512 MiB`），峰值 `4.753 GiB`，`memory.events` 全零；`rviz2` 在 `3.76 s` 加载 700×100 地图、`gzserver` 在 `9.77 s` 就绪、`12.02 s` 加载局部代价地图、`12.77 s` 激活全部 Nav2 节点；`/map`、`/robot_description`、`/global_costmap/costmap`、`/undulating_nav/risk_cloud` 全部正确匹配订阅且 `rviz2` 零告警。
  - `view:=rviz`（`20261201T171930Z_fa3eb123`）：scope `6774 MiB`（`MemoryHigh=6518 MiB`），峰值 `4.592 GiB`，`memory.events` 全零；`3.76 s` 加载地图、`9.77 s` `gzserver` 就绪、`12.77 s` Nav2 激活、`0.57 s` 干净退出；RViz 实拍窗口 31 fps 正常显示地图、代价地图、轮椅模型、2D 激光与 `hazard_00` 3D 风险点。
- **回归与原项目保护**：7 包全量构建通过（`1.72 s`），**210 项 pytest**、**2 项 CTest** 全部通过；只读快照 [original_after_wall_rviz_fix_20261202.json](../docs/evidence/undulating_road_20261130/original_after_wall_rviz_fix_20261202.json) 核查原工程 1,119 项文件/链接与 52 项 Git 元数据 `unchanged: true`。

### 最新图形启动命令（已默认启用墙面证据与 RViz 修正）

```bash
cd /path/to/wheelchair-demo7-undulating-nav
./scripts/run_undulating_nav.sh performance_profile:=desktop view:=both
# 仅看 RViz（更省内存）：
./scripts/run_undulating_nav.sh performance_profile:=desktop view:=rviz
```

## 2026-12-02 无效目标直接拒绝与行驶中压障原地停机

在提交 `470d1b3` 之后，为独立起伏道路导航新增目标守卫链路（Demo3 默认逻辑不变）：

- **实现机制**：
  - [goal_guard.py](../src/lidar3d_nav_adapter/lidar3d_nav_adapter/goal_guard.py) 与 [goal_guard_node.py](../src/lidar3d_nav_adapter/scripts/goal_guard_node.py) 订阅 `/global_costmap/costmap`（`publish_frequency` 提升至 `2.0 Hz`，快于 `bt_navigator` 1 Hz 重规划），并截获 RViz `2D Goal Pose` 的 `/undulating_nav/goal_pose_request`：
    1. **点击预检**：拦截超出地图、未知区、致命/内切障碍（`cost ≥ 99`）、车体朝向足迹与致命障碍重叠，以及被封闭墙隔断不可达的终点，直接拒收且不发往 `/navigate_to_pose`。
    2. **行驶中持续监控**：对于起步时超出 3D 雷达视距、行驶中靠近后才被识别出正压在碎石/浅坑上的在途目标，一旦全局代价地图将终点标为不可行，立即调用 `cancel_goal_async()` 原地刹停并取消任务，避免触发 `Spin`/`BackUp`/`Wait` 恢复循环。
    3. **界面与日志提醒**：[undulating_nav_config.py](../src/lidar3d_sim/lidar3d_sim/undulating_nav_config.py) 将 RViz `SetGoal` 接入 `/undulating_nav/goal_pose_request`、`Goal Pose` 改为显示已接受的 `/undulating_nav/accepted_goal_pose`，并添加 `Goal Guard Alert`（`/undulating_nav/goal_guard_markers`），拒绝或中途取消时在被拒点显示红圈 `X` 标记、红色引线与廊道外侧高对比度 `INVALID GOAL (...)` 提示，同时终端日志与 `/undulating_nav/goal_guard_status` 输出中文原因说明。
- **实测结果（`DISPLAY=:1` 真实 Gazebo + Nav2 + RViz 仿真）**：
  - 静态墙 `(10.0, 2.05)`、已识别 3D 碎石 `hazard_00` `(3.85, 0.20)` 与墙外 `(10.0, 2.45)` 均被立即拒收（`status=rejected`，位移 `1.2e-5 m`，零速度指令）。
  - 远处未见 3D 碗坑 `hazard_01` `(7.85, -0.45)` 起步放行后，轮椅驶至 `x = 4.17 m`（距坑 `3.68 m`）刚感知到终点压坑即触发 `canceled_invalid` 并在 `0.10 m` 内平稳停稳（最终距坑 `3.58 m`、停机速度 `0.00003 m/s`、`behavior_server` 零恢复调用）。
  - RViz 实拍确认 31 fps 下红圈 `X` 与 `INVALID GOAL (ON OBSTACLE)` 提示清晰无遮挡。
- **回归与原项目保护**：7 包构建通过，**218 项 pytest**、**2 项 CTest** 全部通过；只读快照 [original_after_goal_guard_20261202.json](../docs/evidence/undulating_road_20261130/original_after_goal_guard_20261202.json) 核查原工程 1,119 项文件/链接与 52 项 Git 元数据 `unchanged: true`。用户已确认验收通过并授权提交。
