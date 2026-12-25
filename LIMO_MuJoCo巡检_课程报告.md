# LIMO MuJoCo 地图巡检项目课程报告

**项目仓库**：https://github.com/wpc0323/embody-mujoco （分支 `feature/limo-patrol-wip`）
**上游基线**：`hyh15986793160-sys/embody-mujoco` @ `211a862`
**运行平台**：Windows + VMware Workstation 上的 Ubuntu 22.04.5（ROS 2 Humble、Gazebo Classic 11.10.2）+ Python 3.12.16 隔离虚拟环境（MuJoCo 4.2.0、CasADi 3.8.2、SciPy 1.18.1）

## 1 任务目标与完成结果

任务目标：以课程实车 LIMO 的参数建立 MuJoCo 仿真模型，通过建图获得标准占用栅格地图（`pgm+yaml`），在地图中标记巡检过程点，使 LIMO 在 MuJoCo 中沿巡检过程点完成一圈无碰撞闭环巡检。原方案阶段 2.5 仅要求借用 Gazebo/ROS 生成地图，不将 Gazebo 依赖引入 MuJoCo 主流程。第二阶段按新增需求实现：**标定点可编辑语义标签并转换为 MuJoCo 站点/元数据；网页一次选择多个节点（可按序、可重复、可循环）并同时驱动 MuJoCo 小车；每个选定目标用 A* 直接避障；针对绕柱对角线的切角风险采用直线段停走式控制+滚动安全层。**

本组完成的闭环链路：

```text
Gazebo Classic（官方四轮差速 LIMO + 10 Hz 激光）+ slam_toolbox
        │  手动遥控或固定路线自动行驶
        ▼
map_saver_cli 输出 my_map.pgm / my_map.yaml
        │  check_map.py 质量检查 → map_builder.py 转换
        ▼
ob_* 障碍 MuJoCo 场景 + GridMap2D 膨胀栅格
        │  annotate_waypoints.py 标定巡检过程点（A* 连通校验）
        ▼
maps/waypoints.yaml（5 个过程点，loop=true）
        ▼
MuJoCo：A* + 路径平滑 + MPC + 四轮差速物理步进 → 回起点停车
        │  （第二阶段扩展：指定5点 label，写入 visual site + sidecar）
        ▼
网页控制台（MuJoCo窗口同时显示）：选多个标签→有序队列/可重复/循环
        │  每个目标从实际位姿重新 direct A*
        ▼
A* 安全直线段 → 折点停稳/原地转向 stopgo + 真实动力学滚动安全层 → 到选定点驻留
```

核心实测结果：

| 验收项 | 实测结果 | 判定标准 |
|---|---|---|
| 地图质量自动检查 | **9/9 项通过（RESULT=PASS）** | 9 项全部通过 |
| 标定过程点自由性与连通性 | 5 点原始空闲、膨胀后空闲，5 段 A*（含回程）连通 | 全部通过 |
| MuJoCo 巡检完成情况 | **W1→W2→W3→W4→W5→W1，5/5 到达** | 完成一圈回起点 |
| 碰撞步数 / 重规划次数 | **0 / 0** | 无碰撞到达 |
| 最大终到位置误差 | **0.1809 m** | < 0.20 m |
| 最大终到航向误差 | **0.188°** | < 20°（项目设定容差） |
| 自动测试 `test_limo_map.py` | **11 项全部通过，用时 5.105 s** | 全部 OK |
| 第二阶段标签/队列/循环/直驱 | 虚拟机界面联调进入执行；默认 direct A* + stopgo；双窗口运行确认 | 定量长循环报告未归档，不混入原11项自动通过数 |

交付边界：**实车现场建图与实车巡检控制代码未实现**（原方案规定 MuJoCo 内部闭环、不做 ROS 2 桥接），后续实车部署需求已单独整理为待办文档 `LIMO巡检_实车部署TODO.md`。

## 2 代码实现清单与归属

### 2.1 沿用上游、未改算法接口的模块

| 模块 | 本项目使用方式 | 改动 |
|---|---|---|
| `planning/a_star.py`（`Astar`） | 用于过程点连通性检查与分段全局路径规划 | 未修改 |
| `control/mpc_casadi.py`（`MPCController`） | 局部路径跟踪，输出 `(v, w)`，CasADi + IPOPT 求解 | 未修改 |
| `env/robot.py` 中 `Robot` | 原有 `pusher` 机器人接口保留 | 未修改原类 |
| `utils/gridmap_2d.py` 中 `GridMap` | 原有从 MuJoCo geom 扫描的类保留 | 未修改原类 |
| `env/mujoco_visualization.py` | 实时仿真窗口显示 | 仅将 `mediapy` 改为可选导入，避免无录屏依赖时无法启动窗口 |

### 2.2 本组新增与实现的模块

| 文件/目录 | 功能 | 规模/关键参数 |
|---|---|---|
| `env/assets/limo/limo.xml`、`scene_template.xml` | 自写 LIMO 四轮差速 MJCF 与地图场景模板 | 0.005 s 步长，4 轮伺服+4 传感器；模板含障碍注入位点 |
| `env/robot.py`（新增 `LimoRobot`）、`env/limo_env.py` | 四轮差速控制适配、20 Hz 环境封装、GUI 实时慢放节流 | 原 `Robot` 类保留不动；`realtime_factor` 可设慢放倍率 |
| `utils/gridmap_2d.py`（新增 `GridMap2D`） | 从 SLAM 占用图像构建膨胀栅格，接口兼容 `Astar` | 原 `GridMap` 保留不动；支持世界坐标与格索引双向转换 |
| `scripts/map_builder.py` | `pgm+yaml` → MuJoCo 障碍 XML + 膨胀栅格 `.npz` | 占用格矩形合并、4 面边界盒、CLI 一条命令输出 |
| `scripts/check_map.py` | 地图质量与巡检点连通性自动检查 | 9 项硬指标、JSON 报告、退出码 0/1/2 |
| `scripts/annotate_waypoints.py` | 浏览器交互式标点、转角分类、A* 实时校验、审计存档 | 仅绑定 127.0.0.1，无额外 GUI 依赖，输出 `.audit.json` |
| `scripts/run_patrol.py` | 分段 A*、平滑、原地对准、MPC 跟踪、驻留判定、指标报告 | 支持 `--headless`、`--realtime-factor`、卡死自动重规划 |
| `gazebo_mapping/` | 项目内自包含 ROS 2 工作区：官方 `limo_description` 四驱模型 + 自写 `limo_patrol_mapping` 包（world、launch、激光插件、`auto_mapper.py`、`save_map.sh`）与 `run_mapping.py` 一键会话脚本 | 独立 colcon 工作区，不依赖旧 yolo 仓库；支持 `--auto` |
| `test_limo_map.py`、`maps/demo_map.*`、`maps/demo_waypoints.yaml` | 11 项自动验收测试与 6 m×6 m 兜底单测地图 | 11 个 unittest 用例，覆盖模型、地图转换和真实巡检 |
| `maps/my_map.*`、`maps/waypoints.*`、验收 JSON | 正式 SLAM 地图、标定点审计与巡检报告 | 已提交至分支 |
| `utils/waypoint_tags.py`（第二阶段新增） | 标签规范化、唯一性/点名冲突校验、MuJoCo site名生成 | 空白折叠、非空、≤32字符；name/label按casefold共享查找空间；旧文件回退name |
| `scripts/annotate_waypoints.py`、`scripts/map_builder.py`、`scripts/run_patrol.py`（扩展） | 标定页标签编辑/旧点载入；scene附加visual site+sidecar；报告传递labels | 载入existing只改标签；每点 `<site wp_<name>__<slug>>`、`.waypoint_tags.json`；不新增碰撞geom |
| `scripts/run_patrol_web.py`（第二阶段新增） | 双窗口网页控制台：标签按钮/输入、任务队列/重复/循环、逐目标A*直驱、stopgo控制与滚动安全层 | 默认`direct+stopgo`；`--web-driver mpc`可选；`--web-path-mode cycle`仅历史对照；HTTP仅绑定127.0.0.1:8766 |

## 3 LIMO MuJoCo 模型与控制接口实现

### 3.1 模型参数（按课程实车 URDF，非 LIMO Pro）

| 参数 | 数值 | 实现位置 |
|---|---:|---|
| 底盘质量 | 2.1557 kg | `base_link` `<inertial>` |
| 单轮质量 ×4 | 0.5000 kg | 4 个轮 body `<inertial>` |
| 整车总质量 | **4.1557 kg** | 加载后 `body_subtreemass` 实测 |
| 轴距 wheelbase | 0.200 m | 前后轮 x = ±0.10 m |
| 轮距 track | 0.140 m | 左右轮 y = ±0.07 m |
| 车轮半径 × 宽度 | 0.045 m × 0.045 m | 圆柱 geom：size = `(0.045, 0.0225)`，轴向旋转 90° 对齐 y 轴 |
| 底盘碰撞盒 | 0.13 × 0.12 × 0.10 m | box size（半尺寸）= `(0.065, 0.06, 0.05)` |
| 底盘初始高度 | 0.145998 m | `base_link` z；四轮相对 z = -0.100998 m，轮底恰在地面 z=0 |
| 物理步长 / 积分器 | 0.005 s（200 Hz） / `implicitfast` | `<option>` |
| 执行器 | 4 个 `velocity` 伺服 | `kv=5.0`，`ctrlrange=[-30, 30] rad/s` |
| 传感器 | 4 个 `jointvel` | 实时读取轮角速度 |

四轮模型不使用外部 mesh，加载 `limo.xml` 即包含 1 个自由关节底盘 + 4 个铰链车轮 + 地面与光照，未依赖官方 `limo_pro` 的 0.13 m 轮距、0.05 m 轮半径和 3 kg 底盘参数。

### 3.2 控制接口与速度映射

`LimoRobot` 保持与上游 `Robot` 相同的 `set_ctrl(v, w)`、`get_state()`（返回 `[x, y, yaw]`）、`get_pos()`、`get_yaw()`、`get_wheel_speeds()` 接口。输入 `(v, w)` 经限幅（默认 `max_v=1.0 m/s`、`max_w=1.5 rad/s`）后换算为四个轮角速度目标：

```text
ω_left  = (v - w · track / 2) / r_wheel = (v - 0.07w) / 0.045
ω_right = (v + w · track / 2) / r_wheel = (v + 0.07w) / 0.045
左前、左后轮目标 = ω_left；右前、右后轮目标 = ω_right
```

`LimoEnv` 默认控制周期 `dt=0.05 s`（20 Hz），每步执行 `frame_skip=10` 次 `mj_step`；`--headless` 全速运行，开启窗口时按 `realtime_factor` 对墙钟时间节流（默认 0.8，可设 0.5 半速，仅改变显示节奏，不改变仿真步数和控制指令）。

### 3.3 模型运动数值验证

在纯 LIMO 场景（仅地面，无 `ob_*`）中的实测数据：

| 测试 | 指令 | 结果 | 误差/稳定性指标 |
|---|---|---|---|
| 直行 2 m | `v=0.25 m/s, w=0` | 7.995 s 到达 x=2.00067 m | x 误差 **+0.67 mm**，横向偏移 y ≈ 0，航向偏差 0.000°，最大高度起伏 2.24 mm；稳态实测轮速 5.554 rad/s（目标 5.556 rad/s） |
| 原地左转 90° | `v=0, w=0.4 rad/s` | 18.665 s 完成 | 实际转角 **90.012°**，误差 **0.012°**，车身最大倾斜角 <0.1° |

实测同时反映出四轮滑移转向的非线性：w=0.4 rad/s 对应理论差速轮速目标 ±0.622 rad/s，而实际稳态轮速仅约 ±0.495 rad/s（滑移损失约 20%）。因此该模型在转角处若直接依赖纯跟踪航向反馈，低速收敛较慢，巡检控制器需要针对这一特性设置对准与停车参数（见第 7 节）。

## 4 建图实现与实测数据（Gazebo + SLAM）

### 4.1 项目内自包含的建图工作区

初期课程资料中的 `~/yolo-ros` 与官方 `limo_car` 未在虚拟机中保留；先克隆恢复并验证后，为避免主项目依赖其他课程仓库，最终将全部建图资源迁入 `embody-mujoco/gazebo_mapping/`：

- **官方模型**：嵌入官方 `agilexrobotics/limo_ros2`（humble）的 `limo_description`，直接使用 `urdf/limo_four_diff.xacro` 四轮差速模型（`libgazebo_ros_diff_drive.so` 配置 `num_wheel_pairs=2`，同时驱动前左、前右、后左、后右四个车轮）。仅删除官方文件中的 `odom:=/odometry` 重映射，使里程计话题统一为 `/odom`。
- **官方激光配置**：120 线水平扫描、更新频率 10 Hz、量程 0.3–15 m、高斯噪声标准差 0.01 m；模型自带 `/imu/data`。
- **自写场地 `patrol_world.world`**：8 m × 8 m 封闭区域，围墙高 0.8 m、厚 0.15 m，中心坐标 `x,y=±4.0 m`；内部包含一条连接南墙的竖直隔墙（x=-1.5 m，顶端 y=+0.30 m）、一条连接西墙的水平隔墙（y=2.5 m，末端 x=-0.80 m）以及 0.8 m × 1.2 m 的中央矩形柱（中心 (1.3, 0)）。两个门洞净宽均大于 2 m，全部墙体和障碍均为内联 SDF box，不联网拉取模型。
- **建图启动 `mapping_sim.launch.py`**：按 RSP（发布含激光插件的 `robot_description`）→ Gazebo（固定 `gui:=false`，VMware 下不开 `gzclient`）→ `spawn_entity.py`（退出后）→ `slam_toolbox`（`online_async_launch.py`）顺序启动；不启动 `gesture_commander`、fake 手势节点和实车驱动 `limo_base`。运行时核验节点列表仅包含 `/diff_drive`、`/gazebo`、`/gazebo_ros_ray_sensor`（或官方插件名）、`/joint_state_pub`、`/robot_state_publisher`、`/slam_toolbox`、RViz 等预期节点。

### 4.2 手动建图流程

1. 在系统 Python 3.10 环境编译：`source /opt/ros/humble/setup.bash` 后在 `gazebo_mapping/ros_ws` 执行 `colcon build --symlink-install`（不在 MuJoCo 的 Python 3.12 `.venv` 中编译 ROS 包）。
2. 执行 `python3 gazebo_mapping/run_mapping.py --out maps/my_map`（不加 `--auto`）。脚本清理残留 `gzserver/gzclient`、启动仿真与 SLAM、等待 `/map` 出现后自动打开 `teleop_twist_keyboard` 遥操作窗口（也可手动启动）。
3. 人工遥控走完全部区域：先按 `z` 降速，`i` 前进、`,` 后退、`j` 左转、`l` 右转、`k` 停车；参考走线覆盖南侧外圈、东侧外圈、上方通道、左上与左下两个内室，最后回到原点 `(0,0)` 附近闭合。
4. 在原终端按 Enter：脚本向 `/cmd_vel` 发送一次零速，在 `slam_toolbox` 仍运行期间调用 `nav2_map_server/map_saver_cli` 保存 `pgm+yaml`，随后关闭 launch/Gazebo，并调用项目 `.venv` 中的 `map_builder.py` 生成 MuJoCo 场景和膨胀栅格。
5. `save_map.sh` 校验两文件非空，并将 YAML 中的 `image` 字段重写为相对文件名（如 `my_map.pgm`），保证地图对移动到其他目录后仍可用。

### 4.3 固定路线自动司机（`auto_mapper`）实现与迭代数据

手动建图之外，实现了可选的自动行驶模式（`run_mapping.py --auto`），用 `/odom` 闭环沿 `config/arena_tour.yaml` 的 11 个世界坐标过程点行驶。控制律为分段“原地旋转对准方位角（容差 5°）→ 直线行驶并按航向误差修正 `angular.z` → 按 `0.72·距离` 减速至 0.26 m/s 上限 → 距目标 ≤0.085 m 停稳 0.45 s”，最高角速度 0.50 rad/s。11 点覆盖路线总几何长度 **36.66 m**，各段与最近墙体的最小几何净距 **0.597 m**（对应车辆外接圆半径约 0.172 m，余量充足）。

自动司机参数：`heading_gain=1.15`、`drive_heading_gain=1.05`、驱动航向修正上限 `0.24 rad/s`、航向重新对准阈值 `18°`、总时间上限 `480 s`。实测经历了三次迭代，每次均保留了可核查数据：

| 阶段 | 模型/软件状态 | 自动司机运行结果 | 暴露问题与处理 |
|---|---|---|---|
| ① 初期自建 Gazebo 模型（仅后轮驱动、前轮 μ=0.3 被动拖拽） | 路线时限 300 s，超时直接报错关闭 Gazebo | 300 s 时到达 **8/11**，继续行至第 9 点在 t=298.0 s 距目标仍差 0.19 m，`max_total_time` 超时 | 仅后轮差速导致原地转极慢（单段转向需 10–12 s）；超时未保存导致内存中的 `/map` 丢失 |
| ② 部分保存与退出逻辑修复后，再换官方四驱模型 | 四驱模型，路线时限提至 480 s | **324.6 s 完成 11/11**，`AUTO_MAPPER_DONE success=True ... reason=route_complete`（第 11 点实测 `x=0.037, y=0.076, yaw=-93.1°, dist=0.083 m`） | 节点在定时器回调内调用 `rclpy.shutdown()` 导致进程退出码非 0，被外层误判为失败并保存为 `_partial`；该 `_partial` 地图本身通过质量检查，后续被提升为正式地图 |
| ③ 正常退出修复后最终复跑 | 改为 `spin_once` 循环检测完成标志，显式返回状态码 | 正常退出码 **0**，自动输出 `my_map_auto.pgm/.yaml`，自动调用质量检查输出 **`QUALITY=PASS`** | 自动建图完整链路闭环 |

时间维度对比数据：四驱模型下自动司机完成 11 点的实测单点到达时间为 28.7 s、58.9 s、100.8 s、141.4 s、170.9 s、189.2 s、213.7 s、248.1 s、284.4 s、308.4 s、324.1 s，比仅后轮驱动模型在 300 s 时第 9 点尚未到达显著改善。

## 5 地图转换与质量检查实现及结果

### 5.1 坐标与栅格转换（`map_builder.py` + `GridMap2D`）

按 ROS `map_server` 规则解析 `negate`、`occupied_thresh`、`free_thresh`：

```text
occupancy_prob = pixel / 255                (negate = 1)
               = (255 - pixel) / 255        (negate = 0)
标签：p > occupied_thresh → 1（占用）；p < free_thresh → 0（空闲）；其余 → -1（未知）
```

世界坐标换算（避免最常见的 y 轴翻转错误）：

```text
x = origin_x + col · resolution
y = origin_y + (H - 1 - row) · resolution
```

`GridMap2D` 内部数组翻转为第 0 行对应南侧（y 最小），供 `Astar` 使用 `(row, col)` 索引；未知格 `-1` 在规划中保守视为占用，但不生成实体碰撞盒。碰撞转换将占用格贪心合并为最大矩形并写成名为 `ob_*` 的 MuJoCo `box` geom（墙高 0.8 m，厚度最小 0.10 m 防穿透），外加四面 `ob_boundary_*` 边界盒。规划安全膨胀半径为：

```text
R_inflate = robot_radius + margin + 0.5·resolution
          = 0.18 + 0.04 + 0.5·0.05 = 0.245 m
```

（半格 0.025 m 补偿欧氏距离变换按格中心计算带来的半格偏差；边界外额外加四面墙。）

### 5.2 地图质量自动验收（`check_map.py`）

检查指标与默认 `patrol_world` profile 的实测值（正式地图 `maps/my_map.yaml`）：

| 指标 | 实测值 | 阈值 | 结果 |
|---|---:|---|---|
| 栅格尺寸 H × W | 160 × 159（25,440 格） | 非空且可解析 | PASS |
| 分辨率 / 原点 | 0.05 m/格 / `[-3.96, -3.99, 0]` | 有限且非旋转 | PASS |
| 空闲 / 占用 / 未知格数 | 24,181 / 1,259 / 0 | — | — |
| 已知区域比例 | 1.000 | ≥ 0.35 | PASS |
| 空闲面积比例 | 0.9505 | ≥ 0.20 | PASS |
| 占用碎点噪声比例（<8 像素连通块） | 0.0365（约 46 格） | ≤ 0.20 | PASS |
| 最大自由连通区边界被墙闭合比例 | 0.9577 | ≥ 0.85 | PASS |
| 场地内部期望区域已知覆盖率 | 1.000 | ≥ 0.90 | PASS |
| 四面外墙表面命中率（南/北/西/东） | 1.000 / 1.000 / 1.000 / 1.000 | 各 ≥ 0.80 | PASS |
| 两条内隔墙表面命中率 | 1.000 / 1.000 | 各 ≥ 0.65 | PASS |
| 中央柱四个侧面命中率 | 1.000 × 4 | 各 ≥ 0.65 | PASS |
| 巡检点原始自由、膨胀后自由及 A* 连通 | 5/5 通过 | 全部通过 | PASS |

膨胀后的栅格规模与物理场景对应数据：

- 安全膨胀前空闲格 24,181，膨胀后保留空闲格 **19,018**（保留原空闲区域的 **78.65%**），剩余 5,163 格为障碍或膨胀禁区。
- 1,259 个占用格经矩形合并为 **263 个障碍矩形**，加 4 个边界盒共 **267 个 `ob_*` geom**（几何体数量比逐格建模减少 78.8%），场景物理尺寸 `7.95 m × 8.00 m`。

![地图质量检查 9 项全部通过](images/quality_pass.png)

## 6 关键点标定工具实现与标定结果

### 6.1 实现方式与校验规则（`annotate_waypoints.py`）

为免依赖 tkinter 或 Qt 桌面窗口，脚本在 `127.0.0.1`（端口默认 8765）启动本地 HTTP 服务并自动打开浏览器 Canvas 页面，实现“人工点选 + 自动转角分类 + 自动 A* 校验”：

- **显示与坐标**：北朝上显示原始占用层（白空闲、黑占用、青灰未知）与安全膨胀禁区（粉红），坐标轴直接标注 `map` 世界坐标；点击位置经 `x = origin_x + col·resolution` 逆变换写入世界坐标。
- **点选与吸附**：左键按顺序添加点。点在安全格内吸附到该格中心（位移 ≤ 半格 0.025 m）；点在占用/膨胀禁区时，仅在 `--snap-radius`（默认 0.12 m）半径内搜索距离最近的空闲格，超出半径拒绝并提示原因，不允许进入占用格。
- **即时连通校验**：每加一个点，立即检查“上一个点 → 新点”A* 可达性；开启 `loop` 时同时检查“新点 → 起点 W1”可达性，任一失败则不写入点列表。
- **转角分类**：第 1 点 `kind=start`；后续点根据前后两段位移方向夹角分类：

  ```text
  θ_in  = atan2(y_i - y_{i-1}, x_i - x_{i-1})
  θ_out = atan2(y_{i+1} - y_i,   x_{i+1} - x_i)
  turn_deg = |wrap(θ_out - θ_in)|（角度制）
  turn_deg ≥ turn_threshold_deg（默认 30°） → kind=turn，否则 kind=pass
  ```

- **交互与保存**：撤销（Z/Backspace）、清空（C）、保存（S）。保存时服务端再次全量校验所有点均在原始空闲且膨胀后空闲、相邻段及 loop 回程 A* 全部连通；通过则写出 `waypoints.yaml` 与 `.audit.json`（记录每点净距、转角与各段路径），保存成功后服务自动退出。
- 项目约定：每个标记点都是 `run_patrol` 的到达与驻留过程点；`kind` 作为元数据保存在 YAML 中供复核，不减少实际到达点数。

### 6.2 本次标定结果（`maps/waypoints.yaml`）

在正式地图上绕中央柱外圈标定 5 个点（点击过程单次吸附位移均为 0.025 m）：

| 点 | 名称/类型 | x (m) | y (m) | 转角 turn_deg | 膨胀后净距 (m) | 下一段 A* 长度 (m) / 点数 / 搜索节点 |
|---|---|---:|---:|---:|---:|---|
| 1 | W1 / start | 2.415 | 0.135 | — | 0.450 | W1→W2：1.471 m / 30 点 / 29 节点 |
| 2 | W2 / turn | 2.465 | 1.585 | 93.14° | 0.993 | W2→W3：2.471 m / 50 点 / 49 节点 |
| 3 | W3 / turn | 0.015 | 1.535 | 89.61° | 0.990 | W3→W4：3.721 m / 75 点 / 74 节点 |
| 4 | W4 / turn | 0.065 | -2.165 | 94.09° | 1.250 | W4→W5：2.433 m / 48 点 / 47 节点 |
| 5 | W5 / turn | 2.415 | -1.965 | 85.14° | 1.300 | W5→W1（loop 回程）：2.100 m / 43 点 / 42 节点 |

A* 规划长度合计 **12.195 m**，扩展搜索节点合计 **241 个**，5 段全部连通且路线全部位于膨胀安全区内。

![SLAM 地图、安全膨胀与 A* 分段路径](images/map_astar_waypoints.png)

## 7 MuJoCo 巡检闭环实现与跟踪数据

### 7.1 分段规划、平滑与控制参数

`run_patrol.py` 读取地图与 waypoints 后，自动完成 `map_builder` 场景构建与 `LimoEnv` 初始化，W1 作为仿真初始位置（`env.reset` 设置 `(x, y, yaw)`，初始 yaw 取第一段参考路径切向），随后按 `W1→W2→…→W5→W1` 顺序执行 5 段。

每段处理流程与参数：

1. **A* 搜索栅格**：为避免圆角贴着膨胀边界，搜索时使用 `robot_radius` 额外加 `curve_clearance=0.06 m` 的栅格（`padded`）；若起终点在该栅格不可行则回退到基础栅格。最终轨迹稠密采样点仍按基础 0.245 m 膨胀栅格逐点验证。
2. **折线压缩与圆角平滑**：对 A* 路径做视线可达直线压缩（线段采样点全部落在膨胀空闲格才接受），消除网格阶梯锯齿；再对转角用切线连续二次 Bézier 曲线局部圆角，候选截断半径依次为 `0.60, 0.50, 0.40, 0.30, 0.22, 0.15, 0.09, 0.05 m`，取满足全点膨胀校验的最大半径；若 B 样条插值（仓库原有 `interpolate_path`）能通过全部膨胀校验则优先使用，本次 5 段均采用 `rounded_bezier_0.60`。曲线按弧长 0.02 m 重采样生成参考点与切向航向。
3. **段前原地航向对准**：LIMO 四轮滑移转向在低速下存在死区，且前段终点航向与下一段初始切向可能相差约 90°，故每段前用限幅角速度命令做原地对准（阈值 ±3°、上限 1.2 rad/s、超时 20 s），对准结束后由 MPC 跟踪路径。
4. **MPC 参数**（调用原有 `MPCController`，每段新建实例）：

| 参数 | 数值 |
|---|---|
| 预测时域 horizon / 步长 dt | 14 / 0.05 s（20 Hz） |
| 参考线速度 `speed_ref` | 0.24 m/s |
| MPC 控制限幅 `max_v / max_w` | 0.25 m/s / 1.20 rad/s |
| 状态权重 Q | diag(20, 20, 4.0) |
| 控制权重 R | diag(0.1, 0.1) |
| 线速度/角速度指令增益 | `v_gain=1.0`，`w_gain=1.0`（`w_boost=0`，无额外偏置） |

5. **到点与驻留双阈值**：以 `dist ≤ arrival_radius`（0.18 m）且 `|航向误差| ≤ 20°` 作为触发刹车的条件；随后连续 0.6 s 下发 `(0, 0)` 驻留制动；驻留结束后以 `acceptance_radius=0.195 m`（仍满足 <0.20 m 要求）复核最终位置误差。这样将制动触发与停车后验收分开，避免几毫米惯性滑行造成误判。

### 7.2 正式巡检实测数据（`reports/patrol_run.json`）

| 段 | A* 原始点数 / 扩展节点 | 平滑参考长度 (m) / 参考点数 | 原地对准时间 (s)（残余角误差） | MPC 跟踪时间 (s) | 本段总时间含 0.6 s 驻留 (s) | 终到误差 (m) | 终到航向误差 | 碰撞步数 / 重规划 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| W1→W2 | 30 / 29 | 1.451 / 74 | 0（无需对准） | 5.10 | 5.70 | 0.1768 | -0.00° | 0 / 0 |
| W2→W3 | 50 / 49 | 2.447 / 124 | 6.10（+2.92°） | 9.10 | 15.80 | 0.1774 | +0.18° | 0 / 0 |
| W3→W4 | 75 / 74 | 3.697 / 186 | 6.25（+2.79°） | 14.10 | 20.95 | 0.1741 | +0.06° | 0 / 0 |
| W4→W5 | 48 / 47 | 2.345 / 119 | 6.35（+2.85°） | 8.70 | 15.65 | 0.1726 | +0.19° | 0 / 0 |
| W5→W1 | 43 / 42 | 2.113 / 107 | 5.80（+2.92°） | 7.75 | 14.15 | 0.1809 | +0.19° | 0 / 0 |
| **合计/最大** | **246 原始点 / 241 搜索节点** | **12.053 m / 610 点** | **24.50** | **44.75** | **72.25** | **最大 0.1809** | **最大 0.188°** | **0 / 0** |

时间与步数核对：

- 原地对准 24.50 s + MPC 跟踪 44.75 s = 69.25 s 行驶段总时间，加 5 次驻留共 3.00 s = **72.25 s** 总仿真时间，与报告 `actual_service_time_s=69.25`、`total_sim_time_s=72.25` 完全一致。
- 对应控制步数 **1,445 步**（72.25 / 0.05 s），物理步数 **14,450 步**（72.25 / 0.005 s）。
- Headless 完整运行墙钟耗时 **3.775 s**（平均约 **19.1 倍实时速度**），说明无窗口模式计算开销极低。
- 最终停稳位置 `(2.4045, -0.0456)`，与起点 W1 `(2.415, 0.135)` 的平面距离为 0.1809 m；航向 1.492 rad（85.5°），与最终参考航向 1.489 rad 相差 0.19°。

![各段耗时分解与终到位置误差](images/patrol_metrics.png)

![MuJoCo 窗口中的 LIMO 巡检世界与小车](images/mujoco_running.png)

GUI 模式可去掉 `--headless` 并设置 `--realtime-factor 0.5` 半速播放，窗口中绿色圆球为过程点、蓝色标记为当前段规划轨迹、红色轨迹为小车实际行走路径。

## 8 自动测试与一键复现

### 8.1 `test_limo_map.py` 测试覆盖与结果

| 测试类 | 测试用例数 | 具体断言内容 | 结果 |
|---|---:|---|---|
| `TestLimoModelAndMotion` | 5 | ① 质量 2.1557/0.5/4.1557 kg、轮位 ±0.10/±0.07、尺寸、4 执行器/4 jointvel；② 四轮速度映射符号与限幅；③ 直行 2 m 误差 <5 cm、不偏离/翻车；④ 25 s 内原地转 90°、倾角限制、左右轮速符号；⑤ `LimoEnv` 20 Hz 控制周期 | 5/5 ok |
| `TestMapConversionAndAlignment` | 4 | ① demo 地图 9 个已知世界坐标点（占用与上下不对称镜像点，专测 y 翻转）；② 膨胀半径 0.245 m 与膨胀后点安全；③ demo 三段+回程 A* 连通且不越界；④ 生成场景矩形数（demo 8 个合并块+4 边界=12 个 `ob_*`）、box 半尺寸/高度与占用坐标一致 | 4/4 ok |
| `TestRealMapAndPatrol` | 2 | ① 真实 `my_map` 调用 `check_map.py` 通过 9/9；② 调用 `run_patrol.py --headless` 实跑 5 点闭环，断言成功、0 碰撞、0 重规划、顺序正确、误差 <0.20 m、航向误差 ≤20°、膨胀半径 0.245 m | 2/2 ok |

实测输出：`Ran 11 tests in 5.105s — OK`（在 Python 3.12.16 与 MuJoCo 4.2.0 环境下测试）。测试过程中曾借此定位并修复了手画 `demo_map.pgm` 写入 PGM 时未按顶部行翻转导致内部隔墙上下镜像的 bug，以及刹车驻留后误差略超触发半径的判定问题。

![11 项自动测试全部通过](images/tests_pass.png)

### 8.2 复现命令

```bash
cd ~/embody-mujoco

# 1. 11 项自动验收测试（含真实地图 headless 闭环）
.venv/bin/python -m unittest -v test_limo_map.py

# 2. 地图质量检查
.venv/bin/python scripts/check_map.py \
  --map maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --json-out reports/my_map_with_waypoints_quality.json

# 3. MuJoCo 巡检（无窗口快速指标）
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --headless

# 4. MuJoCo 窗口巡检（0.5 倍速播放）
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --realtime-factor 0.5 --report reports/patrol_gui.json

# 5. 重新建图（手动）与重新标点
python3 gazebo_mapping/run_mapping.py --out maps/my_map        # 在系统 Python 3.10 下运行
.venv/bin/python scripts/annotate_waypoints.py --map maps/my_map.yaml --out maps/waypoints.yaml
```

## 9 第二阶段扩展：标签、网页多节点循环控制与直驱避障

### 9.1 标定点标签数据与实现结果

每个巡检点保留内部稳定 `name`（W1–W5，用于顺序、日志、报告和兼容原路线），新增用户可编辑 `label`。实际虚拟机标定结果：

| 点名 | 标签 | x (m) | y (m) | 类型 | 膨胀后净距(m) |
|---|---|---:|---:|---|---:|
| W1 | home | 2.415 | 0.135 | start | 0.450 |
| W2 | fly | 2.465 | 1.585 | turn(93.14°) | 0.9925 |
| W3 | 2333 | 0.015 | 1.535 | turn(89.61°) | 0.9899 |
| W4 | wd1 | 0.065 | -2.165 | turn(94.09°) | 1.250 |
| W5 | W5 | 2.415 | -1.965 | turn(85.14°) | 1.300 |

实现规则：标签折叠多余空白、非空、≤32字符；按 `casefold()` 不区分大小写唯一，并与所有点名共享查询名（其他点的label不能与W1等冲突）；旧YAML没有label时回退点名。标定页每行新增输入框，按Enter/失焦发 `POST /api/set_label {name,label}`；服务端锁内校验，空值400、重复或点名冲突409，已保存禁止再改；`--load-existing`读取既有 `waypoints.yaml` 后再编辑，5点无需重新标坐标。保存时全量复验标签、自由/膨胀安全和所有A*路径，再写带label的YAML与 `.audit.json`。

### 9.2 标签写入 MuJoCo：site 与 sidecar

- 生成场景时追加5个纯视觉 `<site>`，如 `wp_W1__home`、`wp_W2__fly`、`wp_W3__2333`、`wp_W4__wd1`、`wp_W5__W5`；位置 `(x,y,0.040)`，球半径参数0.032，半透明绿色，`group=1`。
- 选择site而不是碰撞geom：site无质量、惯量和接触，障碍仍为267个 `ob_*` 物理几何体，已验证的碰撞/动力学不改变；需查标签时 MuJoCo `mj_name2id(model, mjOBJ_SITE, name)` 能解析5个站点。
- 因site名对标点/空白规范成下划线，另生成 `<scene>.waypoint_tags.json`（schema `limo.waypoint_tags.v1`），逐点保留 `index,name,label,x,y,site`，中文原标签也可读；`build_scene`统计 `waypoint_sites=5`，报告scene与顶层 `waypoint_labels`保留5项。

### 9.3 网页控制台与任务队列/循环状态机

- **双窗口结构**：主线程唯一推进MuJoCo `LimoEnv`并刷新 `MujocoViewer`；后台 `ThreadingHTTPServer` 仅处理HTTP与状态快照，绑定 `127.0.0.1:8766`（占用自动+1），默认自动开浏览器；无窗口自动测试显式传`--headless`。`RLock+Condition`保护共享状态，所有请求带递增 `revision`，主线程看到新版本即 `supersedes` 旧任务，避免并发指令同时控车。
- **接口**：`GET /api/state`；`POST /api/mission {targets:[标签或点名...],loop:bool}`，兼容`/api/goto {query}`；`POST /api/stop`、`/api/shutdown`。每项通过 `find_waypoint`按name或label不区分大小写解析；允许1–50项、重复保留。
- **任务状态机**：`queued → running`（执行一次）或 `looping`（循环）；每个选定目标 `completed_targets+1`，每个实际导航段 `completed_legs+1`；一次任务到齐后`completed/arrived`停最后目标。`loop=true`时队列末项到达后 `cycles+1`、`target_index=0`，从实际位置立即对第一项重新规划，如此`A→B→A→B…`直到停止。`--max-cycles N`仅作自动回归上限，正常网页不设上限。
- **为什么不经过未轮入节点**：默认 `--web-path-mode direct`，每目标从当前真实位姿独立A*；A*中间格只是障碍绕行几何点，不写标签、不计入`history`、不增加目标计数。曾保留的`--web-path-mode cycle`只是历史对比选项，不作为正常使用。
- **交互效果**：页面左地图显示SLAM图/起点绿点/转弯橙点/目标蓝环/小车红箭头；右侧状态/进度/结果/历史。标签按钮或输入只追加队列，可重复点击、每项“移除”、可清空；点“开始任务”才提交；点“立即停止”在下一控制周期零速并将任务标`stopped`，队列仍保留，可重新执行。

### 9.4 任意选定节点直驱：A*避障与停走式控制

**过程与原因（实际调试数据）**：

| 阶段 | 配置 | W4→W2实测 | 结论 |
|---|---|---|---|
| 连续MPC+安全层 | `direct` + 默认MPC + `RolloutSafetyGuard`，虚拟机`36ca988` | W4到达：误差0.173256 m，碰撞0，重规划1，累计30.85 s；随后W2失败：碰撞0但`replans=5`，距目标2.5503 m，累计68.65 s | 安全层把碰撞拦成0，但连续弯道反复拦停/重规划卡住，不满足任意对角目标 |
| 最终默认 | `direct` + `stopgo` + 安全层，`66b234e` 后版本 | 虚拟机双窗口联调进入循环任务并运行正常（操作者确认）；未回传最终长循环JSON数值 | 采用停走式从源头避免带速度切内角；不把界面确认当作新增自动量化通过 |

**实现**：每个目标从实际位姿调用A*（当前点在加0.06 m余量栅格则从padded搜，否则回退基础0.245 m膨胀栅格）；`_shortcut_path`用视线采样压缩为安全直线段与几何折点。默认 `--web-driver stopgo` 逐段控制：

| 环节 | 控制/参数 |
|---|---|
| 折点类型 | A*+视线捷径几何点；不是未入队标签，不计入队列/目标到达统计 |
| 段前/大偏差对准 | 航向误差>`max(pivot_tol+6°,12°)`时 `v=0`，`w=sign(err)·min(0.90, pivot_min_w+pivot_kp·|err|)` |
| 直线跟踪 | `v=min(speed0.24, max(0.080, 1.05·dist))`，`w=clip(2.0·wrap(bearing−yaw), ±0.75 rad/s)` |
| 到几何折点/最终点 | 中间tol=0.030 m；最终tol=0.18 m后零速驻留0.6 s，按终到≤0.195 m且航向≤20°验收 |
| 卡死/超时 | 4 s内目标距离减少不足0.012 m记无进展；从当前位置重规划，最多4次；任务段时限100 s |
| 可选旧驱动 | `--web-driver mpc`保留连续MPC实验；`cycle`保留历史对照，均非默认 |

**滚动安全层**（默认开，`--no-rollout-guard`仅调试）：每周期把真实MuJoCo状态 `mj_copyData`到影子`MjData`；直行用候选`(v,w)`推进6个控制步=0.30 s、原地转向前检查4步=0.20 s，每控制步含10个5 ms物理子步；预测中出现`ob_*`接触或中心超出基础0.245 m膨胀空闲区即判候选不安全。直行候选先按速度比0.65→0.40→0.20降速重验；仍不安全改零前进试目标转向/零速；每次触发计入`safety_guard_events`。此层使用真实四轮滑移/摩擦动力学，是异常兜底；正常输出应主要由停走直线控制保证。

### 9.5 第二阶段复现入口与验证口径

```bash
# 已有五点只改标签（旧文件可载入）
.venv/bin/python scripts/annotate_waypoints.py --map maps/my_map.yaml --out maps/waypoints.yaml --load-existing

# 单独验证标签→MuJoCo：生成含5个site的场景与sidecar
.venv/bin/python scripts/map_builder.py --map maps/my_map.yaml --waypoints maps/waypoints.yaml --out maps/generated/my_map_labeled_scene.xml

# 双窗口交互（默认direct + stopgo + guard；不要加--headless）
.venv/bin/python scripts/run_patrol_web.py --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --realtime-factor 0.8

# 无窗口自动回归样式：只跑队列W4、W2，循环2轮后退出
.venv/bin/python scripts/run_patrol_web.py --headless --no-browser --quiet --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --sequence W4 W2 --sequence-loop --max-cycles 2 --report reports/web_loop_selected_only.json
```

验证口径：原11项 `unittest` 仍全部通过，覆盖第一阶段模型、地图转换、真实整圈；标签读写/唯一性拒绝、5个MuJoCo站点/JSON、网页+MuJoCo双显、队列循环派发已实际运行确认。`run_patrol_web.py --headless --sequence...`生成JSON供量化跟踪；在最终完整JSON归档前，本报告不虚构新增场景的成功次数/用时，也不将旧11项通过数改写为更多项。完整设计理由与选型见 [LIMO巡检_方法算法与工具说明.md](LIMO巡检_方法算法与工具说明.md)，按功能简版见 [LIMO巡检_方法与工具简述.md](LIMO巡检_方法与工具简述.md)。

## 10 未完成项与使用边界

1. **实车闭环未做**：当前 `run_patrol.py` 通过 MuJoCo `data.qpos/ctrl` 读写状态与电机指令，不能直接运行在实车上。实车应用需新增订阅 `/odom`、发布 `/cmd_vel` 的独立 ROS 节点后端，并在发车前用 `ros2 topic echo /limo_status --once --field motion_mode` 确认固件处于 `MODE_FOUR_DIFF`（0）。官方驱动协议定义了三种有效运动模式（四差速 `0x00`、阿克曼 `0x01`、全向 `0x02`），若实车处于阿克曼模式（1），不能直接使用本项目的原地差速转向控制。
2. **自动建图适用场景有限**：`--auto` 的 `auto_mapper` 是沿固定 YAML 路线的里程计闭环跟踪器，不为未知地图寻找未知边界（frontier）。当前场地已实测完成（324.6 s、11/11）；更换陌生场地时需人工提供该场地的路线 YAML，或使用已实现的**手动遥控建图**流程。
3. **仿真参数迁移限制**：MuJoCo 中底盘速度伺服模型直行误差达毫米级，而实车差速转向受轮胎摩擦死区与电流限制影响明显，模型中的控制器增益、`max_w=1.2 rad/s`、对准参数和 0.195 m 验收阈值在实车使用前应做低速标定。具体实车合并参考官方 `limo_ros2` 的 `limo_base.launch.py`，已记录在 `LIMO巡检_实车部署TODO.md`。
4. **网页交互自动测试覆盖边界**：新增标签/网页队列/循环/停走式目前有虚拟机GUI联调及 `--sequence ... [--sequence-loop --max-cycles N] --report` 无窗口回归入口，尚未全部写成 `unittest` 断言；原11项自动测试只代表第一阶段固定巡检。最终版长时循环的数值报告应另外保存归档后引用。
5. **停走式性能取舍**：`stopgo` 为任意对角目标的安全性牺牲速度，在每段几何折点停车/原地转向会增加总时间；它仅用于 `run_patrol_web.py` 的默认直驱，不替换正式固定圈已验证的连续MPC方案。
6. **实车迁移限制不变**：标签/YAML/site元数据/网页任务逻辑可移植，但停走控制参数、最小速度、安全层滚动指标均在MuJoCo验证；实车仍须确认 `MODE_FOUR_DIFF`、完成电机/轮胎/刹停标定和独立急停，不宣称直接可跑。
