# LIMO MuJoCo 巡检项目：方法、算法与工具说明

配套阅读：[任务报告（做了什么、结果数据）](LIMO巡检_任务报告.md)  
本文说明项目实际使用到的工具、方法与算法：**是什么、为什么选它、在本项目中怎么用**。未采用的方案不混入实现说明。

## 1 工具链总览

| 层级 | 工具/库 | 用途 | 为什么用它 | 本项目如何使用 |
|---|---|---|---|---|
| 开发与版本 | Git、GitHub fork、分支 `feature/limo-patrol-wip` | 版本管理、交付与复现 | 不污染队友上游 `main`；保护原始项目 | 从基线 `211a862` 拉分支；提交代码、报告、地图、JSON 报告和截图；虚拟机用 PAT 推送 |
| 运行载体 | VMware Workstation、Ubuntu 22.04.5（Xorg） | 项目开发与仿真环境 | 课程既有 Linux/ROS 环境；Xorg 支持 RViz 与 MuJoCo GLFW | 所有 ROS、Gazebo、RViz 与 MuJoCo 在虚拟机中运行 |
| 隔离 Python 环境 | `uv venv` + Python 3.12.16 | MuJoCo/规划/控制/测试依赖 | 上游 `pyproject.toml` 要求 ≥3.12；避免污染 ROS 的系统 Python 3.10 | `.venv` 只装核心包：MuJoCo 4.2.0、CasADi 3.8.2、NumPy 2.5.5、SciPy 1.18.1、Matplotlib、PyYAML、Pillow、imageio 等，不装全量 CUDA/PyTorch |
| 机器人物理引擎 | MuJoCo 4.2.0 | LIMO 动力学、接触、轮速伺服、传感器与可视化 | 原生支持自由关节/铰链/速度执行器，CPU 快，可无窗口自动化；项目原有规划和控制器栈 | `env/assets/limo/limo.xml` 定义模型；`mj_step` 以 5 ms 步进；`LimoEnv` 20 Hz 帧跳过；headless 指标与 GUI `MujocoViewer` |
| 数值计算 | NumPy、SciPy | 矩阵/几何/距离变换/滤波/连通域 | 与原项目依赖一致，足够处理栅格与轨迹 | NumPy 处理位姿、权重、数组；SciPy `distance_transform_edt` 做欧氏安全膨胀、`gaussian_filter1d` 平滑曲率、`ndimage.label/binary_dilation` 做质量检查 |
| 优化求解 | CasADi + IPOPT（`control/mpc_casadi.py`） | 模型预测控制 MPC | 上游已实现并验证的接口，无需另写控制器 | `MPCController` 每 0.05 s 解一次稀疏非线性优化，输出首个 `(v,w)` 控制量；参数按 LIMO 调整 |
| 配置/图像 | PyYAML、Pillow | 读地图/航点 YAML、PGM 占用图、生成图表 | ROS 地图与航点配置天然 YAML；PGM 为8位灰度 | `map_builder.py` 解析 `map_server` 字段；`annotate_waypoints.py` 读地图显示；报告用 Matplotlib 出图 |
| ROS 2 | Humble + `colcon` + `ament` + `xacro` + `robot_state_publisher`（RSP） | 地图生产与消息框架 | 课程环境既有；`slam_toolbox`/Gazebo 生态在 ROS 2 下最成熟 | `gazebo_mapping/ros_ws` 独立 colcon 工作区；用系统 Python 3.10 编译运行，与 MuJoCo `.venv` 隔离 |
| Gazebo | Gazebo Classic 11.10.2、`gazebo_ros`、官方 `limo_description` | 生成“真实采样”的二维 SLAM 地图 | 提供物理传感器/里程计插件；`slam_toolbox` 可直接消费 `/scan`、`/odom` | 官方四轮差速 xacro + `libgazebo_ros_diff_drive.so` 驱动四轮；官方激光 ray 插件 10 Hz 输出 `/scan`；VMware 中 `gui:=false` 不开 `gzclient`，只看 RViz |
| SLAM | `slam_toolbox`（online async） | 建 2D 占用栅格 `/map` | ROS 2 标准在线异步 SLAM，直接支持 `/scan` + `/odom` | 启动于 spawn 成功之后；手操或自动司机走一圈后在线建图；无需改算法 |
| 栅格保存 | `nav2_map_server/map_saver_cli` + `save_map.sh` | 把内存 `/map` 序列化为 `pgm+yaml` | ROS 标准地图格式，`map_builder.py` 可直接解析 | SLAM 在线时调用，设 10 s 超时；校验文件非空并把 YAML `image` 规范成相对文件名 |
| 手动遥控 | `teleop_twist_keyboard` | 人工开 Gazebo LIMO 建图 | 无需额外驱动；键控发 `/cmd_vel` Twist | `run_mapping.py` 手动模式新开终端运行；`i/,/j/l/k` 移动/停，`z` 降速 |
| 可视化 | RViz2、MuJoCo `mujoco.viewer.launch_passive` | 看地图/激光/轨迹；看小车与路径 | 分别适合 ROS 地图调试与 MuJoCo 动力学展示 | `mapping.rviz` 固定 `map`；`MujocoViewer` 绘制绿色过程点、蓝色规划点、红色实际轨迹，GUI 慢放 |
| 报告制图 | Matplotlib、python-docx | 实训/课程报告图表和 Word 文档 | 从真实 JSON/PGM 重绘数据图，避免手工误差 | 用真实 `my_map.*` 重画地图+A*；用巡检 JSON 画耗时/误差柱状图；生成 `.md`/`.docx` |
| 自动测试 | 标准库 `unittest` + `subprocess` + `tempfile` | 回归模型、地图、巡检 | 无额外测试框架依赖，结果清晰，能进程级调用真实入口 | `test_limo_map.py` 11 项；子进程跑 `run_patrol.py --headless` 和 `check_map.py` 校验真实地图 |
| 可选录制 | `mediapy` | 原仓库视频写出 | 只用于保存 GIF/MP4，与实时 viewer 无关 | 未纳入硬依赖；`mujoco_visualization.py` 改为可选导入，GUI 不因缺它失败 |
| Git 认证 | GitHub Fine-grained PAT（推送时） | 从虚拟机 `git push` | GitHub 禁用 HTTPS 账号密码；细粒度 token 只授权 `Contents: Read and write` 单个 fork | 只用于推送；`credential.helper cache --timeout=3600` 仅内存缓存 |

## 2 LIMO 建模与物理仿真

### 2.1 手写 MJCF（`env/assets/limo/limo.xml`）

- **是什么**：MuJoCo 原生 XML 模型；包含自由关节底盘、四个铰链轮、四个速度执行器、四个 jointvel 传感器、地面/光照/材质。
- **为什么**：官方 MuJoCo demo 是 LIMO Pro 数据（3 kg、0.13 m、0.05 m）；本任务必须按课程实车 URDF 建立 2.1557 kg、0.14 m 轮距、0.045 m 半径的四轮差速模型。MJCF 比 URDF 更适合直接定义速度伺服和接触参数，且无需网格依赖即可加载。
- **怎么用**：
  - `base_link`（mass=2.1557 kg）置于 `z=0.145998`，`freejoint` 名为 `root`；box 碰撞半尺寸 `(0.065,0.06,0.05)`。
  - 四个轮 body 质量各 0.5 kg，位置 `x=±0.10, y=±0.07, z=-0.100998`，轮底 z≈0；铰链轴 `0 1 0`；车轮 `cylinder` 默认轴为 z，用 `quat=(cos45°,sin45°,0,0)` 旋转到 y 轴；`size=(0.045,0.0225)`。
  - 刚体惯量按方形盒/圆柱公式估算：轮绕轴约 `0.5*m*r²=0.00050625`，径向约 `m(3r²+h²)/12=0.0003375`；底盘惯性 `diaginertia≈(0.004383,0.004833,0.005623)`。
  - 关节默认 `damping=0.001, armature=0.01`；`armature` 加转子等效惯量，配合 `implicitfast` 提高速度伺服刚性下的数值稳定。
  - 4 个 `<velocity>` 执行器 `kv=5, ctrlrange=±30 rad/s`；执行器按关节目标角速度由 MuJoCo 内置速度伺服闭环驱动，而非位置角度伺服。
- **怎么验证**：自动测试断言所有质量/尺寸/惯量/轴/限幅，实跑直行与原地转。

### 2.2 `LimoRobot` 差速适配与状态读取

- **是什么**：`env/robot.py` 新增类，保留原 `Robot` 的 `set_ctrl(v,w)`、`get_state()`、`get_pos()`、`get_yaw()` 接口；增加 `get_wheel_speeds()`、`get_wheel_speed_targets()`、`is_collid()`。
- **为什么**：上游其他控制器/测试按 `Robot` 语义工作；新增适配层避免改坏原机器人。
- **怎么用**：
  - 读取 free joint `qpos[adr:adr+7]` 位置与四元数；yaw 用 `atan2(2(wz+xy),1-2(y²+z²))`，位置取 `qpos[adr:adr+3]`。
  - 命令限幅后按 `ω_left=(v−w·0.07)/0.045`、`ω_right=(v+w·0.07)/0.045` 写入四个轮执行器目标。
  - 方向约定：x 前、y 左、z 上；正 `w` 逆时针左转；左前/左后同侧同速、右前/右后同速。
  - `is_collid()` 只在接触 geom 名以 `ob_*` 开头且一端属于本机器人几何体时判真；普通轮胎-地面接触不算碰撞。
  - 轮速传感器用 `data.qvel[dof]` 直接读铰链角速度（对应 jointvel 传感器顺序）。

### 2.3 `LimoEnv` 时间步进与慢放

- **是什么**：`env/limo_env.py` 类，物理步长 `model.opt.timestep=0.005 s`，控制 `dt=0.05 s`，`frame_skip=round(dt/timestep)=10`，即每控制周期执行 10 次 `mj_step`。
- **为什么**：上游 MPC `dt=0.05` 与我们在 `run_patrol.py` 中 20 Hz 控制一致；把 200 Hz 物理与 20 Hz 控制解耦。
- **怎么用**：
  - `reset([x,y,yaw])`：`mj_resetData` 后写 free joint 的 qpos 位置/四元数、清零 qpos/qvel/ctrl，再 `mj_forward` 刷新派生量。
  - `step((v,w))`：循环 `robot.set_ctrl(v,w); mj_step(model,data)` 10 次，累计 `sim_time`；返回状态与是否碰到 `ob_*`。
  - `set_realtime_factor(r)`：GUI 专用墙钟节流，目标墙钟 `t_wall = t_base + sim_time/r`；若提前完成则 `time.sleep(剩余)`。`r=1` 实时、`0.5` 半速、`0.4` 更慢；`None`（headless）全速。只影响显示，不改 `dt`、轨迹、控制器与报告指标。

### 2.4 模型数值验证方法

- **直行**：独立 `limo.xml` 中命令 `v=0.25 m/s,w=0` 运行至 x 过 2 m；实测 7.995 s，`x=2.00067 m`（误差 +0.67 mm），y≈0、yaw误差0，最大高度起伏 2.24 mm，稳态轮速 5.554 rad/s（目标 5.556 rad/s）。
- **原地转**：`v=0,w=0.4 rad/s`，累计解开缠绕的 yaw；18.665 s 累计 90.012°，误差0.012°；用四元数旋转矩阵竖轴分量核对俯仰/横滚，最大倾斜<0.1°。
- **为什么用这两个开环动作**：分别覆盖纵向轮速标定和差速横滑转向；也是方案明确要求的最小数值门槛（2 m <5 cm、90° <5°）。

## 3 ROS/Gazebo 建图相关方法与工具

### 3.1 官方 LIMO 四轮差速模型（xacro → URDF → Gazebo）

- **是什么**：`gazebo_mapping/ros_ws/src/limo_description` 嵌入官方 `agilexrobotics/limo_ros2`（humble）的 `urdf/limo_four_diff.xacro`，经 `xacro.process_file()` 宏展开为 `robot_description`。
- **为什么用官方而非自建**：官方驱动 `limo_protocol.h`/`limo_driver.cpp` 支持 `MODE_FOUR_DIFF=0`，`/cmd_vel` 的 `linear.x/angular.z` 直接给差速控制；`limo_four_diff.xacro` 用 `num_wheel_pairs=2` 同时驱动 `front_left_wheel`、`front_right_wheel`、`rear_left_wheel`、`rear_right_wheel` 四个轮子。原旧 yolo 的 `limo_ackerman_base` + 仅后轮 `diff_drive` 是后轮拖拽被动前轮，既不是官方四轮差速也不是真舵机阿克曼；所以迁入项目时换为官方四轮差速描述。
- **怎么用**：官方模型附带 `libgazebo_ros_diff_drive.so` 速度插件、IMU 与官方 ray 传感器（120 线、10 Hz、0.3–15 m、0.01 m 高斯噪声）。唯一集成改动是删除其 `odom:=/odometry` remap，让话题保持 `/odom`。RSP 发布 TF/robot_description，`spawn_entity.py` 将模型生成到 Gazebo，`diff_drive` 订阅 `/cmd_vel` 输出 `/odom`，ray 插件输出 `/scan`。
- **为何不用官方阿克曼/全向模式**：实车 `motion_mode` 可能是0/1/2；方案与测试确定为 `MODE_FOUR_DIFF`，因此仿真用四轮差速。实车若为阿克曼则当前控制器不能直接套用（已写入实车TODO）。

### 3.2 自写 `patrol_world.world`（SDF）

- **是什么**：独立 Gazebo 世界文件，8 m×8 m封闭区域，外墙与内部隔墙/中央柱均内联 `<box>` collision/visual；`<static>true>`，ODE 物理 max_step 0.001 s；地面和光照用内置 `model://sun`/`ground_plane`，不联网。
- **为什么**：给 SLAM 提供有墙、有拐角、有闭环特征的测试场地；通道足够宽让 LIMO 通过；障碍几何与最终地图能核对。
- **怎么用**：通过 `mapping_sim.launch.py world:=...` 传入 `gazebo.launch.py`；西侧两隔墙构成两个房间与两个>2 m门洞；自动覆盖路线按这些障碍坐标设计。

### 3.3 `slam_toolbox` 在线异步 SLAM

- **是什么**：ROS2 SLAM 节点，订阅激光 `/scan`、里程计 `/odom` 与 TF，执行扫描匹配、位姿图优化、回环检测，实时发布 OccupancyGrid `/map`（cell概率栅格）。
- **为什么**：无需预先有地图；Gazebo 的激光与里程计是标准 sensor_msgs/nav_msgs；`slam_toolbox` 为 Humble 原生，支持在线建图与 map_saver 输出；比自写占据建图更可靠且保留栅格/回环。
- **怎么用**：`mapping_sim.launch.py` 按 `OnProcessStart(rsp)→TimerAction→spawn_entity`，`OnProcessExit(spawn)→TimerAction→Include slam_toolbox/online_async_launch.py` 顺序启动，确保 RSP 先发布描述、机器人先成功生成、再开始 SLAM。运行时 `/scan≈10 Hz`、`/odom` 频率由官方插件（50 Hz 配置）提供；不启动 `gesture_commander`/`limo_base`/fake。建图完成后保持SLAM运行，调用 `nav2_map_server/map_saver_cli` 将最新 `/map` 写好再关闭。

### 3.4 手动遥操作建图流程

- **工具**：`teleop_twist_keyboard` 读键盘发 `geometry_msgs/Twist`；RViz显示 `/map` 与 `/scan`。
- **为什么用人工**：最通用，对任意新场地不依赖预先设计路线；现场建图也是后续实车需要的入口。
- **怎么用**：`run_mapping.py` 默认进入手动会话：清理旧 gzserver/gzclient → 启动SLAM+RViz（`gui:=false`）→ `/map` 就绪后开遥操作 → 人工行驶关闭一圈 → Enter触发零速、存图、关闭与转换。核心手动流程不依赖自动司机。

### 3.5 `auto_mapper`：里程计闭环固定路线自动司机（附加）

- **是什么**：`limo_patrol_mapping/auto_mapper.py`，`rclpy.Node` 20 Hz timer；订阅 `nav_msgs/Odometry /odom`，从四元数算 yaw；发布 `geometry_msgs/Twist /cmd_vel`；读取 `config/arena_tour.yaml`。
- **为什么**：课程演示要在默认arena可复现地自动扫图；用 `/odom` 位置闭环而非盲定时，可处理轮滑造成的时间变化；仍沿用 `/scan`+SLAM建图，不替代SLAM。
- **控制算法**：
  - 状态机：`rotate` 原地对准 → `drive` 前進+航向修正 → 到达驻留 → 下一点；每点 timeout 45 s，总时限 480 s。
  - 方位角 `bearing=atan2(y_goal−y,x_goal−x)`；航向误差 `herr=wrap(bearing−yaw)`；`rotate` 时 `v=0,w=clip(k_heading·herr,±0.50)`；`|herr|≤5°` 切入 drive。
  - `drive` 时 `v=min(0.26,k_approach·dist)`，`w=clip(k_drive_heading·herr,±0.24)`；若 `|herr|>18°` 退回 rotate；`dist≤0.085 m` 停车驻留0.45 s；四元数状态无位置滤波/融合（Gazebo odom干净）。
  - 到齐11点后 `_finish(True)` 打印 `AUTO_MAPPER_DONE`；主循环用 `rclpy.spin_once` 轮询 `finished`，再由主函数统一 `destroy_node/shutdown` 返回0（避免在timer回调内 shutdown 导致退出码异常）。
- **为什么目前不能任意新world**：这是固定 YAML 路线的轨迹跟踪器，不读取 `/map` 做frontier选择；换world需要另给安全路线或改做自主探索。手动模式则通用。

### 3.6 `run_mapping.py`：建图会话编排

- **是什么**：标准库 Python 调度器，不是ROS节点；子进程启动 `ros2 launch`、自动司机、保存脚本；`threading.Thread` tee日志到终端与 `gazebo_mapping/logs/last_mapping.log`。
- **为什么**：统一一条命令完成环境清理、启动、遥操作窗口/自动司机、保存、转换与质量验收；减少人为忘记先后顺序。
- **怎么用**：`clean_env()` 清空PYTHONPATH/VIRTUAL_ENV/ROS相关环境，PATH固定系统路径，避免在 `.venv` 下误用Python3.12跑ROS；`start_new_session=True`启动进程组，`os.killpg(SIGINT)`优雅关闭 launch+Gz；`map_ready()`轮询 `ros2 topic echo /map --once --field info.resolution` 判断 `/map`真的发布；`--auto` 先自动司机，随后在SLAM仍在线时保存；自动失败仍保存 `<out>_partial.*`；保存后调用 `.venv` `map_builder.py` 与 `check_map.py`，最终返回 `QUALITY=PASS` 成功码。

### 3.7 `save_map.sh` 与地图序列化

- **是什么**：bash脚本，source ROS Humble → `timeout 35 ros2 run nav2_map_server map_saver_cli -f <prefix> --ros-args -p save_map_timeout:=10000.0 -p free_thresh_default:=0.25 -p occupied_thresh_default:=0.65`（`--fmt pgm` 为其默认）→ `-s`校验两个文件非空 → Python正则把 YAML `image:` 改为 PGM 文件名。
- **为什么**：`/map` 在内存中，进程关闭就丢失；map_saver_cli是标准输出器；规范 `image` 路径防止移动/切换目录失效。保存必须在SLAM仍运行时做。

## 4 地图转换与质量检查算法

### 4.1 ROS `map_server` 地图解析（`map_builder.py::load_map/load_map_info`）

- **输入**：PGM 灰度图 + YAML字段 `image,resolution,origin[x,y,yaw],negate,occupied_thresh,free_thresh`（缺省 negate0、0.65/0.196，本实图 free_thresh=0.25）。
- **概率与三态分类**：`p=pixel/255`（negate=1）或 `p=(255−pixel)/255`（negate=0）；`p>occupied_thresh→1`，`p<free_thresh→0`，其余→−1未知。Pillow读取PGM转8位灰度；YAML用PyYAML安全解析。
- **坐标映射**：图像 row0=顶部，世界 y向上，所以 `x=origin_x+col·res`、`y=origin_y+(H−1−row)·res`。在 `GridMap2D` 内 `occupancy_up=occupancy[::-1]`，使内部行0=南/bottom；`coor_to_index` 用floor，`index_to_coor` 返回格中心 `origin+(i+0.5)res`。起终点用真实浮点坐标替换A*首尾中心点。
- **为什么**：直接复用ROS标准而非另造坐标；Y翻转是最容易出错处，单测用上下不对称的隔墙/镜像点验证。

### 4.2 `GridMap2D` 欧氏安全膨胀

- **是什么**：`utils/gridmap_2d.py`新增类。先用 `scipy.ndimage.distance_transform_edt(~static_blocked` 计算每格到最近占用/未知格中心的格数距离，乘分辨率得米；`dist ≤ R_inflate` 的格标为阻挡。
- **公式**：`R_inflate=robot_radius+margin+0.5·resolution=0.18+0.04+0.025=0.245 m`。前两项为机器人外接圆（含四轮外廓）和安全余量；半格补偿EDT按格中心计距；另将边界附近小于R的格标记阻挡，确保不出图。
- **未知格处理**：未知 `−1` 在 `static_blocked` 中当障碍保守处理；仿真场景只生成 `ob_*` 占用格box，不给未知格生成障碍（仿真外圈已经由边界墙封住）。
- **开销与实测**：EDT 时间复杂度 O(HW)；实图160×159，膨胀前空闲24181格，膨胀后空闲19018格；总格25440−19018=6422格被占用/膨胀阻挡（含原占用1259），原空闲区域保留78.65%。

### 4.3 矩形合并与 MuJoCo 场景生成（`build_scene`）

- **是什么**：`merge_occupied_rectangles` 自底向上贪心：从最下未覆盖占用格出发，向右扩展为连续横向run，再向上扩展尽可能多整行同宽run，标记覆盖，重复。得到互不重叠矩形。
- **为什么**：一个图几万格若每格一个box会让MuJoCo编译/碰撞慢；合并保持占用几何等价并减少geom数。实图1259占用格→263矩形+4边界盒=267 `ob_*`，比逐格减少78.8%。
- **怎么用**：每个矩形按格中心跨度和分辨率算中心/半宽；最小半宽取 `wall_thickness/2=0.05`（墙厚≥0.10 m防穿透），高0.8 m→z=0.4、half_z=0.4；生成带pos/size XML `<geom name="ob_iiiii" type="box"... friction=...>`。`scene_template.xml` 是完整LIMO+地面光照+标记`<!-- MAP_OBSTACLES -->`，用字符串替换插入盒集；另生成四条边界盒厚0.10、中心在墙面外0.05、长延伸覆盖角。输出 `maps/generated/<stem>_scene.xml`；`.npz` 保存规划栅格及元数据。场景自包含可直接 `MjModel.from_xml_path`。

### 4.4 地图质量检查（`scripts/check_map.py`）

用确定性图像/图算法替代“看起来像”，每项输出 JSON `ok/value/threshold`：

| 检查 | 方法 | 为什么/阈值 |
|---|---|---|
| 解析/比例 | 统计标签比例 | 已知比例=1−unknown；constraints：known≥0.35、free≥0.20；实图known1.0、free0.9505 |
| 碎点噪声 | `ndimage.label` 对占用格做8邻域连通域，面积<8像素的连通块计入噪声；噪声比=小连通块总像素/占用总像素 | 小孤点可能来自SLAM毛刺；实图0.0365≤0.20 |
| 自由区被墙闭合 | 4邻域标记所有空闲连通域；取最大自由区，向外扩一圈边界，统计邻接被占用（允许0.10m≈2格膨胀桥接点状墙缝）的边界像素占比 | 不靠房间猜测，通用看大自由区是否被围住；实图0.9577≥0.85 |
| 期望覆盖率 | 在默认arena内框(−3.925..3.925)采样地图格中心，已知格占内框总格比 | 防只扫一小块PASS；实图1.0≥0.90 |
| 外墙/隔墙/柱表面 | 沿已知SDF墙体中心线或柱边每隔0.5格采样；每点查半径0.16 m（`ceil(0.16/res)`格）内是否有占用像素；被map_saver裁到边界外1格的采样夹到边缘列/行；全部采样命中比例 | 验证真实结构都被扫到且方向正确；实图全1.0（初版北墙曾0.988因噪声，最终1.0） |
| 巡检语义（可选） | 每个点：`cell_status_at==0` 且 `is_free_world`；每相邻段及loop回程调用 `Astar`；报告路径点数/长度/扩展节点/失败原因 | 防点墙里、贴墙过不去或回程断路；本图5点/5段全过 |

默认 `patrol_world` profile做全部；`generic` 只做通用栅格量，适合其他world实图。退出码0/1/2；写入 `reports/*_quality.json`。注意阈值是工程经验线，地图真正可导航仍需膨胀后连通/A*验证。

## 5 A* 规划、路径平滑与参考轨迹

### 5.1 仓库原有 `Astar`（不改算法）

- **是什么**：`planning/a_star.py` 中 `Astar(start,goal,gridmap)` 在栅格8邻域搜索；`g`累计代价、`p`父节点、`state`标记未访问/在队列/已扩展、优先队列按 `f=g+h`，h用曼哈顿距离（格坐标×resolution）；返回由父链回溯的路径与扩展节点数，无解返回 `(None,count)`。
- **为什么沿用**：原项目已有并在课程用过，接口与 `GridMap2D`兼容；小地图几十ms完成，最终5段扩展仅29–74节点。未改其核心（注：原h曼哈顿对允许斜向的8邻域并非最优启发式，可能不最优，但本次各段以走廊直行段为主且全部通过稠密膨胀校验、控制器成功闭环）。
- **怎么用**：
  - 判断巡检点/自动建图路段是否可达；`check_map.py`与标注工具即时调用。
  - `run_patrol.py` 以 `padded` 栅格（基础半径+`curve_clearance=0.06`）规划每段；若找不到则回退基础栅格；分段结果作为平滑参考的初始折线。

### 5.2 视线可达捷径（line-of-sight shortcut）

- **是什么**：`_shortcut_path` 对A*网格阶梯折线贪心取最远可见点：从当前点i，从终点向前找第一个j使线段采样全在安全栅格内，保留j并跳到j继续；直到终点。
- **为什么**：原始A*以0.05m网格步进，沿斜线交替x/y形成锯齿，切向航向在±45°跳变，直接给MPC会高频左右打舵；先塌缩为少量直线段。
- **怎么用**：`_segment_is_free`沿线段每≤0.005m（也≤res/4）采样，调用 `is_free_world`检查均在padded free；只有全部通过才接受捷径，不穿墙。

### 5.3 仓库原有 `utils.utils.interpolate_path`（B样条）与失败回退

- **是什么**：原仓库 scipy `splprep/splev` 的平滑重采样（`s=0.05`, `k=3`），计算出xy与切线方向；对控件点很少可能抛`TypeError m>k must hold`，或曲线过冲。
- **为什么尝试**：仓库已有样条平滑，满足方案“插值/样条”要求，平滑后曲率连续利于MPC。
- **怎么用**：将shortcut后的折线传给它；对返回的稠密曲线以 `ds/2=0.01m`重新采样，逐点用基础膨胀栅格 `is_free_world`校验；只有全部点在安全区才采用，否则回退到局部Bézier圆角。本次正式巡检5段的最终结果均为`rounded_bezier_0.60`；B样条只作为优先候选，过冲或不过安全校验时不采用。

### 5.4 二次Bézier局部圆角

- **是什么**：`_round_polyline(points,radius,dense_ds)` 对每个内部转角以修剪点 `entry=p−unit_in·d`、`exit=p+unit_out·d`（`d=min(radius,0.45·len_in,0.45·len_out)`）为端点，原顶点作控制点，参数曲线 `B(t)=(1−t)²entry+2(1−t)t p+t²exit, t∈[0,1]`；入/出口切线分别沿原两直线，C¹连续。
- **为什么**：样条对全折线全局拟合可能远离路径撞墙；局部Bézier只在转角三角形内切角，切线连续、保端点、切角范围可控。半径越大越平滑但靠墙；通过候选半径0.60→…→0.05降级找最大可通过者。
- **怎么用**：每个候选圆角后按 `ds*0.5=0.01m`采样，所有点基础膨胀安全才选；最终5段均为半径0.60m、无碰撞且平滑。再 `_resample_polyline`按固定弧长 ds0.02 m重采样，保证后续曲率/进度索引均匀。
- 切线/曲率：`np.gradient`对弧长求 dx,dy→`yaw=unwrap(atan2(dy,dx))`；用 `gaussian_filter1d`（σ=max(0.5,0.10/ds)）平滑航向后对s求导得曲率 `curvature=dψ/ds`。最终控制器 `w_feedforward_scale=0.0`，曲率信息保留未直接用于最终前馈；速度由MPC参考常量`0.24m/s`和代价控制。

### 5.5 轨迹表示与每周期参考采样

- `ReferenceTrajectory`：xy/yaw/curvature/arclength/ds/length/planning_method/raw_points/shortcut_points。每段记录路径规划方法、A*原始点数、平滑参考长度。
- 运行时最近进度：在上一进度索引向前窗（`progress_window_m=0.8m`，至少12点）搜索当前位置最近参考点；只向前不回退，得到 `s_idx`用于当前弧长。
- 生成MPC参考：从当前进度向前，每个预测步取 `s_j=min(s0+speed·dt·(j+1),L)` 的xy/切向yaw；将整体yaw加 `2π·round((robot_yaw−near_yaw)/2π)`解开缠绕，避免π跳变；`v_ref=0.24`（到终点的后续点同速0.24但终端参考强制 `v_terminal=0,w_terminal=0`，且终到xy/yaw强制为真实目标点/终段切向）；`MPCController.step(state, ref[14,5], terminal[5])`。
- 目标终到航向：若YAML点有`yaw`用它，否则用平滑路径末端切线；本轮无显式yaw用切线（W1回程最终参考约85.5°）。

## 6 轨迹跟踪控制、安全逻辑

### 6.1 原有 `MPCController`（CasADi Opti + IPOPT）

- **状态/控制**：状态 `x=[x,y,θ]^T`，控制 `u=[v,w]^T`；连续单轨运动学 `ẋ=v cosθ, ẏ=v sinθ, θ̇=w`（不支撑倒车，`can_backward=False`使 `0≤v≤max_v`）。
- **离散化**：对每个 horizon 步用4阶Runge-Kutta（RK4）以dt=0.05积分；约束 `X[:,0]==x0`、每个 `X[:,k+1]==RK4(X_k,U_k)`，`v∈[0,0.25]`、`w∈[−1.2,1.2]` rad/s（本项目参数覆盖）。
- **优化目标**：`J=Σ_{k=0}^{N-1} e_x^T Q e_x + e_u^T R e_u + e_N^T Q e_N`；其中 `e_x=X_k−yref_k[:3]`，`e_u=U_k−yref_k[3:5]`；Q=diag(20,20,4)、R=diag(0.1,0.1)、N=14。位置权重高、航向权重较低（4）平衡平顺与纠偏；控制惩罚限制急打舵。
- **求解**：构造一次Opti，多次`step`只更新参数 `x0/yref/terminal`并热启动上次解左移；IPOPT `max_iter=100,tol=1e-4`；返回`U[:,0]`，热启动缓存 `x_prev/u_prev`。求解失败打印警告，沿用上次剩余控制序列第一列。每段新建实例重置缓存。
- **为什么**：上游现成且满足单轨MPC，带滚动时域预测/约束/代价；相对纯追踪更适合平滑曲线和速度边界，且无需修改上游接口。

### 6.2 段前原地航向对准（辅助控制，不是另一套规划器）

- **是什么**：`PatrolRunner._pivot_to_heading`，在进入某段MPC前，比较当前实测yaw与 `traj.yaw[0]`；误差>0则闭环原地转，每步 `v=0`，角速度命令 `w=clip(sign(err)·(pivot_min_w + kp·|err|),±pivot_max_w)`，参数 `pivot_min_w=0.25 rad/s,kp=4,pivot_max_w=1.2 rad/s`；进入±3°停止，超时20s。
- **为什么**：四轮差速滑移转向低速死区大、W2–W5每段末航向与下一段初始切向约90°；若直接让前进型MPC同时处理位置+大角度重定向，速度只能非负（不可倒退），转向响应不足时容易停滞；先用纯旋转把朝向大致对上，再交给MPC跟踪。
- **实测**：W1→W2无需对准0s；后四段对准6.10、6.25、6.35、5.80s，残余角误差2.79°–2.92°；总对准24.50s。

### 6.3 到点、驻留与误差判定

- 段控制器每步读取实测 `state=[x,y,yaw]`（MuJoCo直接qpos）；当 `dist(goal)≤arrival_radius=0.18m` 且 `|wrap(yaw−goal_heading)|≤max_heading_error_deg=20°` 时进入到达分支；计算 `arrival_dist/heading_err`，随后在循环内发零速驻留 `dwell=0.6s`（30控制步）。
- 驻留后重新测距：`success = arrival_dist≤acceptance_radius(0.195m) and |heading_err|≤20°`；若不合格结束该段失败（`arrival tolerance not met`）。0.18是刹车触发、0.195是最终通过线，均满足方案<0.20；分开避免制动滑行几毫米误判（此前0.1518>0.15失败、0.1809>0.18失败均在调参中处理）。
- 实测终到距离：0.1768/0.1774/0.1741/0.1726/0.1809 m；heading误差−0.000°/+0.176°/+0.064°/+0.188°/+0.186°；全部小于阈值。

### 6.4 卡死/离轨恢复与安全停止

- 监控：每步取路径最近距离 `nearest_dist`；若 `>max_deviation_m=0.35m` 或连续 `stuck_timeout=4s` 进度推进不足0.04m且未到目标→触发恢复。恢复：重规划 `Astar(当前状态→goal)`，重建参考，重新原地对准，重建MPC，`max_replans=4`；超过或A*无解结束该段失败。
- 碰撞：每 `env.step`读 `robot.is_collid()`，累计 `collision_steps`；任一步碰到`ob_*`立即结束并置`collision_free=False`。段超时 `max_segment_time=100s`；每次循环/退出异常都 `finally env.zero_control()`。
- 正式整圈：碰撞步0，重规划总次数0（恢复逻辑未触发）；仅作为异常保护存在。
- 终止条件：`completed==len(target_seq)`（loop时5段）+所有段success+无碰撞；报告写入 `reports/patrol_run.json` 或 `--report` 指定文件；返回码0成功否则1。

## 7 交互式关键点标定工具

### 7.1 为什么用本地浏览器而非桌面 GUI

- 项目 `.venv` 只装科学计算包，tkinter/PyQt 未必可用或需要系统界面依赖；用 Python 标准库 `http.server.ThreadingHTTPServer` + 静态内嵌 HTML/CSS/JS Canvas，仅需既有浏览器；服务仅监听 `127.0.0.1:8765`（被占用则自动+1），避免额外安装和权限问题。
- 前端把occupancy字节数组渲染成 `ImageData`，再叠加粉红禁区，并绘制世界坐标刻度；初始数据以JSON嵌入HTML。开发中曾出现前端对已翻转的top-down grid又按bottom-up索引，导致粉色层上下镜像；修正为 `k=r*W+c` 后与墙体对齐，服务端验证坐标始终用底向上的 `GridMap2D`，未受影响。

### 7.2 点击→安全吸附算法

- 前端点击像素经逆仿射变到world：`x=origin_x+px_pixels·res`，`y=origin_y+(H−py_pixels)·res`（连续坐标）。
- 服务端 `state.add(x,y)`持锁：先转换格 `coor_to_index`；若点击已在安全格 `grid[row,col]==0`，吸附到该格中心（最大半对角线约0.035m）；若在不安全格（占用/未知/膨胀）则枚举格半径 `ceil(snap_radius/res)`内候选，仅保留 `grid==0` 且到click欧氏距离≤0.12m，按 `(距离,−clearance)`排序取第一个；无候选返回HTTP400错误，前端显示原因。
- 为什么：按键/鼠标精度有限，吸附避免贴墙微差；限制0.12m避免大幅篡改用户意图；安全格/不安全格分开策略。

### 7.3 转角分类、即时连通校验

- 每添加点立即检查 `Astar(last,new)`；若`loop=True`还检查 `Astar(new,first)`，无路径则不写入点/返回409。检查 `grid.is_free_world`（膨胀）且原 occupancy==0。
- 显示标签：`name=W序号`；第1点`kind=start`；中间点及loop最后点用前后向量夹角 `θ_in,θ_out` 得 `turn_deg=|wrap(θ_out−θ_in)|`，≥30°→`turn`，否则`pass`；clearance用EDT格距米。保存时再整体校验所有点和所有段，不信任前端。
- 序列化：用`yaml.safe_dump`写`frame_id: map, loop:true, turn_threshold_deg, waypoints:[{name,x,y,kind,turn_deg,clearance_m}]`；`.audit.json`含每段路径/长度/扩展数等。保存成功后启动`threading.Timer(0.6s, server.shutdown)`关闭服务，终端退出码0。
- 服务API：GET `/`页面、`/api/state`；POST `/api/add`（含坐标）、`/undo`、`/clear`、`/save`；`threading.Lock`保护状态；前端快捷键Z/Backspace/C/S。输入数值由服务端校验。

## 8 测试、可视化与报告工具

- **`unittest` 11项**：5项模型/运动（MJCF参数、命令映射、直行2m、原地90°、LimoEnv dt）；4项地图（demo 9点方向、膨胀半径和free、三段+回程A*连通、scene box对齐）；2项真实地图（check_map通过9/9、headless巡检指标），子进程返回码+JSON解析断言；固定版本环境确保可复现。测试中抓出 demo PGM y翻转与阈值边界问题。
- **headless vs GUI**：测试传`--headless`，无 viewer，计算速度快（72.25s仿真墙钟3.775s≈19.1×实时），只测物理/控制确定性；GUI使用passive viewer，`MujocoViewer`原导入`mediapy`只为录制视频，改成可选；`sync()`在每step绘制后刷新；实时节流放在`LimoEnv.step`之后，不改变物理积分和控制dt。
- **数据图重绘**：报告中的“SLAM地图+膨胀+A*”图由Python读实际`my_map.pgm/yaml`、真实waypoints，重算A*与膨胀后Matplotlib渲染（底图与grid必须同为bottom-up；初版图错翻已修正）；耗时/误差柱状图直接读`reports/patrol_run.json`字段，不手抄。报告截图来自真实虚拟机运行。
- **Git交付**：fork上游，仅在自己分支推代码/文档/图片/报告；GitHub API/HTTPS PAT；本地token仅`credential.helper cache`；未push主分支/未改上游。

## 9 选型与放弃项边界

- **为何不用官方 MuJoCo limo_pro 原模型**：不是同车参数（LIMO Pro，3 kg/track0.13/r0.05），原方案明确禁止；但参考了它“四轮四电机差速”的拓扑。
- **为何不用端到端RL/视觉学习**：原项目已有PPO演示，但本任务要求地图可验证、A*全局路径、MPC可解释跟踪；学习策略不满足路径连通、逐点到达<0.2m验收，训练维护成本高。
- **为何不引入Nav2全导航栈**：原项目已有A*+MPC接口可复用；任务阶段2.5只要求产生地图，因此只用`nav2_map_server/map_saver_cli`，不把完整Nav2依赖带入MuJoCo。
- **为何不做未知world自动探索**：当前`--auto`轨迹跟踪固定YAML路线；真正未知场需要frontier exploration（`/map`自由-未知边界聚类、信息增益、探索结束条件、动态重规划），本次未实现；现场采用手动建图已通用。
- **为何不直接用实车**：原方案硬约束无ROS2桥接，本项目完成MuJoCo仿真；实车需新后端与实车参数标定，已在TODO列明，本次未实施。
- **何时不能用当前自动转向**：实车`/limo_status.motion_mode`若不是0而是Ackermann1/全向2，当前四轮差速原地旋转方法无效；必须先切模式/改控制器。
