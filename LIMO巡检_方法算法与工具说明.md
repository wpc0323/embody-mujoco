# LIMO MuJoCo 巡检项目：方法、算法与工具说明

配套阅读：[任务报告（做了什么、结果数据）](LIMO巡检_任务报告.md)  
本文说明项目实际使用到的工具、方法与算法：**是什么、为什么选它、在本项目中怎么用**。已更新到第二阶段标签/网页队列与停走式版本，并补充第三阶段实时感知扩展：MuJoCo 2D LiDAR、`/scan` 发布桥、实时动态障碍栅格与动态避障。未采用的方案不混入实现说明。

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
| 自动测试 | 标准库 `unittest` + `subprocess` + `tempfile` | 回归模型、地图、巡检、LiDAR与动态避障 | 无额外测试框架依赖，结果清晰，能进程级调用真实入口 | 原 `test_limo_map.py` 11 项 + 新增 `test_lidar_live.py` 6 项，共17项；局部 Windows Python3.12 / MuJoCo4.2 实测16.136 s全过 |
| 网页标定与调度界面 | 标准库 `http.server.ThreadingHTTPServer` + HTML/CSS/JS Canvas + Fetch API；`threading.RLock/Condition` | 给点打标签、收集多节点队列、发任务/停止/查询；与 MuJoCo 仿真主线程交互 | 不引入 Flask/Node/PyQt，虚拟机已有浏览器即可；HTTP 服务只绑定 `127.0.0.1`；同一 Python 进程内线程共享控制状态但用锁/条件变量串行化 | 标定页默认端口 8765，导航控制台默认 8766；后台 HTTP 线程接收标签/队列操作，主线程唯一推动 `env.step` 和 `viewer.sync`，避免两个线程同时写 `MjData` |
| 标签元数据与 MuJoCo 可视化站点 | PyYAML、模型内 `<site>`、sidecar JSON | 让用户标签一直从 waypoints 跟到 MuJoCo 场景和报告 | `site` 只做可视化，不参与质量/惯量/接触，不给仿真增加碰撞体；UTF-8 标签能直接存在 site 名，另存精确映射处理空格/特殊符号 | 每个点生成 `wp_<点名>__<标签slug>` 的球形 site，同时写 `<scene>.waypoint_tags.json`；`--load-existing` 可载入旧 waypoints 只改标签 |
| MuJoCo 模拟2D LiDAR | MJCF `lidar_link` site + `mujoco.mj_multiRay` | 给 MuJoCo 巡检车提供实时平面测距，不依赖 ROS/Gazebo | 射线直接在世界几何上求交，静态墙柱和动态障碍一视同仁；单次120线只调用一次 `mj_multiRay`，实测微秒–百微秒级 | `env/mujoco_lidar.py` 的 `Lidar2D` 从 `lidar_link` 采样120线，覆盖360°、0.05–4.0 m，默认10 Hz（仿真时间）；可被 `LimoEnv.scan()`、`LiveObstacleMap` 和 `/scan` 桥使用 |
| `/scan` 传输与 ROS 2桥 | 标准库 `socket`(UDP)、JSON、`sensor_msgs/LaserScan`、`rclpy`（仅桥进程） | 让其他 ROS 2 节点像消费真实/ Gazebo 雷达一样订阅MuJoCo激光 | MuJoCo `.venv` 是 Python3.12，ROS2 Humble的`rclpy`在系统Python3.10，不能混装；独立进程+本机UDP解耦，主流程不引入ROS依赖 | `env/ros_scan_publisher.py` + `scripts/ros2_scan_bridge.py`；`--publish-scan` 自动启动桥（或 `--no-scan-bridge` 手动），MuJoCo发UDP `127.0.0.1:8767`，桥发布 `/scan` |
| 动态行人/障碍注入 | MuJoCo mocap 圆柱、`DynamicLimoEnv`、`PersonScenario` | 在非静态的同一仿真世界中检验实时避障，而非只用手写静态地图 | mocap物体按已知轨迹运动、不引入关节控制噪声；圆柱碰撞体同时参与 `mj_step` 接触与射线求交；场景注入写新XML不覆盖静态地图 | `env/dynamic_world.py`；`--dynamic-person standing|crossing` 生成橙色`dyn_person`，半径0.20 m、高0.90 m；`DynamicLimoEnv` 每个物理子步按仿真时间更新位姿 |
| 动态障碍栅格与安全校验 | 命中点栅格化 + SciPy欧氏距离变换 + 三层动态代价 | 将实时LiDAR看到的`dyn_*`转成可规划的动态禁区，并容忍停走式厘米级跟踪误差 | 静态SLAM地图先验仍有效，无需每帧重建完整SLAM；动态只更新局部副本；基础安全层0.305 m比车体外接圆0.172 m多出约0.133 m | `env/live_avoidance.py` 的 `LiveObstacleMap`：只取`dyn_*`命中点的`hit_points`，EDT后产生 safety 0.305 / base planning 0.34 / padded 0.40 m三层；`is_free_world`、`segment_is_clear`按0.005 m采样校验 |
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
  - `is_collid()` 在接触 geom 名以 `ob_*` 或 `dyn_*` 开头且一端属于本机器人几何体时判真；普通轮胎-地面接触不算碰撞。`dyn_*` 是第三阶段实时避障的mocap动态障碍；静态巡检场景中没有该前缀物体，行为保持原样。
  - 轮速传感器用 `data.qvel[dof]` 直接读铰链角速度（对应 jointvel 传感器顺序）。

### 2.3 `LimoEnv` 时间步进与慢放

- **是什么**：`env/limo_env.py` 类，物理步长 `model.opt.timestep=0.005 s`，控制 `dt=0.05 s`，`frame_skip=round(dt/timestep)=10`，即每控制周期执行 10 次 `mj_step`。
- **为什么**：上游 MPC `dt=0.05` 与我们在 `run_patrol.py` 中 20 Hz 控制一致；把 200 Hz 物理与 20 Hz 控制解耦。
- **怎么用**：
  - `reset([x,y,yaw])`：`mj_resetData` 后写 free joint 的 qpos 位置/四元数、清零 qpos/qvel/ctrl，再 `mj_forward` 刷新派生量。
  - `step((v,w))`：循环 `robot.set_ctrl(v,w); mj_step(model,data)` 10 次，累计 `sim_time`；返回状态与是否碰到 `ob_*`/`dyn_*`。每个物理子步前有 `_before_physics_substep(t)`（供动态mocap物体更新），控制周期后 `_after_control_step()` 更新动态物体/派生状态并异步触发10 Hz LiDAR发布（详见第10章）。
  - `set_realtime_factor(r)`：GUI 专用墙钟节流，目标墙钟 `t_wall = t_base + sim_time/r`；若提前完成则 `time.sleep(剩余)`。`r=1` 实时、`0.5` 半速、`0.4` 更慢；`None`（headless）全速。只影响显示，不改 `dt`、轨迹、控制器与报告指标；但 LiDAR 的墙钟发布频率会随播放倍率变化，见第10章。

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
- **标签如何随场景转换**：`build_scene(..., waypoints=...)` 在障碍 geom 之后追加每条 waypoint 的 `<site name="wp_<name>__<label>" type="sphere" pos="x y 0.040" size="0.032" rgba="0.12 0.90 0.32 0.55"/>`。选择 `site` 而不是 `geom`，因为 site 不参与碰撞/惯量/质量，只作为 MuJoCo 可视标记，不会改变已验证的物理；中文及数字标签可进入 site 名，标点/空格规范为下划线。与此同时写 `maps/generated/<stem>.waypoint_tags.json`（schema `limo.waypoint_tags.v1`，逐点保留 `index/name/label/x/y/site`）作为精确映射和机器读取来源。`run_patrol.py` 把标签读取进 `route`，报告 `scene.waypoint_sites/waypoint_labels` 与顶层 `waypoint_labels` 同样保留；`map_builder.py --waypoints ...` 可单独验证转换。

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

- **是什么**：`planning/a_star.py` 中 `Astar(start,goal,gridmap)` 是在二维栅格上的启发式最短路搜索。每个可通行格是图节点、8邻域是边（直走/斜走代价为格中心欧氏距离），`g` 记录从起点到节点已发现的最小代价，`p` 记录父节点用于反向回溯路径，`state` 标记未访问/在优先队列/已扩展，优先队列按 `f=g+h` 弹出节点；当弹出/到达目标时立即回溯返回完整格中心路径及扩展节点计数。现有实现的启发式 `h` 取“行差+列差）× resolution”，即曼哈顿距离；对允许斜向的8邻域它没有乘√2，可能高估真实剩余距离，所以不能宣称数学上的严格最优，但它是完备的：只要栅格上存在8连通可行路径就能找到一条，并且所有路径点还要经过膨胀/碰撞校验。
- **为什么选择 A*（而不是其他规划方法）**：
  1. **问题天然是已知静态地图上的二维栅格最短路**：SLAM 已经给出 occupancy grid，机器人位姿和每个格是否可通行明确；A* 直接以安全膨胀后的格为节点即可绕开任意墙/柱形状，不需要手工写规则，也不需要学习。
  2. **比盲目搜索有方向性**：BFS 只按层数、Dijkstra 按已走代价向四周扩散，会扩展大量离目标远的安全格；A* 用 `f=g+h` 优先朝目标一侧搜，实图小地图每段扩展仅约29–74个节点，毫秒级完成，且每次返回确定的同一路径，便于调试与验收。
  3. **完整性与可验证性适合课程验收**：A* 对静态栅格保证“有路可找、无路可判”，路径可回溯到每个格，再配合基础/加余量膨胀栅格逐点验证，可量化“是否穿墙、是否连通、扩展数多少”。这比采样类 RRT/PRM 的非确定性和概率完备性更合适，也避免 RL 需要大量训练且难以说明为什么一个动作会撞墙。
  4. **已有栈可复用**：原仓库已实现 A*，坐标接口与课程现有 `GridMap2D` 一致；保留它而不重写，能把精力放在栅格安全、平滑与跟踪。
  5. **为何不用纯局部避障替代全局规划**：人工势场/纯 DWA 在凹形隔墙或柱后可能陷入局部极小，不能保证到目标；A* 给全局拓扑路线，局部控制只负责跟线/避让误差，分层更稳。
  6. **为何不用更复杂的 Hybrid A* / RRT* / 采样运动规划**：本场地通道宽度远大于车体，A* 后加安全圆角和停走式控制已能处理非完整约束；Hybrid A* 需要车辆运动学栅格与更强调参，当前小计算量不适合；RRT* 渐近最优但路径随机、验证复杂，不如确定性栅格法便于课程实验复现。
- **局限与诚实边界**：原仓库 A* 的曼哈顿启发式在8邻域下非严格可采纳，因此得到的是可行的连通路径，不保证在“步数/欧氏总长”上全局最优；在只有0.05 m小格、大部分是直通道的场地上路径质量已够用，未修改原算法核心以免破坏已有测试。A* 只保证格中心在膨胀空闲区，不等于真实四轮动力学的无碰撞保证——还要靠后面的轨迹校验和 MuJoCo 滚动安全层。
- **怎么用**：
  - 判断巡检点/自动建图路段是否可达；`check_map.py`与标注工具即时调用。
  - `run_patrol.py` 以 `padded` 栅格（基础半径+`curve_clearance=0.06`）规划每段；若找不到则回退基础栅格；分段结果作为平滑参考的初始折线。
  - 网页交互模式每个目标从**当前实际位姿**重新调用 A*（不是从标称节点假装瞬移）。`direct` 默认只把用户选定目标当目的地，A* 搜出的其他点是算法内部几何路径，不当作未入队标签停靠；若起点的额外余量格不可行则从基础膨胀栅格出发，由安全层负责真实动力学。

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
- 碰撞：每 `env.step`读 `robot.is_collid()`，累计 `collision_steps`；任一步碰到`ob_*`或第三阶段的动态`dyn_*`立即结束并置`collision_free=False`。段超时 `max_segment_time=100s`；每次循环/退出异常都 `finally env.zero_control()`。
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

- **`unittest` 17项**：原 `test_limo_map.py` 11项（5项模型/运动；4项地图 demo 方向/膨胀/A*/场景盒对齐；2项真实地图质检与五点整圈，子进程退出码+JSON断言）；新增 `test_lidar_live.py` 6项（LIMO 2D LiDAR字段/空场/真实地图静态命中；动态 `dyn_person_hull` 命中与动态栅格叠加/清除；扫描 JSON/UDP/伪 `LaserScan` 字段合同；`standing` 与 `crossing` 两个实时动态避障集成场景）。本地 Windows Python3.12.14 + MuJoCo4.2.0 实测 `Ran 17 tests in 16.136 s — OK`。测试过程中抓出并修复 demo PGM 朝向、阈值偏差、动态膨胀缓冲区与转角容差的多个边界问题。
- **headless vs GUI**：测试传`--headless`，无 viewer，计算速度快（72.25s仿真墙钟3.775s≈19.1×实时），只测物理/控制确定性；GUI使用passive viewer，`MujocoViewer`原导入`mediapy`只为录制视频，改成可选；`sync()`在每step绘制后刷新；实时节流放在`LimoEnv.step`之后，不改变物理积分和控制dt。
- **数据图重绘**：报告中的“SLAM地图+膨胀+A*”图由Python读实际`my_map.pgm/yaml`、真实waypoints，重算A*与膨胀后Matplotlib渲染（底图与grid必须同为bottom-up；初版图错翻已修正）；耗时/误差柱状图直接读`reports/patrol_run.json`字段，不手抄。报告截图来自真实虚拟机运行。
- **Git交付**：fork上游，仅在自己分支推代码/文档/图片/报告；GitHub API/HTTPS PAT；本地token仅`credential.helper cache`；未push主分支/未改上游。
- **交互与实时扩展验证状态**：原11项自动测试继续覆盖模型、地图转换和固定5点整圈巡检；标签、MuJoCo带标签scene、网页+MuJoCo双显、队列循环派发已在虚拟机界面运行确认；第三阶段 LiDAR/`/scan` 数据合同与 standing/crossing 动态避障已有额外6项自动测试并全过（共17项）。标签/队列/循环等全套GUI交互仍未全部写成 `unittest` 断言，相关命令行回归以实际 `--report` JSON为准；真实ROS2 `/scan`话题需在Ubuntu VM再用 `ros2 topic hz/echo` 确认。文档不把人工VM观察或协议测试冒称为实际ROS话题已测通。

## 9 标签、MuJoCo 元数据与网页多节点循环控制（功能扩展）

这一章对应第二阶段新增功能：**给标定点打语义标签 → 标签随地图进入 MuJoCo → 在网页一次选多个点组成队列（可重复、可循环）→ 小车用 A* 直接避障到每个选定点**。它不改变固定5点巡检主流程，只在原项目上增加可选交互控制入口。

### 9.1 标定点标签的数据模型与校验

- **是什么**：每个巡检点同时有两个标识：`name`（`W1…W5`，系统内部点名、顺序/日志/A*结果沿用）与 `label`（用户可读语义标签，例如 `home/fly/2333/wd1/W5` 或中文“起点/东北通道”）。
- **为什么**：点名是位置序号，不适合问答/查找；标签是人的语义接口，网页按钮、输入框、报告和 MuJoCo site 名都用它。保留 `name` 不改可以保证原有YAML、A*审计、报告、控制器位置逻辑和测试无需迁移，新增字段向后兼容。
- **规范与唯一性**：新增共享工具对标签做空白规范化（首尾去掉、连续空白折叠）、禁止空串/控制字符、限制32字符；标签唯一性按 `casefold()` 不区分大小写，并且与所有点名共享查询命名空间——`W1` 只能指向W1，另一个点的标签不能再叫`W1` 或 `w1`。旧YAML中无`label`时自动回退为点名；有标签时保存读回。
- **怎么编辑**：标定页每个过程点右侧表格有标签输入框；修改后按Enter/移出焦点，页面 `POST /api/set_label` 更新内存状态，再显示刷新后的标签。服务端持锁拒绝重名/空值/已保存后修改；`--load-existing` 从 `--out` 已存在的YAML重新载入点和旧标签（保留坐标，按当前地图重新吸附/A*校验），用户无需重新点一遍。保存时再全量校验标签和所有路径，并写回YAML与`.audit.json`。
- **为什么标签更新不能只在前端保存**：最终导航服务由同一Python进程的HTTP线程读状态，保存文件后下次启动还需从磁盘恢复；前后端都拿服务端权威结果，避免浏览器内存与YAML不一致。

### 9.2 标签转换为 MuJoCo 站点与 sidecar 元数据

- **是什么**：地图场景生成函数接收已规范化的 labeled waypoints，在 MuJoCo `<worldbody>` 中额外生成视觉 `<site>`：名为 `wp_<name>__<label-slug>`（如 `wp_W1__home`、`wp_W1__起点`），位置取世界坐标 `(x,y,0.04)`、球形 `size=0.032`、绿色半透明、`group=1`。MuJoCo 模型加载后可用 `mj_name2id(model, mjOBJ_SITE, name)` 找到对应站点。
- **为什么用 `site` 而不是直接加 `geom`**：site 是 MuJoCo 的纯参考/显示实体，不带质量、惯量、接触或碰撞响应。若用带碰撞 geom 标标签，会改变已验证的接触/摩擦/碰撞检测，可能让原本通过的巡检失败；site 能安全可视化且不改动力学。
- **为什么还要 sidecar JSON**：site 名为了兼容MuJoCo命名，把空格/标点规范化成下划线；用户精确标签（可能含符号）和坐标/点名仍可能损失细节。因此同时在场景旁写 `<stem>.waypoint_tags.json`（schema `limo.waypoint_tags.v1`），逐项保存 `index,name,label,x,y,site`。MuJoCo模型内站点名与sidecar ID一一对应，文档/前端/后续程序可以读取完整元数据。UUID式ID不是必须：按顺序的 `index`、内部唯一 `name` 已能对应。
- **怎么用**：单独转换 `python scripts/map_builder.py --map maps/my_map.yaml --waypoints maps/waypoints.yaml --out maps/generated/my_map_labeled_scene.xml`；正常 `run_patrol.py` 自动传入route；巡检JSON在 `scene.waypoint_sites/waypoint_labels/waypoint_sites_detail` 与顶层 `waypoint_labels` 保留；GUI `viewer` 除了绿色球标记还可见模型自带的站点，网页只从标签数据生成按钮、不硬编码W1–W5名称。

### 9.3 网页控制台架构：同一进程内的线程分工

- **为什么做网页**：原标定器已证明本地浏览器可用，不增加桌面GUI依赖；网页可同时显示地图、标签按钮、输入框、任务队列和实时小车位置，改起来比命令行跟手；虚拟机浏览器Firefox和MuJoCo窗口可以并排截图，用户体验直观。
- **控制台是什么**：`scripts/run_patrol_web.py` 复用 `PatrolRunner`、地图膨胀、A*、`LimoEnv`、原MPC等组件，增加一个基于 `ThreadingHTTPServer` 的本地服务（默认 `127.0.0.1:8766`，冲突自动+1）和同源HTML/CSS/JS网页。所有静态页面/状态在同一进程内产生，不需要外部数据库/服务。
- **线程如何安全协作**：
  - **主线程**是唯一写 MuJoCo `MjData` 的线程：初始化 `LimoEnv`、`MujocoViewer`、执行所有 `env.step`、更新视角与报告；MuJoCo本身不是线程安全的，所有物理推进都留主线程。
  - **HTTP后台线程**只解析请求和读取快照：`POST /api/mission` 接收目标列表和循环开关，`/api/goto`兼容单点，`/api/stop`停车，`/api/shutdown`关闭；`GET /api/state`返回状态/当前位置/最近结果/历史/任务进度。
  - 共享状态由 `threading.RLock` + `Condition` 保护；HTTP请求把最新指令写入 `request`、递增全局 `revision`，主线程超过已处理版本就取新指令。`revision` 还实现“新任务/停止接管正在执行任务”：旧控制器在下一控制周期检测版本变化，当前段标记 `superseded`，旧任务循环退出，新请求重新规划，避免两个任务同时控车。
  - **主线程绝不阻塞等待网页**：无任务时每0.05s `Condition.wait`并 `viewer.sync()`保持窗口响应；有任务时主线程运行仿真，网页每300ms轮询状态，不参与控制节拍。
- **前端地图为何实时**：Canvas读取的是SLAM地图静态占用PNG数组；当前位置/目标/历史由JSON轮询；当前目标蓝色圆环、红色箭头朝向、任务状态徽章由普通DOM/Canvas绘制，坐标准换沿用标定页公式，确保与标定时看到的世界轴一致。

### 9.4 多节点有序队列、重复与循环的状态机

- **任务数据**：一次 `mission` 是 `{mission_id, targets:[{name,label,query}…], loop:bool}`；目标在提交时逐个通过 `find_waypoint` 解析为点名/标签（接受大小写不敏感的label或name），重复项原样保留。最多50项，避免单任务无限占用；单点旧 `/api/goto` 等价于只有一项且`loop=false`，保持向后兼容。
- **队列顺序**：页面上每点击一次标签按钮/输入加入就在客户端 `queue` 末尾追加一项；可以连续点同一个点多次；每项有“移除”，移除后按剩余顺序重排；需要调整先后时可删掉再加。点“开始任务”才真正把队列发服务器，因此可先选好再出发。队列在浏览器中可编辑；运行中按钮禁用，避免中途编辑造成目标歧义，需要修改先停。
- **执行一次**：主线程按 `requested_position=0…len(targets)-1` 顺序，每次只朝当前 `targets[requested_position]` 走；每到达一个选定节点停稳驻留、`completed_targets+1`，继续下一项直到最后一项到达后 `status=arrived`、任务状态`completed`，停在终点等待新任务。
- **循环执行**：`loop=true` 时，最后一项到达后 `cycles+1`，`requested_position` 归零但**不重置机器人位置**，立即从当前位置对队列第一项重新做A*，如此 `A→B→A→B…` 一直循环。`completed_targets` 是到达次数、`cycles` 是完整整轮数、`completed_legs` 是实际导航段数；网页实时显示。`--max-cycles N` 只用于命令行自动化/测试时自动结束，否则只能点击“立即停止”/Ctrl+C结束，避免无限运行测试挂死。
- **停止/接管**：`stop` 递增 `revision`，当前导航函数在每个控制周期检查 `supersedes`；检测到后立刻用 `(0,0)` 零轮速并退出当天任务，任务状态`stopped`，队列保留在浏览器，可取消循环勾选再开始。关闭窗口`/api/shutdown`或Ctrl+C走`finally`再次零速关仿真写记录；任何异常都不留下持续控制指令。
- **历史只记选中的目标**：`history`每条对应选定节点一次到达（target/target_label/success/error/time/collision/replans/planning_method/safety_guard_events…）。内部A*折点/转点不写入队列历史、不增加`completed_targets`，所以不再出现“明明只选W4和W2却把W3当途经旅程”的行为。

### 9.5 默认直驱：每个选定目标重新 A*，不绕未选标签

- **策略**：`--web-path-mode direct`为默认。每段目标从**当前真实位姿**为起点、所选节点为目标，在膨胀地图上重跑A*。A*中间格子只是算法为绕墙生成的几何搜索足迹，不读标签，也不会把它加入队列或停靠；是否经过某标签附近与是否把它当目标无关，由地图几何决定。
- **为什么每段重新规划而不是一次算完全局**：上次到点允许几厘米滑行/转向误差，真实起点不一定等于标称点；从实测位姿重算可吸收误差，并且刚体状态需要最新速度/航向。循环模式下整圈会反复重算，但如果场地静止则结果稳定；有任何新障碍/偏移可自动重新绕路。
- **回退**：若当前起点在加余量`path_grid`（额外0.06m）不安全格内，则退回基础0.245m膨胀栅格规划，保障仍有路可走；所有点仍受基础栅格安全与滚动保护约束。
- **旧 cycle 模式**：代码仍保留`--web-path-mode cycle`做对照，会沿相邻点名顺序经过中间标签；它**不再是默认**也不在页面说明中推荐，用户不需要启用它。放在这里只为解释历史实现与可复现实验，不纳入正常使用流程。

### 9.6 从连续 MPC 到“直线段停走式”驱动：为什么需要两种控制

- **固定整圈为什么 MPC 就够**：原W1→W2→…→W5→W1路径围绕大场地，转角半径大且已通过平滑留出0.06m余量，MPC连续跟踪验证72.25s、最大误差0.18m、0碰撞。直线与缓弯上持续以0.24m/s跑很高效。
- **任意对角线暴露的难点**：从W4直接到W2的A*最短绕柱路径要在中央柱角附近做较紧的转向。原MPC horizon14、dt0.05、speed0.24只能预见前方约 `14×0.05×0.24=0.168m` 的参考；它偏好低航向误差（Qθ=4）且四轮差速滑移转向比单轨模型更迟响应，于是速度带着切向弯内偏移，实际位置进入安全膨胀带甚至即将碰柱。增大普通路径圆角/余量0.16m及曲率前馈测试仍不够稳定；这是**规划能走通不等于动力学跟踪零误差**。因此交互默认不再用连续MPC硬吃这种急弯，而是换控制方式，而保留MPC作为 `--web-driver mpc` 可选。
- **现在默认 `stopgo` 是什么**：直驱路径经A*和line-of-sight shortcut后得到若干段直线与几何折点；控制采用低速“开到折点停→原地转向到下一段方向→再开”的停走状态机，类似“走一步、转一下”。它不是另一套地图规划器，折点来自A*的几何路径，不是未入队的标签。
- **直线段控制怎么算**：对当前几何目标点，位置误差 `dx=target_x−x, dy=target_y−y, dist=√(dx²+dy²)`，目标方位 `bearing=atan2(dy,dx)`，航向误差 `herr=wrap(bearing−θ)`。航向偏差大于 `max(pivot_tol+6°,12°)` 时先 `v=0`，仅原地给角速度 `w=clip(sign(herr)·(pivot_min_w+kp·|herr|),±0.90 rad/s)`；偏差进入阈值后以 `v=min(speed,max(0.080,1.05·dist))`、`w=clip(2.0·herr,±0.75 rad/s)` 缓慢靠近；接近折点/最终目标的距离阈值分别为0.030m/0.18m。到最终目标后零速驻留0.6s并按终到误差≤0.195m、航向误差≤20°验收。
- **为什么低速下限0.080m/s**：MuJoCo四轮摩擦存在低速死区/滑移，过低轮速命令可能几乎不产生有效位移；最小0.08保证前进有效，随距离平方/比例减速让末段可控。实际结果取决于MuJoCo模型，本段参数按该模型设置，不宣称可直接实车。
- **为什么停走比连续转弯稳**：到折点先耗散速度，原地转向时车体中心不变，不容易向柱角内侧切；转好航向后直线段的横向跟踪误差比连续S弯小；若某一小段出现偏差，最多停下重新对准/重规划。代价是平均速度慢、总仿真时间比连续MPC长；本项目优先“0碰撞到达所选标签”，接受速度折中。
- **恢复策略**：每段记录距目标最近距离，若连续`stuck_timeout=4s`没有至少0.012m进展，则累计 `replans+1`，从当前实际位置重新A*规划并继续（默认`max_replans=4`，超过判失败）；整任务`max_segment_time=100s`。每次到点正常驻留不触发恢复。

### 9.7 真实动力学滚动安全层 `RolloutSafetyGuard`

- **解决什么**：地图安全膨胀/A*只以质点加固定半径判断；MPC/速度控制都有执行滞后和轮胎滑移。即使下一时刻参考在安全格，执行一个控制周期后实际质心可能已越界/碰柱。需要一层独立于规划、直接看物理预测的安全过滤器。
- **怎么预测**：每个控制周期复制当前真实`MjData`（位姿、速度、接触、时间、控制状态，含mocap位置）到 `mujoco.MjData` scratch，`mj_copyData` 保留当前动力学；用同一个`LimoRobot`在该scratch上把候选`(v,w)`保持若干个控制步（每个控制步10个5ms物理子步），每一步后检查 `robot.is_collid()`（`ob_*`/`dyn_*`接触）以及该位姿是否仍位于基础0.245m静态膨胀栅格 free 区。直接前进默认看6个控制步=0.3s；原地转向检查用4步=0.2s（MPC路径用8步=0.4s）。这样包括实际四轮滑移/摩擦非线性，不只是纯运动学直线外推。
- **过滤器规则**：候选安全则发送；若候选轨迹会穿过安全区，先保持转向把速度按 `0.65→0.40→0.20` 比例衰减并重验滚动；仍不安全则尝试零前进、仅按目标/参考方向原地转向（0.2s滚动验证）；还不行尝试零速保持；保证最终候选不前进或为安全动作，最坏情况停车而不是继续撞。
- **作用与边界**：实验截图曾显示未完善的直驱版本上安全层把一次本来会碰撞的动作拦成0碰撞，但仅靠“拦停+重规划连续弯参考”会反复卡住（replan达到上限失败），因此最终默认叠加了9.6的直线段停走式控制，让安全层只在异常时兜底；正常整圈固定巡检的原有路径与测试不依赖它。
- **日志**：每条交互结果 `safety_guard_events` 统计被安全层接管次数；`--no-rollout-guard`仅为调试保留，不建议关闭。关闭或默认连续MPC遇到与真实接触不符的安全风险需自行承担。

### 9.8 新功能相关命令与数据流

```text
# 1) 给已有5点改标签（载入旧YAML，不重标）
.venv/bin/python scripts/annotate_waypoints.py --map maps/my_map.yaml --out maps/waypoints.yaml --load-existing

# 2) 单独检查标签→MuJoCo site/sidecar
.venv/bin/python scripts/map_builder.py --map maps/my_map.yaml --waypoints maps/waypoints.yaml --out maps/generated/my_map_labeled_scene.xml

# 3) 双窗口控制（默认direct + stopgo；不写--headless）
.venv/bin/python scripts/run_patrol_web.py --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --realtime-factor 0.8

# 4) 自动无窗口回归样式（仅用于测试/演示）：按队列顺序执行并写报告
.venv/bin/python scripts/run_patrol_web.py --headless --no-browser --quiet --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --sequence W4 W2 --sequence-loop --max-cycles 2 --report reports/web_loop_selected_only.json
```

- **数据流**：`annotate_waypoints.py` → `waypoints.yaml(label)` + `.audit.json` → `run_patrol_web.py`读YAML并`build_scene`把labels写MuJoCo sites + sidecar → 页面按钮来自label，POST mission target列表 → 主线程每目标A* direct+stopgo+guard → 到达记录history/最终报告。
- **GUI同时显示**：不加`--headless`时主线程同时创建 `MujocoViewer` 和网页；没有MuJoCo窗口只发生在自动化明确传 `--headless`，不是交互控制只能网页。浏览器刷新若仍显示旧界面，按F5或重开服务加载新版。
- **界面操作**：标签按钮/输入回车只加入队列，不立即启动；队列项可重复、可移除；点“开始任务”才发mission；勾选循环才循环；点“立即停止”零速并保留队列；点“结束会话”关闭两侧。任务进度、最近结果、历史承诺仅列选定目标。

## 10 实时2D LiDAR与 `/scan` 发布（第三阶段扩展）

### 10.1 为什么要在 MuJoCo 里补雷达

- **原状**：Gazebo建图阶段的官方模型带激光插件，运行时发布 `/scan`；建图完成只保存了 `pgm+yaml` 快照。MuJoCo巡检模型原来只有四个轮速传感器，`run_patrol.py`/`run_patrol_web.py` 只读静态地图，所以能避开地图里的`ob_*`墙柱，却看不到巡检过程中新出现的人或临时障碍。
- **为何不直接把 Gazebo 的 `/scan` 拿来给 MuJoCo 用**：Gazebo进程在建图结束后关闭，即便保持运行，其机器人位姿、世界、时间戳与MuJoCo里的小车也不是同一套；拿另一仿真的激光做MuJoCo避障会出现感知和动力学不同步。因此新增传感器必须和MuJoCo小车处于同一模型、同一帧、同一物理世界。
- **为何用射线求交而不是在MJCF塞120个 `<rangefinder>`**：MuJoCo的 `rangefinder` 单点测距，要做360°需大量site/sensor并改变模型传感器列表；`mj_multiRay` 一次调用即可对同一原点发120条任意方向射线，直接返回每条命中的几何ID和距离，也便于只把`dyn_*`识别为动态障碍。这是“实时2D LiDAR”在当前仿真里最直接的实现方式，不增加碰撞体、质量或执行器。

### 10.2 传感器模型与射线算法（`env/mujoco_lidar.py`）

- **安装位置**：`env/assets/limo/limo.xml` 和 `scene_template.xml` 的 `base_link` 内新增 `<site name="lidar_link" pos="0 0 0.070" .../>`。相对底盘中心向z上方0.070 m（底盘初始z=0.145998 m，所以世界高度约0.216 m，正好高于底盘碰撞盒、低于墙高），x轴朝车头、y轴朝左，site无质量/接触，不改变车辆动力学。
- **参数**：`Lidar2D(model,data, site_name="lidar_link", robot_body_name="base_link", frame_id="base_link", num_rays=120, max_range=4.0, min_range=0.05, scan_hz=10.0)`。
- **扫描角度**：第k条射线 `θ_k = angle_min + k·Δ`，`k=0…119`，`angle_min=-π`，`Δ=2π/120=0.0523599 rad=3°`，`angle_max=angle_min+Δ·119=π-Δ=3.089233 rad`；0°对应机器人局部x正前方，正角逆时针向左。
- **射线方向**：从当前 `data.site_xpos[site_id]`取世界原点，从 `data.site_xmat[site_id]`取旋转矩阵R；局部平面方向 `[cosθ,sinθ,0]` 旋转到世界得 `d_world=cosθ·R[:,0]+sinθ·R[:,1]`，将z置0并归一（防止数值漂移/倾斜）；这样扫描随小车位置、航向实时旋转。
- **求交**：调用 `mujoco.mj_multiRay(model, data, origin, directions.reshape(-1), None, True, robot_body_id, geom_ids, dist, None, N, max_range)`；`flg_static=True`包含静态几何，`bodyexclude=robot_body_id`排除机器人全部geom（含轮、底盘），不依赖只检查某一geom。一次调用获得120个射线距离和命中geom ID。
- **有效性与单位**：`geom_ids>=0 & finite & dist>=0 & dist<=max_range`视为命中；无命中或超出量程为`inf`；返回 `ranges`（米，120项）、`hit_points`（命中点世界xy）、`hit_geom_ids`、`hit_ranges`（后三个仅内部数据，不发给ROS）。距离为几何表面欧氏距离；`range_min=0.05`、`range_max=4.0`。static OB盒和动态`dyn_person_hull`都会命中，地面（水平面在z=0，射线z≈0.216）通常不命中。
- **为什么`frame_id=base_link`**：`lidar_link`与`base_link`姿态相同，只在z方向差0.070 m，2D平面扫描xy与角度等价；用`base_link`作为LaserScan的frame_id 2D数据即可无额外静态TF显示/使用。若后续做三维点云或相机需要单独发布 `lidar_link→base_link` TF，本2D情形不引入额外变换。
- **验证**：空场 `limo.xml` 下120线全`inf`；正式地图重置在W1、朝向第一段路径，有限距离>90条且量程均≤4m；W1→W2前向射线（索引60，角度0）命中北侧墙面约>1.5 m；左向射线命中柱/墙约0.4–1.2 m。未修改场景几何、质量、四个速度执行器与四轮模型测试。

### 10.3 `LimoEnv` 中的扫描调度与接口

- **什么时候扫描**：`LimoEnv.__init__(..., lidar=None, scan_publisher=None, scan_period=0.1)`；`--publish-scan`/`--live-lidar`/`--dynamic-person` 使`lidar=True`并构造`Lidar2D`；不启用时完全不创建雷达、无额外开销，旧测试/默认巡检不受影响。
- `env.scan()`：读取当前 `data` 产生一帧dict；记录 `last_scan`、`scan_count`；返回字段 `frame_id/sim_time/angle_min/angle_max/angle_increment/time_increment(0)/scan_time(0.1)/range_min/range_max/ranges`，以及内部用 `hit_points/hit_geom_ids/hit_ranges`。它是同步的即取即用，实时避障直接消费它，不依赖UDP/ROS是否在线。
- **调度**：`LimoEnv.reset()` 先 `mj_forward`、调用 `_on_reset()` 放置动态物，再以 `sim_time=0` 扫描，并在有publisher时立即发首帧。每次 `step` 在 `frame_skip` 个物理子步前调 `_before_physics_substep(t)`，推进 `sim_time+=dt` 后调 `_after_control_step()`（动态物移到新时间、`mj_kinematics`），然后 `_maybe_publish_scan()`：当 `sim_time ≥ next_publish_time` 只扫一次并发送，下次阈值+`scan_period=0.1 s`。所以物理20Hz/控制20Hz下是10Hz（按仿真时间）激光；不另开线程，不在回调中阻塞物理。
- **与播放倍率关系**：`--realtime-factor`在`LimoEnv.step`末尾按墙钟节流。r=1时约10Hz墙钟；r=0.5半速时仿真时间仍10Hz但墙钟约5Hz。ROS消息header.stamp由桥用墙钟时间`node.get_clock().now()`；`scan_time=0.1`是标称仿真扫描周期。要实时发布频率约10Hz须用 `--realtime-factor 1.0`。

### 10.4 `/scan` 发布桥：为什么跨进程、怎么传、怎么发

- **核心矛盾**：项目运行环境`.venv`是Python3.12.14（MuJoCo/CasADi），ROS2 Humble的`rclpy`/`sensor_msgs`为系统Python3.10编译；在`.venv`里装`rclpy`不现实，也不应污染ROS系统Python。因此MuJoCo进程不直接import ROS，只产生扫描并发送纯Python UDP；另一个系统Python3.10进程负责`rclpy`节点。
- **发送端 `env/ros_scan_publisher.py`**：
  - `ScanUdpSender`：标准库`socket.AF_INET, SOCK_DGRAM`，向`127.0.0.1:8767`（可`--scan-udp-port`改）发送JSON，`sent_count`计数；只在本机回环。
  - `Ros2ScanPublisher`：包装sender；`--publish-scan`时用`publisher_from_args()`创建，默认`auto_start_bridge=True`时用`/bin/bash -c`清理继承的`VIRTUAL_ENV/PYTHONHOME/PYTHONPATH/CONDA_PREFIX`，`source /opt/ros/humble/setup.bash`，`exec /usr/bin/python3 scripts/ros2_scan_bridge.py --udp-port 8767 --topic /scan`启动桥；关闭时关闭socket并terminate/kill桥子进程。若桥启动0.6s内已退出则报`RuntimeError`并提示手动启动。`--no-scan-bridge`只用sender（自行运行桥）。
  - JSON协议在 `utils/laserscan.py`：`scan_to_json_payload(scan)` 将120项ranges中的`inf`→`null`（严格JSON，`json.dumps(..., allow_nan=False)`可解析）；保留`frame_id, angle_min/max/increment, time_increment, scan_time, range_min/max, ranges, sim_time`；不发送内部`hit_points`。桥 `scan_json_to_ranges(payload)`把`null`→`math.inf`。
- **桥端 `scripts/ros2_scan_bridge.py`**：
  - 只在系统Python3.10里`import rclpy`与`sensor_msgs.msg.LaserScan`；创建ROS2节点`limo_mujoco_scan_bridge`，`create_publisher(LaserScan, args.topic, 10)`，默认topic `/scan`。
  - 绑定UDP `127.0.0.1:8767`非阻塞并创建5ms定时器轮询收包；每收到一帧构造`LaserScan`：`header.stamp = node.get_clock().now().to_msg()`（墙钟时间）、`header.frame_id = payload["frame_id"]`（默认`base_link`，可`--frame-id`覆盖）、`angle_min/max/increment/time_increment/scan_time/range_min/max`从payload、`ranges=scan_json_to_ranges(payload)`、`intensities=[]`，立即`publish(msg)`。每100帧打印节点日志。坏JSON/坏字段只warning丢弃，不影响MuJoCo主进程。
  - 为什么用UDP而不是共享内存/文件：每帧只有约120个浮点（2KB级）、10Hz localhost，标准库socket足够简单；控制/避障用的是同进程`env.scan()`，UDP丢帧不会影响实时安全控制，只影响外部订阅者。跨进程不引入新pip依赖，不把ROS消息类型带进MuJoCo核心。
- **入口**：`run_patrol.py`和`run_patrol_web.py`都从共用`build_arg_parser()`继承`--publish-scan --scan-topic --scan-udp-port --no-scan-bridge`；`run_patrol.py`的`LimoEnv`在`run()`内传`lidar=args.publish_scan`与发送器，`run_patrol_web.py`在`main()`按`lidar_requested=live_enabled or publisher is not None`构造环境。`env.close()`负责停桥；不启用扫描时行为与原版本相同。

### 10.5 `/scan` 已验证内容与待VM确认边界

- **自动测试合同**：`test_lidar_live.py::test_04`验证120项范围、严格JSON（inf→null）、UDP本机socket收发、用伪`sensor_msgs.msg.LaserScan`类构建消息后的字段（frame_id/stamp/angle_increment/ranges/range_max）；`test_01–03`验证实机（仿真）LiDAR数据、静态/动态命中与动态层。
- **UDP实测**：`run_patrol_web.py --headless --sequence W2 --publish-scan --no-scan-bridge`在一段5.95 s仿真内本机抓到60帧，每帧120项，字段完整；固定 `run_patrol.py` 整圈72.25 s仿真抓到723帧，每帧120项，仿真时间间隔0.1 s。它们验证的是MuJoCo→UDP数据端；**ROS2实际`ros2 topic list/hz/echo`需在有ROS2 Humble的Ubuntu VM执行**（宿主机Windows未安装ROS2）。桥脚本已通过Python编译和伪LaserScan字段测试，但未在此处执行真实`rclpy`；VM可先自动`--publish-scan`，失败则用两个终端手动桥+`--no-scan-bridge`验证。
- **边界**：`--publish-scan`只装雷达/发`/scan`，不自动启动态避障；`run_patrol.py`当前只支持LiDAR/发布，仍走原固定静态路线；实时动态层在`run_patrol_web.py`的`--live-lidar`/`--dynamic-person`扩展中启用。激光最大量程4m、360°水平扫描，不含高度/三维信息，不依赖相机。

## 11 实时动态障碍感知与动态避障（第三阶段扩展）

### 11.1 动态障碍如何进入同一 MuJoCo 世界（`env/dynamic_world.py`）

- **对象**：`PersonScenario(mode="standing"|"crossing", start, end, radius=0.20, height=0.90, speed=0.20)`；`standing`默认start=end=`(2.45,0.80)`（W1→W2直线路径上），`crossing`默认从`(3.45,1.20)`沿y=1.20竖直到`(1.95,1.20)`以0.20 m/s横穿（CLI默认值）。位置随时间线性插值/夹紧终点，start时间0；半径/高度可命令行覆盖。code内还保留`appear`模式定义，但公开CLI只暴露已验证的`off/standing/crossing`，不在正常使用中宣称“支持任意突然生成”。
- **怎么注入**：`inject_dynamic_person(scene_xml, out_xml, radius,height, body_name="dyn_person")`读取生成的静态场景XML，在`</worldbody>`前插入：
  `<body name="dyn_person" mocap="true"><geom name="dyn_person_hull" type="cylinder" size="0.20 0.45" pos="0 0 0.45" rgba="0.95 0.35 0.15 1.0" .../></body>`；输出到`maps/generated/<map stem>_dynamic.xml`（新文件），不覆盖正式`my_map`/静态场景；橙色圆柱在MuJoCo窗口中可见。
- **为什么用mocap圆柱而不是自由关节、也不是用另一套假数据绘图**：mocap物体运动由 `data.mocap_pos` 直接控制，轨迹确定可复现，不需要给行人配执行器/关节控制；它仍是有碰撞几何的body，会参与MuJoCo `mj_step` 的接触与`mj_multiRay`射线求交，这样“雷达看到的人”和“车会撞的人”是同一个几何。圆柱形状是课程级动态障碍测试夹具，不是做人；本文不宣称人体轮廓/行为识别。
- **动态同步 `DynamicLimoEnv(LimoEnv)`**：继承环境，reset调用`_apply_person(0)+mj_forward`；`_before_physics_substep(t)`在每个物理子步前把 `mocap_pos = person.position_at(t)`，`_after_control_step()`在控制步结束后把位置更新到新`sim_time`并`mj_kinematics`。这样10×5ms物理子步中的每个子步，人、车、接触/射线在同一时间；扫描读取的`data.geom_xpos`反映当前位置，不是上一帧旧位置。
- **碰撞语义**：`LimoRobot.is_collid()`由“仅`ob_*`”扩展为`ob_*`或`dyn_*`；因此机器人碰到`dyn_person_hull`计入`collision_steps`并判失败，不能把“撞到人但没撞墙”漏掉。原静态场景无`dyn_*`，原测试/行为不变。

### 11.2 从一帧LiDAR到动态安全栅格（`env/live_avoidance.py`）

- **输入过滤**：`LiveObstacleMap.update(scan)`遍历`hit_points/hit_geom_ids/hit_ranges`，用`mujoco.mj_id2name(..., mjOBJ_GEOM, gid)`只保留名称以`dyn_`开头的命中点；静态`ob_*`本就在SLAM静态栅格，地面/机器人不在动态层重复计。命中点世界坐标xy栅格化为`hit_mask`；`last_dynamic_hit_count`记录命中点数，最近表面距`last_clearance_m`取`hit_ranges`中最小值。
- **三种动态半径（由静态栅格的尺寸关系自适应）**：记静态基础栅格（robot_radius0.18+margin0.04+半格0.025=0.245 m），带弯道余量的静态`path_grid`为0.305 m；`LiveObstacleMap`默认
  - `inflation_radius = max(0.245, 0.305) + 0.035 = 0.34 m`（基础规划动态层）；
  - `path_inflation_radius = 0.34 + (0.305-0.245) = 0.40 m`（带弯道余量的A*规划动态层）；
  - `safety_radius = max(0.245, 0.34-0.035) = 0.305 m`（运行时安全校验/停车判断层）。
  每次对`hit_mask`做 `distance_transform_edt(~hit_mask) * resolution`，距离≤对应半径的cell标为动态阻挡；分别叠加到静态基础栅格/静态path栅格/静态安全栅格，生成`grid`/`path_grid`/`safety_grid`的副本。静态地图数据不改，离开障碍后下一帧重新计算相应动态mask即清除。
- **为什么三层？** 机器人外接圆约0.172 m，动态命中只是离散表面点，栅格化为cell中心至多带半格（~0.035 m）误差，停走式又有厘米级转角跟踪误差。如果规划层只按0.245 m，实际跟踪一偏就进安全区甚至碰；只按0.34 m做执行校验又可能把正常跟踪误差误报成阻挡。因此用0.305 m作为“真实安全底线+光栅/跟踪容忍”，0.34 m作为基础规划余量，0.40 m为A*/视线弯道留空间；规划严于执行，执行层仍比实际车半径多约0.133 m，形成分层容错。可用`--lidar-dynamic-inflate`显式覆盖基础规划半径（随后 safety/ path 由算法按同样extra清晰关系重算）。
- **校验函数**：`is_free_world(x,y)`使用`safety_grid`；`segment_is_clear(start,end)`在`state→target`线段上以 **0.005 m** 间隔采样（和`run_patrol._segment_is_free`相同密度），所有采样点都必须安全，否则认为路径被动态障碍截断；`path_is_clear`对多段折线逐段调。**为什么必须同采样密度**：调参中曾因为shortcut以0.005 m接受、运行时以0.01 m检查/不同t采样对齐导致一条短线被判阻断，反复重规划而仿真时间不前进；统一0.005 m并做端点吸附后解决。
- **状态字段**：`live_updates`扫描次数、`dynamic_stops`动态停车/等待触发控制步数、`dynamic_replans`动态重算次数、`dynamic_wait_s`等待累计秒、`min_dynamic_range_m`整个到达过程中最小动态表面距离、`live_lidar_enabled`是否启用；写入每段result与报告。

### 11.3 规划与控制的实时接入（`scripts/run_patrol_web.py`）

- **开关与参数**：`--dynamic-person standing|crossing` 自动把`live_enabled=True`且给`LimoEnv/DynamicLimoEnv`启用LiDAR；`--live-lidar`也可单独开实时层（无行人时动态命中数为0，等同静态巡检，但报告`live_lidar_enabled=True`）。`--person-start X Y`/`--person-end X Y`/`--person-radius`/`--person-height`/`--person-speed`/`--lidar-dynamic-inflate`/`--live-wait-timeout 30`。未传这些参数时`live_enabled=False`，函数走原分支（不改变已验证的11项和固定路径行为）。
- **初始地图与层**：`main()`中完成`PatrolRunner`、场景注入/`DynamicLimoEnv`创建/reset后，创建`runner.live_obstacles=LiveObstacleMap(runner.gridmap, runner.path_grid, env.model,...)`并用`env.scan()`更新；`summary["live_lidar"]`写入是否启用、射线数、量程、频率、`publish_scan`、topic；`summary["dynamic_person"]`记录测试夹具参数。
- **扫描频率与周期**：`_run_to_waypoint_stopgo`每进入/维持一个控制循环都 `refresh_live()`：`scan=env.scan(); live.update(scan); live_updates+=1`，更新`min_dynamic_range`；即使原地等待或转对方向也持续扫。`env._maybe_publish_scan()`独立按10Hz发UDP；两种扫描调用只是同一`data`的纯查询（不推进物理），不影响轨迹。ROS `/scan`发送频率与运动控制频率解耦。
- **动态规划（`plan_corners`）**：
  1. 起点/目标仍在`live.path_grid`（0.40 m）为空闲时，用`live.path_grid`做A*；否则若在`live.grid`（0.34 m）可用则用基础规划层；若当前位姿已在规划缓冲区但仍在`safety_grid`（0.305 m）内，则允许用`safety_grid`做恢复性A*，避免明明还能动却永远等待。
  2. **端点吸附**：A*的起终点先吸附到所用安全栅格中对应空闲cell中心再搜索；`_shortcut_path`得到中心折线后，在最前补真实起点、末尾补真实终点。原因：原A* `raw[0]`直接用实际浮点起点，沿网格斜角的格中心连线可能穿过相邻阻挡格角点；细采样会检查出“A*给定下一步路径其实擦墙”，再加上停走式0.03 m判到折点会把小折点跳过，产生反复动态重规划循环。吸附后先走到cell中心（等价小段对准），并在附加0.06 m余量的规划栅格上走，避免切角。
  3. **A*端点被占时不要调用上游A***：若目标或当前cell暂时被动态mask挡住，直接抛“无路”让外层零速等待，而不是调用 `Astar` 用被占goal做完整搜索；上游A*对不可达目标可能长时间/爆炸式扫描并卡住控制线程（实测遇过）。若动态命中存在且A*找无路，外层继续零速扫描等待，不让步进时间停死。
  4. **动态不可达/等待**：`--live-wait-timeout=30 s`内每控制步发`(0,0)`，`live_stops`/`live_wait`累计并继续`refresh_live()`；若人离开/路径恢复，重新A*继续；超时则安全失败（例如`dynamic obstacle blocks all A* routes beyond live_wait_timeout`或too close），绝不强行前进。
  5. **segment被截断**：在stopgo每步前进/原地转向前检查 `live.segment_is_clear(state[:2], target_pt)`；若动态障碍进入当前直线段，`dynamic_block=True`、`dynamic_replans+=1`、不执行旧方向（不推进旧路径），外层从当前实际位姿重新A*（不受静态`max_replans=4`限制，但受100 s总段时间与等待超时约束）；`dynamic_stops`记录触发。
  6. **微小折点/对准容差**：启用实时层时内部几何折点到达tol由0.030 m收紧到0.004 m，必须真正到cell中心再转下一段，不走3 cm就切内角；大角度原地转向期间不再把“位置没变”算作卡死无进展（`_stuck_timeout`仅管平移），否则绕障转向刚开始就被重规划打断。
  7. **终点朝向**：`stopgo`到达最终0.18 m范围后，若航向与目标朝向差>max(pivot_tol,3°)，先原地低速转向对准，再进入原来的0.6s零速驻留；最终仍按≤0.195m、≤20°验收。这是为动态绕行后从非常规方向抵达目标补齐朝向，不改变固定路径正常终验。
- **已有 `RolloutSafetyGuard` 仍叠加**：它每周期拷贝真实`MjData`（含mocap位置）到scratch做真实MuJoCo滚动（前进0.3 s/转向0.2 s），检查接触通过更新后的`robot.is_collid()`包含`dyn_*`，并检查静态0.245m基础格。动态减速规则仍是：不安全候选先降速65%/40%/20%重验；仍不行零前进试转向/零速。它负责物理接触/滑移兜底，动态A*层负责“从全局路径上绕开/等待”，两者互补，不是一套替代另一套。
- **为什么动态扩展只在 `run_patrol_web.py`**：网页任意目标/队列需要应对动态偏离的路径和多次从实际位姿重算，`stopgo`框架已逐折点停止便于插入实时检查；`run_patrol.py`是固定的已验证整圈MPC，不随意把其状态机改成动态而破坏原验收。两者都支持LiDAR和`/scan`发送；动态避障入口是`run_patrol_web.py --dynamic-person ...`或`--live-lidar`。

### 11.4 动态避障实测与边界

- **新增自动测试（`test_lidar_live.py` 6项）**：`test_01` 空场limo.xml 120线全无回波、字段；`test_02` 真实地图LiDAR看到≥90条静态回波、前向>1.5 m、左向0.4–1.2 m；`test_03` 动态圆柱命中`dyn_person_hull`（最近表面距离≈0.466 m）、LiveObstacleMap新增动态阻挡、W1→W2直线被截断、移走行人后动态mask清零且直线恢复；`test_04` JSON/UDP/伪LaserScan；两个集成用例分别运行`--headless --dynamic-person standing`/`crossing`，断言成功、0碰撞、到达W2、`live_updates>100`、`dynamic_stops>0`、`dynamic_replans>0`、`min_dynamic_range_m>0.20`、终到<0.20m、航向≤20°。
- **最终实测结果（本地Windows Python3.12.14 + MuJoCo4.2.0，`--headless`）**：

| 动态场景 | 到达 | 碰撞步 | 动态重规划 | 动态触发停车步数 | 动态等待 | 最近动态表面距离 | 终到位置/航向误差 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `standing`（(2.45,0.80)静止行人） | W2 | 0 | 1 | 1 | 0 s | 0.3985 m | 0.0018 m / 2.78° |
| `crossing`（y=1.20、x=3.45→1.95、0.20m/s） | W2 | 0 | 2 | 28 | 1.3 s | 0.3025 m | 0.0009 m / 2.96° |

  全测试套件：`test_limo_map.py` 11项 + `test_lidar_live.py` 6项 = **17项，16.136 s OK**；局部单跑新测试6项约9.76 s。表中“动态重规划”是事件数，“动态触发停车步数”是20Hz控制步（28步=约1.4 s，和`dynamic_wait_s=1.3`为不同计时口径，均取报告字段）。
- **边界**：动态避障只在这套MuJoCo仿真、这些已验证的圆柱行人路径/速度参数上测试；不包含相机/视觉人体识别，不依赖真实行人行为预测，不保证真实人群或面对面冲来的移动目标一定可避开；若人堵住唯一通道会停车等待，超过30s按安全失败退出（不是无限循环）。默认未加`--live-lidar`/`--dynamic-person`仍为静态SLAM地图避障。不能把这些数据写成实车/真实人体验证；实车仍需传感器融合、真实标定、独立急停与认证级安全设计。

## 12 选型与放弃项边界

- **为何不用官方 MuJoCo limo_pro 原模型**：不是同车参数（LIMO Pro，3 kg/track0.13/r0.05），原方案明确禁止；但参考了它“四轮四电机差速”的拓扑。
- **为何不用端到端RL/视觉学习**：原项目已有PPO演示，但本任务要求地图可验证、A*全局路径、MPC可解释跟踪；学习策略不满足路径连通、逐点到达<0.2m验收，训练维护成本高。
- **为何不引入Nav2全导航栈**：原项目已有A*+MPC接口可复用；任务阶段2.5只要求产生地图，因此只用`nav2_map_server/map_saver_cli`，不把完整Nav2依赖带入MuJoCo。
- **为何不做未知world自动探索**：当前`--auto`轨迹跟踪固定YAML路线；真正未知场需要frontier exploration（`/map`自由-未知边界聚类、信息增益、探索结束条件、动态重规划），本次未实现；现场采用手动建图已通用。
- **为何不直接用实车**：原方案硬约束无ROS2桥接，本项目完成MuJoCo仿真；实车需新后端与实车参数标定，已在TODO列明，本次未实施。
- **何时不能用当前自动转向**：实车`/limo_status.motion_mode`若不是0而是Ackermann1/全向2，当前四轮差速原地旋转方法无效；必须先切模式/改控制器。
- **为何默认仍用A*而不换RL/端到端模型**：交互目标每次动态指定，A*能毫秒级给出确定性绕障路径，改动地图或目标即可复用；RL需重新训练/验证且不可解释，不适合作为课程里可检查每步路径连通与碰撞原因的工具。
- **为何不用全局采样规划器（RRT/PRM）替换A***：当前地图栅格规整、障碍静态且小，A*足够且易；RRT随机采样路径抖、可复现性差、还需要额外平滑；PRM构图预处理对频繁变化的目标/现场复用收益低。若换更大/高维实车环境可再评估Hybrid A*或采样规划，本阶段不引入。
- **为何不把所有转弯都改成停走式**：固定整圈MPC已验证快速平滑、误差合格，全部停走会变慢；只在网页任意目标直驱默认采用stopgo补偿急弯风险。需要速度演示时可显式`--web-driver mpc`但应关注安全层介入及是否卡死。
- **真实车辆迁移仍受限制**：停走式控制与滚动安全层目前只在MuJoCo工况验证；实车轮胎/电机延迟、激光定位误差、脚轮阻力不同，仍需按TODO确认mode0、低速标定并做独立硬件急停。网页/标签/YAML/site/sidecar部分与平台无关，可直接复用。
- **为何不直接用Gazebo的 `/scan` 做MuJoCo动态避障**：Gazebo进程和MuJoCo小车位姿/时间/世界不共享；扫描必须来自同一MuJoCo物理状态才能同时用于判断碰撞和规划。因此用MuJoCo内 `mj_multiRay` 实时射线，Gazebo雷达只在建图阶段使用。
- **为何不把 `rclpy` 装进项目 `.venv`**：项目Core是Python3.12，ROS2 Humble的rclpy是系统Python3.10编译；混装会导致ABI/依赖污染且破坏独立复现。用独立桥进程+UDP，MuJoCo主流程保持无ROS依赖；真实避障直接读同进程激光，不依赖UDP/ROS是否订阅。
- **为何动态障碍用三层半径/停走式/等待而不硬绕**：激光表面点经过栅格量化与跟踪容差，单一0.245 m边界容易被正常跟踪误差触发或误切内角；0.305安全层（比实际0.172 m半径多约0.133 m）、0.34规划层、0.40弯道层分别承担执行兜底、规划余量、转弯空间。对被堵死/目标暂不可达，纯局部绕行可能无解或抖动，先零速等待再恢复A*更安全；验证用合成mocap圆柱，不含真实行人检测与预测，不能外推到真实人群安全。
