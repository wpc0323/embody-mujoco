# LIMO MuJoCo 巡检项目 · 任务报告

> **一句话结论**：第一阶段已完成“Gazebo/ROS 真实 SLAM 建图 → 地图质量自动验收 → 标定巡检过程点 → MuJoCo LIMO 四轮差速五点闭环巡检”；第二阶段已扩展“点语义标签 → 标签写入 MuJoCo 站点元数据 → 网页多节点队列/重复/循环 → 逐目标 A* 直驱避障 → 直线段停走式跟踪 + 动力学安全层”，并在虚拟机中完成双窗口界面联调。**实车闭环尚未实现，已另列 TODO**。  
> 代码仓库：[wpc0323/embody-mujoco](https://github.com/wpc0323/embody-mujoco)（fork 自 `hyh15986793160-sys/embody-mujoco`）  
> 工作分支：`feature/limo-patrol-wip`；基线 `main` = `211a862`

---

## 1. 任务目标与完成度

原方案要求用课程 LIMO 在 MuJoCo 中完成地图导入、A* 规划、MPC 跟踪、多点巡检；阶段 2.5 借用 Gazebo/ROS 的激光与 `slam_toolbox` 产出一张真实 `pgm+yaml` 地图。最终把 Gazebo 建图环境也迁入本项目，不再依赖旧 yolo 仓库。

| 原方案交付/验收项 | 状态 | 说明 |
|---|---|---|
| 自写 `env/assets/limo/limo.xml`，可直接加载 | ✅ | 四轮差速、4 速度执行器、4 jointvel、地面/光照/可视化 |
| `LimoRobot` 复用 `set_ctrl/get_state/get_pos/get_yaw` | ✅ | 原地转向、直行、四轮速度映射均有自动测试 |
| Gazebo world + 官方 LIMO + `/scan` + SLAM + `save_map.sh` | ✅ | 官方 `limo_description/urdf/limo_four_diff.xacro` 四轮差速；真实地图已保存，质量验收9/9 PASS |
| `maps/my_map.{pgm,yaml}`、waypoints | ✅ | 虚拟机工作区已保存并提升为正式名；五巡检点与地图同 `map` 坐标 |
| `maps/demo_map.{pgm,yaml}`、`demo_waypoints.yaml` | ✅ | 6 m×6 m、120×120、0.05 m 手画单测地图；已修正PGM朝向 |
| `map_builder.py` 一条命令转场景+栅格 | ✅ | 障碍合并 `ob_*` box、四边界墙、膨胀栅格 |
| `run_patrol.py` 一条命令巡检，支持 `--headless` | ✅ | W1→W2→W3→W4→W5→W1，成功、无碰撞、无重规划 |
| 自动测试 `test_limo_map.py` | ✅ | **11 tests，全部 OK**（虚拟机实跑5.105 s） |
| README/报告：模型参数、地图转换、sim-to-real | ✅ | 本报告；根README加入口 |
| 一键手动/自动建图与地图标定工具 | ✅（附加） | `run_mapping.py`、`annotate_waypoints.py`、`check_map.py`；自动模式适合默认场地，任意未知图需另做frontier探索 |
| 标定页语义标签与唯一性校验 | ✅（第二阶段） | 每点可编辑 `label`，旧五点文件可载入只改标签；虚拟机保存为 home/fly/2333/wd1/W5 |
| 标签转换进 MuJoCo | ✅（第二阶段） | `build_scene(..., waypoints=...)`生成5个 `wp_<name>__<label>` 视觉 site + `<scene>.waypoint_tags.json`；不改碰撞/质量 |
| 网页多节点任务队列、重复与循环 | ✅（第二阶段） | 网页+MuJoCo双显；一次选多项、可重复/删除/清空；循环到队尾回第一项直到停止；虚拟机界面已联调 |
| 任意选定节点直驱避障 | ✅（第二阶段） | 默认 `direct+stopgo`：每目标从实际位姿A*、视线直线段、折点停稳原地转向再直行；仅选定点计到达 |
| 交互自动回归 | ◐ | 原11项 `unittest`仍全过；新增 `--headless --sequence ... --sequence-loop --max-cycles N`入口；完整新场景尚未全部纳入unittest |
| 实车现场建图/巡检 | ⏳ 后续 | 通用地图工具和标定器可复用；真实 `/cmd_vel` 后端、实车launch、实车标定未做，见 [LIMO巡检_实车部署TODO.md](LIMO巡检_实车部署TODO.md) |

**核心固定巡检自动验收已通过，第二阶段交互功能已完成界面联调；不是“实车系统已交付”。**

---

## 2. 最终验收结果

### 2.1 地图质量：PASS 9/9

`maps/my_map.yaml`（最终官方四轮差速模型自动覆盖路线产物 `my_map_auto_partial.*` 提升正式名）实测：

```text
shape=159x160, resolution=0.05 m, origin=[-3.96,-3.99,0.0]

[PASS] known_area 1.000
[PASS] free_area 0.951
[PASS] occupied_noise 0.054 (<=0.20)
[PASS] free_region_closed_by_walls 0.962 (>=0.85)
[PASS] expected_arena_coverage 1.000
[PASS] outer_wall_surfaces: south 1.0, north 0.988, west 1.0, east 1.0
[PASS] inner_wall_surfaces: divider_south 1.0, divider_west 1.0
[PASS] central_pillar_surfaces: 四边全部 1.0
[PASS] waypoints_free_and_connected: 5点自由且 A* 全连通
RESULT=PASS passed=9/9
QUALITY=PASS
```

![地图质量检查与自动验收 PASS](docs/images/quality_check_pass.png)

### 2.2 MuJoCo 五点闭环巡检：success=True

`reports/patrol_run.json` 实测：

| 指标 | 实测 |
|---|---|
| 任务成功 | **True** |
| 碰撞 | **collision_free=True，collision_steps=0** |
| 访问顺序 | **W1 → W2 → W3 → W4 → W5 → W1**（回起点） |
| 最大终到距离误差 | **0.180895 m < 0.20 m** |
| 最大航向误差 | **0.18836° < 20°** |
| 总仿真时间 | **72.25 s**（dt=0.005 s，控制20 Hz） |
| 重规划次数 | **0** |
| 自动测试 | **11/11 通过** |

各段：

| 段 | 规划路径 | 时间 | 终到误差 | 航向误差 | 碰撞 | 重规划 |
|---|---|---:|---:|---:|---:|---:|
| W1→W2 | rounded_bezier 0.60，raw 30 pts | 5.10 s | 0.1768 m | -0.00° | 0 | 0 |
| W2→W3 | rounded_bezier 0.60，raw 50 pts | 15.20 s | 0.1774 m | +0.18° | 0 | 0 |
| W3→W4 | rounded_bezier 0.60，raw 75 pts | 20.35 s | 0.1741 m | +0.06° | 0 | 0 |
| W4→W5 | rounded_bezier 0.60，raw 48 pts | 15.05 s | 0.1726 m | +0.19° | 0 | 0 |
| W5→W1 | rounded_bezier 0.60，raw 43 pts | 13.55 s | 0.1809 m | +0.19° | 0 | 0 |

![MuJoCo 巡检成功指标](docs/images/patrol_headless_result.png)

![MuJoCo 窗口：巡检世界与绿色过程点](docs/images/mujoco_patrol_scene.png)

![MuJoCo 窗口中 LIMO 沿蓝色规划路径前往下一个过程点](docs/images/mujoco_patrol_running.png)

### 2.3 自动验收测试

```bash
.venv/bin/python -m unittest -v test_limo_map.py
# Ran 11 tests in 5.105s
# OK
```

![11 项自动测试全部通过](docs/images/unit_tests_passed.png)

- `TestLimoModelAndMotion`：MJCF参数/质量/执行器/传感器、差速符号映射、直行2m、原地90°、`LimoEnv`20Hz。
- `TestMapConversionAndAlignment`：demo地图9个已知世界点（含故意上下不对称点）、路径膨胀、A*三段+回程、生成场景`ob_*`与占用重合。
- `TestRealMapAndPatrol`：真实地图`check_map`9/9 PASS；真实5点headless巡检全部指标。

### 2.4 第二阶段扩展验收结果

| 验收项 | 虚拟机/代码实测状态 | 证据或边界 |
|---|---|---|
| 旧 waypoints 载入并修改标签 | ✅ | 现有5点无须重标；`--load-existing` 载入后依次设 `W1=home、W2=fly、W3=2333、W4=wd1、W5=W5` 并保存回YAML |
| 标签唯一性/安全校验 | ✅ | 空标签、与已有点标签重复、与点名冲突均被服务端拒绝（本地接口单测返回400/409）；合法保存含5个label |
| MuJoCo标签转换 | ✅ | `scene_sites=5`；5个site可由 `mj_name2id` 按 `wp_W1__home` 等名称找到；`.waypoint_tags.json`逐点保存index/name/label/x/y/site |
| 网页+MuJoCo双窗口 | ✅ 界面联调 | 虚拟机同屏显示MuJoCo实时窗口与 `127.0.0.1:8766` 网页；地图、标签、位置、队列正常 |
| 多节点队列/重复/循环 | ✅ 界面联调 | 网页加入 `wd1、fly` 两项并勾选循环，点击开始后显示“任务已接收（循环执行，直到点击立即停止）：W4「wd1」→W2「fly」”；并排MuJoCo窗口可见小车运行轨迹 |
| 只到选定节点直驱避障 | ✅ 最终实现 | 默认 `--web-path-mode direct --web-driver stopgo`；`via`不再产生，结果历史只计选定目标；A*内部弯点只作几何转折不写入任务节点 |
| 新交互自动量化报告 | ◐ 待归档 | 提供无窗口 `--sequence ... --sequence-loop --max-cycles N --report ...` 生成结构化报告；本轮未收到最终长时循环JSON，故不编造PASS次数或成功率；原11项自动验收结果保持通过 |

 ---

## 3. 具体怎么做的

### 3.1 LIMO MuJoCo 模型

`env/assets/limo/limo.xml` 自写MJCF，依据课程实车URDF（非LIMO Pro）：

| 参数 | 值 |
|---|---:|
| timestep / integrator | 0.005 s / `implicitfast` |
| 底盘质量 `base_mass` | 2.1557 kg |
| 每轮质量 ×4 | 0.5 kg |
| 车辆总质量 | 4.1557 kg |
| wheelbase | 0.20 m（轮 x=±0.10） |
| track | 0.14 m（轮 y=±0.07） |
| wheel radius / width | 0.045 m / 0.045 m（半宽0.0225） |
| base collision box | 0.13×0.12×0.10 m → half size 0.065 0.06 0.05 |
| base z / wheel z offset | 0.145998 / -0.100998 m |
| 执行器 | 4 × velocity，`kv=5`，`ctrlrange±30 rad/s` |
| 传感器 | 4 × jointvel |

`LimoRobot.set_ctrl(v,w)` 映射（r=0.045, track=0.14）：

```text
ω_left  = (v - w*track/2) / r
ω_right = (v + w*track/2) / r
前左/后左同号，前右/后右同号；正 w 为逆时针左转
```

MuJoCo四轮速度伺服响应快，直行误差约0.7mm；原地差速转向稳定但摩擦滑移明显。后续在真实地图上控制器适配：

- 规划地图 `robot_radius=0.18 m`、`margin=0.04 m`、再加半格0.025 m → 有效膨胀 **0.245 m**；
- A* 在额外 `curve_clearance=0.06 m` padding栅格上搜索，给圆角留空间；安全仍按基础0.245m栅格校验；若padding不可行回退基础栅格；
- 原始栅格阶梯路径先 line-of-sight 压缩，再切线连续二次Bezier圆角；按半径候选0.60→…选择能通过膨胀栅格的最大半径，对稠密点逐点验证；
- 复用 `control/mpc_casadi.py` 的 `MPCController`（CasADi/IPOPT），horizon14、dt0.05s、max_v0.25、max_w1.2、Q=[20,20,4]、R=[0.1,0.1]，参考线速度0.24m/s；
- 20Hz控制，每步10×5ms物理子步；
- 原地转向物理较慢且各段起点航向偏差可能大，因此每段前加入有限幅原地对准（四轮差速，只作辅助，主体路径跟踪仍MPC）；若卡住/离轨自动重规划；正常实跑重规划0；
- `arrival_radius=0.18 m` 触发刹车驻留0.6s；最终验收 `acceptance_radius=0.195 m`（严格<0.20m）避免刹车滑行几毫米误判；
- 到达后记录距离/航向/碰撞/重规划，整圈最终 `max_err=0.180895m`。

`--headless` 不创建viewer、最快时间算物理与MPC；GUI用`MujocoViewer`，绿色过程点、蓝色规划路径、红色轨迹，可慢放：

```bash
# headless 指标
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --headless

# MuJoCo窗口，半速慢放
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --realtime-factor 0.5 --report reports/patrol_gui.json
```

`--realtime-factor`只调GUI墙钟播放（1=实时，0.5=半速，默认0.8），不改轨迹/指标；`--speed`才是改MPC参考线速度的物理参数。`mediapy`只为视频录制可选，实时viewer不依赖它。

### 3.2 地图格式转换 `map_builder.py`

ROS `map_server` 约定：PGM row0是图像顶部；黑=占用、白=空闲、灰=未知；`negate:1`反转概率。

```text
probability = pixel/255          if negate==1
              (255-pixel)/255    else
occupancy   = 1 if p > occupied_thresh
              0 if p < free_thresh
             -1 otherwise
```

世界坐标映射：

```text
x = origin_x + col * resolution
y = origin_y + (H - 1 - row) * resolution
```

`GridMap2D` 内部将图像上下翻一次（内部row0=南/bottom），提供与现有`Astar`相同接口（`grid/resolution/min_x/min_y/coor_to_index/index_to_coor/is_valid_index/is_occupied_index`）。未知格保守当阻挡；安全膨胀用`distance_transform_edt`并加半格处理占用格尺寸；地图边界保留安全空带。

`build_scene`将占用格贪心合并矩形：

```text
output XML = LIMO + ground/light + ob_00000..ob_00007 + ob_boundary_{south,north,west,east}
```

每块为box，高0.8m半高0.4；厚度至少0.10m；demo 1869占用格→8合并障碍+4边界墙=12个`ob_*`。生成`maps/generated/*_scene.xml`和`.npz`膨胀栅格；demo三段+回程A*可行。

测试时发现并修：手画`demo_map.pgm`最初把“行向上”写进PGM导致内部障碍上下镜像；读取器本身正确。已重新生成north-up PGM，并用9个世界点（柱/隔墙/镜像点）验证方向及生成box位置重合。

### 3.3 Gazebo + 激光 + SLAM 建图（手动流程为主）

#### 准备项目内ROS工作区

全部在`embody-mujoco/gazebo_mapping/`，不依赖`~/yolo-ros`：

```bash
cd ~/embody-mujoco
deactivate 2>/dev/null || true       # ROS用系统Python3.10，不要用项目.venv
source /opt/ros/humble/setup.bash
cd ~/embody-mujoco/gazebo_mapping/ros_ws
colcon build --symlink-install --parallel-workers 2 --event-handlers console_direct+
```

apt依赖：ROS2 Humble、`gazebo_ros`、`slam_toolbox`、`nav2_map_server`、`teleop_twist_keyboard`、`rviz2`。项目内包：

- `limo_description`：从官方`agilexrobotics/limo_ros2`（humble）嵌入，使用`urdf/limo_four_diff.xacro`、`libgazebo_ros_diff_drive.so`同时驱动四轮；仅去掉`odom:=/odometry`重映射，保持`/odom`；保留官方激光120线10Hz 0.3–15m噪声0.01m、IMU。
- `limo_patrol_mapping`：只负责建图的精简包装，不含旧手势节点；`worlds/patrol_world.world`是8m×8m封闭arena，0.8m高墙，中央柱、两面隔墙，通道>2m；`launch/mapping_sim.launch.py`按RSP→Gazebo(false)→spawn→slam_toolbox顺序启动，可选RViz。

#### 手动建图推荐步骤

```bash
cd ~/embody-mujoco
python3 gazebo_mapping/run_mapping.py --out maps/my_map
```

**不要加`--auto`**。脚本会：

1. 若尚未编译，在`gazebo_mapping/ros_ws`自动`colcon build`；
2. 清理残留`gzserver/gzclient`，以`gui:=false rviz:=true`启动`mapping_sim.launch.py`；
3. 等`/map`真正发布，尝试新开`LIMO Teleop`终端运行`teleop_twist_keyboard`；未弹出则按脚本打印命令手动开；
4. RViz中看黑色占用墙/白色空闲扩张，用`i`前进、`,`后退、`j`左转、`l`右转、`k`立即停；先按`z`降速；
5. 全部场地扫完回起点，在运行`run_mapping.py`的原终端按Enter：脚本发零速，在SLAM仍在线时`map_saver_cli`保存，再关闭Gazebo/launch，并调用`.venv`的`map_builder`。

推荐人工路线（也可参考`config/arena_tour.yaml`的odom坐标）：从原点(0,0)面朝东，先右转向南沿x≈0到y≈-3；左转东到(3,-3)；左转北沿东侧x≈3到y≈3；左转西沿上方通道y≈3.25到(-2.5,3.25)；向东回(0,3.25)，向南到(0,1.2)，向西穿过W1/W2两隔墙间门洞到(-2.5,1.2)，南北扫西侧房间，最后回门洞(0,1.2)→(0,0)。慢速多停，让SLAM收各角度扫描。

纯手工终端方式：

```bash
# 终端A：建图
source /opt/ros/humble/setup.bash
source ~/embody-mujoco/gazebo_mapping/ros_ws/install/setup.bash
ros2 launch limo_patrol_mapping mapping_sim.launch.py gui:=false rviz:=true

# 终端B：手动开车
source /opt/ros/humble/setup.bash
source ~/embody-mujoco/gazebo_mapping/ros_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 终端C：保持A/B运行，保存
bash ~/embody-mujoco/gazebo_mapping/ros_ws/src/limo_patrol_mapping/scripts/save_map.sh \
  ~/embody-mujoco/maps/my_map
```

`save_map.sh`调`map_saver_cli -f <prefix> --ros-args -p save_map_timeout:=10000.0 ...`，验证`.pgm/.yaml`非空，把YAML `image:`规范成PGM basename，复制目录后可用。

#### 可选全自动覆盖当前arena

```bash
python3 gazebo_mapping/run_mapping.py --auto --out maps/my_map_auto
```

读取`config/arena_tour.yaml`11个odom过程点，按“原地对准→前进+航向修正→近点减速→停稳0.45s”驱动四轮；成功后退出码0，自动保存并质量验收。**这是已知默认场地的固定路线自动司机，不是未知世界frontier探索**。官方四驱模型实跑：`elapsed=324.6s reached=11/11 reason=route_complete`，`QUALITY=PASS`。超时/失败仍保存`<out>_partial.*`不丢图；曾修过rclpy在timer回调shutdown导致退出码非0的问题（`a586ddb`）。

### 3.4 地图质量自动验收 `check_map.py`

```bash
.venv/bin/python scripts/check_map.py \
  --map maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --json-out reports/my_map_with_waypoints_quality.json
```

- 可解析性、已知/空闲/占用比例、小碎点噪声、最大自由连通区是否被墙闭合（允许0.10m栅格化小缝）；
- `--profile patrol_world`（默认）：默认arena期望覆盖、四面外墙/两隔墙/中央柱表面命中；map_saver_cli裁边使墙面中心落边界外一格时按容差夹回边缘搜索；
- `--profile generic`：其他地图仅通用检查；
- `--waypoints`：点原始占用自由、膨胀后仍自由、相邻+loop回程A*连通、各段长度；
- 退出码0/1/2，报告JSON。

检查器曾抓出：外墙裁边采样过严、SLAM毛边闭合阈值、demo地图朝向错误；均已修并纳入测试。

### 3.5 巡检过程点标定 `annotate_waypoints.py`

```bash
.venv/bin/python scripts/annotate_waypoints.py \
  --map maps/my_map.yaml --out maps/waypoints.yaml
```

本地浏览器`http://127.0.0.1:8765/`（自动尝试打开，仅绑定127.0.0.1）：

- 显示north-up占用图、世界坐标网格、粉红膨胀禁区；
- 左键按顺序点关键点，建议每个转弯/关键段边点一次；第一点=起点也是`loop:true`回程终点；**每个标记点都会成为`run_patrol`的到达/驻留过程点**；
- 点安全格中心自动吸附≤半格；点不安全/未知时在`--snap-radius 0.12m`内找最近安全格，过远拒绝；
- 每加一点立即A*：到上一点不可达、或loop无法回起点均拒绝；
- `kind`自动：第一点`start`；中间点按相邻段方向夹角`abs(wrap(theta_out-theta_in))`分类，`>=--turn-threshold-deg`默认30°为`turn`，否则`pass`；
- 右侧显示各点坐标、转向角、膨胀后净距、各段A*结果/长度/节点数；快捷键Z/Backspace撤销、C清空、S保存；保存时服务端再全量校验；
- 输出`waypoints.yaml`（`frame_id:map, loop:true, turn_threshold_deg, waypoints:[{name,x,y,kind,turn_deg,clearance_m}]`）与`.audit.json`；保存成功服务自动退出。

本场地实际标定：五点绕中央柱一整圈：

| 点 | x | y | kind | 转角 | 膨胀后净距 |
|---|---:|---:|---|---:|---:|
| W1 | 2.415 | 0.135 | start | — | 0.45 m |
| W2 | 2.465 | 1.585 | turn | 93.1° | 0.99 m |
| W3 | 0.015 | 1.535 | turn | 89.6° | 0.99 m |
| W4 | 0.065 | -2.165 | turn | 94.1° | 1.25 m |
| W5 | 2.415 | -1.965 | turn | 85.1° | 1.30 m |

W1是MuJoCo `env.reset`起始位姿坐标；朝向自动取第一段规划路径切线（朝北）。最终地图A*：W1→W2 1.468m、W2→W3 2.465m、W3→W4 3.724m、W4→W5 2.441m、W5→W1 2.100m，全连通。

页面开发时修过粉红膨胀层上下镜像 bug（原始占用层正确，是前端grid索引翻转多了一次）；现图层与墙体重合，服务端坐标原本正确。

### 3.6 MuJoCo端地图与质检演进

- 先手动/自动mapping生成真实`pgm+yaml`；
- `check_map.py`自动验收→PASS；
- `annotate_waypoints.py`标定→`waypoints.yaml`；
- `run_patrol.py` `load_map`、`to_gridmap`、`build_scene`自动生成`maps/generated/my_map_scene.xml`、`my_map_grid.npz`；
- A*→Bezier圆角→MPC→四轮差速MuJoCo→到达/碰撞/重规划日志→`reports/patrol_run.json`。

**MuJoCo主流程不import rclpy、不依赖ROS/Gazebo/yolo**；Gazebo目录只是地图生产工具。

---

## 4. 官方实车依据与sim-to-real说明

查阅官方`agilexrobotics/limo_ros2`（humble）与`agilexrobotics/Agilex-College/mujoco_demo/limo_pro`：

1. 官方硬件驱动`limo_protocol.h`支持`MODE_FOUR_DIFF=0`、`MODE_ACKERMANN=1`、`MODE_MCNAMU=2`；`limo_driver.cpp`按`/limo_status.motion_mode`分别把`/cmd_vel`解成四轮差速/阿克曼/全向。**四轮差速原地转向是官方支持的一种模式，但不是所有默认配置都能做。**
2. 官方MuJoCo `limo_pro` demo模型名`limo_four_diff`，四轮四电机驱动无转向铰链，是四轮差速结构参考；但其数值是LIMO Pro的base3kg、track0.13、半径0.05，**本项目不照搬**；MuJoCo用课程实车URDF的2.1557/0.5/0.20/0.14/0.045等。
3. 早期Gazebo里“仅后轮驱动+低摩擦被动前轮”的模型是旧yolo包的非官方近似，所以原地转很慢像扭动；已换官方`limo_description`四轮差速并实跑成功。
4. 官方仓库不同历史文件track有0.13/0.14/0.172不一致；本报告明确采用来源与差异，不只取一个历史xacro当唯一真相。
5. **实车风险**：即便`motion_mode=0`，真实四轮差速原地转靠轮胎横滑，有静摩擦死区、速度慢、电流/温升、地面依赖、轮胎磨损、odom尺度误差；MuJoCo是理想速度伺服，不能保证实车无标定直接跑。必须按TODO确认模式、限速、架空/低速标定、保留硬件急停。
6. 实车若是默认阿克曼模式，当前原地差速轨迹/控制不能外推；需改受限曲率路径与转向控制。本报告只声明：**仿真按官方支持的四轮差速模式建模并验收；实车尚待部署标定。**

---

## 5. 一键复现（项目根 `~/embody-mujoco`）

```bash
# 1) 自动验收
.venv/bin/python -m unittest -v test_limo_map.py

# 2) 地图质量（正式已保存地图）
.venv/bin/python scripts/check_map.py \
  --map maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --json-out reports/my_map_with_waypoints_quality.json

# 3) 重新标定（可选；主界面保存即覆盖waypoints）
.venv/bin/python scripts/annotate_waypoints.py \
  --map maps/my_map.yaml --out maps/waypoints.yaml

# 4) headless指标复现
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --headless

# 5) MuJoCo窗口慢放（--realtime-factor越小越慢）
.venv/bin/python scripts/run_patrol.py \
  --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml \
  --realtime-factor 0.5 --report reports/patrol_gui.json
```

---

## 6. 已知限制与交付备注

- 完成的是**仿真闭环+现场可复用地图/标定工具链**；没有实车`/cmd_vel`后端、实车launch与实车实测数据，详见TODO。
- `auto_mapper`的`--auto`只对默认场地路线全自动，不能自动适应未知任意world；现场建议沿用已完成的**手动建图→质检→标定**流程。
- MuJoCo是理想化轮速模型；轨迹/控制参数按本模型验收，不宣言直接实车通用。
- `mediapy`仅录制视频需要，已改可选；GUI慢放只改显示墙钟，不改轨迹指标；headless测试全速。
- 最终地图、waypoints、reports在虚拟机工作区`~/embody-mujoco/maps`、`~/embody-mujoco/reports`；本报告图证来自虚拟机实际运行截图（用户提供，已归档到`docs/images/`）。提交fork时请将正式地图/路线/报告与代码同分支保存。
- 详细待办、官方仓库链接与验收标准见[LIMO巡检_实车部署TODO.md](LIMO巡检_实车部署TODO.md)。

---

## 7. 第二阶段功能扩展：标签、网页多节点队列与直驱避障

在固定五点闭环验收通过后，第二阶段新增了“语义标签→MuJoCo元数据→网页多节点/循环→逐目标直驱避障”。以下按完成内容、数据和实现参数给出，算法选型的长篇解释见[LIMO巡检_方法算法与工具说明.md](LIMO巡检_方法算法与工具说明.md)。

### 7.1 标定点标签：实现与结果

- 每个巡检点保留内部稳定 `name`（W1…W5）用于顺序/日志/测试，新增可编辑 `label` 作为网页查询名和显示名。
- 服务端规范化：折叠多余空白、长度≤32字符、非空、不得含控制字符；标签按不区分大小写唯一，且与所有点名共享查询空间（例如其他点标签不能叫`W1`/`w1`）。新增点默认标签=点名，旧YAML无`label`自动回退点名，不破坏旧文件。
- 标定页表格增加每点标签输入框；按Enter/失焦发 `POST /api/set_label {name,label}`；非法空标签返回400、重复/冲突返回409，只有全量校验通过才更新；`--load-existing`从已有waypoints读回点坐标及标签，免去重新点5个坐标。
- 虚拟机实际标定：`W1→home、W2→fly、W3→2333、W4→wd1、W5→W5`。保存后YAML包含5个`label`；重读标签与页面表一致。

### 7.2 标签转化为 MuJoCo 模型数据

- 场景生成读取已标定点，在每点世界坐标 `(x,y)` 追加纯可视化 `<site>`：名 `wp_<name>__<slug(label)>`，位置 `z=0.040 m`、球形半径参数 `0.032`、绿色半透明；例如 `wp_W1__home`、`wp_W2__fly`、`wp_W3__2333`、`wp_W4__wd1`、`wp_W5__W5`。
- `site` 不带质量/惯量/接触，故障碍仍只有267个`ob_*`物理几何体，模型动力学/碰撞验收数据不变。标点标签只存在site名字中，中文直接可读；对空格/标点会合规化下划线，因此同时写旁边sidecar `my_map_scene.waypoint_tags.json`，schema `limo.waypoint_tags.v1`，逐点保存 `index,name,label,x,y,site` 精确值。
- 已加载生成的MuJoCo模型核对：`nsite=5`，`mj_name2id(..., mjOBJ_SITE, "wp_W1__home")`等5个均能解析；`build_scene`返回 `waypoint_sites=5`、`waypoint_labels`、`waypoint_sites_detail`；`run_patrol.py`报告顶层也写 `waypoint_labels`。

### 7.3 网页控制台：线程、接口与队列状态

- `run_patrol_web.py`可选入口复用原巡检/仿真组件；不加`--headless`时同一进程主线程创建MuJoCo实时窗口并负责所有物理步，后台daemon线程运行 `ThreadingHTTPServer(127.0.0.1:8766)`；默认自动打开浏览器，端口被占自动+1。浏览器每300ms轮询状态，不参与物理步进。
- 共享状态 `InteractiveControl` 用 `RLock + Condition`；请求带单调递增 `revision`，主线程取新版本后旧控制步在下次检查 `supersedes` 时退出，保证任一时刻只有一条轨迹生效。主线程空闲时`Condition.wait(0.05)`并同步MuJoCo窗口。
- HTTP接口：`GET /api/state`返回status/message/revision/current_target/pose/sim_time/last_result/history/mission/waypoints；`POST /api/mission {targets:[标签或点名...],loop:bool}`；兼容 `/api/goto {query}`；`/api/stop`递增版本；`/api/shutdown`置关闭；页面端点`/`。
- 服务端任务解析时逐项 `find_waypoint`，点名/标签按`casefold`查询，1–50项，重复保留。页面队列可包含如 `[wd1,fly]`，每项显示序号/点名/标签/坐标，可移除、清空；输入框/标签按钮只追加，点“开始任务”才提交。
- 任务进度状态：`queued→running→completed`（一次）或`looping`（循环）；每到达一个用户选定目标 `completed_targets+1`、每实际导航段 `completed_legs+1`。`loop=true`完成末项后 `cycles+1`、`target_index=0`、从当前实际位姿继续第一项；不会把未选标签加进该队列。`立即停止`令当前函数下周期返回`superseded`并零速，状态`stopped`、浏览器队列保留。
- 页面Canvas绘制SLAM地图、检查点（start绿色/turn橙色）、当前目标蓝环、小车红箭头；右侧显示状态徽章、坐标/航向/仿真时间、任务进度、最近结果、历史。MuJoCo窗口显示物理模型、轨迹点、蓝色A*路径/黄橙色转弯/红色实际轨迹，实现两处同时可视化。虚拟机实际看到：两标签`wd1/fly`、循环勾选、提示“任务已接收（循环执行，直到点击立即停止）：W4「wd1」→W2「fly」”并同时运行。

### 7.4 直驱避障：问题数据与最终实现

- **需求变化**：中途曾用`--web-path-mode cycle`沿相邻已验收点名绕行避开对角线风险，结果历史出现未入队W3/W5为“途经”，不符合“只在所选节点间循环”。该模式只保留作历史对比，默认改回 `direct`：每个选定目标都由当前实际位姿独立A*，不读取未入队标签停下；A*中间格只是几何搜索点。
- **默认规划**：A*仍用`GridMap2D`基础膨胀0.245 m；若当前点在额外余量`path_grid`(基础半径+0.06)内则用padded搜索，否则回退base；随后 `_shortcut_path`做视线可达压缩，每段线按≤0.005m采样全部落于对应安全栅格才保留。
- **连续MPC直驱调试数据（虚拟机截图记录）**：使用`36ca988`连续MPC+滚动层，`--sequence W4 W2`第一目标W4到达：终到误差0.173256 m、碰撞0、重规划1、累计仿真30.85 s；第二目标W2在累计68.65 s失败：碰撞为0（安全层有效），但 `replans=5`、终到距目标2.5503 m，原因归为反复拦截/重规划卡住。结论是仅靠MPC+安全停不能稳定绕过柱角的急弯。
- **最终默认 `stopgo` 驱动**：同一A*路径压缩成安全直线段后执行“折点停稳—原地转下一段方向—低速走直线”。航向误差> `max(pivot_tol+6°,12°)`：`v=0,w=sign(err)*min(pivot_min_w+kp|err|,0.90 rad/s)`；对准后 `v=min(0.24,max(0.080,1.05*dist))`、`w=clip(2.0*err,±0.75 rad/s)`；中间几何折点tol=0.030m，最终目标tol=0.18m后零速驻留0.6s，按≤0.195m和≤20°验收；4s无≥0.012m进展重规划最多4次，段时限100s。该实现只计用户队列目标，几何折点不是标签。
- **滚动安全层数据**：`RolloutSafetyGuard`每控制周期`mj_copyData`复制实际MuJoCo状态到影子`MjData`，试算候选`(v,w)`：直行看6个控制步（0.30s）、原地转向看4步（0.20s），每个控制步10个5ms物理解算；发现`is_collid()`或中心超出基础0.245m膨胀空闲格即判不安全。降速候选65%/40%/20%依次验证，仍不安全尝试零前进转向/零速；触发计数写结果`safety_guard_events`。命令失败/停止/异常统一零轮速。
- **最终效果口径**：上述`stopgo`+安全层版本在虚拟机网页/MuJoCo双窗口中联调，操作者确认运行正常；最终版本的长时循环结构化JSON未作为本报告量化依据。可量化的原整圈自动验收仍为72.25s、最大误差0.1809m、0碰撞0重规划；不把新交互的界面确认写成“新增自动测试全部通过”。

### 7.5 第二阶段交付文件与复现入口

- 代码/文档均在分支`feature/limo-patrol-wip`；文档新增/更新：方法详解、按功能简述、本报告、课程报告；原文档同名替换，不保留旧版。
- 标签编辑：`.venv/bin/python scripts/annotate_waypoints.py --map maps/my_map.yaml --out maps/waypoints.yaml --load-existing`。
- 双窗口交互：`.venv/bin/python scripts/run_patrol_web.py --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --realtime-factor 0.8`（不加`--headless`）。
- 自动无窗口样式：`.venv/bin/python scripts/run_patrol_web.py --headless --no-browser --quiet --map-yaml maps/my_map.yaml --waypoints maps/waypoints.yaml --sequence W4 W2 --sequence-loop --max-cycles 2 --report reports/web_loop_selected_only.json`。
