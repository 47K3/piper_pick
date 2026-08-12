# PiPER + D435 + ArUco + MoveIt + Go2W 项目综合手册

> **当前真机文档提示（2026-08-12）**：本文保留历史架构、仿真和早期抓取说明，部分
> 真机参数已经被后续实验替代。`agent/real-takeaway-pick-place-delivery` 的唯一当前操作
> 手册是
> [src/piper_takeaway_real_demo/README_ZH.md](src/piper_takeaway_real_demo/README_ZH.md)；
> 真机运行、安全恢复、平台交付、记录与视频发布均以该文档和当前 YAML 为准。

> 文档版本：2026-08-09
> 工作区：`/home/zyw/piper_pick_ws`
> 历史文档基线分支：`agent/d435-aruco-handle-pick`

本文是当前工作区的统一入口文档，介绍项目目标、目录结构、坐标关系、构建方法、
仿真实验、手眼标定、D435/ArUco 识别、PiPER 真机抓取、实验复现、Go2W 接口、
测试方法和常见故障。各子包中的 README 仍保留更细的专题说明；本文负责说明它们
之间的关系以及推荐使用顺序。

---

## 1. 项目目标与当前状态

本项目在 AgileX PiPER ROS 2 Humble 驱动、MoveIt 2 和 Gazebo Classic 基础上，
实现了以下技术路线：

1. Intel RealSense D435 固定在 PiPER `link6`，形成眼在手上系统；
2. `aruco_ros` 从彩色图像识别 ArUco 582，输出二维码在相机光学坐标系中的位姿；
3. 使用手眼外参和二维码到提手的刚体变换，计算外卖袋提手在 `base_link` 中的位姿；
4. 对识别结果做时间戳、跳变、离散度、工作空间和连续稳定性检查；
5. 通过显式服务锁存一帧稳定坐标，而不是把实时视觉值直接发送给电机；
6. 原有 `pick_by_xyz` 继续使用 MoveIt 完成 IK、碰撞检查、接近、插入、夹紧、
   抬升、保持、降回、释放、退避和回零；
7. 提供标准 ROS 2 话题和服务，供 `unitree_go2w_agent_sdk` 调用；
8. 提供 Gazebo 中的 D435、ArUco、外卖袋、Go2、PiPER 和随机鲁棒性实验。

核心数据流如下：

```text
D435 RGB
  -> aruco_ros
  -> T_camera_marker
  -> T_camera_handle = T_camera_marker * T_marker_handle
  -> T_base_handle = T_base_camera(image_stamp) * T_camera_handle
  -> 稳定性/时效/工作区检查
  -> 锁存 /takeaway_pick/target_pose
  -> pick_by_xyz + MoveIt
  -> 仿真控制器或带门禁的 PiPER 真机轨迹桥
```

截至本文版本，已经验证：

- Gazebo D435 图像到 ArUco 识别、TF 转换和 MoveIt 规划/执行链路；
- Go2 平台动态外卖袋的识别、抓取、搬运、侧台放置与回零；
- PiPER + D435 真机二维码定位、提手抓取、5 cm 抬升和超过 10 秒保持；
- 当前真机探入深度已由 4 cm 调整为 2.5 cm；
- 当前真机复现脚本从机械臂现有姿态规划，尚未实现“launch 启动后先回零，再开始
  观察和锁存”的自动前置流程。

---

## 2. 仓库、分支与第三方依赖

当前 Git 远端：

| 名称 | 地址 | 用途 |
|---|---|---|
| `origin` | `https://github.com/47K3/piper_pick.git` | 本项目主仓库 |
| `collab` | `https://github.com/EreYui/unitree_go2w_agent_sdk.git` | Go2W 合作仓库 |

第三方源码由 [`piper_pick_dependencies.repos`](piper_pick_dependencies.repos) 固定版本：

| 目录 | 上游 | 固定版本 |
|---|---|---|
| `src/aruco_ros` | `pal-robotics/aruco_ros` | `86a0bbb76c935095334ba31682f0246efb44e148` |
| `src/handeye_calibration_ros` | `agilexrobotics/handeye_calibration_ros` | `f2ef3ea3a1e7df00b830a9d3600aa4143342e6f8` |

这两个目录自身包含 `.git`，属于嵌套第三方仓库。日常开发应主要修改本项目包，
不要无意中把第三方缓存、构建产物或其内部 Git 状态当作本仓库源码提交。

---

## 3. 工作区目录结构

```text
piper_pick_ws/
├── README.MD                         # 原 PiPER 驱动、CAN 和基础用法
├── D435_ARUCO_HANDLE_PICK_ZH.md      # D435/ArUco/Go2-PiPER 分支专题说明
├── PROJECT_GUIDE_ZH.md               # 本综合手册
├── piper_pick_dependencies.repos     # 第三方源码固定版本
├── can_activate.sh                   # 单 USB-CAN 激活脚本
├── can_muti_activate.sh              # 多 USB-CAN 激活脚本
├── find_all_can_port.sh              # 查询 CAN 适配器与 USB 端口
├── calibration_results/              # 已保存的手眼标定结果
├── experiment_results/               # 仿真与真机实验记录、CSV 和复现脚本
├── scripts/                          # 工作区级辅助脚本
├── src/                              # 16 个 ROS 2 包
├── build/                            # colcon 构建中间产物，不直接编辑
├── install/                          # colcon 安装空间，不直接编辑
└── log/                              # colcon/ROS 日志，不作为源码
```

### 3.1 ROS 2 包与职责

| 包 | 目录 | 主要职责 |
|---|---|---|
| `piper` | `src/piper` | PiPER CAN 驱动、真机轨迹桥、Servo 门禁、二维码跟踪和失能节点 |
| `piper_msgs` | `src/piper_msgs` | PiPER 自定义消息与 `Enable` 服务 |
| `piper_description` | `src/piper_description` | PiPER URDF/Xacro、网格和 Gazebo D435 模型 |
| `piper_humble` | `src/piper_humble` | Humble 元包/兼容包 |
| `piper_with_gripper_moveit` | `src/piper_moveit/piper_with_gripper_moveit` | 带夹爪 MoveIt 配置、真机限位和 MoveGroup |
| `piper_no_gripper_moveit` | `src/piper_moveit/piper_no_gripper_moveit` | 无夹爪 MoveIt 配置 |
| `piper_gazebo` | `src/piper_sim/piper_gazebo` | Gazebo Classic 场景、控制器和 PiPER 仿真入口 |
| `piper_mujoco` | `src/piper_sim/piper_mujoco` | MuJoCo 控制辅助入口 |
| `aruco` | `src/aruco_ros/aruco` | ArUco 核心库 |
| `aruco_msgs` | `src/aruco_ros/aruco_msgs` | ArUco ROS 消息 |
| `aruco_ros` | `src/aruco_ros/aruco_ros` | 单/双二维码 ROS 2 检测节点 |
| `handeye_calibration_ros` | `src/handeye_calibration_ros` | 眼在手上/眼在手外标定采样和 OpenCV 求解 |
| `go2_description` | `src/go2_description` | Unitree Go2 URDF 和 DAE 网格的 ROS 2 打包 |
| `piper_pick_demo` | `src/piper_pick_demo` | 外卖袋模型、视觉转换、MoveIt 抓取、Go2 场景和仿真验证 |
| `piper_takeaway_real_demo` | `src/piper_takeaway_real_demo` | D435 + ArUco + PiPER 真机一键组合、READY 门禁和一次执行协调器 |
| `pick_cube_real` | `src/pick_cube_real` | 受门禁保护的真机纸箱/方块抓取与返回路径实验 |

### 3.2 当前主线最重要的文件

| 文件 | 作用 |
|---|---|
| [`src/piper_pick_demo/src/pick_by_xyz.cpp`](src/piper_pick_demo/src/pick_by_xyz.cpp) | 外卖袋抓取、插入、夹紧、抬升、搬运和退避的核心 MoveIt 任务 |
| [`src/piper_pick_demo/scripts/aruco_handle_pose_node.py`](src/piper_pick_demo/scripts/aruco_handle_pose_node.py) | `T_camera_marker * T_marker_handle`、TF 转换和稳定滤波 |
| [`src/piper_pick_demo/scripts/takeaway_pick_input_node.py`](src/piper_pick_demo/scripts/takeaway_pick_input_node.py) | 检查并锁存稳定目标到 `/takeaway_pick/target_pose` |
| [`src/piper_pick_demo/scripts/go2w_takeaway_gateway.py`](src/piper_pick_demo/scripts/go2w_takeaway_gateway.py) | Go2W `/cmd_vel` 静止门和标准服务接口 |
| [`src/piper/piper/real_trajectory_bridge.py`](src/piper/piper/real_trajectory_bridge.py) | MoveIt 轨迹到真机指令的门禁、限位和反馈检查 |
| [`src/piper_takeaway_real_demo/launch/takeaway_vision_pick_hold.launch.py`](src/piper_takeaway_real_demo/launch/takeaway_vision_pick_hold.launch.py) | 真机视觉抓取完整组合入口 |
| [`src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml`](src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml) | 当前实物袋、二维码到提手、稳定性和抓取覆盖参数 |
| [`src/piper_takeaway_real_demo/piper_takeaway_real_demo/coordinator.py`](src/piper_takeaway_real_demo/piper_takeaway_real_demo/coordinator.py) | 汇总感知、输入门和轨迹桥状态，发布 `READY` 并处理一次执行 |
| [`src/piper_pick_demo/launch/piper_real_system.launch.py`](src/piper_pick_demo/launch/piper_real_system.launch.py) | 真机驱动、机器人模型、MoveGroup、RViz 和轨迹桥 |
| [`src/piper_description/urdf/piper_description_gazebo.xacro`](src/piper_description/urdf/piper_description_gazebo.xacro) | 带 D435 外观、碰撞体和 Gazebo 传感器的 PiPER 模型 |

### 3.3 专题文档索引

| 文档 | 内容 |
|---|---|
| [`D435_ARUCO_HANDLE_PICK_ZH.md`](D435_ARUCO_HANDLE_PICK_ZH.md) | D435 袋体标记、Go2-PiPER 分支、仿真结果和协作边界 |
| [`src/piper_takeaway_real_demo/README_ZH.md`](src/piper_takeaway_real_demo/README_ZH.md) | 当前真机视觉抓取 demo 的详细说明 |
| [`src/piper_pick_demo/ARUCO_PLAN_SIM_ZH.md`](src/piper_pick_demo/ARUCO_PLAN_SIM_ZH.md) | Gazebo D435 → ArUco → MoveIt 定位规划验证 |
| [`src/piper_pick_demo/HANDLE_PICK_PIPELINE_ZH.md`](src/piper_pick_demo/HANDLE_PICK_PIPELINE_ZH.md) | 袋体二维码到提手的坐标链与仿真实验 |
| [`src/piper_pick_demo/GO2W_TAKEAWAY_INTEGRATION_ZH.md`](src/piper_pick_demo/GO2W_TAKEAWAY_INTEGRATION_ZH.md) | `unitree_go2w_agent_sdk` 接口 |
| [`src/piper_pick_demo/REAL_HARDWARE_ZH.md`](src/piper_pick_demo/REAL_HARDWARE_ZH.md) | 通用 PiPER/Go2 真机抓取与跟踪说明 |
| [`src/handeye_calibration_ros/readme_cn.md`](src/handeye_calibration_ros/readme_cn.md) | 上游手眼标定包说明 |
| [`src/piper/SAFE_DISABLE.md`](src/piper/SAFE_DISABLE.md) | 带确认令牌的真机失能流程 |

---

## 4. 坐标系与变换关系

### 4.1 主要坐标系

| 坐标系 | 含义 |
|---|---|
| `base_link` | 独立 PiPER 的 MoveIt 规划根坐标系 |
| `link6` | PiPER 腕部末端安装法兰链接 |
| `tcp_link` | 抓取任务使用的工具中心点 |
| `camera_link` | D435 机身坐标系 |
| `camera_color_optical_frame` | D435 彩色相机标准光学坐标系 |
| `aruco_marker_582` | ArUco 582 坐标系 |
| `piper_base_link` | Go2W 组合模型中 PiPER 安装基座的名称 |

眼在手上运行时：

```text
T_base_camera(t) = T_base_link6(q(t)) * T_link6_camera
T_camera_handle  = T_camera_marker * T_marker_handle
T_base_handle    = T_base_camera(image_stamp) * T_camera_handle
```

必须使用图像时间戳对应的 TF。相机随机械臂运动时，不能用“当前 TF”替代图像采集
时刻的 TF，否则会把相机运动误差写进目标坐标。

### 4.2 当前手眼外参

标定文件：

- [`calibration_results/2026-08-04_19-09-38_piper_d435.yaml`](calibration_results/2026-08-04_19-09-38_piper_d435.yaml)
- [`calibration_results/2026-08-04_19-09-38_calibration.json`](calibration_results/2026-08-04_19-09-38_calibration.json)

当前 TF 使用：

```yaml
link6 -> camera_link
translation_xyz_m: [-0.095132495458, 0.012920259279, 0.054793960284]
quaternion_xyzw:   [-0.005204711301, -0.546972678233,
                     0.027921389254,  0.836668510384]
```

它表示相机坐标系相对 `link6` 的刚体关系；作为 TF 使用时父坐标系是 `link6`，
子坐标系是 `camera_link`。当前 15 组静止姿态验证统计为：平移范数误差均值
7.92 mm、最大值 11.65 mm，旋转误差均值 1.85°、最大值 3.90°。

相机重新拆装、支架松动或安装角度改变后，必须重新标定，不能继续使用上述数值。

### 4.3 当前二维码到提手变换

当前实物配置：

```yaml
T_marker_handle
translation_xyz_m: [0.0, 0.105, -0.0505]
quaternion_xyzw: [0.7071067812, 0.0, 0.0, 0.7071067812]
```

该值位于
[`src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml`](src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml)。
它不是手眼外参，也不是相机识别结果，而是“提手中心坐标系在二维码坐标系中的
位姿”。二维码重新粘贴、袋体尺寸改变或软袋形变明显时需要重新测量。

### 4.4 Go2 背载 PiPER 的工作空间模型

工作空间必须区分“连杆长度给出的理论外包络”“扣除 Go2 干涉后的安装可用域”
和“给定抓取姿态与完整任务阶段的实际可执行域”。三者不能用同一个 XYZ 长方体
代替。

#### 4.4.1 理论外包络

当前 URDF 中，从 `base_link` 到 `tcp_link` 的主要尺寸约为：基座到肩部
`0.123 m`、大臂 `0.285 m`、小臂 `0.252 m`、腕部 `0.091 m`、夹爪基座到
TCP `0.1358 m`，合计约 `0.887 m`。因此可取 `R=0.89 m` 作为机械臂加夹爪
完全伸展时的 TCP 理论外包络半径。

以 PiPER 安装基座为原点，令

```text
rho = sqrt(x^2 + y^2)
```

忽略关节限位、自碰撞和末端姿态时，理论上半球外包络为：

```text
W_outer = {(x,y,z) | rho^2 + z^2 <= 0.89^2, z >= 0}
```

给定高度 `z` 时，其理论最大水平半径为：

```text
rho_max(z) = sqrt(0.89^2 - z^2)
```

例如 `z=0.10/0.40/0.60/0.80 m` 时，理论水平半径分别约为
`0.884/0.795/0.657/0.390 m`。这是包住真实工作空间的几何上界，不表示球面内
每个点都存在 IK，也不表示同一点能满足任意夹爪姿态。

独立 PiPER 模型使用 `base_link` 表达该坐标；Go2W 组合模型中应使用
`piper_base_link`。不要以 Go2 机身 `base_link` 为球心，也不要把机械臂在狗背
上的安装高度重复加到目标坐标。

#### 4.4.2 Go2 安装裁剪

PiPER 安装在 Go2 背部后，Go2 机身、鞍座、安装法兰、头部雷达、相机和线缆会
侵入理论半球。保守的第一层近似是从 PiPER 基座平面向上裁掉约 `0.10 m`：

```text
W_cut = {(x,y,z) in W_outer | z >= 0.10}
```

在该近似下，位置候选应满足：

```text
0.10 <= z <= 0.89
rho <= sqrt(0.89^2 - z^2)
```

实际底部不是平面，而是随方位角变化的不规则边界。令 `C_go2` 为 Go2 机身、
安装结构、雷达、相机和线缆碰撞几何按安全余量膨胀后的并集，则安装可用域应写为：

```text
W_mount = W_outer - C_go2
```

工程实现中，`z>=0.10 m` 只是便于理解和初筛的保守近似；最终应以 MoveIt 中的
Go2、安装座和相机碰撞体为准。身体前后、左右的突出结构不同，因此不能仅通过
提高一个 `workspace_min_z` 参数准确表示底部裁剪。

#### 4.4.3 实际抓取可执行域

实际任务还要求预抓取、插入、夹紧后的抬升、退避和回停全部可解且无碰撞。
对于目标位置 `p`、抓取姿态 `R_g` 和抬升姿态 `R_l`，任务可用域为：

```text
W_task = {p in W_mount |
          IK(pregrasp(p), R_g) exists,
          IK(grasp(p), R_g) exists,
          IK(lift(p), R_l) exists,
          all paths satisfy collision and physical joint limits}
```

所以 `W_task` 是与目标方位、夹爪姿态、插入方向、抬升高度和当前碰撞场景相关的
不规则子集，通常显著小于半径 `0.89 m` 的半球；关节折叠、自碰撞和最小伸展
距离还可能在半球内部形成不可达孔洞。

当前真机感知输入仍使用一个粗略的提手中心包围盒：

```yaml
workspace_min: [-0.55, -0.55, -0.35]
workspace_max: [ 0.90,  0.55,  0.40]
```

该长方体只是异常坐标初筛，不是机械臂真实工作空间；其中部分角点甚至位于
`R=0.89 m` 球面之外。它也不能表达“较近目标可以更高、较远目标必须更低”的
耦合关系。

2026-08-09 使用当前真机抓取姿态、`2.5 cm` 插入和 `5 cm` 抬升进行的只读
避碰 IK 扫描得到：

| 提手中心 `(x,z)` / m | 预抓取 IK | 抓取 IK | 抬升 IK | 完整三阶段 |
|---|---|---|---|---|
| `(0.549, 0.380)` | 成功 | 成功 | 成功 | 可行 |
| `(0.549, 0.400)` | 成功 | 成功 | 无解 | 不可行 |
| `(0.549, 0.420)` | 无解 | 无解 | 无解 | 不可行 |
| `(0.549, 0.437)` | 无解 | 无解 | 无解 | 不可行 |
| `(0.450, 0.420)` | 成功 | 成功 | 成功 | 可行 |
| `(0.400, 0.450)` | 成功 | 成功 | 成功 | 可行 |

这组结果只验证了给定姿态下的 IK，不等同于真机执行验证，但足以说明不能把输入
上限统一扩大到 `z=0.45 m` 后直接进入 `READY`。面向现实应用，推荐把较宽的
几何包络只用于接收候选目标，再在协调器进入 `READY` 前依次执行预抓取、抓取、
抬升和返回阶段的只规划检查，并输出 `NO_APPROACH_IK`、`NO_GRASP_IK`、
`NO_LIFT_IK` 或 `COLLISION` 等具体拒绝原因。

---

## 5. 环境、依赖与构建

### 5.1 已验证环境

- Ubuntu 22.04；
- ROS 2 Humble；
- Python 3.10；
- Gazebo Classic 11；
- MoveIt 2、`ros2_control`、RViz 2；
- Intel RealSense D435；
- AgileX PiPER USB-CAN，1,000,000 bit/s。

### 5.2 获取固定第三方源码

```bash
cd /home/zyw/piper_pick_ws
sudo apt install python3-vcstool
vcs import src < piper_pick_dependencies.repos
```

### 5.3 安装依赖

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash

rosdep install --from-paths src --ignore-src -r -y
```

常用附加工具：

```bash
sudo apt install can-utils ethtool \
  ros-humble-rqt-image-view \
  ros-humble-tf-transformations
```

PiPER Python 驱动依赖参考根目录 [`README.MD`](README.MD)：

```bash
pip3 install "python-can>=4.3.1" scipy piper_sdk
```

### 5.4 全量构建

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

每个新终端都必须执行：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
```

只修改真机视觉 demo 时可缩短为：

```bash
colcon build --symlink-install --packages-up-to piper_takeaway_real_demo
```

不要直接编辑 `build/` 或 `install/` 中的文件；源码修改始终放在 `src/`。

---

## 6. PiPER CAN 与基础检查

查询 USB-CAN：

```bash
cd /home/zyw/piper_pick_ws
bash find_all_can_port.sh
```

只有一个机械臂 CAN 适配器时：

```bash
bash can_activate.sh can0 1000000
```

检查接口：

```bash
ip -details link show can0
timeout 3 candump can0
```

同一时间只能运行一个 `piper_single_ctrl`。启动前检查：

```bash
pgrep -af 'piper_single_ctrl|start_single_piper.launch.py'
```

若存在旧驱动，应回到其启动终端按 `Ctrl+C`，确认退出后再启动新系统。不要同时让
本项目和 Go2W 合作仓库各自启动一个 PiPER CAN 驱动。

---

## 7. D435 与 ArUco 单独验证

### 7.1 D435 观察模式

推荐直接使用当前真机 demo 的观察模式：

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_motion_task:=false use_rviz:=false
```

如果此时只连接了 D435、尚未连接 PiPER/CAN，可关闭真机系统部分：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py \
  start_real_system:=false start_motion_task:=false \
  use_rviz:=false
```

这种相机单独模式仍可查看 `/aruco_single/pose` 和
`/takeaway_perception/handle_pose_camera`；因为没有 PiPER 关节 TF，
`handle_pose_base` 不会有效。

默认只开启 `640x480x6` 彩色流。ArUco 通过 RGB 内参和已知二维码边长估计位姿，
不依赖深度图；需要深度时增加 `enable_depth:=true`。

真机彩色话题：

```text
/d435/camera/color/image_raw
```

Gazebo 彩色话题：

```text
/camera/camera/color/image_raw
```

二者不要混用。查看真机画面：

```bash
ros2 run rqt_image_view rqt_image_view \
  /d435/camera/color/image_raw
```

查看识别结果：

```bash
ros2 topic hz /d435/camera/color/image_raw
ros2 topic echo /aruco_single/pose
ros2 topic echo /takeaway_perception/handle_pose_camera
ros2 topic echo /takeaway_perception/handle_pose_base_raw
ros2 topic echo /takeaway_perception/handle_pose_base
ros2 topic echo /takeaway_perception/handle_status
```

当前标记参数：

| 参数 | 值 | 说明 |
|---|---:|---|
| 字典 | `Original ArUco` | 与当前 `aruco_ros` 一致 |
| ID | `582` | 当前唯一目标 |
| `marker_size` | `0.05 m` | 黑色区域边长，不包含白边 |

### 7.2 识别状态含义

常见 `handle_status.state`：

| 状态 | 含义 |
|---|---|
| `waiting_for_marker` | 尚未收到二维码位姿 |
| `collecting:N/15` | 正在收集 15 帧稳定样本，不应重启 |
| `valid` | 最近窗口满足位置和偏航离散度阈值 |
| `unstable:p,yaw` | 窗口离散度超过阈值 |
| `pose_jump:d,r` | 相邻位姿跳变量过大，采样窗口被清空 |
| `stale_pose:t` | 输入消息时间戳过旧 |
| `transform_failed:...` | 图像时间戳对应的 TF 不可用 |

当前相机为 6 FPS，收集 15 帧理论上至少需要 2.5 秒；启动、TF 发现和少量丢帧后，
通常等待 4～8 秒更合理。`collecting:13/15` 表示只差两帧，重启会把计数清零。

---

## 8. 手眼标定

### 8.1 标定对象

当前 D435 是眼在手上安装，目标是求：

```text
link6 <-> camera_color_optical_frame
```

随后结合 RealSense 自带的：

```text
camera_link -> camera_color_optical_frame
```

得到真机 launch 使用的：

```text
link6 -> camera_link
```

### 8.2 启动机械臂反馈

先激活 CAN，然后启动驱动但不自动使能：

```bash
ros2 launch piper start_single_piper.launch.py \
  can_port:=can0 auto_enable:=false
```

当前驱动节点名是 `piper_ctrl_single_node`，末端位姿话题通常为：

```text
/piper_ctrl_single_node/end_pose
```

标定前用下面命令确认实际名称：

```bash
ros2 topic list | grep end_pose
```

机械臂进入示教模式后，通过人工拖动改变相机姿态。

### 8.3 启动相机与二维码检测

相机：

```bash
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=d435 camera_name:=camera \
  enable_color:=true enable_depth:=false \
  rgb_camera.color_profile:=640,480,6
```

ArUco 582：

```bash
ros2 run aruco_ros single --ros-args \
  -p image_is_rectified:=true \
  -p marker_size:=0.05 -p marker_id:=582 \
  -p reference_frame:=camera_color_optical_frame \
  -p camera_frame:=camera_color_optical_frame \
  -p marker_frame:=aruco_marker_582 \
  -r /image:=/d435/camera/color/image_raw \
  -r /camera_info:=/d435/camera/color/camera_info
```

确认 `/aruco_single/pose` 持续更新后再采样。

### 8.4 采样和求解

```bash
mkdir -p /home/zyw/piper_pick_ws/calibration_results

ros2 run handeye_calibration_ros handeye_calibration --ros-args \
  -p mode:=eye_in_hand \
  -p min_num:=15 \
  -p piper_topic:=/piper_ctrl_single_node/end_pose \
  -p marker_topic:=/aruco_single/pose \
  -p result_save_path:=/home/zyw/piper_pick_ws/calibration_results
```

交互按键：

| 按键 | 作用 |
|---|---|
| `Enter` | 采集当前机械臂末端和二维码位姿 |
| `d` | 删除上一组 |
| `q` | 达到最少数量后计算、保存并退出 |
| `c` | 不计算，直接退出 |

采样要求：

- 二维码固定不动，D435 随 `link6` 移动；
- 每次停稳后再按 `Enter`；
- 不只改变位置，还要覆盖明显不同的 roll/pitch/yaw；
- 二维码始终完整可见，避免过曝、反光和图像边缘；
- 建议至少 15 组，且不要重复几乎相同的姿态。

原始求解结果是相机光学坐标系与末端的关系。写入
`piper_real_system.launch.py` 前，还要和 RealSense 发布的
`camera_link -> camera_color_optical_frame` 组合，并通过固定二维码在多个机械臂
姿态下的 `base_link` 坐标一致性验证。

---

## 9. Gazebo 与 MoveIt 仿真实验

推荐使用独立 ROS Domain，避免与真机或其他 Gazebo 会话互相发现：

```bash
export ROS_DOMAIN_ID=91
```

### 9.1 D435 → ArUco → MoveIt 单目标规划/执行

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=91

ros2 launch piper_pick_demo piper_aruco_plan_sim.launch.py \
  use_gui:=true use_rviz:=true execute_trajectory:=true
```

查看：

```bash
ros2 run rqt_image_view rqt_image_view \
  /camera/camera/color/image_raw
ros2 topic echo /aruco_plan_sim/result --once
```

通过标志：

```text
state: validation_passed
perception_success: true
plan_success: true
motion_executed: true
```

### 9.2 袋体二维码 → 提手接近规划

```bash
export ROS_DOMAIN_ID=91
ros2 launch piper_pick_demo \
  piper_aruco_handle_plan_sim.launch.py \
  use_gui:=true use_rviz:=true execute_trajectory:=true
```

该实验验证 `T_marker_handle`、图像时间戳 TF 和提手前方接近位，不执行完整提袋。

### 9.3 Go2 + PiPER + D435 + 动态外卖袋完整实验

三个终端都 source ROS 和工作区。

终端 1：

```bash
ros2 launch piper_pick_demo go2_piper_gazebo.launch.py
```

终端 2：

```bash
ros2 launch piper_with_gripper_moveit piper_moveit.launch.py
```

等待 MoveIt 输出 `You can start planning now!`。终端 3：

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  use_perception_pose:=true randomize_bag_pose:=false
```

完整成功标志：

```text
Pick-place-home cycle completed; next trial is safe to start.
```

### 9.4 可复现随机实验

随机位置、偏航角和平台高度：

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  use_perception_pose:=true \
  randomize_bag_pose:=true random_seed:=-1
```

使用固定种子复现：

```bash
ros2 launch piper_pick_demo go2_takeaway_bag_pick.launch.py \
  use_perception_pose:=true \
  randomize_bag_pose:=true random_seed:=12345
```

历史批量实验位于：

- `experiment_results/randomized_10_trials_20260730_160628/`；
- `experiment_results/randomized_10_trials_joint6_0p60_20260730_163716/`；
- `experiment_results/randomized_10_trials_dynamic_lift_0p56_joint_limits_20260731_125906/`。

每个目录保存种子、脚本、CSV、进度和报告。新批次不要覆盖历史目录，应创建新的
带时间戳结果目录。

---

## 10. PiPER + D435 真机视觉抓取

### 10.1 推荐复现入口

当前真机基线位于：

```text
experiment_results/real_aruco_pick_lift_20260806_131551/
```

文件：

| 文件 | 内容 |
|---|---|
| `reproduce.sh` | `launch/arm/status/execute/lock` 统一命令 |
| `experiment_config.yaml` | 相机、外参、袋体、运动参数和验证状态 |
| `report.md` | 2026-08-06 真机实验结论和实测轨迹 |
| `robustness_trials.csv` | 后续位置/姿态鲁棒性实验模板 |

### 10.2 启动

终端 1：

```bash
cd /home/zyw/piper_pick_ws/experiment_results/real_aruco_pick_lift_20260806_131551
./reproduce.sh launch
```

该命令会启动：

- PiPER 真机驱动，`auto_enable=false`；
- 真机轨迹桥，初始 `LOCKED_STARTUP`；
- `robot_state_publisher`、手眼 TF、MoveGroup；
- D435 真机彩色流 `/d435/camera/...`；
- ArUco 582 检测；
- 提手坐标变换、目标输入门和 demo 协调器；
- 等待目标的 `pick_by_xyz`。

终端 2：

```bash
cd /home/zyw/piper_pick_ws/experiment_results/real_aruco_pick_lift_20260806_131551
./reproduce.sh arm
```

`arm` 同时调用 PiPER 使能服务和轨迹桥解锁服务。重复执行 `arm` 不会加快视觉
稳定过程，也不应代替等待 `READY`。

### 10.3 等待 READY

保持二维码完整可见且静止约 4～8 秒：

```bash
./reproduce.sh status
```

必须满足：

```json
{
  "bridge_state": "ARMED",
  "state": "READY",
  "ready": true,
  "stable_cycles": 5,
  "execution_requested": false
}
```

状态变化通常是：

```text
collecting:1/15
...
collecting:15/15
valid
stable_cycles:1/5
...
READY
```

`collecting` 时不要重启 launch。协调器还会检查目标坐标系、工作区、目标时效、
关节反馈、机械臂状态、轨迹桥、现有轨迹和夹爪保持状态。

### 10.4 执行一次抓取

仅在状态为 `READY` 后：

```bash
./reproduce.sh execute
```

执行顺序：

```text
锁存稳定提手坐标
  -> MoveIt 规划
  -> 张开夹爪
  -> 接近和插入
  -> 夹紧
  -> 抬升 5 cm
  -> 保持 10 s
  -> 降回抓取高度
  -> 释放
  -> 退避
  -> 回到任务配置的结束姿态
```

一个 launch 只接受一次 `execute`。不同物体位置的下一次实验应先正常关闭当前
launch，再重新启动、等待新的稳定坐标并执行；这样不会复用旧目标。

### 10.5 当前真机基线参数

| 参数 | 当前值 | 说明 |
|---|---:|---|
| `marker_size` | `0.05 m` | 二维码黑色区域边长 |
| `stable_sample_count` | `15` | 感知稳定窗口 |
| `ready_sample_count` | `5` | 协调器连续 READY 周期 |
| `grasp_pitch` | `2.10 rad` | 真机基线抓取俯仰 |
| `lift_pitch_offset` | `-0.10 rad` | 抬升时俯仰补偿 |
| `approach_distance` | `0.0 m` | 真机直达闭合目标，不生成 20 mm 对准路径 |
| `grasp_insertion_depth` | `0.0 m` | 关闭所有探入路径 |
| `lift_height` | `0.05 m` | 抬升高度 |
| `hold_seconds` | `10 s` | 抬升后保持时间 |
| `gripper_pregrasp_open` | `0.020 m` | 抓取前 MoveIt 半行程；总开幅约 4 cm，避免碰倒软袋 |
| `gripper_release_open` | `0.020 m` | 与预抓取开度严格相同；释放直接张到约 4 cm 总开幅 |
| `gripper_force` | `1.0` | 当前轻载基线 |
| `direct_carry_retract_distance` | `0.16 m` | 保持抓取四元数，沿夹爪后方撤离平台 |
| `direct_carry_target_tcp_z` | `0.50 m` | 动态携带姿态的最低 TCP 高度；不会降低更高的抓取点 |
| `return_to_zero_before_pick` | `false` | 保存脚本从当前姿态开始规划 |

抓取后的携带路径现在固定完整 TCP 四元数，而不再只固定 `joint6`。夹爪开合轴
（`tcp_link` 局部 Y）相对 `base_link +Z` 的倾角必须不超过 `0.10 rad`；程序在闭合
前预规划并验证完整笛卡尔路径，路径不足 100%、姿态偏差超过 `0.05 rad` 或 joint6
变化超过 `0.35 rad` 都会在夹紧前终止本轮。这样不会抓住袋子后才发现携带姿态
不可达。

保存脚本当前不会在 launch 一开始自动回零，也不会在回零后重新等待视觉锁存。
若需要“启动 → 回零 → 观察 → 锁存 → 抓取”的单进程流程，应作为后续明确功能实现，
不能把临时 `/tmp` 回零脚本当作项目正式入口。

### 10.6 锁定轨迹桥

停止接受新真机轨迹：

```bash
./reproduce.sh lock
```

关闭整套 launch 使用启动终端中的 `Ctrl+C`。关闭后确认：

```bash
pgrep -af \
  'piper_single_ctrl|piper_real_trajectory_bridge|realsense2_camera|aruco|move_group|pick_by_xyz'
```

无输出表示本次实验进程已退出。

---

## 11. 主要 ROS 2 接口

### 11.1 感知和任务接口

| 名称 | 类型 | 含义 |
|---|---|---|
| `/d435/camera/color/image_raw` | `sensor_msgs/Image` | 真机 D435 彩色图像 |
| `/aruco_single/pose` | `geometry_msgs/PoseStamped` | 二维码在相机光学坐标系中的位姿 |
| `/takeaway_perception/marker_pose_camera` | `PoseStamped` | 转换器转发的二维码相机坐标 |
| `/takeaway_perception/handle_pose_camera` | `PoseStamped` | 提手相机坐标 |
| `/takeaway_perception/handle_pose_base_raw` | `PoseStamped` | 未稳定滤波的提手基座坐标 |
| `/takeaway_perception/handle_pose_base` | `PoseStamped` | 稳定提手基座坐标，锁存 QoS |
| `/takeaway_perception/handle_status` | `std_msgs/String` JSON | 感知状态、离散度、时效和坐标 |
| `/takeaway_pick/target_pose` | `PoseStamped` | 交给 MoveIt 的一次性锁存目标 |
| `/piper_takeaway_real_demo/status` | `std_msgs/String` JSON | demo 汇总状态和阻塞原因 |
| `/piper_takeaway_real_demo/execute` | `std_srvs/Trigger` | 接受一次 READY 目标并启动任务 |

### 11.2 真机接口

| 名称 | 类型 | 含义 |
|---|---|---|
| `/enable_srv` | `piper_msgs/srv/Enable` | PiPER 电机使能/失能 |
| `/joint_states_feedback` | `sensor_msgs/JointState` | 驱动原始关节反馈 |
| `/joint_states` | `sensor_msgs/JointState` | MoveIt 使用的反馈 |
| `/arm_status` | `piper_msgs/PiperStatusMsg` | 机械臂状态和错误码 |
| `/piper_real_trajectory_bridge/status` | `std_msgs/String` JSON | 轨迹桥门禁和活动轨迹状态 |
| `/piper_real_trajectory_bridge/set_execution_enabled` | `std_srvs/SetBool` | 解锁或锁定真机轨迹执行 |

### 11.3 Go2W 接口

| 名称 | 类型 | 含义 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | Go2W 底盘命令输入，用于判断连续零速度 |
| `/go2w_takeaway/prepare_pick` | `std_srvs/Trigger` | 底盘稳定后锁存目标，不执行机械臂 |
| `/go2w_takeaway/clear_pick` | `std_srvs/Trigger` | 清除准备状态 |
| `/go2w_takeaway/status` | `std_msgs/String` JSON | `go2w_takeaway/v1` 状态 |

---

## 12. 接入 `unitree_go2w_agent_sdk`

合作仓库应负责 Go2/Go2W 的底盘、组合 TF 和 Agent，本工作区负责 D435 标记转换、
目标锁存、MoveIt 和 PiPER 真机轨迹桥。

合作配置保持：

```yaml
arm_module:
  enabled: false
  auto_enable: false

takeaway_perception:
  enabled: true
  piper_workspace: /home/zyw/piper_pick_ws
  target_frame: piper_base_link
```

组合模型使用：

```text
base_link       = Go2/Go2W 机身
piper_base_link = PiPER 安装基座
```

因此组合系统中的感知入口：

```bash
ros2 launch piper_pick_demo go2w_takeaway_integration.launch.py \
  start_aruco_detector:=true \
  marker_id:=582 marker_size:=0.05 \
  target_frame:=piper_base_link
```

如果合作仓库负责统一 `robot_state_publisher` 和相机 TF，本项目真机系统使用：

```bash
ros2 launch piper_pick_demo piper_real_system.launch.py \
  use_external_robot_description:=true use_rviz:=true
```

Agent 只调用 `/go2w_takeaway/prepare_pick`、`/go2w_takeaway/clear_pick` 和
`/go2w_takeaway/status`。这些接口不会使能 PiPER，也不会直接发送关节指令。

---

## 13. 测试与验证

### 13.1 真机 demo 配置测试

```bash
cd /home/zyw/piper_pick_ws
source /opt/ros/humble/setup.bash
source install/setup.bash

python3 -m pytest -q \
  src/piper_takeaway_real_demo/test/test_demo.py
```

当前结果：`5 passed`。

### 13.2 视觉、仿真和真机资产测试

```bash
python3 -m pytest -q \
  src/piper_pick_demo/test \
  src/piper/test/test_real_trajectory_bridge_helpers.py
```

或使用 colcon：

```bash
colcon test --packages-select \
  piper_pick_demo piper_takeaway_real_demo
colcon test-result --verbose
```

### 13.3 查看 launch 参数

不要依赖文档猜测所有可选参数，可让 ROS 直接显示当前安装版本：

```bash
ros2 launch piper_takeaway_real_demo \
  takeaway_vision_pick_hold.launch.py --show-args

ros2 launch piper_pick_demo \
  go2_takeaway_bag_pick.launch.py --show-args
```

---

## 14. 实验结果管理

### 14.1 真机基线

[`experiment_results/real_aruco_pick_lift_20260806_131551/`](experiment_results/real_aruco_pick_lift_20260806_131551/)
保存了：

- D435 序列号、固件和 USB 类型；
- 2026-08-04 手眼外参；
- 当前 `T_marker_handle`；
- 识别的提手位置和偏航；
- 抓取、抬升和保持的关节反馈；
- 速度、加速度、夹爪、探入和抬升参数；
- 复现脚本和鲁棒性实验表。

当前记录中的 `single_process_rerun_after_patch: false` 表示某些补丁分别验证后，
仍需一次新的单进程完整周期作为最终回归。历史 `final_state` 描述的是记录生成时刻，
不代表阅读本文时系统仍在运行。

### 14.2 新实验建议记录字段

每次实验至少保存：

- 日期、Git 分支和提交；
- 相机序列号、安装是否变化；
- 二维码 ID、尺寸和粘贴方向；
- `T_link6_camera`、`T_marker_handle`；
- 锁存的相机系/基座系坐标和位姿离散度；
- MoveIt IK、规划结果、轨迹点数和失败码；
- 抓取、抬升、保持和释放阶段结果；
- 实际物体位置、姿态、平台高度和随机种子；
- 失败阶段，而不是只记录“成功/失败”。

### 14.3 真机 rosbag 全局压缩策略

所有新真机记录统一使用 `piper_takeaway_real_demo` 提供的入口：

```bash
ros2 run piper_takeaway_real_demo takeaway_record_real_experiment \
  --output \
  /home/zyw/piper_pick_ws/experiment_results/REAL_TRIAL_TIMESTAMP/rosbag
```

该入口不记录任何 D435 原始或压缩图像，只保留 `camera_info`、视觉解算坐标和其他
真机遥测，同时启用文件级 zstd 和 1 GiB 分片。实时观察仍使用原始图像话题，不受
记录策略影响。用 `Ctrl+C` 停止后必须等待压缩收尾完成，再用 `ros2 bag info`
检查消息数和话题，确认不存在 `sensor_msgs/msg/Image` 或
`sensor_msgs/msg/CompressedImage`，并在 `metadata.yaml` 中确认
`compression_mode: FILE`、`compression_format: zstd`。

---

## 15. 常见故障排查

### 15.1 `VIDIOC_QBUF ... No such device`

含义：RealSense 的 `/dev/video*` 设备在流传输中消失，常见原因是 USB 松动、供电、
线缆、接口重新枚举或设备重插。

处理：

```bash
pgrep -af 'realsense2_camera|rs_launch'
lsusb
```

关闭旧相机 launch，重新插好 D435，确认系统重新识别后再启动。原节点持有的文件
描述符不会因为设备重新插入而自动恢复。

### 15.2 `Device or resource busy`

含义：存在第二个 RealSense/视频进程占用设备。

```bash
pgrep -af 'realsense2_camera|rs_launch|realsense-viewer'
```

回到对应终端正常关闭旧进程后再启动，不要同时运行 `realsense-viewer` 和两个
`realsense2_camera` 实例。

### 15.3 `rqt_image_view: command not found`

```bash
sudo apt install ros-humble-rqt-image-view
source /opt/ros/humble/setup.bash
```

### 15.4 rqt 只显示仿真画面

真机和仿真使用不同话题：

```text
真机：/d435/camera/color/image_raw
仿真：/camera/camera/color/image_raw
```

关闭旧 rqt 窗口并用完整真机话题重新打开。用以下命令确认发布者：

```bash
ros2 topic info /d435/camera/color/image_raw --verbose
```

### 15.5 `collecting:13/15` 或 `valid` 但尚未 READY

`collecting` 是正常采样，不是故障。感知凑满 15 帧后，协调器还要求连续 5 个周期
满足全部门禁。保持二维码静止并继续等待，不要重启。

如果 `perception_state` 显示 `valid`，但汇总 `detail` 仍为
`perception_not_stable`，可能是最后一次计算结果曾有效，但超过 0.5 秒没有新二维码
帧，内部布尔 `valid` 已因输入时效变为 false。

### 15.6 `stale_pose:16.x`

含义：下游正在处理明显过期的二维码消息，而不是正常等待。检查：

```bash
ros2 topic hz /aruco_single/pose
ros2 topic echo /aruco_single/pose --once
ros2 topic echo /takeaway_perception/handle_status --once
```

确认消息时间戳接近系统时间，检查是否存在遗留的图像保存、位姿统计或多个可靠 QoS
订阅进程。旧订阅者卡死可能加剧 DDS 堵塞和旧帧积压。正常关闭整套 launch、清除
明确属于本实验的残留进程后重新启动。

### 15.7 `A message was lost!!!`

若它来自 `./reproduce.sh status`，通常是临时 `ros2 topic echo --once` 没有读取状态
主题的所有中间样本；状态主题高频发布且队列深度较小。这一行本身不等于二维码
坐标失效，应以 JSON 中的 `state`、`perception_state`、`stable_cycles` 和时间戳为准。

### 15.8 `AMENT_TRACE_SETUP_FILES: 未绑定的变量`

不要在 source ROS 之前启用 `set -u`。当前 `reproduce.sh` 已采用正确顺序：先 source
ROS 和工作区，再启用 nounset。手工终端只需：

```bash
source /opt/ros/humble/setup.bash
source /home/zyw/piper_pick_ws/install/setup.bash
```

### 15.9 `cd: 参数太多` 或 `reproduce.sh: 没有那个文件`

`cd` 和执行脚本是两条命令：

```bash
cd /home/zyw/piper_pick_ws/experiment_results/real_aruco_pick_lift_20260806_131551
./reproduce.sh status
```

不要写成：

```text
cd /path ./reproduce.sh status
```

### 15.10 launch 关闭时 MoveGroup 段错误

当前 Humble/MoveIt 组合偶尔会在 `Ctrl+C` 后的对象销毁阶段打印 class loader 警告
或 `move_group` 退出码 `-11`。如果轨迹已经结束、相机关闭、驱动和所有实验进程均
退出，这属于关闭阶段问题；仍应使用 `pgrep` 检查是否有残留，不要仅凭终端最后一
行判断系统是否还在运行。

---

## 16. 参数修改原则

### 16.1 真机袋体与提手

只修改：

```text
src/piper_takeaway_real_demo/config/takeaway_real_demo.yaml
```

该文件覆盖通用 `takeaway_bag_pick_real.yaml`，避免为了一个实物袋修改通用抓取
配置。修改后构建：

```bash
colcon build --symlink-install --packages-select piper_takeaway_real_demo
```

### 16.2 常用调参方向

| 现象 | 优先参数 | 当前值 |
|---|---|---:|
| TCP 相对二维码位置不准 | `aruco_tcp_offset_from_handle_xyz` | `[0,+0.010,+0.0155] m`，最终 marker→TCP 为 `[0,+0.115,-0.035] m` |
| 出现额外对准/回撤 | `direct_grasp_without_cartesian_alignment` | `true`；`approach_distance=0.0 m` |
| 抓取前手指碰到并推走袋子 | `gripper_pregrasp_open` | `0.020 m` 模型量（约 4 cm 总开幅） |
| 释放开度出现先放大后缩回 | `gripper_release_open` | 必须等于 `0.020 m` 预抓取开度 |
| 抬升 IK 不可达 | `grasp_pitch`、`lift_pitch_offset` | `2.10`、`-0.10 rad` |
| 二维码到提手方向错误 | `marker_to_handle_xyz/quaternion` | 见第 4.3 节 |
| 静止识别波动 | 稳定窗口、位置/偏航标准差阈值 | `15` 帧、`0.008 m`、`0.10 rad` |

不要用修改 `T_marker_handle` 来补偿抓取器自身的 TCP 偏差；前者继续表示真实提手
顶点。真机最终闭合点应通过 `aruco_tcp_offset_from_handle_xyz` 调整。

---

## 17. 推荐使用顺序

新环境或重新安装相机后，按以下顺序推进：

1. 构建工作区并通过离线测试；
2. 检查 CAN、PiPER 反馈和 D435 彩色流；
3. 单独确认 ArUco 582 坐标稳定；
4. 相机安装变化时重新做眼在手上标定；
5. 检查 `T_marker_handle` 与二维码实际粘贴方向；
6. 运行 ArUco/MoveIt 单目标仿真实验；
7. 运行袋体二维码到提手接近仿真；
8. 运行 Go2 动态袋完整仿真和随机实验；
9. 真机先使用观察模式确认相机系与基座系坐标；
10. 使用保存的 `reproduce.sh`，只在 `READY` 后执行一次抓取；
11. 为新位置创建新的实验记录，不覆盖已验证基线；
12. 最后接入 Go2W Agent，只允许一个 PiPER 驱动和一个 D435 驱动。

---

## 18. 当前已知边界与后续工作

- 固定 `T_marker_handle` 假设二维码与提手近似刚性；柔性袋正式落地需要深度图、
  提手检测或末端视觉闭环修正；
- 当前真机外参验证误差为毫米到厘米级，不应宣称毫米级抓取精度；
- 当前保存的复现脚本没有自动等待 READY 子命令；可增加 `wait-ready`，避免人工
  反复运行 `status`；
- 实时 ArUco 位姿链可进一步评估 `BEST_EFFORT + KeepLast(1)`，避免处理旧帧；
- “launch 启动后先回零，再观察并锁存坐标”尚未成为正式流程；
- Go2W 组合模型长期应统一 MoveIt 根链接为 `piper_base_link`，消除兼容别名；
- 真机应补充更多物体位置、偏航角、平台高度、光照和袋体变形鲁棒性数据；
- 当前探入深度 2.5 cm 是实物观察后的新基线，需要在下一轮完整周期中记录抓取
  居中程度、提手滑移和抬升成功率。

本手册描述的是当前仓库中已经存在的实现和明确标出的计划项。实验前应优先以源码、
`ros2 launch ... --show-args`、当前配置文件和最新实验记录为准。
