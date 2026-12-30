# 移动机器人考核仿真

本工作区提供 Gazebo 场地、四轮差速机器人模型、四自由度机械臂和吸盘仿真。公共题从这里接入 ros2_control。

## 运行环境
Ubuntu 24.04，ROS 2 Jazzy，Gazebo Harmonic，ros2_control等

## 功能包职责
training_description：机器人模型和传感器描述
training_sim：场地，物资块，吸盘插件
training_bringup：原仿真启动入口
training_control：新增的控制配置，机器人的ros2_control接入和启动入口

## 安装依赖
先安装：
```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-gz-ros2-control
```

rosdep首次启动初始化：
```bash
sudo rosdep init
rosdep update
```

已经初始化后使用：
```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

## 启动与构建
初始构建：
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
启动仿真：
```bash
ros2 launch training_control bringup.launch.py
ros2 launch training_control bringup.launch.py gui:=false
ros2 launch training_control bringup.launch.py spawn:=pickup
```
gui：是否启动仿真的图形页面
sensors：是否启用雷达及相机
spawn：初始启动时是在固定抓取位还是入口处

## 控制架构

系统分为底盘控制、机械臂轨迹控制、吸盘吸取三条链路。

### 1. 底盘控制与反馈链路

#### 控制链路

```text
teleop_twist_keyboard
  → /diff_drive_controller/cmd_vel（geometry_msgs/msg/TwistStamped）
  → diff_drive_controller
  → 四个轮子的 velocity 命令接口
  → gz_ros2_control::GazeboSimROS2ControlPlugin
  → Gazebo 轮关节
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/diff_drive_controller/cmd_vel \
  -p use_sim_time:=true \
  -p stamped:=true
```

`teleop_twist_keyboard` 通过 -r 将默认的 `cmd_vel` 话题重映射到 `/diff_drive_controller/cmd_vel`，并使用 `stamped:=true` 发布 `TwistStamped` 消息。`use_sim_time:=true` 使键盘消息的时间戳与 Gazebo 发布的 `/clock` 保持一致。

`diff_drive_controller` 接收车体线速度和角速度，根据轮距 `0.30 m` 和轮半径 `0.07 m` 计算左右轮目标角速度，通过 `front_left_wheel_joint`、`front_right_wheel_joint`、`rear_left_wheel_joint`、`rear_right_wheel_joint` 的 `velocity` 命令接口下发。`gz_ros2_control` 将命令接口连接到 Gazebo 中的轮关节。

控制器设置了 `cmd_vel_timeout: 0.5`，超过 0.5 秒没有收到新的速度指令时，会将目标速度置零，实现自动停车。

#### 反馈链路

`diff_drive_controller` 使用 `open_loop: false`、`position_feedback: true`，根据轮子实际位置变化计算左右轮位移，再通过平均得到前进量、通过左右差除以轮距得到航向变化，累积得到相对起点的位姿 `(x, y, yaw)`。

里程计发布在 `/diff_drive_controller/odom`；开启 `enable_odom_tf: true` 后，同时发布 `odom → base_footprint` 的 TF。

`joint_state_broadcaster` 读取八个关节的状态接口，发布 `/joint_states`（`sensor_msgs/msg/JointState`），供 `robot_state_publisher`、RViz2 和调试工具使用。

### 2. 机械臂控制链路

```text
control_msgs/action/FollowJointTrajectory
  → /arm_controller/follow_joint_trajectory
  → arm_controller
  → arm_1_joint ～ arm_4_joint 的 position 命令接口
  → gz_ros2_control
  → Gazebo 机械臂关节
```

机械臂轨迹通过 `FollowJointTrajectory` Action 发送到 `/arm_controller/follow_joint_trajectory`。轨迹中包含四个关节的名称、目标位置和 `time_from_start`。

`arm_controller`（`joint_trajectory_controller/JointTrajectoryController`）负责：

- 接收并插值轨迹；
- 通过 `arm_1_joint` 到 `arm_4_joint` 的 `position` 命令接口发送目标角度；
- 读取这四个关节的 `position`、`velocity` 状态接口进行跟踪；
- 根据 `constraints` 中的轨迹容差、目标容差和停止速度容差判断是否完成。

轨迹执行结果来自 Action 返回的 `Result`，其中 `error_code: 0` 表示成功；执行时的实际关节状态来自 `/joint_states`。


### 3. 吸盘吸取链路

```text
/suction/set（std_srvs/srv/SetBool，data=true）
  → training_suction 检查吸盘与物资块的位姿
  → 满足间隙和方向条件后创建 DetachableJoint
  → /suction/sealed 发布 true
  → 抬升时物资块随吸盘一起运动
```

吸盘由 `training_sim` 中的 `training_suction` 插件控制。

开启吸盘：

```bash
ros2 service call /suction/set std_srvs/srv/SetBool "{data: true}"
```

插件会检查 `suction_tip` 相对物资块的位姿：

- `suction_tip` 的 `+X` 轴必须朝向物资块顶面法线的反方向；
- 吸盘口与物资块顶面的间隙必须在 `1～13 mm` 范围内；
- 吸盘中心需要落在物资块顶面的有效区域内。

满足条件后，插件创建一个 `DetachableJoint` 固定连接，并在 `/suction/sealed` 上发布 `true`；之后抬起机械臂时，物资块会随吸盘一起离开地面。

关闭吸盘：

```bash
ros2 service call /suction/set std_srvs/srv/SetBool "{data: false}"
```

关闭时插件删除 `DetachableJoint`，物资块被释放，`/suction/sealed` 发布 `false`。

由于状态发布使用了 `transient_local` QoS，后启动的订阅端也能获取最近一次状态：

```bash
ros2 topic echo /suction/sealed \
--once \
--timeout 3 \
--qos-reliability reliable \
--qos-durability transient_local
```

### 4. 关键文件职责

| 文件 | 职责 |
|---|---|
| `src/training_control/config/controllers.yaml` | 配置 `controller_manager` 的更新频率、三个控制器类型，以及底盘、里程计、机械臂的运行参数 |
| `src/training_control/urdf/training_robot_control.urdf.xacro` | 引入并复用原机器人模型；声明八个关节的 `ros2_control` 命令/状态接口；加载 `gz_ros2_control` 的 Gazebo 控制插件 |
| `src/training_control/launch/bringup.launch.py` | 复用原 `training_bringup/sim.launch.py`；传入自定义 `robot_xacro` 及 `gui`、`sensors`、`spawn` 参数；用`spawners`延时启动三个 `spawner` 加载控制器 |
| `goals/approach.yaml` | 预接近姿态的轨迹目标，使吸盘到达物资块上方安全高度并朝下 |
| `goals/contact.yaml` | 接触姿态的轨迹目标，使吸盘到达物资块顶面附近，满足吸取间隙 |
| `goals/lift.yaml` | 抬升姿态的轨迹目标，在吸取成功后带动物资块抬离地面 |
| `tools/arm_pose.py` | 机械臂正运动学验证和姿态计算辅助脚本，用关节角计算吸盘位置与俯仰角 |





## A2～A4 演示步骤

以下命令默认在 `~/ros2_ws/training_ws` 下执行；如果工作区路径不同，请替换 `cd` 后的路径。每次新开终端都需要先加载环境。

### A2. 底盘控制与里程计

#### 1. 启动仿真

终端 1：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch training_control bringup.launch.py
```

#### 2. 确认控制器已激活

终端 2：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_controllers --controller-manager /controller_manager
```

预期三个控制器均为 `active`：

```text
joint_state_broadcaster
diff_drive_controller
arm_controller
```

#### 3. 键盘遥控底盘

终端 2 运行：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/diff_drive_controller/cmd_vel \
  -p use_sim_time:=true \
  -p stamped:=true
```

操作按键：

- `i`：前进；
- `,`：后退；
- `j` / `l`：左转 / 右转；
- `k`：停车。

验证自动停车：按 `i` 让底盘前进，然后直接按 `Ctrl+C` 退出键盘节点，不按 `k`。等待约 `0.5 s` 仿真时间后，底盘应自动停止。

#### 4. 查看里程计变化

在底盘前进前后，在终端 2 执行：

```bash
ros2 topic echo --once /diff_drive_controller/odom --field pose.pose.position
```

预期 `x` 或 `y` 相对初始位置发生变化。`diff_drive_controller` 根据轮子的 `position` 反馈计算里程计，并发布：

```text
/diff_drive_controller/odom
odom → base_footprint
```

### A3. 机械臂轨迹控制

#### 1. 在固定抓取工位重新启动

停止 A2 的终端 1 仿真，然后在终端 1 执行：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch training_control bringup.launch.py spawn:=pickup
```

#### 2. 依次执行预接近、接触、抬升轨迹

在终端 2 加载环境后，依次执行：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/approach.yaml

ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/contact.yaml

ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/lift.yaml
```

三次轨迹的 Action 预期结果均为：

```text
error_code: 0
Goal finished with status: SUCCEEDED
```

三个 goal 文件分别对应：

- `goals/approach.yaml`：预接近姿态，`time_from_start` 为 6 秒；
- `goals/contact.yaml`：接触姿态，`time_from_start` 为 4 秒；
- `goals/lift.yaml`：抬升姿态，`time_from_start` 为 4 秒。

#### 3. 查看关节状态

```bash
ros2 topic echo --once /joint_states --field position
```

机械臂位置位于数组最后四个元素，顺序为 `arm_1_joint` 到 `arm_4_joint`。抬升结束后应接近：

```text
0.0, 0.621972, -0.585301, 1.534125
```

### A4. 吸盘吸取物资块

#### 1. 重新启动并到达接触姿态

停止 A3 的终端 1 仿真，然后重新启动到固定抓取工位：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch training_control bringup.launch.py spawn:=pickup
```

在终端 2 依次发送预接近和接触轨迹：

```bash
cd ~/ros2_ws/training_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/approach.yaml

ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/contact.yaml
```

#### 2. 检查吸附前的状态

终端 2 执行：

```bash
ros2 topic echo /suction/sealed \
  --once \
  --timeout 3 \
  --qos-reliability reliable \
  --qos-durability transient_local
```

预期：

```text
data: false
```

#### 3. 开启吸盘并检查密封反馈

```bash
ros2 service call /suction/set std_srvs/srv/SetBool "{data: true}"
```

等待一小段时间后再次执行：

```bash
ros2 topic echo /suction/sealed \
  --once \
  --timeout 3 \
  --qos-reliability reliable \
  --qos-durability transient_local
```

预期：

```text
data: true
```

#### 4. 抬升并确认物资块离地

保持吸盘开启，执行：

```bash
ros2 action send_goal \
  /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  --stdin --feedback < goals/lift.yaml
```

预期：

```text
error_code: 0
Goal finished with status: SUCCEEDED
```

再次确认密封状态：

```bash
ros2 topic echo /suction/sealed \
  --once \
  --timeout 3 \
  --qos-reliability reliable \
  --qos-durability transient_local
```

仍应输出：

```text
data: true
```

同时在 Gazebo 中确认物资块随吸盘一起离开地面。

## 所用资源

### 题目提供资源

- `training_description`：机器人外观、碰撞、惯性、关节限位及传感器描述；
- `training_sim`：Gazebo 场地、物资块、放置区、栅格地图和 `SuctionSystem` 吸盘插件；
- `training_bringup`：题目提供的 Gazebo 仿真启动入口。

原题 `LICENSE`、`NOTICE` 及相关说明文件保留在工作区中。

### 官方与开源依赖

- ROS 2 Jazzy；
- Gazebo Harmonic；
- `ros2_control`、`ros2_controllers`：
  - `diff_drive_controller`；
  - `joint_state_broadcaster`；
  - `joint_trajectory_controller`；
- `gz_ros2_control`：连接 Gazebo Sim 与 `ros2_control`；
- `ros_gz_sim`、`ros_gz_bridge`：Gazebo 与 ROS 2 的实体生成和话题桥接；
- `teleop_twist_keyboard`：键盘速度控制；
- `xacro`、`robot_state_publisher`：机器人描述展开和 TF 发布。

### 本项目新增内容

- `src/training_control/config/controllers.yaml`：控制器配置和参数；
- `src/training_control/urdf/training_robot_control.urdf.xacro`：复用原模型并接入 `ros2_control`；
- `src/training_control/launch/bringup.launch.py`：仿真与控制器统一启动入口；
- `goals/approach.yaml`、`goals/contact.yaml`、`goals/lift.yaml`：机械臂三段预设轨迹；
- `tools/arm_pose.py`：机械臂正运动学验证脚本，计算吸盘位置与俯仰角。

### 参考资料

- ROS 2 Jazzy 官方教程：https://docs.ros.org/en/jazzy/Tutorials.html
- ros2_control Jazzy 文档：https://control.ros.org/jazzy/index.html
- Gazebo Harmonic 与 ROS 2：https://gazebosim.org/docs/harmonic/ros_installation/

## 前置题目要求

### 构建与启动

使用 Ubuntu 24.04。先安装 ROS 2 Jazzy、rosdep 和 colcon。首次使用 rosdep 时先运行 `sudo rosdep init`。在新终端进入 `training_ws`，执行以下命令安装 Gazebo Harmonic 依赖并启动仿真。

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH

source /opt/ros/jazzy/setup.bash &&
rosdep update &&
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y &&
source /opt/ros/jazzy/setup.bash &&
colcon build --symlink-install &&
source install/local_setup.bash &&
ros2 launch training_bringup sim.launch.py
```

安装后第二次加载 Jazzy 会将新装的 Gazebo 库加入搜索路径。若此前构建失败，可将构建命令改为 `colcon build --symlink-install --cmake-clean-cache`，让 CMake 重新查找依赖。

启动后，`training_robot` 出现在入口区，场地内有八个带标签的物资块、四色放置区和两根低挡杆。底盘和机械臂在接入控制前是被动关节。用 `gui:=false` 仅启动服务端。ROS 节点可设 `use_sim_time:=true` 跟随 `/clock`。

### 模型与控制接入

- `training_description` 的 `urdf/platform.xacro` 定义 `training_platform` 宏。可在自己的 Xacro 中引用它并添加控制接口，启动时用 `robot_xacro:=/绝对路径/你的模型.urdf.xacro` 传入。
- 四个轮关节为 `front_left_wheel_joint`、`rear_left_wheel_joint`、`front_right_wheel_joint`、`rear_right_wheel_joint`。四个臂关节为 `arm_1_joint` 至 `arm_4_joint`。轮半径、左右轮距和关节限位可从模型读取。底盘参考系为 `base_footprint`，吸盘口中心为 `suction_tip`。
- 公共题使用 ROS 2 官方 `teleop_twist_keyboard`，可安装 `ros-jazzy-teleop-twist-keyboard`。按你的控制器接口设置速度话题与消息类型。使用带时间戳的消息时，键盘节点也应使用仿真时间。

### 固定抓取工位

启动时添加 `spawn:=pickup`，机器人会在近排物资前启动，车头朝世界坐标系 +X，目标块中心在车头方向约 0.445 米处（以 `base_footprint` 为参考）。物资块边长为 0.20 米，静置后顶面离地约 0.20 米。计算抓取姿态时，令 `suction_tip` 的 +X 轴朝下，吸盘口对准物资块顶面内部，并保留约 1–13 毫米间隙。

| 接口 | 用途 |
| --- | --- |
| `/suction/set`，`std_srvs/srv/SetBool` | `true` 开启吸盘，`false` 关闭并释放物资。服务返回值表示开关请求已收到。 |
| `/suction/sealed`，`std_msgs/msg/Bool` | 仿真中的吸附状态。后启动的订阅端可使用 `transient_local` 获取最近一次状态。 |

吸附成功后，物资块应随吸盘一起抬起。重新启动仿真即可恢复固定工位。

### 视觉与导航

场地中有食品、工具、仪器和药品四类物资，每类两块。默认 `seed:=7` 固定远排标签顺序，`bar_gap:=1.0` 将挡杆间通道设为 1 米。完成默认场地的验收后，可更换种子或将通道宽度设在 0.85–1.05 米内，测试场景变化。

启动日志会打印场地文件所在目录，也可用 `run_directory:=/绝对路径/输出目录` 指定。该目录包含 `training_room.sdf` 和两份可加载的栅格地图。地图 `field.yaml` 包含围墙和挡杆，`localization.yaml` 包含围墙。导航题可从源码中的 `src/training_sim/config/field.yaml` 读取前排物资的位置、类别顺序和对应放置区。

用 `sensors:=true` 开启 RGB-D 相机和三维雷达。RGB、深度和相机内参分别发布在 `/training/camera/image`、`/training/camera/depth_image`、`/training/camera/camera_info`，点云发布在 `/training/lidar/points`。使用自定义机器人 Xacro 时，可将启动参数 `sensors` 转交给模型宏的 `with_sensors` 参数。

模型来源和许可见同目录的 `NOTICE` 与 `LICENSE`。
