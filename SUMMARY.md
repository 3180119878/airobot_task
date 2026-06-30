# nav_robot_dog 项目总结

## 项目目标

在 Gazebo 仿真环境中，用 Unitree Go2 四足机器狗替代 WPR1/WPB_Home 轮式机器人，运行标准 ROS 导航栈（move_base + AMCL）实现自主导航。

---

## 最终架构

```
┌─────────────────────────────────────────────────────┐
│                  gazebo_nav_full.launch              │
│                                                      │
│  Gazebo (robocup_home.world + 16件家具模型)          │
│    ├── go2_robot.urdf.xacro (34 links, 12关节)      │
│    │   ├── gazebo_ros_control → controller_manager  │
│    │   │   └── UnitreeJointController ×12 (姿态保持) │
│    │   └── Gazebo 传感器: IMU + LaserScan            │
│    │                                                 │
│  gazebo_go2_base.py (唯一自定义脚本)                  │
│    ├── cmd_vel → 运动学积分 → SetModelState          │
│    ├── MotorCmd ×12 步态动画 (trot gait)             │
│    ├── /odom 里程计 + odom→base_footprint TF         │
│    ├── 订阅 /initialpose → 同步 Gazebo 位姿          │
│    └── 发布 /move_base/cancel → 清旧 goal            │
│                                                      │
│  Navigation Stack (标准ROS组件)                       │
│    ├── map_server → map_slam.yaml / map_slam.pgm     │
│    ├── AMCL → 激光定位, 发布 map→odom TF             │
│    └── move_base                                     │
│        ├── global_planner: NavfnROS                  │
│        ├── local_planner: DWAPlannerROS              │
│        └── costmap: static+obstacle+inflation        │
│                                                      │
│  TF: world → map (static) → odom (AMCL) →           │
│      base_footprint (gazebo_go2_base) →              │
│      base_link → trunk → ... (robot_state_publisher)  │
│                                                      │
│  RViz → 可视化 (fixed frame = map)                   │
└─────────────────────────────────────────────────────┘
```

---

## 走过的弯路（调试历程）

| # | 尝试 | 结果 | 原因 |
|:-|------|------|------|
| 1 | NAV_MODE 把腿改 fixed 关节 | Gazebo 崩溃 | 缺少 transmission，gazebo_ros_control 找不到关节 |
| 2 | `apply_body_wrench` 力驱动机器狗 | 飘移+翻倒 | 四足腿关节力矩与外施加力互相干扰 |
| 3 | 移除 map_odom_bridge，AMCL 独占 | 2D Pose Estimate 后位置错乱 | 无 map 帧导致 TF 树断裂 |
| 4 | 家具加 `-static` 参数 | 家具消失 | `-static -urdf` 组合参数冲突 |
| 5 | 代码手动画家具入 map.pgm | 和实际 SLAM 地图不对齐 | 改用 map_slam.pgm 解决 |
| 6 | 仅移动时 SetModelState | 静止时机器狗倒下 | 腿关节 PID 无法对抗重力 |
| 7 | `apply_body_wrench` 第2次尝试 | 还是不行 | 力驱动对四足机器人不合适 |

**所有尝试最终共识：** 四足机器狗没有 Gazebo 原生物理驱动（不像轮式有 diff_drive_controller），只能用 `SetModelState` 瞬移 + `MotorCmd` 步态做纯视觉效果。

---

## 最终核心参数

### DWA 规划器

| 参数 | 值 | 说明 |
|------|:---:|------|
| max_vel_theta | 2.0 rad/s | 最大旋转速度(115°/s)，转身快 |
| acc_lim_theta | 1.5 | 角加速度 |
| xy_goal_tolerance | 0.25 m | 位置容差 |
| yaw_goal_tolerance | 0.30 rad | 朝向容差 |
| inflation_radius | 0.35 m | 膨胀半径(门通过) |
| path_distance_bias | 30.0 | 路径跟随权重 |
| goal_distance_bias | 20.0 | 目标趋近权重 |
| occdist_scale | 0.2 | 障碍物惩罚(宽松) |
| sim_time | 2.0 s | 轨迹模拟时长 |
| robot_radius | 0.32 m | 机器人半径 |

### 步态参数（和 nav_unitree_ws 一致）

| 参数 | 值 |
|------|:---:|
| 站立姿态 | hip=0, thigh=0.67, calf=-1.30 |
| 步态频率 | 2 Hz |
| 步态类型 | trot（对角交替：FR+RL / FL+RR） |
| 身体弹跳 | 0.012m |

---

## 最终文件结构

```
nav_robot_dog/
├── run_gazebo_nav.sh                     # 一键启动脚本
├── compare_projects.md                   # 三个项目的方案对比文档
├── src/go2_nav_ros1/
│   ├── launch/
│   │   ├── gazebo_nav_full.launch        # 一键启动（主要入口）
│   │   ├── gazebo_bringup.launch         # 单开 Gazebo
│   │   ├── navigation.launch             # 单开导航栈
│   │   ├── robot_description.launch      # 加载机器狗模型
│   │   └── rviz.launch                   # 开 RViz
│   ├── scripts/
│   │   └── gazebo_go2_base.py            # 唯一必需自定义节点
│   ├── config/
│   │   ├── robot_control.yaml            # UnitreeJointController 配置
│   │   ├── dwa_local_planner_params.yaml # DWA 参数
│   │   ├── costmap_common_params.yaml    # 代价地图公共参数
│   │   ├── global_costmap_params.yaml    # 全局代价地图
│   │   ├── local_costmap_params.yaml     # 局部代价地图
│   │   └── move_base_params.yaml         # move_base 参数
│   ├── urdf/
│   │   ├── go2_robot.urdf.xacro         # 主模型文件
│   │   └── go2/ (const,leg,transmission,gazebo,materials)
│   ├── meshes/go2/ (7 个 .dae 网格)      # 机器狗 3D 模型
│   ├── meshes/textures/                   # 家具纹理
│   ├── models/ (7 个家具 model)           # 家具 URDF 模型
│   ├── worlds/robocup_home.world          # 仿真场景
│   ├── maps/map_slam.yaml + map_slam.pgm  # SLAM 地图
│   ├── rviz/go2_nav.rviz                 # RViz 配置
│   ├── CMakeLists.txt
│   └── package.xml
```

---

## 运行方式

```bash
# 完整系统（Gazebo + 机器狗 + 家具 + 导航 + RViz）
cd /home/heu401/nav_robot_dog
source devel/setup.bash
./run_gazebo_nav.sh full

# 或直接 roslaunch
roslaunch go2_nav_ros1 gazebo_nav_full.launch
```

### 使用步骤（启动后）

1. Gazebo 显示室内场景，机器狗站立
2. RViz 显示地图和 RobotModel
3. **2D Pose Estimate** → 点一下地图上的初始位置（必做）
4. **2D Nav Goal** → 点目标位置 → 机器狗开始移动

---

## 对比：三个项目的关系

```
nav_robot_car (纯ROS仿真, 入门)
  └── 矩形小车, fake_go2_base + fake_laser_scan
      └── 学习导航原理 (move_base + AMCL)

nav_unitree_ws (自定义导航, 参考)
  └── 四足机器狗, go2_goal_drive.py 自实现 A* + 步态
      └── 单体架构, 自实现规划器

nav_robot_dog (本项目, 最终方案)
  └── GK2 四足机器狗 + 标准ROS导航栈
      ├── 机器人控制: 仿 nav_unitree_ws (SetModelState+MotorCmd)
      └── 导航: 仿 nav_robot_car (move_base+AMCL+DWA)
```

---

## 关键技术决策

| 决策 | 选择 | 替代方案 |
|------|------|---------|
| 导航架构 | 标准 ROS 导航栈 | nav_unitree_ws 的自实现规划器（更简单但功能弱） |
| 机器人控制 | SetModelState + MotorCmd | apply_body_wrench（不适合四足） |
| 地图来源 | SLAM 扫描 map_slam.pgm | 手工标注家具位置（难维护） |
| 定位 | AMCL（需 2D Pose Estimate） | 无定位开环（nav_unitree_ws 方案） |
| TF bridge | world → map 静态 TF | map_odom_bridge（和 AMCL 冲突） |
| 启动方式 | 单文件一键启动（最终） | 多层 launch 嵌套（初期） |
