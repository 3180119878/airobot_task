# nav_robot_car vs nav_robot_dog 实施方案对比

## 项目定位

| 维度 | nav_robot_car | nav_robot_dog |
|------|--------------|---------------|
| 路径 | `/home/heu401/nav_robot_car` | `/home/heu401/nav_robot_dog` |
| 包名 | `go2_nav_ros1` | `go2_nav_ros1` |
| 机器人类型 | 矩形小车 (0.70×0.32×0.22m) | Unitree Go2 四足机器狗 |
| 仿真环境 | 纯 ROS 仿真（无 Gazebo） | Gazebo + robocup_home.world |
| 定位 | ROS 导航教学入门 | 进阶：四足机器人导航 |
| 启动命令 | 分步启动（多个终端） | 一键启动 `./run_gazebo_nav.sh full` |

---

## 一、仿真方案对比（最本质的区别）

### nav_robot_car — 纯 ROS 仿真（无 Gazebo）

```
无图形界面，仅命令行输出
  ├── fake_go2_base.py → 简单运动学积分（x += v*dt）
  ├── fake_laser_scan.py → 基于 map 的射线追踪
  ├── map_server → 加载 map.yaml/map.pgm
  ├── AMCL → 定位（基于 fake scan）
  ├── move_base → 规划导航
  └── RViz → 可视化

特点：
  + 无 Gazebo，不耗 GPU
  + 启动快（几秒）
  + 简单可靠，适合学习导航原理
  - 无物理引擎
  - 无 3D 可视化
  - 机器人只显示为矩形
```

### nav_robot_dog — Gazebo 仿真

```
Gazebo 图形界面
  ├── robocup_home.world（含墙壁）
  ├── 16 件家具模型（床、沙发、桌椅等）
  ├── 3D 机器狗模型（含步态动画）
  ├── gazebo_go2_base.py → SetModelState + MotorCmd 步态
  ├── Gazebo 激光雷达传感器 → /scan
  ├── map_server → 加载 map_slam.yaml
  ├── AMCL → 定位（基于真实仿真激光）
  ├── move_base → 规划导航
  ├── world_to_map 静态 TF
  └── RViz → 可视化

特点：
  + 3D 场景真实
  + 机器狗有步态动画
  + 用户体验好（适合演示）
  - 启动慢（30s+）
  - 高资源消耗（GPU/内存）
  - 调试困难（多组件耦合）
```

---

## 二、机器人模型对比

### nav_robot_car — 简单矩形

```xml
<!-- go2_nav_base.urdf.xacro — 64 行，仅含 4 个 link -->
base_footprint → base_link (0.70×0.32×0.22m box)
              → lidar_link
              → imu_link

 mass: 15 kg
 惯性: 简单立方体估算
 无关节、无网格、无碰撞体（仅用于可视化）
```

### nav_robot_dog — 完整四足机器狗

```xml
<!-- go2_robot.urdf.xacro + go2/ 目录下 6 个 xacro 文件 -->
base_footprint → base_link → trunk → FR_hip → FR_thigh → FR_calf → FR_foot
                                    → FL_hip → FL_thigh → FL_calf → FL_foot
                                    → RR_hip → RR_thigh → RR_calf → RR_foot
                                    → RL_hip → RL_thigh → RL_calf → RL_foot
                                    → imu_link
                                    → lidar_link

 34 个 link, 12 个 revolute 关节
 7 个 .dae 3D 网格文件
 12 个 transmission 配置
 Gazebo 传感器: IMU + 激光雷达
 总 URDF 代码量: ~500 行
```

---

## 三、底层控制方案对比

### nav_robot_car — 纯运动学积分

```
fake_go2_base.py（ROS 节点，120 行）

cmd_vel → 内部积分 → x += vx*cos(yaw)*dt - vy*sin(yaw)*dt
                          y += vx*sin(yaw)*dt + vy*cos(yaw)*dt
                          yaw += wz*dt
                       → 发布 /odom + TF（odom → base_footprint）

特点：
  + 纯数学计算，无外部依赖
  + 实时性可靠
  - 无物理效果
  - 无碰撞
  - 里程计开环（积分漂移）
```

### nav_robot_dog — SetModelState 瞬移 + 步态

```
gazebo_go2_base.py（ROS 节点，273 行）

cmd_vel → 内部积分（同上）
        → SetModelState 设置 Gazebo 位置
        → MotorCmd × 12 发布步态关节角度
        → 发布 /odom + TF（odom → base_footprint）
        → 订阅 /initialpose（同步初始位姿到 Gazebo）

特点：
  + 3D 步态视觉效果
  + Gazebo 位置保持（不倒）
  - 绕过物理碰撞
  - 依赖 Gazebo 服务（SetModelState/GetModelState）
  - 初始化慢（需等待 Gazebo 启动）
```

---

## 四、定位方案对比

| 维度 | nav_robot_car | nav_robot_dog |
|------|:-------------:|:-------------:|
| 定位方式 | AMCL | AMCL（同左） |
| 激光数据 | `fake_laser_scan.py` 基于地图射线追踪 | Gazebo 雷达传感器真实测量 |
| 地图 → odom TF | `map_odom_bridge` 静态发布 + AMCL 覆盖 | `world_to_map` 静态 + AMCL 发布 |
| world → map | 无（没有 world 坐标系） | `world_to_map` 静态 identity |
| 2D Pose Estimate | 需要 | 需要 |
| 初始化复杂度 | 低 | 高（需等 Gazebo 模型准备） |

**关键差异——`map_odom_bridge` vs `world_to_map`：**

| | nav_robot_car | nav_robot_dog |
|--|:-------------:|:-------------:|
| TF bridge | `map → odom`（静态，AMCL 后覆盖） | `world → map`（静态，恒为 identity） |
| 原因 | 纯 ROS 仿真，无 world 坐标系 | Gazebo 使用 world 坐标系 |
| 问题 | map_odom_bridge 与 AMCL 冲突 | 无冲突（AMCL 发布 map→odom，互不干扰） |

nav_robot_car 留了 `map_odom_bridge` 但实际 AMCL 启动后会覆盖，无冲突风险。nav_robot_dog 踩过这个坑（两个 `map→odom` 打架导致 2D Pose Estimate 后位置错乱），最终用 `world→map` 解决。

---

## 五、激光雷达方案对比

### nav_robot_car — 模拟射线追踪

```
fake_laser_scan.py
  ├── 订阅 /map 获取栅格地图
  ├── 查询 TF（map → lidar_link）获取位置
  ├── 对每条射线 → 步进检测栅格是否被占用
  └── 发布 /scan（sensor_msgs/LaserScan）

特点：
  + 无需硬件/Gazebo
  + 基于真实地图数据
  - 无法检测动态障碍物
  - 无法检测地图外的物体
```

### nav_robot_dog — Gazebo 传感器

```
Gazebo <sensor type="ray"> 在 URDF 中定义
  ├── 180 条射线，±180°
  ├── 探测距离 0.15~6.0m
  ├── libgazebo_ros_laser.so 直接发布 /scan
  └── 物理引擎计算反射距离

特点：
  + 检测所有 Gazebo 物体（家具、墙壁）
  + 可检测动态物体
  + 噪声可调（gaussian 噪声）
  - 需要 Gazebo 运行
```

---

## 六、导航栈对比

### 相同点

```
共同使用的标准 ROS 导航组件：
  ├── map_server（加载 .yaml/.pgm）
  ├── AMCL（定位）
  ├── move_base（规划 + 控制）
  │   ├── global_planner: NavfnROS
  │   ├── local_planner: DWAPlannerROS
  │   └── costmap: static + obstacle + inflation
  └── RViz（可视化）
```

### 不同点

| 维度 | nav_robot_car | nav_robot_dog |
|------|:-------------:|:-------------:|
| 使用的启动文件 | `navigation.launch` + `fake_bringup.launch` | `gazebo_nav_full.launch`（含全部） |
| 安全过滤器 | ✅ `safety_filter.launch`（限幅 cmd_vel） | ❌ 不需要（关闭了） |
| lidar_link bridge | ✅ `lidar_link_bridge` 静态 TF | ❌ 不需要（URDF 自带） |
| robot_description | `go2_nav_base.urdf.xacro` | `go2_robot.urdf.xacro` |
| map_odom_bridge | ✅ 存在 | ❌ 已移除（改用 world→map） |
| 导航是否需要 Gazebo | ❌ 不需要 | ✅ 必须 |

### nav_robot_car 的启动步骤

```bash
# 终端 1
roslaunch go2_nav_ros1 fake_bringup.launch

# 终端 2
roslaunch go2_nav_ros1 navigation.launch use_sim_time:=false

# 终端 3
roslaunch go2_nav_ros1 rviz.launch
```

### nav_robot_dog 的启动步骤

```bash
# 一条命令
./run_gazebo_nav.sh full
# 或
roslaunch go2_nav_ros1 gazebo_nav_full.launch
```

---

## 七、安全措施对比

| 安全措施 | nav_robot_car | nav_robot_dog |
|---------|:-------------:|:-------------:|
| `safety_filter` 限幅 | ✅ cmd_vel_nav → cmd_vel | ❌ 不需要 |
| `topic_watchdog` 心跳 | ✅ 有 launch 文件 | ❌ 已删除 |
| `cmd_vel_timeout` 超时归零 | ✅ 0.5s | ✅ 同左 |
| 碰撞检测 | ❌ 无物理碰撞 | ❌ SetModelState 绕过 |
| 避障方式 | costmap obstacle_layer 激光更新 | 同左 |

---

## 八、文件组织对比

### nav_robot_car — 简洁

```
src/go2_nav_ros1/
├── scripts/（6 个脚本）
│   ├── fake_go2_base.py         # 底盘仿真
│   ├── fake_laser_scan.py       # 激光仿真
│   ├── cmd_vel_safety_filter.py # 安全限幅
│   ├── go2_standard_interface.py
│   ├── initial_pose_publisher.py
│   ├── topic_watchdog.py
│   └── waypoint_nav.py
├── urdf/
│   └── go2_nav_base.urdf.xacro  # 唯一模型
├── config/（10 个配置）
├── launch/（14 个启动文件）
├── maps/（demo+正式地图）
├── rviz/
│   └── go2_nav.rviz
├── docs/（4 个文档）
├── CMakeLists.txt
└── package.xml

机器人文件数: ~40
总代码量: ~2000 行
```

### nav_robot_dog — 复杂

```
src/go2_nav_ros1/
├── scripts/（1 个脚本）
│   └── gazebo_go2_base.py       # Gazebo 适配器（唯一必需脚本）
├── urdf/
│   ├── go2_robot.urdf.xacro     # 主模型
│   └── go2/（6 个 xacro）
│       ├── const.xacro           # 物理常量
│       ├── leg.xacro             # 腿关节宏
│       ├── transmission.xacro    # 传动配置
│       ├── gazebo.xacro          # Gazebo 传感器
│       └── materials.xacro       # 材质颜色
├── meshes/
│   ├── go2/（7 个 .dae 网格）
│   └── textures/（家具纹理）
├── models/（7 个家具 .model）
├── worlds/
│   └── robocup_home.world
├── config/（6 个配置）
├── launch/（5 个启动文件）
├── maps/（SLAM 地图）
├── rviz/
│   └── go2_nav.rviz
├── CMakeLists.txt
└── package.xml

机器人文件数: ~80
总代码量: ~4000 行
```

---

## 九、学习曲线对比

| 学习阶段 | nav_robot_car | nav_robot_dog |
|---------|:-------------:|:-------------:|
| **导航原理学习** | ⭐⭐⭐⭐⭐ 适合 | ⭐⭐ 复杂干扰多 |
| **ROS 基础** | ⭐⭐⭐⭐⭐ 纯 ROS 概念 | ⭐⭐ 混入 Gazebo 概念 |
| **调试难度** | ⭐⭐⭐⭐⭐ 简单快速 | ⭐⭐ 慢、组件多 |
| **视觉效果** | ⭐⭐ 仅 RViz 矩形 | ⭐⭐⭐⭐⭐ 3D 机器狗+家具场景 |
| **演示展示** | ⭐⭐ 枯燥 | ⭐⭐⭐⭐⭐ 生动 |
| **新机器人适配** | ⭐⭐⭐⭐⭐ 换 URDF 即可 | ⭐ 需大量适配 |

---

## 十、总结对比表

| 维度 | nav_robot_car | nav_robot_dog |
|------|:-------------:|:-------------:|
| **仿真引擎** | 纯 ROS（无 Gazebo） | Gazebo |
| **机器人模型** | 矩形盒子（64 行 URDF） | 完整四足（~500 行 URDF + 网格） |
| **运动控制** | `fake_go2_base` 积分 | `gazebo_go2_base` + SetModelState |
| **步态动画** | ❌ 无 | ✅ MotorCmd × 12 |
| **激光雷达** | `fake_laser_scan` 射线追踪 | Gazebo `<sensor type="ray">` |
| **场景家具** | ❌ 无 | ✅ 16 件 3D 家具 |
| **导航栈** | move_base + AMCL + map_server | 同左 |
| **安全过滤器** | ✅ | ❌ |
| **world→map TF** | ❌ 不需要 | ✅ 必需 |
| **/initialpose 同步** | ❌ 不需要 | ✅ 同步到 Gazebo |
| **启动时间** | ~5 秒 | ~30 秒 |
| **自定义脚本数量** | 6 个（含废弃） | 1 个（精简后） |
| **总代码量** | ~2000 行 | ~4000 行 |
| **适合场景** | 学习导航原理 | 效果演示、进阶 |
| **维护成本** | 低 | 高 |
