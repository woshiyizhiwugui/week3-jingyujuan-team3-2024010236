# Week 3 实验报告｜ROS 服务、TF 坐标变换与四轮车仿真

**姓名** 敬钰娟　｜　**学号** 2024010135　｜　team3　｜　**实验日期** 2026 年 12 月 14 日

github repository:https://github.com/woshiyizhiwugui/week3-jingyujuan-team3-2024010236.git

## 一、实验目标与环境

本次实验围绕两个问题展开。第一，客户端如何通过 ROS 服务获得计算结果？第二，机器人运动时，如何区分车体在环境中的运动与传感器在车上的固定安装关系？为验证后一个问题，我先用 Turtlesim 提供可控的平面运动，再用 Gazebo 模拟四轮车，最后在关闭仿真器后通过 rosbag 和 RViz 检查运动轨迹。

| 项目 | 实验配置 |
|---|---|
| 操作系统 | VMware 虚拟机，Ubuntu 20.04.6 LTS，x86_64 |
| 开发环境 | ROS 1 Noetic、Python 3、Catkin |
| 工作空间 | `~/catkin_ws`，复用 Week 2 的 `beginner_tutorials` |
| 仿真与可视化 | Turtlesim、Gazebo Classic 11、RViz |
| 数据检查 | tf_echo、tf2_tools、Graphviz、rosbag |
| 提交目录 | `~/Week3` |

每个新终端先加载环境。在独立终端运行 `roscore`，后续切换实验时保留该进程。

```bash
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash
rosversion -d
rospack find beginner_tutorials
rospack find tf2_tools
command -v dot
rospack find gazebo_plugins
rospack find teleop_twist_keyboard
```

![图 1　ROS 环境与依赖检查](images/01_environment.png)

## 二、任务一｜实现两整数求和服务

### 2.1 定义并生成服务接口

在 [AddTwoInts.srv](srv/AddTwoInts.srv) 中用分隔线区分请求和响应。客户端提供两个整数，服务端返回一个整数。

```text
int64 a
int64 b
---
int64 sum
```

在 [package.xml](package.xml) 中加入编译依赖 `message_generation` 和运行依赖 `message_runtime`。在 [CMakeLists.txt](CMakeLists.txt) 中用 `add_service_files` 注册接口，通过 `generate_messages` 生成 Python 可导入的服务类型。

```bash
cd ~/catkin_ws
catkin_make
source devel/setup.bash
rossrv show beginner_tutorials/AddTwoInts
python3 -c 'from beginner_tutorials.srv import AddTwoInts; print("Service generated successfully!")'
```

编译输出达到 100%，`rossrv show` 显示的字段名称、类型和顺序与定义一致。

![图 2　服务接口生成与检查](images/02_service_definition.png)

### 2.2 启动服务并测试

[服务端](scripts/add_two_ints_server.py) 使用 `rospy.Service` 注册服务，回调函数读取 `req.a` 和 `req.b`，计算后通过 `AddTwoIntsResponse` 返回结果。`rospy.spin()` 让服务端在一次请求结束后继续等待。

[客户端](scripts/add_two_ints_client.py) 从命令行接收两个整数，等待服务可用，再通过 `rospy.ServiceProxy` 发出请求并读取 `response.sum`。其中 `/add_two_ints` 是服务名，`beginner_tutorials/AddTwoInts` 是规定数据格式的服务类型。

```bash
# 终端 A，保持运行
rosrun beginner_tutorials add_two_ints_server.py

# 终端 B，依次发出三次请求
rosrun beginner_tutorials add_two_ints_client.py 2 3
rosrun beginner_tutorials add_two_ints_client.py 10 -4
rosrun beginner_tutorials add_two_ints_client.py 100 200
```

| 请求 a | 请求 b | 预期和 | 客户端收到的结果 | 核对 |
|---:|---:|---:|---:|---|
| 2 | 3 | 5 | 5 | 一致 |
| 10 | -4 | 6 | 6 | 一致 |
| 100 | 200 | 300 | 300 | 一致 |

三次请求使用同一个服务端进程。第二组输入包含负数，客户端收到 6，说明负号在参数解析和服务传输过程中得到保留。

![图 3　服务端处理请求](images/03_service_server.png)

![图 4　客户端三组测试结果](images/04_service_client.png)

## 三、任务二｜构建车体与传感器的三维 TF 树

### 3.1 用小乌龟位姿发布动态变换

停止求和服务，保留 ROS Master。任务二和任务三使用系统时间，只启动一个 Turtlesim 实例。以下持续运行的节点分别在独立终端启动，等 TF 发布后再操作方向键。

```bash
rosparam set /use_sim_time false
rosrun turtlesim turtlesim_node
rosrun beginner_tutorials pose_to_tf.py
roslaunch beginner_tutorials static_tf.launch
rosrun turtlesim turtle_teleop_key
```

[pose_to_tf.py](scripts/pose_to_tf.py) 订阅 `/turtle1/pose`，将第一帧的位置记为 $(x_0,y_0)$。每收到一帧数据，就用当前 ROS 时间发布一次 `odom → base_link`。平移量为 $(x-x_0,y-y_0,0)$，偏航角直接使用小乌龟的 $\theta$。按 $(x,y,z,w)$ 排列的旋转四元数为

$$
q=(0,0,\sin(\theta/2),\cos(\theta/2)).
$$

第一帧只用于平移归零。即使小乌龟启动时位于画布中央，车体在 odom 中的初始平移仍为零。

### 3.2 设置四组静态变换

[static_tf.launch](launch/static_tf.launch) 使用四个 `tf2_ros/static_transform_publisher` 节点。下表中的平移均在直接父坐标系下表示，旋转按 Roll、Pitch、Yaw 排列。

| 父坐标系 | 子坐标系 | 平移 (x, y, z)，米 | 旋转角，度 |
|---|---|---|---|
| base_link | laser | (0.15, 0, 0.25) | (0, 0, 0) |
| base_link | imu_link | (0, 0, 0.10) | (0, 0, 0) |
| base_link | camera_link | (0.20, 0, 0.30) | (0, 0, 0) |
| camera_link | camera_optical_frame | (0, 0, 0) | (-90, 0, -90) |

相机位于车体前方 20 厘米、上方 30 厘米。按照 REP 103，车体坐标轴为 X 向前、Y 向左、Z 向上。相机光学坐标轴为 **X 向右、Y 向下、Z 向前**。两个相机坐标系共用原点，因此最后一级变换只改变方向。

### 3.3 对比运动前后的读数

在运动前和停车后分别执行前两条查询，再逐项检查传感器相对于直接父坐标系的变换。每条命令持续输出，记录后按 Ctrl+C 切换。

```bash
rosrun tf tf_echo odom base_link
rosrun tf tf_echo odom camera_optical_frame
rosrun tf tf_echo base_link laser
rosrun tf tf_echo base_link imu_link
rosrun tf tf_echo base_link camera_link
rosrun tf tf_echo camera_link camera_optical_frame
```

| 检查对象 | 运动前 | 平移、转向后 |
|---|---|---|
| 车体相对 odom | 实测平移为 (0, 0, 0) | X、Y 反映相对起点的位移，朝向由当前偏航角决定 |
| 光学坐标系相对 odom | 初始朝向为零时，按安装参数得到 (0.20, 0, 0.30) 米 | 水平位置随车体位移和朝向变化，高度保持 0.30 米 |
| 相机相对车体 | 前移 0.20 米，上移 0.30 米 | 安装位置和方向不变 |

![图 5　运动前车体相对 odom 的平移](images/05_tf_before_motion.png)

![图 6　运动前相机光学坐标系的位姿](images/06_camera_before_motion.png)

![图 7　键盘控制小乌龟平移和转向](images/07_turtlesim_motion.png)

![图 8　运动后相机光学坐标系的读数](images/08_camera_after_motion.png)

![图 9　运动后车体的读数](images/09_tf_after_motion.png)

从 odom 查询光学坐标系时，TF 依次经过 **odom → base_link → camera_link → camera_optical_frame**。设车体相对起点的平移为 $(X,Y,0)$，则光学坐标系原点在 odom 中的位置为

$$
(X+0.20\cos\theta,\;Y+0.20\sin\theta,\;0.30).
$$

这解释了一个容易忽略的现象。即使车体原地转向，相机也会沿半径 0.20 米的圆弧移动，因为它安装在车体原点前方。

光学变换实际输出为平移 (0, 0, 0)，四元数 (0.5, -0.5, 0.5, -0.5)，对应欧拉角 (-90°, 0°, -90°)。输出四元数与启动文件中的四个分量整体反号。由于 $q$ 和 $-q$ 表示同一个旋转，两者方向一致。

### 3.4 生成并检查 TF 树

```bash
cd ~/Week3
rosrun tf2_tools view_frames.py
xdg-open frames.pdf
```

工具监听约 5 秒后生成 [完整 TF 树](frames.pdf)。核对时从根节点 odom 向下追踪，车体下有雷达、IMU 和相机三个分支，光学坐标系只挂在 camera_link 下。六个坐标系应由五条边连接，每个非根节点只有一个直接父节点。

![图 14　TF 树的父子关系](images/14_tf_tree.png)

## 四、任务三｜在 RViz 中对比参考系

保持任务二的节点运行，另开终端执行 `rosrun rviz rviz`。在 Displays 中添加 TF 和 Axes，将 Axes 的 Reference Frame 设为 `camera_link`，长度设为 0.3 米，半径设为 0.01 米。两次观察只改变 Global Options 中的 Fixed Frame。

| Fixed Frame | 观察基准 | 控制小乌龟时的现象 |
|---|---|---|
| odom | 里程计坐标系 | 车体和相机同时移动，转向时两者的坐标轴一起旋转 |
| base_link | 车体坐标系 | 车体固定，相机保持在前上方，odom 相对车体发生移动 |

![图 15　以 odom 为固定参考系](images/15_rviz_odom.png)

![图 16　以 base_link 为固定参考系](images/16_rviz_base_link.png)

Fixed Frame 决定 RViz 用哪个坐标系表达全场景，Axes 的 Reference Frame 决定画出哪一组轴。切换观察基准不会修改 TF 发布的数据。检查行驶路径时使用 odom 更直观，核对传感器安装位置时使用 base_link 更方便。

## 五、任务四｜Gazebo 四轮车仿真与运动回放

### 5.1 建立并重载世界

停止 Turtlesim、键盘控制和任务二的 TF 发布节点，保留独立运行的 ROS Master，避免两个节点同时发布同一条车体变换。先启动空世界，再用 SDF 编写并保存 [week3.world](worlds/week3.world)。两个蓝色立方体位于 (4, ±3, 0.5)，两个橙色圆柱体位于 (-3, ±3, 0.5)，单位为米。四个障碍物均固定在场景中，原点附近留给小车。

```bash
# 第一次启动空世界
roslaunch gazebo_ros empty_world.launch

# 停止上面的启动进程后，重载保存的场景
export LIBGL_ALWAYS_SOFTWARE=1
roslaunch gazebo_ros empty_world.launch world_name:=$HOME/Week3/worlds/week3.world
```

![图 17　重载包含四个静态障碍物的场景](images/17_gazebo_world.png)

### 5.2 定义并加载四轮车

[week3_car.urdf](urdf/week3_car.urdf) 采用左右各两个车轮的布局。底盘和车轮分别定义外观、碰撞几何、质量和惯性，四个连续旋转关节均绕局部 Y 轴转动。

| 项目 | 模型参数 |
|---|---|
| 底盘 | 0.60 × 0.40 × 0.15 米，质量 5 千克 |
| 单个车轮 | 半径 0.10 米，宽 0.05 米，质量 0.5 千克 |
| 前后轴距与左右轮距 | 0.40 米、0.46 米 |
| 驱动插件 | `libgazebo_ros_skid_steer_drive.so`，更新频率 50 Hz |
| 关节 | `front_left_joint`、`front_right_joint`、`rear_left_joint`、`rear_right_joint` |
| 接口 | 订阅 `/cmd_vel`，发布 `/odom`，开启 `odom → base_link` 变换 |

```bash
rosrun gazebo_ros spawn_model -file ~/Week3/urdf/week3_car.urdf \
  -urdf -model week3_car -x 0 -y 0 -z 0.16
```

轮心相对底盘原点低 0.05 米，轮半径为 0.10 米。将底盘初始高度设为 0.16 米，轮底距离地面约 0.01 米，减少生成时车轮与地面重叠的可能。

![图 18　重载场景中的四轮小车](images/18_gazebo_car.png)

### 5.3 检查话题并控制运动

```bash
rostopic list
rostopic info /cmd_vel
rostopic echo -n 1 /odom
rostopic echo -n 2 /clock
rostopic info /tf
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

检查 `/clock` 时比较连续两条时间戳，仿真运行时后一条应大于前一条。键盘节点启动时显示线速度设置为 0.5 米/秒，角速度设置为 1.0 弧度/秒。按 i 前进，逗号键后退，j 和 l 控制左右转向，k 停车。这些数值是控制指令的设置值，实际运动由里程计反馈。

![图 19　Gazebo 话题与连接检查](images/19_gazebo_topics.png)

![图 20　键盘控制与仿真场景](images/20_keyboard_control.png)

### 5.4 录制运动数据

保持 Gazebo 和键盘控制节点运行，另开终端启动录制。随后在控制终端完成直行、转向和停车，最后按 k 停车，再回到录制终端按 Ctrl+C 结束写入。

```bash
cd ~/Week3/bags
rosbag record -O week3.bag /cmd_vel /odom /tf /tf_static
# 录制停止后执行
rosbag info week3.bag
```

| 话题 | 消息类型 | 用途 |
|---|---|---|
| /cmd_vel | geometry_msgs/Twist | 保存控制端要求的线速度和角速度 |
| /odom | nav_msgs/Odometry | 保存车体位姿和速度，供 RViz 绘制历史位姿 |
| /tf | tf2_msgs/TFMessage | 保存带时间戳的动态坐标变换，确定车体的位置和方向 |
| /tf_static | tf2_msgs/TFMessage | 保存固定安装关系，仅在有静态消息发布时写入 |

录制命令同时订阅四个话题。实际写入的时长、话题和消息数见图 21。若车模仅发布动态 TF，`/tf_static` 不会出现在统计结果中。[录制文件 week3.bag](bags/week3.bag)

![图 21　rosbag info 录制统计](images/21_rosbag_info.png)

### 5.5 关闭 Gazebo 后在 RViz 回放

结束键盘控制、Gazebo 和实时位姿发布进程，保留 ROS Master。先检查节点列表，再启用仿真时间并打开 RViz。

```bash
rosnode list
rosparam set /use_sim_time true
rosparam get /use_sim_time
rosrun rviz rviz
```

将 Fixed Frame 设置为 `odom`，添加 TF 和 Odometry。将 Odometry 的 Topic 设为 `/odom`，Keep 设为 500，采用箭头显示历史位姿。另开终端执行

```bash
rosbag play --clock ~/Week3/bags/week3.bag
```

![图 22　关闭 Gazebo 后在 RViz 中回放历史位姿](images/22_rviz_playback.png)

回放时，TF 显示当前时刻的车体坐标系，Odometry 保留多个历史位置和朝向。连续箭头的位置反映行驶路线，箭头朝向的变化反映转向。停车时位置变化很小，箭头可能重叠，因此不能仅凭箭头数量判断停车时长。

**时钟来源发生了变化。** 实时仿真期间，Gazebo 发布 `/clock`。关闭 Gazebo 后，`rosbag play --clock` 根据录制时间线生成并发布 `/clock`。启用仿真时间的节点据此同步。即使没有单独录制 `/clock`，仍可按录制时间回放。此时 RViz 使用已记录的位姿和变换，无需重新运行车辆物理仿真。

## 六、实验问题与处理

| 现象 | 排查与处理 |
|---|---|
| 加载工作空间时报目录不存在 | 使用 find 定位实际路径，将示例中的 `~/Week2/catkin_ws` 改为 `~/catkin_ws`，重新加载环境。 |
| Python 导入测试报 `event not found` | Bash 在双引号内处理了感叹号。将 Python 命令外层改为单引号后再验证，无需重新编译。 |
| 静态 TF 的时间显示为 0，四元数符号与配置相反 | 静态变换不随时间变化。结合平移和欧拉角核对，确认整体反号的四元数表示同一旋转。 |
| RViz 中相机标签重叠 | 两个相机坐标系共用原点。可通过调整视角、缩小标记或临时隐藏光学坐标系标签改善可读性。 |
| Gazebo 手动布置场景时卡顿 | 改用 SDF 直接填写障碍物尺寸和位置，关闭阴影，并通过 world_name 重载。这样可重复创建相同场景，卡顿的具体原因尚未单独定位。 |

## 七、实验总结

三组求和测试验证了 ROS 服务的请求与响应流程。TF 实验中，车体在 odom 中的位姿随运动更新，相机相对车体的安装关系保持固定。切换 RViz 参考系后，同一组数据可以分别用于检查运动轨迹和安装位置。

四轮车实验把控制指令、运动反馈和坐标变换联系起来。判断小车是否按照指令运动，需要将 `/cmd_vel` 与 `/odom` 对照，并用 `/tf` 确认观察基准。保留这些数据后，即使关闭 Gazebo，也可以在 RViz 中重复检查同一段运动。

