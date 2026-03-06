# mpc_controller

用于「 深圳北理莫斯科大学 北极熊战队 2025 赛季哨兵导航仿真/实车包 」的mpc局部路径规划器，基于开源 ROS1 动态规划库 [ros_motion_planning](https://github.com/ai-winter/ros_motion_planning?tab=readme-ov-file) 迁移并优化。

## 1. 快速开始

#### 	1.1 配置环境

1.1.1 按照「 [深圳北理莫斯科大学 北极熊战队 2025 赛季哨兵导航仿真/实车包](https://github.com/SMBU-PolarBear-Robotics-Team/pb2025_sentry_nav)  」的 readme.md 中的 2.2.1~2.2.3 配置环境

​	  **注意**：在2.2.1中需要安装「 配套仿真包：[rmu_gazebo_simulator](https://github.com/SMBU-PolarBear-Robotics-Team/rmu_gazebo_simulator) 」，且也需要按照该仿真包中的 2.2.1~2.2.3 配置环境。

1.1.2 安装 git

```bash
sudo apt install git
```

1.1.3 克隆仓库

（请将「 $your_ws 」替换为您在1.1.1中创建的工作空间的名称）

```bash
cd ~/$your_ws/src && git clone https
```

1.1.4 安装依赖

本项目使用 Conan (1.x 版本) 统一管理 C++ 第三方依赖（如 OSQP 等），无需手动拉取源码编译。

1. 安装 conan

```bash
pip install conan==1.59.0
conan remote add conancenter https://center.conan.io
```

2. 初始化 Conan 默认配置 (关键步骤)

   为了防止在 Ubuntu 下由于 C++11 ABI 导致的链接报错，必须初始化并修改默认 profile：

```bash
conan profile new default --detect
conan profile update settings.compiler.libcxx=libstdc++11 default
```

3.  一键安装依赖库

进入本控制器的包根目录，通过 Conan 自动下载并编译依赖（确保网络畅通）：

```
cd ~/$your_ws/src/ros_motion_planning/3rd
conan install . -if build --build=missing
```

**提示**：该命令会自动读取目录下的 `conanfile.txt`，一键配置好 OSQP 等所需的特定版本依赖。

4. 安装 glog

   ```bash
   sudo apt install libgoogle-glog-dev
   ```

1.1.5 编译

- 先编译好深北理的哨兵导航包和配套仿真包

- 然后再打开终端，依次执行：

```bash
cd ~/$your_ws/src
```

```bash
colcon build --packages-select common
```

```bash
colcon build --packages-select system_config
```

```bash
colcon build --packages-select controller
```

```bash
colcon build --packages-select mpc_controller
```

#### 1.2 运行

- 先启动 Gazebo 仿真环境

  ```bash
  source ~/$your_ws/install/setup.bash && ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
  ```

**提示**：Gazebo 启动后，记得点击窗口左下角的**橙色开始符号**（“▷”）。点击开始后导航相关节点、服务器才会启动，否则 RViz 终端中会报 tf 树断裂、服务器不存在等错误。

- 再启动 RViz

  ```bash
  source ~/$your_ws/install/setup.bash && ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=rmuc_2025 slam:=False use_sim_time:=true
  ```

  **提示**：要在 RViz 中 看到局部路径，请将局部路径的话题改为：

  ```
  /red_standard_robot1/FollowPath/mpc_trajectory
  ```

  要看到前瞻点等其他可视化信息，请在左侧添加以下话题（可直接用By topic添加）：

  ```
  /red_standard_robot1/FollowPath/target_point
  ```

  


