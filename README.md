# ICRA2026 Roboracer — TianRacer Simulation Code

**ICRA2026 Roboracer 比赛 TianRacer 仿真与反应式竞速代码**

本仓库为 **ICRA2026 Roboracer** 比赛代码，包含 TianRacer 车辆模型、3D 赛道 Gazebo 环境、碰撞复位、圈速/轨迹记录和反应式竞速控制器。

本项目基于 **ROS Noetic + Gazebo**，可直接启动单车 3D 赛道仿真和 ICRA 反应式 baseline。你可以替换控制代码实现自己的竞速策略。

---

## ✨ 功能特性 Features

* 🚗 **TianRacer 赛车 Gazebo 仿真环境**
* 🛣️ **ICRA2026 3D 赛道与地图**
* ⚙️ **反应式竞速 baseline 控制器**
* 🧪 **碰撞复位、圈速统计与轨迹分析**

---

## 🛠️ 环境配置 Environment Setup

### 1. 创建工作空间 (推荐：catkin\_ws)

```bash
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws/src
```

### 2. 克隆本仓库

```bash
git clone https://github.com/npu-ius-lab/Roboracer_China_2025.git
```

### 3. 编译工作空间

```bash
cd ..
catkin_make
source devel/setup.bash
```

---

## 🚀 仿真运行 Simulation Run

### **1. 启动 ICRA2026 Roboracer 3D 赛道仿真**

```bash
roslaunch tianracer_gazebo tianracer_track_3d.launch
```

该启动脚本默认会加载 3D 赛道、地图、车辆模型、碰撞复位/圈速记录节点，并启动 ICRA 反应式 baseline 控制器。

常用可选参数：

```bash
roslaunch tianracer_gazebo tianracer_track_3d.launch enable_rviz:=true
roslaunch tianracer_gazebo tianracer_track_3d.launch keyboard_control:=true
roslaunch tianracer_gazebo tianracer_track_3d.launch enable_reactive_controller:=false
```

---

## 🔧 自定义算法开发 Customize Your Racing Algorithm

你可以修改/替换：

```
tianracer_navigation/script/ICRA_test.py
tianracer_navigation/param/icra_test_params.yaml
```

`ICRA_test.py` 为当前 3D 赛道 baseline 控制器，参数集中在 `icra_test_params.yaml`。你可以在里面调整激光雷达处理、避障、速度和转向策略。

如需关闭默认控制器并运行自己的节点：

```bash
roslaunch tianracer_gazebo tianracer_track_3d.launch enable_reactive_controller:=false
rosrun tianracer_navigation your_controller.py
```

---

## 🏁 竞速性能对比 Racing Comparison

默认启动会记录圈速、碰撞次数和每圈轨迹。完成一圈后，轨迹 CSV 和分析图会输出到：

```bash
/tmp/tianracer_trajectories
```

--

## 📷 仿真环境展示

![TianRacer Simulation Environment](env.png)

---

## 📂 项目结构 Project Structure

```
Roboracer_China_2025/
├── gazebo_track_3d/         # ICRA2026 3D 赛道、地图和 Gazebo 模型
├── tianracer_gazebo/        # 仿真世界、模型、场景
├── tianracer_navigation/    # 控制/导航算法
│   ├── launch/icra_controller.launch
│   ├── param/icra_test_params.yaml
│   └── script/ICRA_test.py      # ICRA baseline
├── tianracer_description/   # URDF 车辆模型
└── README.md
```

## 调试Debug
由于反应式算法需要大量逻辑判断，人为定义规则处理大量corner case。通过发布车辆前进方向，并利用Rviz进行可视化可以辅助调试。
![TianRacer debug demo](debug.png)

## 🤝 致谢 Acknowledgment

本项目由 [**西北工业大学·智能无人系统实验室（NPU-IUS-Lab）FSD-TianRacer 战队**](https://github.com/npu-ius-lab) 开发，用于推动Roboracer无人车竞速的学习与创新。
特别感谢 [**天之博特（Tianbot）**](https://github.com/tianbot) 的大力支持！

