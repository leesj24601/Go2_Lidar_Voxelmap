<div align="center">
  <h1>Go2 LiDAR VoxelMap Framework</h1>
  <img src="https://img.shields.io/badge/ROS2-Humble-blue?style=flat&logo=ros&logoColor=white" alt="ROS 2 Humble">
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?style=flat&logo=ubuntu&logoColor=white" alt="Ubuntu 22.04">
  <img src="https://img.shields.io/badge/Isaac_Sim-5.1.0-76B900?style=flat&logo=nvidia&logoColor=white" alt="Isaac Sim 5.1.0">
  <img src="https://img.shields.io/badge/Isaac_Lab-v2.3.0-blue?style=flat&logo=nvidia&logoColor=white" alt="Isaac Lab">
  <img src="https://img.shields.io/badge/Python-3.10%20%7C%203.11-3776AB?style=flat&logo=python&logoColor=white" alt="Python Version">
  <img src="https://img.shields.io/badge/License-Apache_2.0-blue.svg?style=flat" alt="License">
  <p>ROS 2 & Isaac Sim based 4D LiDAR and Voxel Mapping framework for Unitree Go2.</p>
</div>

---

## 🎯 Overview
The **Go2 LiDAR VoxelMap Framework** is a simulation framework developed for the Unitree Go2 quadruped robot, focusing on integrating reinforcement learning (RSL-RL) and 4D LiDAR perception. Running entirely within NVIDIA Isaac Sim and Isaac Lab, it facilitates seamless interaction between locomotion policies and higher-level ROS 2 spatial intelligence systems. It features a custom warehouse environment and a Voxel Mapping module that processes simulated PointCloud2 data into Voxel representation over the ROS 2 framework.

---

## 📑 Table of Contents
- [🎯 Overview](#-overview)
- [🗺️ Project Roadmap](#️-project-roadmap)
- [🛠️ Prerequisites](#️-prerequisites)
- [⚙️ Installation & Setup](#️-installation--setup)
- [📂 Project Structure](#-project-structure)
- [🏗️ Modules](#️-modules)
  - [0. Environment Setup](#0-environment-setup-custom-warehouse-environment)
  - [1. Basic Robot Simulation](#1-basic-robot-simulation-manual-control)
  - [2. 4D LiDAR & Voxel Mapping](#2-4d-lidar--voxel-mapping)
- [🤝 Acknowledgements](#-acknowledgements)
- [📄 License](#-license)

---

## 🗺️ Project Roadmap
- [x] **Phase 1: Robot Locomotion via RL Policies**
  - [x] Integration of Unitree Go2 and Isaac Lab.
  - [x] Keyboard control interface applying base velocity commands down to RSL-RL policies.
- [x] **Phase 2: Sensor Simulation**
  - [x] High-fidelity 4D LiDAR (360°×90° FOV) implementation.
  - [x] ROS 2 integration for standard PointCloud2 publishing.
- [x] **Phase 3: Voxel Mapping Integration**
  - [x] ROS 2 node translating Raw PointCloud2 into Voxel array formats.
  - [x] Real-time visualization via RViz using MarkerArrays.
- [ ] **Phase 4: Sim2Real Deployment**
  - [ ] Validating Voxel map algorithms using physical Go2 `/utlidar/cloud` topic.

---

## 🛠️ Prerequisites
Before getting started, ensure your system meets the following requirements:

- **OS**: Ubuntu 22.04 LTS
- **ROS 2**: [Humble Hawksbill](https://docs.ros.org/en/humble/Installation.html)
- **Simulator**: [NVIDIA Isaac Sim 5.1.0](https://developer.nvidia.com/isaac-sim)
- **Framework**: [NVIDIA Isaac Lab](https://isaac-sim.github.io/IsaacLab/)
- **Python**: 3.10 or 3.11
- **Conda Environment**: Recommended (Activate your specific Isaac Sim conda environment, e.g., `isaaclab`)

---

## ⚙️ Installation & Setup
1. **Clone the repository**:
   ```bash
   git clone https://github.com/leesj24601/go2_lidar_voxelmap.git
   cd go2_lidar_voxelmap
   ```
2. **Environment Sourcing**:
   Make sure to source ROS 2 and your workspace in every new terminal:
   ```bash
   source /opt/ros/humble/setup.bash
   # Activate your own Isaac Sim conda environment
   conda activate <your_env_name>
   ```

---

## 📂 Project Structure
```text
go2_lidar_voxelmap/
├── assets/                  # URDF models and custom USD environments
├── docs/                    # Related documentation and Markdown references
├── nodes/                   # Core Python nodes for Simulation, Mapping, and Visualizations
├── .pretrained_checkpoints/ # Pre-trained RL policies (e.g. RSL-RL models)
├── scripts/                 # Shell scripts to assist running modules
```

---

## 🏗️ Modules

### 0. Environment Setup (Custom Warehouse Environment)
The `nodes/my_warehouse_env.py` specifies a customized simulation environment derived from `UnitreeGo2RoughEnvCfg`. 

Notable configurations:
- Replaces procedural rough terrain with a statically loaded USD file (e.g., `assets/go2_slam_warehouse.usd`).
- Adds a synthesized 16-channel LiDAR using `RayCasterCfg` at the `{ENV_REGEX_NS}/Robot/base` prim path.
- Disables explicit heading command penalties so the user can easily control angular velocities directly.
- Uses infinite timeout settings suitable for SLAM exploration.

---

### 1. Basic Robot Simulation (Manual Control)
Explore the custom warehouse environment by driving the Go2 robot manually. The movement translates keyboard inputs into velocity commands executed by the RSL-RL pre-trained policies.

#### 💻 Quick Start
To run the basic simulation and control the robot with your keyboard:

```bash
cd <PATH_TO_ISAACLAB> # e.g., /home/cvr/Desktop/sj/IsaacLab
./isaaclab.sh -p /home/cvr/omni-mcp/go2_slam/nodes/play_keyboard.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 \
    --num_envs 1 \
    --checkpoint /home/cvr/omni-mcp/go2_slam/.pretrained_checkpoints/rsl_rl/Isaac-Velocity-Rough-Unitree-Go2-v0/checkpoint.pt
```

> **Controls**: Use `W`, `A`, `S`, `D` to move and `Q`, `E` to rotate the robot. Press `K` to stop.

---

### 2. 4D LiDAR & Voxel Mapping
To evaluate the 4D LiDAR integration combined with our custom ROS 2 Voxel mapping pipeline, please launch three separate terminals.

#### 🎥 Demonstration Video
<div align="center">
  <a href="https://youtu.be/os_lVsd_DJY">
    <img src="https://img.youtube.com/vi/os_lVsd_DJY/0.jpg" alt="4D LiDAR & Voxel Mapping Demonstration" width="600">
  </a>
  <p><i>Click the image to watch the Voxel mapping in action.</i></p>
</div>

#### 💻 Quick Start

**Terminal A**: Launch Isaac Lab with LiDAR Simulation
```bash
cd /home/cvr/Desktop/sj/IsaacLab
conda activate lab
./isaaclab.sh -p /home/cvr/omni-mcp/go2_slam/nodes/run_slam.py --task Isaac-Velocity-Rough-Unitree-Go2-v0 --num_envs 1 --use_pretrained_checkpoint
```
> Publishes simulated LiDAR points to the `/lidar_4d/points` ROS 2 topic.

**Terminal B**: Launch the Voxel Mapper
```bash
python3 /home/cvr/omni-mcp/go2_slam/nodes/voxel_mapper.py
```
> Subscribes to `/lidar_4d/points`, translates them using a custom point cloud process, and publishes the voxel representation to `/voxel_map` as a MarkerArray.

**Terminal C**: RViz Visualization
```bash
rviz2 -d /home/cvr/omni-mcp/go2_slam/nodes/voxel_viz.rviz
```
> This visualizes the real-time voxel map created by the robot.

---

## 🤝 Acknowledgements
This project integrates functionalities from:
- [Unitree Robotics](https://www.unitree.com/) for the Go2 robot and reinforcement learning setups.
- [NVIDIA Isaac Sim](https://developer.nvidia.com/isaac-sim) / [NVIDIA Isaac Lab](https://isaac-sim.github.io/IsaacLab/) for the simulation platform.
- [RSL-RL](https://github.com/leggedrobotics/rsl_rl) for the fast and simple deep reinforcement learning algorithm.

## 📄 License
This project is licensed under the [Apache License 2.0](LICENSE). 
You may use, modify, and distribute this software under the terms of the Apache 2.0 license.
