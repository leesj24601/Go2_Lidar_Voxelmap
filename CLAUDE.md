# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 프로젝트 개요

Unitree Go2 쿼드러펫 로봇의 SLAM 및 locomotion 시뮬레이션 프로젝트. Isaac Sim + Isaac Lab 기반으로 RSL-RL을 사용한 강화학습 정책 실행 및 4D LiDAR 시뮬레이션을 지원합니다.

## 실행 명령어

### 키보드 제어 모드 실행 (커스텀 warehouse 환경)
```bash
cd /home/cvr/Desktop/sj/IsaacLab
./isaaclab.sh -p /home/cvr/omni-mcp/go2_slam/nodes/play_keyboard.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 \
    --num_envs 1 \
    --checkpoint /home/cvr/omni-mcp/go2_slam/.pretrained_checkpoints/rsl_rl/Isaac-Velocity-Rough-Unitree-Go2-v0/checkpoint.pt
```

### 기본 키보드 제어 (표준 환경)
```bash
./isaaclab.sh -p /home/cvr/omni-mcp/go2_slam/nodes/play_keyboard_simple.py \
    --task Isaac-Velocity-Rough-Unitree-Go2-v0 \
    --num_envs 1 \
    --checkpoint <checkpoint_path>
```

### 4D LiDAR 테스트
```bash
# 터미널 1: Isaac Sim
./isaaclab.sh -p /home/cvr/omni-mcp/go2_slam/nodes/test_4d_lidar.py

# 터미널 2: Voxel Mapper (ROS 2)
source /opt/ros/humble/setup.bash
/usr/bin/python3 /home/cvr/omni-mcp/go2_slam/nodes/voxel_mapper.py

# 터미널 3: RViz
rviz2 -d /home/cvr/omni-mcp/go2_slam/nodes/voxel_viz.rviz
```

## 아키텍처

### 핵심 컴포넌트

- **play_keyboard.py**: 커스텀 warehouse 환경에서 WASD 키보드 제어 + RSL-RL 정책 실행. `MyWarehouseEnvCfg` 사용
- **play_keyboard_simple.py**: 표준 Isaac Lab 환경에서 키보드 제어
- **my_warehouse_env.py**: `UnitreeGo2RoughEnvCfg` 상속. 커스텀 USD terrain, 16채널 LiDAR, heading command 비활성화 설정
- **test_4d_lidar.py**: 360°×90° FOV 4D LiDAR + ROS 2 PointCloud2 퍼블리셔
- **voxel_mapper.py**: PointCloud2 → Voxel MarkerArray 변환 ROS 2 노드

### 키보드 매핑 (WasdKeyboard)
- W/S: 전진/후진 (v_x)
- A/D: 좌/우 이동 (v_y)
- Q/E: 좌/우 회전 (omega_z)
- K: 정지

### 설정 구조

`MyWarehouseEnvCfg`는 다음을 자동 설정:
- TerrainImporter로 커스텀 USD 로드 (`/World/ground`)
- RayCasterCfg로 16채널 LiDAR 추가 (prim_path: `{ENV_REGEX_NS}/Robot/base`)
- heading_command 비활성화 (직접 angular velocity 제어)
- terrain curriculum 비활성화 (정적 USD 사용)
- episode timeout 비활성화 (1.0e9초)

## 중요 경로

- **Pretrained checkpoint**: `.pretrained_checkpoints/rsl_rl/Isaac-Velocity-Rough-Unitree-Go2-v0/checkpoint.pt`
- **커스텀 terrain USD**: `assets/my_simple_warehouse.usd`
- **Robot URDF**: `assets/unitree_ros/robots/go2_description/urdf/go2_description.urdf`
- **Hydra 출력**: `outputs/` (날짜별 config 저장)

## 의존성

- Isaac Sim 5.1 + Isaac Lab
- ROS 2 Humble
- RSL-RL (강화학습)
- Hydra (설정 관리)
- Python 3.10+ (ROS) / 3.11 (Isaac Lab conda env)

## ROS 2 토픽

- `/lidar_4d/points`: PointCloud2 (시뮬레이션 LiDAR)
- `/voxel_map`: MarkerArray (Voxel 시각화)
- `/utlidar/cloud`: 실물 Go2 LiDAR 토픽
