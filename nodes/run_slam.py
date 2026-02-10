#!/usr/bin/env python3
"""
Go2 SLAM System: Keyboard Control + 4D LiDAR + Voxel Mapping
Combines play_keyboard.py and test_4d_lidar.py
"""

import argparse
import sys
import os

from isaaclab.app import AppLauncher

# local imports
import cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Go2 with keyboard control and 4D LiDAR for SLAM")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument("--video_length", type=int, default=200, help="Length of the recorded video (in steps).")
parser.add_argument("--disable_fabric", action="store_true", default=False, help="Disable fabric and use USD I/O operations.")
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument("--agent", type=str, default="rsl_rl_cfg_entry_point", help="Name of the RL agent configuration entry point.")
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument("--use_pretrained_checkpoint", action="store_true", help="Use the pre-trained checkpoint from Nucleus.")
parser.add_argument("--real-time", action="store_true", default=False, help="Run in real-time, if possible.")

# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
# parse the arguments
args_cli, hydra_args = parser.parse_known_args()

# Enable ROS 2 Bridge extension
if args_cli.kit_args is None:
    args_cli.kit_args = ""
args_cli.kit_args += " --enable isaacsim.ros2.bridge"

# always enable cameras if video recording
if args_cli.video:
    args_cli.enable_cameras = True

# clear out sys.argv for Hydra
sys.argv = [sys.argv[0]] + hydra_args

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import time
import subprocess
import numpy as np
import gymnasium as gym
import torch
from rsl_rl.runners import DistillationRunner, OnPolicyRunner

from isaaclab.envs import DirectMARLEnv, DirectMARLEnvCfg, DirectRLEnvCfg, ManagerBasedRLEnvCfg, multi_agent_to_single_agent
from isaaclab.utils.assets import retrieve_file_path
from isaaclab.utils.dict import print_dict
from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg, RslRlVecEnvWrapper, export_policy_as_jit, export_policy_as_onnx
from isaaclab_rl.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

from isaaclab.devices import Se2Keyboard, Se2KeyboardCfg

# Import warehouse environment
sys.path.append(os.path.dirname(os.path.abspath(__file__)))
from my_warehouse_env import MyWarehouseEnvCfg

# Import OmniGraph for ROS 2 bridge
import omni.graph.core as og
import omni.kit.commands
from pxr import Gf, Sdf


class WasdKeyboard(Se2Keyboard):
    """WASD keyboard controller"""
    def _create_key_bindings(self):
        """Creates default key binding."""
        self._INPUT_KEY_MAPPING = {
            "W": np.asarray([1.0, 0.0, 0.0]) * self.v_x_sensitivity,
            "S": np.asarray([-1.0, 0.0, 0.0]) * self.v_x_sensitivity,
            "A": np.asarray([0.0, 1.0, 0.0]) * self.v_y_sensitivity,
            "D": np.asarray([0.0, -1.0, 0.0]) * self.v_y_sensitivity,
            "Q": np.asarray([0.0, 0.0, 1.0]) * self.omega_z_sensitivity,
            "E": np.asarray([0.0, 0.0, -1.0]) * self.omega_z_sensitivity,
            "K": np.asarray([0.0, 0.0, 0.0]),
        }


def setup_4d_lidar_and_ros2(robot_base_path):
    """
    Setup 4D LiDAR and ROS 2 bridge for PointCloud2
    Based on working solution from test_4d_lidar.py
    
    Args:
        robot_base_path: Path to robot base (e.g., /World/envs/env_0/Robot/base)
    """
    print(f"[INFO] Setting up 4D LiDAR at: {robot_base_path}")
    
    # Import required modules
    try:
        from isaacsim.core.utils.prims import create_prim
    except ImportError:
        from omni.isaac.core.utils.prims import create_prim
    
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    
    lidar_path = robot_base_path + "/Lidar_4D"
    graph_path = "/World/ROS2_Graph"
    
    # 1. Create 4D LiDAR
    print("[INFO] Creating 4D LiDAR sensor...")
    
    # Delete existing LiDAR if present
    if stage.GetPrimAtPath(lidar_path).IsValid():
        omni.kit.commands.execute("DeletePrims", paths=[lidar_path])
    
    try:
        lidar_prim = create_prim(
            lidar_path,
            "Lidar",
            position=Gf.Vec3d(0.3, 0, 0.3),  # On Go2's head
        )
        
        # 4D LiDAR Configuration (Unitree L1 spec) - High density, no visualization lines
        lidar_prim.CreateAttribute("horizontalFov", Sdf.ValueTypeNames.Float).Set(360.0)
        lidar_prim.CreateAttribute("verticalFov", Sdf.ValueTypeNames.Float).Set(90.0)
        lidar_prim.CreateAttribute("horizontalResolution", Sdf.ValueTypeNames.Float).Set(0.4)  # High density
        lidar_prim.CreateAttribute("verticalResolution", Sdf.ValueTypeNames.Float).Set(0.4)     # High density
        lidar_prim.CreateAttribute("rotationRate", Sdf.ValueTypeNames.Float).Set(0.0)
        lidar_prim.CreateAttribute("drawLines", Sdf.ValueTypeNames.Bool).Set(False)  # No beam lines for performance
        lidar_prim.CreateAttribute("highLod", Sdf.ValueTypeNames.Bool).Set(True)
        
        print("[INFO] 4D LiDAR created: 360° × 90° FOV, 0.4° resolution, PointCloud2 mode")
        
    except Exception as e:
        print(f"[ERROR] Failed to create LiDAR: {e}")
        return
    
    # 2. Setup ROS 2 OmniGraph
    print("[INFO] Setting up ROS 2 bridge for PointCloud2...")
    
    keys = og.Controller.Keys
    
    try:
        # Delete existing graph
        try:
            og.Controller.delete_node(graph_path)
        except:
            pass
        
        # Create OmniGraph (WORKING solution from test_4d_lidar.py)
        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("IsaacReadLidarPointCloud", "isaacsim.sensors.physx.IsaacReadLidarPointCloud"),
                    ("PublishPointCloud", "isaacsim.ros2.bridge.ROS2PublishPointCloud"),
                    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "IsaacReadLidarPointCloud.inputs:execIn"),
                    ("IsaacReadLidarPointCloud.outputs:execOut", "PublishPointCloud.inputs:execIn"),
                    ("Context.outputs:context", "PublishPointCloud.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishPointCloud.inputs:timeStamp"),
                    
                    # CRITICAL: Correct connection (debugged and verified)
                    ("IsaacReadLidarPointCloud.outputs:data", "PublishPointCloud.inputs:data"),
                    
                    # TF Tree Connection
                    ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
                    ("Context.outputs:context", "PublishTF.inputs:context"),
                    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
                ],
                keys.SET_VALUES: [
                    ("Context.inputs:domain_id", int(os.environ.get("ROS_DOMAIN_ID", 0))),
                    ("PublishPointCloud.inputs:topicName", "/lidar_4d/points"),
                    ("PublishPointCloud.inputs:frameId", "Lidar_4D"),
                    ("IsaacReadLidarPointCloud.inputs:lidarPrim", lidar_path),
                    
                    # TF Publishing Configuration
                    ("PublishTF.inputs:targetPrims", [robot_base_path, lidar_path]),
                    ("PublishTF.inputs:topicName", "/tf"),
                ]
            }
        )
        
        print("[INFO] ROS 2 Graph created successfully!")
        print("[INFO] Publishing: /lidar_4d/points (PointCloud2)")
        print(f"[INFO] Publishing TF: odom -> {robot_base_path.split('/')[-1]}")
        
    except Exception as e:
        print(f"[ERROR] Graph setup failed: {e}")
        import traceback
        traceback.print_exc()
        return
    
    # 3. Launch static TF publisher (External publishers removed - All TFs handled internally by Isaac Sim)
    print("[INFO] All TFs (World->base->Lidar) are published by Isaac Sim with Simulation Time.")
    
    print("=" * 80)
    print("[INFO] 4D LiDAR + ROS 2 Setup Complete!")
    print("[INFO] ")
    print("[INFO] Next steps:")
    print("[INFO] 1. Terminal 2: Run voxel_mapper.py")
    print("[INFO]    source /opt/ros/humble/setup.bash")
    print("[INFO]    /usr/bin/python3 /home/cvr/omni-mcp/go2_slam/nodes/voxel_mapper.py")
    print("[INFO] ")
    print("[INFO] 2. Terminal 3: Run RViz")
    print("[INFO]    rviz2 -d /home/cvr/omni-mcp/go2_slam/nodes/voxel_viz.rviz")
    print("=" * 80)


@hydra_task_config(args_cli.task, args_cli.agent)
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlBaseRunnerCfg):
    """Main function: Go2 + Keyboard + 4D LiDAR + Warehouse"""
    
    # Task name for checkpoint
    task_name = args_cli.task.split(":")[-1]
    train_task_name = task_name.replace("-Play", "")
    
    # Use custom warehouse environment configuration
    env_cfg = MyWarehouseEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else 1
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else "cuda:0"
    
    print("[INFO] Using custom warehouse environment!")
    print(f"[INFO] Warehouse USD: {env_cfg.scene.terrain.usd_path}")
    
    # Logging directory
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
    
    # Get checkpoint path
    if args_cli.use_pretrained_checkpoint:
        resume_path = get_published_pretrained_checkpoint("rsl_rl", train_task_name)
        if not resume_path:
            print("[INFO] Unfortunately a pre-trained checkpoint is currently unavailable for this task.")
            return
    elif args_cli.checkpoint:
        resume_path = retrieve_file_path(args_cli.checkpoint)
    else:
        resume_path = get_checkpoint_path(log_root_path, agent_cfg.load_run, agent_cfg.load_checkpoint)
    
    log_dir = os.path.dirname(resume_path)
    env_cfg.log_dir = log_dir
    
    # Create environment
    env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)
    
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)
    
    # Video recording wrapper
    if args_cli.video:
        video_kwargs = {
            "video_folder": os.path.join(log_dir, "videos", "play"),
            "step_trigger": lambda step: step == 0,
            "video_length": args_cli.video_length,
            "disable_logger": True,
        }
        print("[INFO] Recording videos during training.")
        print_dict(video_kwargs, nesting=4)
        env = gym.wrappers.RecordVideo(env, **video_kwargs)
    
    # Wrap for RSL-RL
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
    
    # Load trained model
    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    runner.load(resume_path)
    
    # Get policy
    policy = runner.get_inference_policy(device=env.unwrapped.device)
    
    # Extract neural network
    try:
        policy_nn = runner.alg.policy
    except AttributeError:
        policy_nn = runner.alg.actor_critic
    
    # Extract normalizer
    if hasattr(policy_nn, "actor_obs_normalizer"):
        normalizer = policy_nn.actor_obs_normalizer
    elif hasattr(policy_nn, "student_obs_normalizer"):
        normalizer = policy_nn.student_obs_normalizer
    else:
        normalizer = None
    
    # Export policy
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.pt")
    export_policy_as_onnx(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.onnx")
    
    dt = env.unwrapped.step_dt
    
    # Initialize keyboard
    keyboard = WasdKeyboard(Se2KeyboardCfg(
        v_x_sensitivity=1.0,
        v_y_sensitivity=0.8,
        omega_z_sensitivity=1.0,
        sim_device=env.unwrapped.device
    ))
    print("[INFO] Keyboard Control Active: Use WASD to move, Q/E to rotate.")
    print(keyboard)
    
    # Setup 4D LiDAR + ROS 2
    # Get robot base path
    robot_base_path = "/World/envs/env_0/Robot/base"
    setup_4d_lidar_and_ros2(robot_base_path)
    
    # Reset environment
    obs = env.get_observations()
    
    timestep = 0
    
    # Main simulation loop
    while simulation_app.is_running():
        start_time = time.time()
        
        # Get keyboard command
        vel_cmd = keyboard.advance()
        
        # Inject into environment
        if hasattr(env.unwrapped, "command_manager"):
            vel_cmd_term = env.unwrapped.command_manager.get_term("base_velocity")
            if vel_cmd_term is not None:
                vel_cmd_term.vel_command_b[:] = vel_cmd
        
        # Run inference
        with torch.inference_mode():
            actions = policy(obs)
            obs, _, dones, _ = env.step(actions)
            policy_nn.reset(dones)
        
        if args_cli.video:
            timestep += 1
            if timestep == args_cli.video_length:
                break
        
        # Real-time delay
        sleep_time = dt - (time.time() - start_time)
        if args_cli.real_time and sleep_time > 0:
            time.sleep(sleep_time)
    
    # Cleanup
    env.close()


if __name__ == "__main__":
    main()
    simulation_app.close()
