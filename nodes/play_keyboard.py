# Copyright (c) 2022-2026, The Isaac Lab Project Developers (https://github.com/isaac-sim/IsaacLab/blob/main/CONTRIBUTORS.md).
# All rights reserved.
#
# SPDX-License-Identifier: BSD-3-Clause

"""Script to play a checkpoint if an RL agent from RSL-RL with Keyboard Control."""

"""Launch Isaac Sim Simulator first."""

import argparse
import sys

from isaaclab.app import AppLauncher

# local imports
import cli_args  # isort: skip

# add argparse arguments
parser = argparse.ArgumentParser(description="Train an RL agent with RSL-RL.")
parser.add_argument("--video", action="store_true", default=False, help="Record videos during training.")
parser.add_argument("--video_length", type=int, default=200, help="Length of the recorded video (in steps).")
parser.add_argument(
    "--disable_fabric", action="store_true", default=False, help="Disable fabric and use USD I/O operations."
)
parser.add_argument("--num_envs", type=int, default=None, help="Number of environments to simulate.")
parser.add_argument("--task", type=str, default=None, help="Name of the task.")
parser.add_argument(
    "--agent", type=str, default="rsl_rl_cfg_entry_point", help="Name of the RL agent configuration entry point."
)
parser.add_argument("--seed", type=int, default=None, help="Seed used for the environment")
parser.add_argument(
    "--use_pretrained_checkpoint",
    action="store_true",
    help="Use the pre-trained checkpoint from Nucleus.",
)
parser.add_argument("--real-time", action="store_true", default=False, help="Run in real-time, if possible.")
# append RSL-RL cli arguments
cli_args.add_rsl_rl_args(parser)
# append AppLauncher cli args
AppLauncher.add_app_launcher_args(parser)
# parse the arguments
args_cli, hydra_args = parser.parse_known_args()
# always enable cameras to record video
if args_cli.video:
    args_cli.enable_cameras = True

# clear out sys.argv for Hydra
sys.argv = [sys.argv[0]] + hydra_args

# launch omniverse app
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

"""Rest everything follows."""

import os
import time
import numpy as np

# Import custom env config AFTER simulation app starts
from my_warehouse_env import MyWarehouseEnvCfg

import gymnasium as gym
import torch
from rsl_rl.runners import DistillationRunner, OnPolicyRunner

from isaaclab.envs import (
    DirectMARLEnv,
    DirectMARLEnvCfg,
    DirectRLEnvCfg,
    ManagerBasedRLEnvCfg,
    multi_agent_to_single_agent,
)
from isaaclab.utils.assets import retrieve_file_path
from isaaclab.utils.dict import print_dict

from isaaclab_rl.rsl_rl import RslRlBaseRunnerCfg, RslRlVecEnvWrapper, export_policy_as_jit, export_policy_as_onnx
from isaaclab_rl.utils.pretrained_checkpoint import get_published_pretrained_checkpoint

import isaaclab_tasks  # noqa: F401
from isaaclab_tasks.utils import get_checkpoint_path
from isaaclab_tasks.utils.hydra import hydra_task_config

from isaaclab.devices import Se2Keyboard, Se2KeyboardCfg
from isaaclab.sensors import RayCasterCfg, patterns

class WasdKeyboard(Se2Keyboard):
    def _create_key_bindings(self):
        """Creates default key binding."""
        self._INPUT_KEY_MAPPING = {
            # forward command
            "W": np.asarray([1.0, 0.0, 0.0]) * self.v_x_sensitivity,
            # back command
            "S": np.asarray([-1.0, 0.0, 0.0]) * self.v_x_sensitivity,
            # left command
            "A": np.asarray([0.0, 1.0, 0.0]) * self.v_y_sensitivity,
            # right command
            "D": np.asarray([0.0, -1.0, 0.0]) * self.v_y_sensitivity,
            # yaw command (positive)
            "Q": np.asarray([0.0, 0.0, 1.0]) * self.omega_z_sensitivity,
            # yaw command (negative)
            "E": np.asarray([0.0, 0.0, -1.0]) * self.omega_z_sensitivity,
            # stop
            "K": np.asarray([0.0, 0.0, 0.0]),
        }

@hydra_task_config(args_cli.task, args_cli.agent)
def main(env_cfg: ManagerBasedRLEnvCfg | DirectRLEnvCfg | DirectMARLEnvCfg, agent_cfg: RslRlBaseRunnerCfg):
    """Play with RSL-RL agent."""
    # grab task name for checkpoint path
    task_name = args_cli.task.split(":")[-1]
    train_task_name = task_name.replace("-Play", "")

    # load the default config for the task
    # env_cfg = parse_env_cfg(args_cli.task, use_gpu=not args_cli.cpu, num_envs=args_cli.num_envs, use_fabric=not args_cli.disable_fabric)
    
    # Use our custom environment configuration
    env_cfg = MyWarehouseEnvCfg()
    env_cfg.scene.num_envs = args_cli.num_envs if args_cli.num_envs is not None else 1
    env_cfg.sim.device = args_cli.device if args_cli.device is not None else "cuda:0"
    
    # Note: We don't need to manually add LiDAR or disable heading here anymore
    # because it's all done in MyWarehouseEnvCfg class!

    # specify directory for logging experiments
    log_root_path = os.path.join("logs", "rsl_rl", agent_cfg.experiment_name)
    log_root_path = os.path.abspath(log_root_path)
    print(f"[INFO] Loading experiment from directory: {log_root_path}")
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

    # set the log directory for the environment (works for all environment types)
    env_cfg.log_dir = log_dir

    # create isaac environment
    try:
        env = gym.make(args_cli.task, cfg=env_cfg, render_mode="rgb_array" if args_cli.video else None)
    except Exception as e:
        print(f"\n[ERROR] Environment creation failed: {e}")
        print("-" * 50)
        print("[DEBUG] Inspecting Stage Structure to find correct mesh path...")
        from pxr import Usd
        stage = simulation_app.context.get_stage()
        if stage:
            ground_prim = stage.GetPrimAtPath("/World/ground")
            if ground_prim.IsValid():
                print(f"[DEBUG] Found /World/ground: {ground_prim}")
                print("[DEBUG] Hierarchy under /World/ground:")
                
                def print_hierarchy(prim, depth=0):
                    if depth > 3: return
                    indent = "  " * (depth + 1)
                    print(f"{indent}- {prim.GetName()} (Type: {prim.GetTypeName()}) Path: {prim.GetPath()}")
                    for child in prim.GetChildren():
                        print_hierarchy(child, depth + 1)

                print_hierarchy(ground_prim)
            else:
                print("[DEBUG] /World/ground is NOT valid! The USD might not have loaded.")
                # Print all root prims to see what's there
                print("[DEBUG] Root Prims:")
                for prim in stage.GetPseudoRoot().GetChildren():
                    print(f"  - {prim.GetPath()}")
        print("-" * 50)
        raise e
    if isinstance(env.unwrapped, DirectMARLEnv):
        env = multi_agent_to_single_agent(env)

    # wrap for video recording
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

    # wrap around environment for rsl-rl
    env = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)

    print(f"[INFO]: Loading model checkpoint from: {resume_path}")
    # load previously trained model
    if agent_cfg.class_name == "OnPolicyRunner":
        runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    elif agent_cfg.class_name == "DistillationRunner":
        runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
    else:
        raise ValueError(f"Unsupported runner class: {agent_cfg.class_name}")
    runner.load(resume_path)

    # obtain the trained policy for inference
    policy = runner.get_inference_policy(device=env.unwrapped.device)

    # extract the neural network module
    # we do this in a try-except to maintain backwards compatibility.
    try:
        # version 2.3 onwards
        policy_nn = runner.alg.policy
    except AttributeError:
        # version 2.2 and below
        policy_nn = runner.alg.actor_critic

    # extract the normalizer
    if hasattr(policy_nn, "actor_obs_normalizer"):
        normalizer = policy_nn.actor_obs_normalizer
    elif hasattr(policy_nn, "student_obs_normalizer"):
        normalizer = policy_nn.student_obs_normalizer
    else:
        normalizer = None

    # export policy to onnx/jit
    export_model_dir = os.path.join(os.path.dirname(resume_path), "exported")
    export_policy_as_jit(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.pt")
    export_policy_as_onnx(policy_nn, normalizer=normalizer, path=export_model_dir, filename="policy.onnx")

    dt = env.unwrapped.step_dt

    # --- KEYBOARD MODIFICATION START ---
    # Initialize keyboard
    keyboard = WasdKeyboard(Se2KeyboardCfg(v_x_sensitivity=1.0, v_y_sensitivity=0.8, omega_z_sensitivity=1.0, sim_device=env.unwrapped.device))
    print(keyboard)
    # --- KEYBOARD MODIFICATION END ---

    # reset environment
    obs = env.get_observations()
    
    # --- DEBUG: PRINT STAGE STRUCTURE ---
    from pxr import Usd
    stage = simulation_app.context.get_stage()
    ground_prim = stage.GetPrimAtPath("/World/ground")
    if ground_prim.IsValid():
        print(f"[DEBUG] Found /World/ground: {ground_prim}")
        print("[DEBUG] Children of /World/ground:")
        for child in ground_prim.GetChildren():
            print(f"  - {child.GetPath()} (Type: {child.GetTypeName()})")
    else:
        print("[DEBUG] /World/ground is NOT valid!")
    # ------------------------------------

    timestep = 0
    # simulate environment
    while simulation_app.is_running():
        start_time = time.time()
        
        # --- KEYBOARD MODIFICATION START ---
        # Get keyboard command
        vel_cmd = keyboard.advance()
        # Inject into environment
        # We need to access the command manager. 
        # The env is wrapped, so we might need to unwrap or access internal properties.
        # RslRlVecEnvWrapper -> env -> ManagerBasedRLEnv -> command_manager
        if hasattr(env.unwrapped, "command_manager"):
             vel_cmd_term = env.unwrapped.command_manager.get_term("base_velocity")
             if vel_cmd_term is not None:
                 # Broadcast command to all environments
                 vel_cmd_term.vel_command_b[:] = vel_cmd
        # --- KEYBOARD MODIFICATION END ---

        # run everything in inference mode
        with torch.inference_mode():
            # agent stepping
            actions = policy(obs)
            # env stepping
            obs, _, dones, _ = env.step(actions)
            # reset recurrent states for episodes that have terminated
            policy_nn.reset(dones)
        if args_cli.video:
            timestep += 1
            # Exit the play loop after recording one video
            if timestep == args_cli.video_length:
                break

        # time delay for real-time evaluation
        sleep_time = dt - (time.time() - start_time)
        if args_cli.real_time and sleep_time > 0:
            time.sleep(sleep_time)

    # close the simulator
    env.close()


if __name__ == "__main__":
    # run the main function
    main()
    # close sim app
    simulation_app.close()
