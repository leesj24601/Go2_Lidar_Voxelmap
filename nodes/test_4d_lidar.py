
import argparse
import sys
import os

from isaaclab.app import AppLauncher

# parse the arguments
parser = argparse.ArgumentParser(description="Test 4D LiDAR (Unitree L1 Style) Standalone.")
AppLauncher.add_app_launcher_args(parser)
args_cli, _ = parser.parse_known_args()

# Enable extensions
if args_cli.kit_args is None:
    args_cli.kit_args = ""
args_cli.kit_args += " --enable isaacsim.ros2.bridge --enable omni.isaac.sensor --enable omni.isaac.core_nodes --enable omni.isaac.core"

# launch
app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app

import omni.graph.core as og
import omni.kit.commands
from pxr import Gf, Sdf, UsdGeom
from omni.isaac.core.utils.prims import create_prim
from omni.isaac.core import World

def main():
    print("[INFO] Starting 4D LiDAR Test...")
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    
    # 1. Spawn 4D LiDAR (Floating in air)
    # Unitree L1 Specs (approx): 360 H x 90 V, Omni-directional
    lidar_path = "/World/Lidar_4D"
    
    print(f"[INFO] Creating '4D' LiDAR at {lidar_path}...")
    lidar_prim = create_prim(
        lidar_path,
        "Lidar",
        position=Gf.Vec3d(0, 0, 1.0), # 1m height
    )
    
    # Configure attributes for "4D" (3D Volumetric)
    lidar_prim.CreateAttribute("horizontalFov", Sdf.ValueTypeNames.Float).Set(360.0)
    lidar_prim.CreateAttribute("verticalFov", Sdf.ValueTypeNames.Float).Set(90.0) # Hemispherical coverage
    lidar_prim.CreateAttribute("horizontalResolution", Sdf.ValueTypeNames.Float).Set(0.4)
    lidar_prim.CreateAttribute("verticalResolution", Sdf.ValueTypeNames.Float).Set(0.4) # Dense vertical
    lidar_prim.CreateAttribute("rotationRate", Sdf.ValueTypeNames.Float).Set(0.0) # Unitree L1 is quasi-solid-state (internal scan)
    lidar_prim.CreateAttribute("drawLines", Sdf.ValueTypeNames.Bool).Set(True) # Visual debug
    lidar_prim.CreateAttribute("highLod", Sdf.ValueTypeNames.Bool).Set(True) # 3D needs High LOD
    
    # 1.1 Spawn Test Objects to verify Lidar Data
    print("[INFO] Spawning Test Objects (Cube & Cylinder) with Colliders...")
    from pxr import UsdPhysics
    
    # Get stage
    stage = omni.usd.get_context().get_stage()
    
    # Cube at X=1.5
    cube_path = "/World/TestCube"
    create_prim(cube_path, "Cube", position=Gf.Vec3d(1.5, 0, 0.5), scale=Gf.Vec3d(0.5, 0.5, 0.5))
    # Add Collision to Cube
    cube_prim = stage.GetPrimAtPath(cube_path)
    UsdPhysics.CollisionAPI.Apply(cube_prim)
    
    # Cylinder at Y=1.5
    cyl_path = "/World/TestCylinder"
    create_prim(cyl_path, "Cylinder", position=Gf.Vec3d(0, 1.5, 0.5), scale=Gf.Vec3d(0.3, 0.3, 1.0))
    # Add Collision to Cylinder
    cyl_prim = stage.GetPrimAtPath(cyl_path)
    UsdPhysics.CollisionAPI.Apply(cyl_prim)
    
    # 2. Setup OmniGraph for PointCloud2
    print("[INFO] Setting up ROS 2 Bridge (PointCloud2)...")
    graph_path = "/World/ROS2_Graph"
    
    keys = og.Controller.Keys
    try:
        # Cleanup existing graph
        try:
            og.Controller.delete_node(graph_path)
        except:
            pass

        og.Controller.edit(
            {"graph_path": graph_path, "evaluator_name": "execution"},
            {
                keys.CREATE_NODES: [
                    ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                    ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                    ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                    ("IsaacReadLidarPointCloud", "isaacsim.sensors.physx.IsaacReadLidarPointCloud"),
                    ("PublishPointCloud", "isaacsim.ros2.bridge.ROS2PublishPointCloud"),
                ],
                keys.CONNECT: [
                    ("OnPlaybackTick.outputs:tick", "IsaacReadLidarPointCloud.inputs:execIn"),
                    ("IsaacReadLidarPointCloud.outputs:execOut", "PublishPointCloud.inputs:execIn"),
                    ("Context.outputs:context", "PublishPointCloud.inputs:context"),
                    
                    ("ReadSimTime.outputs:simulationTime", "PublishPointCloud.inputs:timeStamp"),
                    
                    # Data Connections - CORRECTED: Both use 'data'
                    ("IsaacReadLidarPointCloud.outputs:data", "PublishPointCloud.inputs:data"),
                ],
                keys.SET_VALUES: [
                    ("Context.inputs:domain_id", int(os.environ.get("ROS_DOMAIN_ID", 0))),
                    ("PublishPointCloud.inputs:topicName", "/lidar_4d/points"),
                    ("PublishPointCloud.inputs:frameId", "Lidar_4D"),
                    ("IsaacReadLidarPointCloud.inputs:lidarPrim", lidar_path),
                ]
            }
        )
    except Exception as e:
        print(f"[ERROR] Graph Setup Failed: {e}")
        
    world.reset()
    
    # 3. Publish Static TF for Lidar_4D (Crucial for RViz)
    # Lidar_4D -> World (Identity)
    print("[INFO] Launching Static TF Publisher for Lidar_4D...")
    import subprocess
    # World -> Lidar_4D
    subprocess.Popen(["ros2", "run", "tf2_ros", "static_transform_publisher", "--x", "0", "--y", "0", "--z", "1.0", "--yaw", "0", "--pitch", "0", "--roll", "0", "--frame-id", "World", "--child-frame-id", "Lidar_4D"])
    
    print("[INFO] Simulation Running. Please check 'rviz2' for /lidar_4d/points")
    
    while simulation_app.is_running():
        world.step(render=True)
        if world.current_time_step_index % 100 == 0:
            print(f" Simulating... Time: {world.current_time_step_index}")

    simulation_app.close()

if __name__ == "__main__":
    main()
