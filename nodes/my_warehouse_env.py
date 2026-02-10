# my_warehouse_env.py

from isaaclab.utils import configclass
from isaaclab.terrains import TerrainImporterCfg
import isaaclab.sim as sim_utils

# 1. Import the existing Go2 configuration (The Parent)
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.rough_env_cfg import UnitreeGo2RoughEnvCfg
from isaaclab.sensors import RayCasterCfg, patterns

@configclass
class MyWarehouseEnvCfg(UnitreeGo2RoughEnvCfg):
    def __post_init__(self):
        # 2. Initialize the parent configuration first
        super().__post_init__()

        # 3. Override the terrain (The Background)
        # Load the warehouse USD found in the user's workspace
        # Load the custom simple warehouse USD
        self.scene.terrain = TerrainImporterCfg(
            prim_path="/World/ground",
            terrain_type="usd",
            usd_path="/home/cvr/omni-mcp/go2_slam/assets/my_simple_warehouse.usd",
            physics_material=sim_utils.RigidBodyMaterialCfg(
                friction_combine_mode="multiply",
                restitution_combine_mode="multiply",
                static_friction=1.0,
                dynamic_friction=1.0,
            ),
        )

        # 4. Add LiDAR (The Sensor)
        self.scene.lidar = RayCasterCfg(
            prim_path="{ENV_REGEX_NS}/Robot/base",
            offset=RayCasterCfg.OffsetCfg(pos=(0.0, 0.0, 0.1)),
            ray_alignment="base",
            pattern_cfg=patterns.LidarPatternCfg(
                channels=16,
                vertical_fov_range=(-15.0, 15.0),
                horizontal_fov_range=(-180.0, 180.0),
                horizontal_res=0.2,
            ),
            debug_vis=False,
            mesh_prim_paths=["/World/ground/terrain/ground/geom"],
        )

        # 5. Fix Height Scanner (The existing sensor)
        # Simplify to /World/ground and enable visualization
        if hasattr(self.scene, "height_scanner"):
            self.scene.height_scanner.mesh_prim_paths = ["/World/ground"]
            self.scene.height_scanner.debug_vis = False

        # 6. Adjust other settings
        # Disable random command resampling for keyboard control
        if hasattr(self.commands, "base_velocity"):
            self.commands.base_velocity.resampling_time_range = (1.0e9, 1.0e9)
            self.commands.base_velocity.debug_vis = False
            self.commands.base_velocity.heading_command = False
        
        # Disable episode timeout
        self.episode_length_s = 1.0e9

        # 7. Disable Terrain Curriculum
        # The parent config tries to adjust terrain difficulty, but we are using a static USD.
        # So we must disable this curriculum to avoid "AttributeError: 'NoneType' object has no attribute 'size'"
        if hasattr(self.curriculum, "terrain_levels"):
            self.curriculum.terrain_levels = None
        
        # 8. Final Cleanup: aggressively disable all debug visualizations
        # Sensors
        if hasattr(self.scene, "sensors"):
            try:
                for name, sensor in self.scene.sensors.items():
                    if hasattr(sensor, "debug_vis"):
                        sensor.debug_vis = False
            except:
                pass
        
        if hasattr(self.scene, "contact_forces"):
            self.scene.contact_forces.debug_vis = False
            
        # Commands
        try:
            for name, cmd in self.commands.__dict__.items():
                if hasattr(cmd, "debug_vis"):
                    cmd.debug_vis = False
        except:
             pass
