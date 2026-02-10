#!/usr/bin/env python3
"""
Voxel Mapper - Convert PointCloud2 to colored voxel map
Input:  /lidar_4d/points (sensor_msgs/PointCloud2)
Output: /voxel_map (visualization_msgs/MarkerArray)
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray, Marker
from std_msgs.msg import ColorRGBA
import struct
import numpy as np
import tf2_ros
from geometry_msgs.msg import TransformStamped
import rclpy.duration


class VoxelMapper(Node):
    def __init__(self):
        super().__init__('voxel_mapper')
        
        # Parameters
        self.declare_parameter('voxel_size', 0.15)  # 15cm voxels
        self.declare_parameter('input_topic', '/lidar_4d/points')
        self.declare_parameter('output_topic', '/voxel_map')
        self.declare_parameter('max_height', 3.0)
        self.declare_parameter('min_height', -1.0)
        
        self.voxel_size = self.get_parameter('voxel_size').value
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        self.max_height = self.get_parameter('max_height').value
        self.min_height = self.get_parameter('min_height').value
        
        # Fixed frame parameter (use lowercase 'world' - Isaac Sim default root frame)
        self.declare_parameter('fixed_frame', 'world')
        self.fixed_frame = self.get_parameter('fixed_frame').value
        
        # TF2 Buffer and Listener (Increased cache time)
        self.tf_buffer = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # Publishers and Subscribers
        self.voxel_pub = self.create_publisher(MarkerArray, output_topic, 10)
        self.pc_sub = self.create_subscription(
            PointCloud2, 
            input_topic, 
            self.pointcloud_callback, 
            10
        )
        
        # TF connection status tracking
        self.tf_connected = False

        self.get_logger().info(f'Voxel Mapper started!')
        self.get_logger().info(f'  Input: {input_topic}')
        self.get_logger().info(f'  Output: {output_topic}')
        self.get_logger().info(f'  Voxel size: {self.voxel_size}m')
        self.get_logger().info(f'  Fixed frame: {self.fixed_frame}')
        
    def pointcloud_callback(self, msg):
        """Process PointCloud2 and create voxel map"""
        try:
            # Parse PointCloud2
            points = self.parse_pointcloud2(msg)
            
            if len(points) == 0:
                self.get_logger().warn('Received empty point cloud')
                return
            
            # Transform points (sensor frame -> fixed frame) using HEADER STAMP
            points_transformed = self.transform_points(points, msg.header.frame_id, msg.header.stamp)
            
            if points_transformed is None:
                # SKIP frame if TF is not ready (prevents tilted map fallback)
                self.get_logger().warn('TF not ready, skipping frame...', throttle_duration_sec=1.0)
                return
            
            # Voxelize using transformed points
            voxels = self.create_voxels(points_transformed)
            
            # Create markers using fixed frame
            marker_array = self.create_marker_array(voxels, msg.header)
            
            # Publish
            self.voxel_pub.publish(marker_array)
            
            self.get_logger().info(
                f'Published {len(marker_array.markers)} voxels from {len(points)} points',
                throttle_duration_sec=1.0
            )
            
        except Exception as e:
            self.get_logger().error(f'Error processing point cloud: {e}')
    
    def parse_pointcloud2(self, msg):
        """Parse PointCloud2 message to numpy array"""
        points = []
        
        # Find XYZ offsets
        x_offset = None
        y_offset = None
        z_offset = None
        
        for field in msg.fields:
            if field.name == 'x':
                x_offset = field.offset
            elif field.name == 'y':
                y_offset = field.offset
            elif field.name == 'z':
                z_offset = field.offset
        
        if x_offset is None or y_offset is None or z_offset is None:
            self.get_logger().error('PointCloud2 missing XYZ fields')
            return np.array([])
        
        # Parse points
        point_step = msg.point_step
        
        for i in range(0, len(msg.data), point_step):
            try:
                x = struct.unpack_from('f', msg.data, i + x_offset)[0]
                y = struct.unpack_from('f', msg.data, i + y_offset)[0]
                z = struct.unpack_from('f', msg.data, i + z_offset)[0]
                
                # Filter out invalid points
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    points.append([x, y, z])
            except:
                continue
        
        return np.array(points)
    
    def transform_points(self, points, source_frame, stamp):
        """
        Transform points from source_frame to fixed_frame (World)

        Args:
            points: numpy array of shape (N, 3)
            source_frame: Source frame ID (e.g., 'Lidar_4D')
            stamp: Timestamp of the sensor data (unused - using latest TF)

        Returns:
            Transformed points (N, 3) or None if TF failed
        """
        try:
            # Use LATEST TF (Time(0)) to avoid time domain mismatch
            # Isaac Sim uses simulation time, but this node may use wall clock time
            # Using Time(0) gets the most recent available transform
            transform = self.tf_buffer.lookup_transform(
                self.fixed_frame,
                source_frame,
                rclpy.time.Time(),  # Latest available TF
                timeout=rclpy.duration.Duration(seconds=0.1)
            )
            
            # Extract accumulated translation and rotation
            trans = transform.transform.translation
            rot = transform.transform.rotation
            
            # Quaternion to Rotation Matrix
            x, y, z, w = rot.x, rot.y, rot.z, rot.w
            
            rotation_matrix = np.array([
                [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
                [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]
            ])
            
            translation = np.array([trans.x, trans.y, trans.z])
            
            # Apply transformation: p' = R * p + t
            # Transpose points for matrix multiplication (3, N), then transpose back
            points_transformed = (rotation_matrix @ points.T).T + translation

            # Log TF success (once)
            if not self.tf_connected:
                self.tf_connected = True
                self.get_logger().info(f'TF connected: {source_frame} -> {self.fixed_frame}')

            return points_transformed
            
        except tf2_ros.LookupException as e:
            self.get_logger().warn(f'TF lookup failed: {e}', throttle_duration_sec=1.0)
            return None
        except tf2_ros.ExtrapolationException as e:
            self.get_logger().warn(f'TF extrapolation failed: {e}', throttle_duration_sec=1.0)
            return None
        except tf2_ros.ConnectivityException as e:
            self.get_logger().warn(f'TF connectivity error: {e}', throttle_duration_sec=1.0)
            return None
    
    def create_voxels(self, points):
        """Convert points to voxel grid"""
        voxels = {}
        
        for pt in points:
            # Calculate voxel index
            voxel_idx = (
                int(np.floor(pt[0] / self.voxel_size)),
                int(np.floor(pt[1] / self.voxel_size)),
                int(np.floor(pt[2] / self.voxel_size))
            )
            
            # Store max height in voxel (for coloring)
            if voxel_idx not in voxels:
                voxels[voxel_idx] = pt[2]
            else:
                voxels[voxel_idx] = max(voxels[voxel_idx], pt[2])
        
        return voxels
    
    def create_marker_array(self, voxels, header):
        """Create MarkerArray from voxels"""
        marker_array = MarkerArray()
        
        for idx, (voxel_idx, height) in enumerate(voxels.items()):
            marker = Marker()
            marker.header.stamp = header.stamp
            marker.header.frame_id = self.fixed_frame  # Published in fixed frame (odom)
            marker.id = idx
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            
            # Position (center of voxel)
            marker.pose.position.x = (voxel_idx[0] + 0.5) * self.voxel_size
            marker.pose.position.y = (voxel_idx[1] + 0.5) * self.voxel_size
            marker.pose.position.z = (voxel_idx[2] + 0.5) * self.voxel_size
            marker.pose.orientation.w = 1.0
            
            # Size
            marker.scale.x = self.voxel_size * 0.95  # Slightly smaller for grid effect
            marker.scale.y = self.voxel_size * 0.95
            marker.scale.z = self.voxel_size * 0.95
            
            # Color (based on height)
            marker.color = self.height_to_color(height)
            
            # Lifetime
            marker.lifetime.sec = 0  # Persistent
            
            marker_array.markers.append(marker)
        
        # Delete old markers if we have fewer now
        if len(voxels) < getattr(self, 'prev_marker_count', 0):
            for i in range(len(voxels), self.prev_marker_count):
                marker = Marker()
                marker.header = header
                marker.id = i
                marker.action = Marker.DELETE
                marker_array.markers.append(marker)
        
        self.prev_marker_count = len(voxels)
        
        return marker_array
    
    def height_to_color(self, height):
        """Convert height to rainbow color (blue=low, red=high)"""
        color = ColorRGBA()
        color.a = 0.8  # Transparency
        
        # Normalize height
        normalized = (height - self.min_height) / (self.max_height - self.min_height)
        normalized = np.clip(normalized, 0.0, 1.0)
        
        # Rainbow colormap
        if normalized < 0.25:
            # Blue -> Cyan
            t = normalized / 0.25
            color.r = 0.0
            color.g = t
            color.b = 1.0
        elif normalized < 0.5:
            # Cyan -> Green
            t = (normalized - 0.25) / 0.25
            color.r = 0.0
            color.g = 1.0
            color.b = 1.0 - t
        elif normalized < 0.75:
            # Green -> Yellow
            t = (normalized - 0.5) / 0.25
            color.r = t
            color.g = 1.0
            color.b = 0.0
        else:
            # Yellow -> Red
            t = (normalized - 0.75) / 0.25
            color.r = 1.0
            color.g = 1.0 - t
            color.b = 0.0
        
        return color


def main(args=None):
    rclpy.init(args=args)
    
    node = VoxelMapper()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
