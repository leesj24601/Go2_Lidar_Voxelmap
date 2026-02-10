# Voxel Map 기울어짐 해결 계획 (Implementation Plan)

현재 Voxel Map이 기울어지는 문제는 **Voxel 생성 로직이 센서 좌표계(Local Frame)를 기준으로 수행되기 때문**입니다. 로봇(센서)이 움직이거나 기울어지면, 생성되는 Voxel 격자도 함께 기울어지게 됩니다. 이를 해결하기 위해 **데이터를 고정 좌표계(World/Odom)로 변환 후 Voxel을 생성**하는 방식으로 변경해야 합니다.

## User Review Required
> [!IMPORTANT]
> **ROS 2 Bridge Node 이름 확인**: Isaac Sim 버전에 따라 `isaacsim.ros2.bridge` 또는 `omni.isaac.ros2_bridge` 등 패키지 이름이 다를 수 있습니다. 현재 코드는 `isaacsim.ros2.bridge`를 사용 중이므로 이에 맞춰 진행합니다.

---

## TF 프레임 체인

해결을 위해 필요한 전체 TF 체인:
```
World ─(static)─> odom ─(dynamic)─> base_link ─(static)─> Lidar_4D
```

| 변환 | 타입 | 현재 상태 |
|------|------|----------|
| `World -> odom` | 정적 | ✅ 발행 중 |
| `odom -> base_link` | 동적 | ❌ **추가 필요** |
| `base_link -> Lidar_4D` | 정적 | ✅ 발행 중 |

---

## Proposed Changes

### 1. `run_slam.py`: 로봇 위치(TF) 발행 추가

Voxel Mapper가 점군 데이터를 World 좌표계로 변환하려면, 현재 로봇이 월드 상 어디에 있는지(TF)를 알아야 합니다. 현재 코드에는 정적 TF(`base_link -> Lidar`)만 있고 동적 로봇 TF(`odom -> base_link`)가 없습니다.

#### [MODIFY] [run_slam.py](file:///home/cvr/omni-mcp/go2_slam/nodes/run_slam.py)

`setup_4d_lidar_and_ros2` 함수 내 OmniGraph에 `ROS2PublishTransformTree` 노드 추가:

```python
keys.CREATE_NODES: [
    # ... 기존 노드들 ...
    ("PublishTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
],
keys.CONNECT: [
    # ... 기존 연결들 ...
    ("OnPlaybackTick.outputs:tick", "PublishTF.inputs:execIn"),
    ("Context.outputs:context", "PublishTF.inputs:context"),
    ("ReadSimTime.outputs:simulationTime", "PublishTF.inputs:timeStamp"),
],
keys.SET_VALUES: [
    # ... 기존 설정들 ...
    ("PublishTF.inputs:targetPrims", [robot_base_path]),
    ("PublishTF.inputs:parentFrameId", "odom"),
    ("PublishTF.inputs:topicName", "/tf"),
],
```

> [!NOTE]
> **Frame 이름 주의**: Isaac Sim의 `ROS2PublishTransformTree`는 targetPrims의 prim 이름을 child frame으로 사용합니다. `/World/envs/env_0/Robot/base` prim의 경우 child frame이 `base`가 됩니다. 기존 정적 TF가 `base_link`를 사용하므로, 다음 중 하나를 선택해야 합니다:
> - **방법 A**: 정적 TF를 `base -> Lidar_4D`로 변경
> - **방법 B**: `base -> base_link` identity 정적 TF 추가

**변경 효과**: RViz 및 다른 노드에서 로봇의 실시간 위치와 자세를 파악할 수 있게 됨.

---

### 2. `voxel_mapper.py`: 좌표 변환 로직 추가

센서 좌표계(`Lidar_4D`)로 들어오는 점군 데이터를 고정 좌표계(`odom`)로 변환한 뒤 Voxel을 생성하도록 수정합니다.

#### [MODIFY] [voxel_mapper.py](file:///home/cvr/omni-mcp/go2_slam/nodes/voxel_mapper.py)

##### 2.1 Import 추가
```python
import tf2_ros
from geometry_msgs.msg import TransformStamped
import rclpy.duration
```

##### 2.2 `__init__` 수정 - TF Listener 추가
```python
def __init__(self):
    super().__init__('voxel_mapper')

    # TF2 Buffer and Listener 추가
    self.tf_buffer = tf2_ros.Buffer()
    self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # 고정 좌표계 파라미터 추가
    self.declare_parameter('fixed_frame', 'odom')
    self.fixed_frame = self.get_parameter('fixed_frame').value

    # ... 기존 파라미터 및 코드 ...
```

##### 2.3 좌표 변환 함수 구현
```python
def transform_points(self, points, source_frame):
    """
    점군을 source_frame에서 fixed_frame(odom)으로 변환

    Args:
        points: numpy array of shape (N, 3)
        source_frame: 원본 좌표계 (예: 'Lidar_4D')

    Returns:
        변환된 점군 numpy array, 실패 시 None
    """
    try:
        # 최신 TF 조회 (timeout 0.1초)
        transform = self.tf_buffer.lookup_transform(
            self.fixed_frame,
            source_frame,
            rclpy.time.Time(),
            timeout=rclpy.duration.Duration(seconds=0.1)
        )

        # 변환 행렬 구성
        trans = transform.transform.translation
        rot = transform.transform.rotation

        # 쿼터니언 -> 회전 행렬
        x, y, z, w = rot.x, rot.y, rot.z, rot.w

        rotation_matrix = np.array([
            [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
            [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
            [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]
        ])

        translation = np.array([trans.x, trans.y, trans.z])

        # 점군 변환: p' = R * p + t
        points_transformed = (rotation_matrix @ points.T).T + translation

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
```

##### 2.4 `pointcloud_callback` 수정
```python
def pointcloud_callback(self, msg):
    """Process PointCloud2 and create voxel map"""
    try:
        # Parse PointCloud2
        points = self.parse_pointcloud2(msg)

        if len(points) == 0:
            self.get_logger().warn('Received empty point cloud')
            return

        # 좌표 변환 (sensor frame -> fixed frame)
        points_transformed = self.transform_points(points, msg.header.frame_id)

        if points_transformed is None:
            # TF 변환 실패 시 원본 사용 (초기화 단계에서 발생 가능)
            self.get_logger().warn('Using untransformed points (TF not ready)', throttle_duration_sec=1.0)
            points_transformed = points

        # Voxelize (변환된 점군 사용)
        voxels = self.create_voxels(points_transformed)

        # Create markers (fixed frame 사용)
        marker_array = self.create_marker_array(voxels, msg.header)

        # Publish
        self.voxel_pub.publish(marker_array)

        self.get_logger().info(
            f'Published {len(marker_array.markers)} voxels from {len(points)} points',
            throttle_duration_sec=1.0
        )

    except Exception as e:
        self.get_logger().error(f'Error processing point cloud: {e}')
```

##### 2.5 `create_marker_array` 수정 - frame_id 변경
```python
def create_marker_array(self, voxels, original_header):
    """Create MarkerArray from voxels"""
    marker_array = MarkerArray()

    for idx, (voxel_idx, height) in enumerate(voxels.items()):
        marker = Marker()
        # frame_id를 fixed_frame(odom)으로 변경
        marker.header.stamp = original_header.stamp
        marker.header.frame_id = self.fixed_frame  # 변경됨: 'odom'

        # ... 나머지 코드 동일 ...
```

---

## Verification Plan

### 자동화된 테스트

1. **TF 발행 확인**
   ```bash
   ros2 topic echo /tf --once
   ```
   - `odom -> base` (또는 `base_link`) 변환이 포함되어야 함

2. **TF 트리 시각화**
   ```bash
   ros2 run tf2_tools view_frames
   ```
   - `frames.pdf` 생성 후 트리 구조 확인
   - 예상 트리: `World -> odom -> base -> Lidar_4D`

3. **Voxel Map frame_id 확인**
   ```bash
   ros2 topic echo /voxel_map --once | grep frame_id
   ```
   - 출력이 `frame_id: "odom"` 이어야 함

### 수동 검증

1. `run_slam.py`, `voxel_mapper.py`, `rviz`를 순서대로 실행
2. RViz에서 **Fixed Frame을 `odom`으로 설정**
3. Isaac Sim에서 로봇을 경사면에 배치하거나 기울인 상태 유지
4. RViz 상의 Voxel Map이 **지면(Grid)과 수평을 유지하는지** 확인
   - ✅ 성공: 로봇이 기울어져도 voxel이 수평 유지
   - ❌ 실패: voxel이 로봇과 함께 기울어짐

---

## 잠재적 이슈 및 대응

### 이슈 1: Isaac Sim frame 이름 불일치
| 문제 | `ROS2PublishTransformTree`가 `base` frame을 발행하는데, 정적 TF는 `base_link`를 사용 |
|------|---|
| 해결 A | 정적 TF를 `base -> Lidar_4D`로 변경 |
| 해결 B | `base -> base_link` identity 정적 TF 추가 |

### 이슈 2: TF 초기화 지연
| 문제 | 시뮬레이션 시작 직후 TF가 아직 발행되지 않아 변환 실패 |
|------|---|
| 해결 | 코드에 예외 처리 포함 - 변환 실패 시 원본 점군 사용하여 fallback |
