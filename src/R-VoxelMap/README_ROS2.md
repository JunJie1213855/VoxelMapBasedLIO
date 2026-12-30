# rvoxelmap: ROS 2 Humble

Build from the workspace root after sourcing ROS 2 and livox_ros_driver2:

```bash
source /opt/ros/humble/setup.bash
source /home/ros/rosws/livox_ros_ws/install/setup.bash
cd /home/ros/rosws/voxelmap_lio_ws
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 --packages-select rvoxelmap
source install/setup.bash
ros2 launch rvoxelmap mapping_kitti.launch.py
```

Use `rviz:=false` for headless operation, `use_sim_time:=true` for bags and
`params_file:=/absolute/path.yaml` for alternate parameters. Each sensor config YAML
has a matching `mapping_<config>.launch.py`. ROS 1 XML launch files were replaced.
The original README below the ROS 2 notice is retained as algorithm documentation.

This port preserves the package's original mapping, estimation and sensor handling.
The Airy preset now uses the VoxelMap Airy input/IMU adapter described below.
Other sensor presets retain their original paths. The asynchronous global display
publisher of VoxelMap is not part of this adaptation.
Choose matching topics, sensor type, timing and calibrated extrinsics in the YAML.
For example, the default VoxelMap++ Velodyne preset enables IMU and requires both
its configured cloud and IMU topic; C3P's default Velodyne preset is LiDAR-only.
Launch one estimator at a time because their default topic and TF names overlap.

Implementation: ament_cmake/rosidl generate native ROS 2 messages; sensor callbacks
use std::shared_ptr, livox_ros_driver2, SensorDataQoS and an enlarged IMU history.
The package-local `include/ros2_port.hpp` adapts the original call sites to rclcpp,
node-scoped dotted parameters, ROS 2 clocks, a persistent executor and tf2_ros.
There is no roscpp, catkin, ROS 1 TF or ROS bridge runtime dependency.
Publisher queues are bounded; visualization otherwise retains upstream behavior.

Validation (from the workspace root, with its environment sourced):

```bash
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 tests/ros2_variants_smoke_test.py rvoxelmap
```

The smoke check injects three planar surfaces (LiDAR-only for C3P/R-VoxelMap,
Livox + IMU for VoxelMap++) and verifies
odometry is finite and registered point clouds are published. This is a functional
interoperability check, not a real-dataset accuracy benchmark.
VoxelMap++ retains its upstream restriction: the pure-LiDAR branch exits when
input arrives, so use its IMU mode. Its l515 profile can be inspected but cannot
process scans with IMU disabled without further algorithm changes.

R-VoxelMap keeps `map_test` and `map_update_test` executable tools. Disable their
build with `-DBUILD_MAP_TOOLS=OFF` if unnecessary. `/publish_all` is a native
`std_srvs/srv/Empty` service:

```bash
ros2 service call /publish_all std_srvs/srv/Empty '{}'
```

The integration check also exercises that service. Logging is disabled by default;
set writable output paths before enabling trajectory/memory/timing file options.

## RoboSense Airy 96 + built-in IMU

```bash
ros2 launch rvoxelmap mapping_robosenseairy.launch.py use_sim_time:=true
# Second terminal, with the same sourced workspace and RMW environment:
ros2 bag play /mnt/d/dataset/SLAM/robosense/mapping_v2 \
  --clock --rate 0.5 --read-ahead-queue-size 200 \
  --topics /rslidar_points /rslidar_imu_data
```

For a real device omit `use_sim_time:=true` and run the RoboSense driver instead
of the bag player. Keep the device stationary during initial IMU bias/gravity
estimation (approximately one second). Configure input topics in
`config/robosenseairy.yaml` or provide `params_file:=...`.

Airy has lidar_type **6** in these variants (5 is already VELO32 in C3P/R).
The launch file loads this automatically; the standalone VoxelMap package uses 5.
All 96 channels are retained with time-column decimation by 3. Native XYZIRT
fields, organized/transposed/unorganized clouds, integer/float intensity, row
padding and unaligned timestamps follow VoxelMap's tested preprocessor.
Point timestamps are seconds by default and define scan start/end before
filtering. Range is 0.5..150 m. IMU mode rejects clouds without varying point times.

The Airy-specific input adapter retains IMU samples bracketing each scan end,
uses a 4000-sample subscription history and applies the configured time offset
(`corrected_imu_stamp = input_stamp - common.time_offset_lidar_to_imu`).
Its motion prediction and deskew are ported from the customized VoxelMap:
stationary acceleration scale normalization, gyro bias initialization, fixed Airy
gravity reference [-0.0205,-0.0912,-9.8684], and a single full LiDAR-to-IMU
rotation/translation application. Reference extrinsic:

```text
R = [ 0 -1  0; -1  0  0; 0  0 -1 ], T = [0,0,0]
```

The original estimator receives scan-end IMU-body-frame points. Range/angle
covariance is rotated consistently into that frame. Pose/TF/registered-cloud
stamps use scan end. Legacy IMU processing and mapping algorithms remain selected
for non-Airy profiles. The Airy preset enables plane display through `visualization.pub_update_plane`.
Plane value snapshots are copied on the estimator thread and converted/published
in a bounded background worker. Defaults: `plane_publish_period: 1.0` seconds and
`max_voxel_planes: 5000`. `/planes` uses Best Effort/Volatile with depth 1.
Complete snapshots clear stale markers, use positive dimensions and proper unit
quaternions, and repeat after input stops for late RViz subscribers.
Registered world clouds remain enabled.
The displayed cloud is not a newly added `/Laser_map` accumulation publisher.

Validation commands, from the workspace root:

```bash
VOXELMAP_AIRY_TEST_CDR=/tmp/airy_variants_validation/first_cloud.cdr \
  colcon test --packages-select rvoxelmap
python3 tests/airy_variants_bag_test.py --package rvoxelmap
```

The bag test uses isolated ROS domains, preserves logs/JSON in
`/tmp/airy_variants_validation`, verifies finite unit-quaternion poses, registered
cloud output, sensor-time coverage and large jumps. It evaluates interoperability
and numerical behavior, not ground-truth trajectory accuracy.

To validate plane display with the local bag:

```bash
python3 tests/airy_variants_bag_test.py --package rvoxelmap --check-planes
```

The RViz `Voxel planes` display subscribes to `/planes`, with Fixed Frame
`camera_init`, Best Effort and Volatile QoS. Restart the launch/RViz after updating.
The Airy room-scale view starts at 15 m. `visualization.pub_voxel_map` is not the
R-VoxelMap plane publishing switch; use `visualization.pub_update_plane`.
