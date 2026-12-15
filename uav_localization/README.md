# uav_localization

Flight without GPS: connects a lidar-inertial odometry, DLIO
([direct_lidar_inertial_odometry](https://github.com/vectr-ucla/direct_lidar_inertial_odometry),
MIT), to PX4. One component, `px4_vision_bridge`:

- **IMU out:** PX4's `/fmu/out/sensor_combined` as `sensor_msgs/Imu` (`~/imu`, FLU), stamped
  on ROS time, for DLIO;
- **pose in, to PX4:** DLIO's odometry as PX4 vision odometry
  (`/fmu/in/vehicle_visual_odometry`): NED, its north set by `initial_heading`,
  `timestamp_sample` on PX4's clock;
- **slip guard:** a lidar odometry can slip (a registration that matches the wrong structure
  moves the pose by a metre in one scan, and it runs away after). PX4 would follow: the pose
  is all it has, at 5 cm noise. With the downward optical flow fused too, EKF2 rejects such a
  pose on its innovation test, but resets onto it after 1 s. So the bridge compares the
  odometry with PX4's estimate (`/fmu/out/vehicle_local_position`, while
  `estimator_status_flags` says the flow is fused): when the offset between them jumps
  (`guard.max_jump`, `guard.max_yaw_jump`) it stops passing the position on, and PX4 flies on
  the flow. An attitude still goes, for EKF2's heading: the last one passed on, carried on by
  PX4's gyro. Without one EKF2's heading has no aid and drifted by up to 30 deg in a 20 s
  hold; the odometry's own, turned back by the slip's turn, may be slipping too (EKF2 reset
  its heading onto it five times and flew 30 m off). When the
  offset has held still for `guard.resume_after`, the positions go on again, turned and shifted
  to start where PX4's estimate is (`reset_counter` + 1);
- **global origin:** the site's latitude, longitude and altitude
  (`VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN`) every second until PX4 accepts it. Without GPS PX4 has
  none, and its Takeoff mode (global coordinates) never ends.

```bash
ros2 launch uav_nav_bringup bringup.launch.py localization:=true ...   # DLIO + the bridge
```

PX4 has to fuse it: `uav_nav_bringup/config/px4/gps_denied_params.txt` (EKF2_EV_CTRL, the
optical flow, no GPS, height from the downward rangefinder, no magnetometer). In SITL, `GPS_DENIED=1
run_px4_sitl.sh` applies it and turns the simulated GPS off.

## DLIO

Clone upstream next to this repository, at the commit the patches were made on, apply this
stack's patches ([`dlio/`](dlio/): Lyrical, a component, no Qhull, fixes) and build it:

```bash
cd ~/ros2_ws/src
git clone -b feature/ros2 https://github.com/vectr-ucla/direct_lidar_inertial_odometry.git
cd direct_lidar_inertial_odometry
git checkout -b uav_nav c8acc37
git am ../ROS-Informed-RRT--planner/uav_localization/dlio/*.patch
cd ~/ros2_ws && colcon build --packages-select direct_lidar_inertial_odometry uav_localization
```

The patches, against upstream's `feature/ros2`:

- builds on Lyrical: `ament_target_dependencies` is gone (targets linked), and
  `create_service` takes `rclcpp::ServicesQoS`;
- `dlio::OdomNode` is a component (`NodeOptions` constructor, `dlio_odom_component`), so it
  loads into a container with intra-process comms; `dlio_odom_node` still runs it alone;
- the IMU subscription keeps 200 samples (5: a registration on a busy thread dropped some);
- `computeSpaciousness` read one point past the end of the scan (`<=`): a crash with
  `_GLIBCXX_ASSERTIONS`, undefined behaviour without;
- the deskewed cloud, the keyframe clouds and the path are only converted and published
  when someone subscribes (each scan copied the cloud for nobody), the path keeps
  `max_path_length` poses, and `print_status: false` drops the status screen printed after
  every scan;
- `log_registration: true` logs each scan's registration (`REG` lines: how far GICP moved
  the IMU's prediction, the Hessian's translation eigenvalues and its weakest direction, the
  fit error, the keyframes), to find where the odometry slips;
- without Qhull in PCL (`pcl/surface/concave_hull.h`: this machine's PCL), the submap is the
  nearest keyframes only; the convex and concave hull keyframes need Qhull.

Its parameters for this drone: `uav_nav_bringup/config/dlio.yaml` (lidar 0.10 m under
base_link, PX4's IMU at base_link, no deskew in Gazebo: its scans have no per-point time).

## In the stack

`bringup.launch.py localization:=true` loads DLIO and the bridge into
`localization_container`:

- **intra-process:** the IMU (250 Hz) and DLIO's odometry pass between them as the published
  object (`unique_ptr`): no serialization, no copy;
- **multi-threaded, 4 threads** (`localization_threads`): DLIO takes its IMU while it
  registers a scan; `OMP_NUM_THREADS` the same. With the defaults each of the executor's 24
  threads started an OpenMP team of 24: 589 threads and 124 MB, now 28 and 74 MB;
- **not in nav_container** (single-threaded per server).

The lidar cloud still comes from another process (Gazebo's bridge, or the lidar's driver): it
arrives serialized whatever the subscriber's type, so a type adapter would gain nothing
there. A driver loaded into `localization_container` would hand it to DLIO without a copy.

## Parameters

`uav_nav_bringup/config/nav.yaml`, `px4_vision_bridge:`:

| Parameter | Default | |
|-|-|-|
| `odometry` | `/dlio/odom_node/odom` | the odometry to pass on |
| `initial_heading` | 0 (nav.yaml: 90, the SITL spawn) | [deg from north, clockwise] the heading the vehicle faces at the start: the odometry's north. Without GPS PX4 flies without its magnetometer (next to steel it is wrong) |
| `position_std`, `orientation_std` | 0.05 m, 0.02 rad | reported to EKF2 |
| `max_age` | 0.3 s | older poses are not passed on |
| `px4.global_origin` | `[]` (nav.yaml: the SITL worlds') | [lat, lon, alt AMSL] sent until PX4 accepts it; `[]`: none |

| `guard.enabled` | true | hold the odometry back when it slips (needs PX4's optical flow) |
| `guard.max_jump`, `guard.max_yaw_jump` | 0.6 m, 0.1 rad | a change of the offset to PX4's estimate this large is a slip |
| `guard.time_constant` | 2 s | the offset's low-pass while passing |
| `guard.resume_after` | 3 s | how long the offset holds still before re-anchoring |
| `guard.resume_tolerance`, `guard.resume_yaw_tolerance` | 0.15 m, 0.05 rad | what holds still |

Every 10 s it logs the IMU samples out, the poses to PX4 and how old they were on arrival,
the poses held back, the slips and the re-anchorings.

## How well it does

SITL, `inspection_bridge_3` and `_4`, against the simulation's true pose:

- recorded flights replayed through DLIO: 5.3 and 7.5 cm horizontal RMS (0.14, 0.35 m at
  most) over 170 m;
- flown without GPS (PX4 fusing it): 4.9 and 5.4 cm horizontal RMS (0.15, 0.20 m at most),
  3.9 and 9.2 cm vertical, 31/31 viewpoints, 85 and 89 % coverage, no contact. With GPS PX4's
  estimate is 11 cm off.

## Tests

```bash
colcon build --packages-select uav_localization --cmake-args -DBUILD_TESTING=ON
./build/uav_localization/test_frames
./build/uav_localization/test_slip_guard
```

The frame conversions: a vehicle facing east flying forward goes east, a left turn in the
odometry is anticlockwise from above, roll stays roll.

The slip guard: an odometry that agrees passes, a jump is held back and re-anchored on PX4's
estimate 3 s after it holds still (position and heading), one that keeps running away stays
held, and a reset of PX4's own estimate is not a slip.
