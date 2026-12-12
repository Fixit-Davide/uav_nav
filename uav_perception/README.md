# uav_perception

Finds the moving objects (people, vehicles, anything that moves) in the lidar scans, tracks
them, and removes them from what gets mapped. Part of [uav_nav](../README.md).

![A flying object tracked across the drone's way](../docs/images/moving_object.jpg)
*The red ball (left, Gazebo) is tracked as a moving object (right, RViz: orange box with its
velocity), left out of the map, and planned around.*

| | |
|-|-|
| In | `/lidar/points`, `/depth_camera/image` + `/depth_camera/camera_info` (`depth_camera.*`, or a ready cloud in `topics.extra_clouds`), tf, `voxel_map` |
| Out | `/static_points` (the scans without moving objects, for the map server), `dynamic_obstacles` (`uav_nav_msgs/DynamicObstacleArray`), `~/markers` |
| Parameters | `perception:` in [`nav.yaml`](../uav_nav_bringup/config/nav.yaml); `perception:=false` at launch maps the raw scans instead |

## Why

A map built from every lidar point turns a person walking by into a wall of voxels along
their way, and the planner then avoids where they were rather than where they are going. The
perception node sits between the lidar and the map server and splits each scan in two: the
points of moving objects, which it tracks, and the rest, `/static_points`, which is what the
map server maps.

## How

The tracker itself (`obstacle_tracker.hpp`) has no ROS dependency; `perception_node.hpp`
wraps it.

- **Clusters:** the points between `min_z` and `max_z` are grouped by touching 0.25 m cells.
  Clusters larger than 2.5 m across (walls, buildings) are static by construction; clusters
  narrower than 0.15 m are single lidar columns, the strips a wall falls apart into at
  grazing angles. Neither is tracked.
- **Tracks:** the other clusters are matched to the tracks of the previous scans (nearest
  predicted position within 1 m) and followed by an alpha-beta filter on the centre of their
  box. The lidar sees only the faces turned towards it, so the box keeps the largest size seen
  over 2 s and is placed against the face nearest the sensor; its centre then does not slide
  as the view changes (in the unit test, a box walking past the sensor keeps its velocity
  within 0.3 m/s while the faces in view change).
- **Moving or not:** a track is called moving after 4 sightings, once it has 3 votes: each
  scan on which it passes the tests adds one, each on which it fails takes one away. A scan
  passes when the track is faster than 0.3 m/s, has moved 0.5 m, has at least 30 % of its
  points deep in space the map had seen free 2 s earlier (`map_lag`), and touches nothing
  that map had occupied. A solid object never stands where the lidar has seen through, so
  this tells a person walking from the centroid of a crate, a pillar or a wall sliding as the
  drone flies past. A person far off is hit by one or two rings and passes the free-space
  test on some scans only. With votes counted in a row they could walk up to the drone
  unconfirmed; a static surface fails far more often than it passes and stays near 0.
  "Deep" means the voxel and its horizontal neighbours were seen free and the ones above and
  below were not occupied: pose jitter pushes a wall's points a voxel off its face, or just
  above its top, and those must not count.
- **Partial views and jumps:** close to the drone only a person's head may be above the
  lidar's lower edge. A view showing less than half of a track's height, and within it, is
  matched by its horizontal distance (its centre is not at the box's height) and moves the
  track sideways only: position and velocity, not its height or size. The track is then not
  coasting, so it is not dropped after `coast_time` while only its top is seen. The velocity
  changes by `max_accel` (4 m/s²) × dt at most per scan.
- **Tops cut by the view:** a cluster whose bottom is within `view_margin` (0.3 m) of the
  lidar's lower edge, above the ground, is the top of something that goes on below the
  view: its box reaches down to `ground_z` (`cut_to_ground`), as the planner and the
  controller take a non-floating object's box anyway. A track born from a person's top (the
  person came close before it was seen) then has the person's height and centre, not the
  top's. In one set of 12 close-range debug runs, 14 % of the close samples not counted as
  tracked had a box on the object horizontally but more than 1 m off its centre (none in
  two other sets); and a later full view lies 0.5 m or more below such a top's centre, half
  of the 1 m gate. The height is marked as a guess: the first view not cut at
  the edge replaces it, and is not a partial view however small (a ball first seen from
  close by). Floating tracks are never taken down, and a track found floating drops the
  heights taken down before.
- **Found again:** the gate of a moving track grows by `coast_gate_growth` (0.5) × its speed
  × the time since it was last updated, up to `max_gate` (2 m), for a cluster no wider than
  its box + 0.5 m that touches nothing in the lagged map (not a post or a wall end). A
  person who turned or stopped while unseen keeps their track, instead of starting a new one
  that must be confirmed moving all over again.
- **Turning out of view:** each moving track keeps a turn rate, the change of its heading per
  second filtered over `turn_filter_time` (1 s) while it is faster than `turn_min_speed`
  (0.4 m/s), up to `turn_rate_limit` (1 rad/s). Out of view it is looked for (the gate) and
  published from where it was last seen to both where its velocity predicts it and where its
  turn rate does, along the arc. Offline on the debug runs' lidar tracks against the movers'
  true paths, that box held the circle walkers 90 % of the time 3 s after they were last seen
  (81 % with the velocity alone) for 15 % more area, and the walkers going back and forth
  78 % (77 %) for 7 % more. A turn-rate prediction alone was worse on those: their speed
  swings, and the tracker's heading is noisy (1.45 m off at 3 s against 1.35 m).
- **Out of view:** a moving track is kept for `coast_time` (2 s) after it was last seen, at
  the position its velocity predicts, and for `hidden_coast_time` (8 s) while that position
  is in the blind zone below the lidar's view (`fov_down`, 15°): a person close under the
  drone. The prediction is a straight line and objects stop and turn, so the published box
  reaches from where the object was last fully seen to where it is predicted, grown per side
  by `coast_growth` (0.5) × speed × the time since. A box only at the predicted spot left
  behind a ball that slowed at the end of its swing under the drone: the dodge then brought
  the drone back down onto it.
- **Vertical speed:** a few lidar rows (2° apart) across a flying object make up a vertical
  speed of up to ±0.5 m/s as the drone climbs or sinks past it, and a box swept along that
  for 2 s reached down to the floor. Vertical speeds under `vertical_deadband` (0.5 m/s) are
  published as 0.
- **Unsteady pose:** a scan taken while the sensor turns faster than `steady.max_turn_rate`
  (0.6 rad/s) or climbs faster than `steady.max_vertical_speed` (0.8 m/s) neither adds to nor
  takes away a track's votes. Those are the moments the pose, and so where the scan lands in
  the map, is least certain, and when a wall's pieces seemed to slide.
- **Depth image in:** the node makes the depth camera's cloud itself from the image
  (`depth_camera.image`, `.info`, set by the launch file): every `depth_camera.stride`-th
  pixel of every stride-th row (2: 19,200 of 320×240), projected with the camera_info's
  intrinsics, pixels without depth as NaN (as `depth_image_proc` does). It replaces
  `depth_image_proc` in a container of its own, which sent the whole 76,800-point cloud
  (1.2 MB per frame, four times the image) to this node, which passed it all on to the map.
  The cloud is also published on `depth_camera.cloud` (the launch file sets
  `/depth_camera/points`, RViz's "Depth camera cloud") only while something subscribes.
  `bringup.launch.py depth_in_perception:=false` brings that back; a cloud in
  `topics.extra_clouds` is taken as it is.
- **Depth camera** (`camera_tracking.*`, off in `nav.yaml`: the simulated lidar under the
  frame sees all that close in; on, with a narrower lidar): every `camera_tracking.stride`-th pixel of the
  image (4: about 4800 of the 320×240 points, near the lidar's count) goes into the same
  tracker as the lidar's scans, with the camera's lower view edge
  (`camera_tracking.fov_down`) for that scan in place of the lidar's
  (`ScanSource`). The camera sees what is close in front and below the lidar's view, which
  the lidar tracks only predict; an object both sensors see is one track, kept up to date by
  either. The camera's scans start and update tracks but drop none: it looks forward only,
  and an object beside the drone is not gone because the camera does not see it (the lidar's
  scans drop lost tracks, `coast_time` / `hidden_coast_time`). A scan older than a track's last
  update does not move it back. This replaced a second tracker of the camera's own: an object
  both sensors saw had two tracks, each confirmed moving on its own (a person walking from
  the camera's view into the lidar's had to be confirmed again), published twice unless their
  boxes were within 0.3 m. Points of either sensor inside a moving object's box (plus
  `extra_clouds_margin`, 0.2 m) are not mapped; the rest of the camera cloud goes to
  `/static_points` with the lidar scans.

## Flying objects

A moving object's box is taken down to the ground by everyone who uses it, because the lidar
often sees only the top of a person far off. An object that flies would then be a wall from
the ground up. The tracker calls a track `floating` (published in the message) once
`tracker.floating_confirm` (3) scans in a row showed empty space under it:

- its bottom is at least `floating_clearance` (1 m) above `ground_z` (0);
- its bottom is at least `view_margin` (0.3 m) above the lower edge of the lidar's view at its
  distance. A person whose legs are below the view ends exactly at that edge: such a scan
  cannot tell, and leaves the flag as it is;
- no point of the scan lies under its footprint between that edge and its bottom.

As many scans in a row with something under it, or with the bottom too low, clear the flag.
It used to take one, and a stray point under the flying ball made its box a column to the
ground for that scan: the dodge then took the ball for something it could only go over.
Floating boxes keep their own height, so the planner may route under them, with the usual
margins.

**A floating object that travels far is moving.** A floating track that has moved at least
`floating_min_displacement` (1.5 m) from where it was first seen, at `min_speed` or more, and
is no larger than `floating_max_size` (1.2 m) across, votes moving without the free-space and
structure tests. A ball swinging back and forth through the same space was mapped as static
until it was called moving. Its later passes then ran through its own trail, which failed
both tests, so it was never tracked again. In the dynamic worlds of `sim/bench`, close balls
had no box in 622 of 1128 close samples, and every ball contact happened while the ball was
untracked. Nothing static drifts 1.5 m, and a wall is not floating (its lower part is in view
under it). People and other objects on the ground still need the free-space test.

In `mixed_field`, crossing the line of the flying ball (0.7 m across, at 2.2 m) with goals at
1.2 m, one SITL run each: with its box a column to the ground the leg took 52 s, 30 blocked
paths, and the closest pass to the ball was 0.25 m; with the flag (278 of the 298 messages
near it floating) 46 s, 16 blocked paths, closest pass 1.08 m. (Those passes were measured
with the ball 0.24 m too high: the drone's frame starts at the x500's base_link as spawned.)

## Who uses the moving objects

Each scan, the node publishes the moving objects on `dynamic_obstacles` (position,
velocity, size, and the box covering where the object was over the last 2 s), then the
static scan:

- **map_server** clears each object's box and trail from the map (what was mapped of it
  before it was recognised).
- **planner_server** and **controller_server** add each object to their collision world:
  its box plus `margin`, where it will be while the vehicle may be at each point (within
  `dynamic_obstacles.prediction_time`, 2 s), reaching down to the ground unless it is
  floating (above): the planner plans around where it is going, the controller's path check
  brakes before it and the navigator replans.
- **behavior_server** waits for them to leave (the `Wait` recovery).
- **controller_server** also moves out of the way (aside, down or up) of one that comes at the vehicle itself
  (the [dodge](../uav_controller_server/README.md#avoiding-what-comes-at-the-vehicle)).

`~/markers` shows the tracked boxes in RViz (grey) and the moving ones (orange, with their
velocity).

## Measured

In `recovery_course` (a person-sized box circling at 0.9 m/s across the way to the barrier,
three goals there and back), closest approach of the walker's box to the drone's centre:

| | Closest approach | Walker voxels left in the map | Moving objects tracked |
|-|-|-|-|
| `perception:=false` | 0.40 m | 33 | — |
| first perception build | 0.0–1.1 m over 5 runs | 9–21 | 4–12 per run |
| with partial views, blind-zone coasting, growing boxes and the dodge | 0.88–1.83 m over 3 runs | 5–18 | 2–4 per run |

The controller braked for the walker 2–5 times and rose out of its way 2–4 times per run. On
the static obstacle course the perception reported no moving object at all, over a whole
tour. For `mixed_field`, see the [navigator](../uav_navigator/README.md#measured).

## Health

`perception: perception` on `/diagnostics` turns WARN with no scan for 1 s, or no map yet
(nothing can be confirmed moving). It reports the moving objects, tracked clusters, points
removed per scan and processing time, and the camera tracker's moving objects and how many
camera-only ones went out.

## Known issues

- **Below the lidar:** the simulated lidar sees 52° down (a Mid-360 upside down under the
  frame), so a person stays in its view right up to the drone. With a narrower lidar (a
  16-channel ±15° one 2.3 m up: a person closer than about 2 m is under it), set
  `tracker.fov_down` to its lower edge: a track whose object is under the view coasts on
  its last velocity while predicted there (`hidden_coast_time`, 8 s at most).
- **Close passes:** a walker crossing the drone's way still came within 0.28 m once in
  `mixed_field`.
- **Large moving objects** (a turning bar, a sliding door) are wider than 2.5 m and are
  mapped, not tracked; the controller
  [steps out of their way](../uav_controller_server/README.md#avoiding-what-comes-at-the-vehicle).
