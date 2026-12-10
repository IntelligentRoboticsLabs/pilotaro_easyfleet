# pilotaro_easyfleet

[EasyFleet](../../ThirdParty/EasyFleet) capabilities for a drone flown by the
[pilotaro](../../pilotaro) autopilot, each one implemented as a behavior tree
(BehaviorTree.CPP). It follows the pattern of `easyfleet_easynav_deployment` (in
`ThirdParty/easyfleet_example_deployments`): a capability is an action server that, for each
goal, builds and runs a BT whose nodes are plugins loaded by path.

The navigation has two backends, each one with its own launch file:

- Option A, direct (`drone_capabilities.launch.py`): 3D position setpoints sent to pilotaro.
- Option B, EasyNav (`drone_capabilities_easynav.launch.py`): EasyNav plans and controls the
  transit on the plane of the cruise altitude and pilotaro flies it in OFFBOARD mode with
  velocity setpoints. See [Navigation with EasyNav](#navigation-with-easynav-option-b).

## Quick start

```bash
colcon build --packages-up-to pilotaro_easyfleet
source install/setup.bash

# 1. Simulation: disaster world + pilotaro x500 at (-120, 950)
ros2 launch pilotaro_gazebo disaster.launch.py            # headless:=true without GUI
# 2. Drone capabilities (flight, navigation, imaging) in /x500
ros2 launch pilotaro_easyfleet drone_capabilities.launch.py output_dir:=$PWD/pilotaro_photos
#    or, with EasyNav as the navigation backend (option B):
ros2 launch pilotaro_easyfleet drone_capabilities_easynav.launch.py output_dir:=$PWD/pilotaro_photos
# 3. Mission: a tree that calls the capabilities
ros2 launch pilotaro_easyfleet mission.launch.py
```

To see the fleet: `ros2 easyfleet fleet` (or `ros2 easyfleet watch`).

The capabilities can also be called by hand:

```bash
ros2 action send_goal /x500/flight pilotaro_easyfleet_interfaces/action/Flight "{command: takeoff}"
ros2 action send_goal /x500/navigation easyfleet_interfaces/action/Navigation \
  "{parameters_json: '{\"goal_id\": \"rescue_randy\"}'}"
ros2 action send_goal /x500/imaging pilotaro_easyfleet_interfaces/action/Imaging \
  "{camera: camera_down, label: test}"
ros2 action send_goal /x500/flight pilotaro_easyfleet_interfaces/action/Flight "{command: land}"
```

## Architecture

```text
mission.launch.py                       drone_capabilities.launch.py (namespace x500)
pilotaro_mission_node                   pilotaro_robot_node
 └ disaster_photo_mission.xml            ├ flight      (Flight.action)     ─┐  each goal runs
    CallFlight ───────── action ──────▶  ├ navigation  (Navigation.action) ─┤  a BT built with
    CallNavigation ───── action ──────▶  └ imaging     (Imaging.action)    ─┘  the drone nodes
    CallImaging ──────── action ──────▶                                         │ (DroneLink)
                                                  Trigger services, offboard/pose,
                                                  odometry, mode, navsat, <camera>/image
                                                                                ▼
                                                                       pilotaro (/x500)
```

- The namespace of the capabilities process is the robot id for EasyFleet and matches the
  `robot_name` of pilotaro, so every connection to the autopilot uses relative names.
- The capabilities are advertised on `/capabilities` with the descriptions in
  [config/x500/](config/x500) (`flight.json`, `navigation.json`, `imaging.json`).

### Capabilities

| Capability | Action | Goal | Tree(s) |
| --- | --- | --- | --- |
| `flight` | `pilotaro_easyfleet_interfaces/Flight` | `command`: takeoff, land, loiter, arm, disarm | `flight_<command>.xml` |
| `navigation` | `easyfleet_interfaces/Navigation` | `parameters_json: {"goal_id": ...}` (named waypoint) or `target_pose` | `navigate.xml` |
| `imaging` | `pilotaro_easyfleet_interfaces/Imaging` | `camera`, `label` → `image_path`, `pose`, `fix` | `take_picture.xml` |

`navigation` uses the standard EasyFleet action, so the `CallNavigation` of
`easyfleet_bt_nodes` works unchanged. Unlike the EasyNav backend of EasyFleet, it honours z with
both options.

### Drone BT nodes (`libpilotaro_drone_bt_nodes.so`)

| Node | What it does |
| --- | --- |
| `Arm`, `Disarm` | `arming` service. Nothing to do if the drone is already in that state (the service toggles). |
| `Takeoff`, `Land`, `Loiter`, `Offboard` | `Trigger` service of the same name (`landing` for `Land`). |
| `IsMode`, `WaitForMode` | Check / wait for the autopilot mode (`mode="LOITER\|OFFBOARD"`). |
| `FlyTo` | Sends `goal` as setpoint until it is held (`tolerance`, `max_speed`). Enters offboard by itself. `use_goal_xy="false"` keeps the current xy and `altitude` replaces the z. |
| `TakePicture` | Saves as PNG the first image of `camera` newer than its start. Outputs `image_path`, `pose`, `fix`. |

`EasyNavTransit` is in its own plugin, `libpilotaro_easynav_bt_nodes.so`, loaded only by
`drone_capabilities_easynav.launch.py`:

| Node | What it does |
| --- | --- |
| `EasyNavTransit` | Sends the xy of `goal` to EasyNav (GoalManagerClient, frame `frame_id`, default the odometry frame) and turns its `cmd_vel` (body frame unicycle) into `offboard/twist` (world frame), holding `altitude` with a vertical velocity (`altitude_gain`, `max_vertical_speed`). Enters offboard by itself. SUCCESS when EasyNav finishes the goal; on halt it cancels it. |

The nodes take the `DroneLink` from the blackboard (`drone`). They do not spin: the capability
spins its internal node and ticks the tree from the same thread.

### Mission BT nodes (`libpilotaro_mission_bt_nodes.so`)

`CallFlight` (`command`) and `CallImaging` (`camera`, `label`, output `image_path`), built on
the `CallCapability` of `easyfleet_bt_nodes`, like its `CallNavigation`. EasyFleet has no tree
runner; `pilotaro_mission_node` loads `mission_tree` with the `bt_plugins` and puts `robot` on
the blackboard.

## Configuration

- [config/x500/capabilities_params.yaml](config/x500/capabilities_params.yaml): trees of each
  capability (paths relative to the `share` folder of the package), cameras (`camera_down`,
  `camera_front` of the pilotaro x500), waypoints and cruise altitude. The z values are
  absolute, in the odometry frame; in the disaster world the x500 rests at z ≈ 4.67 at the
  start point.
- `bt_plugins` and `imaging.output_dir` are set by the launch files (they depend on install
  or user paths).

## Navigation with EasyNav (option B)

`drone_capabilities_easynav.launch.py` starts the same capabilities with
`navigation.tree: behavior_trees/navigate_easynav.xml` and the low altitude mission of
[config/x500/capabilities_easynav_params.yaml](config/x500/capabilities_easynav_params.yaml),
plus EasyNav (`easynav_system system_main`) in the robot namespace with
[config/x500/easynav_params.yaml](config/x500/easynav_params.yaml). The drone flies through the
town at 10 m over the ground (z = 14.6) and only climbs to 50 m (z = 54.6) over each victim to
take its picture: run it with `behavior_trees/disaster_photo_mission_easynav.xml`.

```text
navigate_easynav.xml: FlyTo to cruise ─▶ EasyNavTransit ─▶ FlyTo to the waypoint ─▶ Loiter
  (climb or descend in place)  │  ▲                          (50 m over the victim)
                   easynav_control    │  │ cmd_vel (vx, wz, body frame)
                   (goal x500/odom)   ▼  │
                                  EasyNav (/x500)                 offboard/twist (world frame,
                                  sensors: odometry ──▶ robot_pose   vz holds the altitude)
                                           os1/points (Ouster)    ──────────────────▶ pilotaro
                                  NavMapMapsManager (ObstaclesFilter, InflationFilter),
                                  NavMap AStarPlanner, MPCController
```

- Localization: the ground truth odometry of the drone goes straight into `robot_pose`
  through an odometry sensor of EasyNav; there is no localizer plugin. EasyNav's map frame
  is the odometry frame (`x500/odom`), so goals and odometry need no conversion.
- Map: a NavMap that is a horizontal plane `plane_clearance` (2.5 m) below the cruise
  altitude, 1 m triangles from (-180, 780) to (20, 1020). The launch makes it when it starts,
  with [scripts/make_plane_navmap.py](scripts/make_plane_navmap.py) (the plane as an
  organized cloud, meshed by navmap_tools' `pointcloud_to_navmap`, in the frame
  `<robot>/odom`), so the cruise altitude is set in one place: `navigation.cruise_altitude`
  of `capabilities_easynav_params.yaml`, or `cruise_altitude:=` of the launch. The map is kept
  in `~/.ros/pilotaro_easyfleet` (`$ROS_HOME`) as the package `pilotaro_easyfleet_maps` of an
  ament prefix of its own, which EasyNav's maps manager finds, and reused while the altitude
  does not change. Nothing about the buildings is known in advance.
- Obstacles: the `ObstaclesFilter` takes the Ouster OS1-32 cloud (`/x500/os1/points`, an
  ungrouped point sensor: the filter does not read grouped ones) and marks every point within
  40 m that rises above the plane, so (at 10 m over the ground) walls, roofs higher than 7.5 m, trees and the water
  towers are obstacles, and the ground and low roofs are not. They are remembered in log-odds
  (`memory`), and the `InflationFilter` inflates them: closer than `inscribed_radius` (1.2 m)
  is not traversable, and up to 5 m costs more. The A* replans at 2 Hz on that map.
- Controller: MPCController, a unicycle model (`motion_model: diff`, vx and wz) with a 2.5 s
  horizon (25 steps of 0.1 s). It models the lag of PX4 behind the velocity setpoint
  (`time_constant` 0.4 s, `latency` 0.1 s), slows down in curves (`max_lateral_acc`
  1.5 m/s²) and takes the Ouster points at the drone's height (from 0.5 m below to
  `robot_geometry.height` above) as constraints, with a 0.3 m margin. Its speed and
  acceleration limits are the `robot_limits` of `controller_node`. The goal tolerance is
  1 m and the yaw is free: the FlyTo after the transit sets it.
- With another robot name, change the `x500/` frames of `easynav_params.yaml`; the frame of
  the NavMap follows the `robot` argument of the launch.

## Sensors of the x500

Besides the IMU, barometer, magnetometer, GPS and the `camera_front` and `camera_down` cameras,
the x500 of pilotaro_description carries (xacro argument `perception`, true by default):

| Sensor | Model | Topics |
| --- | --- | --- |
| 3D lidar on top | Ouster OS1-32: 32 beams over 45°, 1024 points per turn, 10 Hz, 0.5-120 m, 447 g | `/x500/os1/points` (PointCloud2), `/x500/os1/scan` |
| RGB-D camera looking forward | Intel RealSense D435i: depth 87° at 424 x 240 and 15 Hz, 0.2-10 m; color 69° at 1280 x 720 and 15 Hz; IMU at 200 Hz; 72 g | `/x500/d435i/color/{image,camera_info}`, `/x500/d435i/depth/{image,camera_info,points}`, `/x500/d435i/imu` |

EasyNav uses only the lidar. The masses are in the vehicle parameters of pilotaro
(`pilotaro_description/config/x500.params.yaml`, 2.63 kg).

## License


[Apache License 2.0](../LICENSE), Copyright 2026 Juan S. Cely G. and Intelligent Robotics Lab, Universidad Rey Juan Carlos.
