# pilotaro_easyfleet

[EasyFleet](../../ThirdParty/EasyFleet) capabilities for a drone flown by the
[pilotaro](../../pilotaro) autopilot, each one implemented as a behavior tree
(BehaviorTree.CPP). It follows the pattern of `easyfleet_easynav_deployment` (in
`ThirdParty/easyfleet_example_deployments`): a capability is an action server that, for each
goal, builds and runs a BT whose nodes are plugins loaded by path.

Navigation is direct (option A): 3D position setpoints sent to pilotaro, without EasyNav. It
is ready to move to option B (EasyNav on the plane at a fixed altitude) by replacing the
transit node of the navigation tree.

## Quick start

```bash
colcon build --packages-up-to pilotaro_easyfleet
source install/setup.bash

# 1. Simulation: disaster world + pilotaro x500 at (-120, 950)
ros2 launch pilotaro_gazebo disaster.launch.py            # headless:=true without GUI
# 2. Drone capabilities (flight, navigation, imaging) in /x500
ros2 launch pilotaro_easyfleet drone_capabilities.launch.py output_dir:=$PWD/pilotaro_photos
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
`easyfleet_bt_nodes` works unchanged. Unlike the EasyNav backend, it honours z.

### Drone BT nodes (`libpilotaro_drone_bt_nodes.so`)

| Node | What it does |
| --- | --- |
| `Arm`, `Disarm` | `arming` service. Nothing to do if the drone is already in that state (the service toggles). |
| `Takeoff`, `Land`, `Loiter`, `Offboard` | `Trigger` service of the same name (`landing` for `Land`). |
| `IsMode`, `WaitForMode` | Check / wait for the autopilot mode (`mode="LOITER\|OFFBOARD"`). |
| `FlyTo` | Sends `goal` as setpoint until it is held (`tolerance`, `max_speed`). Enters offboard by itself. `use_goal_xy="false"` keeps the current xy and `altitude` replaces the z. |
| `TakePicture` | Saves as PNG the first image of `camera` newer than its start. Outputs `image_path`, `pose`, `fix`. |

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

## Moving to option B

The tree [behavior_trees/navigate.xml](behavior_trees/navigate.xml) is `climb → transit →
descend → Loiter`. To use EasyNav, replace the transit `FlyTo` with a node that sends the goal
to EasyNav (for example the `Navigate` of `easyfleet_easynav_navigation`) and an adapter that
turns its `cmd_vel` (body frame, unicycle) into `offboard/twist` (world frame) while holding
the altitude. The capabilities and the mission do not change.

## License

[Apache License 2.0](../LICENSE), Copyright 2026 Juan S. Cely G. and Intelligent Robotics Lab, Universidad Rey Juan Carlos.
