# pilotaro_easyfleet

An [EasyFleet](https://github.com/EasyNavigation/EasyFleet) drone flown by the
[pilotaro](https://github.com/juanscelyg/pilotaro) autopilot. The drone offers three
capabilities (flight, navigation, imaging), and a mission calls them to photograph the victims
of a disaster scenario in Gazebo.

The example mission runs the pilotaro x500 in `disaster_nathan_benderson_park_world`
([disaster_world](https://github.com/juanscelyg/disaster_world)): it takes off, flies over
four victims, takes a picture of each one with the downward camera, comes back and lands.

| Folder | Package |
| --- | --- |
| [`pilotaro_easyfleet/`](pilotaro_easyfleet/README.md) | Capabilities, behavior trees, drone and mission BT nodes, launch files. |
| [`pilotaro_easyfleet_interfaces/`](pilotaro_easyfleet_interfaces) | `Flight` and `Imaging` actions. |
| [`thirdparty.repos`](thirdparty.repos) | The other sources it needs: pilotaro, disaster_world and EasyFleet. |
| [`LICENSE`](LICENSE) | Apache License 2.0. |

## Requirements

- ROS 2 Rolling (`ros-rolling-desktop`) and the Gazebo version paired with it
  (`ros-rolling-ros-gz`). The sources of `thirdparty.repos` are their `rolling` branches.
- Build tools: `sudo apt install python3-vcstool python3-colcon-common-extensions python3-rosdep`
- An internet connection the first time: the world and the x500 download their models from
  Gazebo Fuel (they are cached in `~/.gz/fuel` afterwards).

## Setup

The commands below use `~/fleet_ws` as the workspace; any folder works.

1. Create the workspace and put this folder (`pilotaro_easyfleet`, with both packages and
   `thirdparty.repos`) in its `src`:

   ```bash
   mkdir -p ~/fleet_ws/src
   cp -r /path/to/pilotaro_easyfleet ~/fleet_ws/src/
   cd ~/fleet_ws
   ```

2. Download pilotaro, the disaster worlds, EasyFleet and EasyNav:

   ```bash
   vcs import src < src/pilotaro_easyfleet/thirdparty.repos
   ```

   This creates `src/pilotaro`, `src/disaster_world` and, in `src/ThirdParty`, `EasyFleet`,
   `EasyNavigation`, `easynav_plugins`, `NavMap` and `yaets`.

3. Install the system dependencies. Only the packages that are used are listed: EasyFleet and
   easynav_plugins contain packages that this example does not need.

   ```bash
   source /opt/ros/rolling/setup.bash
   sudo rosdep init   # only once per computer; skip it if it says it is already initialized
   rosdep update
   rosdep install -y --ignore-src --from-paths \
     src/pilotaro_easyfleet src/pilotaro src/disaster_world \
     src/ThirdParty/EasyFleet/easyfleet_core src/ThirdParty/EasyFleet/easyfleet_interfaces \
     src/ThirdParty/EasyFleet/easyfleet_bt_nodes src/ThirdParty/EasyFleet/easyfleet_tools \
     src/ThirdParty/EasyNavigation src/ThirdParty/yaets \
     src/ThirdParty/easynav_plugins/common/easynav_simple_common \
     src/ThirdParty/easynav_plugins/maps_managers/easynav_navmap_maps_manager \
     src/ThirdParty/easynav_plugins/planners/easynav_navmap_planner \
     src/ThirdParty/easynav_plugins/controllers/easynav_mpc_controller \
     src/ThirdParty/NavMap/navmap_core src/ThirdParty/NavMap/navmap_ros \
     src/ThirdParty/NavMap/navmap_ros_interfaces src/ThirdParty/NavMap/navmap_tools
   ```

4. Build. `--packages-up-to` builds pilotaro_easyfleet and everything it depends on, EasyNav
   and its NavMap plugins included, and skips the rest:

   ```bash
   colcon build --symlink-install --packages-up-to pilotaro_easyfleet
   ```

   It ends with `Summary: 36 packages finished`.

## Run the mission

Use three terminals. In each one, start from the workspace root and source it:

```bash
cd ~/fleet_ws
source install/setup.bash
```

**Terminal 1: simulation.** Gazebo with the disaster world and the pilotaro x500 at
(-120, 950), in its `x500` namespace. `headless:=true` runs it without the Gazebo window,
which is lighter.

```bash
ros2 launch pilotaro_gazebo disaster.launch.py
```

The first launch can take a few minutes while the models download. Wait until the drone is
ready: `ros2 topic echo /x500/mode --once` prints `data: DISARMED`.

**Terminal 2: drone capabilities.** The `flight`, `navigation` and `imaging` actions under
`/x500`. The pictures are saved in `pilotaro_photos/` inside the folder you launch it from,
here `~/fleet_ws/pilotaro_photos`.

```bash
ros2 launch pilotaro_easyfleet drone_capabilities.launch.py
```

To save them somewhere else, add `output_dir:=/absolute/path`.

**Terminal 3: mission.**

```bash
ros2 launch pilotaro_easyfleet mission.launch.py
```

It takes about 6 minutes. Each step is printed as it ends, and the last line is:

```text
[pilotaro_mission]: Mission finished: SUCCESS
```

The drone is back at the start point, `DISARMED`, and the pictures are in
`~/fleet_ws/pilotaro_photos`:

```text
1_rescue_randy_2_8m_camera_down_<time>.png
2_rescue_randy_sitting_5_15m_camera_down_<time>.png
3_rescue_randy_25m_camera_down_<time>.png
4_rescue_randy_3_40m_camera_down_<time>.png
```

To run it again, keep terminals 1 and 2 running and launch the mission again.

## Run the mission with EasyNav

A different mission, at low altitude, with EasyNav as the navigation backend: the drone flies
through the town at 10 m over the ground, EasyNav plans the route on a NavMap and avoids the
buildings that the Ouster OS1-32 lidar of the x500 sees, and pilotaro flies it in OFFBOARD
mode with velocity setpoints. The drone only climbs to 50 m over each victim to take its
picture, comes down to 10 m and goes on. Terminal 1 is the same; terminals 2 and 3 change:

```bash
# Terminal 2
ros2 launch pilotaro_easyfleet drone_capabilities_easynav.launch.py
# Terminal 3
ros2 launch pilotaro_easyfleet mission.launch.py \
  mission_tree:=$(ros2 pkg prefix pilotaro_easyfleet)/share/pilotaro_easyfleet/behavior_trees/disaster_photo_mission_easynav.xml
```

Another cruise altitude: `drone_capabilities_easynav.launch.py cruise_altitude:=20.0`
(absolute z; the ground of the town is at 4.6). It takes about 7 minutes. The pictures are named `<n>_<victim>_50m_camera_down_<time>.png`. The low altitude mission is
in
[`capabilities_easynav_params.yaml`](pilotaro_easyfleet/config/x500/capabilities_easynav_params.yaml)
and EasyNav in
[`easynav_params.yaml`](pilotaro_easyfleet/config/x500/easynav_params.yaml); the
[package README](pilotaro_easyfleet/README.md#navigation-with-easynav-option-b) explains
how it is connected to pilotaro.

### What the EasyNav navigation looks like

A run of this mission in simulation with the MPC controller of EasyNav (it ended with the four
pictures, in about 7 minutes). The chase camera
clips show the phase, the height over the ground and the speed, and a minimap with what the
lidar has seen (obstacles), the route EasyNav planned and the track flown.

| Whole flight from above | |
| --- | --- |
| ![Top view of the whole flight](docs/easynav/top_map.gif) | The obstacle map grows with what the lidar sees; the dashed line is the route that EasyNav plans, and the drone goes around the buildings at 10 m. |

| Take-off and first transit at 10 m | Going around a building block |
| --- | --- |
| ![Take-off](docs/easynav/1_despegue.gif) | ![Going around a block](docs/easynav/2_esquiva_bloque.gif) |
| **Climb to 50 m for a picture, then back down** | **Between buildings** |
| ![Picture at 50 m](docs/easynav/3_foto_50m.gif) | ![Between buildings](docs/easynav/4_entre_edificios.gif) |
| **Back home and landing** | |
| ![Landing](docs/easynav/5_aterrizaje.gif) | |

## Use the capabilities by hand

With terminals 1 and 2 running, each capability is an action that can be called directly:

```bash
ros2 action send_goal /x500/flight pilotaro_easyfleet_interfaces/action/Flight "{command: takeoff}"
ros2 action send_goal /x500/navigation easyfleet_interfaces/action/Navigation \
  "{parameters_json: '{\"goal_id\": \"rescue_randy\"}'}"
ros2 action send_goal /x500/imaging pilotaro_easyfleet_interfaces/action/Imaging \
  "{camera: camera_down, label: test}"
ros2 action send_goal /x500/navigation easyfleet_interfaces/action/Navigation \
  "{parameters_json: '{\"goal_id\": \"home\"}'}"
ros2 action send_goal /x500/flight pilotaro_easyfleet_interfaces/action/Flight "{command: land}"
```

- Flight commands: `takeoff`, `land`, `loiter`, `arm`, `disarm`.
- Waypoints: `home`, `rescue_randy_2`, `rescue_randy_sitting_5`, `rescue_randy`,
  `rescue_randy_3`.
- Cameras: `camera_down`, `camera_front`.

`ros2 easyfleet fleet` lists the robots and their capabilities.

## Customize

| To change | Edit |
| --- | --- |
| The steps of the mission | [`pilotaro_easyfleet/behavior_trees/disaster_photo_mission.xml`](pilotaro_easyfleet/behavior_trees/disaster_photo_mission.xml) |
| Waypoints, cruise altitude, cameras | [`pilotaro_easyfleet/config/x500/capabilities_params.yaml`](pilotaro_easyfleet/config/x500/capabilities_params.yaml) |
| How each capability works | The trees in [`pilotaro_easyfleet/behavior_trees/`](pilotaro_easyfleet/behavior_trees) |

Waypoint z values are absolute heights in the odometry frame; at the start point the drone
rests at z ≈ 4.7. Built with `--symlink-install`, edits to these files only need the launch
restarted (terminal 2 for the capabilities, terminal 3 for the mission); otherwise run the
`colcon build` command again first.

The architecture, the BT nodes and the configuration are described in the
[pilotaro_easyfleet package README](pilotaro_easyfleet/README.md).

## Troubleshooting

| Problem | Cause and fix |
| --- | --- |
| `rosdep` wants to install `ros-rolling-easynav-*` packages | Their sources are in `src/ThirdParty`, so with `--ignore-src` it should not. Check that `vcs import` downloaded every repository of step 2. |
| `colcon build` fails in `easyfleet_easynav_*` or `easyfleet_navigation_manager` | A plain `colcon build` builds packages this example does not need. Use `--packages-up-to pilotaro_easyfleet`. |
| With EasyNav, `EasyNavTransit: EasyNav is not running in this namespace` | EasyNav did not start, or runs in another namespace. Use `drone_capabilities_easynav.launch.py`, which starts it in the robot namespace. |
| `vcs import` fails with `Permission denied (publickey)` | Your git configuration rewrites `https://github.com/` to SSH (`url.<...>.insteadOf`). Add an SSH key to GitHub or remove that rewrite. |
| Gazebo stays loading the first time | It is downloading the Fuel models; wait. Later launches use `~/.gz/fuel`. |
| The mission fails at the first step | The simulation was not ready yet. Wait for `DISARMED` on `/x500/mode` and launch the mission again. |
| `CallImaging` fails | The camera name must be `camera_down` or `camera_front`, as in `capabilities_params.yaml`. |
| Warning `[real_time] ... failed, running without it` | pilotaro could not get real-time priority. The simulation works anyway; see "Real time" in the pilotaro README to enable it. |
| The pictures are not in `~/fleet_ws/pilotaro_photos` | Terminal 2 was launched from another folder. Launch it from the workspace root or pass `output_dir:=`. |

## License

[Apache License 2.0](LICENSE), Copyright 2026 Juan S. Cely G. and Intelligent Robotics Lab, Universidad Rey Juan Carlos. The repositories in `thirdparty.repos`
keep their own licenses.
