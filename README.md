# Pedestrian Simulator

<img src=pedsim_simulator/images/crowd1.png width=400/> | <img src=pedsim_simulator/images/costmap.png width=400/>

ROS 2 packages for a 2D pedestrian simulator based on the social force model of [Helbing et. al](http://arxiv.org/pdf/cond-mat/9805244.pdf). The implementation is based on an extended version of Christian Gloor's [libpedsim](http://pedsim.silmaril.org/) library which has been extended to include additional behaviors and activities. These packages are useful for robot navigation experiments with crowded scenes which are hard to acquire in practice.

## Features

- Individual walking using the social force model for very large crowds in real time
- Group walking using the extended social force model
- Individual static social agents
- Frozen agent detection and recovery (see [frozen agent solution](pedsim_simulator/frozen_agent_solution.md))
- Social activities simulation (queues, attractions, shopping)
- XML based scene design
- Visualization in RViz
- Spawning and driving the agents as actors in Gazebo Sim

## Requirements

These packages target **ROS 2 Jazzy** on Ubuntu 24.04, with **Gazebo Sim Harmonic** for the physics integration.

- ROS 2 Jazzy with the visualization stack (`rviz2`, `rviz_default_plugins`)
- Gazebo Sim Harmonic and `ros_gz`
- A C++17 compiler
- Qt5 and Boost

Everything below `ros_gz` is pulled in by `rosdep`. On Jazzy the Gazebo libraries come from the `gz_*_vendor` packages rather than a system Gazebo install:

| Library | Version on Jazzy | Provided by |
| --- | --- | --- |
| `gz-sim8` | 8.x | `ros-jazzy-gz-sim-vendor` |
| `gz-transport13` | 13.x | `ros-jazzy-gz-transport-vendor` |
| `gz-msgs10` | 10.x | `ros-jazzy-gz-msgs-vendor` |
| `gz-math7` | 7.x | `ros-jazzy-gz-math-vendor` |
| `gz-common5` | 5.x | `ros-jazzy-gz-common-vendor` |
| `gz-plugin2` | 2.x | `ros-jazzy-gz-plugin-vendor` |
| `gz-cmake3` | 3.x | `ros-jazzy-gz-cmake-vendor` |

## Installation

### 1. ROS 2 Jazzy

If you do not have it yet, follow the [official Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) (Ubuntu 24.04). Install `ros-jazzy-desktop` so RViz is included:

```bash
sudo apt install ros-jazzy-desktop
```

### 2. Gazebo Sim Harmonic

On Jazzy, Gazebo Harmonic is provided by the `gz_*_vendor` packages and comes in with `ros_gz`. You do **not** need to add the OSRF Gazebo apt repository:

```bash
sudo apt install ros-jazzy-ros-gz
```

Check that it worked — this should print `8.x`:

```bash
source /opt/ros/jazzy/setup.bash
gz sim --versions
```

### 3. Build tools

```bash
sudo apt install python3-rosdep python3-colcon-common-extensions git
sudo rosdep init   # skip this if you have run it before
rosdep update
```

### 4. Clone and build

The `libpedsim` core is vendored under `3rdparty/`, so a plain clone is enough — there are no submodules to initialise.

```bash
source /opt/ros/jazzy/setup.bash

mkdir -p ~/pedsim_ws/src && cd ~/pedsim_ws/src
git clone https://github.com/CardiffUniversityComputationalRobotics/pedsim_ros.git

cd ~/pedsim_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

`rosdep` pulls in the remaining dependencies declared by the packages: Qt5, Boost, `tf2_ros`, `tinyxml2_vendor` and the Gazebo vendor packages.

Source the workspace in **every** terminal you use below:

```bash
source ~/pedsim_ws/install/setup.bash
```

## Verify the installation

Three checks, smallest first. If one fails, the later ones will too, so work through them in order.

### 1. Simulator only (no GUI)

```bash
ros2 launch pedsim_simulator simulator_launch.py
```

In a second terminal:

```bash
source ~/pedsim_ws/install/setup.bash
ros2 topic list | grep pedsim
```

You should see the five simulator topics:

```
/pedsim_simulator/robot_position
/pedsim_simulator/simulated_agents
/pedsim_simulator/simulated_groups
/pedsim_simulator/simulated_walls
/pedsim_simulator/simulated_waypoints
```

The default scenario is `office-cubicles.xml`, which defines 14 agents, 11 waypoints and 20 obstacles. Confirm they are being simulated and moving:

```bash
# one message: 14 entries under agent_states, each with a pose and a twist
ros2 topic echo /pedsim_simulator/simulated_agents --once

# should settle around 25 Hz, matching the update_rate parameter
ros2 topic hz /pedsim_simulator/simulated_agents
```

If `pose` changes between messages and `social_state` reads `individual_moving`, the social force model is running.

### 2. With RViz

```bash
ros2 launch pedsim_simulator house_demo_launch.py use_rviz:=True
```

RViz opens with `pedsim_simulator/rviz/pedsim.rviz`. You should see the walls of the `tb3_house_demo_crowd` scenario and its 6 agents walking between waypoints. This also exercises `pedsim_visualizer` and the `TrackedPersons` display from `pedsim_rviz_plugin`.

### 3. With Gazebo Sim

```bash
ros2 launch pedsim_gz_plugin pedsim_demo.launch.py
```

The Gazebo window opens on an empty world and, after a couple of seconds, one actor per agent is spawned and starts moving. Press the play button if the simulation starts paused — `ActorPosesPlugin` does not update poses while paused.

Confirm the actors exist:

```bash
gz model --list        # expect agent_0, agent_1, ...
```

The spawner logs `Spawned all N PedSim actors ...` and then exits on purpose, which is not an error. This demo does not start RViz, so run `ros2 launch pedsim_visualizer visualizer_launch.py` separately if you want markers as well.

### Troubleshooting

| Symptom | Likely cause |
| --- | --- |
| `package 'pedsim_simulator' not found` | The workspace is not sourced in that terminal. |
| Gazebo opens but no actors appear | `pedsim_actor_spawner` is not running, or its `world_name` does not match `<world name="...">` in your SDF. |
| Actors appear but never move | `ActorPosesPlugin` is missing from the world file, or the simulation is paused. |
| `Failed to load plugin ActorPosesPlugin` | The workspace is not sourced, so `GZ_SIM_SYSTEM_PLUGIN_PATH` does not include `lib/pedsim_gz_plugin`. |
| RViz reports an unknown display | The config uses a display that is not ported — see the [plugin README](pedsim_rviz_plugin/README.md). |

## Packages

| Package | Contents |
| --- | --- |
| [`pedsim_simulator`](pedsim_simulator) | The simulator node, scenarios, maps and RViz configs |
| [`pedsim_gz_plugin`](pedsim_gz_plugin/README.md) | Gazebo Sim actor spawner and pose plugin |
| [`pedsim_visualizer`](pedsim_visualizer) | Converts simulator output into RViz markers and tracked persons/groups |
| [`pedsim_rviz_plugin`](pedsim_rviz_plugin/README.md) | RViz displays for tracked persons |
| [`pedsim_tf2`](pedsim_tf2) | Publishes a TF frame per agent |
| [`pedsim_msgs`](pedsim_msgs) / [`pedsim_srvs`](pedsim_srvs) | Message and service definitions |
| [`pedsim_utils`](pedsim_utils) | Shared helpers |
| `3rdparty/libpedsim` | The upstream social force model library |

## Usage instructions

**Note:** `/pedbot` is not available in this version.

### Simulate pedestrians

To start simulating people, use the launch file `simulator_launch.py` in the package `pedsim_simulator`. It starts a `/pedsim_simulator` node.

```bash
ros2 launch pedsim_simulator simulator_launch.py
```

To also start the visualizer and RViz, use `house_demo_launch.py` instead:

```bash
ros2 launch pedsim_simulator house_demo_launch.py use_rviz:=True
```

#### Launch arguments

`simulator_launch.py`:

- `namespace` (default: `""`) — top-level namespace.
- `scene_file` (default: `pedsim_simulator/scenarios/office-cubicles.xml`) — scenario to load.
- `config_file` (default: `pedsim_simulator/config/params.yaml`) — parameter file.
- `run_pedsim_tf2` (default: `False`) — also start `pedsim_tf2_node`.
- `use_sim_time` (default: `False`) — use `/clock` from Gazebo or another simulated time source.
- `seed` (default: `-1`) — seed of the crowd's random draws, where `-1` leaves them unseeded. `benchmark.launch.py` forwards its own `seed`.

`house_demo_launch.py` additionally accepts `frame_id` (default: `map`), `use_rviz` (default: `False`) and `rviz` (path to an RViz config, default `pedsim_simulator/rviz/pedsim.rviz`).

#### Published topics

- `/pedsim_simulator/simulated_agents` ([pedsim_msgs/AgentStates](pedsim_msgs/msg/AgentStates.msg))
- `/pedsim_simulator/simulated_groups` ([pedsim_msgs/AgentGroups](pedsim_msgs/msg/AgentGroups.msg))
- `/pedsim_simulator/simulated_walls` ([pedsim_msgs/LineObstacles](pedsim_msgs/msg/LineObstacles.msg))
- `/pedsim_simulator/simulated_waypoints` ([pedsim_msgs/Waypoints](pedsim_msgs/msg/Waypoints.msg))
- `/pedsim_simulator/robot_position` ([nav_msgs/Odometry](https://docs.ros.org/en/jazzy/p/nav_msgs/interfaces/msg/Odometry.html))

#### Subscribed topics

- `/tf` ([tf2_msgs/TFMessage](https://docs.ros.org/en/jazzy/p/tf2_msgs/interfaces/msg/TFMessage.html)) — used to track the robot pose in `base_frame_id`.

#### Services

- `/pedsim_simulator/pause_simulation` ([std_srvs/Empty](https://docs.ros.org/en/jazzy/p/std_srvs/interfaces/srv/Empty.html))
- `/pedsim_simulator/unpause_simulation` ([std_srvs/Empty](https://docs.ros.org/en/jazzy/p/std_srvs/interfaces/srv/Empty.html))

#### Parameters

Defaults below are the node's own defaults. The shipped [`config/params.yaml`](pedsim_simulator/config/params.yaml) overrides several of them (`base_frame_id`, `max_robot_speed`, `robot_radius`, `agent_radius`), and the launch files pass a `config_file` by default, so those values win unless you supply your own file.

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `scene_file` | string | `""` | Scenario file defining agents, waypoints and obstacles. See [scenario setup](docs/setup_scenario.md). Set by the launch files. |
| `odom_frame_id` | string | `odom` | Main reference frame for the position of the social agents. |
| `base_frame_id` | string | `base_footprint` | Robot frame that pedsim treats as the robot's position. |
| `groups_enabled` | bool | `true` | Simulate and publish group interactions. |
| `max_robot_speed` | double | `1.5` | Maximum robot velocity when the robot is driven by the social force model. |
| `update_rate` | double | `25.0` | Frequency (Hz) of the agent state update. Values `<= 0` fall back to `25.0`. |
| `simulation_factor` | double | `1.0` | Time factor between real time and simulated time. Negative values fall back to `1.0`. |
| `op_mode` | int | `1` | Robot control mode: `0` controlled, `1` teleoperation, `2` social drive. |
| `queue_size` | int | `10` | Queue size of the node's publishers. `0` means an infinite queue. |
| `robot_radius` | double | `0.35` | Radius used for the robot in the social force model. |
| `agent_radius` | double | `0.35` | Radius used for the social agents. |
| `force_social` | double | `10.0` | Magnitude of the force between social agents. |
| `obstacle_offset_x` | double | `0.0` | Position offset of walls and other obstacles on the x-axis. |
| `obstacle_offset_y` | double | `0.0` | Position offset of walls and other obstacles on the y-axis. |
| `detect_frozen_agents` | bool | `false` | Detect agents stuck in place (less than 0.25 m of movement in 2 s) and reassign them to a random waypoint. Each reassignment is logged as `Agent <id> is stuck and gets a new random waypoint`, so it can be counted per run. |
| `seed` | int | `-1` | Seed of every random draw of the crowd: random force, spread of agent groups, random waypoints and frozen-agent recovery. `-1` leaves them unseeded. |

### Spawn agents in Gazebo Sim

See the [`pedsim_gz_plugin` README](pedsim_gz_plugin/README.md) for the full setup. The short version — run the ready-made demo:

```bash
ros2 launch pedsim_gz_plugin pedsim_demo.launch.py
```

To wire it up yourself, start the spawner node, which creates one Gazebo actor per simulated agent:

```python
Node(
    package="pedsim_gz_plugin",
    executable="pedsim_actor_spawner",
    name="pedsim_actor_spawner",
    output="both",
)
```

and add the Actor Poses plugin to the `*.sdf` world you are using, so the actors follow the simulated agents (see [empty_world.sdf](pedsim_gz_plugin/worlds/empty_world.sdf)):

```xml
<plugin
      filename="ActorPosesPlugin"
      name="PedsimGazeboPlugin::ActorPosesPlugin">
</plugin>
```

### Visualize pedestrians

To visualize the social agents in RViz, run the node `pedsim_visualizer_node` from the package `pedsim_visualizer`:

```bash
ros2 launch pedsim_visualizer visualizer_launch.py
```

#### Parameters

- `frame_id` (string, default: `map`) — frame the markers are published in.
- `walls_resolution` (double, default: `1.0`, and the launch file passes `0.2`) — spacing of the points used to draw walls.

#### Published topics

- `/pedsim_visualizer/walls` ([visualization_msgs/Marker](https://docs.ros.org/en/jazzy/p/visualization_msgs/interfaces/msg/Marker.html))
- `/pedsim_visualizer/waypoints` ([visualization_msgs/MarkerArray](https://docs.ros.org/en/jazzy/p/visualization_msgs/interfaces/msg/MarkerArray.html))
- `/pedsim_visualizer/tracked_persons` ([pedsim_msgs/TrackedPersons](pedsim_msgs/msg/TrackedPersons.msg))
- `/pedsim_visualizer/tracked_groups` ([pedsim_msgs/TrackedGroups](pedsim_msgs/msg/TrackedGroups.msg))

#### Subscribed topics

- `/pedsim_simulator/simulated_agents` ([pedsim_msgs/AgentStates](pedsim_msgs/msg/AgentStates.msg))
- `/pedsim_simulator/simulated_groups` ([pedsim_msgs/AgentGroups](pedsim_msgs/msg/AgentGroups.msg))
- `/pedsim_simulator/simulated_walls` ([pedsim_msgs/LineObstacles](pedsim_msgs/msg/LineObstacles.msg))
- `/pedsim_simulator/simulated_waypoints` ([pedsim_msgs/Waypoints](pedsim_msgs/msg/Waypoints.msg))

### Publish a TF frame per agent

`pedsim_tf2_node` broadcasts a transform `map -> agent_<id>` for every simulated agent. Enable it from the simulator launch file with `run_pedsim_tf2:=True`, or run it directly:

```bash
ros2 run pedsim_tf2 pedsim_tf2_node
```

### Convert a scenario into an occupancy map

`pedsim_xml_to_occ_map` renders the obstacles of a scenario file into a `.pgm` / `.yaml` map pair:

```bash
ros2 run pedsim_simulator pedsim_xml_to_occ_map -i scenarios/office.xml -o maps/office -r 0.1
```

[`pedsim_xml_to_occ_map.sh`](pedsim_simulator/pedsim_xml_to_occ_map.sh) runs the conversion over a whole directory of scenarios.

## Licence

The core `libpedsim` is licensed under LGPL. The ROS integration and extensions are licensed under BSD.

## Developers

- Billy Okal
- Timm Linder

## Contributors

- Dizan Vasquez
- Sven Wehner
- Omar Islas
- Luigi Palmieri
- Steven A. Silva
- Samuel Millan-Norman

The package is a **work in progress** mainly used in research prototyping. Pull requests and/or issues are highly encouraged.

## Acknowledgements

These packages have been developed in part during the EU FP7 project [SPENCER](http://www.spencer.eu)
