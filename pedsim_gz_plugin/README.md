# pedsim_gz_plugin

Bridges `pedsim_simulator` to **Gazebo Sim Harmonic**. It provides two pieces that work together:

| Component | Type | What it does |
| --- | --- | --- |
| `pedsim_actor_spawner` | ROS 2 node (`src/PedsimActorSpawner.cpp`) | Creates one Gazebo `<actor>` per simulated agent, then exits. |
| `ActorPosesPlugin` | Gazebo Sim system plugin (`src/ActorPosesPlugin.cpp`) | Moves those actors so they follow the simulated agents every update. |

Both read `/pedsim_simulator/simulated_agents` ([pedsim_msgs/AgentStates](../pedsim_msgs/msg/AgentStates.msg)). Actors are named `agent_<id>`, using the `id` field of each agent state.

## Requirements

- Gazebo Sim Harmonic: `gz-sim8`, `gz-transport13`, `gz-msgs10`, `gz-math7`, `gz-common5`, `gz-plugin2`, `gz-cmake3`
- `ros_gz` / `ros_gz_sim` (for `gz_sim.launch.py`)
- `tinyxml2_vendor`

## Quick start

```bash
ros2 launch pedsim_gz_plugin pedsim_demo.launch.py
```

This launches, in order: the Gazebo world [`worlds/empty_world.sdf`](worlds/empty_world.sdf), a static `odom -> base_link` transform, `pedsim_simulator` with [`config/params.yaml`](config/params.yaml) and the `tb3_house_demo_crowd.xml` scenario, and the actor spawner.

> The demo does not start RViz or `pedsim_visualizer_node`. Launch `ros2 launch pedsim_visualizer visualizer_launch.py` separately if you want RViz markers.

## Using it in your own world

### 1. Add the poses plugin to your world

Without this plugin the actors are spawned but never move.

```xml
<world name="default">
  <plugin
      filename="ActorPosesPlugin"
      name="PedsimGazeboPlugin::ActorPosesPlugin">
  </plugin>
</world>
```

`filename` resolves through `GZ_SIM_SYSTEM_PLUGIN_PATH`, which this package's environment hooks extend when you source the workspace — see [`hooks/README.md`](hooks/README.md).

### 2. Run the spawner

```bash
ros2 run pedsim_gz_plugin pedsim_actor_spawner --ros-args -p world_name:=default
```

The spawner waits for the Gazebo entity-creation service `/world/<world_name>/create` to appear, then spawns the actors that are missing. Agents that fail to spawn are retried on the next `AgentStates` message. Once every agent in the message has an actor, the node logs a summary and shuts itself down.

#### Parameters

| Parameter | Type | Default | Description |
| --- | --- | --- | --- |
| `world_name` | string | `default` | Gazebo world name, used to build the `/world/<name>/create` service. Must match the `<world name="...">` in your SDF. |
| `create_service_wait_timeout_sec` | double | `30.0` | How long to wait for the creation service before giving up on this attempt. |
| `create_service_wait_poll_ms` | int | `250` | Polling interval while waiting for that service. |

## Meshes

The actor skin and `walk` animation come from [`models/`](models). `generate_model_sdf()` currently pins every agent to `stand.dae`, and the per-agent mesh selection (`walk.dae`, `walk-green.dae`, `walk-blue.dae`, `walk-red.dae`) is present but commented out in `src/PedsimActorSpawner.cpp`.

## Known limitations

- `ActorPosesPlugin` sets actor poses directly and skips updates while the simulation is paused. It does not scale the walk animation to the agent's speed.
- The spawner exits after the first fully-spawned batch, so agents created later in the run are not spawned. Restart the node if your scenario spawns agents dynamically.
