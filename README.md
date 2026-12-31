# 3D Kinodynamic A* for UAVs

A ROS 2 (humble) simulation framework developed in group design project at Cranfield University used for CraneAero guidance and navigation system. The work involve waypoint-driven UAV navigation in 3D octoMap environments. It integrates 3D kinodynamic A* path planning, trajectory generation and RViz visualization, with supporting Gazebo, ArduPilot and Vicon integration in the lab.

The A* planner builds on [nav6d](https://github.com/ItsNotSoftware/nav6d). The upstream package and its [license](nav6d/LICENSE) are retained.

![3D planning and trajectory visualization in RViz](https://github.com/user-attachments/assets/8e807ef0-258c-40f2-87c9-3f51d3a1ccd5)

## Pipeline

```text
OctoMap ───────────────────────────────► nav6d (3D A*)
RViz waypoints ─► mission_manager ─────► nav6d
                                            │
                                            ▼
                                     Path pruning
                                            │
                                            ▼
                               Cubic Hermite trajectory
                                            │
                                            ▼
                                  RViz pose / TF replay
```

The bundled optimizer uses distance filtering, Ramer–Douglas–Peucker pruning and cubic Hermite smoothing with velocity/acceleration-aware segment timing (minimum-snap-style reference generation, not a numerical minimum-snap solver).

## Repository layout

| Directory | Purpose |
| --- | --- |
| [nav6d/](nav6d/) | C++ planner, controllers, launch and configuration |
| [nav6d_sim/](nav6d_sim/) | ROS 2 Python package: mission manager, trajectory generation and replay |
| [maps/](maps/) | Binary OctoMap snapshots |
| [iris_description/](iris_description/) | Iris URDF for visualization |
| [pathgazeobo-main/](pathgazeobo-main/) | Gazebo worlds, sensor models and OctoMap scripts |
| [ros2-vicon-bridge-main/](ros2-vicon-bridge-main/) | Vicon integration package |
| [config/](config/) · [docs/](docs/) | Example parameters and detailed procedures |
| [variants/](variants/) | Preserved alternative implementations, excluded from default colcon discovery |

## Run — RViz simulation SOP

### 1. Prepare and build the workspace

Use ROS 2 Humble with RViz2, OctoMap server, robot state publisher and the [3D Waypoint RViz2 plugin](https://github.com/castacks/3d-waypoint-rviz2-plugin). Install the plugin using its own instructions. Gazebo, ArduPilot and Vicon are optional for this RViz-only workflow.

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/siomnha/3D-Kiinodynamics-A-simulation-approach.git
# If already cloned, use the existing repository instead.

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
export REPO="$HOME/ros2_ws/src/3D-Kiinodynamics-A-simulation-approach"
rosdep install --from-paths "$REPO/nav6d" "$REPO/nav6d_sim" --ignore-src -r -y
colcon list
colcon build --packages-select nav6d nav6d_sim --symlink-install
source install/setup.bash
ros2 pkg executables nav6d_sim
```

The waypoint plugin must also be built or installed before launching it. If migrating an existing workspace, make sure there is only one active copy of each package (`nav6d` and `nav6d_sim`). The repository now provides both packages; no need to create a new package with `ros2 pkg create`.

In **each new terminal** below, source the environment and set the repository path (adjust it if you cloned elsewhere):

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export REPO="$HOME/ros2_ws/src/3D-Kiinodynamics-A-simulation-approach"
```

### 2. Start the nodes

**Terminal 1 — RViz and waypoint panel**

```bash
ros2 launch waypoint_rviz2_plugin rviz2.launch.py
```

**Terminal 2 — OctoMap server**

```bash
ros2 run octomap_server octomap_server_node --ros-args \
  -p octomap_path:="$REPO/maps/good_map.bt"
```

Replace `good_map.bt` with the snapshot intended for your mission.

**Terminal 3 — Iris robot model**

```bash
ros2 run robot_state_publisher robot_state_publisher \
  "$REPO/iris_description/urdf/iris.urdf"
```

**Terminal 4 — 3D A* planner**

```bash
ros2 run nav6d n6d_planner --ros-args \
  -p robot_radius:=2.0 -p inflated_radius:=1.2
```

**Terminal 5 — Integrated trajectory generation and replay**

```bash
ros2 run nav6d_sim nav_6d_optimize_traj --ros-args \
  -p v_ref:=1.2 -p a_ref:=0.8 \
  -p max_velocity:=2.0 -p max_acceleration:=1.5 \
  -p time_scale:=1.15 -p corner_time_gain:=0.35
```

**Terminal 6 — Mission manager**

```bash
ros2 run nav6d_sim mission_manager
```

**Terminal 7 — Dynamic TF bridge**

```bash
ros2 run nav6d_sim tf_bridge
```

**Terminal 8 — Initialize the simulated pose**

Once the planner, mission manager and TF bridge are running, publish an initial pose. The example position uses the original SOP's coordinates; choose a free, valid position for your loaded map.

```bash
ros2 topic pub --once /space_cobot/pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: -5.0, y: 0.5, z: 1.5}, orientation: {w: 1.0}}}"
```

Alternatively, the original static TF command may be used for an initial visualization check:

```bash
ros2 run tf2_ros static_transform_publisher -5 0.5 1.5 0 0 0 map base_link
```

Stop the static broadcaster before using the dynamic bridge. Static TF alone does not supply the planner's required `/space_cobot/pose` input. In Gazebo or Vicon workflows, use the actual pose source instead of simulated pose replay.

### 3. Configure planner clearance

Inspect the available parameters in another sourced terminal:

```bash
ros2 param list /n6d_planner
ros2 param get /n6d_planner robot_radius
ros2 param get /n6d_planner inflated_radius
```

The original example uses a 2.0 m robot radius and a 1.2 m additional inflation buffer. The bundled C++ planner reads these parameters at startup, so restart Terminal 4 with the selected values instead of relying on a live `ros2 param set`. These are example values, not vehicle-specific settings. For older planner variants that lack the inflation parameter, see [planner margin notes](docs/nav6d_planner_margin_patch.md) and [example YAML](config/nav6d_planner_params.example.yaml).

### 4. Configure RViz and publish waypoints

Set the fixed frame to `map` and add the following displays:

| Display | Topic / setting |
| --- | --- |
| Waypoint tools | Publish `/waypoints` |
| Path | `/nav6d/planner/path` |
| Path | `/planning/pruned_path` |
| Path | `/trajectory/reference` |
| MarkerArray | `/nav6d/planner/path_markers` |
| Map / point cloud | Available map visualization topic; use transient-local durability where required |
| Pose | `/nav6d/goal` |
| TF / RobotModel | `map → base_link` |

Publish the waypoint list after the map and initial pose are available. The mission manager dispatches each goal, and the planner and optimizer generate the visualized reference and replay pose.

### 5. Verify the pipeline

```bash
ros2 topic echo /octomap_full --once --qos-durability transient_local
ros2 topic echo /waypoints --once
ros2 topic echo /nav6d/goal --once
ros2 topic echo /nav6d/planner/path --once
ros2 topic echo /planning/pruned_path --once
ros2 topic echo /trajectory/reference --once
ros2 topic hz /space_cobot/pose
```

For volatile topics, start the echo command before publishing or republish the waypoint list if needed.

### Optional visualization modes

The integrated optimizer already publishes the replay pose and state. Do not run the legacy sampler or raw-path follower alongside it on the same topics. To test a generated reference independently, stop the integrated optimizer and run:

```bash
# Separate terminals
ros2 run nav6d_sim trajectory_mode_generator --ros-args -p mode:=circle
ros2 run nav6d_sim trajectory_sampler
```

Supported modes: `hover`, `line`, `circle`, `figure8`, `helix`.

For raw A* path replay as an alternative to the optimizer/sampler:

```bash
ros2 run nav6d_sim path_follower
```

### Troubleshooting

If an executable cannot be found, verify the package list, build and source:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon list
colcon build --packages-select nav6d nav6d_sim --symlink-install
source install/setup.bash
ros2 pkg executables nav6d_sim
```

If stale package build artifacts remain, remove only the affected package's build/install directories (for an isolated install layout) and rebuild:

```bash
rm -rf build/nav6d_sim install/nav6d_sim
colcon build --packages-select nav6d_sim --symlink-install
source install/setup.bash
```

## Additional runbooks

- [Gazebo and static OctoMap pipeline](docs/static_bt_gazebo_test_pipeline.md)
- [Online map and replanning integration notes](docs/online_merge_strategy.md)
- [Architecture and trajectory tuning notes](docs/architecture-and-tuning.md)
- [Alternative Vicon + MAVROS runbook](variants/nav6d_node/REAL_WORLD_RUN_COMMANDS.md) — experimental; see [variant status](variants/README.md).
- [All technical documentation](docs/)

## Limitations

This is a research and simulation stack. Planner-side occupancy inflation does not guarantee that the subsequent pruned or smoothed trajectory is collision-free. The current replay publishes pose samples, not a validated dynamically feasible control trajectory. Real flight requires separate validation of localization, frame alignment, collision checking and controller behavior.
