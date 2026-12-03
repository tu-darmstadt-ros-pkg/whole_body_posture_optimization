# whole_body_posture_optimization

`whole_body_planning_server` is a ROS 2 node that drives a tracked robot with flippers along a given
path over rough terrain. For each waypoint it optimizes the flipper posture on an ESDF map. It then
sends the flipper trajectory to a joint trajectory controller and the timed base path to a path
follower. It implements the whole-body posture optimization (WBPO) of:

> M. Oehler.
> *An Integrated Whole-Body Planning Framework for Locomotion in Challenging Terrain with Different
> Types of Tracked Robots.* Dissertation, Technische Universität Darmstadt, 2025.
> [doi:10.26083/tuprints-00028990](https://doi.org/10.26083/tuprints-00028990)

The flipper cost follows Sec. 5.1 of the dissertation. The planner was first published in:

> M. Oehler, S. Kohlbrecher, O. von Stryk.
> *Whole-Body Planning for Obstacle Traversal with Autonomous Mobile Ground Robots.*
> Advances in Service and Industrial Robotics (RAAD 2019), 2020.
> [doi:10.1007/978-3-030-19648-6_29](https://doi.org/10.1007/978-3-030-19648-6_29)

## How it works

* **Pose prediction.** For a given flipper posture, `sdf_contact_estimation` settles the robot on
  the ESDF and returns its pose, contacts, support polygon and force-angle stability.
* **Flipper optimization.** At every waypoint, NLopt's DIRECT searches the flipper angles globally,
  and Subplex refines both the global result and the previous posture. The cost combines stability,
  traction, chassis contact, roll, turning resistance, joint motion, tipping between waypoints and
  left-right symmetry.
* **Execution.** The postures are joined into one trajectory and timed at the joint and base
  velocity limits. With `continuous_planning`, the server plans up to `planning_horizon` ahead of
  the robot while it drives, and appends new goals to the running path.

[docs/method.md](docs/method.md) describes the method in detail, the configuration and all
deviations from the publications.

## Install

The packages require ROS 2 Jazzy and MoveIt 2. `whole_body_optimization.rosinstall` lists the
source dependencies. rosdep installs the rest.

```bash
cd ~/ros2_ws/src
git clone https://github.com/tu-darmstadt-ros-pkg/whole_body_posture_optimization.git
vcs import < whole_body_posture_optimization/whole_body_optimization.rosinstall
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to whole_body_planning_server --cmake-args -DCMAKE_BUILD_TYPE=Release
colcon test --packages-select whole_body_posture_optimization whole_body_planning_server
colcon test-result --verbose
```

## Run

The server needs the robot's URDF on `robot_description`, a voxblox ESDF layer, TF from the path
frame to `base_frame`, a `FollowJointTrajectory` controller for the flippers, and a nav2
`FollowPath` server on `/controller/follow_path` that follows timed paths. `launch/wbpo.launch.py`
starts the server with the Athena configuration and the SRDF publisher. The default Athena
configuration is `config/athena.yaml` with the overlay `config/athena_asterix.yaml`, which uses the
parameters of Oehler's Asterix configuration. `overlays:=''` runs `config/athena.yaml` alone.
[Configuration](docs/method.md#configuration) lists the launch arguments and the demos.

```bash
ros2 launch whole_body_planning_server wbpo.launch.py esdf_topic:=/esdf_map use_sim_time:=true
```

Send a path. The server computes the timing itself:

```bash
ros2 action send_goal /follow_path nav2_msgs/action/FollowPath "{path: {header: {frame_id: map},
  poses: [{pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}},
          {pose: {position: {x: 3.0, y: 0.0}, orientation: {w: 1.0}}}]}}"
```

| Interface | Type | Details |
| --- | --- | --- |
| `follow_path` (action) | `nav2_msgs/action/FollowPath` | Path to drive, at least one pose. Its frame is the planning frame |
| `esdf_map_in` (in) | `voxblox_msgs/Layer` | ESDF layer, subscribed by the `<node>_esdf_server` node and remapped by `esdf_topic` |
| `/joint_states` (in) | `sensor_msgs/JointState` | Flipper positions for the start state |
| TF (in) | | `base_frame` in the path frame |
| `robot_description`, `robot_description_semantic` (in) | `std_msgs/String` | URDF and an SRDF with the planning groups, see [Requirements](docs/method.md#requirements) |
| `/controller/follow_path` (action client) | `nav2_msgs/action/FollowPath` | Timed base path, densified to 0.05 m |
| `flipper_trajectory_controller/follow_joint_trajectory` (action client) | `control_msgs/action/FollowJointTrajectory` | Flipper trajectory. The action name is set by `joint_trajectory_action` |
| `~/markers` (out) | `visualization_msgs/MarkerArray` | Planned window with robot ghosts, support polygons and the hold reason, see [Markers](docs/method.md#markers) |

| Parameter | Athena | Details |
| --- | --- | --- |
| `base_frame` | `base_footprint_link` | Robot frame looked up in TF |
| `continuous_planning` | `true` | Plan waypoint by waypoint while driving. If `false`, plan the whole slice first |
| `planning_horizon` | 2.0 | Distance ahead of the robot up to which waypoints are planned, in m |
| `path_sampling_resolution` | 0.2 | Waypoint spacing of the resampled path, in m |
| `max_base_velocity`, `max_base_yaw_velocity` | 0.3, 0.6 | Base limits of the timing, in m/s and rad/s |
| `retry_time` | 10.0 | Time for which an infeasible waypoint is retried after the planned part ends, in s |
| `terrain_fill` | `true` | Fill unobserved terrain around the robot before each solve |
| `flipper_optimization.cost_parameters.*` | | Cost weights, see [Configuration](docs/method.md#configuration) |
| `publish_markers` | `true` | Build and publish the debug markers on `~/markers` |

## Benchmark

The method is part of the [rough terrain locomotion
benchmark](https://github.com/tu-darmstadt-ros-pkg/rough_terrain_locomotion_benchmark) as `wbpo`.
Its method file is `methods/wbpo.yaml` in the `benchmark_methods` package.
`benchmark_methods/launch/wbpo.launch.py` includes this package's `wbpo.launch.py` with
`config/athena.yaml`. On Athena it adds the `config/athena_asterix.yaml` overlay, on MARV the
`config/marv.yaml` overlay.
