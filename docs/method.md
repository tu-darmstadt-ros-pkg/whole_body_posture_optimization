# whole_body_posture_optimization in detail

Equation numbers refer to the RAAD 2019 paper. "Thesis" refers to Sec. 5.1 of M. Oehler's
dissertation, whose flipper objective this implementation follows
([tuprints.ulb.tu-darmstadt.de/28990](https://tuprints.ulb.tu-darmstadt.de/28990)).

The repository holds three packages. `whole_body_posture_optimization` is the posture optimizer
library with offline demo nodes. `whole_body_planning_server` plans and executes paths.
`whole_body_planning_plotting_utils` logs optimizer data to CSV.

## Method

1. **Path.** The server replaces the first pose of the goal path with the robot's pose from TF,
   drops the poses closer than `path_sampling_resolution` to it, and resamples and smooths the path
   at `path_sampling_resolution` with `Pathsmoother3D`. Each pose gives x, y and yaw. Height, roll
   and pitch come from the terrain.
2. **Start pose.** Each waypoint's pose prediction starts with the roll and pitch of the previous
   waypoint's result. The start is then raised by the largest gap so that none of the
   `surface_columns` (x, y pairs in the base frame under the main tracks) lies below the highest
   surface under it, searched from `max_step_up` above to `max_step_down` below. The raise never
   lowers the pose.
3. **Pose prediction.** `sdf_contact_estimation` settles the robot on the ESDF for a flipper posture
   and returns the pose, the contact points with their surface areas and normals, the support
   polygon and the force-angle stability of each polygon edge.
4. **Flipper optimization (thesis Eq. 5.2).** NLopt minimizes over the flipper angles within the
   joint limits. GN_DIRECT searches globally with 120 evaluations. LN_SBPLX then refines both the
   global result and the previous waypoint's posture with 40 evaluations each, and the lower cost
   wins. A posture whose prediction fails, whose robot falls over or whose settled pose moves more
   than `max_position_deviation` in x and y from the request costs the largest double. The cost of a
   settled posture is the weighted sum of
   * stability (Eq. 2 and 3, thesis Eq. 5.3 and 5.4): w(β) = a exp(b β + c) per support polygon
     edge, with β capped at `stability_nominal_value`, combined by a soft maximum,
   * traction (thesis Eq. 5.10): minus the track contact area weighted by the normal's z, capped at
     `track_contact_nominal_value`, skipping contacts without a normal,
   * chassis contact (thesis Eq. 5.14): the contact area of chassis and fragile links,
   * turning resistance (thesis Eq. 5.13): the yaw change since the previous waypoint times the area
     weighted mean of x² / |(x, y)| over the contacts in the base frame,
   * roll: the squared chassis roll,
   * movement (Eq. 4 and 5, thesis Eq. 5.5 and 5.6): a soft maximum over the joints of the
     Lorentzian of the change from the previous posture,
   * impact (thesis Eq. 5.15): the pitch towards the ground since the previous waypoint when the new
     centre of mass lies outside the previous support polygon,
   * transition (thesis Eq. 5.17): how far the previous centre of mass lies outside the new support
     polygon, in force-angle stability,
   * symmetry: the Lorentzian of the difference of each mirrored flipper pair,
   * position deviation: the x, y move of the settled pose beyond 0.02 m, and regularization towards
     a given solution, both off on Athena.
5. **Arm optimization.** A robot with an arm then shifts its centre of mass with the arm joints on
   the fixed contacts (paper Sec. 3.2 and 3.3). Athena and MARV have no arm and keep the flipper
   result.
6. **Feasibility.** A waypoint fails when every evaluated posture failed ("infeasible"), when the
   settled pose lies more than 0.1 m below the lowest surface under the surface columns while every
   column found one ("fell through"), when its stability is at most `stability_limit` ("unstable")
   or when it has no support polygon ("no posture").
7. **Trajectory.** The postures are joined by linear joint interpolation (`trajectory_planner:
   linear`) and the base pose is interpolated linearly and by slerp. A copy of MoveIt's iterative
   spline parameterization times the trajectory at the joint limits and at `max_base_velocity` and
   `max_base_yaw_velocity`, with the travelled distance and yaw as virtual joints.
8. **Execution.** The flipper trajectory goes to the `FollowJointTrajectory` controller. The base
   poses, densified to 0.05 m on a cubic Hermite curve and stamped from the trajectory's start time,
   go to `/controller/follow_path`.

**Continuous planning.** With `continuous_planning` true the server plans one waypoint at a time and
waits until the robot is within `planning_horizon` of it. Once the trajectory holds 4 waypoints and
`minimum_path_length` of travel, the server sends it, starting 0.1 s from now. Each further waypoint
is appended and timed together with the 2 timed waypoints before it, and the whole trajectory is
sent again, which replaces the running goals. When the robot has reached the end of the sent part
before the next one is ready, the start time is shifted so that the waiting waypoint is now. With
`continuous_planning` false the server plans the path up to `planning_horizon` in one go and sends
it.

**Path topic.** A `nav_msgs/Path` on `simple_path_goal` is planned like a goal with
`continuous_planning` false, without an action goal.

## Requirements

**Frames.** The path's frame is the planning frame. TF must give `base_frame` in it. The ESDF must
be in the same frame, set by the voxblox key `world_frame`. The SRDF's `world_virtual_joint`
connects the planning frame to the robot.

**ESDF.** A voxblox ESDF layer on `esdf_map_in` with `tsdf_voxel_size` and `tsdf_voxels_per_side` of
the map. The server waits for the first layer before it plans. Each message updates the map, and the
server reads it at 10 Hz between solves.

**Robot model.** The URDF on `robot_description` and an SRDF on `robot_description_semantic` with
the floating `world_virtual_joint`, a group of the optimized joints (`complete_robot_group`) and the
same group with the virtual joint (`complete_robot_with_world_group`).
`srdf_with_world_publisher.py` publishes `srdf_file` with `flipper_group_with_world` added.

**Robot configuration.** `shape_config` lists the sampled collision shapes of the robot for
`sdf_contact_estimation`: chassis as `body`, main tracks as `main_track` and flippers as `track`.
`config/athena_shape_config.yaml` and `config/marv_shape_config.yaml` cover Athena and MARV. A
flipper angle of 0 points the flipper along the chassis. The sign and range come from the URDF and
`joint_limits`.

**Joint states.** `/joint_states` gives the flipper positions of the start state.

**Controllers.** A `FollowJointTrajectory` server on `joint_trajectory_action` that accepts the
optimized joints, and a nav2 `FollowPath` server on `/controller/follow_path` that follows a path in
time by its stamps. The server checks only the joint controller before it sends.

**Path.** At least one pose. With continuous planning, a path with fewer than 4 poses after
resampling is sent to the follower directly, timed at the base limits.

## Behaviour

**Start.** With continuous planning, a goal that arrives before the first ESDF waits for it, with
the status "no map".

**End.** The goal succeeds when the follower reports success for the part that holds the last
waypoint.

**Cancel.** Cancelling stops both controllers and clears the markers.

**New goal.** A new goal preempts the running one, which is aborted. With continuous planning the
server stitches the new path onto the running one when both leave the planning horizon around the
robot within `path_stitching_tolerance` of each other and the last waypoint is not planned yet.
Otherwise it stops and plans the new path from the robot.

**Infeasible waypoints.** An infeasible waypoint is retried every 0.5 s with the newest map while
the robot drives the sent part, and for `retry_time` after that part ends. The goal is then aborted.

**Aborts.** The goal aborts and both controllers stop with the status
* `no plan`: the plan of the whole path failed, with `continuous_planning` false,
* `no posture`, `infeasible`, `fell through`, `unstable`: the waypoint failed, see [Method](#method)
  step 6,
* `no trajectory`, `no timing`: interpolation or timing failed,
* `no controller`: no joint trajectory controller is up,
* `too slow`: the extended trajectory would end in the past,
* `exec failed`: a controller rejected its goal,
* `follow failed`: the follower did not succeed,
* `deviation`: the robot left `execution_position_tolerance` or `execution_orientation_tolerance` of
  the planned pose, both 0 (off) on Athena.

**Disabled.** With `enabled` false the server sends the path timed at the base limits without
whole-body plan.

## Markers

`~/markers` shows the optimized waypoints in the robot model frame. Each message starts with a
DELETEALL. Markers are built only while `~/markers` has a subscriber. The server publishes the
planned window, the newest 20 waypoints with continuous planning, while a goal is active and one
DELETEALL when the goal succeeds, is cancelled or is preempted. While it holds during a goal it adds
the `status` namespace. An aborted goal leaves only the `status` namespace, naming why the robot
stopped.

* `ghost_<k>`: the robot at waypoint k, green when feasible, red when infeasible.
* `planned_path`: the optimized base positions, orange, a failed waypoint red.
* `reference_path`: the requested path, grey.
* `support_polygon`: the support polygon edges, red to green by force-angle stability.
* `contacts`: the contact points, yellow.
* `com`: the centre of mass and its projection to the ground, magenta.
* `failed_pose`: the requested pose of an infeasible waypoint, red arrow.
* `terrain_surface`: the ESDF zero level under the main tracks along the window, translucent blue,
  gaps where unknown.
* `terrain_no_surface`: red points 0.5 m below the base height where the known ESDF has no surface
  that close, above it when the base lies in solid.
* `status`: a red sphere above the robot with the hold reason. `no map` while waiting for the first
  map, or one of `no posture`, `infeasible`, `fell through` and `unstable` while an infeasible
  waypoint is retried. After an abort one of the [abort](#behaviour) statuses.

The server also publishes `preprocessed_path` and `goal_path` (`nav_msgs/Path`), `trajectory` and
`sparse_trajectory` (`moveit_msgs/DisplayTrajectory`), `execution/goal_state` and the deviations
`execution/position_deviation` and `execution/orientation_deviation`.

## Configuration

**Launch.** `whole_body_planning_server/launch/wbpo.launch.py` takes `params_file` (default
`config/athena.yaml`), `overlays` (parameter files applied after it, for MARV `config/marv.yaml`),
`srdf_file`, `shape_config` (see [Robot configuration](#requirements)), `esdf_topic` and
`use_sim_time`.

**Demos.** The demos need packages outside the rosinstall.
`whole_body_planning_server/launch/athena_sim_demo.launch.yaml` and
`athena_sim_rolling_demo.launch.yaml` run the server on the Athena Gazebo simulation and read the
voxblox config of `sdf_dp_flipper_planner`.
`whole_body_posture_optimization/launch/athena_path_demo.launch.yaml` and
`athena_manual_demo.launch.yaml` optimize postures offline on test terrains of
`sdf_contact_estimation`. They need `athena_description`, `sdf_contact_estimation_demo` and
`sdf_dp_flipper_planner`, the manual demo also `interactive_marker_pose_server`.

`config/athena.yaml` holds every node of the server process: the server, its voxblox ESDF node and
the MoveIt node. `config/marv.yaml` overlays it for MARV.

| Key | Unit | Athena | Meaning |
| --- | --- | --- | --- |
| `base_frame` | | `base_footprint_link` | Robot frame in TF |
| `enabled` | | `true` (default) | `false` drives the path without whole-body plan |
| `auto_start` | | `true` | Execute a plan right away. Otherwise `execute_planned_trajectory` starts it |
| `override_path_time` | | `true` | Stamp the goal path with the receive time |
| `continuous_planning` | | `true` | Plan waypoint by waypoint while driving |
| `planning_horizon` | m | 2.0 | How far ahead of the robot waypoints are planned, at most 0 plans the whole path |
| `minimum_path_length` | m | 0.3 | Travel the first sent part needs |
| `path_sampling_resolution` | m | 0.2 | Waypoint spacing |
| `path_stitching_tolerance` | m | 0.3 | Largest gap at which a new path is stitched onto the running one |
| `reverse_allowed` | | `false` | Let the smoother drive a path backwards |
| `ignore_goal_orientation` | | `false` | Let the smoother ignore the heading of the last pose |
| `execution_position_tolerance` | m | 0.0 | Abort beyond this deviation from the plan, 0 is off |
| `execution_orientation_tolerance` | rad | 0.0 | Abort beyond this deviation from the plan, 0 is off |
| `terrain_fill` | | `true` | Fill unobserved terrain around the robot, see [Modifications](#modifications-from-the-paper) |
| `retry_time` | s | 10.0 | Retry an infeasible waypoint this long after the sent part ends |
| `joint_trajectory_action` | | `flipper_trajectory_controller/follow_joint_trajectory` (default) | Flipper controller action |
| `publish_markers` | | `true` (default) | Build and publish `~/markers` |
| `surface_columns` | m | 6 pairs at x ±0.25, 0 and y ±0.105, MARV 4 pairs at the pivots, x ±0.256, y ±0.248 | Columns of the start height search |
| `max_step_up`, `max_step_down` | m | 0.3, 0.5 | Search range of the surface columns |
| `default_joint_state` | rad | 1.5708 (stowed), MARV -0.5 | Posture of a waypoint without previous waypoint |
| `joint_limits.<joint>` | rad | [-1.24, 1.5708], MARV [-1.22, 1.22] | Overrides the URDF limits |
| `stability_limit` | | 0.0 | Least force-angle stability of a feasible waypoint |
| `complete_robot_group`, `complete_robot_with_world_group` | | `flipper_group`, `flipper_group_with_world` | SRDF groups |
| `trajectory_planner` | | `linear` | Joint interpolation, or a MoveIt planner plugin name |
| `max_velocity_scaling_factor`, `max_acceleration_scaling_factor` | | 1.0, 1.0 | Scale of the joint limits in the timing |
| `max_base_velocity` | m/s | 0.3 | Base speed limit of the timing |
| `max_base_yaw_velocity` | rad/s | 0.6 | Base yaw rate limit of the timing |
| `flipper_optimization.joints` | | the four flipper joints | Optimized joints |
| `flipper_optimization.coupled_joints` | | none | Joints that follow an optimized joint |
| `flipper_optimization.mirrored_joints` | | fr, fl, br, bl | Left-right partner of each joint, for `symmetry_weight` |
| `flipper_optimization.solver` | | GN_DIRECT, 120 | Global NLopt algorithm and `maxeval` |
| `flipper_optimization.local_solver` | | LN_SBPLX, 40 | Local NLopt algorithm and `maxeval`, per seed |
| `flipper_optimization.custom_solver` | | off | Grid search before the global solver |
| `arm_optimization.enabled` | | `false` | Arm phase |

`sdf_contact_estimation` reads `max_iterations` 5, `iteration_contact_threshold` 0.025,
`final_contact_threshold` 0.05, `chassis_contact_threshold` 0.025 (MARV 0.05) and
`convexity_threshold` 0.2 from the same file. The ESDF node reads the voxblox keys,
`esdf_max_distance_m` 2.0 and `layer_queue_size` 100 among them.

Cost parameters, under `flipper_optimization.cost_parameters`:

| Key | Athena | Meaning |
| --- | --- | --- |
| `stability_weight` | 5.0 | Stability term weight |
| `stability_exp_parameters_a`, `_b`, `_c` | 14.0, -2.6, 0.3 | w(β) = a exp(b β + c), Table 1, thesis Eq. 5.3 and 5.4 |
| `stability_nominal_value` | 2.0 | Cap of β, 0 is no cap |
| `stability_temperature` | 0.01 | Soft maximum over the edges, 0 is the weakest edge, inf the mean |
| `track_contact_weight` | 8.0 | Traction term weight |
| `track_contact_nominal_value` | 0.2 | m², cap of the track contact area, 0 is no cap |
| `body_contact_weight` | 50.0 | Chassis contact term weight, MARV 100 |
| `roll_cost_weight` | 4.0 | Squared roll weight |
| `turning_resistance_weight` | 10.0 | Turning resistance weight |
| `movement_cost_weight` | 1.0 | Movement term weight |
| `movement_temperature` | 0.05 | Soft maximum over the joints, 0 is the maximum |
| `lorentzian_sigma` | 0.2 | rad, σ of Eq. 5 for movement, regularization and symmetry |
| `impact_weight` | 3.0 | Impact term weight |
| `transition_weight` | 15.0 | Transition term weight, 0 rejects such postures instead |
| `symmetry_weight` | 0.5 | Symmetry term weight |
| `max_position_deviation` | 0.1 | m, largest x, y move of the settled pose, 0 is off |
| `position_deviation_weight` | 0.0 | Position deviation term weight |
| `support_area_weight` | 0.0 | Support area reward of Eq. 9, as twice the signed shoelace area of the polygon |
| `regularization_weight` | 0.0 (default) | Pull towards a given solution. The server passes none |
| `num_pose_x_samples` | 1 | Pose samples along x for the CVaR, 1 is off |
| `sample_step_pose_x`, `pose_x_sigma`, `risk_level` | 0.01, 0.03, 0.8 | Spacing in m, σ in m and level α of the CVaR samples |

On a new robot, take `joint_limits` from the flipper range the controller allows,
`max_base_velocity` and `max_base_yaw_velocity` from what the follower drives, `surface_columns`
under the parts the robot rests on and `default_joint_state` from its usual driving posture. The
shape configuration should sample every link that can touch the ground.

## Modifications from the paper

* **Flipper objective.** The objective is the multi-objective cost of the thesis instead of Eq. 9.
  The flipper phase optimizes stability directly, so the support area reward of Eq. 9 is off.
* **Stability weight.** Eq. 3 prints w(x) = a e^(−bx+c). The code uses a exp(b β + c) with Table 1's
  b = −2.6, so the cost falls with β.
* **Stability.** β is capped at `stability_nominal_value`, so postures above it differ only in the
  other terms. The edges are combined by a soft maximum with `stability_temperature` instead of the
  mean of Eq. 2. 0.01 weighs the weakest edge, which decides a tip over.
* **Movement.** A soft maximum with `movement_temperature` replaces the sum of Eq. 4 and the maximum
  of thesis Eq. 5.5. 0.05 is close to the maximum.
* **Roll.** The roll term is the squared roll φ² instead of φ of thesis Eq. 5.16.
* **Turning resistance.** The sum runs over all contacts, chassis contacts included, instead of the
  track patches of thesis Eq. 5.12.
* **Traction.** The track contact area is capped at `track_contact_nominal_value`. A track contact
  whose normal points down (z below -0.5) or sideways (more than 0.7 along the base y axis) counts
  as chassis contact, since it is a flipper under a plate or a block beside a track.
* **Transition.** Thesis Eq. 5.17 rejects a posture whose support polygon drops the previous centre
  of mass. With `transition_weight` above 0 such a posture costs by how far instead, so a robot that
  must tip over an edge still gets a posture.
* **Symmetry.** A Lorentzian term pulls mirrored flippers to the same angle, so postures of nearly
  equal cost on symmetric terrain stay symmetric.
* **Settled pose.** A posture whose settled pose moved more than `max_position_deviation` in x and y
  is infeasible, since the robot would not be at the requested waypoint.
* **Local refinement.** LN_SBPLX refines the DIRECT result and the previous posture. The DIRECT grid
  rarely samples near the previous posture.
* **Start pose.** The papers estimate height, roll and pitch from the ground geometry and leave the
  start of that estimate open. Each prediction starts with the previous waypoint's roll and pitch on
  the highest surface under the surface columns. A level start settles perched on a thin block, and
  a start below a thin plate falls through an open stair.
* **Fell through.** A settled pose more than 0.1 m below every surface column's surface fails.
* **Terrain fill.** With `terrain_fill` the server fills unobserved ESDF voxels around the robot on
  a copy of the map before each solve, so unknown space does not read as a drop. The corridor runs
  0.6 m behind to 2.5 m ahead and 0.6 m to each side, from 1.0 m below to 1.2 m above the base.
  Unobserved voxels of a column with an observed surface get the distance to that surface. Columns
  under the 0.8 m by 0.7 m footprint without a surface get the footprint plane. Fully unknown
  columns up to 0.4 m behind an observed face that rises at least 0.04 m get the face's top.
  Observed voxels never change.
* **Retry.** An infeasible waypoint is retried with newer maps for `retry_time` instead of stopping
  at once as in Sec. 3.3, since the map ahead fills in while the robot drives.
* **Trajectory.** The postures are joined by linear joint interpolation instead of a planned
  self-collision free trajectory. Athena's and MARV's flippers cannot collide with each other.
* **Path resolution.** Waypoints are 0.2 m apart instead of the paper's 0.02 m, so a solve keeps up
  with the robot.
* **Base timing.** The timing also bounds the base speed and yaw rate. The paper executes the joint
  trajectory in sync with the vehicle without saying how.
* **Execution.** A path follower drives the timed base path and a joint trajectory controller the
  flippers, with continuous planning ahead of the robot.

## Limitations

* **Single slice.** With `continuous_planning` false and `planning_horizon` above 0 only the first
  slice is planned and the goal does not end.
* **Static plan.** The plan does not react to slip or a deviating robot. The deviation watchdog is
  off on Athena.
* **Arm.** The arm phase is untested, since Athena and MARV have no arm.
* **Combined optimization.** `optimization_type: combined` has no effect. `src/combined` is ROS 1
  code and is not built.

## Compute

A waypoint is due every 0.67 s at `path_sampling_resolution` 0.2 m and `max_base_velocity` 0.3 m/s.
Offline on one core of an AMD Ryzen 9 9950X, a waypoint on a stair arena with Athena takes 51 ms on
average and at most 122 ms: 4 ms terrain fill, 47 ms posture optimization and 0.1 ms trajectory.
Next to a running simulation the times roughly double. The terrain fill copies the whole ESDF layer,
so its time grows with the map. About 75 % of the cycle is the ESDF interpolation of the pose
prediction in `sdf_contact_estimation`. The server logs the time of every flipper optimization.
