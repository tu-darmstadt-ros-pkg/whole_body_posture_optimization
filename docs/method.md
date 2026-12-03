# whole_body_posture_optimization in detail

Equation numbers without prefix refer to the RAAD 2019 paper. "Thesis" refers to M. Oehler's
dissertation (TU Darmstadt, 2025,
[doi:10.26083/tuprints-00028990](https://doi.org/10.26083/tuprints-00028990)), whose flipper
objective in Sec. 5.1 this implementation follows.

The repository contains three packages. `whole_body_posture_optimization` is the posture optimizer
library with offline demo nodes. `whole_body_planning_server` plans and executes paths.
`whole_body_planning_plotting_utils` logs optimizer data to CSV.

## Method

1. **Path.** The server replaces the first pose of the goal path with the robot's pose from TF and
   drops the poses closer than `path_sampling_resolution` to it. It then resamples and smooths the
   path at `path_sampling_resolution` with `Pathsmoother3D`. Each pose provides x, y and yaw. Height,
   roll and pitch come from the terrain.
2. **Start pose.** The pose prediction of each waypoint starts with the roll and pitch of the
   previous waypoint's result. The start is then raised by the largest gap needed so that none of
   the `surface_columns` (x, y pairs in the base frame under the main tracks) lies below the highest
   surface under it. The surface is searched from `max_step_up` above to `max_step_down` below. The
   raise never lowers the pose.
3. **Pose prediction.** For a flipper posture, `sdf_contact_estimation` settles the robot on the
   ESDF and returns the pose, the contact points with their surface areas and normals, the support
   polygon and the force-angle stability of each polygon edge.
4. **Flipper optimization (thesis Eq. 5.2).** NLopt minimizes the cost over the flipper angles
   within the joint limits. With the default Athena configuration, GN_DIRECT searches the front and
   rear flipper pair with 100 evaluations. With `config/athena.yaml` alone, GN_DIRECT searches all
   four flippers with 120 evaluations, LN_SBPLX then refines both the global result and the previous
   waypoint's posture with 40 evaluations each, and the lower cost wins. A posture costs the largest double if its prediction fails, if the robot falls
   over, or if the settled pose moves more than `max_position_deviation` in x and y from the
   requested pose. The cost of a settled posture is the weighted sum of these terms:
   * Stability (Eq. 2 and 3, thesis Eq. 5.3 and 5.4): w(β) = a exp(b β + c) per support polygon
     edge, with β capped at `stability_nominal_value`, combined by a soft maximum.
   * Traction (thesis Eq. 5.10): the negative track contact area weighted by the z component of the
     normal, capped at `track_contact_nominal_value`. Contacts without a normal are skipped.
   * Chassis contact (thesis Eq. 5.14): the contact area of the chassis and fragile links.
   * Turning resistance (thesis Eq. 5.13): the yaw change since the previous waypoint, multiplied by
     the area-weighted mean of x² / |(x, y)| over the contacts in the base frame.
   * Roll: the squared chassis roll.
   * Movement (Eq. 4 and 5, thesis Eq. 5.5 and 5.6): a soft maximum over the joints of the
     Lorentzian of the change from the previous posture.
   * Impact (thesis Eq. 5.15): the pitch towards the ground since the previous waypoint, if the new
     centre of mass lies outside the previous support polygon.
   * Transition (thesis Eq. 5.17): how far the previous centre of mass lies outside the new support
     polygon, measured in force-angle stability.
   * Symmetry: the Lorentzian of the angle difference of each mirrored flipper pair.
   * Position deviation (the x, y move of the settled pose beyond 0.02 m) and regularization
     towards a given solution. Both are disabled in both Athena configurations.
5. **Arm optimization.** On a robot with an arm, the arm joints then shift the centre of mass while
   the contacts stay fixed (paper Sec. 3.2 and 3.3). Athena and MARV have no arm and keep the
   flipper result.
6. **Feasibility.** A waypoint fails if every evaluated posture failed ("infeasible"), if the
   settled pose lies more than 0.1 m below the lowest surface under the surface columns while every
   column found a surface ("fell through"), if its stability is at most `stability_limit`
   ("unstable"), or if it has no support polygon ("no posture").
7. **Trajectory.** The postures are joined by linear joint interpolation (`trajectory_planner:
   linear`). The base pose is interpolated linearly in position and by slerp in orientation. A copy
   of MoveIt's iterative spline parameterization times the trajectory at the joint limits and at
   `max_base_velocity` and `max_base_yaw_velocity`, with the travelled distance and yaw as virtual
   joints.
8. **Execution.** The flipper trajectory is sent to the `FollowJointTrajectory` controller. The base
   poses are densified to 0.05 m on a cubic Hermite curve, stamped from the start time of the
   trajectory and sent to `/controller/follow_path`.

**Continuous planning.** If `continuous_planning` is true, the server plans one waypoint at a time
and plans a waypoint only once the robot is within `planning_horizon` of it. When the trajectory
contains 4 waypoints and `minimum_path_length` of travel, the server sends it, starting 0.1 s from
now. Each further waypoint is appended and timed together with the 2 timed waypoints before it, and
the whole trajectory is sent again, which replaces the running goals. If the robot reaches the end
of the sent part before the next part is ready, the start time is shifted so that the waiting
waypoint starts now. If `continuous_planning` is false, the server plans the path up to
`planning_horizon` in one go and then sends it.

**Path topic.** A `nav_msgs/Path` on `simple_path_goal` is planned like a goal with
`continuous_planning` false, but without an action goal.

## Requirements

**Frames.** The path frame is the planning frame. TF must provide `base_frame` in that frame. The
ESDF must be in the same frame, set by the voxblox key `world_frame`. The SRDF's
`world_virtual_joint` connects the planning frame to the robot.

**ESDF.** A voxblox ESDF layer on `esdf_map_in`, with `tsdf_voxel_size` and `tsdf_voxels_per_side`
set to the values of the map. The server waits for the first layer before it plans. Each message
updates the map, and the server reads the map at 10 Hz between solves.

**Robot model.** The URDF on `robot_description` and an SRDF on `robot_description_semantic` with
the floating `world_virtual_joint`, a group of the optimized joints (`complete_robot_group`) and the
same group with the virtual joint (`complete_robot_with_world_group`).
`srdf_with_world_publisher.py` publishes `srdf_file` with `flipper_group_with_world` added.

**Robot configuration.** `shape_config` lists the sampled collision shapes of the robot for
`sdf_contact_estimation`: the chassis as `body`, the main tracks as `main_track` and the flippers as
`track`. `config/athena_shape_config.yaml` and `config/marv_shape_config.yaml` contain the shapes
for Athena and MARV. A flipper angle of 0 aligns the flipper with the chassis. The sign and range
come from the URDF and `joint_limits`.

**Joint states.** `/joint_states` provides the flipper positions for the start state.

**Controllers.** A `FollowJointTrajectory` server on `joint_trajectory_action` that accepts the
optimized joints, and a nav2 `FollowPath` server on `/controller/follow_path` that follows a path in
time according to its stamps. Before sending, the server checks only that the joint controller is
available.

**Path.** At least one pose. With continuous planning, a path with fewer than 4 poses after
resampling is sent directly to the follower, timed at the base limits.

## Behaviour

**Start.** With continuous planning, a goal that arrives before the first ESDF waits for it, with
the status "no map".

**End.** The goal succeeds when the follower reports success for the part that contains the last
waypoint.

**Cancel.** Cancelling stops both controllers and clears the markers.

**New goal.** A new goal preempts and aborts the running goal. With continuous planning, the server
appends the new path to the running one if both paths leave the planning horizon around the robot
within `path_stitching_tolerance` of each other and the last waypoint has not been planned yet.
Otherwise the server stops and plans the new path from the robot.

**Infeasible waypoints.** An infeasible waypoint is retried every 0.5 s with the newest map while
the robot drives the sent part, and for `retry_time` after that part ends. After that, the goal is
aborted.

**Aborts.** The goal is aborted and both controllers stop, with one of these statuses:
* `no plan`: planning the whole path failed, with `continuous_planning` false.
* `no posture`, `infeasible`, `fell through`, `unstable`: the waypoint failed, see [Method](#method)
  step 6.
* `no trajectory`, `no timing`: interpolation or timing failed.
* `no controller`: no joint trajectory controller is available.
* `too slow`: the extended trajectory would end in the past.
* `exec failed`: a controller rejected its goal.
* `follow failed`: the follower did not succeed.
* `deviation`: the robot deviated from the planned pose by more than
  `execution_position_tolerance` or `execution_orientation_tolerance`. Both are 0 (disabled) on
  Athena.

**Disabled.** If `enabled` is false, the server sends the path timed at the base limits, without a
whole-body plan.

## Markers

`~/markers` shows the optimized waypoints in the robot model frame. Each message starts with a
DELETEALL. The server builds markers only while `~/markers` has subscribers. While a goal is active,
it publishes the planned window, which is the newest 20 waypoints with continuous planning. It
publishes one DELETEALL when the goal succeeds, is cancelled or is preempted. While the server holds
during a goal, it adds the `status` namespace. After an abort, only the `status` namespace remains,
showing why the robot stopped.

* `ghost_<k>`: the robot at waypoint k, green if feasible, red if infeasible.
* `planned_path` (orange): the optimized base positions. A failed waypoint is red.
* `reference_path` (grey): the requested path.
* `support_polygon`: the support polygon edges, coloured from red to green by force-angle
  stability.
* `contacts` (yellow): the contact points.
* `com` (magenta): the centre of mass and its projection onto the ground.
* `failed_pose`: a red arrow at the requested pose of an infeasible waypoint.
* `terrain_surface`: the ESDF zero level under the main tracks along the window, as a translucent
  blue band with gaps where the map is unknown.
* `terrain_no_surface`: red points 0.5 m below the base height where the known ESDF has no surface
  within that distance, or 0.5 m above the base height if the base lies inside solid space.
* `status`: a red sphere above the robot with the reason for holding. `no map` while waiting for the
  first map, or one of `no posture`, `infeasible`, `fell through` and `unstable` while an infeasible
  waypoint is retried. After an abort, one of the [abort](#behaviour) statuses.

The server also publishes `preprocessed_path` and `goal_path` (`nav_msgs/Path`), `trajectory` and
`sparse_trajectory` (`moveit_msgs/DisplayTrajectory`), `execution/goal_state`, and the deviations
`execution/position_deviation` and `execution/orientation_deviation`.

## Configuration

**Launch.** `whole_body_planning_server/launch/wbpo.launch.py` takes `params_file` (default
`config/athena.yaml`), `overlays` (parameter files applied after it, default
`config/athena_asterix.yaml`, `config/marv.yaml` for MARV),
`srdf_file`, `shape_config` (see [Robot configuration](#requirements)), `esdf_topic` and
`use_sim_time`.

**Demos.** The demos need packages that are not in the rosinstall.
`whole_body_planning_server/launch/athena_sim_demo.launch.yaml` and
`athena_sim_rolling_demo.launch.yaml` run the server on the Athena Gazebo simulation and read the
voxblox config of `sdf_dp_flipper_planner`.
`whole_body_posture_optimization/launch/athena_path_demo.launch.yaml` and
`athena_manual_demo.launch.yaml` optimize postures offline on test terrains from
`sdf_contact_estimation`. They need `athena_description`, `sdf_contact_estimation_demo` and
`sdf_dp_flipper_planner`. The manual demo also needs `interactive_marker_pose_server`.

`config/athena.yaml` contains the parameters of all nodes in the server process: the server, its
voxblox ESDF node and the MoveIt node. `config/marv.yaml` overrides them for MARV.

Athena has two configurations. The default adds the overlay `config/athena_asterix.yaml`, which
uses the solver and cost parameters of Oehler's Asterix configuration (`config/opt_asterix.yaml` of
`whole_body_posture_optimization`). `overlays:=''` runs `config/athena.yaml` alone. On 24 arenas
with 10 trials each, the Asterix configuration succeeded in 72 of 240 trials with ground truth
sensing and 60 of 240 with noisy sensing, against 67 and 47 for `config/athena.yaml` alone. The
tables below list the `config/athena.yaml` values. The overlay changes these keys:

| Key | `athena_asterix.yaml` |
| --- | --- |
| `default_joint_state` | 0.0 (level) |
| `flipper_optimization.joints` | fl, bl |
| `flipper_optimization.coupled_joints` | fr, br, so the right flippers copy the left ones |
| `flipper_optimization.solver` | GN_DIRECT, 100, `stopval` -1.0 |
| `flipper_optimization.local_solver` | Disabled |
| `stability_weight`, `stability_nominal_value`, `stability_temperature` | 1.0, 1.5, inf (mean over the edges) |
| `roll_cost_weight` | 0.0 |
| `movement_cost_weight`, `movement_temperature`, `lorentzian_sigma` | 0.1, 0.0 (maximum), 0.05 |
| `transition_weight` | 0.0, so postures that leave the previous centre of mass outside the support polygon are rejected |
| `symmetry_weight` | 0.0 |
| `regularization_weight` | 0.1, without effect because the server passes no solution |

| Key | Unit | Athena | Meaning |
| --- | --- | --- | --- |
| `base_frame` | | `base_footprint_link` | Robot frame in TF |
| `enabled` | | `true` (default) | If `false`, drive the path without a whole-body plan |
| `auto_start` | | `true` | Execute a plan immediately. Otherwise `execute_planned_trajectory` starts it |
| `override_path_time` | | `true` | Stamp the goal path with the receive time |
| `continuous_planning` | | `true` | Plan waypoint by waypoint while driving |
| `planning_horizon` | m | 2.0 | Distance ahead of the robot up to which waypoints are planned. A value of 0 or less plans the whole path |
| `minimum_path_length` | m | 0.3 | Minimum travel distance of the first part sent |
| `path_sampling_resolution` | m | 0.2 | Waypoint spacing |
| `path_stitching_tolerance` | m | 0.3 | Largest gap at which a new path is stitched onto the running one |
| `reverse_allowed` | | `false` | Allow the smoother to drive a path backwards |
| `ignore_goal_orientation` | | `false` | Make the smoother ignore the heading of the last pose |
| `execution_position_tolerance` | m | 0.0 | Abort if the deviation from the plan exceeds this value. 0 disables the check |
| `execution_orientation_tolerance` | rad | 0.0 | Abort if the deviation from the plan exceeds this value. 0 disables the check |
| `terrain_fill` | | `true` | Fill unobserved terrain around the robot, see [Modifications](#modifications-from-the-paper) |
| `retry_time` | s | 10.0 | Time for which an infeasible waypoint is retried after the sent part ends |
| `joint_trajectory_action` | | `flipper_trajectory_controller/follow_joint_trajectory` (default) | Flipper controller action |
| `publish_markers` | | `true` (default) | Build and publish `~/markers` |
| `surface_columns` | m | 6 pairs at x ±0.25, 0 and y ±0.105. MARV: 4 pairs at the pivots, x ±0.256, y ±0.248 | Columns used for the start height search |
| `max_step_up`, `max_step_down` | m | 0.3, 0.5 | Search range of the surface columns |
| `default_joint_state` | rad | 1.5708 (stowed). MARV: -0.5 | Posture for a waypoint without a previous waypoint |
| `joint_limits.<joint>` | rad | [-1.24, 1.5708]. MARV: [-1.22, 1.22] | Overrides the URDF limits |
| `stability_limit` | | 0.0 | Minimum force-angle stability of a feasible waypoint |
| `complete_robot_group`, `complete_robot_with_world_group` | | `flipper_group`, `flipper_group_with_world` | SRDF groups |
| `trajectory_planner` | | `linear` | Joint interpolation, or a MoveIt planner plugin name |
| `max_velocity_scaling_factor`, `max_acceleration_scaling_factor` | | 1.0, 1.0 | Scaling of the joint limits in the timing |
| `max_base_velocity` | m/s | 0.3 | Base speed limit of the timing |
| `max_base_yaw_velocity` | rad/s | 0.6 | Base yaw rate limit of the timing |
| `flipper_optimization.joints` | | The four flipper joints | Optimized joints |
| `flipper_optimization.coupled_joints` | | None | Joints that follow an optimized joint |
| `flipper_optimization.mirrored_joints` | | fr, fl, br, bl | Left-right partner of each joint, for `symmetry_weight` |
| `flipper_optimization.solver` | | GN_DIRECT, 120 | Global NLopt algorithm and `maxeval` |
| `flipper_optimization.local_solver` | | LN_SBPLX, 40 | Local NLopt algorithm and `maxeval`, per seed |
| `flipper_optimization.custom_solver` | | Disabled | Grid search before the global solver |
| `arm_optimization.enabled` | | `false` | Enables the arm optimization |

`sdf_contact_estimation` reads `max_iterations` 5, `iteration_contact_threshold` 0.025,
`final_contact_threshold` 0.05, `chassis_contact_threshold` 0.025 (MARV 0.05) and
`convexity_threshold` 0.2 from the same file. The ESDF node reads the voxblox keys, including
`esdf_max_distance_m` 2.0 and `layer_queue_size` 100.

The cost parameters are under `flipper_optimization.cost_parameters`:

| Key | Athena | Meaning |
| --- | --- | --- |
| `stability_weight` | 5.0 | Stability term weight |
| `stability_exp_parameters_a`, `_b`, `_c` | 14.0, -2.6, 0.3 | w(β) = a exp(b β + c), Table 1, thesis Eq. 5.3 and 5.4 |
| `stability_nominal_value` | 2.0 | Upper limit of β. 0 disables the limit |
| `stability_temperature` | 0.01 | Temperature of the soft maximum over the edges. 0 uses the weakest edge, inf the mean |
| `track_contact_weight` | 8.0 | Traction term weight |
| `track_contact_nominal_value` | 0.2 | m², upper limit of the track contact area. 0 disables the limit |
| `body_contact_weight` | 50.0 | Chassis contact term weight, MARV 100 |
| `roll_cost_weight` | 4.0 | Squared roll weight |
| `turning_resistance_weight` | 10.0 | Turning resistance weight |
| `movement_cost_weight` | 1.0 | Movement term weight |
| `movement_temperature` | 0.05 | Temperature of the soft maximum over the joints. 0 uses the maximum |
| `lorentzian_sigma` | 0.2 | rad, σ of Eq. 5 for movement, regularization and symmetry |
| `impact_weight` | 3.0 | Impact term weight |
| `transition_weight` | 15.0 | Transition term weight. With 0, such postures are rejected instead |
| `symmetry_weight` | 0.5 | Symmetry term weight |
| `max_position_deviation` | 0.1 | m, largest x, y move of the settled pose. 0 disables the check |
| `position_deviation_weight` | 0.0 | Position deviation term weight |
| `support_area_weight` | 0.0 | Support area reward of Eq. 9, computed as twice the signed shoelace area of the polygon |
| `regularization_weight` | 0.0 (default) | Pull towards a given solution. The server does not pass one |
| `num_pose_x_samples` | 1 | Number of pose samples along x for the CVaR. 1 disables it |
| `sample_step_pose_x`, `pose_x_sigma`, `risk_level` | 0.01, 0.03, 0.8 | Spacing in m, σ in m and level α of the CVaR samples |

For a new robot, take `joint_limits` from the flipper range the controller allows, and
`max_base_velocity` and `max_base_yaw_velocity` from the speeds the follower can drive. Place
`surface_columns` under the parts the robot rests on, and set `default_joint_state` to its usual
driving posture. The shape configuration should sample every link that can touch the ground.

## Modifications from the paper

* **Flipper objective.** The objective is the multi-objective cost of the thesis instead of Eq. 9.
  The flipper phase optimizes stability directly, so the support area reward of Eq. 9 is disabled.
* **Stability weight.** Eq. 3 is printed as w(x) = a e^(−bx+c). The code uses a exp(b β + c) with
  b = −2.6 from Table 1, so the cost decreases with β.
* **Stability.** β is capped at `stability_nominal_value`, so postures above the cap differ only in
  the other terms. The edges are combined by a soft maximum with `stability_temperature` instead of
  the mean of Eq. 2. In `config/athena.yaml`, 0.01 lets the weakest edge dominate, because it
  decides whether the robot tips over.
* **Movement.** A soft maximum with `movement_temperature` replaces the sum of Eq. 4 and the maximum
  of thesis Eq. 5.5. The value 0.05 in `config/athena.yaml` is close to the maximum.
* **Roll.** The roll term is the squared roll φ² instead of φ in thesis Eq. 5.16.
* **Turning resistance.** The sum runs over all contacts, including chassis contacts, instead of the
  track patches of thesis Eq. 5.12.
* **Traction.** The track contact area is capped at `track_contact_nominal_value`. A track contact
  whose normal points down (z below −0.5) or sideways (more than 0.7 along the base y axis) counts
  as chassis contact, because it comes from a flipper under a plate or a block beside a track.
* **Transition.** Thesis Eq. 5.17 rejects a posture whose support polygon no longer contains the
  previous centre of mass. With `transition_weight` above 0, such a posture instead costs in
  proportion to the distance, so a robot that must tip over an edge still gets a posture.
* **Symmetry.** A Lorentzian term pulls mirrored flippers to the same angle, so postures of nearly
  equal cost on symmetric terrain stay symmetric.
* **Settled pose.** A posture whose settled pose moved more than `max_position_deviation` in x and y
  is infeasible, because the robot would not be at the requested waypoint.
* **Local refinement.** In `config/athena.yaml`, LN_SBPLX refines both the DIRECT result and the previous posture, because
  the DIRECT grid rarely samples close to the previous posture.
* **Start pose.** The publications estimate height, roll and pitch from the ground geometry and do
  not specify where this estimate starts. Here each prediction starts with the previous waypoint's
  roll and pitch, on the highest surface under the surface columns. A level start settles perched on
  a thin block, and a start below a thin plate falls through an open stair.
* **Fell through.** A settled pose more than 0.1 m below the surface of every surface column fails.
* **Terrain fill.** With `terrain_fill`, the server fills unobserved ESDF voxels around the robot on
  a copy of the map before each solve, so that unknown space does not read as a drop. The filled
  region extends from 0.6 m behind to 2.5 m ahead, 0.6 m to each side, and from 1.0 m below to
  1.2 m above the base. Unobserved voxels in a column with an observed surface get the distance to
  that surface. Columns without a surface under the 0.8 m by 0.7 m footprint get the footprint
  plane. Fully unknown columns up to 0.4 m behind an observed face that rises at least 0.04 m get
  the height of the top of the face. Observed voxels are never changed.
* **Retry.** An infeasible waypoint is retried with newer maps for `retry_time`, instead of stopping
  immediately as in Sec. 3.3, because the map ahead fills in while the robot drives.
* **Trajectory.** The postures are joined by linear joint interpolation instead of a planned
  self-collision-free trajectory. The flippers of Athena and MARV cannot collide with each other.
* **Path resolution.** Waypoints are 0.2 m apart instead of the paper's 0.02 m, so that a solve
  keeps up with the robot.
* **Base timing.** The timing also limits the base speed and yaw rate. The paper executes the joint
  trajectory in sync with the vehicle but does not say how.
* **Execution.** A path follower drives the timed base path and a joint trajectory controller moves
  the flippers, with continuous planning ahead of the robot.

## Limitations

* **Single slice.** With `continuous_planning` false and `planning_horizon` above 0, only the first
  slice is planned, and the goal never ends.
* **Static plan.** The plan does not react to slip or to a robot that deviates from it. The
  deviation check is disabled on Athena.
* **Arm.** The arm optimization is untested, because Athena and MARV have no arm.
* **Combined optimization.** `optimization_type: combined` has no effect. `src/combined` is ROS 1
  code and is not built.

## Compute

With `path_sampling_resolution` 0.2 m and `max_base_velocity` 0.3 m/s, a new waypoint is needed
every 0.67 s. Offline on one core of an AMD Ryzen 9 9950X, a waypoint on a stair arena with Athena
takes 51 ms on average and at most 122 ms: 4 ms terrain fill, 47 ms posture optimization and 0.1 ms
trajectory. With a simulation running on the same machine, the times roughly double. The terrain
fill copies the whole ESDF layer, so its time grows with the map size. About 75 % of the cycle is
spent in the ESDF interpolation of the pose prediction in `sdf_contact_estimation`. The server logs
the duration of every flipper optimization.
