# cartesian_manager

`cartesian_manager` is a ROS 2 package that sits between user-level Cartesian command sources and the downstream `qontrol_controller`.

It has two jobs:

1. Collect Cartesian velocity inputs, such as joystick, tablet, and visual-servoing commands.
2. Apply the selected command mode, then publish either:
   - a shaped Cartesian velocity command for QP Cartesian control, or
   - a bounded joint-velocity command for QP joint-target control.

The package deliberately keeps robot control authority in `qontrol_controller`. Named targets and slider targets are converted to joint velocities here; `qontrol_controller` receives those velocities, enables the joint-velocity QP task, and applies the rest of the controller constraints.

## Package Layout

```text
cartesian_manager/
  CMakeLists.txt
  package.xml
  README.md
  bringup/
    config/
      explorer_params.yaml
    launch/
      explorer.launch.py
  docs/
    technical_guide.md
  include/cartesian_manager/
    core/
      input_manager.hpp
      manager.hpp
      types.hpp
      shapers/
        shaper.hpp
        geometric/
          jaco.hpp
          snake.hpp
        behaviour/
          joint_target.hpp
    ros/
      cartesian_manager.hpp
      parameter_parsing.hpp
      topic_manager.hpp
  src/
    cartesian_manager.yaml
    core/
      input_manager.cpp
      manager.cpp
      shapers/geometric/
        jaco.cpp
        snake.cpp
    ros/
      cartesian_manager.cpp
      main.cpp
      parameter_parsing.cpp
      topic_manager.cpp
```

## Runtime Flow

Normal Cartesian command flow:

```text
joystick / tablet / visual-servoing TwistStamped
        |
        v
CartesianManagerROS subscribers
        |
        v
manager_core::InputManager
        |
        v
manager_core::Manager
        |
        v
geometric shaper: both, jaco, or snake
        |
        v
output normalization (||v|| <= 1, ||ω|| <= 1)
        |
        v
rate limiter (bounds dv/dt and dω/dt)
        |
        v
/cartesian_command TwistStamped
        |
        v
qontrol_controller CartesianVelocity QP task
```

Joint target flow:

```text
/mode_request: "behaviour/joint_target/home"
        |
        v
manager_core::Manager validates "home"
        |
        v
cartesian_manager computes qdot = gain * fmod(target - current)
        |
        v
CartesianManagerROS publishes /joint_velocity_command (JointState.velocity)
        |
        v
qontrol_controller JointVelocity QP task moves toward the target
        |
        v
cartesian_manager cancels the task when complete, then returns to passthrough
```

Slider flow:

```text
/joint_target_sliders: sensor_msgs/Joy [Joy-style axes/buttons]
        |
        v
button 0 = 1 activates the "joint_sliders" target
axes hold absolute target positions
        |
        v
cartesian_manager computes and publishes joint velocities continuously
        |
        v
button 0 = 0 or target tolerance reached
        |
        v
publish empty JointState and resume passthrough
```

## Build

From the workspace root:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
colcon build --packages-select cartesian_manager
```

For local CMake-only validation from this package directory:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cmake -S . -B /tmp/cartesian_manager_build \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DBUILD_TESTING=OFF \
  -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build /tmp/cartesian_manager_build --target cartesian_manager_node
```

`/usr/bin/python3` is recommended when generating parameters if another Python environment does not provide ROS Python packages such as `catkin_pkg`.

## Launch

### Robot commands

Explorer:

```bash
source install/setup.bash
ros2 launch cartesian_manager explorer.launch.py simulation:=true
```

```bash
source install/setup.bash
ros2 launch cartesian_manager explorer.launch.py simulation:=false
```

Kinova:

```bash
source install/setup.bash
ros2 launch cartesian_manager kinova.launch.py use_simulation:=false robot_ip:=192.168.1.10
```

### Kinova Gen3 velocity profile

The default Kinova launch uses joint position commands. Select the seven-axis
velocity profile on launch or set `arm_command_mode: velocity` in
`bringup/config/kinova_params.yaml`.

```bash
ros2 launch cartesian_manager kinova.launch.py use_simulation:=true arm_command_mode:=velocity
ros2 launch cartesian_manager kinova.launch.py arm_command_mode:=velocity robot_ip:=192.168.1.10
```

The velocity profile runs ros2_control at 1,000 Hz. Qontrol adds its configured
integer rate to a phase accumulator each cycle and calculates when the phase
crosses 1,000. The last output is held between calculations, with immediate
overrides for expired input and measured joint limits. Each valid calculation
advances the result counter even when the vector is constant.

Qontrol initializes the reference `q_ref` from the measured position
`q_meas`. The solver uses `q_ref`. State and end-effector publications and the
arrival check for joint targets use `q_meas`. At each cycle, integrate the
previous held desired velocity as `q_ref += period * v_des_prev`, where
`period` is the elapsed ros2_control interval in seconds. Clamp the increment
at the URDF position limits if a cycle overruns.

For each joint, let `L = min(configured_speed, URDF_speed)` in rad/s.
For a position `q` and horizon `h`, the allowed velocity interval is
`B(q,h) = [clamp((q_min-q)/h, -L, 0), clamp((q_max-q)/h, 0, L)]`.
At a calculation, use `h = max(period, ceil(1000/rate)/1000)`.

- The signed tracking error is `q_ref - q_meas`, reduced modulo one revolution
  on the continuous axes represented by wide revolute limits in the Extender URDF.
- Clamp `gain * error` to the correction cap, then to `B(q_meas,h)` to get `c`.
- Scale the solver output by the largest common `alpha` in `[0,1]` such that
  `v_des = alpha * v_solver` is in both measured and reference intervals, and
  `v_sent = v_des + c` is in the measured interval. When a measured limit
  prohibits the requested direction or saturation takes `alpha` to zero, the
  desired vector stops advancing the reference. Between calculations, an
  output that violates the measured bound cancels the held desired vector.
- At neutral without a joint target, `v_des = 0`. The correction remains
  active and is excluded from reference integration.

The manager publishes a zero Cartesian command when no operator input is active.
A joint target such as `home` can therefore run without an active joystick.
Qontrol waits for a valid Cartesian stream before starting a target. If that
stream expires, Qontrol cancels the target, stops the desired velocity and
continues tracking the current joint reference. Request a cancelled target
again to continue towards it.

The Kortex driver opens TCP and UDP sessions, enters low-level servoing with
zero velocities at the measured pose, and verifies all seven actuator modes.
It uses one `BaseCyclic.Refresh` per cycle in low-level operation, with
velocities converted to deg/s, the latest measured positions and the gripper.
On stale Qontrol results, invalid feedback or UDP failure, velocity commands
are locked out. The driver captures the first compatible pose after a valid
zero-speed exchange and uses that fixed pose throughout the transition to
POSITION. UDP exchanges continue while TCP requests and verifies actuator
modes. Deactivation uses the same hold and then closes both sessions, reporting
an unconfirmed hold if it cannot complete. Restart the profile to resume
velocity control after a lockout.

| Kinova parameter | Current value in `kinova_params.yaml` |
| --- | --- |
| `arm_command_mode` | `position` |
| `joint_command_rate_hz` | `200` Hz |
| `joint_velocity_limits_rad_s` | `0.55` rad/s on each of the seven joints |
| `joint_tracking_gain_s_inv` | `5.0` s⁻¹ |
| `joint_tracking_max_correction_rad_s` | `1.4` rad/s |
| `cartesian_command_timeout_ms` | `100` ms |
| `qontrol_result_timeout_ms` | `125` ms |
| `cyclic_udp_timeout_ms` | `4` ms |

The Qontrol rate must be a whole number between 20 and 1,000 Hz. The result
timeout must cover at least two of the longest nominal solve intervals. Relaunch
ROS after changing a profile setting. The UDP timeout is a deadline for one
exchange attempt. Check effective frequency and loop overruns on the target
host.

For live plots, subscribe to `/qontrol_controller/joint_reference` and
`/joint_states` for the commanded reference and measured positions in radians.
In the velocity profile, `/qontrol_controller/commands` contains the final
joint velocities in rad/s at successful Qontrol calculations. The Qontrol
README describes the topic types and sampling details.

The Explorer-style bringup is:

```bash
source install/setup.bash
ros2 launch cartesian_manager explorer.launch.py
```

Simulation:

```bash
ros2 launch cartesian_manager explorer.launch.py simulation:=true
```

Hardware:

```bash
ros2 launch cartesian_manager explorer.launch.py simulation:=false
```

The launch file starts:

- the Explorer simulation or hardware base launch,
- `qontrol_explorer`,
- the gripper controller,
- `cartesian_manager_node`,
- `joy_node`,
- `joystick_mapper`.

Pass `extra_params:=<file>` to load a parameter file after the robot's params file, for example to add `visual_servoing` to `inputs.sources` without editing the example config. Both launch files accept it.

For Explorer, `bringup/config/explorer_params.yaml` is shared by `cartesian_manager`,
`explorer_custom_controller`, and `qontrol_explorer`. Pass
`custom_controller_config_file:=<file>` to use another shared parameter file. The launch
file still sets the custom controller's `simulation` and `debug` parameters from its launch
arguments without rewriting the YAML, and activates the two chained controllers with one
spawner as a group.

The launch/config files are installed from:

- `bringup/launch/explorer.launch.py`
- `bringup/config/explorer_params.yaml`

The Explorer and Kinova configurations declare `hand_joystick` as an independent
input alongside the physical joystick and tablet. It uses
`topics.hand_joystick_command` (`/hand_joystick_cartesian_command`) and has its own
`inputs.hand_joystick.enabled` and `inputs.hand_joystick.timeout_sec` (0.2 s).
The `mouse_joystick` source is configured independently in the same way, using
`topics.mouse_joystick_command` (`/mouse_joystick_cartesian_command`) and
`inputs.mouse_joystick.enabled` and `inputs.mouse_joystick.timeout_sec` (0.2 s).
Enabled, fresh input commands are summed by the manager.

## Important Topics

Default topics from `bringup/config/explorer_params.yaml`:

| Topic | Type | Direction | Meaning |
| --- | --- | --- | --- |
| `/physical_joystick_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Physical joystick Cartesian velocity command. |
| `/face_joystick_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Face joystick Cartesian velocity command. |
| `/mouse_joystick_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Mouse joystick Cartesian velocity command. |
| `/hand_joystick_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Hand joystick Cartesian velocity command. |
| `/tablet_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Tablet Cartesian velocity command. |
| `/visual_servoing_cartesian_command` | `geometry_msgs/msg/TwistStamped` | input | Visual-servoing Cartesian velocity command. |
| `/mode_request` | `std_msgs/msg/String` | input | Mode selection request. |
| `/pose_target` | `geometry_msgs/msg/PoseStamped` | input | Dynamic Cartesian pose target executed immediately. |
| `/ee_pose` | `geometry_msgs/msg/PoseStamped` | input | Current end-effector pose from `qontrol_controller`. |
| `/ee_velocity` | `geometry_msgs/msg/TwistStamped` | input | Current end-effector velocity from `qontrol_controller`. |
| `/ee_jac` | `std_msgs/msg/Float64MultiArray` | input | Current end-effector Jacobian. |
| `/joint_states` | `sensor_msgs/msg/JointState` | input | Current joint state. |
| `/joint_target_sliders` | `sensor_msgs/msg/Joy` | input | Slider activation and absolute joint-position targets. |
| `/cartesian_command` | `geometry_msgs/msg/TwistStamped` | output | Cartesian velocity sent to `qontrol_controller`. |
| `/joint_velocity_command` | `sensor_msgs/msg/JointState` | output | Joint names and commanded velocities sent to `qontrol_controller`. |
| `/cartesian_manager/status` | `diagnostic_msgs/msg/DiagnosticStatus` | output | Latched manager state: `geometric`, `behaviour`, `target` and enabled `inputs`, published on change. |

## Mode Requests

Publish mode requests as `std_msgs/msg/String` on `/mode_request`.

Examples:

```bash
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'geometric/both'}"
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'geometric/jaco'}"
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'geometric/snake'}"
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'behaviour/passthrough'}"
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'behaviour/joint_target/home'}"
ros2 topic pub --once /mode_request std_msgs/msg/String "{data: 'behaviour/pose_target/ready'}"
```

Mode strings are normalized before parsing:

- uppercase becomes lowercase,
- `-` becomes `_`,
- the package uses the British spelling `behaviour`.

## Parameters

Generated parameter definitions live in:

- `src/cartesian_manager.yaml`

Runtime Explorer parameters live in:

- `bringup/config/explorer_params.yaml`

The main groups are:

- `update_rate_hz`
- `frames`
- `topics`
- `inputs`
- `shapers`
- `rate_limiter`
- `behaviours`

Topic names, frames, the update rate, input source declarations, and target arrays are startup-only parameters. Change them in the launch configuration and restart the node. Input enable flags, timeouts, shaper gains and limits, rate limits, and pose-target gains and tolerances can change at runtime. The node validates those updates before applying them.

## Output Processing

After the geometric shaper runs, `Manager::update` applies two sequential post-processing steps to ensure the output sent to `qontrol_controller` is always bounded and continuous.

### Output Normalisation

Each output component is clamped so that its Euclidean norm never exceeds 1.0 (the unit scale expected by `qontrol_controller`):

```
||v_out||  > 1  →  v_out  = v_out  / ||v_out||
||ω_out||  > 1  →  ω_out  = ω_out  / ||ω_out||
```

This matters most in **snake mode**: the coupling term `gain × (z_tool × v_linear)` can easily produce `||ω|| > 1` at large linear velocities, which would otherwise exceed the `command_max_angular_velocity` scaling applied downstream.

### Rate Limiter

A vectorial slew-rate limiter bounds the step-to-step change in the normalised command. This prevents velocity discontinuities when the snake mode is toggled while the end-effector is already moving.

The per-cycle maximum delta is:

```
Δv_max  = max_linear_acceleration  × dt
Δω_max  = max_angular_acceleration × dt
```

If `||command - previous|| > Δ_max`, the output is clipped in the direction of the desired change, preserving the rotation/translation axis:

```
command = previous + (delta / ||delta||) × Δ_max
```

Setting either acceleration to `<= 0.0` disables limiting for that component.

The rate limiter state is **reset to zero** whenever:

- no valid command is available (input timeout), or
- the `joint_target` behaviour is active.

This avoids a stale `previous` value causing a phantom ramp when the joystick resumes.

Configure both accelerations in `bringup/config/explorer_params.yaml`:

```yaml
cartesian_manager:
  ros__parameters:
    rate_limiter:
      max_linear_acceleration: 2.0   # normalised units/s  (0.5 s to reach full speed)
      max_angular_acceleration: 2.0  # normalised units/s  (0.5 s to reach full angular speed)
```

## Frames

Frame names are configured under `frames`:

- `base_frame`: commands already in base are summed directly.
- `ee_frame`: commands in this frame are rotated into base with the latest `ee_pose`.
- `hybrid_frame`: commands in this frame are rotated into base with the manager-computed hybrid pose.
- `default_input_frame_id`: used when an incoming `TwistStamped` has an empty `header.frame_id`; it must match one of the three command frames above.
- `output_frame_id`: fallback frame for published zero commands.

`cartesian_manager` does not use TF lookup. `ee_pose` must be stamped in `frames.base_frame`; the manager derives the hybrid pose from it.

## Pose Targets

Configure named Cartesian poses under `behaviours.pose_targets`. The arrays follow
`target_names` order. Each target has one `frame_ids` entry, three XYZ
`positions` values, and four XYZW `orientations` values:

```yaml
cartesian_manager:
  ros__parameters:
    behaviours:
      pose_targets:
        target_names: [ready]
        frame_ids: [base_link]
        positions: [0.4, 0.0, 0.3]
        orientations: [0.0, 0.0, 0.0, 1.0]
        linear_kp: 1.0
        angular_kp: 1.0
        max_linear_velocity: 0.1
        max_angular_velocity: 0.2
        position_tolerance: 0.01
        orientation_tolerance: 0.05
```

Send `behaviour/pose_target/ready` on `/mode_request` to start following the
pose. The manager publishes Cartesian velocity toward the target without
requiring a joystick command. Every target frame must equal `frames.base_frame`,
and the incoming `ee_pose` frame must match it. Velocity
becomes zero when both position and orientation are within tolerance, then
the manager returns to input control on the next update. Send
`behaviour/passthrough` to return to input control earlier. The controller uses
proportional gains only: `linear_kp` for position error and `angular_kp` for
orientation error. Each command is capped by its configured maximum velocity.

To execute a pose that was not configured at startup, publish it directly on
`/pose_target`:

```bash
ros2 topic pub --once /pose_target geometry_msgs/msg/PoseStamped   "{header: {frame_id: 'base_link'}, pose: {position: {x: 0.6, y: 0.270, z: 0.32}, orientation: {x: -0.22, y: 0.85, z: 0.41, w: 0.45}}}"
```

The pose is executed immediately and replaces any pose target already in progress. Its
`header.frame_id` must be the configured `frames.base_frame`; empty or different frames are
rejected because the manager does not perform TF lookups. Non-finite poses and zero quaternions
are also rejected, while valid quaternions are normalized. Named YAML targets and
`behaviour/pose_target/<name>` remain available.

## Joint Targets

Joint targets support both named configurations and live slider positions.

### Named targets

Configure named joint targets under:

```yaml
cartesian_manager:
  ros__parameters:
    behaviours:
      joint_targets:
        joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
        target_names: [home, wrist_return, joint_sliders]
        positions: [2.5, 0.3, -2.4, 2.97, 1.2, -0.5,
                    0.0, -0.3, 2.1, 0.0, 0.9, 0.0,
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        velocity_gain: 4.0
        max_velocity: 0.1
        position_tolerance: 0.0001
```

`positions` is flattened in `target_names` order. If there are 6 joints and 2 targets, the array must contain 12 values.

When `behaviour/joint_target/home` is received, `cartesian_manager` computes a joint
velocity command from the circular target error:

```text
error[i] = fmod(target[i] - current[i], 2*pi)
velocity[i] = velocity_gain * error[i]
```

The resulting vector is scaled to the `max_velocity` Euclidean norm if it
exceeds that limit. A target is complete when the infinity norm of the circular
error is below `position_tolerance`. The node then publishes an empty
`JointState` to cancel the downstream task and switches to passthrough.

Each update publishes a `sensor_msgs/msg/JointState` on
`/joint_velocity_command`:

- `msg.name` contains the configured joint names.
- `msg.velocity` contains the bounded target velocity for each joint.
- an empty `msg.name` and `msg.velocity` cancels the active joint-velocity task.

### Slider-based position control

The reserved target name `joint_sliders` accepts live absolute joint positions
from `/joint_target_sliders`. This topic is `sensor_msgs/msg/Joy` for compatibility
with the slider input UI:

- `buttons[0] == 1` activates joint-slider control.
- `buttons[0] == 0` deactivates it.
- `axes[i]` is the target position of the corresponding configured joint.

The slider axis count must match the configured joint count. The callback uses
the same velocity-gain, maximum-velocity, and position-tolerance parameters as
named joint targets. Because slider positions are updated on every message,
the target can be changed while the robot is moving.

Example payload:

```bash
ros2 topic pub --once /joint_target_sliders sensor_msgs/msg/Joy \
  "{axes: [0.0, -0.3, 2.1, 0.0, 0.9, 0.0], buttons: [1]}"
```

Send the same topic with `buttons: [0]` to return control to passthrough. A
configured target named `joint_sliders` is required for slider control.

## Relation To qontrol_controller

`qontrol_controller` is expected to subscribe to `/cartesian_command` and `/joint_velocity_command`.

The joint-target execution belongs there:

```text
q_error = fmod(q_target - q_current, 2*pi)
qdot_target = clamp(normally, cartesian_manager velocity_gain * q_error)
JointState.name[i] + JointState.velocity[i]
        |
        v
qontrol Task::JointVelocity target velocity
```

`cartesian_manager` now owns the position-error calculation and publishes
`JointState.velocity`; `qontrol_controller` does not consume
`JointState.position` for this feature. `qontrol_controller` maps the incoming
names to its selected joints, validates name/count consistency, activates the
joint-velocity task weight while commands are active, and leaves the QP joint
limits and constraints active. The `joint_target_task_weight` parameter controls
the task weight in the QP.

## Development Notes

For extension details, see:

- `docs/technical_guide.md`
