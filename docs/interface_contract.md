# Interface Contract v0.4.0 — provisional

English | [日本語](interface_contract.ja.md)

## Contents

<!-- toc:start -->
- [API boundary](#api-boundary)
- [Action and State](#action-and-state)
- [Machine-level commands](#machine-level-commands)
- [Schema roles and units](#schema-roles-and-units)
- [Machine I/O contract](#machine-io-contract)
- [Where observation values come from (provisional)](#where-observation-values-come-from-provisional)
- [Time and expiry](#time-and-expiry)
- [Sensors](#sensors)
  - [Policy camera (ego, provisional)](#policy-camera-ego-provisional)
- [Reset (ROS 2, provisional)](#reset-ros-2-provisional)
- [Compatibility checks](#compatibility-checks)
- [Glossary](#glossary)
  - [Names renamed in contract 0.4.0](#names-renamed-in-contract-040)
  - [Terms](#terms)
<!-- toc:end -->

## API boundary

`RobotBackend.connect/disconnect/observe/send_action` is shared. `SimulationBackend.step/reset` is required only for simulation. `Policy.act` produces an Action from an Observation. Mock's connect/reset initializes the time. Compatibility of other backends will be checked by future contract tests. Sensor request specification, batched environments, capability negotiation, and asynchronous action chunks are not implemented.

## Action and State

| Action | State | Meaning and unit (provisional) |
|---|---|---|
| target_vehicle_velocity | vehicle_velocity | m/s, forward positive |
| target_articulation_angle | articulation_angle | rad, left steer positive |
| target_boom_velocity | boom_angle | rad/s, rad, raise positive |
| target_bucket_velocity | bucket_angle | rad/s, rad, curl positive |

![Top and side views of cad_wl. Articulation is positive to the left, vehicle speed is positive forward, boom is positive up, bucket is positive when curling](images/interface/sign_conventions.png)

*Schematic (provisional contract). Drawn by moving the joints of the URDF of cad_wl (the CAD wheel loader). The lift/tilt cylinders and the bell crank follow through the URDF mimic joints. Gray is joint 0, colored is the positive direction (articulation +0.3, boom +0.4, bucket +0.6 rad). In every view, counterclockwise in the orientation of that view is positive. Made with `scripts/docs_figures/ros2.py signs`.*

Until normalized lever amounts, the meaning of position/velocity commands, signs, ranges and the control frequency are agreed with the real-machine integrator, these are not fixed. Mock's clamp is an assumed value for testing, not a real-machine limit.

## Machine-level commands

`MachineCommand` is an input with the same meaning as what the ECU (electronic control unit: the on-board computer that controls the engine, transmission and hydraulics with electrical signals) of a real machine receives (pedals, levers, switches, normalized). The simulator turns it into driving and work-equipment motion through the drive model, and returns `MachineFeedback` (quantities available on a real machine). The 4-value `Action` above remains as a higher-level setpoint. The tracking control that turns setpoints into machine-level commands is `coaria.control.TargetTracker`. The ROS 2 tracker node and the direct path use the same one.

- The types are in `coaria.core.machine`.
  - `MachineSchema`: input and output channels (name, unit, range, release value, discrete values) and the `fallback` used on expiry.
  - `MachineCommand`: `stamp`, `valid_until_ns`, `sequence`, `schema_id`, and the input values (in schema order).
  - `MachineFeedback`: output values, `command_state` (`NO_COMMAND` / `ACTIVE` / `EXPIRED`), the last accepted `sequence`, and the inputs in effect.
- Out-of-range, non-finite, and non-discrete values are rejected (not rounded). Channels that are not specified take their release value.
- The rules for time, expiry and sequence are the same as for `Action` (below). The receiver checks with `validate_command`.
- On expiry, the simulator uses the `fallback` input. `fallback` is the release values plus service brake 1 and the forward/reverse lever in neutral.
- `Observation.machine` holds `MachineFeedback` (optional; existing backends use `None`).

![Order of command validation. schema_id, names and length, finiteness, range, clock domain and epoch, expiry, and sequence are checked in order; if any differs, the command is rejected. An accepted command becomes EXPIRED on expiry](images/interface/command_validation.png)

*Schematic. The order of `validate_command` (schema_id → number of inputs, finiteness, range → clock domain, epoch, expiry → sequence). The name check in 2 is done in the ROS message conversion (`mapping.msg_to_command`). 5 and 6 are one check in the code (`valid_at`). Made with `scripts/docs_figures/ros2.py validation` (graphviz).*

**Wheel loader (`wheel_loader/0.1`, provisional)**

| Input | Range | Meaning |
|---|---|---|
| accelerator | 0–1 | Accelerator (engine speed request; affects driving and hydraulics) |
| service_brake | 0–1 | Brake |
| parking_brake | {0, 1} | Parking brake |
| direction | {-1, 0, 1} | Forward/reverse lever |
| steering | -1–1 | Steering valve. Corresponds to the articulation **angular velocity**, left positive |
| boom_lever | -1–1 | Raise positive |
| bucket_lever | -1–1 | Tilt back (curl) positive |

| Output | Unit |
|---|---|
| engine_speed | rpm |
| vehicle_speed | m/s (forward positive) |
| articulation_angle, boom_angle, bucket_angle | rad |
| pump_pressure | bar (estimate) |
| direction_state, parking_brake_state | state |

Recommended (provisional): a command every 20 ms (50 Hz) with a 100 ms expiry, to be matched to the CAN rate of the real machine. All `wheel_loader/0.1` release values are 0.

Not fixed until agreed with the real-machine integrator: (1) the input list, units, ranges, signs and the normalization basis (for example the full pedal stroke); (2) the meaning of steering (angular velocity or angle); (3) the command rate, the expiry and the real-machine behavior when commands stop; (4) the outputs readable on the real machine (sensors, rate, delay); (5) the mapping to CAN messages and the ROS 2 message form. Gear selection, kickdown, boom/bucket float and positioners, engine modes, the work-equipment lock, horn and lights are not defined (automatic gear selection is assumed).

**Backends that accept it.** `MockMachineBackend` (point mass) and `GenesisWheelLoaderBackend` (`control_mode="machine"`). In Genesis, the drive model sets, every physics step, the wheel torques and the angular velocity targets of articulation, boom and bucket (with force limits). The acceptance rules and the expiry behavior are the same as Mock. With the default `control_mode="action"`, it accepts only `Action`, and `Observation.machine` is `None`.

## Schema roles and units

- `MachineSchema.role` (`SchemaRole`): `intent` (motion intent: vehicle speed, yaw rate, angular velocities of the work equipment), `target` (`wheel_loader_target/0.1`), `canonical` (`wheel_loader/0.1`, the normalized input inside the simulation; default), `raw` (per-machine raw commands: lever stroke, joystick axis, CAN value, pedal %, angular velocity), `joint` (joint-level actuator commands of a simulated machine: `<machine>_joints/0.1`, and `/0.2` for a machine package of kind `custom`). The default role is `canonical`, and the IDs of existing schemas do not change.
- Units are chosen from a closed vocabulary (`UNITS`): `1`, `permille`, `percent`, `V`, `mA`, `rad`, `rad/s`, `m/s`, `1/m`, `deg`, `mm`, `m`, `bool`, `enum`, `rpm`, `bar`, `N m`, `N`. Units not in the vocabulary are rejected.
- Schemas are registered in the immutable `SchemaRegistry` (`SCHEMAS` stays a Mapping).

## Machine I/O contract

For each machine, two files, the **RAW schema (profile)** and the **sensor suite**, fix the interface between the algorithm and the machine. Details are in [machine_io.md](machine_io.md).

- The three layers, intent (`wheel_loader_intent/0.1`), RAW and normalized, are all carried by `MachineCommand`. The rules for time, epoch, sequence, expiry and rejection of out-of-range values are the same as for machine-level commands.
- Profile kinds: `ecu` (raw values the ECU receives, such as CAN values, and calibration curves), `joint_rate` (joint angular velocities), `cab_lever` (retrofitted lever actuation), `canonical` (identity). On RAW expiry, the simulation uses the profile's RAW `fallback`.
- Profiles and sensor suites carry a sha256. In ROS they are distributed with `MachineIoInfo`, and the receiver checks that they match.
- Shipped examples (provisional schemas): profiles (`configs/machine_io/profiles/`) `wl_ecu_example`, `wl_joint_rate_example`, `wl_cab_lever_example` and `cad_wl_canonical`; sensor suites (`configs/machine_io/suites/`) `wl_full_example`, `wl_retrofit_example` and per-machine suites such as `cad_*_basic`. RAW schema IDs (`schema_id` of `feedback`) have the form `wl_ecu_example/0.2`.
- Ground truth (pose and so on) is not included in `Observation`. For evaluation only, it can be published to `/coaria_eval/...` with a double opt-in.
- RAW outputs (values of `feedback`, such as the vehicle speed reported by the ECU) pass through the profile's per-output `noise_std`, `quantum` and `latency_s` (report noise, resolution and delay). Omitted outputs are **idealized values** (the simulation state itself). The shipped profiles give assumed values to every output that a low-level controller (INTENT → RAW) reads.

## Where observation values come from (provisional)

`Capabilities.state_source` shows where the values of a backend's `Observation.state` (`RobotState`) and `Observation.machine` (`MachineFeedback`) come from. The values themselves are unchanged (classification only). Sensor frames (`observe().sensors`, cameras, LiDAR) are not included here (each sensor has its own acquisition time, delay and noise; see "Sensors" below).

| `state_source` | Meaning | Backend |
|---|---|---|
| `ideal` | Noise-free simulator values of measurable quantities only (rigid-body velocity, the joint angle itself; no noise, delay or resolution). Available only in simulation | `MockBackend`, `MockMachineBackend`, `GenesisWheelLoaderBackend` (all action / machine / joint modes, both dynamic and kinematic variants), `SiteJointBackend` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; dynamic and kinematic), `ConvertingBackend` (returns those of the inner backend) |
| `measured` | Only values reported by the machine. `state` is the default `RobotState()`, `machine` is the RAW output (values passed through the per-output delay, noise and resolution of the profile) | `MachineIoBackend` |

`privileged` is the pre-0.4 name of `ideal` and is still accepted (mapped to `ideal` with a `DeprecationWarning`).

Even among `ideal` values, some quantities can be measured on a real machine. The "On a real machine" column in the tables below shows how that quantity is obtained on a real machine (measurable, estimated, not available). The measurement methods are proposals and have not been agreed with the real-machine integrator. The multi-machine demo (`FleetSimulator`, `PhysicalLoader.observe`) and `SiteSimulator.state()` (`SiteState`) have no `Capabilities`, but all their values are ideal values (`ideal`).

**`RobotState` (wheel loader)**

| Field | Mock / MockMachine | Genesis dynamic (all modes) | Genesis kinematic | MachineIo | On a real machine |
|---|---|---|---|---|---|
| vehicle_velocity | Integrated point mass | Forward component of the rear body's rigid-body velocity (`get_vel() @ R[:,0]`) | Integrated velocity of `KinematicLoader` (no slip) | 0 (default value) | Measurable (approximate): mean wheel rotation × tire radius (`wheel_speed`; off by the slip), or GNSS velocity |
| articulation_angle | Integrated angle | The joint angle itself (`get_dofs_position`) | Integrated angle | 0 | Measurable: articulation encoder (with delay and resolution) |
| boom_angle | Same as above | Same as above | Same as above | 0 | Measurable: boom angle sensor, or cylinder extension |
| bucket_angle | Same as above | Same as above | Same as above | 0 | Measurable: bucket angle sensor, or cylinder extension and linkage geometry |

**`MachineFeedback` (`wheel_loader/0.1`, Genesis machine mode, MockMachine)**

| Output | Value in the simulator | On a real machine |
|---|---|---|
| engine_speed | Engine speed of the drive model | Measurable: reported by the ECU |
| vehicle_speed | Genesis: mean wheel rotation × tire radius (`_wheel_speed`). MockMachine: point-mass velocity | Measurable: transmission output shaft or wheel rotation × tire radius (reported by the ECU) |
| articulation_angle, boom_angle, bucket_angle | The joint angle itself | Measurable: angle sensors (with delay and resolution) |
| pump_pressure | **Estimate**: a value the drive model derives from the work-equipment force (control force / force limit) | Measurable (if there is a pressure sensor). The simulator's value is not a fluid model |
| direction_state, parking_brake_state | State of the drive model | Measurable: ECU and switch states |

The outputs of the Genesis joint mode (`<model>_joints`) are the joint angles, joint angular velocities and wheel angular velocities themselves (`get_dofs_position` / `get_dofs_velocity`). On a real machine they can be measured with joint encoders and wheel rotation sensors.

**`MachineFeedback` (machines driven by joint-level commands, `SiteJointBackend`, `<machine>_joints/0.1`) and `RobotState`**

| Value | Value in the simulator | On a real machine |
|---|---|---|
| `<joint>_position` | The work-joint angle itself (`sim.q`) | Measurable: joint encoders and angle sensors |
| `<joint>_velocity` | Dynamic crawler: joint angular velocity (Genesis). Dynamic dump truck bed: bed angular velocity (Genesis). Otherwise: angle difference over 1 tick | Measurable: encoder difference |
| `<drive>_velocity` (wheels, tracks) | Dynamic: angular velocity of wheel or track rotation (Genesis). Kinematic: value back-calculated from travel speed and yaw rate (no slip) | Measurable: rotation sensor of the travel motor |
| `RobotState.vehicle_velocity` | `sim.v` (dynamic: rigid-body velocity of the body; kinematic: integrated velocity) | Measurable (approximate): track or wheel rotation × radius (off by the slip), or GNSS velocity |
| `RobotState.articulation_angle`, `boom_angle`, `bucket_angle` | Not used (always the default 0). The joint angles of these machines are in `<joint>_position` above | – |

**`SiteState` (`SiteSimulator.state()` and `SceneMachine.state()`, for the built-in motions)**

| Value | Value in the simulator | On a real machine |
|---|---|---|
| t | Simulated time | Measurable: machine clock |
| x, y, yaw | The body pose itself (ideal value; not a GNSS fix: no noise, delay or antenna position) | Estimate: fusion of GNSS (dual-antenna heading), IMU and wheel speed |
| v | `sim.v` (same as above) | Measurable (approximate): track or wheel rotation × radius, or GNSS velocity |
| joints | The work-joint angles themselves | Measurable: joint encoders |
| z, pitch | Height and pitch (nose up) of the body itself (ideal value) | Estimate: fusion of GNSS and IMU |
| conveyor_on | `SiteSimulator`: the commanded state (always False for a machine without a bed in the dynamic motion model). `SceneMachine`: always False (the conveyor belongs to the scene) | Measurable: switch state |

- Ground truth (soil volume, terrain, the load in the bed, cutting-edge position, roll) is not in any of the tables (`ground_truth()` / `SiteGroundTruth`, evaluation only). Pose z and pitch are only in `SiteState`.
- `MachineIoBackend` is the path that publishes only measured values (`measured`). When a procedure trained and evaluated on ideal values is aimed at a real machine, check it by giving the same quantities with noise and delay through this path (or a sensor suite) ([machine_io.md](machine_io.md) §8).

## Time and expiry

`Stamp(ns, domain, epoch)`: integer ns, the SIM/ROS/REPLAY/STEADY clock domain, and a reset identifier. Mock advances the epoch within the instance and rejects old commands after a reset. Future IPC will also need a process-restart identifier. The stamp of an Action is the time of the corresponding observation, and the expiry is exclusive. Required: `stamp.ns <= now.ns < valid_until_ns`, matching domain/epoch, and a monotonically increasing sequence. On a real machine, a monotonic host clock is used separately for communication timeouts, and the ROS clock alone is not used for safety monitoring. Also in SIM ROS nodes, host-side timers that pace work (the command-sending period, the bridge state timer, the lockstep wait timeout) and elapsed-time measurements use a monotonic clock (steady / `time.monotonic`) so that jumps of the system clock do not stop them (nodes with `use_sim_time` use `/clock`). Command expiry (`valid_until_ns`, the 0.3 s expiry of the ext_topics bridge, an optional extension) is not part of this; it is judged in the stamp's clock domain (SIM/ROS). Message stamps and acquisition times also stay in this contract's clock domain.

![When commands stop in Mock, the state becomes EXPIRED after 100 ms and stops with brake 1](images/ros2/expiry_epoch_mock.png)

*Mock, no ROS, one run. The expiry is exclusive; the fallback starts at the tick 100 ms after the last command. After a reset, commands with an old epoch are rejected. Made with `scripts/docs_figures/ros2.py expiry` (same figure as [ros2.md](ros2.md) §5).*

## Sensors

`SensorFrame` holds name, stamp, frame_id, encoding, shape, dtype, device and payload.

Small sensors (v0.3.0; `coaria.core.sensors`): payload is a tuple of floats, shape (n,), dtype float64, device cpu.

| type | encoding | payload |
|---|---|---|
| gnss | `coaria/gnss-0.1` | Latitude deg, longitude deg, height m, fix (0–3), covariance diagonal (E, N, U). Heading and velocity are not output (separate optional types, the two rows below) |
| imu | `coaria/imu-0.1` | qx, qy, qz, qw (0,0,0,0 when invalid), angular velocity rad/s, specific force m/s² (z ≈ +9.81 at rest) |
| joint_encoder | `coaria/joint-0.1` | Angle rad |
| wheel_speed | `coaria/speed-0.1` | Circumferential speed m/s (forward positive) |
| gnss_heading (optional) | `coaria/gnss-heading-0.1` | Yaw rad of the dual-antenna baseline (ENU, east is 0, counterclockwise positive), pitch rad (REP-103), and the variance of each. No roll |
| gnss_velocity (optional) | `coaria/gnss-velocity-0.1` | Velocity of the antenna point v_e, v_n, v_u m/s (map ENU axes), and the variance of each |
| track_speed (tracked machines) | `coaria/track-speed-0.1` | Circumferential speed m/s of the tracks (left / right) (forward positive; roller angular velocity × radius, no slip) |

- `stamp` is the **acquisition time**. The value is published after the declared delay (quantized to ticks).
- A missing measurement is represented by not publishing a frame, and it is counted. No zero filling.
- Rates, delays, noise and mount positions are all provisional examples, not real-machine values.
- A sensor suite describes mounts with the logical links and joints of the machine type (`SensorSuite.machine`, default `wheel_loader`). cad_backhoe, cad_backhoe20, cad_dozer and cad_truck use URDF names (`coaria.machines.site_machine_io`) and are added, without a profile, to joint-level commands with `SensorSuiteBackend`. Both the dynamic and kinematic variants.
- `INTERFACE_VERSION` 0.4.0.

LiDAR (ROS 2, provisional): `/<m>/sensors/lidar/<name>`, `sensor_msgs/PointCloud2`, x y z intensity float32 (16 bytes/point, height 1, unordered), 10 Hz by default, `frame_id = lidar_<name>`, stamp = acquisition time of the tick at which the scan was fired, and a per-epoch sequence in `frame_info`. By default it sees only the ground surface: the T0 height field, with the proxy height field of the particles overlaid when a particle patch exists (`display_height`, [granular_entities.md](granular_entities.md) §3.4), and the flat ground outside the grid. The backend interface is `enable_lidar_drain` / `drain_lidar` / `flush_lidar` / `lidar_extrinsics` (`SensorFrame`, encoding `xyzi_f32`, (M, 4) float32), and it is not put into `observe().sensors`. In a scene of named machines (`MachineScene`) the clouds and the frames of the sensor suite come in the `sensors` of the `Observation` of their machine, each once, and in ROS `frame_id` is `<name>/<frame>`. Ring and per-point time are opt-in (`--lidar-fields xyzirt` / `lidar_fields="xyzirt"`, provisional): Velodyne-style, after x y z intensity come `ring` (uint16, offset 16, channel number of the pattern) and `time` (float32, offset 18, seconds from the stamp = azimuth / 360° × 1 / lidar_hz; the whole scan uses one pose, so there is no motion skew), 22 bytes/point. The backend interface uses encoding `xyzirt_f32`, (M, 6) float32 (ring is an integer-valued float32). The default stays `xyzi`. Objects other than the terrain are opt-in (`--lidar-objects scene|all` / `lidar_objects`): the truck (its display mesh and the payload), rigid grains (spheres), and with `all` the links of the own machine. The machine and truck are hit as the same display (visual) triangle meshes as rendering. Object poses are used only for drawing and are not put into the Observation. The default is `off` (terrain only; output unchanged). Ordered point clouds are not added until agreed with the real-machine integrator.

### Policy camera (ego, provisional)

A forward-facing camera fixed to the machine, fed to policies such as VLAs. It is treated the same as a camera retrofitted to a real machine.

- Name: `SensorFrame.name = "camera_ego"`, `frame_id = "camera_ego_optical"` (REP-103 optical frame: z forward, x right, y down). The multi-machine demo (`genesis_fleet`) uses `ego_excavator`, `ego_loader`, `ego_truck_a`, `ego_truck_b`. In a scene of named machines (`MachineScene`) the camera is called `ego_<name>`, and the `Observation` of that machine holds its image as `camera_ego`.
- Mount: extrinsics fixed to the machine frame (`coaria.robots.camera_mounts.EGO_MOUNTS`, parent frame, xyz, rpy). It does not follow the work equipment. It yaws, pitches and rolls with its parent frame, and on the excavator (backhoe) it also turns with the swing.
  - Wheel loader: rear body (`base`, center of the rear axle). The cab is on the rear body, so this is the view of the operator seat or a retrofitted camera. When steering, the bucket moves sideways in the image.
  - Hydraulic excavator: upper swing body (`spec.extra["body_link"]`).
  - Bulldozer and dump truck: body (`base`).
  - The values are just in front of the front edge of the cab roof (outside the glass; only cad_dozer uses the front edge of the hood so that the blade is visible), provisional values chosen from the mesh extents and images. They are not matched to a real-machine mount. They can be replaced with the `ego_mount` setting (`CameraMount` or dict) (intended for extrinsics calibrated on a real machine). Local machine models (models that are not distributed) have no mount, and specifying `ego` raises `ValueError`.
- Intrinsics: the resolution is `camera_res` (default 640×360), and the vertical field of view is the per-mount `vfov_deg` (55–75°). Neither changes during a run. The pinhole $K$ is $f = (h/2)/\tan(\mathrm{vfov}/2)$, $c = (w/2, h/2)$ (`coaria.rendering.ego_camera.pinhole_K`). Lens distortion is added only with `render_randomize`, and its parameters are reported.
- Rate: `camera_hz` (default 20 Hz). `stamp` is the render time (acquisition time). The site scene (`SiteSimulator`) and the multi-machine demo (`FleetSimulator`) do not publish `SensorFrame`; they hold the acquisition time in `frame_stamps[name]` (integer ns of simulated time) with the same name as `frames[name]`. With asynchronous rendering, frames arrive with the time of one period earlier.
- Data: `rgb8`, HWC, uint8, CPU.
- No ground truth: the camera's world pose is not put into the Observation. Only the static extrinsics are included, which can also be obtained on a real machine by calibration. No debug markers (ground-truth points, arrows) are drawn in the image.
- Version: the ego camera is expressed with the existing types and names of `Observation` and `SensorFrame`; `INTERFACE_VERSION` stays 0.4.0. It is not declared in the machine_io sensor suites (`configs/machine_io/suites/`) (images do not pass through machine_io; declaring it would change the "unsupported" count and the suite hash). Images enter a LeRobot dataset through the recordings of `coaria.adapters.lerobot`.
- ROS 2 (provisional, opt-in `--cameras`): `/<m>/sensors/camera/<cam>/image_raw` (`sensor_msgs/Image`, rgb8), `camera_info` (`sensor_msgs/CameraInfo`, the $K$ above, no distortion), `frame_info` (`coaria_io_msgs/SensorFrameInfo`: epoch and a sequence counted from 0 per epoch). All three have header.stamp = acquisition time and frame_id = `camera_<cam>_optical`. They are made from the same `SensorFrame` as the direct path (in lockstep, images at the same time are identical to the direct path down to the pixel). Images are not zero-copy (copied once into the ROS message, and rclpy serializes them).
  - The mount of a camera fixed to the machine (`ego`) is published with `--publish-tf-static` on `/tf_static` as `rear_body` → `camera_ego_optical` (static extrinsics also obtainable by calibration on a real machine; one message, the same as the sensor suite mounts). It is not published for world-fixed or following presets (`side`, `chase`, and so on), because that pose would be ground truth, so their frame_id cannot be resolved.
  - In lockstep, no images are lost. With asynchronous rendering, images arrive one render late, so on reset and stop the image being rendered is awaited and published with its epoch, and then the synchronization marker for the same time is published again.
- Delivery of all frames: `observe()` gives only the newest frame per camera. When the frames in the middle of a multi-tick `step` are also needed, receive all of them in acquisition order with the backend's `enable_frame_drain(maxlen)` / `drain_frames()` (bounded; overflow is counted). The received arrays belong to the receiver (the backend never writes to them again).
- Depth images (provisional, opt-in `depth_cameras` / `--depth-cameras`, none by default): `drain_frames()` delivers, right after the color frame, a `SensorFrame` with the same name (`camera_<cam>`), the same stamp and the same frame_id (encoding `32FC1`, (h, w) float32, m). The value is the distance along the optical axis (z, REP-118), not the ray length. Pixels where nothing is drawn (nothing up to the far plane at 600 m) are +inf (NaN is not used). It is the rasterized geometry itself, not passed through the camera model (noise, blur, JPEG and so on). It is not put into `observe().sensors`. In ROS 2 it is `/<m>/sensors/camera/<cam>/depth` (`sensor_msgs/Image` 32FC1), and header, `camera_info` and `frame_info` are the same as those of `image_raw` of the same camera (once per frame). Only with the rasterizer and supersample 1 (the ray tracer and supersample are rejected).

## Reset (ROS 2, provisional)

`/<m>/reset` (`coaria_msgs/srv/Reset`: `int64 seed` → `bool success`, `string message`, `uint32 epoch`, `MachineFeedback feedback`). At a tick boundary it resets the backend, sets simulated time to 0 and the epoch to +1. Pending commands (the realtime slot, the lockstep FIFO) and images of the old epoch are discarded and counted. After a reset, commands with the old epoch are rejected ("Time and expiry" above). The lockstep command topic is bound to the current epoch; commands of other epochs are rejected on arrival, and their sequence does not satisfy the `wait_sequence` of `step` (the sequence can restart from 0 in the new epoch). `/clock` returns to 0. This is the reset of SimulationBackend and is not required of a real machine. A bridge of a scene with several machines has one reset for all of them, `/sim/reset` (`coaria_msgs/srv/SceneReset`), with the same rules ([ros2.md](ros2.md) §20).

The following is the policy for large data such as images and point clouds (not implemented). No unnecessary CPU/GPU conversion. The current code has descriptors only; buffer ownership, leases, CUDA events and time synchronization are not implemented. Consistency and reuse conditions are to be settled before implementation.

The basis is compliance with ROS REP-103. base is x forward, y left, z up. The camera optical frame is z forward, x right, y down. Quaternions are xyzw (stated explicitly when introduced). The extrinsics of GNSS/IMU/LiDAR/cameras are matched to the real machine. Candidates: images RGB uint8 HWC, LiDAR XYZ(+intensity) float32. The real-machine scan format and ring/point times are to be agreed separately. Missing data and invalid values are made explicit and not hidden by zero filling. Ground truth (exact soil volume, terrain, true pose) is separated from the Observation for policies.

## Compatibility checks

Record the contract version, and do not implicitly convert between different versions. Check the same observation names, units, array order, Action meaning, time, control period and sensor availability.

## Glossary

The names and terms used in the code and the documents. The first table lists the names that contract 0.4.0 changed; the second defines terms that are easy to misread.

### Names renamed in contract 0.4.0

Names fixed by contract 0.4.0 (the render settings, the run scripts' `--machine` and the ROS bridge's `--motion` were changed during 0.4.x). The new name is the canonical one; the old name in the second column is still accepted as a deprecated alias (CLI: mapped, with one warning line; Python: `DeprecationWarning`; YAML / TOML: either key, both = error; report.json / CSV readers: both). Recorded data (`docs/bench/`, recorded report.json) keep the names they were written with. The aliases are removed in the contract revision after 0.4.

| Name | Old name (still accepted) | Meaning | Where used |
|---|---|---|---|
| motion model: `--motion kinematic\|dynamic`; kinematic motion model / dynamic motion model (the two variants) | `--dynamics kinematic\|physical` (`physical` = `dynamic`); the ROS bridge's, `shm_host`'s and the ROS benchmarks' `--site-motion` / `--site-dynamics` (`physical` = `dynamic`; every machine except the wheel loader, for which they are ignored, with a note); config `dynamics`, `site_motion` / `site_dynamics` (`BridgeConfig.site_motion`, `make_backend(site_motion=...)`); report `dynamics`, `physical` | How a machine moves: kinematic motion model = the pose is set directly from the command (no forces); dynamic motion model = Genesis solves the machine as rigid bodies from forces and torques. A machine with both is said to have the kinematic and the dynamic motion model | `run_dig.py`, `run_truck_loading.py`, `run_site.py`, `run_fleet.py`, `viz_lidar.py` (`--motion`); ROS bridge, `shm_host`, ROS benchmarks (`--motion` for every machine; unset = the machine's default: `dynamic` (the only one the bridge hosts for the wheel loader); `kinematic` for a machine package without a dynamic model); `GenesisWLConfig` / `SiteConfig` / `FleetConfig.motion`, `BridgeConfig.motion`, `make_backend(motion=...)`; report.json `motion`, `dynamic_summary`; demo manifest `[motion.*]` |
| machine of the run scripts: `--machine` | `--model` (`run_dig.py`, `run_truck_loading.py`, `measure_machine_response.py`, `granular_probe_wl.py`); report.json `model` (still written, same value) | The machine a run script runs. The ROS bridge keeps `--model` (the machine) and `--machine` (the topic namespace) | `run_dig.py`, `run_truck_loading.py`, `run_site.py`, `measure_machine_response.py`, `granular_probe_wl.py` (`--machine`); positional argument `machine` of `calibrate_dig_boom.py` / `calibrate_bucket_kinematics.py`; report.json `machine` |
| controller (low-level controller) | `encoder` (`EncoderSpec`, `CommandEncoder`, profile key `encoder:`, `encoder_node`, `<ns>/encoder_status`) | The machine I/O component that turns INTENT into RAW commands. "Encoder" alone means a sensor (`joint_encoder`). The Protocol method `encode()` and `EncodeInfo` keep their names | `coaria.machine_io.controllers`, `ControllerSpec`, `ActuationProfile.controller`, profile format 0.2 `controller:`, ROS `controller_node`, `<ns>/controller_status` |
| `state_source`: `ideal` / `measured` | `privileged` (= `ideal`) | `ideal`: noise-free simulator values of quantities a real machine can measure (simulation only). `measured`: only values the machine reports (RAW outputs through the profile's delay, noise and resolution). **Ground truth**: quantities a real machine cannot measure (soil volume, terrain, the load in the bed, cutting-edge position, the true pose); never in `Observation`, only in `ground_truth()` / `SiteGroundTruth` for evaluation. "Privileged data / taps" in comments still means "available only in simulation" | `Capabilities.state_source` ("Where observation values come from" above) |
| machine kind `dump_truck` | `carrier` (`CarrierScenario`, `CarrierLoadPolicy`, "crawler carrier") | The wheeled dump truck (`cad_truck`) | `SiteMachineSpec.kind`, granular profile `machines:` keys, `DumpTruckScenario`, `DumpTruckLoadPolicy` |
| grains, grain pool (rigid grain pool) | rocks (`--rocks`, `--show-parked-rocks`, `RockPool`, `rock_pool`, `rock_spawn_rate`, `rock_cut_fraction`, `rock_settle_time`, `rock_bucket_max`, `hide_parked_rocks`; report `rock_pool`, `rock_stats`, `timing_s.rocks`) | Genesis rigid spheres that carry the material's lumps (all materials) | `--grains`, `--show-parked-grains`, `GrainPool`, `grain_pool`, `grain_*`, `hide_parked_grains`; report.json `grain_pool_size`, `grain_stats`, `timing_s.grains` |
| display stones: `display_stone_diameter` | `Material.rock_diameter` | Size (min, max) of the display-only stones on the terrain surface and in the payload (no physics; unrelated to the grain pool) | `Material` (terrain materials) |
| bridge render mode `auto` | `async` | The ROS bridge's `--render-mode` default: the wheel loader renders in its render worker process; cad_backhoe, cad_backhoe20, cad_dozer and cad_truck use `split` in realtime and the deferred read-back in lockstep / direct. Only the bridge's value: `run_*.py --render async` (the render worker) keeps its name | ROS bridge `--render-mode`, `BridgeConfig.render_mode`, ROS benchmarks |
| render settings: `--renderer rasterizer\|raytracer\|nyx` × `--quality fast\|balanced\|camera` | `--quality photo` (= `--quality camera`), `--quality raytrace` (= `--renderer raytracer --quality camera`); the same values of `render_quality` and the bridge's `--render-quality` | The renderer is the rendering method (rasterizer: real time; raytracer: LuisaRender path tracing, offline; nyx: Nyx path tracing, experimental), the quality is the look (`camera`: camera-like post-processing). The ray tracer offers only `camera`, nyx `balanced` and `camera`; an unset quality is the renderer's default (`fast` / `camera` / `balanced`). Demo cell ids and the RTF tables keep the cell names `photo` / `raytrace` | `run_dig.py`, `run_truck_loading.py`, `run_site.py`, `run_fleet.py` (`--renderer`, `--quality`); ROS bridge (`--renderer`, `--render-quality`); `GenesisWLConfig` / `SiteConfig` / `FleetConfig` / `BridgeConfig` `renderer`, `render_quality`; `coaria.rendering.render_quality`; report.json `renderer`, `quality` |

### Terms

| Term | Meaning | Not to be confused with |
|---|---|---|
| encoder / controller | "Encoder" alone means a sensor that measures a joint angle or speed (`joint_encoder`, `articulation_encoder`). The machine I/O component that turns INTENT into RAW is the controller (table above) | `--camera-encoder` (image compression) |
| ground truth / ideal value / measured value | Ground truth: exact simulator quantities a real machine cannot measure (pose, terrain, soil volume, load); never in `Observation`. Ideal value (`state_source="ideal"`): noise-free value of a quantity a real machine can measure. Measured value (`"measured"`): only what the machine reports, through the profile's delay, noise and resolution | "Privileged" in comments means "available only in simulation" |
| grain, grain pool / rock / display stone | Grain: one rigid body of the rigid grain pool (soil clods, crushed stone grains, rocks; all materials). Rock: the material `coarse_rock`, and the old name of the grain flags. Display stone: drawn only, no physics | – |
| clock domain (`ClockDomain`, `Stamp.domain`) | The clock a stamp belongs to: `SIM` / `ROS` / `REPLAY` / `STEADY`. Commands and observations are compared only within one clock domain and epoch ("Time and expiry" above). Rough ROS 2 counterparts (provisional, not checked by code): `SIM` = simulation time (ROS time driven by `/clock`, `use_sim_time`), `ROS` = ROS time (`RCL_ROS_TIME`), `REPLAY` = time of played-back recorded data, `STEADY` = monotonic clock (`RCL_STEADY_TIME`) (`core/contracts.py`, `validate_command`) | – |
| tick (physics step) / control step / camera period | Tick = one physics step, 10 ms (100 Hz, 2 Genesis substeps). Control step = one `step()` call, 5 ticks (20 Hz): command, terrain update and camera period. `--render sync` / `deferred` render inside the control step at the camera period, not every tick | – |
| motion model: kinematic motion model / dynamic motion model | Kinematic motion model: the pose is computed from the command and written directly (no forces). Dynamic motion model: Genesis solves the machine as rigid bodies under forces and torques. Kinematics and dynamics are both ways of describing motion; neither is "the physics" | – |
| variant | The kinematic or dynamic version of the same machine model in the same scene (kinematic variant / dynamic variant) | A release version, a model revision or a contract version |
| cell | (1) T0 grid cell; `--cell` is its size in m. (2) A demo recording item in `configs/demos/manifest.toml` (`[[cell]]`, cell id). In tables, write "the same conditions", not "the same cell" | – |
| volume ledger | The T0 balance of bulk (loose) volume in m³ (`ground_volume`, `payload_volume`, `dynamic_volume`). Firm soil, not dug yet, counts as the loose soil it becomes. Mass follows only through the bulk density | A mass balance |
| packing porosity (`GrainSpec.porosity`) | Voids between particles in the pile a grain stands for; ledger bulk volume of a grain = hull volume / (1 − porosity) | Porosity inside a grain |
| cohesion / bond damping rate | Grain bonds of the rigid grain pool (soil): cohesion [Pa] holds grains together, the bond damping rate [1/s] damps their relative motion (viscous damping). `--grain-cohesion` scales both | The viscosity of a fluid |
| ego camera | Camera fixed to the machine frame, facing forward; policy input | The `front` preset (a fixed world view from diagonally in front) |
| deferred readback (`--render deferred`) | The image is rendered in the control step and read back at the next camera period (one period late, with its acquisition stamp) | Deferred shading (a lighting technique) |
| image post-processing (`CameraModel`, `--randomize-camera`) | Camera-like processing after rendering (exposure, white balance, lens, noise, JPEG; sky and haze from depth). `--randomize-camera` changes only these parameters | A projection model (intrinsics); camera pose or field-of-view randomization |
| excavator (backhoe) | Hydraulic excavator; model ids keep `backhoe` (`cad_backhoe`, `cad_backhoe20`) | A backhoe loader |
| wheel loader phases | approach, crowd, curl, reverse, dump (Japanese: 接近、押し込み、巻き込み、後退、放土) | – |
| blade load | Soil pushed ahead of the dozer blade (berm) | – |
| dump truck bed | The tilting body of the dump truck (`VesselLoad` holds its payload) | – |
| real-machine integrator | The party that connects COARIA to a real machine and agrees the contract | A numerical integrator |
| maintainer | Person who maintains this repository (public documents) | – |
