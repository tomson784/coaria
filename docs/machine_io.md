# Machine I/O: the input/output contract between algorithms and machines (provisional)

English | [日本語](machine_io.ja.md)

This document explains how COARIA fixes "commands from the algorithm to the machine" and "sensor values from the machine to the algorithm" in per-machine files (the profile and the sensor suite).

> **Provisional**: all numbers here (curves, rates, delays, noise, mount positions) are examples and are not data from any real machine. `wl_*_example` are example configurations that assume a generic wheel loader and are not the specification of any product. They are not fixed until agreed with the real-machine integrator.
>
> **Scope**: COARIA provides the simulation side and the converter (the low-level controller, INTENT → RAW). Drivers for machine hardware (serial, CAN, PWM output) are not included; §10 shows the interface (`RawCommandSink`). The fallback on expiry is a simulation convention.

Status: provisional. **Implemented**: core (the profile and sensor suite files §4, §5, calibration, controller, ActuatorModel, example CAN encoding, sensor models, `MachineIoBackend`, the direct path and the GNSS samples §8, the `check` command), Genesis `sensor_taps()`, the ROS 2 parts (§7: profile mode of the SIM bridge, the controller node, the sample nodes, `coaria_io_msgs`), Docker (`coaria:ros2-mio`, the opt-in overlay for local models §11). Verified with Mock and with Genesis cad_wl (§4.6). **Not available**: relay to the command type of a real machine, RAW profiles for the excavator and the other machines (joint-level commands and sensor suites: §4.8), runs with local models (only the opt-in mechanism is verified).

> **Joint-level commands**: there is also a form that receives your own signals over ROS 2 and turns them into direct commands to the Genesis joints (including the wheels) without going through COARIA's drive model. The conversion is swapped in by the developer ([ros2.md](ros2.md) §16, `coaria.joint_io`). This is a different path from the profiles in this document (RAW → normalized input → drive model), and the two cannot be used at the same time.

> **Writing your machine's control I/O**: how to choose between a profile, a joint converter and the external topic mapping is in [extending/control_io.md](extending/control_io.md).

## Contents

<!-- toc:start -->
- [1. Overall shape](#1-overall-shape)
- [2. The three layers and the kinds](#2-the-three-layers-and-the-kinds)
- [3. Intent schema `wheel_loader_intent/0.1` (provisional)](#3-intent-schema-wheel_loader_intent01-provisional)
- [4. Profile files (`configs/machine_io/profiles/*.yaml`)](#4-profile-files-configsmachine_ioprofilesyaml)
  - [4.1 `ecu` example (`wl_ecu_example.yaml`, valve PWM duty % and J1939 accelerator %)](#41-ecu-example-wl_ecu_exampleyaml-valve-pwm-duty--and-j1939-accelerator-)
  - [4.2 `joint_rate` example (`wl_joint_rate_example.yaml`, angular velocity input)](#42-joint_rate-example-wl_joint_rate_exampleyaml-angular-velocity-input)
  - [4.3 `cab_lever` example (`wl_cab_lever_example.yaml`, lever displacement)](#43-cab_lever-example-wl_cab_lever_exampleyaml-lever-displacement)
  - [4.4 Default (`cad_wl_canonical.yaml`)](#44-default-cad_wl_canonicalyaml)
  - [4.5 Public CAD wheel loader (`cad_wl_canonical.yaml` and `cad_wl_basic.yaml`)](#45-public-cad-wheel-loader-cad_wl_canonicalyaml-and-cad_wl_basicyaml)
  - [4.6 Verification of cad_wl in Genesis](#46-verification-of-cad_wl-in-genesis)
  - [4.7 Optional GNSS heading and velocity (`cad_wl_gnss_heading.yaml`)](#47-optional-gnss-heading-and-velocity-cad_wl_gnss_headingyaml)
  - [4.8 Sensor suites for joint-level commands (`cad_backhoe_basic` etc.)](#48-sensor-suites-for-joint-level-commands-cad_backhoe_basic-etc)
- [5. Sensor suite files (`configs/machine_io/suites/*.yaml`)](#5-sensor-suite-files-configsmachine_iosuitesyaml)
- [6. Time, expiry and epoch](#6-time-expiry-and-epoch)
- [7. ROS 2 topics](#7-ros-2-topics)
  - [7.1 Nodes and how to start them](#71-nodes-and-how-to-start-them)
  - [7.2 Docker](#72-docker)
  - [7.3 Remapping to the topic names of a real-machine stack (opt-in, provisional)](#73-remapping-to-the-topic-names-of-a-real-machine-stack-opt-in-provisional)
- [8. Direct path (without ROS)](#8-direct-path-without-ros)
- [9. Adding a profile for your own machine](#9-adding-a-profile-for-your-own-machine)
- [10. How to connect a real-machine driver (not implemented)](#10-how-to-connect-a-real-machine-driver-not-implemented)
- [11. Opt-in for local models (not distributed)](#11-opt-in-for-local-models-not-distributed)
- [12. Out of scope](#12-out-of-scope)
- [13. E2E measurement (cad_wl, provisional parameters, one run each)](#13-e2e-measurement-cad_wl-provisional-parameters-one-run-each)
  - [13.1 Local models (not distributed)](#131-local-models-not-distributed)
- [14. Properties of the Genesis IMU acceleration (cad_wl, one run)](#14-properties-of-the-genesis-imu-acceleration-cad_wl-one-run)
<!-- toc:end -->

## 1. Overall shape

```mermaid
flowchart LR
  subgraph ALG["Algorithm side (user code; usable in the same form on a real machine)"]
    PP["Path following / planning<br/>(speed, yaw rate, implement speed)"]
    LOC["Localization etc.<br/>(user algorithm)"]
    ENC["CommandController<br/>(profile-specific)"]
    PP -- "INTENT<br/>wheel_loader_intent/0.1" --> ENC
    LOC --> PP
  end
  ENC == "RAW (fixed contract)<br/>e.g. wl_ecu_example/0.2: %, enum" ==> RX
  subgraph SIM["Machine side: COARIA simulation"]
    RX["Receive and validate<br/>expiry → RAW fallback"]
    ACT["ActuatorModel<br/>delay, first-order lag, calibration"]
    DRV["WheelLoaderDrive<br/>engine, hydraulics, traction"]
    PHY["Genesis / Mock"]
    SMP["SensorSampler<br/>(sensor suite)"]
    RX --> ACT -- "CANONICAL<br/>wheel_loader/0.1" --> DRV --> PHY
    PHY -- "sensor_taps (privileged, not exposed)" --> SMP
  end
  SMP == "Sensor values (fixed contract)<br/>GNSS ×2, IMU, joint encoders, wheel speed" ==> LOC
  RX -- "MachineFeedback (RAW outputs only)" --> ENC
  ENC -. "Real machine (not implemented): user driver → serial / CAN / PWM" .-> REAL["Real machine"]
```

In ASCII:

```
[path following] --INTENT--> [CommandController] ==RAW==> [validate → ActuatorModel → WheelLoaderDrive → Genesis]
                              ^                                            |
                              |                MachineFeedback(RAW outputs)|  sensor_taps (privileged)
                              +--------------------------------------------+       |
[localization] <==sensor values (GNSS, IMU, joint encoders, wheel speed)== [SensorSampler] <-+
```

What is fixed are **the two thick lines**:

1. **RAW schema**: the format of the input the real machine accepts (channel names, units, ranges, neutral values, fallback).
2. **Sensor suite**: the predefined sensors the simulation returns (type, mount position, rate, delay, noise, message).

The intent (INTENT) and the low-level controller (controller, INTENT → RAW) are a reference layer that COARIA provides. Your own code may take the controller's place and output RAW directly.

Terms: "encoder" alone means a sensor (`joint_encoder`: joint angle). The INTENT → RAW component is the controller (deprecated alias during contract 0.4.x: `encoder`; the `encoder:` key in §4, `encoder_status` and `encoder_node` in §7).

## 2. The three layers and the kinds

| Layer | Schema role | Example | Who produces it |
|---|---|---|---|
| Intent | `intent` | `wheel_loader_intent/0.1` (vehicle speed m/s, yaw rate rad/s, boom and bucket angular velocity rad/s) | Path following, planning |
| Raw command | `raw` | `wl_ecu_example/0.2` (valve duty %, pedal %, FNR) | Controller (or the user's own code) |
| Normalized input | `canonical` | `wheel_loader/0.1` (lever and pedal amounts of the machine-level commands) | Inside the simulation (ActuatorModel) |

Every layer is carried in the same type `MachineCommand` (stamp, exclusive expiry, epoch, strictly increasing sequence, names and values). Out-of-range, non-finite and disallowed discrete values are **rejected**, not clipped.

Profile kinds (`kind`):

| kind | Input format of the real machine | RAW example | Model on the simulation side |
|---|---|---|---|
| `ecu` | Electrical signals to the vehicle ECU (electronic control unit: the on-board computer that controls the engine, transmission and hydraulics with electrical signals) (PWM duty, voltage, current) or ECU values such as a J1939 pedal position. CAN can be added as an encoding | `steer_valve` %, `accel_pedal_pct` %, `fnr` enum | Calibration (curves) + dead time, first-order lag, rate limit |
| `joint_rate` | Machines that accept joint angular velocities and travel speed (a low-level controller on the machine side) | `articulation_rate` rad/s, `travel_speed` m/s | Model of the machine's low-level controller (velocity tracking) |
| `cab_lever` | Retrofit that mechanically moves the levers and pedals in the operator's seat | `steer_lever` deg, `brake_pedal` deg | Retrofit actuators (delay, backlash) + linkage |

## 3. Intent schema `wheel_loader_intent/0.1` (provisional)

| Channel | Unit | Range | Neutral | Meaning |
|---|---|---|---|---|
| `vehicle_velocity` | m/s | -15–15 | 0 | Forward is positive |
| `yaw_rate` | rad/s | -2–2 | 0 | Yaw rate of the rear body (the reference body). Counterclockwise (CCW) is positive. Same as `angular.z` of `cmd_vel` |
| `boom_velocity` | rad/s | -1.5–1.5 | 0 | Raise is positive |
| `bucket_velocity` | rad/s | -2–2 | 0 | Curl (tilt back) is positive |

- The fallback is all 0 (= hold: stop and brake, hold the articulation and the implement).
- The articulation angle target is computed from the curvature κ = ω / v with the articulated geometry (rear axle → hinge, hinge → front axle). When |v| < `v_eps`, the previous target is kept (same as `twist_to_articulation`). The articulation angle is limited to ±40° (`ARTICULATION_LIMIT_RAD`).
- Position targets of the implement are turned into angular velocities on the algorithm side with `position_rate` (at the ROS convenience inputs, the controller node does this using the joint encoder values; §7).

## 4. Profile files (`configs/machine_io/profiles/*.yaml`)

Common rules:

- Unknown keys are errors. The unit of each number is explicit in the key name or in `unit`.
- The file format is `coaria.machine_io.profile/0.2`: the INTENT → RAW section is `controller:`. Deprecated aliases (during contract 0.4.x): files of format `0.1`, and the key `encoder:` as an alias of `controller:` (accepted under either format with a deprecation warning; both keys in one file are an error).
- The neutral value and fallback of `raw.inputs` must be in range, `maps_to` of `calibration` must exist in the normalized schema, and every input of the normalized schema must be covered by a RAW channel or by `constants`.
- A `curve` is a piecewise-linear table `[[raw, fraction], ...]`; raw is strictly increasing and fraction is monotonic (increasing or decreasing). A flat segment (the same fraction repeated) is a dead band, and the inverse map (fraction → raw) returns the midpoint of that segment. Raw values outside the table map to the end fraction (simulation side; the range check on receive is separate).
- The fingerprint `sha256` is computed from the loaded and normalized content (JSON with sorted keys). In ROS it is distributed on `<ns>/machine_io/info`, and the controller and the simulation do not run unless they match.
- `${ENV}` expansion is done only in `identified.path`. If the variable is not set, it is an error (it does not silently run with assumed values; to run with assumed values, use `path: null`). Identified-value files are read only from outside the repository or from under the gitignored `configs/local/` (other places in the repository are errors, to prevent accidental commits). An identified-value file may only contain `actuators:` (it overrides with the same shape; other keys are errors). Load errors show only key names and do not print identified values.
- Each output in `raw.outputs` can have `noise_std` (standard deviation per report, same unit), `quantum` (resolution) and `latency_s` (report delay; rounded to ticks). The simulation passes the output through these before putting it in `feedback`. **Outputs without them are idealized values** (the simulation state itself; the same quality as ground truth). Discrete outputs (such as the FNR state) only take `latency_s`. For `kind: canonical`, the same keys are written in `output_models:`. The shipped profiles give assumed values to every output the controller reads.
- `geometry` can add `articulation_limit_deg` (upper limit of intent → articulation target, default 40 degrees. With `from_model` it is min(40 degrees, the model's joint stop), and this value can only narrow it; §11).
- The `type` of `actuators` decides which dynamics are used: `identity` has no `deadtime_s`, `tau_s` or `rate_limit_per_s`; `deadtime` has no `tau_s` or `rate_limit_per_s` (writing them is an error). `joint_rate` only has the single `default` (model of the machine's own low-level controller; per-channel settings are errors).
- The keys allowed in `controller:` are `type`, `tracker`, `feedback`, `saturation`, `resolution`, `articulation_kp` (joint_rate) and `sensor_timeout_s` (default 2 periods = 100 ms; if only older feedback is available, fallback). When a profile is bound to a sensor suite, "rate + delay + 1 tick < `sensor_timeout_s`" is checked for each sensor used as a `sensor:` source (an error if not met, so that it does not silently keep falling back).
- `actuators.signal_loss` only accepts `null` (the ECU's behavior on signal loss is undecided; anything other than null is an error). `speed_loop` of `servo_rate` only accepts `tracker`, and `ff` accepts `valve_inverse` or `none`.
- `byte_order: big` of `can` is a simplified layout (the 8 bytes are treated as a big-endian integer, and `start_bit` counts from its least significant bit). It differs from the Motorola start-bit convention of DBC. Check the bit positions against the real machine's DBC.
- `kind: canonical` (`cad_wl_canonical`) has no `raw`, `calibration` or `constants`. The RAW schema ID becomes `wheel_loader/0.1`, the same as the normalized schema (separate from the profile ID).

### 4.1 `ecu` example (`wl_ecu_example.yaml`, valve PWM duty % and J1939 accelerator %)

The example corresponds to no particular machine. The raw signal formats follow public documents; the other values (timing, actuator response, ECU report noise, the CAN frames other than EEC2) are invented examples.

Sources of the example:

- Valve channels (`steer_valve`, `boom_valve`, `bucket_valve`): Danfoss, "PVE Series 4 for PVG 32/100/120 and PVHC, Technical Information", BC152886484010en-000910, April 2020, section "PVE Control". The document gives two ways to command the electro-hydraulic actuator: the voltage ratio U<sub>S</sub>/U<sub>DC</sub> (neutral 0.5, P→A 0.5 to 0.25, P→B 0.5 to 0.75) or the PWM duty cycle (neutral 50 %, A 25 %, B 75 %; recommended PWM frequency above 1 kHz for PVEA/H/S/U). The example uses the duty cycle in percent. The document states no dead band, so the example has none; which side (A or B) is negative is a convention of this example.
- Accelerator (`accel_pedal_pct`): SAE J1939 SPN 91 "Accelerator Pedal Position 1" in EEC2 (PGN 61443 = 0xF003), 0 to 100 %, 0.4 %/bit, offset 0, byte 2, as listed in the public FMS-Standard description, version 02.00 (2010-11-11).
- Brake (`brake_pct`, 0 to 100 %), `fnr` and `parking` are generic channels without a particular source.
- References: [references.md](references.md) [14][15].

```yaml
format: coaria.machine_io.profile/0.2     # file format version
profile:
  id: wl_ecu_example                       # machine name of the RAW schema. Schema ID is "wl_ecu_example/0.2"
  version: "0.2"
  kind: ecu                                # ecu | joint_rate | cab_lever
  canonical: wheel_loader/0.1              # normalized schema inside the simulation
  intent: wheel_loader_intent/0.1
  sensor_suite: wl_full_example/0.1        # ID in configs/machine_io/suites/
  provisional: true                        # not data from a real machine
  doc: "汎用ホイールローダの ECU 構成の例（公開資料の信号形式に基づく。特定の機械ではない）"  # "Example ECU configuration of a generic wheel loader (signal formats from public documents; no particular machine)"
geometry:                                  # used for the intent → articulation angle conversion
  from_model: cad_wl                       # read from the model at run time, or
  # rear_axle_to_hinge_m: 1.55             # give numbers (this on a real machine; values are assumed)
  # hinge_to_front_axle_m: 1.55
  # articulation_limit_deg: 40             # upper limit of the articulation target (40 degrees if omitted)
timing:
  command_hz: 20                           # must divide 100
  ttl_periods: 3                           # expiry = 3 periods = 150 ms (1 to 5)
intent:
  ttl_s: 0.3                               # expiry for the convenience inputs (Twist etc.)
  max_age_s: 0.2                           # stamp acceptance window (age)
  clock_skew_s: 0.01                       # stamp acceptance window (future)
  accept_unstamped: false                  # whether stamp=0 is accepted with the receive time
  v_eps: 0.05                              # below this speed, hold the articulation target
  implement_position_kp: 2.0               # gain that turns JointState position into angular velocity
raw:
  inputs:                                  # this order is the order of the RAW values
    # valves: PWM control as in Danfoss PVE Series 4 (duty cycle %; neutral 50, A side 25, B side 75)
    - {name: steer_valve,     unit: percent, lo: 0,  hi: 100, neutral: 50, doc: "ステア弁 PWM デューティ比"}  # "steering valve PWM duty cycle"
    - {name: boom_valve,      unit: percent, lo: 0,  hi: 100, neutral: 50}
    - {name: bucket_valve,    unit: percent, lo: 0,  hi: 100, neutral: 50}
    # accelerator: SAE J1939 SPN 91 Accelerator Pedal Position 1 (0 to 100 %, 0.4 %/bit)
    - {name: accel_pedal_pct, unit: percent, lo: 0,  hi: 100, neutral: 0, doc: "アクセル開度（J1939 SPN 91）"}  # "accelerator pedal position (J1939 SPN 91)"
    - {name: brake_pct,       unit: percent, lo: 0,  hi: 100, neutral: 0}
    - {name: fnr,             unit: enum,    lo: -1, hi: 1,   neutral: 0, discrete: [-1, 0, 1]}
    - {name: parking,         unit: bool,    lo: 0,  hi: 1,   neutral: 0, discrete: [0, 1]}
  outputs:                                 # only quantities readable from the ECU (chosen from the normalized schema's outputs)
    # noise_std / quantum / latency_s: noise, resolution and delay when the ECU reports (assumed values).
    # If omitted, the value is idealized (the simulation state itself)
    - {name: engine_speed,  from: engine_speed,  noise_std: 5.0,  quantum: 1.0,  latency_s: 0.02}
    - {name: vehicle_speed, from: vehicle_speed, noise_std: 0.02, quantum: 0.01, latency_s: 0.02}
    - {name: pump_pressure, from: pump_pressure, noise_std: 2.0,  quantum: 1.0,  latency_s: 0.02}
    - {name: fnr_state,     from: direction_state,     latency_s: 0.02}
    - {name: parking_state, from: parking_brake_state, latency_s: 0.02}
  fallback: {brake_pct: 100, fnr: 0}       # on expiry (simulation convention)
calibration:                               # RAW ↔ normalized (forward in the simulation, inverse in the controller)
  # valves use the 25 / 50 / 75 % of the document as they are (no dead band). A side negative, B side positive (convention of this example)
  steer_valve:     {maps_to: steering,      curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  boom_valve:      {maps_to: boom_lever,    curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  bucket_valve:    {maps_to: bucket_lever,  curve: [[25, -1.0], [50, 0.0], [75, 1.0]]}
  accel_pedal_pct: {maps_to: accelerator,   curve: [[0, 0.0], [100, 1.0]]}
  brake_pct:       {maps_to: service_brake, curve: [[0, 0.0], [100, 1.0]]}
  fnr:             {maps_to: direction,     table: {-1: -1.0, 0: 0.0, 1: 1.0}}
  parking:         {maps_to: parking_brake, table: {0: 0.0, 1: 1.0}}
constants: {}                              # fixed values of normalized inputs that are not in RAW
controller:
  type: tracker_calibrated                 # intent → TargetTracker → normalized → inverse calibration → saturation, quantization
  tracker: {}                              # overrides of TrackerParams
  feedback:                                # sources of the quantities TargetTracker uses (ground truth cannot be chosen)
    vehicle_speed:      output:vehicle_speed
    articulation_angle: sensor:articulation_encoder
    boom_angle:         sensor:boom_encoder
    bucket_angle:       sensor:bucket_encoder
  saturation:                              # range the controller outputs (the receiver rejects out-of-range values)
    steer_valve: [25, 75]                  # the A-side and B-side ends of the document
    boom_valve: [25, 75]
    bucket_valve: [25, 75]
  resolution: {steer_valve: 0.1, boom_valve: 0.1, bucket_valve: 0.1, brake_pct: 0.4, accel_pedal_pct: 0.4}
actuators:                                 # response on the simulation side (applied to the normalized values)
  default:    {type: deadtime_lag, deadtime_s: 0.04, tau_s: 0.05, rate_limit_per_s: null}
  steer_valve: {type: deadtime_lag, deadtime_s: 0.06, tau_s: 0.08}
  fnr:        {type: deadtime, deadtime_s: 0.2}  # discrete channels have dead time only
  signal_loss: null                        # behavior of the ECU itself on signal loss (to be filled from real-machine documents)
identified:                                # identified values (optional). Read only from outside the repository
  path: null                               # e.g. ${COARIA_PRIVATE_PARAMS}/wl_identified.yaml
can:                                       # optional. Example RAW ↔ CAN frames (not a contract)
  bitrate: 250000                          # 250 kbit/s of J1939
  frames:
    # SAE J1939 EEC2 (PGN 61443 = 0xF003, priority 3; source address 0x00 is an example).
    # SPN 91 Accelerator Pedal Position 1 = byte 2, 0.4 %/bit, offset 0.
    # the other bytes are not used (this codec fills them with 0)
    - id: 0x0CF00300
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: accel_pedal_pct, start_bit: 8, length: 8, factor: 0.4, offset: 0, signed: false}
    # the two frames below are made up for the example (PGNs in the J1939 Proprietary B range; not standard messages)
    - id: 0x18FF1000
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: steer_valve,  start_bit: 0,  length: 16, factor: 0.01, offset: 0, signed: false}
        - {channel: boom_valve,   start_bit: 16, length: 16, factor: 0.01, offset: 0, signed: false}
        - {channel: bucket_valve, start_bit: 32, length: 16, factor: 0.01, offset: 0, signed: false}
      alive_counter: {start_bit: 48, length: 4}
      checksum: {type: xor8, byte: 7}
    - id: 0x18FF1001
      extended: true
      period_ms: 50
      byte_order: little
      signals:
        - {channel: brake_pct, start_bit: 0,  length: 8, factor: 0.4, offset: 0,  signed: false}
        - {channel: fnr,       start_bit: 8,  length: 2, factor: 1,   offset: -1, signed: false}
        - {channel: parking,   start_bit: 10, length: 1, factor: 1,   offset: 0,  signed: false}
      alive_counter: {start_bit: 48, length: 4}
      checksum: {type: xor8, byte: 7}
```

### 4.2 `joint_rate` example (`wl_joint_rate_example.yaml`, angular velocity input)

```yaml
format: coaria.machine_io.profile/0.2
profile:
  id: wl_joint_rate_example
  version: "0.1"
  kind: joint_rate
  canonical: wheel_loader/0.1
  intent: wheel_loader_intent/0.1
  sensor_suite: cad_wl_basic/0.1
  provisional: true
geometry: {from_model: cad_wl}
timing: {command_hz: 20, ttl_periods: 3}
intent: {ttl_s: 0.3, max_age_s: 0.2, clock_skew_s: 0.01, accept_unstamped: false, v_eps: 0.05,
         implement_position_kp: 2.0}
raw:
  inputs:
    - {name: articulation_rate, unit: rad/s, lo: -0.6, hi: 0.6, neutral: 0, doc: "左が正"}  # "left is positive"
    - {name: boom_rate,         unit: rad/s, lo: -1.0, hi: 1.0, neutral: 0}
    - {name: bucket_rate,       unit: rad/s, lo: -1.5, hi: 1.5, neutral: 0}
    - {name: travel_speed,      unit: m/s,   lo: -4.0, hi: 4.0, neutral: 0, doc: "前進が正"}  # "forward is positive"
    - {name: brake,             unit: "1",   lo: 0,    hi: 1,   neutral: 0}
    - {name: parking,           unit: bool,  lo: 0,    hi: 1,   neutral: 0, discrete: [0, 1]}
  outputs:                                  # example quantities reported by the low-level controller (noise, resolution, delay are assumed)
    - {name: articulation_angle, from: articulation_angle, noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: boom_angle,         from: boom_angle,         noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: bucket_angle,       from: bucket_angle,       noise_std: 0.002, quantum: 0.001, latency_s: 0.02}
    - {name: vehicle_speed,      from: vehicle_speed,      noise_std: 0.02,  quantum: 0.01,  latency_s: 0.02}
  fallback: {brake: 1.0}
calibration: {}                             # the normalized inputs are produced by ActuatorModel (low-level controller)
controller:
  type: rate_passthrough                    # intent → articulation target → P gives articulation rate. Others pass through
  articulation_kp: 2.0                      # 1/s
  feedback:
    articulation_angle: output:articulation_angle
  saturation: {}
actuators:
  default:
    type: servo_rate                        # model of the machine's low-level controller
    ff: valve_inverse                       # use the TargetTracker valve inverse map as feedforward
    kp: 0.5                                 # lever / (rad/s)
    ki: 0.0
    speed_loop: tracker                     # travel uses the TargetTracker speed loop (accelerator, brake, FNR)
    deadtime_s: 0.03
    tau_s: 0.05
```

- `servo_rate` reads the joint velocities and the vehicle speed inside the simulation and tracks them. This corresponds to "the machine's own controller reads its own sensors", and the values read are not passed to the algorithm.
- To drive the joints directly, use joint-level commands instead of the profile path (the position, velocity and torque drive modes are in [extending/machine_package_format.md §13](extending/machine_package_format.md#13-kind-custom-a-machine-with-its-own-mechanism-format-2)).

### 4.3 `cab_lever` example (`wl_cab_lever_example.yaml`, lever displacement)

```yaml
format: coaria.machine_io.profile/0.2
profile:
  id: wl_cab_lever_example
  version: "0.1"
  kind: cab_lever
  canonical: wheel_loader/0.1
  intent: wheel_loader_intent/0.1
  sensor_suite: wl_retrofit_example/0.1     # includes retrofitted encoders and wheel speed
  provisional: true
geometry: {from_model: cad_wl}
timing: {command_hz: 20, ttl_periods: 3}
intent: {ttl_s: 0.3, max_age_s: 0.2, clock_skew_s: 0.01, accept_unstamped: false, v_eps: 0.05,
         implement_position_kp: 2.0}
raw:
  inputs:
    - {name: steer_lever, unit: deg, lo: -20, hi: 20, neutral: 0, doc: "左が正"}  # "left is positive"
    - {name: joystick_y,  unit: deg, lo: -20, hi: 20, neutral: 0, doc: "ブーム。手前（上げ）が正"}  # "boom; toward you (raise) is positive"
    - {name: joystick_x,  unit: deg, lo: -20, hi: 20, neutral: 0, doc: "バケット。巻き込みが正"}  # "bucket; curl is positive"
    - {name: accel_pedal, unit: deg, lo: 0,   hi: 25, neutral: 0}
    - {name: brake_pedal, unit: deg, lo: 0,   hi: 25, neutral: 0}
    - {name: fnr_switch,  unit: enum, lo: -1, hi: 1,  neutral: 0, discrete: [-1, 0, 1]}
  outputs: []                               # a retrofit cannot read the ECU
  fallback: {brake_pedal: 25, fnr_switch: 0}
calibration:
  steer_lever: {maps_to: steering,      curve: [[-20, -1.0], [-2, 0.0], [2, 0.0], [20, 1.0]]}
  joystick_y:  {maps_to: boom_lever,    curve: [[-20, -1.0], [-3, 0.0], [3, 0.0], [20, 1.0]]}
  joystick_x:  {maps_to: bucket_lever,  curve: [[-20, -1.0], [-3, 0.0], [3, 0.0], [20, 1.0]]}
  accel_pedal: {maps_to: accelerator,   curve: [[0, 0.0], [2, 0.0], [25, 1.0]]}
  brake_pedal: {maps_to: service_brake, curve: [[0, 0.0], [2, 0.0], [25, 1.0]]}
  fnr_switch:  {maps_to: direction,     table: {-1: -1.0, 0: 0.0, 1: 1.0}}
constants: {parking_brake: 0.0}             # the retrofit does not operate the parking brake
controller:
  type: tracker_calibrated
  tracker: {}
  feedback:                                 # no ECU outputs, so everything comes from retrofitted sensors
    vehicle_speed:      sensor:wheel_speed
    articulation_angle: sensor:articulation_encoder
    boom_angle:         sensor:boom_encoder
    bucket_angle:       sensor:bucket_encoder
  saturation: {}
  resolution: {steer_lever: 0.1, joystick_x: 0.1, joystick_y: 0.1, accel_pedal: 0.1, brake_pedal: 0.1}
actuators:
  default: {type: retrofit_linkage, deadtime_s: 0.05, tau_s: 0.10, rate_limit_per_s: 60.0,
            backlash: 0.5}                  # unit is RAW (deg)
```

### 4.4 Default (`cad_wl_canonical.yaml`)

RAW = the normalized schema `wheel_loader/0.1`, ActuatorModel is the identity, and the controller is the current `TargetTracker`. This is also the behavior when no profile is specified. The 4 outputs the controller reads (vehicle speed, articulation, boom and bucket angles) get assumed noise, resolution and delay (20 ms) in `output_models:` (the path without a specified profile does not get them).

### 4.5 Public CAD wheel loader (`cad_wl_canonical.yaml` and `cad_wl_basic.yaml`)

For `cad_wl` in `assets/models`. `cad_wl_canonical` is the identity profile of §4.4 (with `output_models`), and `cad_wl_basic` is the minimal sensor suite of §5. The following 2 points are specific to cad_wl. Both are provisional, and neither is machine data nor an actual mounting.

- `geometry: {from_model: cad_wl}`: `geometry_from_model("cad_wl")` reads `assets/models/wheel_loader_description/urdf/wheel_loader.urdf` directly (`geometry_from_urdf`; it uses neither the mesh cache nor trimesh). Rear axle → hinge 1.65 m, hinge → front axle 1.65 m, articulation stop ±40° (= COARIA's limit). A test confirmed that the same values result from the copy for the simulator (`cad_models.urdf_text`, with the root moved to the center of the rear axle and the frames rotated to the world axes). An error where `assets/models` does not exist. The name of a wheel-loader machine package also works in `from_model` (read from the articulation joint and the wheels of the package's URDF; [extending/machine_package_format.md](extending/machine_package_format.md)).
- Mount positions (in `cad_wl` coordinates; from the normalized link frames and mesh vertex ranges of the public CAD):

| Sensor | link | xyz (m) | Basis |
|---|---|---|---|
| `gnss_rear` | `rear_body` | (-1.6, 0, 2.3) | The top of the rear hood is about 2.1 m above the ground (x -1.8 to -1.4). 0.2 m above it |
| `gnss_front` | `front_body` | (0.3, 0, 0.8) | Just in front of the hinge (1.15 m above the ground). The top of the front frame is about 0.15 m above the hinge. Behind the boom pivot (1.05 m in front of and 1.0 m above the hinge). z 0.8 is a **virtual pole** about 0.65 m above the top of the front frame (not a mounting surface; it can come between the arms when the boom is raised; only checked visually, no collision) |
| `imu_rear` | `rear_body` | (0, 0, 1.2) | Above the rear axle (the axle center is 0.8 m above the ground) |
| `articulation_encoder`, `wheel_speed` | `rear_body` | (0, 0, 0) | At the origin of `rear_body` |

- Genesis `sensor_taps()` follows the logical links from the joints, so there is no model-specific code for cad_wl either (`rear_body` = the parent link of the articulation joint, `front_body` = `front_frame`). The results of running with cad_wl are in §4.6.
- To use it with the bridge: `--model cad_wl --machine-io-profile cad_wl_canonical`. Whether the profile's `from_model` matches the bridge's `--model` is not checked (a profile for another model does not stop the run; not supported).

### 4.6 Verification of cad_wl in Genesis

`tests/test_ros2_machine_io_genesis_cad_wl.py` (`scripts/ros2_machine_io.sh test-genesis tests/test_ros2_machine_io_genesis_cad_wl.py`, image `coaria:ros2-mio`, CPU physics, flat ground).

- Logical link mapping: `rear_body` → `base_link` (Genesis merges the fixed `base_link_2`), `front_body` → `front_frame`, `boom` → `boom`, `bucket` → `bucket`. Origin offset of `rear_body` (in the base link frame) (0, 0, -0.8). In the reset pose, `rear_body` z 0.020 m, rear axle → hinge 1.650 m, hinge height 1.150 m (matches 1.65 / 1.15 in the URDF).
- Direct path (`MachineIoBackend` step(1) 300 times, RAW = normalized command accelerator 0.5, direction 1, steering 0.3, boom_lever 0.5): number of frames gnss_rear / gnss_front 29, imu_rear 300, articulation_encoder 300, wheel_speed 150 (as expected). In every frame, stamp = the acquisition tick (a multiple of the sensor period from reset), the epoch is that of the reset, and each frame comes out exactly latency after acquisition (GNSS 0.1 s, others 0).
- Difference from the state at acquisition (privileged `sensor_taps()`, read only by the test): GNSS max 0.127 m (noise std 0.02 / 0.02 / 0.04 m), articulation angle max 0.0007 rad (resolution 0.0015), wheel speed max 0.056 m/s (std 0.02). IMU az (from the 101st sample on) median 9.78, min 9.35, max 10.00 m/s². Ground truth after 3 seconds: x 8.88 m, y 0.55 m, yaw 12.1°, v 5.75 m/s.
- SIM bridge (lockstep, 1.01 s): message counts gnss 9 + 9, imu 101, articulation 101, wheel_speed 50. Every header stamp is the acquisition time (a multiple of the period, at or before feedback time − latency). The last gnss_rear is at 0.90 s (feedback 1.01 s).
- The wall-clock number (0.99 s for 300 ticks, including the test's taps reads) is a one-run reference value, not a performance measurement.

### 4.7 Optional GNSS heading and velocity (`cad_wl_gnss_heading.yaml`)

`gnss_heading` (dual-antenna heading) and `gnss_velocity` (GNSS velocity) are **optional types** and are not in the existing sensor suites (the default outputs and sha256 do not change). The example suite `cad_wl_gnss_heading/0.1` is the sensors of `cad_wl_basic` as they are plus the following 2 (a provisional example; neither a real-machine mounting nor a receiver specification).

| Sensor | link | Mount | Rate, delay | Noise |
|---|---|---|---|---|
| `gnss_heading` | `rear_body` | Primary (0.4, 0, 3.43), secondary `secondary_xyz` (1.5, 0, 3.43). 0.1 m above the cab roof (3.33 m above the ground, x 0.27 to 1.62), on the center line, 1.1 m apart front to back. x axis = baseline, so `rpy_deg` 0 | 10 Hz, 0.1 s | Per antenna std 0.01 / 0.01 / 0.02 m (heading sd ≈ 0.013 rad) |
| `gnss_velocity` | `rear_body` | The same antenna point as `gnss_rear` (-1.6, 0, 2.3) | 10 Hz, 0.1 s | std 0.03 / 0.03 / 0.05 m/s |

```python
from coaria.machine_io import MachineIoBackend, load_bound
profile, suite = load_bound("cad_wl_canonical", "cad_wl_gnss_heading/0.1")  # bind, allowing a different suite
io = MachineIoBackend(inner, profile, suite, check_binding=False)          # binding already done above
```

In the bridge: `--machine-io-profile cad_wl_canonical --sensor-suite cad_wl_gnss_heading/0.1`. The conventions (yaw in ENU with east = 0 and counterclockwise positive, not a compass bearing; velocity on the map ENU axes) are in the table in §5. In Genesis (cad_wl, 4 s of driving), the difference between the heading and the true yaw was rms 0.0127 rad (reported sd 0.0129), and the difference between the velocity and the true velocity of the antenna point was max 0.155 m/s (one run).

### 4.8 Sensor suites for joint-level commands (`cad_backhoe_basic` etc.)

The machines driven by joint-level commands (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; both the dynamic and the kinematic variants) have no RAW profile. Only a sensor suite is added with `SensorSuiteBackend` (commands go straight to the inner backend; there is no RAW layer of §1). The suite starts with `suite.machine`, and links and joints are written with the URDF names (the same as the parents of the camera and LiDAR extrinsics and the bridge's joint_states). Machines from machine packages work the same way: a sensor suite listed in the package's `[control] suites` can be given by its id to `find_suite` and `--sensor-suite <id>/<version>` ([extending/machine_package_format.md](extending/machine_package_format.md#11-control-actuators) §11).

| Suite | Machine | Sensors (provisional example, from the mesh ranges of the public CAD) |
|---|---|---|
| `cad_backhoe_basic/0.1` | cad_backhoe | GNSS 2 (left and right of the counterweight, (-0.9, ±0.6, 1.05) on `swing_link`), IMU 2 (`swing_link`, `base_link`), encoders 4 (`swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint`), `track_speed` 2 (left, right) |
| `cad_backhoe20_basic/0.1` | cad_backhoe20 | Same types and counts as cad_backhoe_basic. GNSS 2 (left and right of the counterweight, (-2.4, ±0.9, 1.3) on `swing_link`), IMU 2 (`swing_link` (0, 0, 0.5), `base_link` (0, 0, 0.8)), encoders 4, `track_speed` 2 |
| `cad_dozer_basic/0.1` | cad_dozer | GNSS 3 (cab roof `base_link` (-0.2, 0, 3.1), masts at both ends of the blade `blade` (0.15, ±1.5, 1.8)), IMU 2 (`base_link`, `blade`), encoders 2 (`blade_lift_joint`, `blade_tilt_joint`), `track_speed` 2 |
| `cad_truck_basic/0.1` | cad_truck | GNSS (cab roof `base_link` (3.8, 0, 3.1)), IMU (`base_link`), encoder (`bed_joint`), `wheel_speed` (mean rim speed of all wheels) |

```python
from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite

cfg, _ = build_scenario("cad_backhoe", motion="dynamic")      # or "kinematic"
io = SensorSuiteBackend(SiteJointBackend(SiteSimulator(cfg)),
                        load_suite(find_suite("cad_backhoe_basic/0.1")))
io.connect()
# every period: send a joint command (cad_backhoe_joints/0.1) and receive io.step(n).sensors
```

- Where values come from (`SiteJointBackend.sensor_taps()`, privileged; only for evaluation and `SensorSuiteBackend`): link poses are forward kinematics from the base pose and the joint values; velocities are the base velocity propagated along the chain together with the joint velocities. The base velocity is the simulated body (Genesis) in the dynamic variant, and the difference over the previous tick in the kinematic variant (x, y and yaw equal the travel speed and yaw rate when moved kinematically). Joint velocities are the simulated joints in the dynamic variant, and the difference over the previous tick in the kinematic variant.
- `track_speed`: rim speed of the track rollers on that side (m/s, forward positive; slip not included). An error at load time for machines without tracks.
- Bridge: with `--joint-converter ... --sensor-suite cad_backhoe_basic/0.1` (no profile), it publishes the same `sensors/...` as §7, `machine_io/info` (profile fields empty, `raw_*` is the command schema), `machine_io/status`, `machine_io/sensor_sync`, and the mounts on /tf_static. joint_states stays published. The evaluation ground-truth topic needs a profile, so it cannot be published.
- Verification (one run): for the kinematic and dynamic variants of the 3 machine types, GNSS is within 5σ of the true antenna point at acquisition time, and the encoders are within half a quantum. The difference between the dynamic variant's taps and Genesis' simulated links (the origin of the link with the same name) is at most 4.3e-7 m in position and at most 2.2e-7 m/s in velocity.

## 5. Sensor suite files (`configs/machine_io/suites/*.yaml`)

```yaml
format: coaria.machine_io.suite/0.1
suite:
  id: cad_wl_basic
  version: "0.1"
  provisional: true
  doc: "公開の cad_wl 用の最小構成（取付位置は cad_wl の寸法から）"  # "minimal configuration for the public cad_wl (mounts from cad_wl dimensions)"
datum: {lat_deg: 35.0, lon_deg: 139.0, alt_m: 50.0}   # geodetic coordinates of the simulation's map origin (ENU)
seed: 0                                              # random seed (combined with the sensor name and epoch)
sensors:
  - name: gnss_rear
    type: gnss
    mirrors: "rear GNSS antenna (RTK rover)"         # which device on the real machine it corresponds to
    frame_id: gnss_rear_link
    mount: {link: rear_body, xyz: [-1.6, 0.0, 2.3], rpy_deg: [0, 0, 0]}
    rate_hz: 10
    latency_s: 0.1                                   # quantized to ticks
    noise: {std: [0.02, 0.02, 0.04], bias_rw: [0.0, 0.0, 0.0], dropout_p: 0.0, outages_s: []}
    params: {fix: rtk_fixed}                         # none | single | rtk_float | rtk_fixed
  - name: gnss_front
    type: gnss
    mirrors: "front GNSS antenna (RTK rover)"
    frame_id: gnss_front_link
    mount: {link: front_body, xyz: [0.3, 0.0, 0.8], rpy_deg: [0, 0, 0]}
    rate_hz: 10
    latency_s: 0.1
    noise: {std: [0.02, 0.02, 0.04]}
    params: {fix: rtk_fixed}
  - name: imu_rear
    type: imu
    mirrors: "IMU on the rear body"
    frame_id: imu_rear_link
    mount: {link: rear_body, xyz: [0.0, 0.0, 1.2], rpy_deg: [0, 0, 0]}
    rate_hz: 100
    latency_s: 0.0
    noise: {gyro_std: 0.002, accel_std: 0.03, gyro_bias_rw: 1.0e-5, accel_bias_rw: 1.0e-4}
    params: {orientation: false, accel_lowpass_samples: 1}
  - name: articulation_encoder
    type: joint_encoder
    mirrors: "steering (articulation) encoder"
    frame_id: articulation_joint
    mount: {link: rear_body, xyz: [0, 0, 0], rpy_deg: [0, 0, 0]}
    rate_hz: 100
    latency_s: 0.0
    noise: {std: [0.0], quantum: 0.0015}             # rad (equivalent to 12 bit)
    params: {joint: articulation}                    # articulation | boom | bucket
  - name: wheel_speed
    type: wheel_speed
    mirrors: "transmission output speed sensor"
    frame_id: base_link
    mount: {link: rear_body, xyz: [0, 0, 0], rpy_deg: [0, 0, 0]}
    rate_hz: 50
    latency_s: 0.0
    noise: {std: [0.02], scale_error: 0.0}
    params: {wheels: all}                            # all (mean rim speed of all wheels, m/s; front / rear are not implemented and are errors)
```

- `suite.machine` (optional, default `wheel_loader`): which machine's link and joint names are used. `cad_backhoe`, `cad_backhoe20`, `cad_dozer` and `cad_truck` use the URDF names (§4.8). A machine package name works too (the URDF link and joint names of that package; a wheel-loader package uses the same logical names as `wheel_loader`; [extending/machine_package_format.md](extending/machine_package_format.md#11-control-actuators) §11). A profile (`bind`) binds only with `wheel_loader` suites.
- `mount.link` is a logical name (wheel loader: `rear_body`, `front_body`, `boom`, `bucket`). It is mapped to a link of the loaded model at run time (a name not in the model is an error at connect time). Coordinates follow REP-103 (x forward, y left, z up), and quaternions are xyzw.
- Origins of the logical links: `rear_body` = the ground point directly below the center of the rear axle (oriented with the rear body), `front_body` = the articulation joint (hinge), `boom` = the boom pin, `bucket` = the bucket pin. In Genesis they are mapped by following the links from the model's joints (`rear_body` is the parent link of the articulation joint; the rear axle position is found by subtracting the wheel radius from the center of the rear wheels at reset). Mock approximates the same definition (flat ground z = 0).
- `type` and the content of the output (`SensorFrame.payload` and `encoding` in the core):

| type | encoding | payload | ROS message |
|---|---|---|---|
| `gnss` | `coaria/gnss-0.1` | latitude deg, longitude deg, altitude m, fix (0 none / 1 single / 2 RTK float / 3 RTK fix), 3 diagonal covariance entries | `sensor_msgs/NavSatFix` (RTK is `STATUS_GBAS_FIX`; the difference is expressed in the covariance) |
| `imu` | `coaria/imu-0.1` | qx, qy, qz, qw (0,0,0,0 if invalid), wx, wy, wz, ax, ay, az | `sensor_msgs/Imu` (without orientation, `orientation_covariance[0] = -1`) |
| `joint_encoder` | `coaria/joint-0.1` | angle rad | `sensor_msgs/JointState` (name = the joint named after the sensor) |
| `wheel_speed` | `coaria/speed-0.1` | rim speed m/s | `linear.x` of `geometry_msgs/TwistWithCovarianceStamped` (forward positive; other components 0, covariance only for `linear.x`) |
| `gnss_heading` (optional) | `coaria/gnss-heading-0.1` | yaw rad (ENU: east = 0, counterclockwise positive, (-π, π]), pitch rad (REP-103, positive when the secondary antenna is lower), yaw variance, pitch variance | Orientation only of `sensor_msgs/Imu` (quaternion with roll 0; diagonal of `orientation_covariance` = (1e6, pitch, yaw); angular velocity and acceleration have `covariance[0] = -1`) |
| `gnss_velocity` (optional) | `coaria/gnss-velocity-0.1` | v_e, v_n, v_u m/s (map ENU axes), the variance of each | `linear` of `geometry_msgs/TwistWithCovarianceStamped` (ENU; `header.frame_id` is the antenna name, not the axes of the values), angular velocity variance 1e6 |
| `track_speed` (tracked machines) | `coaria/track-speed-0.1` | rim speed m/s of the track (`params.side` = left / right) (forward positive) | `linear.x` of `geometry_msgs/TwistWithCovarianceStamped` (same form as `wheel_speed`) |
- `strain` and `env` (temperature and humidity) can only be defined (counted as `unsupported`). `camera` and `lidar` refer to the existing rendering and ray tracer paths (not output by this suite).
- `gnss` is the position of a single antenna only and outputs no heading, velocity or odometry. Heading and velocity come from the optional types `gnss_heading` (`mount` = the primary antenna, `params.secondary_xyz` = the secondary antenna on the same link; loading checks that the x axis of the sensor frame points along the baseline and that the baseline is at least 0.1 m; `noise.std` / `bias_rw` are in m per antenna and per ENU axis) and `gnss_velocity` (`noise.std` / `bias_rw` are in m/s per ENU axis), and are output only when written in the suite (§4.7). Roll is not output. IMU acceleration is specific force (z ≈ +9.81 at rest). In the simulation, gravity is subtracted from the difference of the mount point's velocity (the mean acceleration over one sample period since the previous sample), and the result is rotated into the sensor orientation. The first sample has no previous velocity, so its acceleration is 0 (specific force +g). In Genesis, large values can occur on landing right after reset and from contact impacts under hard braking (§14).
- Noise convention: `std`, `gyro_std`, `accel_std` and `orientation_std` are **standard deviations per sample** (not densities; the per-sample value stays the same when `rate_hz` changes). `bias_rw` and `*_bias_rw` are random walks in unit/√s (each sample moves by N(0, bias_rw·√(1/rate_hz))). The diagonal of the ROS `Imu` covariance is the square of these (0 means "not in the model"). The variances output by `gnss`, `gnss_heading` and `gnss_velocity` are also derived only from std and do not include the bias random walk.
- `params` types are checked: `orientation` is true / false (the string "false" is an error), and `accel_lowpass_samples` is an integer of 1 or more (the number of IMU samples averaged, not the number of ticks; default 1 = no averaging; §14).
- The frames of the logical links themselves (`rear_body` etc.) are not published on `/tf_static` (their pose in map is ground truth). map → `rear_body` is published by the user's localization. On the bridge of one machine, frame names have no namespace. On the bridge for several machines they start with `<name>/` ([ros2.md](ros2.md) §20.3). Sensors whose `frame_id` is the same as the mount link (`base_link` of the track speed and wheel speed of the machines in §4.8) have an identity mount and are not published (tf2 rejects a transform to itself; such a mount is rejected at load time unless it is the identity).
- Missing measurements are expressed by not publishing a frame, and are counted in `<ns>/machine_io/status`. No zero filling.

## 6. Time, expiry and epoch

| Layer | Clock | Expiry | On expiry or loss |
|---|---|---|---|
| Intent (INTENT, `MachineCommand`) | Simulation time (`/clock`, `use_sim_time`) | Set by the sender | The controller outputs the RAW of "hold" (stop and brake, hold the articulation and the implement) |
| Intent (ROS convenience inputs: Twist etc.) | stamp (checked against the acceptance window) or receive time | stamp + `intent.ttl_s` (default 0.3 s) | Same as above. Travel and the implement expire separately |
| Raw command (RAW) | Time of the controller's period | stamp + `ttl_periods` × period (default 150 ms) | The simulation passes the RAW fallback through ActuatorModel. `MachineFeedback.command_state = EXPIRED` |
| Sensors | Acquisition time (`header.stamp`) | — | Missing values are counted. If the controller receives no sensor values for longer than `sensor_timeout`, it outputs the fallback and sets the status to WARN |

- The epoch increases on every reset, and commands with an old epoch are rejected. Reset initializes the controller and actuator states, the delay queues and the sensor random numbers.
- realtime mode: physics does not wait for ROS. Newest first; overwrites are counted.
- lockstep mode: the controller node puts the RAW in the `step` service (`with_command=true`), or sends it on the topic and waits with `wait_sequence`. Sensor values acquired within that step are published after the response. No data is lost as long as one step is 100 ticks (1 second) or less (the bridge rejects longer steps; the queues and topic depths are sized to be enough within that range). If a queue overflows, `machine_io/status` becomes ERROR.
- All rates, delays and expiries are provisional, not measured. Match them to the values of the real machine.
- On the machine side, use the host's monotonic clock for communication timeouts ([interface_contract.md](interface_contract.md), "[Time and expiry](interface_contract.md#time-and-expiry)").

## 7. ROS 2 topics

Namespace `<ns>` (default `/wheel_loader`, `/wl` with `--machine wl`). Runs only in the SIM ROS domain (`check_sim_domain`).

| Topic | Type | Direction | Content |
|---|---|---|---|
| `<ns>/intent` | `coaria_msgs/MachineCommand` (`wheel_loader_intent/0.1`) | Algorithm → controller | Strict intent (with stamp, epoch, sequence and expiry) |
| `<ns>/intent/twist` | `geometry_msgs/TwistStamped` | Algorithm → controller | Convenience input. `linear.x` m/s, `angular.z` rad/s. Rejected unless the other components are 0 |
| `<ns>/intent/implement` | `sensor_msgs/JointState` | Algorithm → controller | Convenience input. name = `boom` / `bucket`; velocity (rad/s) takes priority, position (rad) is turned into angular velocity by P |
| `<ns>/command` | `coaria_msgs/MachineCommand` (RAW schema) | Controller → simulation | **The fixed contract**. The user's own code may output it directly |
| `<ns>/feedback` | `coaria_msgs/MachineFeedback` (RAW outputs) | Simulation → algorithm | `applied_inputs` is the RAW being applied (before the delay), `command_state`, counts |
| `<ns>/sensors/gnss/<name>` | `sensor_msgs/NavSatFix` | Simulation → algorithm | |
| `<ns>/sensors/imu/<name>` | `sensor_msgs/Imu` | Same | |
| `<ns>/sensors/joint/<name>` | `sensor_msgs/JointState` | Same | |
| `<ns>/sensors/wheel_speed/<name>` | `geometry_msgs/TwistWithCovarianceStamped` | Same | |
| `<ns>/sensors/gnss_heading/<name>` | `sensor_msgs/Imu` (orientation only) | Same | Optional (only when the suite has `gnss_heading`) |
| `<ns>/sensors/gnss_velocity/<name>` | `geometry_msgs/TwistWithCovarianceStamped` | Same | Optional (`gnss_velocity`, values on ENU axes) |
| `/tf_static` | `tf2_msgs/TFMessage` | Same (optional) | Mounts from logical link → sensor frame (from the suite) |
| `<ns>/machine_io/info` | `coaria_io_msgs/MachineIoInfo` (transient local) | Simulation → all | Profile and suite IDs and sha256, RAW names, units, ranges, neutral values and fallback, geodetic coordinates of the map origin, `INTERFACE_VERSION` |
| `<ns>/machine_io/status` | `diagnostic_msgs/DiagnosticStatus` | Simulation → all | Counts of RAW accepted, rejected and expired, reason for the last rejection, per-sensor counts of acquired and missing values, overflows of the outgoing queue |
| `<ns>/machine_io/sensor_sync` | `coaria_io_msgs/SensorSync` (transient local, depth 1) | Simulation → all (lockstep only) | Per step, the cumulative number published for each sensor. ROS does not guarantee ordering across topics, so lockstep users wait until these counts are reached. What is compared is the **difference** from the mark seen before the step (users that join later can use the latched mark as the reference) |
| `<ns>/controller_status` | `diagnostic_msgs/DiagnosticStatus` | Controller → all | Counts of intent / hold / fallback, saturation, number of rejected intents, contract (sha256) status. Every second (timer on the monotonic steady clock; the samples' `node_status` is the same). The node name is `coaria_controller_<machine>` |
| `<ns>/encoder_status` | `diagnostic_msgs/DiagnosticStatus` | Controller → all | **Deprecated alias** (during contract 0.4.x): the same message as `controller_status` |
| `/clock`, `<ns>/step`, `<ns>/bridge_status` | Existing | | |
| `/coaria_eval/<ns>/ground_truth/odom` | `nav_msgs/Odometry` | Evaluation only | Published only with both `--publish-eval-gt` and `COARIA_EVAL_GT=1`. **Algorithms do not subscribe to it** |

- A bridge that uses a profile does not publish the existing `<ns>/joint_states` (true joint angles).
- The C++ frontend (`--frontend cpp`) cannot be used with a profile (rejected, exit code 2).
- `MachineIoInfo` and `SensorSync` are in the package `ros2/coaria_io_msgs` (adding them to `coaria_msgs` would require rebuilding the existing images, including the one with Genesis. The image `coaria:ros2-mio` adds only this package on top of `coaria:ros2-genesis`).
- Standard sensor messages have no epoch. Receivers treat them as belonging to the epoch of the latest `feedback` (or `sensor_sync`). Right after a reset, values of the old epoch can arrive for about one period.
- `NavSatFix` cannot distinguish RTK float from fix (both are `STATUS_GBAS_FIX`; the difference is the covariance). Converted back on the receiving side, fix = 2.

### 7.1 Nodes and how to start them

All of them start only in the SIM ROS domain (`check_sim_domain`).

```bash
# SIM bridge (run with a profile; for Genesis, --backend genesis --model cad_wl)
python3 -m coaria.adapters.ros2.bridge --machine-io-profile wl_ecu_example [--mode ros2_lockstep] \
    [--sensor-suite wl_full_example/0.1] [--publish-tf-static]
# controller (intent → RAW). In lockstep it drives the step service
python3 -m coaria.adapters.ros2.machine_io.controller_node --machine-io-profile wl_ecu_example \
    [--drive realtime|lockstep] [--expect-sha <hex>]
# samples (examples meant to be replaced)
python3 -m coaria.adapters.ros2.machine_io.samples.gnss_localizer --machine-io-profile wl_ecu_example
python3 -m coaria.adapters.ros2.machine_io.samples.path_follower examples/ros2_machine_io/l_path.yaml
python3 -m coaria.adapters.ros2.machine_io.samples.implement_sequence \
    examples/ros2_machine_io/implement_cycle.yaml --machine-io-profile wl_ecu_example
```

- The controller and the samples read the profile and sensor suite files (the public contract) themselves, and output nothing until the sha256 in `machine_io/info` matches their own (`controller_status` is ERROR / WARN).
- `python3 -m coaria.adapters.ros2.machine_io.encoder_node` (deprecated alias of the module name) also starts the controller node and prints a deprecation line.
- The controller has 3 intent inputs. While `<ns>/intent` (strict `MachineCommand`) is valid it is used; otherwise `intent/twist` and `intent/implement` are used (`IntentBook`: stamp acceptance window, separate expiries for travel and the implement). If none is valid, "hold".
- realtime: the command periods are counted with the feedback stamp (simulation time), and one command is output per period. lockstep: the RAW is put in the `step` service (ticks = 1 period), and the next command is computed only after receiving all the sensor values that the `sensor_sync` of that step announces. With the same inputs, the RAW sequence is the same as on the direct path (a test compares 200 periods).
- Subscriptions go only through `safe_subscribe` (`coaria.adapters.ros2.machine_io.safe`). Anything under `/coaria_eval` is rejected. This prevents wiring mistakes; it is not access control.
- The sample localizer is not an EKF. It is a minimal example (`coaria.machine_io.samples.GnssLocalizer`) that solves the rear axle pose from the front and rear GNSS and the articulation angle, and advances it in between with the IMU yaw rate and the wheel speed. The dead-reckoning state is advanced one sample at a time (also when GNSS is out for a long time), and after a new fix, only the samples later than its acquisition time are integrated again (2 seconds are kept). Simplifications: the IMU must be mounted on `rear_body` without rotation (otherwise an error at startup), and the antenna height under pitch and roll is ignored. It is meant to be replaced by the real-machine integrator's localization. The odometry stamp is the feedback time (the pose advanced with the IMU up to that time), and the path-following sample puts that stamp on the Twist. What remains of the controller's acceptance window (`max_age_s` 0.2 s) shrinks by the ROS delivery delay.
- Algorithm-side nodes do not buffer sensor values until they have checked the contract (sha256) (they drop them and count them in `frames_dropped`). Even after the check, they buffer at most 5000 items within a period.
- Evaluation runner `python3 -m coaria.adapters.ros2.machine_io_demo [--backend genesis] [--eval]`: runs the bridge, the controller and the samples in one process; only with `--eval` does it publish ground truth in the evaluation namespace and display the deviation from the path and the estimation error (the algorithm nodes do not see ground truth). `--eval` also needs `COARIA_EVAL_GT=1` in the caller's environment (the runner does not set it itself; double opt-in).
- E2E evaluation `python3 -m coaria.adapters.ros2.machine_io_eval --scenario straight|turn|implement|expiry --profile <id>` (one scenario per process; likewise needs `COARIA_EVAL_GT=1`). `scripts/run_machine_io_e2e.sh` runs them all together, and `scripts/plot_machine_io.py` aggregates them into docs (results of public models only; results of local models stay in `runs/`). §13.

### 7.2 Docker

```bash
scripts/ros2_machine_io.sh build                 # coaria:ros2-mio (coaria:ros2-genesis + coaria_io_msgs)
scripts/ros2_machine_io.sh test                  # Mock ROS tests
scripts/ros2_machine_io.sh test-genesis          # Genesis ROS tests (cad_wl, CPU)
scripts/ros2_machine_io.sh test-genesis tests/test_ros2_machine_io_genesis_cad_wl.py   # cad_wl (§4.6)
COARIA_EVAL_GT=1 scripts/ros2_machine_io.sh demo [--backend genesis] --eval [--implement examples/ros2_machine_io/implement_cycle.yaml]
COARIA_EVAL_GT=1 scripts/ros2_machine_io.sh eval --scenario turn --profile wl_ecu_example --backend genesis
scripts/run_machine_io_e2e.sh [--backend genesis|mock] [--model cad_wl]   # 3 profiles × 4 scenarios
scripts/ros2_machine_io.sh --private-models shell   # expose the local models read-only (§11)
scripts/ros2_machine_io.sh --wsl-gpu shell           # WSL2: camera rendering on the GPU (Mesa D3D12); physics stays on the CPU
```

`docker/compose.ros2-mio.yaml`: no network, ROS domain 42, `assets/` hidden by tmpfs, and only `assets/models` exposed read-only. `outputs/` is tmpfs. `COARIA_EVAL_GT` is not written in the compose file. Only when it is set on the host is it passed to the `demo` and `eval` containers (`run -e COARIA_EVAL_GT`).

Mapping to a real-machine stack (a generic example):

- Output of path following (speed and yaw rate) → `/wl/intent/twist` (a relay or remap to `TwistStamped`).
- The role of the node that converts commands into RAW → the controller node (`wl_ecu_example`). Its output `/wl/command` is RAW in % (valve duty, pedal position).
- If the real machine's command boundary is a different message type, a thin relay is added once its definition is known (COARIA has none). Switching commands (manual, automatic, etc.) is done in the user's node, upstream of RAW or of the intent.
- The user's localization node takes `/wl/sensors/gnss/*` as input and runs in the user's configuration. To make it read other names, use the remap table of §7.3.

### 7.3 Remapping to the topic names of a real-machine stack (opt-in, provisional)

A table that renames some of the bridge's topics to the names used by a real-machine stack. **Not used by default** (only with `--topic-map`; without it, the names of §7 stay). The shipped table `wl_example_names` is an **example** that shows how to map COARIA's names to a real-machine stack's names, and the target names are generic example names (provisional). They are not the names of any real machine or integrator.

- To use it for your own stack, write your own table (put it in `configs/machine_io/remaps/` with a new id, or pass the YAML path to `--topic-map <path>`). A table for a configuration you do not publish can be put under `configs/local/`, which is not tracked by git (e.g. `configs/local/machine_io/remaps/<id>.yaml`), and passed by path.

- Table: `configs/machine_io/remaps/wl_example_names.yaml` (`coaria.ros2.topic_map/0.1`, id `wl_example_names/0.1`, namespace `/wl`). Loading and checks are in `coaria.adapters.ros2.topic_map` (no ROS).
- How it works: each row of the table becomes one ROS 2 remap rule (`--ros-args -r <source>:=<target>`) and is passed **only to the bridge node** (`Node(cli_args=...)`). Publishers and subscriptions are created with the source names, and rcl renames them. The message content (`header.stamp` = acquisition time, `header.frame_id`) does not change. **tf frame names are not renamed** (they stay `gnss_front_link`, `lidar_roof`, etc.).
- Load-time checks: every name is a valid absolute ROS name, no duplicates among sources or among targets, no chains between sources and targets, targets are under the table's namespace, and names under `/coaria_eval` can be neither source nor target (**ground truth is never renamed to a real-machine stack's name**). At bridge startup: a target that collides with a topic published without renaming is rejected (exit 2). Rules whose source is not published in the current configuration (e.g. LiDAR without `--lidars`) are not used (counted as "not published" in the startup output).
- The bridge's `--machine` must match the table's namespace (`wl_example_names` needs `--machine wl`; otherwise rejected). In the scene bridge ([ros2.md](ros2.md) §20.4) the namespace is the name of a machine. `--frontend cpp` is rejected (exit 2).
- `sensor_topics` in `/wl/machine_io/info` (not renamed) lists the names the bridge actually uses (the target names of the active rules). Without `--topic-map`, the names of §7 stay.
- **Inside the SIM domain only**: the renaming applies only to the SIM bridge, and the bridge starts only in the SIM domain (`check_sim_domain`; the compose file uses domain 42). Even under the renamed names, the content is the output of the simulation's sensor models.

```bash
# the configuration the table assumes (cad_wl, the generic multi-sensor example suite cad_wl_multi_sensor, the ego camera, 2 LiDARs)
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --machine wl \
    --machine-io-profile cad_wl_canonical --sensor-suite cad_wl_multi_sensor/0.1 \
    --cameras ego --lidars roof,rear --publish-tf-static --topic-map wl_example_names
# print the table, or the arguments that pass the same rules to another node
python3 -m coaria.adapters.ros2.topic_map wl_example_names [--ros-args]
```

| Source (COARIA) | Target (example, provisional) | Type | Notes |
|---|---|---|---|
| `/wl/sensors/gnss/gnss_front` | `/wl/gps/antenna1/navsat` | `sensor_msgs/NavSatFix` | Front antenna (localization input) |
| `/wl/sensors/gnss/gnss_rear` | `/wl/gps/antenna2/navsat` | `sensor_msgs/NavSatFix` | Rear antenna |
| `/wl/sensors/imu/imu_front` | `/wl/inertial/front_body` | `sensor_msgs/Imu` | Front frame |
| `/wl/sensors/imu/imu_rear` | `/wl/inertial/rear_body` | `sensor_msgs/Imu` | Rear frame |
| `/wl/sensors/imu/imu_cab` | `/wl/inertial/cabin` | `sensor_msgs/Imu` | Cab |
| `/wl/sensors/joint/articulation_encoder` | `/wl/joint_sensors/articulation_angle` | `sensor_msgs/JointState` | Articulation (steering) encoder. name = `articulation` (joint name), rad |
| `/wl/sensors/camera/ego/{image_raw,camera_info,frame_info}` | `/wl/front_camera/{image,info,meta}` | `Image`, `CameraInfo`, `SensorFrameInfo` | Body-fixed ego camera (front edge of the roof, facing forward). `frame_info` is COARIA-only |
| `/wl/sensors/lidar/roof` (`/frame_info`) | `/wl/top_lidar/cloud` (`/wl/top_lidar/meta`) | `PointCloud2`, `SensorFrameInfo` | LiDAR on the cab roof (frame stays `lidar_roof`) |
| `/wl/sensors/lidar/rear` (`/frame_info`) | `/wl/back_lidar/cloud` (`/wl/back_lidar/meta`) | Same as above | LiDAR at the rear end of the rear frame (`rear` of cad_wl, below) |

Not renamed (keep COARIA's names): `/wl/command` (RAW `MachineCommand`; the command boundary of a real machine is usually a different message type defined by the integrator, so **instead of renaming, a thin relay is added once the definition is known**), `/wl/feedback`, `/wl/machine_io/{info,status,sensor_sync}`, `/wl/bridge_status`, `/clock`, `/tf_static`, depth images (`--depth-cameras`, not included in this example), wheel speed (not in this example suite). `/wl/joint_states` (true joint angles) is not published when a profile is used (it is ground truth, not a sensor).

Not simulated (`not_simulated` in the table):

- **Sensor types without a model (e.g. strain)**: they can only be declared in the sensor suite. `cad_wl_multi_sensor` declares one sensor of type `strain` as an example (counted as `unsupported`), and it outputs nothing. No fabricated values are output.
- **Pose estimate**: the GNSS-based pose estimate of a real-machine stack, which is not a sensor. COARIA does not publish an odometry corresponding to it (ground truth is under `/coaria_eval` for evaluation, only with the double opt-in). The difference in reference points (see the remaining items below) stays as is.

Sensor suite `cad_wl_multi_sensor/0.1` (`configs/machine_io/suites/cad_wl_multi_sensor.yaml`, opt-in; the default of `cad_wl_canonical` stays `cad_wl_basic`): an example that lists common sensor types and counts (GNSS 2, IMU 3, articulation encoder) as far as models exist, plus one example declaration of a type without a model (strain). **The mount positions are not those of a real machine**. They are assumed values derived from the public CAD dimensions.

| Sensor | link | xyz (m) | Basis |
|---|---|---|---|
| `gnss_front`, `gnss_rear`, `imu_rear`, `articulation_encoder` | Same as `cad_wl_basic` | Same (§4.5) | Same names and values, so the topics are also the same as `cad_wl_basic` |
| `imu_front` | `front_body` | (0.5, 0, 0) | 0.5 m in front of the hinge, inside the front frame |
| `imu_cab` | `rear_body` | (0.95, 0, 1.5) | Center of the cab (x 0.27 to 1.62), 0.1 m above the floor (about 1.4 m above the ground) |
| `strain` | `boom` (placeholder) | (0, 0, 0) | Declaration-only example. No output |

Wheel speed is not included (not in this example suite). Cameras and LiDARs are not in the suite but specified on the bridge (`--cameras ego --lidars roof,rear`). The second LiDAR `rear` is a mount that only cad_wl has (`coaria.robots.lidar_mounts`; parent is the rear frame, (-1.9, 0, 1.25), horizontal. Behind the rear end of the hood (x -1.7, height 1.16), on a virtual stand 0.65 m above the top of the counterweight (0.6), 2.05 m above the ground. 0.3 m behind the `gnss_rear` antenna. Decided by casting vertical rays onto the public mesh). [ros2_sensors.md](ros2_sensors.md) §17.

Verification: on the host, `tests/test_topic_map.py` (table checks, that every source is published in that configuration, types, rejection of duplicates, invalid names, `/coaria_eval` and collisions, no renaming by default, the suite and the mounts). In Docker, `tests/test_ros2_topic_map.py` (Mock; in the ROS graph the target names and types exist and the source names do not, other topics keep their source names, messages arrive under the target names, no renaming by default) and `tests/test_ros2_topic_map_genesis.py` (Genesis cad_wl; the point clouds of the 2 LiDARs arrive under the target names, stamps are acquisition times, frame_ids are distinct). It is also checked that the `sensor_topics` of `/wl/machine_io/info` are in the graph under the target names.

Remaining (not supported, not verified):

- All names in the shipped table are examples (provisional). To match the names, types, QoS and frame_ids of a real-machine stack, write your own table.
- COARIA's controller node and samples subscribe with the source names, so they do not work together with `--topic-map` (only the bridge renames). The assumption is that the user's nodes (with the renamed names) are used.
- Relay to the command type of a real machine (needs the message definition). Differences in reference point and frame from the real machine's pose estimate.
- None of the mount positions (GNSS, IMU, camera, LiDAR) are those of a real machine.

## 8. Direct path (without ROS)

```python
from coaria.machine_io import load_profile, load_suite, MachineIoBackend, make_controller
from coaria.backends.mock_machine import MockMachineBackend

profile = load_profile("configs/machine_io/profiles/wl_ecu_example.yaml")
suite = load_suite("configs/machine_io/suites/cad_wl_basic.yaml")
backend = MachineIoBackend(MockMachineBackend(), profile, suite)   # same form for Genesis
controller = make_controller(profile)
backend.connect(); obs = backend.reset(seed=0)
state = controller.init()
# every period: build the intent (the user's path following), turn it into RAW and send it
state, raw, info = controller.encode(state, intent_cmd, obs.machine, obs.sensors)
backend.send_command(raw)
obs = backend.step(backend.ticks_per_command)
```

`obs.sensors` are the sensor values emitted during that step (in acquisition-time order). `obs.machine` is a `MachineFeedback` with RAW outputs only. Ground truth is not in `obs` (`obs.state` is the default `RobotState()`). This backend's `capabilities.state_source` is `"measured"`; the other backends (Genesis, Mock, `SiteJointBackend`) are `"ideal"` (ideal values; deprecated alias `"privileged"` during contract 0.4.x). Where each field comes from and how to obtain it on a real machine are in "Where observation values come from" of [interface_contract.md](interface_contract.md#where-observation-values-come-from-provisional).

- The last argument of `encode`, `now` (`Stamp`), can be omitted; then the feedback stamp is used. The observation right after reset has no sensor values, so the controller outputs the fallback for the first period.
- To load a profile and sensor suite together, use `load_bound("wl_ecu_example")` (an ID or a YAML path; the sensor suite is the one the profile refers to).
- The per-period loop is in `coaria.machine_io.episode.run_profiled_episode(backend, policy, controller, ProfiledRunConfig(steps=...))`.
- Algorithm-side sample `coaria.machine_io.samples.GnssPathFollowerPolicy`: solves the rear axle position and heading from the 2 GNSS antennas (front and rear) and the articulation encoder (sensor), and advances them with the IMU yaw rate and the wheel speed during the GNSS delay. It runs pure pursuit with that pose and outputs the intent. The mount positions and the map origin are read from the sensor suite (information in the public contract).
- Mock (`MockMachineBackend`) integrates the planar pose of the rear body for the sensors (cad_wl lengths: rear axle → hinge 1.65 m, hinge → front axle 1.65 m; no slip, flat ground z = 0). The boom and bucket link positions are approximate. This pose can be read only from the privileged `sensor_taps()` / `ground_truth()` and is not in `observe()`.

## 9. Adding a profile for your own machine

1. Decide the input format the real machine accepts (`ecu` / `joint_rate` / `cab_lever`).
2. Write `raw.inputs`: channel names, units (vocabulary: `1`, `permille`, `percent`, `V`, `mA`, `rad`, `rad/s`, `m/s`, `1/m`, `deg`, `mm`, `bool`, `enum`, `rpm`, `bar`, `m`, `N m`, `N`), electrical or mechanical ranges, neutral values. Out-of-range values are rejected in the simulation too.
3. In `raw.outputs`, write only the quantities that can be read back with that input format (empty if none can be read).
4. In `calibration`, write which normalized input each RAW channel corresponds to and with which curve (a dead band is a flat segment). Normalized inputs that are not covered go in `constants`.
5. In `raw.fallback`, write the values the real machine (its ECU or driver) is expected to take when commands stop (if unknown, release + brake).
6. In `actuators`, write the response (dead time, time constant, rate limit). If the identified values cannot be put in the repository, point `identified.path` outside the repository.
7. Write the sensor suite (the sensors on the real machine, mount positions, rates, delays, noise).
8. Verify: `python -m coaria.machine_io.check configs/machine_io/profiles/<id>.yaml` (loads it and prints the round-trip error, the controller output range and the sha256). Run the closed-loop example with Mock.
9. When you change the ID or the content, raise `version`. Different content under the same ID is rejected by the sha256.

## 10. How to connect a real-machine driver (not implemented)

- The driver on the real-machine side receives the RAW `MachineCommand` and turns it into that machine's electrical signals, CAN, or lever actuation. The Protocol has this form (`coaria.core.machine_io`):

```python
class RawCommandSink(Protocol):
    schema: MachineSchema                       # RAW schema
    def write(self, cmd: MachineCommand) -> None: ...   # validation is the same as validate_command
```

- For CAN, a `CanCodec` can be built from the profile's `can` section, and `encode(values, counter)` gives the frames. Sending (SocketCAN etc.) is the user's implementation.
- The driver monitors communication on its own, based on the host's monotonic clock.
- Keep the real-machine ROS domain and the SIM domain separate. COARIA's nodes start only in the SIM domain (ros2.md §9).

## 11. Opt-in for local models (not distributed)

- Local machine models that are not part of the repository (wheel loaders only) are not loaded by default and can be used only with an opt-in. Their file locations and names are not written in the repository, only in a local manifest that is not tracked by git (`configs/local/local_models.toml`, or the file the environment variable `COARIA_LOCAL_MODELS` points to) (`coaria.local_models`; example in `configs/local_models.example.toml`). Only machine types that are in the manifest and whose `dir` exists are registered. The general way to bring your own machine is a machine package ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)).
- Host: `--model <name>` can be used only when `COARIA_ALLOW_PRIVATE_MODELS=1` is set, the manifest lists that model and its `dir` exists. Table names (= model names) must start with `local_`; any name with that prefix is treated as not distributed even without a manifest, and `private = true` may be left out (`private = false` is an error).
- Each table also holds the numbers COARIA uses for the model (tracked code holds none), checked when the manifest is read (finite numbers; a broken entry is dropped with a warning and the public models keep working): `wheel_radius_m` (> 0), `spawn_height_m` (base link height at spawn, > 0), `bucket_edge_xz_m` and `bucket_lip_xz_m` (`[x, z]` in the bucket link frame), `dig_boom_rad` (boom angle of the dig pose, 0 to < pi/2), `edge_x0_m` (cutting edge x at the start pose, > 0); optional `bucket_mesh_offset_m` (`[x, y, z]`, default 0), `bucket_x_min_m` (default 0.04), `note`, `kind = "wheel_loader"` (the only kind). Files: `xacro`, `bucket_mesh` (relative to `dir`). See `configs/local_models.example.toml`.
- Tables whose name does not start with `local_` are ignored with a warning.
- Docker: `scripts/ros2_machine_io.sh --private-models <command>` overlays `docker/compose.local-models.yaml` (mounts the folder of the local models and the local manifest read-only and sets `COARIA_ALLOW_PRIVATE_MODELS=1`). The folder is `assets/<name>` of this checkout, given by the environment variable `COARIA_LOCAL_ASSETS` (default `assets/local`; it cannot be `assets/models`). It is mounted at the same path inside the container, so write the manifest's `dir` as a path relative to the repository (`assets/<name>/...`). If the manifest is elsewhere, point to it with `COARIA_LOCAL_MODELS_FILE`. It refuses if the host has no such folder or no manifest. They are not put in the image (checked at build time). In the default containers (ros2, ros2-genesis, mio, ext-topics), `configs/local/`, which is not tracked by git (the manifest, local profiles), is also hidden by tmpfs. Only with `--private-models` are the manifest and `configs/local/machine_io` (`COARIA_LOCAL_PROFILES_DIR`; created if missing) overlaid read-only.
- The same `--private-models` (as the first argument) can also be given to `scripts/ros2_docker.sh` (only for the Genesis commands `*-genesis`; the Mock image has no Genesis, so it refuses) and to `scripts/ros2_ext_topics.sh` (all services `ext-topics`, `bridge`, `samples`). The overlay files are `docker/compose.local-models.ros2-genesis.yaml` and `docker/compose.local-models.ext-topics.yaml` respectively (same content: 3 read-only mounts and `COARIA_ALLOW_PRIVATE_MODELS=1`). Without the flag, nothing is overlaid. The host-side check is shared in `scripts/private_models_optin.sh`.
- Tests: `test_container_private_models_mount_is_read_only` (only containers with the flag: the local models are visible and cannot be written) and `test_container_hides_private_files` (only without the flag: nothing but `models` is visible in `assets/`) in `tests/test_ros2_config.py`. At the end of each image build, `find /` checks that there is no `assets/local*`, no `*.xacro` under `assets/` and no `local_models.toml`.
- Verified: when `COARIA_LOCAL_ASSETS` gives the folder, the host's `assets/<name>` is mounted read-only at the same path in the container (checked with `docker compose config`). A container with the flag has not been run in this form.
- Articulation angle limit: the limit the controller uses is min(COARIA's 40 degrees, the model's joint stop). `geometry_from_urdf` reads the `<limit>` of the articulation joint (if the model's stop is narrower than 40 degrees, the stop's value is used). The limit is a single value for left and right, and a side of 0 is ignored (because lower / upper that are not written in a URDF become 0). A one-sided stop cannot be expressed; the other side's value (40 degrees if none) is used for both sides. The profile's `articulation_limit_deg` can only narrow the model's limit when `from_model` is used. Separately, the Genesis backend clips the joint target at the URDF stop.
- Generated URDFs etc. go in `outputs/` (not tracked by git). Do not commit or quote the files or dimensions of local models. The profile reads the dimensions at run time with `geometry: {from_model: <name>}`.
- The default behavior, the tests and CI run only with the public models (cad_wl, which needs `assets/models`) and the Mock.

## 12. Out of scope

- Real-machine drivers (USB serial, microcontrollers, SocketCAN, ECU).
- Relay to the command type of a real machine (once the message definition is known), manual/automatic switching.
- Output of strain, temperature and humidity, cameras and LiDAR in this contract (cameras and LiDAR use the existing paths).
- Loading DBC files (only a subset in YAML), CAN arbitration and bus timing.
- GNSS multipath and occlusion, localization itself (samples only).
- RAW profiles for the excavator and the other machines (their joint-level commands and sensor suites are in §4.8).

## 13. E2E measurement (cad_wl, provisional parameters, one run each)

With `scripts/run_machine_io_e2e.sh --backend mock --rtf 2` and `--backend genesis --rtf 1` (cad_wl, flat ground, CPU, container `coaria:ros2-mio`), 3 profiles × 4 scenarios were run (straight 30 m, turn = L shape (0,0)–(20,0)–(20,20), implement = implement sequence, expiry = stop the controller). The algorithms are the samples (GNSS localizer, pure pursuit, implement sequence), and ground truth is read only by the evaluation recording. Aggregation is `scripts/plot_machine_io.py`.

- Raw data: [bench/machine_io_e2e_cad_wl_summary.csv](bench/machine_io_e2e_cad_wl_summary.csv) (one row per run), [bench/machine_io_e2e_cad_wl_turn.csv](bench/machine_io_e2e_cad_wl_turn.csv), [bench/machine_io_e2e_cad_wl_expiry.csv](bench/machine_io_e2e_cad_wl_expiry.csv), the separate Genesis measurement [bench/machine_io_genesis_measured_cad_wl.txt](bench/machine_io_genesis_measured_cad_wl.txt).
- All 24 runs reached their end condition (goal, sequence completed, recording after expiry). RAW rejections 0, sensor drops and queue overflows 0.
- Genesis: maximum deviation from the path straight 1.30 to 1.69 m, turn 4.88 (ecu) / 3.03 (joint_rate) / 8.91 m (cab_lever). The turn deviation is the outward bulge at the corner (pure pursuit with a minimum turning radius of 5 m, and the response delay). Maximum estimation error of the samples 0.083 to 0.128 m. Controller encode → bridge apply p95 5.1 to 9.4 ms (wall clock; 9.4 is the one ecu expiry run, the others are 6.1 or less). RTF 0.998 to 1.000. expiry: EXPIRED 150 ms after the last RAW, the fallback is applied, 0.24 to 0.39 s and 0.20 to 0.38 m to stop (from 1.5 to 1.6 m/s).
- Mock shows the same tendency (turn 3.23 to 7.41 m, maximum estimation error 0.067 to 0.077 m).
- The Genesis overruns (ticks that missed their period) vary between runs. For ecu implement and expiry they were 98 / 29 in the recorded runs and 1 to 14 in two more runs each under the same conditions. The other runs have 1 to 6. RTF is 1.0 in all of them.
- Figures: ![turn](images/machine_io_e2e_turn.png) ![expiry](images/machine_io_e2e_expiry.png)
- Not a performance target. The RAW output noise and delay, the sensor values and the responses are all assumed.
- The 8 `wl_ecu_example` (ecu) runs were measured with the raw channels of §4.1 (version 0.2), in runs separate from the other 16 under the same conditions.

### 13.1 Local models (not distributed)

With `scripts/run_machine_io_e2e.sh --model <name> --backend genesis --rtf 1` (in the `--private-models` container), the same end-to-end test can be run locally with a local model too. The profile is a local file (`configs/local/`, not tracked by git) in which only `geometry.from_model` of the public one is rewritten; raw data, logs and time series are kept only in the local `runs/` (not tracked by git) and not committed.

## 14. Properties of the Genesis IMU acceleration (cad_wl, one run)

In the Genesis measurement of §13 ([bench/machine_io_genesis_measured_cad_wl.txt](bench/machine_io_genesis_measured_cad_wl.txt)), the specific force z of `imu_rear` ranged from min −0.06 to max 14.79 m/s². Where this comes from was investigated.

- Measurement: `scripts/measure_imu_accel.py` (host, no ROS, Genesis 1.5.0 CPU, cad_wl, flat ground, `imu_rear` of `cad_wl_canonical` and `cad_wl_basic` at 100 Hz). With a fixed sequence of RAW commands: at rest 0–2 s, straight acceleration 2–5 s (accelerator 0.25), steering 5–7 s, turning at constant articulation 7–10 s, full braking 10–12 s. At every physics tick, the noise-free specific force (the same difference as `ImuModel`) and Genesis' own link acceleration (`get_links_acc`, `get_links_acc_ang` transferred to the mount point) were recorded. Raw data [bench/imu_accel_cad_wl.csv](bench/imu_accel_cad_wl.csv); the figure is made with `--plot`. One run.
- **Not a computation error**: during the straight acceleration, the difference between the finite difference and Genesis' acceleration is at most 0.093 m/s². The direction of gravity (body tilt), the sample period (when `rate_hz` is slower than physics) and the transfer to the mount point were checked with analytic-solution checks in `tests/test_sensor_suite.py`. The finite difference is the mean acceleration over a sample period, so it can show an impact within one tick as smaller than Genesis' instantaneous value (last substep) (under braking, at the tick of Genesis' minimum −47.6 m/s² the difference gave −24.7; the minimum of the difference was −48.4 on another tick).
- **Where the outliers come from** (noise-free, per sample):

| Interval | fx m/s² | fy m/s² | fz m/s² | Cause |
|---|---|---|---|---|
| At rest (2 s from reset) | −9.81–1.24 | −0.15–0.14 | −0.04–14.93 | The reset pose is above the equilibrium position: about 0.05 s of free fall (specific force 0, correct; the first sample is +g because it has no previous velocity), a landing impact on one sample (fx −9.8, fz 11.1), up to 14.9 through the suspension, settling to ±0.3 at 0.9 s and ±0.1 at 1.5 s |
| At rest (after 1.0 s to 2.0 s, (1.0, 2.0]) | −0.07–0.20 | 0.00–0.00 | 9.52–9.96 | Residual oscillation |
| Straight acceleration | 0.77–1.73 | 0.00–0.00 | 9.44–9.99 | No outliers |
| Steering | 0.00–1.24 | −0.20–2.09 | 9.58–10.04 | No outliers |
| Turning (constant articulation) | −0.06–0.75 | 1.97–3.56 | 9.70–9.90 | No outliers (the median fy of 3.1 is the centripetal acceleration) |
| Full braking (from 6.0 m/s) | −48.4–1.2 | −12.0–22.8 | 1.6–51.9 | Wheel locking (at least one wheel held on 185 of 200 ticks; `wheels_held` and the wheel rim speeds in the record) and contact impacts (the details of how the tire–ground contact is resolved were not investigated). Many are single-tick values (9 of 200 samples have \|fx\| > 15). 0.88 s to stop, mean deceleration 6.9 m/s² |

- Candidates that did not apply: the wheel supports (terrain boxes) never moved on flat ground (`support_active` in the record is 0). Repeating `step(1)` of `MachineIoBackend` only reads `sensor_taps()` after the physics of each tick, and the finite difference matches Genesis' own acceleration. Articulation produces no outliers in the constant-articulation turn.
- The 14.79 of §13 is this landing right after reset (that test starts accelerating from reset and collects the first 200 samples). Samples 101–200 of the same test were 8.46 to 12.46 m/s² (with the suite's noise; that test accelerates from reset, so the rest interval of the table above does not apply directly).
- **Filter**: setting `params.accel_lowpass_samples` to N averages the specific force of the last N samples (moving average, delay (N−1)/2 samples; the total change in velocity does not change). In the braking interval, N = 5: fx −17.9 to 0.5; N = 10: fx −11.0 to 0.5, fz 4.6 to 16.6. The landing peak (slow oscillation) hardly gets smaller (14.6 at N = 10). The default is 1 (no averaging): the impacts and the landing are motion that actually happened in the simulation, and impacts also enter a real IMU. Specify it in the sensor suite when you want to match the bandwidth (internal filter) of a real IMU.
- Note for users: for about 1.5 s right after reset, the specific force oscillates even at rest. Start rest detection and IMU bias estimation after that. Treat large single-sample values from full braking or height steps as outliers on the algorithm side.
- Figure (noise-free; thin line = per sample, thick line = 10-sample mean): ![IMU specific force](images/machine_io_imu_accel.png)
- Not checked: slopes, piles, soft ground, payload, other models, GPU, changing Genesis' `substeps`, repeat runs. The values are the result of the provisional drive model and suspension, not real-machine data.
