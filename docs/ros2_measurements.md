# ROS 2 bridge measurement records

English | [日本語](ros2_measurements.ja.md)

Records of the latency and RTF measurements of the ROS 2 bridge (SIM): conditions, commands, tables and where the raw data is.
How to use the bridge is in [ros2.md](ros2.md). The current values and the recommended settings are summarized in [rtf_matrix.md](rtf_matrix.md) §9.

- **The section numbers are shared with [ros2.md](ros2.md), [ros2_sensors.md](ros2_sensors.md) and [ros2_internals.md](ros2_internals.md)**. The section with the same number in one of them describes the feature. Numbers without a measurement are left out.
- Measurements were made on WSL2 (the environment in [manual.md](manual.md) §2.1). Conditions differ between sections, so do not compare their values directly.
- Nothing was measured in other environments (such as native Linux).

## Contents

<!-- toc:start -->
- [8. Latency measurement (`scripts/bench_ros2_bridge.py`)](#8-latency-measurement-scriptsbench_ros2_bridgepy)
- [12. Putting the Genesis wheel loader on the bridge](#12-putting-the-genesis-wheel-loader-on-the-bridge)
  - [12.5 Latency measurement (Genesis, 3 runs per condition)](#125-latency-measurement-genesis-3-runs-per-condition)
  - [12.6 RTF and bridge overhead (Genesis)](#126-rtf-and-bridge-overhead-genesis)
  - [12.10.1 Measurement (cad_wl, height field only)](#12101-measurement-cad_wl-height-field-only)
- [13. C++ ROS frontend (experimental)](#13-c-ros-frontend-experimental)
  - [13.7 cad_backhoe, cad_dozer, cad_truck (joint command schema)](#137-cad_backhoe-cad_dozer-cad_truck-joint-command-schema)
- [15. Cameras and reset](#15-cameras-and-reset)
  - [15.6 Measurement conditions (cad_wl, 3 runs each, rigid grain pool as default)](#156-measurement-conditions-cad_wl-3-runs-each-rigid-grain-pool-as-default)
  - [15.7 Measurement results (cad_wl, 3 runs each)](#157-measurement-results-cad_wl-3-runs-each)
  - [15.8.4 Measurement (rough guide)](#1584-measurement-rough-guide)
- [16. Joint-level commands and conversion from received signals](#16-joint-level-commands-and-conversion-from-received-signals)
  - [16.7 Latency and RTF of cad_backhoe, cad_dozer, cad_truck (3 runs per condition, rough guide)](#167-latency-and-rtf-of-cad_backhoe-cad_dozer-cad_truck-3-runs-per-condition-rough-guide)
- [17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck](#17-lidar-and-the-sensors-of-cad_backhoe-cad_dozer-cad_truck)
  - [17.6 Measurement (3 runs each, rough guide)](#176-measurement-3-runs-each-rough-guide)
- [18. Depth images](#18-depth-images)
  - [18.5 Measurement (3 runs each, same session, rough guide)](#185-measurement-3-runs-each-same-session-rough-guide)
- [19. Standard-message teleop sample](#19-standard-message-teleop-sample)
  - [19.5 Watching the simulation in the Genesis viewer (`--viewer`)](#195-watching-the-simulation-in-the-genesis-viewer---viewer)
- [20. Several machines on one bridge (scene bridge)](#20-several-machines-on-one-bridge-scene-bridge)
  - [20.6 RTF](#206-rtf)
<!-- toc:end -->

## 8. Latency measurement (`scripts/bench_ros2_bridge.py`)

**Results**

- Environment: Docker on WSL2. No other heavy work was running.
- Image: `coaria:ros2-jazzy`. The base is the one in [ros2.md](ros2.md) §2. Fast DDS is the Jazzy default; CycloneDDS is 2.2.4.
- The backend is Mock (no physics engine). The bridge is realtime, RTF 1. Commands at 100 Hz, expiry 100 ms, 30 seconds. 3 runs per condition.
- Commands (a separate `--out` per run, merged into one CSV):

```bash
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 10000000 --out docs/bench/<file>.csv --note "rep N"
scripts/ros2_docker.sh bench --seconds 30 --rate 100 --tick-ns 1000000  --out docs/bench/<file>.csv --note "rep N"
```

- CSV: `docs/bench/ros2_bridge_latency.csv` (24 rows; the table shows the 12 rows whose `bridge_executor` is `single`; `note` is the run number).
- The table values are the 3 runs listed as they are (ms). "Accepted" is the number, out of 3000, whose own sequence appeared in the feedback.

| Physics tick | RMW | p50 | p99 | max | Accepted / 3000 | Physics delay (overrun) |
|---|---|---|---|---|---|---|
| 10 ms | Fast DDS (B05/B08) | 3.07 / 3.89 / 2.74 | 3.77 / 4.56 / 3.47 | 4.1 / 5.4 / 4.3 | 3000 ×3 | 0 ×3 |
| 10 ms | CycloneDDS (B05/B09) | 3.15 / 3.30 / 2.40 | 3.63 / 3.94 / 3.08 | 4.3 / 4.7 / 3.8 | 3000 ×3 | 0 ×3 |
| 1 ms | Fast DDS | 1.21 / 0.54 / 0.63 | 1.30 / 0.74 / 0.83 | 1.6 / 2.7 / 1.3 | 3000 ×3 | 2 / 3 / 2 |
| 1 ms | CycloneDDS | 0.88 / 0.94 / 0.59 | 1.01 / 1.13 / 0.75 | 2.7 / 2.3 / 2.7 | 3000 ×3 | 4 / 8 / 4 |

![p50 and p99 of the round trip from command to feedback. Left: Mock (ticks of 10 ms and 1 ms); right: Genesis cad_wl](images/ros2/latency.png)

*The vertical axis is logarithmic. Each point is one run (3 runs per condition). Left is `docs/bench/ros2_bridge_latency.csv` (Mock), right is `docs/bench/ros2_bridge_genesis_cad_wl.csv` (§12.5). Made with `scripts/docs_figures/ros2.py latency`.*

How to read it:

- With a 10 ms tick, most of the latency is the wait until the next physics tick. The command rate and the tick are the same, so the value is set by the phase.
- With a 1 ms tick, p50 was 0.5 to 1.2 ms and p99 was 0.7 to 1.3 ms. This is a rough guide for the round trip of the bridge (rclpy, Mock) and DDS.
- Even with a 1 ms tick, the physics delay was small (2 to 8 times in 30 seconds). This is Mock, so these are not values with Genesis.
- Only the round trip command → accepted feedback was measured. Latency and RTF with Genesis (cad_backhoe, cad_dozer, cad_truck) are in §16.7.

## 12. Putting the Genesis wheel loader on the bridge

### 12.5 Latency measurement (Genesis, 3 runs per condition)

- Command: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/<file>.csv`
  - `--reps` is the number of runs per condition; `--append` adds to the CSV (rejected if the header columns differ from the existing CSV, so that CSVs with old columns are not broken).
- Measurement: `scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --reps 3 --out docs/bench/ros2_bridge_genesis_cad_wl.csv`.
- Conditions: Genesis cad_wl, flat ground, CPU, the bridge defaults (no `--grains`), realtime, RTF 1, tick 10 ms. Commands at 100 Hz, expiry 100 ms, 30 seconds, brake held in place (`--inputs hold`, the Genesis default). The bridge and the client are separate processes. Order: the 4 conditions of rep 1 → rep 2 → rep 3 (no other measurement at the same time).
- Environment: image `coaria:ros2-genesis`, WSL2. The values are the 3 runs listed as they are (ms); one session, a rough guide.

| RMW | p50 | p99 | max | Accepted / 3000 | overrun | resync | step mean |
|---|---|---|---|---|---|---|---|
| Fast DDS | 10.09 / 6.05 / 4.81 | 12.09 / 7.49 / 6.41 | 14.9 / 9.5 / 8.1 | 3000 ×3 | 0 ×3 | 0 ×3 | 3.14 / 2.63 / 2.65 |
| CycloneDDS | 3.66 / 5.99 / 11.62 | 5.03 / 7.49 / 13.12 | 7.0 / 12.3 / 14.8 | 3000 ×3 | 0 ×3 | 0 ×3 | 2.60 / 2.61 / 3.01 |

How to read it:

- Physics kept up with the wall clock (overrun 0 in 3090 to 3123 ticks); `backend.step` averaged 2.6 to 3.1 ms.
- p50 was 3.7 to 11.6 ms and changed a lot from run to run. The command rate and the tick have the same period, so the value is thought to be set by their phase (not checked). 3 runs cannot show a difference between Fast DDS and CycloneDDS.
- The provisional target "P99 command delivery within 5 ms" is not met (p99 5.0 to 13.1 ms, including the wait for the next tick of up to 10 ms).
- Connect time (build and compilation, with cache) 8.6 to 10.4 s.
- The latency of cad_backhoe, cad_dozer and cad_truck is in §16.7.

### 12.6 RTF and bridge overhead (Genesis)

Measured with `scripts/bench_ros2_genesis_rtf.py` (`scripts/ros2_docker.sh rtf-genesis [args]`).

- The same Genesis machine (`--model`, default cad_wl; flat ground, CPU, no cameras, `control_mode="machine"`) is driven with the same command sequence.
  - The command sequence (`lever_values`): brake kept on, accelerator 0.5, boom lever ±0.6 (sign changes every 100 commands), bucket lever ±0.5 (every 50 commands).
- Three ways of driving:
  - **direct**: no ROS. `send_command` and `step` are called in another process in the same container.
  - **lockstep**: the bridge is started in another process (`--mode ros2_lockstep`). The client calls the `step` service one after another without waiting, with the command in the request (no rate limit).
  - **realtime**: the bridge is started at RTF 1 (`--mode ros2_realtime`). The client sends the same command sequence on the topic.
- 3000 ticks per run (30 seconds of simulation). 2 ticks per command (50 Hz commands, the tracker default) and 1 tick (100 Hz).
- RTF is the simulation time advanced / the wall-clock time for it. The connect time (build and compilation) is measured separately and not included in RTF.
  - The number of lockstep ticks is counted from the difference between the stamps of the first and last feedback (rejected requests do not advance).
  - The realtime RTF is computed from the stamps of the feedback received by the client and the times they were received. Overruns are counted over the whole bridge (from right after start until stop).
- Genesis is rebuilt in a new process for each run (the kernel cache is warm).
- Bridge overhead is 1 − lockstep RTF / direct RTF. direct and lockstep are compared as pairs in the same time slot (because the direct RTF changes from day to day).

**realtime (paced at RTF 1)** (cad_wl, no sensors, the bridge defaults (no `--grains`), 3 runs per condition; image `coaria:ros2-genesis`; one session, a rough guide). Commands (one at a time in this order, no other measurement at the same time):

```bash
scripts/ros2_docker.sh rtf-genesis --modes realtime --reps 3 --ticks 3000 --ticks-per-command {2|1} \
    --rmw {rmw_fastrtps_cpp|rmw_cyclonedds_cpp} [--append] --out docs/bench/ros2_bridge_genesis_rtf_cad_wl.csv
```

| Commands | RMW | RTF | overrun / bridge ticks | `backend.step` mean / max (ms) |
|---|---|---|---|---|
| 50 Hz | Fast DDS | 1.000 ×3 | 0 / 0 / 0 (3090 ticks) | 2.91 / 2.85 / 2.94, max 7.1–8.2 |
| 50 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0 (3101–3102 ticks) | 2.95 / 2.73 / 2.82, max 6.7–8.7 |
| 100 Hz | Fast DDS | 1.000 ×3 | 4 / 0 / 0 (3090 ticks) | 3.09 / 2.64 / 2.94, max 6.9–12.6 |
| 100 Hz | CycloneDDS | 1.000 ×3 | 0 / 0 / 0 (3102 ticks) | 2.83 / 2.71 / 2.66, max 7.4–9.8 |

- **realtime RTF 1 was kept** in all 12 runs (overrun 0 to 4 in 3090 to 3102 ticks, zero rejections). The mean of `backend.step` was 2.6 to 3.1 ms, with margin in the 10 ms tick; the run with 4 overruns had a max of 12.6 ms.
- Connect time (build and compilation, with cache): 8.7 to 9.0 s.
- The lockstep overhead of the wheel loader is in §12.10.1 (C++ frontend and rclpy, height field only) and §15.7 (with and without sensors).
- Values for cad_backhoe, cad_dozer and cad_truck are in §16.7 and §16.7.2.
- The current values of the bridge (overhead, realtime, sensors, recommended settings) are summarized in one place in [rtf_matrix.md](rtf_matrix.md) §9.

### 12.10.1 Measurement (cad_wl, height field only)

- How compared: per rep and per rate (the order of the rates shuffled per rep with `shuf`), direct twice and the three bridges (rclpy, C++ frontend with `--spin-us 0` and with `--spin-us 5000`) were run one at a time in an order shuffled with `shuf` each time. The overhead is compared with the mean of the two direct runs in the same rep. The "Summary" compares the means of 3 runs (6 direct runs).
- Conditions: Genesis cad_wl, flat ground, `--grains 0` (height field only), no sensors, Fast DDS, Python client (spin), 3000 ticks, a new container for every run. Image `coaria:ros2-genesis`; one session, a rough guide.
- Command (one run): `docker compose -f docker/compose.ros2-genesis.yaml run --rm ros2-genesis python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --ticks-per-command {1|2} --modes {direct|lockstep} [--frontend cpp --spin-us {0|5000}] --grains 0 --append --out docs/bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv --note v5-<variant>-tpc<1|2>-r<rep>-p<position>`.
- CSV: [bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv](bench/ros2_bridge_genesis_rtf_v5_cad_wl.csv) (30 rows).

| Commands | Bridge | lockstep RTF (rep 1 / 2 / 3) | Overhead per rep | Summary |
|---|---|---|---|---|
| 100 Hz | rclpy (default) | 4.40 / 4.52 / 4.48 | 21.8 / 21.6 / 22.6% | 22.0% |
| 100 Hz | C++ frontend (`--spin-us 0`) | 5.24 / 5.19 / 5.28 | 6.9 / 10.0 / 8.8% | **8.6%** |
| 100 Hz | C++ frontend (`--spin-us 5000`) | 5.23 / 5.40 / 5.43 | 7.1 / 6.2 / 6.4% | 6.6% |
| 50 Hz | rclpy (default) | 5.07 / 5.27 / 5.21 | 14.6 / 10.6 / 11.5% | 12.2% |
| 50 Hz | C++ frontend (`--spin-us 0`) | 5.62 / 5.67 / 5.62 | 5.2 / 3.8 / 4.5% | **4.5%** |
| 50 Hz | C++ frontend (`--spin-us 5000`) | 5.72 / 5.58 / 5.68 | 3.5 / 5.3 / 3.6% | 4.1% |

- direct: 100 Hz 5.57 to 5.80 (mean 5.728), 50 Hz 5.83 to 5.97 (mean 5.903). Zero rejections; the final boom and bucket angles were the same as direct in all runs.
- The C++ frontend (`--spin-us 0`) gives 8.6% at 100 Hz and 4.5% at 50 Hz (summary). At 100 Hz one rep was at 10.0%, so the margin to the 10% target is small. The default rclpy gives 22.0% and 12.2% and does not meet it.
- The CPU use of the frontend was not measured with cad_wl.

**Not verified**: with sensors, CycloneDDS, rocks (`coarse_rock`), particle patches, native Linux, lockstep RTF through the tracker, whether to make the C++ frontend the default (machine I/O profiles cannot be used with the C++ frontend).

## 13. C++ ROS frontend (experimental)

### 13.7 cad_backhoe, cad_dozer, cad_truck (joint command schema)

**Bridge cost** (3 runs each, no sensors, 3000 ticks, 2 ticks / command, no warm-up)

- Environment: `coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS, flat ground, WSL2. `--spin-us 0`. Per rep, the machines and combinations were run in order, and each combination ran direct and lockstep once each (a new container for every run).
- CSV: [bench/ros2_bridge_genesis_rtf_site_cpp.csv](bench/ros2_bridge_genesis_rtf_site_cpp.csv) (36 rows; `note` is `laneC1-<machine>-<frontend>-<client>-r<rep>`).
- Command (one run): `docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --model cad_backhoe|cad_dozer --motion kinematic --modes direct,lockstep --ticks-per-command 2 --append --out /scr/rtf_cpp_site.csv --note ... [--frontend cpp --spin-us 0 [--client-impl cpp]]`

| Machine (kinematic) | Frontend / client | Direct RTF | lockstep RTF | Overhead (per rep) | Bridge cost mean / p99 difference (ms / step) |
|---|---|---|---|---|---|
| cad_backhoe | rclpy / Python | 18.8–21.1 | 12.5–13.8 | 34–37% | 0.51–0.59 / 0.64–0.88 |
| cad_backhoe | C++ / Python | 19.2–20.7 | 12.7–13.5 | 33–35% | 0.50–0.53 / 0.63–0.64 |
| cad_backhoe | C++ / C++ | 19.7–20.4 | 14.9–15.9 | **22–24%** | **0.27–0.33** / 0.28–0.35 |
| cad_dozer | rclpy / Python | 30.1–31.2 | 17.6–18.0 | 41–42% | 0.46–0.48 / 0.59–0.69 |
| cad_dozer | C++ / Python | 27.4–30.1 | 14.6–17.8 | 40–47% | 0.46–0.64 / 0.53–1.47 |
| cad_dozer | C++ / C++ | 28.8–30.6 | 19.8–20.9 | **31–33%** | **0.30–0.34** / 0.31–0.42 |

- **With the Python client, switching to the C++ frontend hardly changed the cost** (cad_backhoe mean 0.54 → 0.51 ms, cad_dozer 0.47 → 0.52 ms; in the second cad_dozer C++ / Python run, direct was also low at 27.4 and the lockstep p99 was large at 1.47 ms; estimated to be other load but not checked; excluding it gives 0.46 to 0.47 ms). With the wheel loader, the frontend and client in another process can finish the round trip while the physics host runs the next tick's terrain work (`prepare_next_tick`) (ros2_internals.md §12.10). The backend of these machines (`SiteJointBackend`) has no `prepare_next_tick`, so there is no work to overlap with the round trip. This is the estimated reason, but it was not measured separately.
- With the C++ frontend and C++ client, the cost is 0.27 to 0.34 ms / step (about 60% of the Python combination), and the overhead is 22 to 24% for cad_backhoe and 31 to 33% for cad_dozer. **For the kinematic cad_backhoe and cad_dozer, no combination reaches the target of 10% or less** (because one direct step is light, about 0.65 to 1.0 ms). The C++ client is a different condition (only 4 command names; none of the Python client's work).
- Zero rejections. The final joint positions (swing / boom of cad_backhoe, blade lift / tilt of cad_dozer) were the same as direct in all runs (4 decimal places).
- Not measured: the dynamic variants, cad_truck, `--spin-us 5000`, CycloneDDS, realtime (latency), lockstep through the tracker.

## 15. Cameras and reset

### 15.6 Measurement conditions (cad_wl, 3 runs each, rigid grain pool as default)

- What was compared (all with the same image `coaria:ros2-mio` + `docker/compose.ros2-mio.wsl.yaml` (rendering on the D3D12 GPU, physics on CPU)):
  - **S3**: ego camera (640×360, 20 Hz, `fast`, asynchronous worker) + `--machine-io-profile cad_wl_canonical` (IMU 100 Hz, articulation encoder 100 Hz, wheel speed 50 Hz, 2 GNSS at 10 Hz). Rigid grain pool at default (60 grains for soil).
  - **S0**: no sensors. Pool at default (60 grains).
  - **R0**: no sensors, `--grains 0` (height field only; the same terrain condition as §12.10.1).
  - The number of pool grains is the `rock_pool` column in the CSV. `--scenario flat` (the pile moved outside), so there is no digging and the grains stay parked.
- Conditions: cad_wl, 3000 ticks, Fast DDS, the default rclpy bridge (with `lockstep_prepare`), Python client (spin), commands at 100 Hz (`--ticks-per-command 1`) and 50 Hz (2), warm-up of 20 commands (outside the timing). 3 runs each. Within each block per rep and rate, the order of the 7 runs (S3 direct / lockstep / realtime, S0 and R0 direct / lockstep) was decided with `shuf`, and the order of the rates per rep also with `shuf`. A new container and process for every run, with no other measurement at the same time. WSL2. One session, a rough guide.
- direct: runs the same backend settings (with cameras, `render_wait=True`) in the same process and only receives all images with `drain_frames()` (no ROS, no conversion). The lockstep / realtime clients subscribe to all sensor topics and count them.
- CSV: [bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv](bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv) (42 rows; `note` is `<condition>-<mode>-tpc<1|2>-r<rep>-p<position in block>`).
- Command (one run):

  ```
  docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
    mio python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 \
    --rmw rmw_fastrtps_cpp --sensor-columns --append \
    --out docs/bench/ros2_bridge_genesis_rtf_sensors_cad_wl.csv --warmup-commands 20 \
    --ticks-per-command {1|2} --modes {direct|lockstep|realtime} --note <note> \
    [S3: --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical] [R0: --grains 0]
  ```

### 15.7 Measurement results (cad_wl, 3 runs each)

Per rep (overhead = 1 − lockstep / direct, within the same rep and rate; increase per tick = (lockstep wall clock − direct wall clock) / 3000):

| Commands | Condition | rep | direct RTF | lockstep RTF | Overhead | Increase per tick |
|---|---|---|---|---|---|---|
| 100 Hz | S3 camera + IMU and others | 1 | 3.316 | 2.339 | 29.5% | 1.26 ms |
| 100 Hz | S3 camera + IMU and others | 2 | 2.964 | 2.215 | 25.3% | 1.14 ms |
| 100 Hz | S3 camera + IMU and others | 3 | 3.090 | 2.230 | 27.8% | 1.25 ms |
| 100 Hz | S0 no sensors | 1 | 4.346 | 3.523 | 18.9% | 0.54 ms |
| 100 Hz | S0 no sensors | 2 | 4.278 | 3.432 | 19.8% | 0.58 ms |
| 100 Hz | S0 no sensors | 3 | 4.237 | 3.378 | 20.3% | 0.60 ms |
| 100 Hz | R0 no sensors, `--grains 0` | 1 | 5.760 | 4.533 | 21.3% | 0.47 ms |
| 100 Hz | R0 no sensors, `--grains 0` | 2 | 5.755 | 4.445 | 22.8% | 0.51 ms |
| 100 Hz | R0 no sensors, `--grains 0` | 3 | 5.642 | 4.133 | 26.7% | 0.65 ms |
| 50 Hz | S3 camera + IMU and others | 1 | 3.293 | 2.479 | 24.7% | 1.00 ms |
| 50 Hz | S3 camera + IMU and others | 2 | 3.273 | 2.549 | 22.1% | 0.87 ms |
| 50 Hz | S3 camera + IMU and others | 3 | 3.267 | 2.532 | 22.5% | 0.89 ms |
| 50 Hz | S0 no sensors | 1 | 4.363 | 4.032 | 7.6% | 0.19 ms |
| 50 Hz | S0 no sensors | 2 | 4.401 | 3.880 | 11.8% | 0.31 ms |
| 50 Hz | S0 no sensors | 3 | 4.334 | 3.764 | 13.2% | 0.35 ms |
| 50 Hz | R0 no sensors, `--grains 0` | 1 | 6.071 | 5.201 | 14.3% | 0.28 ms |
| 50 Hz | R0 no sensors, `--grains 0` | 2 | 5.893 | 5.217 | 11.5% | 0.22 ms |
| 50 Hz | R0 no sensors, `--grains 0` | 3 | 5.874 | 5.015 | 14.6% | 0.29 ms |

Summary:

| Commands | Condition | direct RTF mean (min–max) | lockstep RTF mean (min–max) | Overhead of the means | Overhead per rep (min–max) |
|---|---|---|---|---|---|
| 100 Hz | S3 camera + IMU and others | 3.12 (2.96–3.32) | 2.26 (2.21–2.34) | **27.6%** | 25.3–29.5% |
| 100 Hz | S0 no sensors | 4.29 (4.24–4.35) | 3.44 (3.38–3.52) | **19.7%** | 18.9–20.3% |
| 100 Hz | R0 no sensors, `--grains 0` | 5.72 (5.64–5.76) | 4.37 (4.13–4.53) | **23.6%** | 21.3–26.7% |
| 50 Hz | S3 camera + IMU and others | 3.28 (3.27–3.29) | 2.52 (2.48–2.55) | **23.1%** | 22.1–24.7% |
| 50 Hz | S0 no sensors | 4.37 (4.33–4.40) | 3.89 (3.76–4.03) | **10.9%** | 7.6–13.2% |
| 50 Hz | R0 no sensors, `--grains 0` | 5.95 (5.87–6.07) | 5.14 (5.01–5.22) | **13.5%** | 11.5–14.6% |

- **RTF ≥ 1 (including sensors and ROS) was met in this environment and this scene**: realtime (paced at RTF 1) had RTF 1.000 in all 6 runs, with overrun 0 in 5 runs and 2 (out of about 3390 ticks) in 1 run (100 Hz). lockstep without pacing was 2.21 to 2.55.
- **Bridge overhead ≤ 10% was not met**: with sensors (S3), 27.6% (100 Hz) / 23.1% (50 Hz). Without sensors, 19.7% / 10.9% with the pool and 23.6% / 13.5% with the height field only (R0).
- The share of the rigid grain pool (60 parked grains), from the mean RTF: in direct, +0.58 ms per tick (100 Hz, R0 1.75 → S0 2.33 ms) / +0.61 ms (50 Hz). The bridge's increase per tick is about the same for S0 and R0 (100 Hz 0.54 to 0.60 / 0.47 to 0.65 ms), so the overhead % moves with the denominator (direct).
- The share of sensors (camera + IMU and others): in direct, +0.87 ms per tick (100 Hz) / +0.76 ms (50 Hz) (S0 → S3). The bridge's increase per tick at 100 Hz goes from 0.54 to 0.60 ms for S0 to 1.14 to 1.26 ms for S3. The breakdown between the camera and the IMU and others was not measured separately.
- The final boom and bucket angles were the same for direct and lockstep in all conditions and reps (4 decimal places). Zero rejections. lockstep overrun 0.

Sensor (S3) details (min to max of 3 runs):

| Item | lockstep 100 Hz | lockstep 50 Hz | realtime 100 Hz | realtime 50 Hz |
|---|---|---|---|---|
| Images received (during timing) | 600 / 600 (all 3 runs) | 600 / 600 | 662–664 | 661–666 |
| Image receive rate (wall clock) | 44.3–46.8 Hz (no pacing; 20 Hz in simulated time) | 49.5–50.9 Hz | 19.91–19.94 Hz | 19.87–20.01 Hz |
| Missed | 0 (IMU also 3001 / 3001) | 0 (IMU 3002) | 2–3 images against 665–666 `frame_info` messages (best effort) | 0–4 images |
| Images published (bridge lifetime) | 605 (including connect, warm-up and the last image) | 609 | 676–678 | 677 |
| Last image of the episode (`camera_tail_published`) | 1 | 1 | 0 (realtime does not wait) | 0 |
| Overflow / overwrite / renderer skip | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0–1 | 0 / 0 / 0 |
| Rendered / arrived | 605 / 605 | 609 / 609 | 677–678 / 676–678 | 678 / 677 |
| Acquisition to publish p50 | 17.3–17.9 ms | 16.5–18.8 ms | 30.83–30.87 ms | 30.86–30.88 ms |
| Acquisition to publish p99 | 21.9–24.7 ms | 24.1–28.8 ms | 32.1–40.6 ms | 32.0–32.3 ms |
| ndarray → `Image.data` | 0.102–0.108 ms | 0.102–0.107 ms | 0.094–0.100 ms | 0.097–0.113 ms |
| `publish()` | 0.20–0.21 ms | 0.20–0.21 ms | 0.18–0.19 ms | 0.19 ms |
| Worker `cam.render` (including GPU → CPU readback) mean / p99 | 10.2–12.7 / 14.9–21.1 ms | 8.8–12.7 / 14.2–21.0 ms | 18.5–19.2 / 22.1–28.6 ms | 19.0–19.4 / 22.4–23.9 ms |
| Worker write to shared memory | 0.038–0.040 ms | 0.037–0.040 ms | 0.037 ms | 0.037–0.039 ms |
| `poll()` copy in the physics process | 0.052–0.057 ms | 0.050–0.052 ms | 0.048–0.054 ms | 0.047–0.052 ms |
| CPU (cores): bridge / worker / client | 1.04–1.06 / 0.29 / 0.28 | 1.02–1.06 / 0.30–0.31 / 0.21–0.23 | 0.46–0.49 / 0.12–0.13 / 0.09–0.10 | 0.44–0.47 / 0.12–0.13 / 0.09–0.10 |

- direct (S3): rendered 605 / 609 times, arrived 604 / 608 (the bench's direct does not wait for the image still being rendered at the end; this is not a loss in the bridge), `cam.render` mean 6.0 to 6.7 ms, CPU 1.03 to 1.04 cores / worker 0.35 to 0.36 cores.
- CPU is utime + stime from `/proc` taken only during timing, divided by the wall clock. GPU utilization was not sampled.
- The GPU → CPU readback (`glReadPixels`) is included in `cam.render` and not separated. The copies after that are CPU only (shared memory → new array → `Image.data` → rclpy serialization). It is not zero-copy.
- realtime acquisition to publish is about 30.9 ms because realtime does not wait for the image and receives it with the `poll()` of the first tick (10 ms ticks) after rendering finishes; `cam.render` of the render worker took 18.5 to 19.4 ms in realtime against 8.8 to 12.7 ms in lockstep (the cause of the difference was not checked). lockstep waits for the previous image at the camera tick.
- A few images were lost in realtime: the small `frame_info` with the same time arrived, so best-effort DDS is thought to have dropped the large message (691 kB) (Fast DDS settings left at default; not checked). Overwrites were 0.

**Not verified**: CycloneDDS. Native Linux. GPU utilization. The cause of image loss in realtime (Fast DDS settings). Two cameras. `sync` rendering. Measurement with sensors in a scene with a pile (moving grains). The breakdown of the increase between the camera and the IMU and others. The time a reset takes. Cameras on the C++ frontend (not implemented).

### 15.8.4 Measurement (rough guide)

- Common: `cad_wl`, `--scenario pile`, `fast`, 20 Hz, asynchronous rendering, image `coaria:ros2-camcomp` + `docker/compose.ros2-mio.wsl.yaml` (rendering on the D3D12 GPU, physics on CPU), Fast DDS, WSL2. No other GPU work at the same time. (1) and (2) are one run per condition (two runs for 1280×720 ego raw and JPEG), and (3) is two runs each, so the spread is mostly unknown.
- Driving: a fixed command (`drive_values`) that switches between forward and reverse every 4 s and also moves the steering, boom and bucket. ego is a camera attached to the body and moving with it; side is a fixed camera.
- CSV: [bench/ros2_camera_transport_offline.csv](bench/ros2_camera_transport_offline.csv), [bench/ros2_camera_transport_live.csv](bench/ros2_camera_transport_live.csv), [bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv).

**(1) Size, compression time and image quality (compared on the same images)**. 100 frames rendered directly by Genesis (no ROS) (5 s, after 2 s of warm-up) were compressed with each transport in one thread of the same process, decoded, and compared with raw. The compression time is the wall clock of the call (including the RGB → YUV conversion).

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml -f docker/compose.ros2-mio.wsl.yaml \
  run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py offline \
  --res {640x360|1280x720} --cameras ego,side --frames 100 --out /s/offline.csv
```

1280×720 (raw is 2,764,800 B per frame, 55.3 MB/s at 20 Hz):

| Transport | ego: mean B / frame (p95) | ego: fraction of raw (1/N) | ego: MB/s at 20 Hz | Compression ms mean (p95) | ego: PSNR mean dB (min) | ego: SSIM mean | side (fixed): mean B |
|---|---|---|---|---|---|---|---|
| JPEG q50 | 36,028 (41,840) | 77 | 0.72 | 1.4 (1.6) | 38.3 (37.2) | 0.987 | 36,232 |
| JPEG q75 | 50,202 (59,956) | 55 | 1.00 | 1.4 (1.6) | 40.3 (39.2) | 0.992 | 51,488 |
| JPEG q90 | 82,225 (100,010) | 34 | 1.64 | 1.5 (1.6) | 42.8 (41.7) | 0.996 | 85,052 |
| PNG level 1 (lossless) | 565,549 | 4.9 | 11.3 | 22.2 (24.2) | ∞ | 1 | 647,554 |
| zstd (gzip 1, lossless) | 674,088 | 4.1 | 13.5 | 12.7 (15.2) | ∞ | 1 | 804,897 |
| H.264 libx264 CRF 23 | 21,503 (61,325) | 129 | 0.43 | 5.5 (6.0) | 40.3 (39.2) | 0.989 | 9,368 |
| H.264 libx264 CRF 28 | 12,258 (39,853) | 226 | 0.25 | 5.4 (5.9) | 38.8 (37.0) | 0.982 | 6,196 |
| H.264 NVENC CQ 28 | 8,838 (26,742) | 313 | 0.18 | 4.6 (5.0) | 40.0 (38.5) | 0.991 | 3,778 |
| HEVC libx265 CRF 30 | 4,485 (24,001) | 616 | 0.09 | 8.4 (12.5) | 37.7 (36.1) | 0.978 | 3,958 |
| HEVC NVENC CQ 30 | 6,963 (19,117) | 397 | 0.14 | 4.4 (4.9) | 39.7 (38.2) | 0.990 | 3,057 |

640×360 (raw 691,200 B, 13.8 MB/s): JPEG q75 18,830 B (1/37, 0.42 ms, PSNR 37.6 dB), H.264 libx264 CRF 28 5,006 B (1/138, 2.6 ms, 36.4 dB), H.264 NVENC CQ 28 3,166 B (1/218, 2.8 ms, 37.4 dB), HEVC NVENC CQ 30 2,595 B (1/266, 2.6 ms), PNG 1 189,802 B (6.7 ms), zstd 234,788 B (4.3 ms).

- The p95 sizes of H.264 / HEVC are keyframes (every 1 s, 5 frames). The mean includes keyframes. With the fixed camera (side), video compression works even better (1/732 with H.264 NVENC).
- SSIM is an approximation computed on the luminance of 8×8 blocks (for comparing transports; not an absolute value).
- Much of the NVENC compression time (about 5 ms) is thought to be the RGB → YUV420 conversion on the CPU (PyAV `reformat`) and the transfer to the GPU, but this was not measured separately.

**(2) realtime bridge (paced at RTF 1, 30 s)**. The bridge process and a subscriber in the same container (best effort, keep last 10; decodes everything). Latency is between `perf_counter` (CLOCK_MONOTONIC) values, from the start of acquisition (sending the snapshot to the render worker) to the entry of the receive callback. feedback is the count and interval of the machine feedback (100 Hz, best effort) received by the same subscriber.

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_camera_transport.py live \
  --res {1280x720|640x360} --cameras {ego|ego,side} --transport {raw|jpeg|h264|zstd|hevc} \
  [--quality 75] [--encoder h264_nvenc|libx264|hevc_nvenc] [--tick-profile] --duration-s 30 --out /s/live.csv
```

| Resolution | Cameras | Transport | Arrived / published (30 s) | B per frame | Received MB/s | Compression ms mean / p95 | publish → receive p50 / p99 ms | Acquisition → receive p50 / p95 / p99 ms | Receiver decode ms | Bridge CPU (cores) | feedback messages/s / interval p99 ms | overrun (about 3,314 ticks) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1280×720 | ego | raw | 584 / 600 (**16 frames lost**), 2nd run 589 / 600 (11 frames) | 2,764,800 | 53.8 | — | 2.5 / 3.0 | 33.9 / 34.9 / 35.6 | — | 0.48 | 100.0 / 15.0 | 3, 2nd run 2 |
| 1280×720 | ego | JPEG q75 | 600 / 600, 2nd run 600 / 600 | 48,544 | 0.97 | 1.4 / 1.6 | 0.14 / 0.26 | 32.3 / 33.3 / 34.4 | 4.4 | 0.55 | 100.0 / 11.2 | **24**, 2nd run **17** |
| 1280×720 | ego | H.264 NVENC | 599 / 599 | 8,571 | 0.17 | 5.0 / 7.3 | 0.17 / 0.28 | 36.3 / 38.7 / 45.2 | 1.6 | 0.56 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | H.264 libx264 | 599 / 599 | 11,756 | 0.23 | 3.2 / 3.7 | 0.18 / 0.34 | 34.3 / 35.4 / 43.1 | 0.6 | 0.66 | 100.0 / 11.2 | 2 |
| 1280×720 | ego | HEVC NVENC | 599 / 599 | 6,637 | 0.13 | 4.6 / 7.0 | 0.17 / 0.33 | 36.0 / 38.2 / 40.3 | 2.2 | 0.57 | 100.0 / 11.3 | 2 |
| 1280×720 | ego | zstd (gzip 1) | 598 / 600 (2 frames lost) | 579,476 | 11.6 | 12.4 / 16.4 | 0.45 / 0.75 | 43.4 / 46.3 / 52.6 | 5.9 | 0.75 | 100.0 / 15.5 | 10 |
| 1280×720 | ego,side | raw | 1150 / 1196 (**46 frames lost**) | 2,764,800 | 106.0 | — | 2.7 / 4.2 | 36.0 / 54.8 / 56.8 | — | 0.56 | 100.0 / 17.4 | 4 |
| 1280×720 | ego,side | JPEG q75 | 1200 / 1200 | 49,805 | 1.99 | 1.4 / 1.7 | 3.0 / 4.0 | 37.1 / 57.1 / 58.2 | 4.3 | 0.68 | 100.0 / 12.3 | **29** |
| 1280×720 | ego,side | H.264 NVENC | 1184 / 1184 | 5,964 | 0.23 | 4.4 / 9.2 | 0.16 / 0.36 | 38.6 / 66.3 / 71.5 | 1.2 | 0.67 | 100.0 / 12.0 | 3 |
| 1280×720 | ego,side | H.264 libx264 | 1198 / 1198 | 8,776 | 0.35 | 3.3 / 3.8 | 0.18 / 0.31 | 37.2 / 57.0 / 59.0 | 0.6 | 0.82 | 100.0 / 11.8 | 3 |
| 640×360 | ego | raw | 600 / 600 | 691,200 | 13.8 | — | 0.70 / 0.91 | 31.1 / 32.0 / 32.5 | — | 0.47 | 100.0 / 11.7 | 2 |
| 640×360 | ego | JPEG q75 | 600 / 600 | 18,309 | 0.37 | 0.46 / 0.51 | 0.10 / 0.21 | 31.1 / 32.0 / 33.0 | 1.3 | 0.48 | 100.0 / 11.2 | **17** |
| 640×360 | ego | H.264 NVENC | 600 / 600 | 3,207 | 0.06 | 2.7 / 4.2 | 0.14 / 0.27 | 33.5 / 35.4 / 36.5 | 0.7 | 0.51 | 100.0 / 11.3 | 3 |
| 640×360 | ego | H.264 libx264 | 600 / 600 | 4,852 | 0.10 | 0.98 / 1.1 | 0.14 / 0.25 | 31.6 / 32.5 / 33.4 | 0.4 | 0.51 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | raw | 1186 / 1200 (14 frames lost) | 691,200 | 27.3 | — | 0.91 / 1.4 | 31.8 / 41.9 / 51.9 | — | 0.49 | 100.0 / 12.4 | 2 |
| 640×360 | ego,side | JPEG q75 | 1200 / 1200 | 18,230 | 0.73 | 0.45 / 0.55 | 0.88 / 1.3 | 32.4 / 42.6 / 52.5 | 1.2 | 0.54 | 100.0 / 11.2 | **24** |
| 640×360 | ego,side | H.264 NVENC | 1199 / 1199 | 2,286 | 0.09 | 2.1 / 3.9 | 0.13 / 0.30 | 34.1 / 45.6 / 58.8 | 0.6 | 0.55 | 100.0 / 11.1 | 2 |
| 640×360 | ego,side | H.264 libx264 | 1200 / 1200 | 3,603 | 0.14 | 0.96 / 1.2 | 0.14 / 0.28 | 32.6 / 51.3 / 53.1 | 0.4 | 0.58 | 100.0 / 11.0 | 3 |

- "Lost" = images the bridge published during timing (`--camera-timing-log`) that did not reach the receiver. All the small `frame_info` messages with the same times arrived. **Best-effort DDS dropped only the large messages (raw, and fewer for zstd)**; JPEG / H.264 / HEVC lost 0 frames. raw lost 11 to 24 frames in all 5 runs with one 1280×720 camera (about 2 to 4%; including the `--tick-profile` runs), and 35 to 46 frames with two cameras.
- RTF was 0.9999 to 1.0001 in all 20 rows. Overwrites were 0. Renderer skips were 8 frames for NVENC with two 1280×720 cameras, and 0 to 1 elsewhere.
- **feedback**: 100.0 messages/s in all 20 rows (interval p99 11 to 17 ms). The interval p99 of the rows with compression (11 to 12 ms, zstd 15.5 ms) is smaller than raw (15 to 17 ms). This is because the raw conversion and publish are in the executor, while compression moved to the `images` thread (ros2_sensors.md §15.8.3).
- **The absolute latency from acquisition to receipt changes from run to run**: in this table, p50 is 32 to 36 ms for one 1280×720 camera. This is thought to be the phase between rendering and the tick (10 ms ticks), but this was not checked. **Compare only within the same set**: within the same set, JPEG and x264 are almost the same as raw (−1.6 to +0.4 ms), and NVENC is 2.4 ms slower (one 1280×720 camera). The compression time roughly cancels the raw DDS handoff (publish → receive 2.5 ms at 720p, compression 0.14 to 0.18 ms). zstd took 12 ms to compress and was about 10 ms slower. With two cameras, the two frames are compressed in turn in the same thread, so publish → receive of the second frame gets longer (p50 3.0 ms for JPEG).
- **Overrun (over the bridge lifetime, about 3,314 ticks including connect and warm-up): only JPEG is high**. 17 to 29 in 6 runs; raw, H.264 and HEVC 2 to 4; zstd 10. This is under 1% of ticks, and RTF and the feedback count did not drop. One `--tick-profile` run each (one 1280×720 camera): all 29 JPEG overruns were camera ticks, with a mean delay of 12.8 ms (max 33 ms); the breakdown is a physics thread wake-up delay (wake) of 12.6 ms mean and step 9.9 ms. The wake-up delay is larger than for raw (2 runs, wake 3.7 ms) and NVENC (3 runs, wake 4.7 ms). The compression CPU time (1.4 ms) is shorter than x264, so JPEG compression cannot be called the direct cause. With OpenCV's parallel threads set to one (`cv2.setNumThreads(1)`, 2 runs), the overruns were 19 and 17, so the count did not change. **The cause is not known**.
- CPU is utime + stime from `/proc` taken only during timing, divided by the wall clock. With compression, the bridge CPU is only 0.0 to 0.3 cores higher than raw.
- The last 5 rows of the CSV are the `--tick-profile` rows (columns `tp_*`) and the 2 rows of the OpenCV thread trial above.

**(3) lockstep (no pacing) RTF**. `scripts/bench_ros2_genesis_rtf.py --camera-transport` (the client subscribes to that topic and counts). 1280×720 ego, 2000 ticks, commands at 50 Hz, warm-up of 20 commands, 2 runs each (`--reps 2`):

```
... run --rm -v <scratch>:/s mio python3 scripts/bench_ros2_genesis_rtf.py --ticks 2000 \
  --ticks-per-command 2 --model cad_wl --scenario pile --cameras ego --camera-res 1280x720 \
  --sensor-columns --warmup-commands 20 --modes {direct|lockstep} --reps 2 --out /s/lock.csv --append \
  [--camera-transport jpeg --camera-quality 75 | --camera-transport h264 --camera-encoder h264_nvenc|libx264]
# Always point --out to a scratch location. If omitted, it writes outputs/bench/ros2_bridge_genesis_rtf.csv,
# which the ROS containers hide with a tmpfs (lost when the container exits)
```

| Transport | RTF (1st / 2nd run) | Wall clock per tick ms | Physics step ms / tick | Conversion (compression) per frame ms | Rendering ms mean / p99 | Acquisition → publish p50 / p99 ms | Arrived / published |
|---|---|---|---|---|---|---|---|
| direct (no ROS) | 3.43 / 3.37 | 2.92 / 2.97 | 2.91 / 2.96 | — | 6.8 / 12.7, 6.9 / 12.8 | — | — |
| raw | 2.65 / 2.60 | 3.77 / 3.84 | 3.17 / 3.24 | 0.39 (+ publish 0.79) | 11.2 / 15.6, 11.1 / 15.7 | 19.4 / 25.1, 19.5 / 25.5 | 401 / 409, 400 / 409 |
| JPEG q75 | 2.65 / **2.36** | 3.78 / 4.23 | 3.11 / 3.52 | 1.5 | 7.8 / 13.1, **14.0 / 24.5** | 14.9 / 23.5, 21.1 / 33.3 | 400 / 409 |
| H.264 NVENC | 2.46 / 2.41 | 4.07 / 4.15 | 3.21 / 3.28 | 2.5 | 7.0 / 13.1, 6.9 / 13.0 | 15.7 / 24.6, 15.9 / 22.2 | 400 / 409 |
| H.264 libx264 | 2.20 / 2.30 | 4.55 / 4.36 | 3.50 / 3.33 | 3.2 | 14.3 / 24.8, 11.8 / 23.5 | 21.6 / 35.5, 20.2 / 34.0 | 400 / 409 |

- **In lockstep, compression can lower RTF**: compared with raw (mean of 2 runs 2.63), JPEG was ±0% in the first run and −10% in the second. NVENC −7 to −8%, libx264 −13 to −16%. In lockstep, compression is in the executor thread, inside the topic publishing after the step (the dedicated thread is realtime only). In the runs that dropped, the render worker time was also longer (the second JPEG run, x264; thought to be CPU contention, but not checked; even with raw, the rendering time varies between 7 and 11 ms from run to run). Zero frames missed. The final boom and bucket angles were the same in all 10 rows.
- The CSV ([bench/ros2_camera_transport_lockstep.csv](bench/ros2_camera_transport_lockstep.csv)) is these 10 rows.

## 16. Joint-level commands and conversion from received signals

### 16.7 Latency and RTF of cad_backhoe, cad_dozer, cad_truck (3 runs per condition, rough guide)

`scripts/bench_ros2_bridge.py` (latency) and `scripts/bench_ros2_genesis_rtf.py` (RTF) accept `--model cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck`, `--motion`, `--joint-converter sample_skid_drive`, and sensors (`--cameras`, `--lidars`). The method is the same as for the wheel loader (latency: from publishing a command to the feedback that accepted that sequence, on the client's monotonic clock; RTF: realtime uses the feedback stamps, lockstep has no pace).

- Test signals (fixed, untuned signals; `scripts/bench_site_signals.py`): travel 0 (stays in place), the first work joint at 0.25 times its limit with the sign flipped every 100 commands, the second every 50 commands.
- Environment: `coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS, one executor, flat ground. Every run was done in its own new container, with the order shuffled within each rep. Raw data: `docs/bench/ros2_bridge_latency_site.csv`, `docs/bench/ros2_bridge_genesis_rtf_site.csv`.

**Latency** (realtime, 30 s, range of p50 / p99 over 3 runs, ms). Unaccepted commands were 0 in all conditions.

| Machine | 100 Hz commands p50 / p99 | 50 Hz commands p50 / p99 |
|---|---|---|
| cad_backhoe kinematic | 3.2–7.6 / 3.9–8.4 | 4.8–11.1 / 5.7–11.9 |
| cad_backhoe dynamic | 8.2–12.9 / 9.7–14.4 | 3.4–13.1 / 4.8–14.5 |
| cad_dozer kinematic | 4.1–12.4 / 5.2–13.6 | 2.7–4.9 / 3.9–5.9 |
| cad_dozer dynamic | 5.8–13.0 / 7.0–14.4 | 5.2–10.3 / 6.4–11.4 |
| cad_truck kinematic | 2.7–6.5 / 4.0–7.3 | 6.1–10.6 / 7.1–11.7 |
| cad_truck dynamic | 4.8–13.0 / 5.9–14.3 | 6.0–12.6 / 7.3–14.6 |

- All p99 values are 15 ms or less (end to end, including the wait for one 10 ms physics tick). Even under the same condition, p50 varies by a factor of 2 to 3 between runs, so 3 runs cannot show differences between machines or variants. This is estimated to depend on the phase between commands and ticks, but not checked.
- In one 100 Hz run of cad_truck kinematic, 199 of 3000 commands were replaced by a newer command in the same tick (newest first; overrun 0). The cause was not checked.

**RTF** (3000 ticks, values of 3 runs)

| Machine | Direct | lockstep (no pace) | Bridge overhead | realtime RTF / overrun |
|---|---|---|---|---|
| cad_backhoe kinematic | 21.6–22.6 | 14.0–14.8 | 34% | 1.000 / 0 |
| cad_backhoe dynamic | 4.21–4.46 | 3.91–3.97 | 9% | 1.000 / 0 |
| cad_dozer kinematic | 33.1–35.3 | 19.2–19.8 | 43% | 1.000 / 0 |
| cad_dozer dynamic | 5.53–5.64 | 4.88–4.98 | 12% | 1.000 / 0 |
| cad_truck kinematic | 32.4–33.9 | 19.0–20.5 | 41% | 1.000 / 0 |
| cad_truck dynamic | 6.20–6.31 | 5.23–5.29 | – (measurement in §16.7.1) | 1.000 / 0 |
| cad_backhoe kinematic + LiDAR | – | 10.7–10.9 (−20 to −21% vs. without LiDAR, §17.6) | – | 1.000 / 0 |
| cad_backhoe dynamic + LiDAR | – | 3.49–3.51 (−8 to −9%, §17.6) | – | 1.000 / 0–1 |
| cad_backhoe kinematic + ego camera (`--render-mode deferred`) | – | – | – | 1.000 / **153–171** (4.5–5.0% of ticks) |
| cad_backhoe dynamic + ego camera (`--render-mode deferred`) | – | – | – | 1.000 / **81–120** (2.4–3.5%) |

- The final joint positions of direct and lockstep matched in all conditions (same signals, same results).
- Kinematic machines have light ticks (about 0.3 to 0.5 ms on the direct path), so the fixed cost of the bridge is a large share, and the overhead is 34 to 43%. For dynamic cad_backhoe and cad_dozer it is 9 to 12%. Only cad_backhoe dynamic met the target of 10% or less. The absolute bridge cost (about 0.44 to 0.63 ms per step call) and the number of ticks per step call are in §16.7.2.
- realtime RTF 1 was kept in all conditions. Overrun without sensors was 0 (cad_truck dynamic is in §16.7.1). For the LiDAR rows, lockstep is from the measurement in §17.6 (scanning in the physics thread), and realtime is from this measurement.
- The cad_truck dynamic row is from the measurement in §16.7.1 (`--warmup-commands 20`).
- With a camera and `--render-mode deferred`, overruns are higher for kinematic (153 to 171) than for dynamic (81 to 120). Dynamic has heavier ticks, so this looks reversed. It is about the same level as the §17.6 measurement (132 to 239). The breakdown is in §16.7.2: all overruns (except 0 to 2 per run for dynamic) are on ticks that rendered the camera, and the step on those ticks takes about 10.7 ms (vis, rendering and readback take about 9.3 to 9.5 ms for kinematic and about 7.4 to 7.9 ms for dynamic). With `split`, the realtime default, overruns almost disappear (§16.7.3).
- Not measured: CycloneDDS, native Linux, latency with sensors, a cad_wl baseline under the same conditions. The kinematic cad_backhoe and cad_dozer with `--frontend cpp` and `--client-impl cpp` are in §13.7.

#### 16.7.1 First tick of cad_truck dynamic (payload link kernels)

**Measurement** (3 runs, each in a new container; `coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS, one executor, flat ground, `--warmup-commands 20`. Raw data: `docs/bench/ros2_bridge_genesis_rtf_truck_stall.csv`, `docs/bench/ros2_bridge_latency_truck_stall.csv`. The table uses the rows with `note` `stall-fix-*`)

| Item | Value |
|---|---|
| Direct: connect | 9.46–9.59 s |
| Direct: RTF (measured interval) | 6.20–6.31 |
| lockstep: max step (bridge lifetime, per tick) | 4.4–6.0 ms |
| lockstep: mean step | 1.66–1.69 ms |
| lockstep: RTF (no pace) | 5.23–5.29 |
| lockstep: connect | 8.8 s |
| realtime (50 Hz, RTF 1): max step | 4.8–8.8 ms |
| realtime: overrun / resync | 0 / 0 (all 3 runs) |
| realtime: connect | 8.8–9.3 s |
| Latency 100 Hz: p50 / p99 | 6.4–10.5 / 7.6–12.1 ms |
| Latency 100 Hz: replaced commands / overrun | 0 / 0 |
| Latency 50 Hz: p50 / p99 | 4.7–11.5 / 5.9–12.7 ms |
| Latency 50 Hz: replaced commands / overrun | 0 / 0 |
| Latency: max bridge step | 4.8–9.7 ms |
| Latency: connect | 9.4–9.8 s |

- The final bed angle was the same for direct and lockstep (−0.1019). Zero rejections.
- Not verified: the connect time and first tick with a cold kernel cache (new volume).

#### 16.7.2 Overrun breakdown and the fixed cost of the bridge

**Measurement conditions**: `coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS, one executor, WSL2, flat ground, 3000 ticks, `--warmup-commands 20`. Unlike §16.7, **the 3 runs of one condition were run one after another in one container** (each mode is a separate process). Other load may have used the host CPU (cad_truck dynamic below). Raw data: [bench/ros2_bridge_genesis_rtf_site_overrun.csv](bench/ros2_bridge_genesis_rtf_site_overrun.csv) (with camera), [bench/ros2_bridge_genesis_rtf_bridge_cost.csv](bench/ros2_bridge_genesis_rtf_bridge_cost.csv) (no sensors). `note` is `laneE-<condition>-rall-p<order>` (the 2 disturbed cad_truck dynamic rows end with `-disturbed`; B below).

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 3 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/rtf.csv --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --render-mode deferred \
  --modes direct,lockstep,realtime --ticks-per-command 2      # cad_wl: --model cad_wl --cameras ego
```

**A. Breakdown of realtime overruns with a camera** (50 Hz commands, ego 640×360 20 Hz. cad_backhoe uses deferred; cad_wl uses a render worker in a separate process (`auto`). Values are the range of 3 runs. Overruns and delays are counted over the bridge lifetime (about 3390 ticks))

| | cad_backhoe kinematic | cad_backhoe dynamic | cad_wl |
|---|---|---|---|
| RTF / overrun (% of ticks) | 1.000 / 199–254 (5.9–7.5%) | 1.000 / 210–325 (6.2–9.6%) | 1.000 / 0–1 |
| Overruns on rendering ticks / overruns where the tick itself exceeded 10 ms | 199–254 / 172–225 (all on rendering ticks) | 208–324 / 185–307 | 0–1 / 0 |
| Delay p99 / max | 1.4–2.2 / 4.2–5.2 ms | 2.1–2.4 / 4.9–5.8 ms | 0 / 0–1.3 ms |
| resync (delay of 5 periods or more) | 0 | 0 | 0 |
| Step on overrun ticks (mean) | 10.6–10.9 ms | 10.8–10.9 ms | (only once) |
| 　of which vis (redrawing pose and terrain) | 3.4–3.7 | 1.7–1.9 | – |
| 　of which rendering (render_draw) | 3.1–3.3 | 3.0–3.3 | – |
| 　of which readback | 2.6–2.7 | 2.5–2.7 | – |
| 　of which physics, terrain, machine (physics + terrain + machine) | 1.1–1.2 | 2.4–2.8 | – |
| 　of which step_other | 0.15–0.16 | 0.6–0.7 | – |
| bridge / wake on overrun ticks | 0.06–0.07 / 0.10–0.12 ms | 0.06 / 0.07–0.13 ms | – |
| Mean step over all ticks | 2.6–2.7 ms | 4.2–4.4 ms | 3.1–3.3 ms |
| Image acquisition to publish p50 | 60 ms | 60 ms | 30 ms |

- **All overrun ticks for kinematic, and almost all for dynamic (except 0 to 2 per run), are ticks that rendered the camera** (at 20 Hz, one in 5 ticks). The step on those ticks is about 10.7 ms, slightly over the 10 ms period. For kinematic, most of the time is the three camera parts (vis + rendering + readback, about 9.3 to 9.5 ms). For dynamic, the three camera parts are about 7.4 to 7.9 ms, and much of the rest is physics, terrain and machine (2.4 to 2.8 ms). The bridge (outside step) is 0.06 ms and wake is 0.1 ms, so the ROS side and GIL contention are not the main cause.
- The delays are small (p99 about 2 ms, max 6 ms or less, resync 0). They are recovered on the next non-rendering ticks (1 to 4 ms), so RTF 1 is kept.
- **The same processing is slower in realtime than in lockstep and direct** (ratio to direct of the per-tick backend timers). For kinematic, about 1.6 to 3.6 times (vis 1.6 to 1.7, terrain 1.7 to 1.8, machine 1.9 to 2.0, readback 3.3 to 3.6 times); for dynamic, readback is 1.4 to 1.5 times, and vis, terrain and physics are 1.0 to 1.3 times. Readback per rendering tick (5 times the per-tick value) for kinematic: direct 0.64 to 0.66 ms, lockstep 0.77 to 0.78 ms → realtime 2.1 to 2.3 ms (dynamic: 1.4 to 1.5, 1.5 to 1.6 → 2.2 ms); vis: direct 1.9 → realtime 3.1 to 3.3 ms. Kinematic machine (one tick): direct 0.18, lockstep 0.21 → realtime 0.35 ms. The cad_wl worker rendering is also direct 6 ms, lockstep 9.5 to 9.9 ms → realtime 19 ms (`render_ms_mean`). **The ranges compared differ**: the realtime and lockstep `be_*` values (the bridge's `backend_*_ms_per_tick`) are the bridge lifetime (including the timer time of warm-up after connect, resets, and `flush_render` on stop) divided by the number of ticks in it, while direct covers only the timed interval. The kinematic difference (1.6 times or more) is considered hard to explain with this difference, but this was not checked separately. realtime sleeps for much of each period, so the CPU and GPU clocks and caches are estimated to drop (not checked; CPU frequency on WSL2 was not observed). realtime overruns cannot be predicted from rendering times measured in lockstep.
- One tick sits at the 10 ms boundary, so small differences (such as other load on the same host) change the number of overruns a lot.
- For cad_wl, rendering is in a separate process, so rendering in the physics thread is 0.1 ms (only sending and receiving). Overruns are 0 to 1.

**How rendering is split**

- The realtime default for cad_backhoe, cad_dozer and cad_truck is render_mode `split` (vis, rendering and readback on separate ticks; §16.7.3).
- These machines have no render worker process like cad_wl. With cad_wl there are 0 overruns (acquisition to publish is 30 ms, shorter than the 60 ms of cad_backhoe with deferred). A worker would need a mechanism to pass the site terrain and machine pose to it (shared memory, mesh updates).
- The slowdown in realtime (above) remains with `split`.

**B. Fixed cost of the bridge (lockstep − direct, per command step, ms) and ticks per step call** (no sensors, range of 3 runs)

| Machine | Ticks / command | Direct step (mean / p99) | lockstep step (mean / p99) | Bridge cost (difference of mean / p99) | Direct RTF → lockstep RTF (overhead) |
|---|---|---|---|---|---|
| cad_backhoe kinematic | 1 | 0.47–0.49 / 0.62–0.67 | 0.92–1.01 / 1.18–1.33 | **0.45–0.52** / 0.55–0.68 | 20.4–21.1 → 9.95–10.8 (48–51%) |
| cad_backhoe kinematic | 2 (default) | 0.91–0.98 / 1.13–1.23 | 1.44–1.49 / 1.81–1.89 | **0.48–0.53** / 0.65–0.73 | 20.4–21.9 → 13.4–13.9 (33–37%) |
| cad_backhoe kinematic | 5 | 2.24–2.36 / 2.77–3.17 | 2.82–2.87 / 3.54–3.68 | **0.50–0.63** / 0.37–0.91 | 21.1–22.3 → 17.4–17.7 (18–22%) |
| cad_backhoe dynamic | 2 | 4.74–4.78 / 5.68–6.05 | 5.23–5.26 / 6.73–6.79 | **0.45–0.50** / 0.68–1.11 | 4.18–4.22 → 3.80–3.83 (9%) |
| cad_dozer kinematic | 2 | 0.61–0.64 / 0.84–0.95 | 1.07–1.19 / 1.31–1.54 | **0.44–0.55** / 0.44–0.67 | 31.0–32.9 → 16.8–18.6 (40–46%) |
| cad_dozer dynamic | 2 | 3.68–3.75 / 4.36–4.73 | 4.21–4.26 / 5.43–5.56 | **0.46–0.58** / 0.83–1.17 | 5.33–5.44 → 4.70–4.75 (11–14%) |
| cad_truck kinematic | 2 | 0.61–0.63 / 0.79–0.83 | 1.08–1.14 / 1.41–1.48 | **0.45–0.53** / 0.58–0.69 | 31.9–32.9 → 17.5–18.5 (42–47%) |
| cad_truck dynamic | 2 | 3.27 (3rd run) / 3.87 | 3.76 / 4.56 | **0.49** (3rd run only) / 0.69 | 6.12 → 5.32 (13%, 3rd run) |

- **The bridge cost is about 0.44 to 0.63 ms per step call, regardless of the machine, kinematic or dynamic, or the number of ticks per call** (difference of means, all runs except the disturbed cad_truck dynamic). The kinematic overhead (33 to 51%) is large because one direct tick is light, about 0.3 to 0.5 ms, so the same 0.5 ms is a large share. For dynamic (one tick about 1.6 to 2.4 ms) it is 9 to 14%. This agrees with the shares in §16.7 (kinematic 34 to 43%, dynamic cad_backhoe and cad_dozer 9 to 12%).
- With a camera in lockstep, the cost increases: cad_backhoe kinematic 0.90 to 0.95 ms, dynamic 1.0 to 2.8 ms, cad_wl 0.85 to 1.04 ms (including image conversion and publish; CSV of A).
- For cad_truck dynamic, in the second direct run all parts (all timer items) were about 1.6 to 1.8 times slower, and connect was also long at 14 s. The first lockstep run was also about 1.2 times slower in all parts (RTF 4.42; the other 2 runs 5.19 to 5.32). Estimated to be other load (not checked). These 2 rows have `-disturbed` at the end of `note` in the CSV and are **excluded from the table and ranges**. The second lockstep run is not disturbed, but its bridge cost column (−2.0 ms) subtracts the disturbed second direct run, so it is not used (the cost of the first lockstep run, +1.3 ms, is likewise not used). The cad_truck dynamic row in the table is only the undisturbed third run for both.

- Not measured: changing the ticks with sensors, changing the ticks with dynamic machines.
- With the C++ frontend (`--frontend cpp`, §13.7), for kinematic cad_backhoe and cad_dozer (2 ticks / command), the bridge cost is 0.46 to 0.64 ms with the C++ frontend + Python client (almost the same as rclpy, 0.46 to 0.59 ms) and 0.27 to 0.34 ms with the C++ frontend + C++ client. The overhead is cad_backhoe 33 to 35% and cad_dozer 40 to 47% with the C++ frontend + Python client, and 22 to 33% (cad_backhoe 22 to 24%, cad_dozer 31 to 33%) with the C++ frontend + C++ client; none reaches 10% or less.

#### 16.7.3 Splitting rendering across ticks: render_mode `split` (realtime default)

**Image match** (no Docker, Genesis 1.5.0, WSL GPU): cad_backhoe, ego 640×360, 500 ticks (travel and swing / boom reversed every 100 ticks, grain pool at the material default); the sha256 of all frames of deferred and split were compared.

| Condition | Frames (stamps) | Match | Aggregate sha256 (first 16 digits, same for both modes) |
|---|---|---|---|
| Kinematic | 101 | 101 / 101 (101 distinct images) | `0eaf924586841892` |
| Kinematic + depth | 202 (101 color + 101 depth) | 202 / 202 | `6f2a24ccdd074282` |
| Dynamic | 101 | 101 / 101 | `d922f531d5fbf4b3` |
| Dynamic + depth | 202 | 202 / 202 | `bb7c2ac8884e2347` |

- The final joint positions also matched (rendering does not change physics).
- Freeze check (`tests/test_site_split_render.py`): even if the machine pose is changed and `scene.step()` is called after vis, the rendered image matches deferred at the same tick. Without the freeze, the image differs (the test can detect stale rendering).

**Measurement**: `coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS, WSL2, flat ground, 3000 ticks, `--warmup-commands 20`, `--ticks-per-command 2`, ego 640×360 20 Hz, cad_backhoe. 3 runs per condition. **Each run in a new container, alternating deferred and split within the 3 runs** (without depth and with depth have different headers, so they were separate sessions; both ran continuously with no other measurement at the same time). Raw data: [bench/ros2_bridge_genesis_rtf_site_split.csv](bench/ros2_bridge_genesis_rtf_site_split.csv) (without depth), [bench/ros2_bridge_genesis_rtf_site_split_depth.csv](bench/ros2_bridge_genesis_rtf_site_split_depth.csv) (`--depth-cameras ego`). The table uses the rows with `note` `laneA2b-<motion>-<async|split>-depth<no|yes>-r<run>`. `async` in `note` marks the deferred rows (the same as `--render-mode deferred`). `laneA2-…` are rows of another session (`splitk2` is a trial with readback at k+2; k is the camera tick, see the tick table in ros2_sensors.md §16.7.3).

```
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm -T \
  -v <scratch>:/scr mio \
  python3 scripts/bench_ros2_genesis_rtf.py --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp \
  --sensor-columns --append --out /scr/<csv> --warmup-commands 20 --note <note> \
  --model cad_backhoe --motion kinematic|dynamic --cameras ego --camera-res 640x360 \
  [--depth-cameras ego] --render-mode deferred|split --modes lockstep,realtime --ticks-per-command 2
```

**A. realtime** (range of 3 runs; overruns and delays over the bridge lifetime, about 3390 ticks)

| Condition | overrun (% of ticks) deferred → split | Delay p99 / max [ms] deferred → split | Acquisition to publish p50 [ms] deferred → split |
|---|---|---|---|
| Kinematic | 185–280 (5.5–8.3%) → **0–1** (0–0.03%) | 1.6–1.9 / 4.5–11.0 → 0 / 0–1.7 | 60 → 44 |
| Dynamic | 165–194 (4.9–5.7%) → **0–1** | 1.6–1.8 / 3.8–5.7 → 0 / 0–0.2 | 60 → 45 |
| Kinematic + depth | 650–655 (19.2–19.3%) → **10–19** (0.3–0.6%) | 4.7–5.2 / 8.4–9.7 → 0 / 1.2–4.2 | 63 → 47 |
| Dynamic + depth | 686–696 (20.2–20.5%) → **40–52** (1.2–1.5%) | 4.8–5.6 / 9.1–12.6 → 0.1–0.4 / 3.4–6.7 | 64 → 48 |

- In all conditions: RTF 1.000, resync 0, image overwrites and queue overflows 0, missing depth 0. The number published is set by the number of ticks in the bridge lifetime (almost all 678; only the second split run of kinematic + depth had 684 with 3423 ticks).
- The remaining overruns with depth are almost all on readback ticks (readback is 6.2 to 9.7 ms in the breakdown of overrun ticks). The depth blit and `glReadPixels` do not fit in one tick. The split values with depth in this table were measured without moving the depth readback one tick earlier; values with it are in §16.7.4.

**B. lockstep (no pace) RTF** (range of 3 runs)

| Condition | deferred | split | Difference (between medians) |
|---|---|---|---|
| Kinematic | 4.35–5.10 | 4.88–5.00 | Ranges overlap |
| Dynamic | 2.54–2.55 | 2.41–2.46 | About −4% |
| Kinematic + depth | 4.00–4.23 | 3.61–3.75 | About −12% |
| Dynamic + depth | 2.16–2.23 | 2.12–2.13 | About −3% |

- split lockstep is a little slower (about −12% for kinematic with depth, between medians). The sum of the camera timers (vis + render_draw + readback per tick) is: kinematic, deferred 1.04 to 1.10 → split 1.07 to 1.10 ms; dynamic, 1.13 to 1.14 → 1.20 to 1.25 ms; kinematic + depth, 1.38 to 1.45 → 1.65 to 1.72 ms; dynamic + depth, 1.56 to 1.60 → 1.68 ms. lockstep ticks are short, 1 to 2 ms, so even at k+4 only a few ms have passed since rendering, and the readback is estimated to wait (not checked). Taking the GL context twice (rendering and readback) instead of once per camera period is another candidate for the difference (not measured separately).
- That images are not lost in lockstep and that stamps and sequences are the same was checked with `tests/test_ros2_site_sensors_genesis.py` (2 split tests and 1 test of lockstep reset with a 1-tick period).

#### 16.7.4 Moving the depth readback one tick earlier

**Where the time goes** (host, Genesis 1.5.0, WSL GPU, cad_backhoe kinematic, ego 640×360 20 Hz, 1000 ticks, one run each; raw data not kept)

| Condition | Wait for the GPU (`glFinish`) [ms/frame] | Transfer (`glReadPixels`) [ms/frame] |
|---|---|---|
| Without depth, no pacing (equivalent to lockstep) | 0.2–0.5 | 0.7–1.0 |
| Without depth, 10 ms pacing (sleep / busy-wait) | 0.3 | 1.8–2.3 |
| With depth, no pacing | 0.2–0.7 | 2.1–3.1 |
| With depth, 10 ms pacing | 0.3 | 5.1–6.3 |

- The wait time is small; most of the time is the transfer. The transfer got 2 to 3 times longer with pacing. It also got longer with busy-wait, so CPU idle is not the cause (estimated to be the GPU clock or the WSL path; not checked).
- With the same pacing on the host, when depth is split off to k + 3, the time per frame is 3.7 to 4.2 ms for the depth half (blit and depth readback) and 1.7 to 1.9 ms for the color readback (with pacing).

**Measurement** (bridge): `coaria:ros2-mio`, WSL GPU, Fast DDS, flat ground, 3000 ticks, `--warmup-commands 20`, `--ticks-per-command 2`, cad_backhoe, ego 640×360 20 Hz + `--depth-cameras ego`, `--render-mode split`, `--modes lockstep,realtime`. 3 runs per condition, each in a new container. Raw data: [bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv](bench/ros2_bridge_genesis_rtf_site_split_prefetch.csv) (the table uses the rows with `note` `dpre-<motion>-branch-r<run>`).

| Condition | realtime overrun | Acquisition to publish p50 [ms] | lockstep RTF |
|---|---|---|---|
| Kinematic + depth | 1–8 (0.03–0.24%) | 43 | 3.28–3.55 |
| Dynamic + depth | 40–97 (1.2–2.9%) | 45–46 | 1.83–2.01 |

- Missing depth 0, image overwrites and queue overflows 0. The second dynamic run had a single 131 ms delay, resync 2, and 673 published (unknown whether due to other load; the other runs had 678).
- The remaining overruns for dynamic occur on readback ticks (mean breakdown of overrun ticks: readback 3.7 to 5.8 ms, terrain 2.5 to 2.9 ms, physics 1.3 ms). The depth tick (k + 3) and the color tick (k + 4) both go into the same "readback" timer, so this CSV cannot tell them apart. On the host the depth half was longer (above), so the depth tick is estimated to be more likely (not checked).

**Why split is a little slower in lockstep** (remainder of §16.7.3 B)

- It was not the wait time. On the host, moving the readback to 3, 4 or 5 ticks after rendering did not change the total (wall-clock time per tick) in a consistent direction (without depth 1.81 to 1.95 ms, with depth 2.19 to 2.47 ms; range combining one run each of 3 sessions).
- The difference is in the number of GL context switches per frame. deferred has 1, split has 2 (rendering and readback). Releasing the context takes about 0.7 ms on WSL2 (`gl_context`). In an experiment without releasing it, split rendering became about 0.3 ms shorter per frame, and the lockstep difference went from about +5 to 12% per tick to about +5% (without depth 1.66 → 1.75 ms, with depth 2.00 → 2.10 ms). The cause of the remaining difference (about 0.1 ms per tick, about 0.5 ms per frame) is not known.
- The approach of not releasing the context is not adopted. More than one thread uses GL (connect in main, realtime in the physics thread, lockstep in the executor thread), so other threads could no longer take the context. The lockstep default stays deferred.
- With depth, split switches once more on the tick that reads depth (3 times per frame). In realtime, that tick has margin.
- Not measured: 2 or more cameras, cad_dozer and cad_truck, measurement without depth (the path without depth is the same as in §16.7.3), native Linux.

## 17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck

### 17.6 Measurement (3 runs each, rough guide)

`coaria:ros2-mio` with the WSL GPU overlay, physics on CPU, Fast DDS. realtime is 30 s with 50 Hz commands.

| Condition | RTF | overrun (30 s) | Notes |
|---|---|---|---|
| cad_backhoe realtime, none / LiDAR | 1.000 | 0–1 | Both kinematic and dynamic |
| cad_backhoe realtime, ego camera (`--render-mode deferred`) | 1.000 | **132–239** | 4 to 8% of ticks. Images 19.9 Hz, acquisition to publish p50 about 60 ms |

- One scan (host CPU): cad_backhoe generic16 1.6 ms, generic32 6.1 ms.
- lockstep scans are done in the physics thread (ros2_sensors.md §17.3). Ratio to no LiDAR (3 runs, 50 Hz commands, flat ground, generic16): cad_backhoe kinematic **10.7 to 10.9** (none 13.4 to 13.8; −20 to −21%), cad_backhoe dynamic **3.49 to 3.51** (none 3.81 to 3.86; −8 to −9%). One scan takes 1.5 to 2.0 ms in the physics thread. 304 point clouds in every run, 0 dropped, tail 0. Raw data [bench/ros2_bridge_genesis_rtf_lidar_inline.csv](bench/ros2_bridge_genesis_rtf_lidar_inline.csv) (the values are from the rows with `note` starting with `branch-`).
- **Objects (`--lidar-objects all`)**: the RTF with the meshes is in [lidar_viz.md](lidar_viz.md) §5.3, on the direct path without ROS (all 1 or more). It has not been measured through the bridge.
- Not measured: the RTF of `--lidar-objects all` through the bridge, the RTF of cad_wl with LiDAR, 100 Hz commands, camera and LiDAR together, CycloneDDS, native Linux. Latency and lockstep of cad_backhoe, cad_dozer and cad_truck are in §16.7.

## 18. Depth images

### 18.5 Measurement (3 runs each, same session, rough guide)

`coaria:ros2-mio` with the WSL GPU overlay (Mesa D3D12), physics on CPU, Fast DDS. ego camera 640×360, 20 Hz, `fast`, `--scenario flat`, 50 Hz commands (`--ticks-per-command 2`), 3000 ticks (realtime 30 s). Per rep, "without depth → with depth" was run for each machine (no other work at the same time). The client also subscribes to the depth topics and counts them. Raw data [bench/ros2_bridge_genesis_rtf_depth.csv](bench/ros2_bridge_genesis_rtf_depth.csv) (18 rows, `note` = `S4-<machine>-<depth|nodepth>-r<run>`).

Command (one run):

```bash
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-mio.wsl.yaml run --rm \
  -v <scratch>:/scr mio python3 scripts/bench_ros2_genesis_rtf.py \
  --reps 1 --ticks 3000 --rmw rmw_fastrtps_cpp --modes direct,lockstep,realtime --cameras ego \
  --camera-res 640x360 --sensor-columns --append --scenario flat [--depth-cameras ego] \
  [--model cad_backhoe --motion kinematic --joint-converter sample_skid_drive --render-mode deferred] \
  --out /scr/<machine>_<depth|nodepth>.csv --note S4-...
```

| Machine (rendering) | Metric | Without depth (3 runs) | With depth (3 runs) | Difference (mean) |
|---|---|---|---|---|
| cad_backhoe kinematic (deferred, rendered in the physics thread) | direct RTF | 5.95 / 6.57 / 6.60 | 5.30 / 4.29 / 5.41 | −21% |
| | lockstep RTF | 4.94 / 4.98 / 5.05 | 3.98 / 3.28 / 4.06 | **−24%** (−19% excluding r2) |
| | realtime overrun (about 3390 ticks) | 196 / 145 / 213 (4.3–6.3%) | 660 / 636 / 642 (**18.8–19.5%**) | |
| | realtime mean step per tick | 2.51–2.60 ms | 3.30–3.38 ms | +0.77 ms (about 3.9 ms per frame) |
| | Acquisition to publish p50 (realtime) | 59.3–59.8 ms | 63.4–63.6 ms | +4 ms |

- Conversion of depth to 32FC1 takes 0.12 to 0.16 ms per frame and `publish()` 0.19 to 0.26 ms (executor thread; `depth_convert_ms_mean` / `depth_publish_ms_mean` in the CSV, the 6 lockstep and realtime rows of cad_backhoe). Color in the same CSV (`camera_convert_ms_mean` / `camera_publish_ms_mean`) is 0.084 to 0.095 / 0.184 to 0.201 ms in the 6 rows without depth and 0.080 to 0.098 / 0.194 to 0.239 ms in the 6 rows with depth (depth does not change the color part). In lockstep, no depth frame was missing (`depth_missing` 0). realtime reception is best effort (about the same loss as the color images).
- **cad_backhoe**: these machines have no worker, and the deferred readback (`collect`) is also in the physics thread, so the depth blit, `glReadPixels` (D3D12 on WSL) and linearization land directly on the physics thread. realtime overruns are already 4.3 to 6.3% without depth in the 3 runs of this CSV (145 to 213 / about 3390 ticks; 4 to 8% in a separate run in §17.6), and become 18.8 to 19.5% with depth. **Using depth in realtime on these machines is not recommended with `--render-mode deferred`** (with `split`, the realtime default, overruns with depth are 0.03 to 0.24% for kinematic and 1.2 to 2.9% for dynamic, §16.7.4) (lockstep loses nothing).
- Without Docker (same GPU, one run, 200 frames), cad_backhoe kinematic ego 640×360: deferred `collect` 0.71 → 2.08 ms (+1.37 ms; of which `depth_from_render` 0.13 ms; `depth_convert_ms_mean` in `bridge_status` is the conversion to `Image` on the bridge side, which is different), wall time between frames 7.50 → 9.05 ms. sync `render` 3.36 → 4.60 ms. Smaller than in the container (+3.9 ms above). The rest of the breakdown (depth blit, `glReadPixels`, numba linearization) was not separated.

## 19. Standard-message teleop sample

### 19.5 Watching the simulation in the Genesis viewer (`--viewer`)

Checked (WSL2, image `coaria:ros2-genesis`, CPU physics, Fast DDS; single runs): the window `Genesis 1.5.0` opened on the WSLg display without GL errors (GLX through Mesa: llvmpipe, or D3D12 with `--wsl-gpu`), showed the machine, the piles and the terrain, and the machine moved with `ros2 topic pub` on `cmd_vel` and `joint_cmd` (`joint_states` followed). RTF from `bridge_status` (`window_rtf`, 2 s windows, 8 windows per run, while driving):

| Machine (motion model) | Viewer | `window_rtf` | Step mean per window | Overruns / ticks |
|---|---|---|---|---|
| cad_backhoe (kinematic) | none | 1.000 (all) | 0.7–1.0 ms | 0 / 4200 |
| cad_backhoe (kinematic) | llvmpipe | 0.81–1.00 (mean 0.95) | 6.7–11.9 ms | 9280 / 11779 |
| cad_backhoe (kinematic) | `--wsl-gpu` | 1.00–1.005 | 4.4–6.1 ms | 381 / 4000 |
| cad_wl (dynamic) | none | 1.000 (all) | 2.5–3.7 ms | 2 / 3783 |
| cad_wl (dynamic) | `--wsl-gpu` | 1.000, one window 0.06 | 5.0–7.3 ms | 429 / 3749 |

- Without the viewer the kinematic cad_backhoe builds no Genesis scene at all; with it the scene is built and synced every tick, hence the larger step.
- cad_wl with the viewer: the first command took one step of 2.5 s (the window with RTF 0.06); without the viewer that first step was 183 ms. cad_wl with llvmpipe was not measured.
- llvmpipe uses many CPU threads, which compete with the physics: in this measurement the RTF stayed below 1 in most windows. On WSL2 use `--wsl-gpu`.

## 20. Several machines on one bridge (scene bridge)

### 20.6 RTF

`free_scene.toml` (four machines), `SceneSample` commands to all of them at 20 Hz, no grains, 10 s, mean of three runs (2026-12-27, image `coaria:ros2-genesis`, CPU; the RTF is that of the client loop):

| Motion model | Without ROS | lockstep | Difference |
|---|---|---|---|
| dynamic | 1.66 | 1.61 | -3% |
| kinematic | 6.4 | 6.4 | within the scatter of the runs (5.8 to 7.2) |

The joint values at the end were the same with and without ROS. In realtime the RTF was 1.00 in both motion models (dynamic: three runs, 5 to 7 overruns in about 1090 ticks, longest tick about 0.2 s; kinematic: one run without overruns).

With sensors (same scene and date, dynamic, 6 s, mean of three runs, image without rendering on the GPU, so no cameras; nobody subscribed to the sensor topics). "Sensors" is one LiDAR `roof` (10 Hz, `lidar_objects` `off`) and the suite `<model>_basic`:

| Machines with sensors | Without ROS | lockstep | realtime |
|---|---|---|---|
| None | 1.86 | 1.72 | 1.00 |
| 1 of 4 (`loader_1`) | 1.65 | 1.61 | 1.00 |
| 4 of 4 | 1.40 | 1.25 | 0.96 |

- With one machine with sensors, realtime was late in 15 to 20 of about 680 ticks (without sensors in 4 to 10).
- With sensors on all four machines, realtime falls just short of real time and almost every tick is late: the bridge then publishes about 2000 messages per second beside the physics.
- `lidar_hz` 5 and fewer LiDARs reduce the load.
