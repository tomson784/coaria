# Cameras, depth and LiDAR of the ROS 2 bridge

English | [日本語](ros2_sensors.ja.md)

How to get camera images, depth images and LiDAR point clouds from the ROS 2 bridge (SIM).
Starting the bridge is in [ros2.md](ros2.md); the measurement records are in [ros2_measurements.md](ros2_measurements.md); what the tests cover is in [ros2_internals.md](ros2_internals.md).

- **These four documents share one set of section numbers.** A number that is missing here is in one of the others.
- Find a section by what you need:

| What you need | Section |
|---|---|
| Publish camera images, options, topics | §15.1, §15.2 |
| Compress images, choose a transport | §15.8, §15.8.5 |
| Rendering modes (`split` and `deferred`) | §16.7.3 |
| Publish LiDAR point clouds | §17.1, §17.2 |
| Publish depth images | §18.1, §18.2 |
| Differences between realtime and lockstep (lost images and scans, limit per step, delay) | §15.3, §17.3 |

## Contents

<!-- toc:start -->
- [15. Cameras](#15-cameras)
  - [15.1 How to run](#151-how-to-run)
  - [15.2 Topics](#152-topics)
  - [15.3 From the physics thread to publishing](#153-from-the-physics-thread-to-publishing)
  - [15.6 Measurement conditions (cad_wl, 3 runs each, rigid grain pool as default)](#156-measurement-conditions-cad_wl-3-runs-each-rigid-grain-pool-as-default)
  - [15.7 Measurement results (cad_wl, 3 runs each)](#157-measurement-results-cad_wl-3-runs-each)
  - [15.8 Image compression (opt-in)](#158-image-compression-opt-in)
- [16. Rendering modes of cad_backhoe, cad_dozer, cad_truck](#16-rendering-modes-of-cad_backhoe-cad_dozer-cad_truck)
  - [16.7.3 Splitting rendering across ticks: render_mode `split` (realtime default)](#1673-splitting-rendering-across-ticks-render_mode-split-realtime-default)
  - [16.7.4 Moving the depth readback one tick earlier](#1674-moving-the-depth-readback-one-tick-earlier)
- [17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck](#17-lidar-and-the-sensors-of-cad_backhoe-cad_dozer-cad_truck)
  - [17.1 How to run](#171-how-to-run)
  - [17.2 Topics](#172-topics)
  - [17.3 When and where to fire](#173-when-and-where-to-fire)
  - [17.4 Cameras and reset of cad_backhoe, cad_dozer, cad_truck](#174-cameras-and-reset-of-cad_backhoe-cad_dozer-cad_truck)
  - [17.6 Measurement (3 runs each, rough guide)](#176-measurement-3-runs-each-rough-guide)
- [18. Depth images](#18-depth-images)
  - [18.1 How to run](#181-how-to-run)
  - [18.2 Topics and values](#182-topics-and-values)
  - [18.3 Handoff](#183-handoff)
  - [18.5 Measurement (3 runs each, same session, rough guide)](#185-measurement-3-runs-each-same-session-rough-guide)
  - [18.6 Not verified](#186-not-verified)
<!-- toc:end -->

## 15. Cameras

Cameras are opt-in; without them there are no camera topics or processing (only the reset service is always present in images that have `Reset`).

### 15.1 How to run

```bash
scripts/ros2_docker.sh build-genesis                   # once: the base image coaria:ros2-genesis
scripts/ros2_machine_io.sh build                       # coaria:ros2-mio (overlay with Reset and SensorFrameInfo)
scripts/ros2_machine_io.sh --wsl-gpu shell             # WSL2: render on the GPU (Mesa D3D12)
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical
```

| Option | Default | Meaning |
|---|---|---|
| `--cameras` | none | Comma-separated. For Genesis, preset names (`ego`, `side` and so on); for Mock, synthetic images (tick and epoch written into the pixels) |
| `--camera-res` | `640x360` | widthxheight |
| `--camera-hz` | 20 | A value that divides the physics rate (100 Hz) |
| `--render-mode` | `auto` | `auto` (`async` is a deprecated alias, with a warning): picks per machine. The wheel loader renders in a render worker (separate process); cad_backhoe, cad_dozer and cad_truck use **`split` in realtime and `deferred` in lockstep** (same images and stamps). `sync`: render inside `step` (lockstep only; rejected in realtime). `deferred` / `split`: these machines only; fixes that mode (§16.7.3). `deferred` is deferred readback (the rendered image is read back at the next camera tick), not deferred shading |
| `--renderer` | `rasterizer` | Genesis rendering method: `rasterizer` or `raytracer` (offline; look `camera` only). With cameras only `rasterizer` |
| `--render-quality` | `fast` | Genesis look: `fast`, `balanced` or `camera`. For cameras, `fast` or `balanced`. `camera` (with either renderer) applies lens distortion and chromatic aberration that CameraInfo (pinhole without distortion) cannot represent, so it is rejected (exit code 2). The old values `photo` / `raytrace` are deprecated aliases of `camera` / `--renderer raytracer --render-quality camera` and are rejected the same way |
| `--publish-tf-static` | none | Publish the mount of cameras fixed to the machine (`ego`) to `/tf_static` (with a profile, combined into one message with the sensor mounts) |

- Small sensors such as the IMU use `--machine-io-profile cad_wl_canonical` (ros2.md §14).
- `--frontend cpp` and `--cameras` cannot be used together (exit code 2).
- Runs only in `coaria:ros2-mio` (needs `coaria_io_msgs`). On WSL2, without `--wsl-gpu` (`docker/compose.ros2-mio.wsl.yaml`), rendering inside the container uses llvmpipe (CPU).

### 15.2 Topics

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/image_raw` | `sensor_msgs/Image` (rgb8, step = 3 × width) | realtime: best effort, keep last 1, volatile. lockstep: reliable, keep last 40 (at 20 Hz, twice a 100-tick step) |
| `/<m>/sensors/camera/<cam>/image_raw/compressed`, `.../image_raw/zstd`, `.../image_raw/ffmpeg` | `CompressedImage` / `FFMPEGPacket` (only with `--camera-transport`; one topic instead of `image_raw`; §15.8) | Same as above |
| `/<m>/sensors/camera/<cam>/camera_info` | `sensor_msgs/CameraInfo` (pinhole K, `plumb_bob` with 0, R = identity, P = [K \| 0]) | Same as above |
| `/<m>/sensors/camera/<cam>/frame_info` | `coaria_io_msgs/SensorFrameInfo` (sensor, epoch, sequence, stamp_ns) | Same as above |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | In lockstep without a profile. With a profile, `machine_io/sensor_sync` also contains the camera frame count |
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2` (x y z intensity, float32) | With `--lidars` (§17) |

- The three camera topics share the same header: stamp = **acquisition time** (the simulated time of the rendered state, not the publish time), frame_id = `camera_<cam>_optical` (REP-103 optical frame).
- `frame_info.sequence` counts from 0 in each epoch, in the order the bridge received the frames. Frames overwritten in realtime and frames lost in transport leave gaps in the numbers. No gaps for: camera ticks skipped because the renderer was busy (no frame is made; `render_skipped`), and frames that overflowed the backend's bounded handoff (before numbering; `camera_drain_dropped`, ERROR in lockstep).
- K is `coaria.rendering.ego_camera.pinhole_K` (for ego, `vfov_deg` of the mount; 55° for the other presets). It is published only for images without distortion (fail closed, `coaria.rendering.quality.pinhole_refusal`): `render_randomize` and camera models that move pixels (k1, k2 and lateral chromatic aberration of `--render-quality camera`) are rejected. The latter is a mapping in the opposite direction to plumb_bob and also includes magnification and per-color shift, so there are no exact plumb_bob coefficients. `balanced` only has vignetting, blur, noise and exposure, and pixels do not move, so it passes.
- Ground truth is not published. The camera's pose in the world is not published either.
- `--publish-tf-static`: publishes the `ego` mount as `rear_body` → `camera_ego_optical` (a static extrinsic parameter that can also be obtained on a real machine by calibration; for cad_wl, x 1.78 m, z about 3.4 m (from the ground below the rear axle; 2.60 m above the rear axle center), 12° downward). `/tf_static` is transient local with depth 1, so it is combined into one message with the mounts of the whole sensor suite (if split into two messages, late subscribers get only the last one). It is not published for presets fixed to the world or following the machine, such as `side` and `chase` (their pose would be ground truth). Their frame_id cannot be resolved. The simulator does not publish the pose of `rear_body` in the map (localization publishes it).

### 15.3 From the physics thread to publishing

- The backend's `drain_frames()` hands over all accepted frames in acquisition order (`observe()` gives only the latest one, and a step longer than 5 ticks loses the frames in between). The physics thread only moves references to those frames into `CameraOut`. Conversion and publishing happen in the executor thread.
- realtime: a newest-first slot per camera. Rendering is asynchronous with `render_wait=False` (if busy, that camera tick is skipped).
- lockstep: a bounded FIFO. After the step response, the images returned during that step are published, then the sync marker. Asynchronous rendering uses `render_wait=True` and waits for the previous image at the camera tick. Images arrive one render late, so the image for the time at the end of a step is published by the next camera tick. A lockstep step with cameras is limited to 100 ticks.
- At the end of an episode there is no next camera tick, so on lockstep reset and stop, the image being rendered is waited for with the backend's `flush_render()`, published with its epoch, and a sync marker with the same time is published again (counted in `camera_tail_published`). In-progress images discarded on a realtime reset are counted in `camera_reset_dropped`.
- The image at connect time (t = 0) is published together with the first step (the first tick in realtime) (at start, there are no subscribers yet).
- Copies (not zero-copy): renderer output → shared memory (worker) → new array (physics process, `poll()`) → `Image.data` (executor, once) → rclpy serialization. With synchronous rendering, the frame handed over is copied once (as far as checked, the renderer does not reuse its output: output `aliases ... False` of `tests/test_genesis_camera_drain.py`).

### 15.6 Measurement conditions (cad_wl, 3 runs each, rigid grain pool as default)

- Compared: with a camera, IMU and so on (S3), without sensors (S0), and without sensors on the height field only (R0).
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.6.

### 15.7 Measurement results (cad_wl, 3 runs each)

- realtime kept RTF 1.000 with sensors too (all 6 runs), with 0 to 2 overruns.
- lockstep overhead (100 Hz / 50 Hz commands): 27.6% / 23.1% with sensors, 19.7% / 10.9% without. The target of 10% or less is not met.
- Images in realtime are best effort, so a few can be lost. None were lost in lockstep. Acquisition to publish takes about 31 ms in realtime.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.7.

### 15.8 Image compression (opt-in)

The default is `raw` (`sensor_msgs/Image` rgb8). With compression, the image is published on **only one** topic with the standard image_transport topic name (`image_raw` is not published).

**Not verified**: spread (mostly 1 to 2 runs). The cause of the high realtime overrun with JPEG (physics thread wake-up delay). Whether the lockstep RTF drop can be reduced by also using a dedicated thread in lockstep (the order of the `sync` marker must be kept). Not compressing when there are no subscribers. The cause of stamps and pixels not matching with `h264_cuvid` when frames arrive in lockstep batches. Display in rqt_image_view and RViz. CycloneDDS, native Linux, real-machine links. Depth compression. The C++ frontend.

#### 15.8.1 How to run

```bash
# Image coaria:ros2-camcomp (= coaria:ros2-mio + image_transport plugins and FFMPEGPacket, apt versions pinned)
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml build mio
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml \
    -f docker/compose.ros2-mio.wsl.yaml run --rm mio bash      # WSL: GPU rendering and NVENC
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario pile \
    --cameras ego --camera-res 1280x720 --camera-transport jpeg --camera-quality 75
```

| Option | Default | Meaning |
|---|---|---|
| `--camera-transport` | `raw` | `raw` / `jpeg` / `png` / `zstd` / `h264` / `hevc` |
| `--camera-quality` | Per transport | `jpeg`: quality 1 to 100 (75). `png`: compression level 0 to 9 (1). `zstd`: zlib level 1 to 9 (1; see the note below). `h264` / `hevc`: CRF (libx264 / libx265) or CQ (NVENC) 0 to 51 (28 / 30; smaller is higher quality) |
| `--camera-encoder` | `auto` | `h264` / `hevc`: `auto` (`h264_nvenc` / `hevc_nvenc` if NVENC can be opened, otherwise `libx264` / `libx265`) or that name |
| `--camera-bitrate-kbps` | 0 | `h264` / `hevc`: 0 = CRF / CQ. Positive means a target bitrate |
| `--camera-preset` | `ultrafast` / `p1` | Encoder preset for `h264` / `hevc` |
| `--camera-gop-s` | 1.0 | `h264` / `hevc`: keyframe interval (seconds) |
| `--camera-timing-log` | none | Measurement only (for short benches): keeps per-frame acquisition, compression and publish times (CLOCK_MONOTONIC) in memory and writes them to a CSV on stop (up to 200,000 rows; about 1.4 hours for 2 cameras at 20 Hz) |

- The apt versions in `docker/Dockerfile.ros2-camcomp` are pinned (down to `-1noble.<date-time>`) to versions of the ROS snapshot repository that the image `coaria:ros2-genesis` uses ([ros2_internals.md](ros2_internals.md) §12.2). To use newer versions, change `ROS_SNAPSHOT` in `docker/Dockerfile.ros2-genesis`, look up the versions in that snapshot (its `dists/noble/main/binary-amd64/Packages.gz`), rewrite the pinned `ros-jazzy-*` versions in both Dockerfiles, and rebuild the images from `coaria:ros2-genesis` on.

#### 15.8.2 Topics

| Transport | Topic | Type | format / encoding |
|---|---|---|---|
| `raw` | `.../<cam>/image_raw` | `sensor_msgs/Image` | `rgb8` |
| `jpeg` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; jpeg compressed bgr8` (same as compressed_image_transport 4.0.7; 4:2:0, libjpeg-turbo) |
| `png` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; png compressed bgr8` |
| `zstd` | `.../<cam>/image_raw/zstd` | `sensor_msgs/CompressedImage` | `zstd` (the same 17-byte header as zstd_image_transport 4.0.7 + encoding + **gzip**) |
| `h264` / `hevc` | `.../<cam>/image_raw/ffmpeg` | `ffmpeg_image_transport_msgs/FFMPEGPacket` | `h264;yuv420p;rgb8;rgb8` (codec;av pixel format;cv_bridge format;original encoding), bit 0 of flags = keyframe, pts = running number. The publisher of the official ffmpeg_image_transport 3.0.5 writes `h264;yuv420p;bgr8;rgb8` for rgb8 input (because it converts to BGR before encoding). This bridge converts RGB directly to YUV, so the third field is `rgb8`. It is a compatible form that is not identical; it was checked that the official subscriber (`republish`) decodes it with the correct colors (`tests/test_ros2_camera_transport.py`) |

- QoS, header (stamp = acquisition time, frame_id), `camera_info` (still one per frame; with `serialize_message` CDR, 373 B per message, `frame_info` 76 B; the part of CompressedImage other than the compressed data is 72 B, FFMPEGPacket 92 B; measured with rclpy's `serialize_message` in the container), `frame_info`, `sync`, and depth (stays `32FC1`) are not changed.
- Readable with the standard `image_transport republish` (checked in the container, `tests/test_ros2_camera_transport.py`):
  `ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw --remap in/compressed:=/wheel_loader/sensors/camera/ego/image_raw/compressed --remap out:=/view`
  (for `zstd`, `in_transport:=zstd` and `in/zstd:=...`; for H.264 / HEVC, `in_transport:=ffmpeg` and `in/ffmpeg:=...`).
- **realtime needs a QoS override**: the realtime bridge publishes cameras as best effort. `republish` subscribes as reliable by default, so the QoS does not match and it receives no images ("incompatible QoS ... RELIABILITY" is printed). Add:
  `-p qos_overrides./wheel_loader/sensors/camera/ego/image_raw/compressed.subscription.reliability:=best_effort`
  (the topic name is the one being subscribed; checked with `tests/test_ros2_camera_transport.py::test_standard_republish_realtime_best_effort`). Not needed in lockstep (reliable).
- Not checked with rqt_image_view and RViz. Both read through image_transport plugins, so they should be able to read it, but this is not verified. In realtime they also need a best-effort subscription.
- **H.264 receivers should specify a software decoder**: `-p in.ffmpeg.decoders.h264:=h264` (for HEVC, `in.ffmpeg.decoders.hevc:=hevc`). Without it, ffmpeg_image_transport 3.0.5 uses `h264_cuvid` first when it sees an NVIDIA GPU. What was seen with `h264_cuvid` (NVIDIA GPU on WSL, Mock images):
  - From the lockstep bridge (2 frames arriving together per step): the output stamps did not match the pixels. In a test (320×240, 6 steps), they were off by 2 frames in all 3 runs. When 20 steps were sent in a row, only 7 of 41 frames came out, and the stamps were about 30 frames ahead of the pixels (one run).
  - realtime (arriving steadily at 20 Hz): stamps and pixels matched (one run). A check with a direct publisher and robust pixel numbering also matched, and the output was delayed by 4 to 5 frames (200 to 250 ms at 20 Hz).
  - HEVC `hevc_cuvid` produced nothing at 64×48 (it did at 320×240).
  - The cause (on the plugin side) was not investigated. With software decoders, stamps and pixels matched under all conditions.
- **Note on `zstd`**: the publisher of zstd_image_transport 4.0.7 (Jazzy), despite its name, compressed with **gzip** (the official publisher's output starts with `1f 8b`; when given a real zstd frame, its subscriber produced an empty image). For compatibility, this bridge also writes gzip. It is lossless, but as shown below it is neither fast nor small.
- The `--topic-map` replacement applies only to `image_raw` topics (`image_raw/compressed` and others stay as they are).

#### 15.8.3 Threads and dropped frames

- Compression is not done in the physics thread.
- **realtime: a dedicated `images` thread** compresses and publishes. The executor only wakes this thread after publishing the machine feedback, `/clock` and `joint_states`, and does not wait for the compression. Images overwritten in the per-camera newest-first slot are discarded (and counted) **before compression**. The H.264 stream is not broken. raw is published by the executor.
  - Check (Mock, realtime, 1280×720, ego and side, 6 s, 2 runs each): feedback received at raw 100.0 messages/s (interval p99 19.7 ms, max 20.5 ms), JPEG 100.0 to 100.2 messages/s (p99 14.0 to 14.6 ms, max 15.5 ms), PNG 100.0 messages/s (p99 12.5 ms, max 13.2 ms), H.264 libx264 640×360 100.0 messages/s (p99 11.6 ms). For all 4 transports, compression ran only in the `images` thread. The raw conversion and publish are in the executor.
- lockstep: compression is done in the executor thread, inside the topic publishing after the step (because the `sync` marker must be published after the images). The lockstep response includes the feedback, so even if the topic feedback is delayed, the step is not.
- For OpenCV JPEG / PNG, RGB → BGR is done with `cv2.cvtColor` (which releases the GIL during conversion) before passing to `imencode`.
- **When packets are lost on best-effort transport, H.264 / HEVC receivers cannot decode until the next keyframe** (`--camera-gop-s`, default 1 s; the sender does not know about the loss). JPEG / PNG / zstd frames are independent.
- Connect and reset (the first image after the epoch changes) are always keyframes. A receiver that subscribes midway can decode from the next keyframe. Nothing is lost in lockstep (reliable).
- **Lossy transports (`jpeg`, `h264`, `hevc`) change the pixels**. For training data and tests that compare pixels, use `raw` (or the lossless `png` / `zstd`).

#### 15.8.4 Measurement (rough guide)

- Size (1280×720, ego) compared with raw: JPEG q75 1/55, H.264 1/226 (libx264) to 1/313 (NVENC).
- realtime: with one 1280×720 camera, raw lost about 2 to 4% of the images (none with one 640×360 camera); JPEG, H.264 and HEVC lost none. Only JPEG has many overruns (17 to 29), for an unknown reason.
- lockstep: compression lowered the RTF by 0 to 16%.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.8.4.

#### 15.8.5 Which to use (rough guide from this measurement)

- **realtime monitoring and remote display: JPEG q75**. At 1280×720, 1/55 (1 MB/s per camera), PSNR about 40 dB, compression 1.4 ms, each frame independent (if one is dropped, the next can be read), readable with the standard `image_transport republish` (realtime needs a best-effort subscription, §15.8.2; rqt / RViz not verified). **However, realtime overruns are higher, 17 to 29 (per about 3,300 ticks, under 1%), compared with 2 to 4 for raw and H.264, and the cause is not known** ([ros2_measurements.md](ros2_measurements.md) §15.8.4 (2)). RTF and feedback (100 messages/s) did not drop. To avoid overruns, use H.264.
- **Low-bandwidth links, long logs (rosbag): H.264** (`h264_nvenc` if NVENC is available, otherwise `libx264`). At 1280×720, 1/220 to 1/310 (0.2 MB/s). However, if frames are dropped on best effort, nothing can be read until the next keyframe (a shorter `--camera-gop-s` recovers faster but increases the size). Receivers should specify a software decoder (§15.8.2). HEVC is even smaller, but fewer receivers can decode it.
- **Training, or when exact pixels are needed: raw** (default). The lossless PNG / zstd only reach 1/4 to 1/5 and take 13 to 22 ms to compress (1280×720), so they are not recommended.
- **When lockstep RTF must not drop: raw** (compression lowered it by 0 to 16%; JPEG by 0 to 10% depending on the run, [ros2_measurements.md](ros2_measurements.md) §15.8.4 (3)).
- The default stays raw (so as not to change the training path and the pixel-match tests).

#### 15.8.6 Does a faster GPU make it faster (not measured)

- One camera frame goes through rendering (GPU; Mesa D3D12 on WSL) → GPU to CPU readback (`glReadPixels`) → shared memory → conversion (raw: copy in the executor; compression: CPU in the `images` thread in realtime; NVENC: RGB → YUV conversion on the CPU and encoding on the GPU) → DDS. A faster GPU shortens only rendering and NVENC encoding; readback, copies, JPEG / x264 compression and DDS are set by the CPU and the link. It was not measured on another GPU, so how much faster it would be is not known.

## 16. Rendering modes of cad_backhoe, cad_dozer, cad_truck

### 16.7.3 Splitting rendering across ticks: render_mode `split` (realtime default)

For cad_backhoe, cad_dozer and cad_truck, `SiteConfig.render_mode` has `split` in addition to `deferred`. **The bridge's `--render-mode auto` (default) becomes `split` in realtime and `deferred` in lockstep (and in the bench's direct) for these machines** (`SITE_RENDER_MODES`, split by `render_wait` in `make_backend`). `--render-mode deferred` / `split` fixes one of them (these machines only; for the wheel loader, `BridgeConfig` and `make_backend` reject it). The measurements that compare `deferred` and `split` are summarized at the end of this section.

**Tick assignment** (`coaria.backends.split_render`, `camera_ticks.CameraTicks.split_step`; example with physics at 100 Hz and camera at 20 Hz)

| Tick | deferred | split |
|---|---|---|
| k (camera tick, acquisition) | vis + rendering + readback of the image of the previous tick k−5 | vis (pose, terrain mesh, grain display), camera pose, sync of the render nodes |
| k+1 | – | Rendering (all cameras) |
| k+4 (the tick before the next camera tick) | – | Readback (color, and depth if present). stamp is k |
| k+5 | Read back the image of tick k | Next vis |

- Sync and freeze: Genesis 1.5.0 copies the solver state to the render nodes only in `RasterizerContext.update` (called by `Camera.render` before drawing; when forced, or when the number of simulation steps has advanced). split calls `update(force_render=True)` on tick k to copy, and makes `update` do nothing during rendering on tick k+1 (`split_render.frozen()`). vis writes the terrain tiles, payload mesh (`marker_inplace`), grain display (`EntityVisibility`) and camera nodes (`Camera.set_pose`) directly to the nodes. So the physics of tick k+1 (`scene.step()` of dynamic machines, grains, particles) does not appear in the rendering.
- Readback happens on the tick before the next camera tick (on the tick after rendering if the period is 3 ticks or less). It always reads before rendering again (both `step` and `flush_render` do readback → rendering in that order).
- stamp, epoch, sequence and the number of frames are the same as deferred (the time of the acquisition tick). Images are handed over 4 ticks later instead of 5 (20 Hz). The tick of the image visible in the response to a lockstep request also becomes one earlier.
- Reset: images that were synced but not rendered are discarded like unread deferred images and counted in `render_discarded` / `reset_dropped`. `flush_render` first reads what was rendered, then renders and reads what was only synced. When the camera period is 1 tick (`camera_hz` = physics rate), both exist (what was rendered on the last tick, and what was synced): `SiteJointBackend.flush_render` hands over the image of the first readback (`take`) before `frames` is overwritten by the second. When `SiteSimulator.flush_render` is called directly without `take`, the first image is counted in `render_discarded`. The first rendering when the scene is built and `render_now` (the reset image) do all three on the spot (after a reset and when the scene is built there is nothing left; if called midway, it reads the remainder and then overwrites it with the current image, so it is counted in `render_discarded`).
- Flush and reset with periods of 1 and 2 ticks (cad_backhoe, cad_dozer, cad_truck, real rendering and readback) are checked with `tests/test_site_split_render.py` (lockstep reset with `--camera-hz 100` is `test_backhoe_split_camera_every_tick_lockstep_reset` in Docker). `flush_render` first reads what was rendered, then renders and reads what was only synced. In the measurement of [ros2_measurements.md](ros2_measurements.md) §16.7.3 (period 5 ticks, 20 Hz), `flush_render` never reads twice.
- Limitations: no on-screen viewer (same as deferred), rasterizer only (the ray tracer is rejected). One call of `SiteSimulator.step(ticks)` is counted as one "tick" (the bridge and `SiteJointBackend` call one tick at a time).
- Meaning of the timers: in split, vis includes the sync of the nodes (which was in rendering for deferred). `render_draw` is smaller by that amount. Compare the totals.

**Summary of the measurements** (cad_backhoe, ego 640×360 20 Hz)

- Every frame is bit-for-bit the same as with deferred.
- realtime overruns without depth fell from 4.9 to 8.3% of the ticks to 0 to 0.03%. With depth they fell from 19 to 21% to 0.3 to 1.5%, almost all on readback ticks (before the division described in §16.7.4).
- The lockstep RTF of split is the same or a little lower (up to −12% between medians).
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.3.

**Decision**

- In realtime, split is better in all conditions (overruns 0 to 1 without depth; with depth 19 to 21% → 0.03 to 2.9%, §16.7.4; 15 ms shorter to publish). The images are the same as deferred (bit for bit).
- In lockstep, split is the same or a little slower (−0 to −12% between medians). So it cannot be said to be "better in every case".
- Default: for cad_backhoe, cad_dozer and cad_truck, the bridge's `auto` is **split in realtime and deferred in lockstep** (`SITE_RENDER_MODES` is split by mode). Images and stamps are the same, so training records (lockstep) do not change. The dependency on Genesis 1.5.0 internals (`RasterizerContext.update`) enters the realtime default path (when upgrading Genesis, check with the freeze test in `tests/test_site_split_render.py`).
- Not measured: cad_dozer, cad_truck, 2 or more cameras, resolutions other than 640×360, native Linux, CycloneDDS, realtime with periods of 2 to 3 ticks (50 and 33.3 Hz) (readback on the tick after rendering; for periods of 1 and 2 ticks, only the order, flush and reset were checked in host tests). The bridge's `camera_hz` accepts only values that divide the physics rate (30 Hz is rejected). When `SiteConfig` is used directly, the period is truncated to `physics_hz // camera_hz` ticks (30 Hz becomes 3 ticks = 33.3 Hz).

### 16.7.4 Moving the depth readback one tick earlier

To reduce the realtime overruns with depth that remain in §16.7.3 (on readback ticks), split divides the readback in two when there is a depth camera: the color and depth blit and the depth readback (`deferred_readback.prefetch_depth`) are done on the tick before readback (k + 3 at 20 Hz), and k + 4 reads only color. Images, stamps and frame counts do not change (`tests/test_site_split_render.py`, bit for bit the same as deferred; flush and reset right after reading depth were also checked). Without depth, and with `deferred`, nothing changes.

- realtime overruns (split with depth): 0.03 to 0.24% for kinematic and 1.2 to 2.9% for dynamic. No depth was missing.
- Most of the readback time is the transfer from the GPU (`glReadPixels`). Waiting for the GPU takes 0.2 to 0.7 ms per frame.
- Part of the reason why split is a little slower in lockstep is that the GL context changes hands twice per frame (3 times with depth, once with deferred). The lockstep default is deferred.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.4.

## 17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck

The point cloud format, time conventions and frame names are provisional until agreed with the real-machine integrator.

### 17.1 How to run

```bash
# Wheel loader, lockstep, roof LiDAR (ros2-mio because coaria_io_msgs is needed)
scripts/ros2_machine_io.sh shell                       # then, inside it:
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
    --lidars roof --lidar-hz 10 --lidar-pattern generic16 --publish-tf-static
# cad_backhoe: camera and LiDAR (render_mode auto is split in realtime and deferred in lockstep)
... --model cad_backhoe --joint-converter sample_skid_drive --cameras ego --lidars roof
```

- `--lidars`: names in `LIDAR_MOUNTS` (`roof`; only cad_wl also has a second one, `rear`, with `--lidars roof,rear`). Supported: cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, and machine packages that define `[lidars.<name>]` (local models are not supported).
- `--lidar-hz`: divides the physics rate and is 10 or less (the scan rate of a 3D LiDAR is at most 10 Hz; default 10). `--lidar-pattern`: `generic16` (16 ch, −15 to 15°, 1024 horizontal, 0.5 to 100 m, default) or `generic32` (32 ch, −22.5 to 22.5°).
- `--frontend cpp` rejects LiDAR (exit 2). This bridge hosts one machine; for LiDARs of several machines, use the scene bridge ([ros2.md](ros2.md) §20.3).

### 17.2 Topics

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2` (float32 x y z intensity, 16 bytes/point, height 1, unordered, `frame_id = lidar_<name>`; with `--lidar-fields xyzirt`, ring and time are added for 22 bytes/point) | realtime: best effort, keep last 1. lockstep: reliable, depth = 2 × the number of point clouds in the largest step |
| `/<m>/sensors/lidar/<name>/frame_info` | `coaria_io_msgs/SensorFrameInfo` (sequence per epoch) | Same as above |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep. The totals include `lidar_<name>` (published even without cameras) |

- The stamp is **the simulation time of the tick on which the scan was fired** (acquisition time). Points are in the LiDAR frame (REP-103). intensity is a model of incidence angle and distance only (0 to 1; material labels are not used).
- Mounts (`coaria.robots.lidar_mounts`; all are assumed values set from the dimensions of the public models, not real-machine mounts): `roof` on each machine type is 0.15 m above the cab roof, horizontal. The `rear` of cad_wl is at the rear end of the rear frame, (-1.9, 0, 1.25) from the base link (center of the rear axle), horizontal. It sits behind the rear end of the hood (x -1.7, height 1.16), on a virtual stand 0.65 m above the top of the counterweight (0.6) (2.05 m above the ground). It was set by casting vertical rays on the public mesh. As an example of two LiDARs, the example remap table `wl_example_names` remaps `roof` to `/wl/top_lidar/cloud` and `rear` to `/wl/back_lidar/cloud` (opt-in; the names are generic examples and provisional; docs/machine_io.md §7.3). The frames stay `lidar_roof` and `lidar_rear`. The two scan in their own workers (in lockstep, one after the other in the physics thread), and `lidar_roof` and `lidar_rear` appear separately in the sync marker.
- `--publish-tf-static`: for the wheel loader, `rear_body` → `lidar_roof` (about (1.05, 0, 3.57) for cad_wl; the `rear` of cad_wl is `rear_body` → `lidar_rear` (-1.9, 0, 2.05)); for cad_backhoe, `swing_link` → `lidar_roof` (0.35, 0.40, 1.94); for cad_dozer and cad_truck, `base_link` → `lidar_roof`. These go into the same single message as the camera. Connecting `swing_link` of cad_backhoe to `base_link` needs `joint_states` and the URDF.
- `bridge_status` reports LiDAR counts (published, skipped, drain/reset dropped, stale) and `lidar_fields`.
- **`--lidar-fields xyzi|xyzirt`** (provisional; the default `xyzi` is 16 bytes/point): `xyzirt` appends, Velodyne-style, after x y z intensity (float32, offsets 0 / 4 / 8 / 12 unchanged), `ring` (UINT16, offset 16, the pattern's channel number 0 to channels−1, in order of increasing elevation) and `time` (FLOAT32, offset 18, seconds from `header.stamp` = the start of the scan), packed to a `point_step` of 22. `time` = azimuth index k (counterclockwise from +x) / n_azimuth × (1 / lidar_hz). **The whole scan is fired from one pose**, so `time` is a nominal value, and the machine's motion during rotation (motion skew) is not in the points (deskewing changes nothing). Readers are `sc.pointcloud2_points` / `sc.pointcloud2_ring_time` (they check both formats). Provisional until agreed with the real-machine integrator (including the azimuth direction, time origin and packing).
- **`--lidar-objects off|scene|all`** (opt-in, Genesis only; the default `off` is terrain only): `scene` adds rigid grains (spheres of equal volume) and, with the wheel loader's `--scenario truck_loading`, the truck (chassis, cab, bed, and the height field of the payload in the bed); `all` also adds the links of the own machine. The machine and the truck are hit as the same display (visual) triangle meshes as rendering (below). On LiDAR ticks, the physics thread takes a pose snapshot and returns the nearer of terrain and objects. As on a real machine, the own machine appears and hides part of the ground, and objects closer than rmin (0.5 m) block the beam. The poses are only for rendering and do not enter the Observation. `bridge_status` reports `lidar_objects` and `lidar_objects_ms_mean`. Mock rejects it.
- **Machine and truck meshes** (with `--lidar-objects scene|all`): the own machine's links and the truck are hit with the same display (visual) triangle meshes as rendering (cylinders and rods without collision also appear, the inside of the bucket is empty, wheels are round). The ray casting uses numba (declared in `[sim]` as `numba==0.68.1`; images such as `coaria:ros2-genesis` install `[sim]`). If numba cannot be imported, it computes with NumPy and shows one warning. With NumPy one scan takes 85 to 485 ms, which does not fit 10 Hz ([lidar_viz.md](lidar_viz.md) §5.3). `COARIA_LIDAR_MESH_KERNEL=numpy` forces NumPy. `bridge_status` reports `lidar_mesh_kernel` (when `--lidar-objects` is not `off`).

### 17.3 When and where to fire

- Scans are fired on ticks where `tick % (physics_hz / lidar_hz) == 0`. The rays are marched by a numba kernel, which gives the same distances as the NumPy one that is used without numba (`terrain/raycast.py`).
- lockstep: the scan is done **in the physics thread within that tick** (`LidarWorker(inline=True)`, no separate thread). No scan is dropped. The point cloud is handed over in that tick's `step`, so the scan on the last tick of a step is also in that step's sync marker. No LiDAR point clouds remain in the tail on reset or stop (`lidar_tail_published` is 0).
- realtime: a separate thread. The physics thread only hands over a copy of the heights and the pose (0.07 to 0.15 ms each time). If the worker is busy, that tick is skipped and counted (`lidar_skipped`). Physics does not wait.
- Reset and stop: wait for the running scan (realtime), publish it with its epoch, and then publish the sync marker. The t = 0 scan right after a reset is not fired.
- `lidar_capture_ms_mean` in `bridge_status` / `lidar_stats` (one LiDAR tick in the physics thread; includes the scan in lockstep) and `lidar_scan_ms_mean` (wall time of one scan).
- Model: the terrain surface is the bilinear interpolation of the cell-centre heights (the same surface as the display mesh), and the grid sides are solid. A ray that leaves the grid without a hit returns from the flat ground plane outside the grid (`ground_level`), so no phantom walls appear. Beams blocked closer than `rmin` return no point. intensity = clip(cos(incidence), 0, 1) × min(1, (10 m / r)²). Range noise is 0 by default (deterministic); `noise_std` with an `rng` adds normal noise. The mount's `rpy_deg` is R = Rz·Ry·Rx (as for URDF and the cameras).

**What is not seen** (known limitations): by default (`--lidar-objects off`), the machine itself and other machines, the truck bed and payload, rigid grains, and overhangs. Outside the terrain grid there is only flat ground (`ground_level`). With `scene` / `all`, the truck, payload, grains and the own machine appear. The machine and truck are the same triangles as rendering, grains are spheres, and the payload is a height field. Overhangs and particles are not seen. Other machines are seen only on the scene bridge (ros2.md §20.3). Genesis's `Raycaster` does not hit the T0 terrain, so it is not used.

### 17.4 Cameras and reset of cad_backhoe, cad_dozer, cad_truck

- Cameras: `--cameras ego` and so on (`SiteSimulator` presets). These machines have no render worker in a separate process, so rendering is in the physics thread. For them, the bridge's `auto` (default) is `split` in realtime (vis, rendering and readback on separate ticks, §16.7.3) and `deferred` in lockstep (readback moved to the next camera tick). Images and stamps are the same. `--render-mode deferred` / `split` fixes the mode. `sync` is lockstep only. `/tf_static` is for ego only (`swing_link` or `base_link` → `camera_ego_optical`).
- `joint_states` is in ros2.md §17.
- Reset: `/<m>/reset` is available. epoch + 1, `/clock` 0, images and point clouds of the previous epoch are not published. A reset renders one image at t = 0.
- Putting only a LiDAR on a kinematic machine does not build a Genesis scene (connect 0.0 s; 6.9 s with a camera).

### 17.6 Measurement (3 runs each, rough guide)

- cad_backhoe with the LiDAR (generic16) kept RTF 1.000 in realtime, with 0 to 1 overruns.
- In lockstep the RTF fell by 20 to 21% (kinematic) and 8 to 9% (dynamic) compared with no LiDAR.
- `--lidar-objects all` was not measured through the bridge. The values on the direct path are in [lidar_viz.md](lidar_viz.md) §5.3.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §17.6.

## 18. Depth images

Depth is optional per camera, and by default nothing changes (neither the topics nor how rendering is called).

### 18.1 How to run

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --depth-cameras ego --camera-res 640x360
```

| Option | Default | Meaning |
|---|---|---|
| `--depth-cameras` | none | Comma-separated. A subset of `--cameras` (otherwise exit code 2). Mock is synthetic (1 m + tick × 0.01 m; the top quarter of rows is +inf) |

- Both the wheel loader (`--render-mode auto` = render worker, `sync`) and cad_backhoe, cad_dozer and cad_truck (`auto` = split in realtime and deferred readback in lockstep, `sync`).
- Only with the rasterizer and supersample 1 (`fast`, `balanced`). The ray tracer and supersample overrides are rejected (fail closed).

### 18.2 Topics and values

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/depth` | `sensor_msgs/Image` (32FC1, step = 4 × width, little endian) | Same as `image_raw` of the same camera |

- The header is the same as `image_raw` of the same camera (stamp = **acquisition time**, frame_id = `camera_<cam>_optical`). `camera_info` and `frame_info` (epoch, sequence) are once per frame, shared by depth and color. The counts in `sensors/sync` also stay the color frame count (the depth frame count is the same).
- Values: m, **distance along the optical axis (z, REP-118)**. Not the ray length (ray length = z × |K⁻¹[u+0.5, v+0.5, 1]|). Pixels where nothing is drawn (nothing up to the far plane at 600 m) are **+inf**. NaN is not used. The near plane is 0.1 m. When there is scenery (`scenery`), rays hit the distant scenery surface, so +inf may hardly appear.
- Unlike the height-field LiDAR, everything rendered appears (the machine itself, the bucket, the truck, rocks, scenery).
- The camera model (noise, blur, vignetting, JPEG) is not applied. Depth sensor noise and dropouts are not modeled either (add them downstream).

### 18.3 Handoff

- Depth is read in the same rendering and the same readback as color (in Genesis 1.5.0 there is no extra draw; a depth buffer blit, `glReadPixels` and linearization are added). With deferred, depth is also read on the next camera tick.
- The backend's `drain_frames()` puts the depth (encoding `32FC1`) with the same name, stamp and frame_id right after the color `SensorFrame`. It is not put into `observe().sensors`. The bridge's `CameraOut` attaches it to the color item and publishes `depth` right after the color. Counts: `depth_published`, `depth_missing` (color without depth), `depth_orphaned` (color was dropped and only depth came), `depth_convert_ms_mean`, `depth_publish_ms_mean` in `bridge_status`. In lockstep, `depth_missing` or `depth_orphaned` leads to ERROR.
- Copies (not zero-copy): Genesis depth → new float32 array (`depth_from_render`, always a copy) → (the wheel loader's render worker: shared memory → new array in `poll()`) → `Image.data` (once) → rclpy serialization.

### 18.5 Measurement (3 runs each, same session, rough guide)

- For kinematic cad_backhoe (`deferred`), depth lowered the lockstep RTF by 24% on average.
- **When you use depth in realtime, avoid `--render-mode deferred`**: 18.8 to 19.5% of the ticks overrun. With the default `split` it is 0.03 to 2.9% (§16.7.4). No depth is lost in lockstep.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §18.5.

### 18.6 Not verified

- Breakdown of the depth readback (GPU wait, D3D12 conversion, numba linearization, copies). Native Linux. 100 Hz commands. Two cameras. CycloneDDS.
- A depth sensor model (noise, dropouts, minimum distance), supersample and the ray tracer, depth in `observe().sensors`, `genesis_fleet` and the C++ frontend, `compressedDepth`.
