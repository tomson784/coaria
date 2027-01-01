# Rendering basics for COARIA

English | [日本語](rendering_basics.ja.md)

This page explains the words and ideas behind camera images in COARIA: renderer, rasterizer, ray tracer, path tracing, OptiX, Vulkan, Nyx, post-processing and so on. It is written for robotics and construction engineers who have not worked with computer graphics. It explains only what COARIA has now. How to run things is in [manual.md](manual.md) §5, and how the code is built is in [architecture.md §8](architecture.md#8-renderers) and [algorithms.md §8](algorithms.md#8-rendering-pipeline).

Numbers in square brackets such as [1] point to the list in §10. Performance numbers are not given here; they are only in [rtf_matrix.md](rtf_matrix.md).

## Contents

<!-- toc:start -->
- [1. Why this matters for COARIA](#1-why-this-matters-for-coaria)
- [2. Words and layers](#2-words-and-layers)
- [3. Rasterization](#3-rasterization)
- [4. Ray tracing and path tracing](#4-ray-tracing-and-path-tracing)
  - [4.1 The rendering equation](#41-the-rendering-equation)
  - [4.2 Path tracing, samples per pixel and noise](#42-path-tracing-samples-per-pixel-and-noise)
  - [4.3 Denoising](#43-denoising)
- [5. Camera-like post-processing](#5-camera-like-post-processing)
  - [5.1 What each step imitates](#51-what-each-step-imitates)
  - [5.2 Why this is not photorealism](#52-why-this-is-not-photorealism)
  - [5.3 Lens distortion and ROS CameraInfo](#53-lens-distortion-and-ros-camerainfo)
- [6. What COARIA has](#6-what-coaria-has)
  - [6.1 Renderer and quality](#61-renderer-and-quality)
  - [6.2 Render modes: when the image is read](#62-render-modes-when-the-image-is-read)
  - [6.3 Ray tracer requirements (CUDA, OptiX, WSL2)](#63-ray-tracer-requirements-cuda-optix-wsl2)
  - [6.4 Nyx and Madrona](#64-nyx-and-madrona)
  - [6.5 Rendering without a display (EGL)](#65-rendering-without-a-display-egl)
- [7. Depth images and LiDAR](#7-depth-images-and-lidar)
- [8. Choosing a setting](#8-choosing-a-setting)
- [9. Glossary](#9-glossary)
- [10. References](#10-references)
<!-- toc:end -->

## 1. Why this matters for COARIA

- Camera images can be the input of a policy (for example a learned controller). What the images look like can change what the policy learns.
- A closer-to-real look costs time. At 20 Hz one control step (physics, terrain and rendering together) has 50 ms ([realtime_performance.md](realtime_performance.md) §2). Rendering gets only part of that, and slower rendering lowers the RTF (real-time factor).
- The rendering setting changes only the pixels and the rendering time. Physics, the terrain ledger, sensor timing and the `Observation` contract stay the same (`src/coaria/rendering/quality.py`).
- The image time stamp is the acquisition time: the simulated time of the state that was drawn, not the time the image was published. ROS uses the same rule: "Header timestamp should be acquisition time of image" [35].

## 2. Words and layers

"Rendering" means making an image from a description of a 3D scene. PBRT, a standard textbook, defines it like this [1]:

> Rendering is the process of producing an image from the description of a 3D scene.

Genesis, the simulator that COARIA uses, calls the part that makes camera images a *renderer* [23]:

> A renderer is the backend that the scene's cameras use to turn a scene into images.

Several words are mixed up easily. It helps to see them as layers.

| Layer | Question it answers | In COARIA |
|---|---|---|
| Rendering method (renderer) | How is the picture computed? | Rasterizer (Genesis default, OpenGL). Ray tracer (Genesis `RayTracer` = LuisaRender). Nyx (experimental). Not used: BatchRenderer (Madrona) |
| GPU interface below the renderer | Which programming interface runs the work on the GPU? | OpenGL through EGL (rasterizer; on WSL2 through Mesa d3d12, §6.5). CUDA + OptiX (LuisaRender). Vulkan (Nyx, experimental) |
| Quality settings | How much detail, light and camera imitation? | Two choices: the renderer (`--renderer rasterizer`, `raytracer` or `nyx`) and the look (`--quality fast`, `balanced` or `camera`), plus per-item overrides (`--quality-set`) |
| Post-processing | What happens to the image after it is drawn? | Camera image post-processing (`CameraModel`): exposure, noise, lens distortion, JPEG and so on |

```text
scene (machines, terrain, rocks, background, camera pose)
   |
   v
renderer ----------------------------------------------+
   | rasterizer (OpenGL via EGL)          <- --renderer rasterizer: fast, balanced, camera
   | ray tracer (LuisaRender, CUDA+OptiX) <- --renderer raytracer: camera
   | Nyx (path tracer, Vulkan; experimental) <- --renderer nyx: balanced, camera
   v
raw RGB image
   |
   v
camera image post-processing (CameraModel)   <- none in fast
   |
   v
camera image in the Observation / ROS image topic
```

- A user does not choose OpenGL, CUDA or OptiX directly. They follow from the renderer chosen with `--renderer`.
- OpenGL is a widely used graphics interface [20]. EGL lets OpenGL draw without a window ("For pixel buffers, no underlying native resource is required." [19]); this is how COARIA renders on a machine without a display.
- CUDA is NVIDIA's general GPU computing platform, not a graphics interface [16].
- OptiX is NVIDIA's ray tracing engine for its GPUs [13][14]. It finds where rays hit objects. It also ships a denoiser (§4.3).
- Vulkan is "a cross-platform, open-standard 3D graphics and parallelized compute API" [17]. It has ray tracing extensions [18].

## 3. Rasterization

A rasterizer starts from the objects. Each 3D triangle is projected onto the image, and the pixels it covers are filled in. NVIDIA describes it as: "Computers convert the triangles of the 3D models into pixels, or dots, on a 2D screen." [12]. A tutorial puts the difference from ray tracing like this [11]:

> This algorithm is object-centric because it starts with the geometry and works its way back to the image.

What this means in practice:

- It is fast and is what GPUs are built for. "Real-time rendering" means making images "fast enough that the viewer can interact with a virtual environment", as the publisher describes the book *Real-Time Rendering* [10]. Genesis calls its rasterizer "The default renderer: fast, GPU-accelerated rasterization for real-time viewing, control loops, and reinforcement-learning rollouts." [24].
- The colour of a pixel is computed from the surface and the light that reaches it directly. Light that bounces between surfaces (indirect light) is not computed. A constant "ambient" light stands in for it (COARIA: grey 0.35 by default, bluish in `balanced` and `camera`).
- Shadows are a separate feature of the rasterizer. COARIA turns them on and off with `shadow` (`--no-shadow`).
- Things a real camera shows, such as soft shadows, light reflected from the ground, or the sky colour in the distance, are missing or imitated. COARIA imitates some of them: terrain detail colour (`rendering/shading.py`, display only), sky and haze computed from depth (rasterizer `camera`), and the post-processing in §5.

COARIA's rasterizer is pyrender shipped inside Genesis 1.5.0 (`genesis/ext/pyrender`), drawing with OpenGL. COARIA does not pass `renderer=` to `gs.Scene`, so the Genesis default is used. The interactive viewer of Genesis always uses the rasterizer [23].

## 4. Ray tracing and path tracing

A ray tracer starts from the image. For each pixel it sends a ray from the camera into the scene and follows it. PBRT describes it as "based on following the path of a ray of light through a scene" [2]. Whitted's classic method builds "a tree of “rays” extending from the viewer to the first surface encountered" and follows reflections and refractions (from the SIGGRAPH '79 abstract [8]).

### 4.1 The rendering equation

How much light leaves a point toward the camera is described by one equation, the rendering equation [7]. It is shown here in the form PBRT uses, where it is also called the light transport equation [2]:

$$
L_o(p,\omega_o) = L_e(p,\omega_o) + \int_{\Omega} f(p,\omega_o,\omega_i)\, L_i(p,\omega_i)\, |\cos\theta_i|\, d\omega_i
$$

In plain words: the light leaving point $p$ toward the camera ($L_o$) is the light the point gives off itself ($L_e$, for example the sun or an emissive sky), plus the light arriving from all directions ($L_i$), weighted by how the surface reflects it ($f$) and by the angle ($\cos\theta_i$). Light arriving at $p$ has itself left some other point, so the same equation applies again. This is why ray tracing can show indirect light and soft shadows.

Rendering that follows the physics of light like this is called *physically based rendering*: such renderers "use principles of physics to model the interaction of light and matter" [1]. In COARIA the ray tracer (`--renderer raytracer`) and Nyx (`--renderer nyx`, experimental) do this. The rasterizer is not photorealistic with any `--quality`, even with post-processing.

### 4.2 Path tracing, samples per pixel and noise

The integral above has no closed form. *Path tracing* estimates it with random samples (Monte Carlo): for each pixel it follows many random light paths and averages them [3]:

> Path tracing was the first general-purpose unbiased Monte Carlo light transport algorithm used in graphics.

The number of paths per pixel is *spp* (samples per pixel). Few samples leave grainy noise: "At low numbers of samples, sampling error manifests itself as grainy high-frequency noise in images" [4]; clean images may need "hundreds or thousands of samples per pixel" [3]. Sending many rays per pixel is also how soft shadows, motion blur and depth of field are made [9]. More samples mean more time.

In COARIA, the ray tracer uses `spp=64` by default (`--quality-set spp=256` and so on). The image [images/raytrace_compare.jpg](images/raytrace_compare.jpg) compares `raytracer / camera` with spp 16, 64 and 256. The scene is cad_wl digging soil (`scripts/run_dig.py`, `--motion dynamic`, physics on the CPU, rigid grain pool on) with the `side` camera ([manual.md](manual.md) §5.5).

### 4.3 Denoising

A *denoiser* is a filter that removes the grainy noise of path tracing, so fewer samples are needed. Intel's Open Image Denoise describes the task as: "It filters out the Monte Carlo noise inherent to stochastic ray tracing methods like path tracing" [15]. OptiX ships an AI-accelerated denoiser [14]. COARIA's ray tracer uses the OptiX denoiser by default (`denoise=1`; `--quality-set denoise=0` turns it off).

## 5. Camera-like post-processing

### 5.1 What each step imitates

A real camera does not output the light that hits the sensor as it is. "There are a number of processing steps applied onboard a digital camera that collectively make up the camera imaging pipeline" [32]. COARIA imitates some of these after rendering (`CameraModel`, `src/coaria/rendering/camera_model.py`). Adding such sensor effects to synthetic images has been studied for training vision models [31].

| Step (in this order) | What it imitates | Quality |
|---|---|---|
| Sky and haze | Sky colour and air haze with distance (uses a depth render; 63% haze at 450 m) | `camera` (rasterizer only) |
| Downscaling | Anti-aliasing: render at 2x and average down to the output size | `camera` (rasterizer only) |
| Lens distortion, lateral chromatic aberration | Straight lines bend near the edges (k1, k2); red and blue shift slightly at the edges | `camera` (both renderers) |
| Blur | Slight defocus | `balanced`, `camera` |
| Exposure, white balance, vignetting | Brightness, colour cast, darker corners (vignetting [6]) | `balanced`, `camera` |
| Noise | Shot noise (from light) and read noise (from electronics) | `balanced`, `camera` |
| Contrast, saturation | Tone curve of the camera | `balanced`, `camera` |
| 8 bit, JPEG | Rounding to 8 bits, and lossy compression [40] | 8 bit always; JPEG in `camera` |

- `fast` has no post-processing.
- The values are assumed values. They were not matched to a real camera.
- `--randomize-camera` draws the values from a range for each camera (reproducible with the seed). It changes only appearance, never the camera pose or field of view. Randomizing rendering in simulation is called domain randomization [30]; whether it helps COARIA policies on real images is not checked.
- The post-processing is not a projection model. The intrinsics (focal length, image centre) come from the camera's field of view, as in a pinhole camera [5].

### 5.2 Why this is not photorealism

Post-processing changes how an image looks after it is drawn. It cannot add what the renderer did not compute, such as indirect light or correct soft shadows. "Closer-to-real appearance" in `balanced` and `camera` means camera-like, not physically correct.

### 5.3 Lens distortion and ROS CameraInfo

ROS describes a camera with `sensor_msgs/CameraInfo`: the 3x3 matrix K (fx, fy, cx, cy) and a distortion model. For most cameras the model is `plumb_bob`, "a simple model of radial and tangential distortion", with the parameters (k1, k2, t1, t2, k3) [34]. OpenCV uses the same family of models: "Real lenses usually have some distortion, mostly radial distortion, and slight tangential distortion." [33].

- The COARIA ROS bridge publishes K from `pinhole_K` (square pixels, centre at the image centre) and `plumb_bob` with all coefficients zero.
- The distortion of `--quality camera` (with either renderer) maps each output pixel back to its source, zooms so the corners stay inside, and shifts red and blue differently. No exact `plumb_bob` coefficients describe this.
- So the bridge (`--renderer`, `--render-quality`) refuses `camera` and the ray tracer for cameras (exit code 2; the old names `photo` / `raytrace` likewise). The bridge has no randomization setting; in the Python API, `camera_intrinsics()` of the backends refuses `render_randomize` (fail closed). `fast` and `balanced` pass: `balanced` changes colours but does not move pixels. Details are in [ros2_sensors.md](ros2_sensors.md) §15.

## 6. What COARIA has

### 6.1 Renderer and quality

The settings have two axes: `--renderer` chooses the rendering method, `--quality` the look. The ray tracer has only the `camera` look: `--renderer raytracer` with `fast` or `balanced` is refused, and `--renderer raytracer` without `--quality` means `camera`. Nyx (`--renderer nyx`, experimental) has `balanced` (default) and `camera` ([architecture.md](architecture.md#85-nyx-experimental) §8.5).

| `--renderer` / `--quality` | Renderer | Light | Terrain detail | Internal resolution | Post-processing |
|---|---|---|---|---|---|
| `rasterizer` / `fast` (default) | Rasterizer | Genesis default light | No | 1x | None |
| `rasterizer` / `balanced` | Rasterizer | Sun (elevation 42°, warm) + bluish ambient | Yes | 1x | Mild: exposure, white balance, contrast, saturation, vignetting, slight blur, noise. No lens distortion, no JPEG |
| `rasterizer` / `camera` | Rasterizer | Sun + bluish ambient | Yes | 2x, then downscaled | Full: the above plus sky and haze from depth, lens distortion, chromatic aberration, JPEG |
| `raytracer` / `camera` | Ray tracer (LuisaRender) | Sun = distant sphere light, sky = glowing environment sphere | Yes | 1x, `spp` samples per pixel + denoiser | Full, without the sky and haze from depth |

- Choose with `--renderer <method> --quality <look>`. Change single items with `--quality-set "key=value,..."` (for example `supersample=1`, `camera_model=none`, `sun=default`, `spp=256`). `--no-shadow` turns shadows off in every setting ([manual.md](manual.md) §5.4).
- Deprecated aliases (0.4.x): the single-word presets `--quality photo` (= `--quality camera`) and `--quality raytrace` (= `--renderer raytracer --quality camera`) ([interface_contract.md](interface_contract.md#names-renamed-in-contract-040)).
- The light direction is fixed when the scene is built.
- The rasterizer with `camera` is still the rasterizer. Only the ray tracer and Nyx trace light.
- Comparison images (cad_wl digging soil; `scripts/run_dig.py`, `--motion dynamic`, physics on the CPU, rigid grain pool on): [images/render_quality_presets.jpg](images/render_quality_presets.jpg) (`rasterizer / fast`, `rasterizer / balanced`, `rasterizer / camera`; `side` and `chase` cameras) and [images/raytrace_compare.jpg](images/raytrace_compare.jpg) (`rasterizer / camera` and `raytracer / camera` with spp 16 / 64 / 256 and spp 64 without denoising; `side` camera).

### 6.2 Render modes: when the image is read

The render mode (`--render`) does not change the pixels. It changes when the image is drawn and read back, and how that overlaps with physics.

| Mode | What happens |
|---|---|
| `sync` | Draw and read the image inside `step()`. Physics waits for the GPU |
| `deferred` (scripts' default) | Draw inside `step()`, read the image at the next camera tick. The image arrives one period late with its acquisition time. The first image of each camera is read at once |
| `async` | Draw in a separate render process; wait for the previous frame (no loss). Only `run_dig.py` and `run_truck_loading.py` (`run_site.py`, `run_fleet.py` and `run_scene.py` have `sync` / `deferred`) |
| `async-drop` | As `async`, but skip a camera tick while the renderer is busy (newest first). Only `run_dig.py` and `run_truck_loading.py` |

- `deferred` means *deferred readback*. It is not *deferred shading*, a different graphics technique with a similar name.
- Ray-traced cameras, Nyx cameras and cameras whose post-processing needs depth (rasterizer `camera`) are always read at once.
- The ROS bridge has its own `--render-mode` with its own values (`auto`, `sync`, `deferred`, `split`); the default is `auto` ([ros2_sensors.md](ros2_sensors.md) §15). The old bridge value `async` is a deprecated alias of `auto` (not the same as the scripts' `--render async`).
- The Python API (`render_mode`) defaults to `sync`. Only the scripts default to `deferred`, and they use `sync` when `--viewer` is given (`run_fleet.py` has no `--viewer`; [manual.md](manual.md) §5.3).

### 6.3 Ray tracer requirements (CUDA, OptiX, WSL2)

- Genesis `RayTracer` is "A path-tracing renderer backed by LuisaRender, for photorealistic stills with global illumination, reflections, and refractions." [25]. LuisaRender is a research rendering framework [21]. It uses OptiX on NVIDIA GPUs [22].
- LuisaRender cannot be installed with pip. COARIA uses a local build of the same commit as the Genesis 1.5.0 submodule, outside the repository ([manual.md](manual.md) §5.5).
- LuisaRender runs on CUDA even when physics runs on the CPU. The tracer receives only NumPy arrays.
- On WSL2 the Windows driver has no Linux OptiX library. COARIA loads OptiX files from a Linux driver of the same series from `$COARIA_OPTIX_DIR` (not redistributed). Without a working OptiX, `--renderer raytracer` stops with a `RuntimeError` that points to [manual.md](manual.md) §5.5.
- The first run is slow because OptiX compiles shaders; later runs use a cache ([manual.md](manual.md) §5.5).
- The ray tracer does not draw Genesis debug meshes or vertex colours. COARIA's terrain, payload, display stones and background are debug meshes, so they are copied into LuisaRender (`RayTraceMirror`, [algorithms.md](algorithms.md) §8.6).
- Genesis has deprecated LuisaRender in favor of Nyx [25].

### 6.4 Nyx and Madrona

- **Nyx** is "a GPU-accelerated path tracer built in-house for Genesis World" [27], attached to a camera as a sensor with its own renderer [28]. It is a Genesis plugin (`gs-nyx-plugin` / `gs-nyx`) and runs on Vulkan. In COARIA it is an experimental opt-in (`--renderer nyx`) that needs native Linux and a separate venv or the Docker image ([architecture.md §8.5](architecture.md#85-nyx-experimental)). It cannot be used on WSL2 (no Vulkan GPU device / no ray tracing extensions). Debug meshes are mirrored into it, as for LuisaRender.

  ![Nyx and the rasterizer](images/nyx_compare.jpg)

  The same moment of the cad_wl digging soil with both renderers (left: `--renderer nyx`, right: `--renderer rasterizer`, each at its default quality; dynamic motion model). Only the picture differs: the motion of the machine and the soil is the same.
- **BatchRenderer** renders "many parallel environments together on the GPU, for large-scale data collection" [26]. It is based on Madrona, a many-world simulation engine [29], through the `gs_madrona` package. The package is installed, but COARIA does not use it and batch rendering is not verified.

### 6.5 Rendering without a display (EGL)

- Genesis 1.5.0 uses EGL on Linux when `PYOPENGL_PLATFORM` is not set. COARIA does not set `PYOPENGL_PLATFORM`. The Docker image also contains OSMesa, which COARIA does not use or test.
- On WSL2 the Mesa d3d12 driver renders on the GPU. In Docker this needs `docker/compose.wsl.yaml`; otherwise llvmpipe (rendering on the CPU) is used.
- NVIDIA EGL on native Linux is not verified.

## 7. Depth images and LiDAR

- **Depth camera** (opt-in): the depth comes from the same rasterizer pass as the colour image. It is z-depth along the camera's optical axis in metres, `32FC1`, `+inf` where nothing is hit. This matches the ROS convention for depth images: "Each pixel is a depth (along the camera Z axis) in meters." [36]. It never goes through the post-processing. It is refused with the ray tracer and with `supersample` other than 1 (so, of the shipped settings, the rasterizer with `fast` and `balanced`).
- **LiDAR is not rendering in COARIA.** It is *ray casting*: each beam is a ray, and only the first hit is returned. Ray casting is a common way to simulate LiDAR point clouds [37][38]. Such rays "do not bounce, nor are they affected by things like materials or opacity" [39].
  - The beams hit the T0 height field and the flat ground outside it.
  - Objects are opt-in (`lidar_objects`, default `off`: terrain only). Machine links and the truck are hit as their visual triangle meshes. Grains are hit as spheres. The load in the truck bed is a small height field.
  - Intensity depends only on the incidence angle and the range. There is no noise by default. Real effects such as dropped returns and noise need extra modelling [38].
  - The render settings do not change LiDAR.

## 8. Choosing a setting

| Goal | Suggested starting point | Notes |
|---|---|---|
| Large-scale training, tests, real-time runs | `fast` | Default. Few pixels to compute, no post-processing |
| Training data that should look more like a camera | `balanced`, optionally `--randomize-camera` | `balanced` is also usable on the ROS bridge; `--randomize-camera` only in the scripts |
| Evaluation data, appearance first | `--quality camera` | Not for ROS cameras (§5.3) |
| Offline images with real light | `--renderer raytracer` (quality `camera`) | Needs LuisaRender and OptiX; far slower than real time |

- Which combinations of render settings, number of cameras, resolution and render mode reach real time: [rtf_matrix.md](rtf_matrix.md) §4.1 (settings, including (c) the ray tracer, labelled `raytrace`) and §4.2 (render modes).
- Settings for each use: [realtime_performance.md](realtime_performance.md) §7. Options: [manual.md](manual.md) §5.3 to §5.5.
- Varying the appearance (domain randomization [30], camera effects [31]) is a known way to make vision models less sensitive to one look. COARIA provides `--randomize-camera` for the post-processing values; the effect on real images is not checked.

## 9. Glossary

| Term | Meaning |
|---|---|
| Rendering | Making an image from a 3D scene description [1] |
| Renderer | The software that renders camera images (Genesis: rasterizer, ray tracer, batch renderer) [23] |
| Rasterization | Projecting triangles onto the image and filling the pixels they cover [11][12] |
| Ray tracing | Following rays from the camera into the scene [2][8] |
| Path tracing | Ray tracing that averages many random light paths per pixel to solve the rendering equation [3] |
| Rendering equation | The equation for light leaving a surface point (§4.1) [7] |
| Physically based rendering | Rendering that models light and matter with physics [1] |
| Indirect light, global illumination | Light that reaches a surface after bouncing off other surfaces |
| Ambient light | A constant light that a rasterizer adds in place of indirect light |
| spp | Samples (light paths) per pixel [4] |
| Denoiser | A filter that removes path tracing noise [15] |
| Supersampling, anti-aliasing | Rendering at a higher resolution and averaging down to smooth jagged edges (`supersample`) |
| OpenGL, EGL | Graphics interface [20]; its way to draw without a window [19] |
| CUDA | NVIDIA's GPU computing platform [16] |
| OptiX | NVIDIA's GPU ray tracing engine; also has a denoiser [13][14] |
| Vulkan | Cross-platform graphics and compute interface with ray tracing extensions [17][18] |
| LuisaRender | Rendering framework behind Genesis `RayTracer` [21][22] |
| Nyx | Genesis path tracer plugin [27]; runs on Vulkan; an experimental opt-in in COARIA |
| Madrona, BatchRenderer | Batch renderer for many parallel environments [26], based on the Madrona simulation engine [29]; not used in COARIA |
| Debug mesh | Genesis display-only mesh; COARIA draws terrain, payload and background this way |
| Camera image post-processing (`CameraModel`) | Camera-like changes after rendering (§5) [31][32] |
| Image signal processing (ISP), camera imaging pipeline | The processing inside a real camera between the sensor and the output image [32] |
| Lens distortion (k1, k2), `plumb_bob` | Bending of straight lines by the lens; the ROS model for it [33][34] |
| Lateral chromatic aberration | Colours shifted slightly apart toward the image edges |
| Vignetting | Darker image corners [6] |
| Deferred readback | COARIA `deferred`: read the image one camera tick later. Not deferred shading |
| Ray casting | Sending rays and returning only the first hit, as in COARIA's LiDAR [37][39] |
| Domain randomization | Randomizing rendering in simulation so that models transfer to real images [30] |

## 10. References

The Genesis documentation [23]–[28] is the "latest" version online, which follows a newer Genesis release than the 1.5.0 that COARIA uses. Statements about COARIA's behaviour come from the COARIA source and the linked documents, not from these pages.

1. M. Pharr, W. Jakob, G. Humphreys. *Physically Based Rendering: From Theory to Implementation*, 4th ed. MIT Press, 2023. Ch. 1 "Introduction". https://pbr-book.org/4ed/Introduction
2. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 1.2 "Photorealistic Rendering and the Ray-Tracing Algorithm". https://pbr-book.org/4ed/Introduction/Photorealistic_Rendering_and_the_Ray-Tracing_Algorithm
3. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 13.1 "Path Tracing". https://pbr-book.org/4ed/Light_Transport_I_Surface_Reflection/Path_Tracing
4. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 1.3 "pbrt: System Overview". https://pbr-book.org/4ed/Introduction/pbrt_System_Overview
5. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 5.2 "Projective Camera Models". https://pbr-book.org/4ed/Cameras_and_Film/Projective_Camera_Models
6. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 5.4 "Film and Imaging". https://pbr-book.org/4ed/Cameras_and_Film/Film_and_Imaging
7. J. T. Kajiya. The rendering equation. *Proc. SIGGRAPH '86* (Computer Graphics 20(4)), pp. 143–150, 1986. DOI 10.1145/15922.15902. https://history.siggraph.org/?p=116033
8. T. Whitted. An improved illumination model for shaded display. *Communications of the ACM* 23(6):343–349, 1980. DOI 10.1145/358876.358882 (abstract also in SIGGRAPH '79, DOI 10.1145/800249.807419). https://history.siggraph.org/?p=104559
9. R. L. Cook, T. Porter, L. Carpenter. Distributed ray tracing. *Proc. SIGGRAPH '84*, pp. 137–145, 1984. DOI 10.1145/800031.808590. https://history.siggraph.org/?p=107452
10. T. Akenine-Möller, E. Haines, N. Hoffman, A. Pesce, M. Iwanicki, S. Hillaire. *Real-Time Rendering*, 4th ed. A K Peters/CRC Press, 2018. ISBN 978-1138627000. https://www.routledge.com/Real-Time-Rendering-Fourth-Edition/Akenine-Moller-Haines-Hoffman/p/book/9781138627000
11. Scratchapixel. An Overview of the Rasterization Algorithm. https://www.scratchapixel.com/lessons/3d-basic-rendering/rasterization-practical-implementation/overview-rasterization-algorithm.html
12. NVIDIA. Ray Tracing (developer "Discover" page). https://developer.nvidia.com/discover/ray-tracing
13. S. G. Parker et al. OptiX: A General Purpose Ray Tracing Engine. *ACM Transactions on Graphics* 29(4), Article 66, 2010. DOI 10.1145/1778765.1778803. https://research.nvidia.com/publication/2010-08_optix-general-purpose-ray-tracing-engine
14. NVIDIA. NVIDIA OptiX Ray Tracing Engine. https://developer.nvidia.com/rtx/ray-tracing/optix
15. Intel. Intel Open Image Denoise. https://www.openimagedenoise.org/
16. NVIDIA. CUDA Programming Guide. https://docs.nvidia.com/cuda/cuda-programming-guide/index.html
17. Khronos Group. Vulkan. https://www.vulkan.org/
18. D. Koch, T. Hector, J. Barczak, E. Werness. Ray Tracing In Vulkan. Khronos Blog, 15 Dec 2020. https://www.khronos.org/blog/ray-tracing-in-vulkan
19. Khronos Group. EGL Reference Pages, eglIntro. https://registry.khronos.org/EGL/sdk/docs/man/html/eglIntro.xhtml
20. Khronos Group. OpenGL. https://www.opengl.org/
21. S. Zheng, Z. Zhou, X. Chen, D. Yan, C. Zhang, Y. Geng, Y. Gu, K. Xu. LuisaRender: A High-Performance Rendering Framework with Layered and Unified Interfaces on Stream Architectures. *ACM Transactions on Graphics* 41(6), 2022. DOI 10.1145/3550454.3555463. https://luisa-render.com/
22. LuisaGroup. LuisaRender README. https://github.com/LuisaGroup/LuisaRender
23. Genesis World documentation. API reference: Renderers. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/index.html
24. Genesis World documentation. API reference: Rasterizer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/rasterizer.html
25. Genesis World documentation. API reference: RayTracer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/raytracer.html
26. Genesis World documentation. API reference: BatchRenderer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/batch_renderer.html
27. Genesis World documentation. User guide: Nyx renderer. https://genesis-world.readthedocs.io/en/latest/user_guide/rendering/nyx_renderer.html
28. Genesis World documentation. User guide: Rendering. https://genesis-world.readthedocs.io/en/latest/user_guide/rendering/index.html
29. B. Shacklett, L. G. Rosenzweig, Z. Xie, B. Sarkar, A. Szot, E. Wijmans, V. Koltun, D. Batra, K. Fatahalian. An Extensible, Data-Oriented Architecture for High-Performance, Many-World Simulation. *ACM Transactions on Graphics* 42(4), 2023. DOI 10.1145/3592427. https://madrona-engine.github.io/
30. J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, P. Abbeel. Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World. *IEEE/RSJ IROS 2017*, pp. 23–30. DOI 10.1109/IROS.2017.8202133. https://arxiv.org/abs/1703.06907
31. A. Carlson, K. A. Skinner, R. Vasudevan, M. Johnson-Roberson. Modeling Camera Effects to Improve Visual Learning from Synthetic Data. arXiv:1803.07721, 2018. https://arxiv.org/abs/1803.07721
32. H. C. Karaimer, M. S. Brown. A Software Platform for Manipulating the Camera Imaging Pipeline. *ECCV 2016*, LNCS 9905, pp. 429–444. DOI 10.1007/978-3-319-46448-0_26. https://mlanthology.org/eccv/2016/karaimer2016eccv-software
33. OpenCV. calib3d module (source of the documentation, 4.x). https://github.com/opencv/opencv/blob/4.x/modules/calib3d/include/opencv2/calib3d.hpp
34. ROS 2 common_interfaces. sensor_msgs/msg/CameraInfo.msg. https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/CameraInfo.msg
35. ROS 2 common_interfaces. sensor_msgs/msg/Image.msg. https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Image.msg
36. P. Mihelich. REP 118: Depth Images. ROS Enhancement Proposal, 2011. https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst
37. G. F. Gusmão, C. R. H. Barbosa, A. B. Raposo. Development and Validation of LiDAR Sensor Simulators Based on Parallel Raycasting. *Sensors* 20(24):7186, 2020. DOI 10.3390/s20247186. https://pmc.ncbi.nlm.nih.gov/articles/PMC7765299/
38. S. Manivasagam, S. Wang, K. Wong, W. Zeng, M. Sazanovich, S. Tan, B. Yang, W.-C. Ma, R. Urtasun. LiDARsim: Realistic LiDAR Simulation by Leveraging the Real World. *CVPR 2020*, pp. 11164–11173. DOI 10.1109/CVPR42600.2020.01118. https://arxiv.org/abs/2006.09348
39. NVIDIA. Isaac Lab documentation 2.3: Ray Caster. https://docs.nvidia.com/isaaclab/2.3/overview/ray-caster
40. ITU-T Recommendation T.81 (09/92) | ISO/IEC 10918-1. Digital compression and coding of continuous-tone still images – Requirements and guidelines (JPEG). https://www.itu.int/rec/T-REC-T.81-199209-I/en
