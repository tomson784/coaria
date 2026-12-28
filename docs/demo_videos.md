# Demo video recording plan (manifest)

English | [日本語](demo_videos.ja.md)

A mechanism that manages the demo videos (`outputs/videos`, GALLERY.md) by "what to record" and "when to re-record".
Instead of re-recording everything after every fix, only the affected videos are recorded, together, at a chosen point.
The demos are for introduction; their motions and parameters are not tuned (only the scene, method, quality and camera are chosen here).

## Contents

<!-- toc:start -->
- [One configuration file: `configs/demos/manifest.toml`](#one-configuration-file-configsdemosmanifesttoml)
- [Machine motion model axis](#machine-motion-model-axis)
- [T0 grid axis](#t0-grid-axis)
- [Deciding whether a video is outdated](#deciding-whether-a-video-is-outdated)
- [Usage](#usage)
- [When to record](#when-to-record)
- [YouTube video](#youtube-video)
<!-- toc:end -->

## One configuration file: `configs/demos/manifest.toml`

| Part | Content |
|---|---|
| `[scripts]` | Demo script per scene and its default arguments, cameras (with / without ego), the scene's base motion model (`motion`) |
| `[machines]` | Construction machines (table rows). Scene and display name |
| `[methods]` | Soil methods (table columns). Extra arguments per scene. A scene without arguments is not supported |
| `[qualities]` | Rendering quality |
| `[motion]` | Motion model: `dynamic`, `kinematic`, their arguments (`--motion ...`) and the cell id suffix (`id_suffix`) |
| `[[unsupported]]` | Unsupported combinations and the reason (they become footnotes of the GALLERY.md tables) |
| `[[unsupported_motion]]` | Unsupported motion models (machine × variant; `methods` can also narrow the methods) and the reason |
| `[[unsupported_quality]]` | Render settings a machine and method cannot be recorded with, and the reason. `demos.py record` skips these cells; their videos stay |
| `[[matrix]]` / `[[cell]]` | Videos to record (cells: in this document a cell is one recording item, not a T0 grid cell; the T0 grid is "cell size", `--cell`). A matrix is the cross product minus the unsupported combinations |
| `[[milestone]]` | Implementation stages (each with the time it reached main) and the cells whose appearance changes at that stage (`affects`) |

The public video collection [gallery.md](gallery.md) is a selection of representatives (about 30) from the cells of this manifest, chosen in `configs/demos/gallery.toml`, with GIFs and YouTube links (`configs/demos/youtube.toml`) attached (created by `scripts/make_gallery.py`). The YouTube video joins the representatives into one video and is made as described in "[YouTube video](#youtube-video)" below. It is separate from the local GALLERY.md and DEMOS.md, which list all cells.

Only the CAD models in assets/models are recorded (cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; `--models cad` for the multi-machine demo). cad_backhoe20 (20 t) has no particle scenes, and the three MPM methods are `[[unsupported]]` for it.
Videos recorded so far are kept in the gallery as history.

There are currently 238 cells. The counts in the table below are per matrix, counted with the same expansion as `cells()` in `scripts/demo_manifest.py`, 238 in total. The GALLERY.md tables are as follows.

| Matrix | Content | Count |
|---|---|---|
| `all` | All machines × all supported methods × all render settings (cell names fast, balanced, photo, raytrace; photo = `--quality camera`, raytrace = `--renderer raytracer --quality camera`). All recorded with the ego camera (the forward-facing camera fixed to the machine; not the fixed `front` view) and the scene cameras | 104 |
| `materials` | Materials other than the scene default (soil with and without cohesion, crushed stone, coarse rock) at fast. Cohesion only with the rigid grain pool; coarse rock cannot be combined with particle mode | 44 |
| `variants` | The former riverbed field, camera image post-processing variation, overlay of measured values for the multi-machine demo. Default method, fast | 13 |
| `truck_loading` | Loading from cad_wl into cad_truck. T0 and rigid grain pool × materials | 7 |
| `motion` | Motion model that is not the base of the scene. T0 and the machine's default method, fast, with the ego camera. Currently the kinematic variant of cad_wl for digging, and the dynamic variants of cad_truck, cad_backhoe, cad_dozer and cad_backhoe20 in the site scene, and the multi-machine fleet_cad | 12 |
| `truck_loading_motion` | The same for loading (kinematic cad_wl) | 2 |
| `motion_mpm` | Motion model that is not the base of the scene × MPM particles. The machine's `mpm_region`, `mpm_cut`, `mpm_coarse`, fast, with the ego camera. Kinematic cad_wl for digging, and dynamic cad_truck, cad_backhoe, cad_dozer in the site scene and the multi-machine fleet_cad | 14 |
| `cell` | T0 height field grid of 0.1, 0.2, 0.3 m (`--cell`). T0 only (`--grains 0`), the scene's base motion model, fast, with the ego camera. Digging, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, multi-machine | 18 |
| `truck_loading_cell` | The same for loading | 3 |
| `cell_motion` | The three grids of `cell` with the motion model that is not the base of the scene (kinematic for digging, dynamic for cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and the multi-machine demo) | 18 |
| `truck_loading_cell_motion` | The same for loading (kinematic) | 3 |

## Machine motion model axis

- Every machine has a dynamic (`--motion dynamic`) and a kinematic (`--motion kinematic`) variant. The default of every script is dynamic. The base of a scene in the manifest is dynamic for digging and truck loading, and kinematic for the site scene (`run_site.py`: cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) and the multi-machine demo (`[scripts.*].motion`). The manifest keys were `[dynamics.physical|kinematic]`, `[scripts.*].dynamics` and `[[unsupported_dynamics]]` before contract 0.4.0; the old keys are still read (both spellings of one key are an error).
- The arguments of every cell name `--motion <variant>`. Cells of the base variant do not put the variant in the id. Cells of the other variant append `_<id_suffix>` to the id (example `cad_wl_pool_kinematic_fast_ego`, `truck_loading_cad_wl_t0_kinematic_fast_ego`). The suffix of the dynamic variant stays `physical` (`cad_backhoe_pool_physical_fast_ego`), because cell ids key the recordings.
- They are recorded only at fast with the ego camera, with T0 and the machine's default method, and with the MPM methods (`mpm_region`, `mpm_cut`, `mpm_coarse`). Other qualities, materials and conditions use only the base variant.
- Runs are matched to cells by `motion` in report.json (runs before contract 0.4.0: `dynamics`, where `physical` means `dynamic`; recorded `--dynamics physical` arguments count as `--motion dynamic`). A run without either key (older runs) is treated as the base of the scene.
- The dynamic variants are cad_truck, cad_backhoe, cad_dozer and cad_backhoe20 in the site scene, and the multi-machine fleet_cad (`fleet_cad_t0_physical_fast_ego`, `fleet_cad_pool_physical_fast_ego`). Currently every machine type has both variants, so there are no `[[unsupported_motion]]` rules (if there were a rule, the table would show 「— 非対応」 ("— not supported") and the reason). An `[[unsupported_motion]]` rule can contain `methods` to narrow the methods (such a rule applies only to the cells and rows of those methods).
- GALLERY.md contains the table 「機械の運動モデル：動力学的と運動学的」 ("Motion model: dynamic and kinematic") (scene × machine × method, columns are variants) and a fourth table of the status of method × machine (columns are variants). The three tables for method, quality and front camera count only runs of the base variant. The list in DEMOS.md has a 「運動モデル」 ("motion model") column.
- The automatic check (`scripts/demo_checks.py`) marks a run whose work-procedure phase ended by timeout (`phase_timeouts` in report.json) as 「注意」 ("caution").
- With the contact monitor (`machine_contacts` in report.json, [contacts.md](contacts.md) §3), the automatic check marks a run in which the collision shape of a work tool entered the box of a dump truck part as NG for a depth over 0.05 m (`machine_contact_m`) and as 「注意」 ("caution") for a depth over 0. Conservative box overlaps alone (`box_overlap_ticks`) are not reported. A run of the dynamic variant in which a physical contact force occurred on the work tool (`machine_contacts.physics.ticks` > 0) is NG.

## T0 grid axis

`--cell` (m) of the four scripts changes the grid of the T0 height field. The scene default is 0.1 m (digging, loading, site) and 0.2 m (multi-machine), written in `[scripts.*].cell` of the manifest. The cells `[variants.cell01|cell02|cell03]` are recorded with `--cell` given explicitly even when it equals the default, and are matched by `cell` in `report.json`. Ordinary cells (without the grid axis) do not pick up runs with an explicit `--cell` or runs with a grid different from the scene default (runs from before `--cell` was added have no `cell`, so they are picked up). The GALLERY.md table 「T0 の格子の大きさ」 ("T0 grid size") shows them in separate dynamic and kinematic rows, next to the RTF of each run.

## Deciding whether a video is outdated

The recording time is taken from the run's report.json (`provenance.recorded_at`). For old runs without that record, the modification time of report.json is used (`scripts/video_milestones.py`). Git history is not consulted: a run has a stage when it was recorded at or after the stage's `date`.

A cell is outdated (🟡) if either of the following applies.
- The recording is older than a stage (its `date`) that affects the cell. The effect is decided by machines, methods, qualities and scenes in `affects`; an item that is not written applies to everything.
- The recorded arguments (`provenance.argv` in report.json) differ from the current arguments in the manifest.

After merging a change that alters the appearance, add one `[[milestone]]` with its `date` and `affects`. For example,
a milestone that makes the rigid grain pool the default for the wheel loader has `machines = ["@wl"], methods = ["pool"]`, so only
the wheel loader pool cells become outdated. T0, particles, the `@site` machines (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) and the multi-machine demo are not re-recorded.

## Usage

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py status          # all cells: ✅ / 🟡 (reason) / ❌
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --dry-run  # what will be recorded and a time estimate
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record            # record missing and outdated ones → GALLERY.md, DEMOS.md
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --ids cad_wl_pool_fast_ego --force
```

- Recording is done one video at a time (rendering shares the GPU). When a GPU lock is needed, give `--wrapper <lock script>`; it is put in front of each command.
- The output goes to `outputs/videos/demos/<cell id>/`. The previous recording is moved to `outputs/videos/previous_demos/<id>_<time>/`. With `--root <dir>` (before the sub-command) both go under that folder instead (`<dir>/demos/`, `<dir>/previous_demos/`), the same tree `status` reads.
- After recording, report.json is classified again to check that it matches the cell. If it does not match, it is reported as a failure, and videos with a wrong label are not kept.
- The time estimate is the previous `wall_s` plus 30 s for scene building and writing. It is an estimate, not a measurement.

## When to record

Videos are not recorded after every fix. At a good break point, check `status` and `record` all 🟡 and ❌ together.

## YouTube video

On YouTube, a single video that joins the representatives of [gallery.md](gallery.md) (the entries in `configs/demos/gallery.toml`) is published. Joining all cells (238) would take several hours, so they are not published. All conditions are shown on this page and in the GALLERY.md tables.

`scripts/make_youtube_reel.py` creates it. Nothing is re-recorded: from the latest recording of each entry's cell (same decision as `demos.py status`), the footage of the same camera as the GIF in gallery.toml is cut out.

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --dry-run      # structure and chapters only
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py                # outputs/youtube/reel.mp4
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --ids cad_wl_pool_fast_ego cad_dozer_pool_fast_ego --res 1280x720 --out /tmp/reel/reel.mp4
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --update-toml  # start times in youtube.toml from reel.json
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --texts-only --repository https://github.com/<owner>/coaria  # description.md etc. only, the video is kept
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py                     # update the links in gallery.md
```

- Description: `description.md` names the recording dates, the environment and the genesis-world version; the commit ids of the runs stay in `reel.json` only. The links block appears only when `[reel].repository` in gallery.toml or `--repository` is set (`make_youtube_series.py` likewise takes `[series].repository` or `--repository`, and `--texts-only`).
- Structure: first a title card (4 s), a section heading for each section (2 s), then the clip of each entry (18 s by default, no audio). The default is 1920×1080, 20 fps (same as the cameras), libx264. `--encoder h264_nvenc`, `--fps`, `--res`, and `--corner` (the corner for the overlay) can be chosen. The source footage is scaled up keeping its aspect ratio, and the rest is filled with black.
- Range to cut out: the entry's `reel_start_s` and `reel_duration_s` (in gallery.toml; when omitted, the GIF's `start_s` and `[reel].duration_s`). When the footage is short, the start is moved earlier; if it is still shorter than 10 s, the last frame is frozen to make 10 s (each YouTube chapter must be at least 10 s).
- Corner overlay (default top left, a semi-transparent box. Per entry, `reel_box` can choose `tl`, `tr`, `bl`, `br` or `above`. `above` shrinks the footage and places the box in a band left free above it. It is used for `telemetry_overview`, whose four corners contain text and figures from the source footage):
  1. Title: the scene and entry title (the Japanese entry title from gallery.toml, same as the Japanese gallery, gallery.ja.md). Example 「掘削: ホイールローダー cad_wl・剛体粒プール」 ("Digging: wheel loader cad_wl, rigid grain pool")
  2. Conditions: soil method, image quality, dynamic or kinematic (「（既定）」 ("(default)") if it is dynamic, the default of the scripts), and the number, resolution and rate of the cameras recorded
  3. The RTF of that recording (`rtf` in report.json), the measurement environment (`[reel].environment`), the Genesis compute device (`device` in report.json; example 「Genesis は CPU」 ("Genesis on CPU")), and the recording date
  4. The note 「シミュレーション時刻で等倍再生（RTF は計算の速さで、再生速度ではない）」 ("Played at 1x in simulation time (RTF is the computation speed, not the playback speed)")
- Files written (in the same folder as `--out`): `chapters.txt` (YouTube chapters; checks that the first is 0:00 and each is at least 10 s), `description.md` (a draft of the description: chapters, how to read the conditions, measurement environment, a blank for the repository link; warns if it exceeds 5000 characters), `reel.json` (per entry: start time in the video, cell, recording folder, RTF, recording code).
- Entries without a recording, entries without footage, and entries whose recording folder or report.json mentions a model not in the code (`legacy_*`) or a local model (`local_*`) get a WARNING and are skipped, with a list at the end. Outdated recordings (🟡 in `demos.py status`) are used, but the reason is shown in the structure list. For the multi-machine telemetry entry, if `telemetry_overview.mp4` is missing, the overview footage (without overlay) is used instead and how to make it is shown.
- Japanese font: `--font`, otherwise the environment variable `COARIA_REEL_FONT`, otherwise it searches in this order for Noto CJK (Linux) or BIZ UD Gothic, Meiryo or Yu Gothic in `/mnt/c/Windows/Fonts` (WSL). The font is only read at render time and is not put in the repository.
- The video and the written files are in `outputs/youtube/` (not tracked by git). Upload is done by hand.

**About RTF**

- The video plays at 1x in simulation time. RTF is the computation speed (simulation time ÷ real time), not the playback speed of the video. This is written in both the overlay and the description.
- The RTF shown is the value from recordings re-made with the code at the time of publication. RTF changes with the code (example: the numba CPU kernels). Videos made from old recordings are for trial only and are not published.

**Links in gallery.md**

`configs/demos/youtube.toml` holds the `url` of the single video (and an optional `title`) and the start time of each entry in `[start]` (seconds). The steps are: make the video → upload it → write `url` → `--update-toml` (writes `[start]` from the reel.json of the same output that was uploaded) → `make_gallery.py`. Each entry in gallery.md becomes a link with `t=<seconds>s` appended to `url` (the start of that entry's chapter). Entries for which `url` is empty or which are not in `[start]` show "Video in preparation" (「動画 準備中」 in gallery.ja.md).

**The series (one video per task)**

Besides the reel, `scripts/make_youtube_series.py` makes a series of six videos (dig, truck_loading, backhoe, dozer, dump_truck, fleet), one per task, in which every cell of the task is shown side by side in tiles (settings: `configs/demos/youtube_series.toml`). After uploading a video, paste its URL into the `url` key of that video's `[[video]]` in `youtube_series.toml` (empty = not uploaded yet; only YouTube video URLs are accepted). `scripts/make_gallery.py` then lists the series videos with their links in the section "Series: all conditions per task" at the end of gallery.md (「動画 準備中」 / "Video in preparation" while `url` is empty). The descriptions are written without re-encoding:

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_series.py --texts-only --repository https://github.com/<owner>/coaria  # chapters.txt, description.md, series.json
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py                     # update the series links in gallery.md
```
