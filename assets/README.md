# Assets

English | [日本語](README.ja.md)

Only `models/`, this file and its Japanese version (`README.ja.md`) are tracked. `.gitignore`
ignores everything else under `assets/`, so local-only descriptions can sit next to the tracked
ones without being committed.

## Contents

<!-- toc:start -->
- [`models/` — tracked, Apache-2.0](#models--tracked-apache-20)
- [Local-only descriptions — never committed](#local-only-descriptions--never-committed)
<!-- toc:end -->

## `models/` — tracked, Apache-2.0

These are fictional machines made for simulation demos; they do not represent any real product.
Their dimensions, masses, inertias, joint limits and other parameters are approximate or assumed
values (see [Machine models](../README.md#machine-models) in the README).

Fictional construction machines written for this project as CAD exports, one ROS-style description package
each (`<package>/urdf/*.urdf`, `<package>/meshes/*.stl`; 82 files, about 190 MB). They are
distributed under the same Apache License 2.0 as the rest of COARIA (see `LICENSE` and `NOTICE`
at the repository root).

| package | machine | COARIA name |
|---|---|---|
| `wheel_loader_description` | wheel loader (about 20 t) | `cad_wl` |
| `backhoe_description` | backhoe / mini excavator (about 3.9 t) | `cad_backhoe` |
| `backhoe20_description` | backhoe / hydraulic excavator (20 t class, 19.5 t in the model) | `cad_backhoe20` |
| `bulldozer_description` | bulldozer (URDF robot name and package `robot`) | `cad_dozer` |
| `dump_truck_description` | 3-axle dump truck (10 t class) | `cad_truck` |
| `belt_conveyor_description` | belt conveyor with feed hopper (static) | `cad_conveyor` |

The packages are used unchanged except one path fix and the backhoe20 changes below: the wheel loader URDF referred to its meshes
as `package://wheel_loader_description/urdf/`; the meshes were moved to `meshes/` and the URIs
changed accordingly. `backhoe20_description` was made for this project like the other models and exported from CAD as
MJCF (MuJoCo XML). It is kept in
`mjcf/excavator.xml` for provenance (changed in `meshdir`, the mesh file names, now
`backhoe20-*.stl`, and the upper-structure inertia below), and `urdf/backhoe20.urdf` is generated from it by `scripts/mjcf_to_urdf.py`
(`--check` compares with the committed file).
Six of its cylinder meshes were edited after the export to close the gap between rod and barrel
(the four rods made longer at their inner end, the two boom barrels 0.06 m longer at the mouth;
visual only) by `scripts/fix_backhoe20_cylinders.py`, which refuses a mesh that is not the original export
(SHA-256); `--check` verifies that the committed meshes are the edited ones.
The MJCF's `upper_structure` inertia was also replaced: the export computed it from the whole
mesh at one uniform density; `scripts/fix_backhoe20_mass.py` splits the same 8,200 kg over the
counterweight, engine room, deck, cab and tank box (assumed part masses) and writes the resulting
centre of mass and inertia (`--check` verifies it); the URDF is regenerated from the MJCF.
`coaria.robots.cad_models` writes simulator copies (normalised frames, decimated meshes) to
`outputs/cache/cad_models/`; see docs/algorithms.md §10.

## Local-only descriptions — never committed

Tracked code knows none of them by name. Their names (prefix `local_`), folders, file names and
the numbers COARIA uses for them are written in the
gitignored local manifest `configs/local/local_models.toml` (or the file named by
`$COARIA_LOCAL_MODELS`; module `coaria.local_models`; placeholder example
`configs/local_models.example.toml`; details in `docs/machine_io.md` §11). An entry is used only
when the manifest lists it, its values are valid and its folder exists. Every entry is treated as
a model that is not distributed. Without a manifest, the related tests skip.

- They go in `assets/<name>` (default `assets/local`). In Docker, the environment variable
  `COARIA_LOCAL_ASSETS` names this folder.
- The ROS 2 bridges and the machine I/O layer refuse them unless `COARIA_ALLOW_PRIVATE_MODELS=1`
  is set (`coaria.private_models`).
- Never commit them, or images and data made with them.
- The general way to bring your own machine is a machine package kept outside the repository
  ([docs/extending/tutorial_own_machine.md](../docs/extending/tutorial_own_machine.md)).

Put any other CAD, textures, calibration or site data here (ignored) or in an external directory.
Commit only material you have the right to redistribute under Apache-2.0.
