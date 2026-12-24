# TerrainCore

English | [日本語](README.ja.md)

T0 implemented in `heightfield.py` (NumPy only): heightfield ledger, bucket envelope cutting,
attitude-dependent capacity, push-ahead, spill/dump, angle-of-repose relaxation, provisional
reaction force. See docs/algorithms.md §1. Materials `soil`, `crushed_stone` and
`coarse_rock` have illustrative, uncalibrated parameters.
`vessel.py`: load in a dump truck bed (small heightfield in the bed frame).
`protocol.py`: `TerrainModel` (the members the backends use; a replacement terrain must provide
them), `ledger_errors` (invariant checks for tests), `validate_material` / `register_material`.
T1: the rigid grain pool of the Genesis wheel-loader backend (`backends/genesis_wl.GrainPool`,
ledgered in `dynamic_volume`) is the default dynamic layer for every material with a
`Material.grain` (`GrainSpec`: size, porosity, friction, shape, cohesion);
`grain_pool=0` is the T0-only opt-out. The machines of the site scene (`genesis_site.SITE_POOL_MACHINES`)
and the fleet (`genesis_fleet`, one pool shared by both tools) use the same pool. `grain_cohesion.py`:
cohesion and viscous damping between grains (pure NumPy; Genesis rigid bodies have none).
`display_stone_diameter` is only for the display stones (coarse_rock). Local MPM / PBD patches are the
experimental opt-in (`backends/genesis_granular.py`), not a TerrainCore part.
How to add materials or terrain algorithms: docs/extending/materials.md,
docs/extending/terrain_algorithms.md.
