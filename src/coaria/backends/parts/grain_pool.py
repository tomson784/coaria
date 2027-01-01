"""Rigid grain pool (T1) shared by every scene: `GrainPool`, the pool-size rules and
`EntityVisibility` (draw only the active grains).

Genesis is imported only inside `GrainPool.__init__`; the pool-size rules and the draws need
NumPy only.
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from coaria.backends.parts.link_wrenches import add_wrenches, apply_wrenches
from coaria.backends.parts.scene_reads import links_ang, links_pos, links_vel
from coaria.backends.parts.util import _write_atomic
from coaria.terrain.grain_cohesion import cohesion_wrench, equivalent_radius
from coaria.terrain.heightfield import BucketGeometry, BucketPose


def pool_spheres(pool):
    """LiDAR objects of a GrainPool: its active grains as spheres of the
    volume-equivalent radius at their link positions (one read of the active positions)."""
    from coaria.rendering.lidar_objects import LidarObjects, spheres
    idx = np.flatnonzero(pool.active)
    if len(idx) == 0:
        return LidarObjects()
    pos = links_pos(pool.be.scene.sim.rigid_solver, pool.links[idx])
    return spheres(pos.reshape(-1, 3), np.asarray(pool.r_eq)[idx], names=("rock",) * len(idx))


def grain_settle_mask(in_bucket: np.ndarray, rel_v: np.ndarray, age: np.ndarray,
                     t_in: np.ndarray, n_free: int, settle_time: float) -> np.ndarray:
    """Which rigid rocks merge into the bucket payload (GrainPool.update).

    A rock that has stayed inside the bucket for ``settle_time`` merges whatever its motion
    (rocks in a moving, crowding bucket keep tumbling against each other and rarely calm
    down). The earlier rule stays as an extra path: calm relative to the bucket and old
    (> 4 s) or the pool nearly empty (< 10 free).
    """
    calm = (rel_v < 0.5) & ((age > 4.0) | (n_free < 10)) & (age > 1.0)
    return in_bucket & (calm | (t_in >= settle_time))


def _inside_profile(pb: np.ndarray, geom: BucketGeometry, margin: float = 0.0) -> np.ndarray:
    """Points (N,3) in bucket frame inside the extruded profile."""
    prof = np.asarray(geom.profile_xz)
    ok = np.abs(pb[:, 1]) <= geom.width / 2 - margin
    for k in range(len(prof)):
        a, b = prof[k], prof[(k + 1) % len(prof)]
        nx_, nz_ = -(b[1] - a[1]), b[0] - a[0]
        ok &= (pb[:, 0] - a[0]) * nx_ + (pb[:, 2] - a[1]) * nz_ >= -margin * np.hypot(nx_, nz_)
    return ok


class EntityVisibility:
    """Show / hide rigid entities in the rasterizer camera images (display only, physics unchanged).

    Genesis 1.5.0 has no public API for this. It relies on internals checked against 1.5.0:
    the visual geoms of the rigid solver are drawn as one StaticMeshBatch with one pyrender node
    per visual geom, in visual-geom order. With the rasterizer set up by `render_setup`
    (`prim_cull` installed) a hidden geom keeps its place in the renderer's table with a draw
    count of zero; otherwise pyrender skips a mesh whose `is_visible` is False once the scene's
    mesh list is rebuilt (`_meshes_updated`). If the internals are not found, `apply` returns
    False and everything stays drawn.
    """

    def __init__(self, scene, entities) -> None:
        self.scene, self.solver = scene, entities[0].solver
        self.vgeoms = [[g.idx for g in e.vgeoms] for e in entities]
        self.shown: np.ndarray | None = None  # last applied mask, None = all drawn (Genesis default)
        self.disabled = False

    def _nodes(self):
        solver = self.solver
        n = len(solver.vgeoms)
        for shape, sn in self.scene.visualizer.context._shapes_nodes.items():
            if (type(shape).__name__ == "StaticMeshBatch" and solver in shape.invalidated_by
                    and len(sn.nodes) == n and any(x is not None for x in sn.nodes)):
                return sn.nodes
        return None

    def apply(self, mask) -> bool:
        mask = np.asarray(mask, bool)
        if self.disabled:
            return False
        if self.shown is not None and np.array_equal(mask, self.shown):
            return True
        try:
            nodes = self._nodes()
            if nodes is None:  # nodes are made at the first render
                return False
            ctx = self.scene.visualizer.context
            from coaria.backends import prim_cull
            if prim_cull.installed():
                # draw count zero for the hidden rocks: no rebuild of the renderer's table
                prim_cull.set_hidden(ctx.jit, [
                    prim for i, show in enumerate(mask) if not show for g in self.vgeoms[i]
                    if nodes[g] is not None for prim in nodes[g].mesh.primitives])
            else:
                for i, show in enumerate(mask):
                    if self.shown is None or show != self.shown[i]:
                        for g in self.vgeoms[i]:
                            if nodes[g] is not None:
                                nodes[g].mesh.is_visible = bool(show)
                ctx._scene._meshes_updated = True  # rebuild the drawn mesh list
                ctx._scene.bump_revision()
        except (AttributeError, IndexError, TypeError):  # other Genesis versions
            self.disabled = True
            return False
        self.shown = mask.copy()
        return True


def opening_inward(geom: BucketGeometry) -> tuple[np.ndarray, float]:
    """Unit normal (x, z) of a bucket opening (edge -> lip chord) pointing into the bucket (to
    the mean of the profile vertices), and the bucket depth along it (farthest vertex)."""
    p = np.asarray(geom.profile_xz, float)
    e, lip = np.asarray(geom.edge_xz, float), np.asarray(geom.lip_xz, float)
    d = lip - e
    n = np.array([d[1], -d[0]]) / max(float(np.hypot(*d)), 1e-9)
    mid = (e + lip) / 2
    if np.dot(p.mean(0) - mid, n) < 0:
        n = -n
    return n, float(np.max((p - mid) @ n))


GRAIN_SHAPES_IN_POOL = 6  # distinct meshes per pool (grain i uses shape i % 6)
DEFAULT_GRAIN_POOL = 60  # pool size when GenesisWLConfig.grain_pool is None


def grain_pool_draws(grain, n: int, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Radii and colour shades of a pool of `n` grains (GrainPool), without a scene.

    The draws are those of the earlier coarse-rock pool: rng(seed + 11), radius first,
    then the shade, so coarse_rock keeps the same rocks bit for bit."""
    rng = np.random.default_rng(seed + 11)
    d0, d1 = grain.diameter
    radius = rng.uniform(d0 / 2, d1 / 2, n)
    shade = rng.uniform(0.75, 1.1, n)
    return radius, shade


def grain_unit_solids(shape: str, n_shapes: int = GRAIN_SHAPES_IN_POOL) -> np.ndarray:
    """Solid (hull) volume of each pool mesh at unit radius (needs trimesh, not Genesis)."""
    from coaria.backends.scene_assets import grain_mesh
    return np.array([float(grain_mesh(shape, 100 + k).volume) for k in range(n_shapes)])


def resolve_grain_pool(cfg, material) -> int:
    """Pool size of the rigid grain layer: None = DEFAULT_GRAIN_POOL when the material
    has a GrainSpec and no particle patch is configured, else 0; 0 = T0 only; N = N grains."""
    return resolve_pool_size(cfg.grain_pool, material, cfg.granular != "t0")


def resolve_pool_size(n: int | None, material, particles: bool,
                      rocky_with_particles_ok: bool = True) -> int:
    """`resolve_grain_pool` for any host (genesis_wl, genesis_fleet): `n` the configured pool size
    (None = auto), `particles` whether a particle layer is configured. genesis_wl rejects a
    coarse_rock material with particles elsewhere (`_init_granular`, `rocky_with_particles_ok`);
    the fleet passes False (no pool together with particles, whatever the material)."""
    if n is None:
        return DEFAULT_GRAIN_POOL if material.grain is not None and not particles else 0
    n = int(n)
    if n < 0:
        raise ValueError("grain_pool must be >= 0 (None = material default)")
    if n and material.grain is None:
        raise ValueError(f"material {material.name!r} has no GrainSpec: grain_pool must be 0 or "
                         "None (docs/extending/materials.md)")
    if n and particles and (material.display_stone_diameter is None or not rocky_with_particles_ok):
        raise ValueError("a rigid grain pool cannot be combined with a particle patch: "
                         "set grain_pool=0 or None")
    return n


def new_pool_stats() -> dict[str, int]:
    """GrainPool.stats counters: spawned grains and where they went (to_ground: deposited on the
    terrain, incl. the lost ones; to_vessel: truck bed; to_payload: settled in the bucket)."""
    return {"spawned": 0, "to_ground": 0, "to_payload": 0, "to_vessel": 0,
            "lost_fell": 0, "lost_age": 0}


class EntityWeight:
    """Switches the weight of the rigid `entities` of a built scene on and off. Genesis takes the
    gravity compensation of a body only when it is added; this writes the array that the solver
    reads it from in every step (`dyn_info.entities.gravity_compensation`, not a public API of
    Genesis)."""

    def __init__(self, solver, entities) -> None:
        order = {id(e): k for k, e in enumerate(solver.entities)}
        self._rows = np.array([order[id(e)] for e in entities])
        self._field = solver.dyn_info.entities.gravity_compensation
        self._values = self._field.to_numpy()

    def set(self, idx, heavy) -> None:
        """`heavy`: for each of the entities `idx`, whether it has weight."""
        new = np.where(heavy, 0.0, 1.0)
        rows = self._rows[idx]
        if np.any(self._values[rows] != new):
            self._values[rows] = new
            self._field.from_numpy(self._values)


PARK_HEIGHT = 5.0  # m above the ground


class GrainPool:
    """Bounded pool of rigid grains (T1): rocks, crushed-stone grains or soil
    clods after the material's `GrainSpec`. Parked grains wait far outside the site, out of view,
    weightless and at rest in the air: they touch nothing, so the contact solver has no work with
    them.
    References: docs/references.md [1] [2] [6] (AGX Terrain dynamic mass, OperaSim-PhysX grains;
    thresholds are COARIA's).

    Host (`backend`): `cfg` (out_dir, seed, physics_hz, grain_* parameters, hide_parked_grains,
    grain_cohesion), `material`, `scene`, `terrain` and `_tick` (`scene_grains.SceneGrains`, or
    the render worker's _RockShim for display only). `vessel_sink`: optional
    callable(world pos (3,), bulk volume) -> bool, offered before the terrain every grain that
    came to rest or landed outside the bucket (a truck bed takes the grains that came to rest
    in it).

    Several tools: every grain has an owner tool (`owner`: the
    pool's `current_owner` when it spawned; the host calls `set_owner` before each tool's
    terrain tick; always 0 in genesis_wl). The spawn-rate remainder (`_rate_acc`) and the
    in-bucket count (`in_bucket_count`) are those of the current owner (the others wait in
    `_saved`), `update_tools` tests each grain against its owner's bucket, and
    `payload_sink(owner, volume)` (None: the terrain's `payload_volume`, genesis_wl) takes the
    grains that settled in a bucket.
    `generic_opening`: place spawned grains along the inward normal of the bucket opening
    (`opening_inward`, any tool frame: a backhoe bucket opens along other axes) instead of the
    wheel-loader rule (-x / +x of the bucket frame, kept bit for bit for genesis_wl).
    `conaffinity`: contact mask of the grain geoms (None = Genesis default 0xFFFF; the fleet adds
    the bit of the MeshSet tool proxies, genesis_tool_proxy.PROXY_MASK)."""

    def __init__(self, backend, n: int,
                 conaffinity: int | None = None) -> None:
        import genesis as gs

        from coaria.backends.scene_assets import grain_mesh
        self.be = backend
        mat = backend.material
        grain = mat.grain
        if grain is None:
            raise ValueError(f"material {mat.name!r} has no GrainSpec (no rigid pool)")
        self.grain = grain
        self.radius, shade = grain_pool_draws(grain, n, backend.cfg.seed)
        self.n = n
        out = Path(backend.cfg.out_dir) / "rocks"
        out.mkdir(parents=True, exist_ok=True)
        n_shapes = GRAIN_SHAPES_IN_POOL
        prefix = "rock" if grain.shape == "angular" else grain.shape
        files, unit = [], np.zeros(n_shapes)
        for k in range(n_shapes):
            p = out / f"{prefix}_{k}.obj"
            mesh = grain_mesh(grain.shape, 100 + k)
            unit[k] = float(mesh.volume)
            # parallel jobs share out_dir: write atomically and only when the content differs,
            # so no process reads a half-written mesh
            _write_atomic(p, mesh.export(file_type="obj"))
            files.append(p)
        self.park = np.stack([np.full(n, -130.0) + (np.arange(n) % 20) * 0.7,
                              -8.0 + (np.arange(n) // 20) * 0.7, self.radius + PARK_HEIGHT], 1)
        self.entities = []
        rho = grain.rigid_density(mat.density)
        mask = {} if conaffinity is None else {"conaffinity": int(conaffinity)}
        for i in range(n):
            col = tuple(float(c) for c in np.clip(np.asarray(mat.color) * shade[i], 0, 1))
            self.entities.append(backend.scene.add_entity(
                gs.morphs.Mesh(file=str(files[i % n_shapes]), scale=float(self.radius[i]),
                               pos=tuple(self.park[i]), convexify=True, **mask),
                material=gs.materials.Rigid(rho=rho, friction=grain.friction),
                surface=gs.surfaces.Rough(color=col)))
        # bulk volume represented by each grain (GrainSpec.bulk_volume; coarse_rock: the
        # legacy approximation 0.55 x sphere / (1 - porosity))
        self.vol = grain.bulk_volume(self.radius, unit[np.arange(n) % n_shapes])
        # rigid mass of each grain (hull volume x rho) for the stats: equals the ledger mass
        # rho_bulk x vol unless GrainSpec.rho overrides the density (coarse_rock)
        self.rigid_mass = rho * unit[np.arange(n) % n_shapes] * self.radius ** 3
        # cohesion / viscous damping between grains (GrainSpec, scaled by cfg.grain_cohesion)
        k = float(backend.cfg.grain_cohesion)
        if k < 0:
            raise ValueError("grain_cohesion must be >= 0")
        self.cohesion = k * grain.cohesion
        self.viscous_damping = k * grain.viscous_damping
        self.cohesive = self.cohesion > 0 or self.viscous_damping > 0
        self.r_eq = equivalent_radius(self.radius, unit[np.arange(n) % n_shapes])
        self.cohesion_wall_s = 0.0  # wall time of apply_cohesion (readback + forces) [s]
        self.active = np.zeros(n, bool)
        self.t_spawn = np.zeros(n)
        self.t_rest = np.zeros(n)
        self.t_in = np.zeros(n)  # time continuously inside the bucket profile [s]
        self.in_bucket_count = 0
        self._rate_acc = 0.0
        self.owner = np.zeros(n, int)  # tool that spawned the grain (current_owner)
        self.current_owner = 0
        self._saved: dict[int, tuple[float, int]] = {}  # other owners: (_rate_acc, count)
        self.vessel_sink = None
        self.payload_sink = None
        self.generic_opening = False
        self.stats = new_pool_stats()
        self.owner_stats: dict[int, dict[str, int]] = {}
        self.defer = False  # True while the backend prepares the next tick (see _set)
        self._pending: list[tuple] = []

    def post_build(self) -> None:
        self.links = np.array([e.base_link.idx for e in self.entities])
        self.visibility = EntityVisibility(self.be.scene, self.entities) \
            if self.be.cfg.hide_parked_grains else None
        self.dofs = np.concatenate([np.arange(e.dof_start, e.dof_start + 6)
                                    for e in self.entities])
        self.qs = np.array([np.arange(e.q_start, e.q_start + 7) for e in self.entities])
        self.weight = EntityWeight(self.be.scene.sim.rigid_solver, self.entities)
        self.reset()

    def reset(self) -> None:
        """Back to the state right after the build: every grain parked, and all per-episode
        state cleared, so that a reset / reconnect reproduces the first run bit for bit. The
        spawn-rate accumulator was not cleared before: its remainder (0.2 grain after a dig
        on the pile with the removed generated loader) shifted the first spawn of the next episode (curl phase 4.80 ->
        4.82 s). The stats count one episode (run_dig / run_truck_loading run
        one). cohesion_wall_s is wall-time profiling (like the backend's timing) and is kept."""
        self.active[:] = False
        self.t_spawn[:] = 0.0
        self.t_rest[:] = 0.0
        self.t_in[:] = 0.0
        self.owner[:] = 0
        self.current_owner = 0
        self._saved = {}
        self.in_bucket_count = 0
        self.in_bucket_volume = 0.0
        self._rate_acc = 0.0
        self.stats = new_pool_stats()
        self.owner_stats = {}
        self.defer = False
        self._pending = []  # placements of a dropped prepared tick
        self._set(np.arange(self.n), self.park, np.zeros((self.n, 3)))

    # single-tool defaults (also for pools assembled without __init__ in the tests)
    current_owner = 0
    owner = None
    owner_stats = None
    payload_sink = None
    generic_opening = False

    def set_owner(self, owner: int) -> None:
        """Make `owner` the tool that spawns the next grains: its spawn-rate remainder and
        in-bucket count become `_rate_acc` / `in_bucket_count` (several tools: genesis_fleet)."""
        owner = int(owner)
        if owner == self.current_owner:
            return
        saved = self.__dict__.setdefault("_saved", {})
        saved[self.current_owner] = (self._rate_acc, self.in_bucket_count)
        self.current_owner = owner
        self._rate_acc, self.in_bucket_count = saved.pop(owner, (0.0, 0))

    def _set_count(self, owner: int, count: int) -> None:
        if owner == self.current_owner:
            self.in_bucket_count = count
        else:
            saved = self.__dict__.setdefault("_saved", {})
            saved[owner] = (saved.get(owner, (0.0, 0))[0], count)

    def _owner_count(self, owner: int, key: str, k: int) -> None:
        if self.owner_stats is not None:
            st = self.owner_stats.setdefault(owner, {"spawned": 0, "to_payload": 0})
            st[key] += k

    def show_active(self) -> bool:
        """Before a camera render: draw only the active (flying / in-bucket) rocks. Whether the
        others are hidden now."""
        return self.visibility is not None and self.visibility.apply(self.active)

    def _set(self, idx, pos, vel) -> None:
        """Place grains `idx` at `pos` with linear velocity `vel` (random orientation and spin,
        drawn from the current tick). A grain placed at its parking position (`park`) stays there:
        no weight, no motion. While `defer` is set (`prepare_next_tick`), the values
        are drawn now but written to the solver only by `flush`: `step` calls it after the
        command part, so the solver sees the writes in the same order as without a prepared
        tick (writing them before the command changed the dig)."""
        if len(idx) == 0:
            return
        idx = np.asarray(idx)
        rng = np.random.default_rng(int(self.be._tick) + len(idx))
        q = rng.normal(size=(len(idx), 4))
        q /= np.linalg.norm(q, axis=1, keepdims=True)
        v = np.zeros((len(idx), 6))
        v[:, :3] = vel
        v[:, 3:] = rng.normal(0, 2.0, (len(idx), 3))
        parked = np.all(np.asarray(pos) == self.park[idx], axis=1)
        v[parked] = 0.0
        dofs = np.concatenate([np.arange(i * 6, i * 6 + 6) for i in idx])
        w = (idx, ~parked, np.hstack([pos, q]), self.dofs[dofs], v.reshape(-1))
        if self.defer:
            self._pending.append(w)
        else:
            self._write(*w)

    def _write(self, idx, heavy, pose, dofs, v) -> None:
        """`heavy`: which of the grains `idx` have weight; `pose`: position and quaternion."""
        solver = self.be.scene.sim.rigid_solver
        apply_wrenches(solver)  # with the poses before this write
        solver.check_errno()  # `set_qpos` clears the errors of the last step
        self.weight.set(idx, heavy)
        solver.set_qpos(pose.reshape(-1), self.qs[idx].reshape(-1))
        solver.set_dofs_velocity(v, dofs)

    def flush(self) -> None:
        """Write the grain placements deferred by `defer` (in their order)."""
        pending, self._pending = self._pending, []
        for w in pending:
            self._write(*w)

    def apply_cohesion(self, dt: float) -> None:
        """Bond forces between the active grains for the coming physics tick (cohesion and
        viscous damping, terrain/grain_cohesion.py), as external forces held over the tick."""
        idx = np.flatnonzero(self.active)
        if not self.cohesive or len(idx) < 2:
            return
        t0 = time.perf_counter()
        solver = self.be.scene.sim.rigid_solver
        links = self.links[idx]
        pos = links_pos(solver, links)
        vel = links_vel(solver, links)
        omega = links_ang(solver, links) if self.viscous_damping > 0 else None
        f, tau = cohesion_wrench(pos, vel, self.r_eq[idx], self.rigid_mass[idx], self.cohesion,
                                 self.grain.cohesion_range, self.viscous_damping, dt, omega)
        bonded = np.flatnonzero(np.abs(f).sum(1) + np.abs(tau).sum(1) > 0)
        if len(bonded):
            add_wrenches(solver, links[bonded], f[bonded], tau[bonded])
            apply_wrenches(solver)
        self.cohesion_wall_s += time.perf_counter() - t0

    @property
    def active_volume(self) -> float:
        return float(self.vol[self.active].sum())

    def _spawn(self, max_volume: float, max_count: int, positions_fn,
               count_in: bool = False) -> float:
        """Activate free grains (at most `max_volume`, `max_count`); `count_in`: they spawn inside
        the bucket opening (cut_sink) and count towards the owner's in-bucket cap now."""
        free = np.flatnonzero(~self.active)
        if len(free) == 0 or max_count <= 0:
            return 0.0
        cum = np.cumsum(self.vol[free])
        k = int(min(np.searchsorted(cum, max_volume, side="right"), max_count, len(free)))
        if k == 0:
            return 0.0
        idx = free[:k]
        pos, vel = positions_fn(idx)
        self._set(idx, pos, vel)
        self.active[idx] = True
        if self.owner is not None:
            self.owner[idx] = self.current_owner
        self._owner_count(self.current_owner, "spawned", k)
        now = self.be._tick / self.be.cfg.physics_hz
        self.t_spawn[idx] = now
        self.t_rest[idx] = 0.0
        self.t_in[idx] = 0.0
        taken = float(self.vol[idx].sum())
        self.be.terrain.dynamic_volume += taken
        self.stats["spawned"] += k
        if count_in:
            self.in_bucket_count += k
        return taken

    def cut_sink(self, dv: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Rocks tumble in over the cutting edge (taken from the cut volume)."""
        self._rate_acc += self.be.cfg.grain_spawn_rate / self.be.cfg.physics_hz
        n = int(self._rate_acc)
        if n == 0:
            return 0.0
        self._rate_acc -= n
        # bound the rigid rocks riding in the bucket; the rest of the cut stays heightfield
        # payload (the caller takes only the returned volume)
        n = min(n, self.be.cfg.grain_bucket_max - self.in_bucket_count)
        if n <= 0:
            return 0.0
        rng = np.random.default_rng(self.be._tick)
        e = np.asarray(geom.edge_xz)
        lip = np.asarray(geom.lip_xz)
        if self.generic_opening:
            return self._spawn(dv * self.be.cfg.grain_cut_fraction, n,
                               self._cut_positions_generic(rng, geom, pose), count_in=True)

        def positions(idx):
            m = len(idx)
            a = rng.uniform(0.05, 0.35, m)  # along the opening from the edge
            pxz = e + a[:, None] * (lip - e) + np.array([-0.25, 0.0])
            pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * (geom.width / 2 - 0.25),
                                  pxz[:, 1] + self.radius[idx]])
            pw = pb @ pose.rotation.T + pose.origin
            vin = pose.rotation @ np.array([-0.8, 0.0, 0.0])
            return pw, pose.velocity[None] * 0.8 + vin[None]
        before = self.stats["spawned"]
        taken = self._spawn(dv * self.be.cfg.grain_cut_fraction, n, positions)
        # cut_sink runs every physics tick, update() only at terrain_hz: count the new rocks
        # (spawned inside the opening) now so the ticks in between cannot exceed the cap
        self.in_bucket_count += self.stats["spawned"] - before
        return taken

    def _cut_positions_generic(self, rng, geom: BucketGeometry, pose: BucketPose):
        """cut_sink placement for any tool frame: along the opening (5-35 % from the edge),
        moved inward along the opening's normal by min(0.25 m, 0.3 x bucket depth) + radius
        (then towards the profile's mean vertex while the grain is not inside the profile),
        inward velocity 0.8 m/s (the wheel-loader rule with the bucket's own inward axis)."""
        e = np.asarray(geom.edge_xz, float)
        lip = np.asarray(geom.lip_xz, float)
        n_in, depth = opening_inward(geom)
        off = min(0.25, 0.3 * depth)
        spread = max(geom.width / 2 - 0.25, 0.15 * geom.width)

        centre = np.asarray(geom.profile_xz, float).mean(0)

        def positions(idx):
            m = len(idx)
            r = self.radius[idx]
            a = rng.uniform(0.05, 0.35, m)
            pxz = e + a[:, None] * (lip - e) + (off + r)[:, None] * n_in
            # a narrow bucket corner (backhoe teeth wedge): halve the way to the profile's
            # mean vertex until the grain (radius) is inside the profile
            for _ in range(6):
                q = np.column_stack([pxz[:, 0], np.zeros(m), pxz[:, 1]])
                # (_inside_profile: a negative margin shrinks the x-z profile; y is 0 here)
                out = ~_inside_profile(q, geom, margin=-r)
                if not out.any():
                    break
                pxz[out] = 0.5 * (pxz[out] + centre)
            pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * spread, pxz[:, 1]])
            pw = pb @ pose.rotation.T + pose.origin
            vin = pose.rotation @ np.array([0.8 * n_in[0], 0.0, 0.8 * n_in[1]])
            return pw, pose.velocity[None] * 0.8 + vin[None]
        return positions

    def spill_sink(self, out: float, geom: BucketGeometry, pose: BucketPose) -> float:
        """Rocks pour out of the opening while dumping / spilling."""
        rng = np.random.default_rng(self.be._tick + 7)
        e = np.asarray(geom.edge_xz)
        lip = np.asarray(geom.lip_xz)
        up = pose.rotation[2, :]  # world up in bucket frame
        low, high = (e, lip) if np.dot(e, [up[0], up[2]]) < np.dot(lip, [up[0], up[2]]) else (lip, e)
        if self.generic_opening:  # 0.2 m outside the opening, outward 0.8 m/s
            n_in, _ = opening_inward(geom)
            spread = max(geom.width / 2 - 0.25, 0.15 * geom.width)

            def positions_g(idx):
                m = len(idx)
                a = rng.uniform(0.0, 0.4, m)
                pxz = low + a[:, None] * (high - low) - 0.2 * n_in
                pb = np.column_stack([pxz[:, 0], rng.uniform(-1, 1, m) * spread, pxz[:, 1]])
                pw = pb @ pose.rotation.T + pose.origin
                vout = pose.rotation @ np.array([-0.8 * n_in[0], 0.0, -0.8 * n_in[1]])
                return pw, pose.velocity[None] + vout[None]
            return self._spawn(out, 4, positions_g)

        def positions(idx):
            m = len(idx)
            a = rng.uniform(0.0, 0.4, m)
            pxz = low + a[:, None] * (high - low)
            pb = np.column_stack([pxz[:, 0] + 0.2, rng.uniform(-1, 1, m) * (geom.width / 2 - 0.25),
                                  pxz[:, 1]])
            pw = pb @ pose.rotation.T + pose.origin
            vout = pose.rotation @ np.array([0.8, 0.0, 0.0])
            return pw, pose.velocity[None] + vout[None]
        return self._spawn(out, 4, positions)

    def update(self, geom: BucketGeometry, pose: BucketPose, dt: float) -> None:
        """Merge rocks back into the heightfield (landed on the pile / at rest) or the payload
        (one tool, owner 0: genesis_wl)."""
        self.update_tools({0: (geom, pose)}, dt)

    def update_tools(self, tools: dict, dt: float) -> None:
        """`update` with several tools: `tools` owner -> (geometry, pose); each grain is tested
        against its owner's bucket (a grain whose owner is missing is outside any bucket)."""
        idx = np.flatnonzero(self.active)
        if len(idx) == 0:
            return
        solver = self.be.scene.sim.rigid_solver
        pos = links_pos(solver, self.links[idx])
        vel = links_vel(solver, self.links[idx])
        t = self.be.terrain
        now = self.be._tick / self.be.cfg.physics_hz
        r = self.radius[idx]
        h = t.heights_at(pos[:, 0], pos[:, 1])
        own = self.owner[idx] if self.owner is not None else np.zeros(len(idx), int)
        in_bucket = np.zeros(len(idx), bool)
        rel_v = None
        for o, (geom, pose) in tools.items():
            m = own == o
            if m.all():  # every grain has this owner (genesis_wl): the arrays as they are
                pb = (pos - pose.origin) @ pose.rotation
                in_bucket = _inside_profile(pb, geom, margin=-0.05)
                rel_v = np.linalg.norm(vel - pose.velocity[None], axis=1)
                break
            if m.any():
                if rel_v is None:
                    rel_v = np.linalg.norm(vel, axis=1)
                pb = (pos[m] - pose.origin) @ pose.rotation
                in_bucket[m] = _inside_profile(pb, geom, margin=-0.05)
                rel_v[m] = np.linalg.norm(vel[m] - pose.velocity[None], axis=1)
        speed = np.linalg.norm(vel, axis=1)
        if rel_v is None:
            rel_v = speed.copy()
        self.t_rest[idx] = np.where(speed < 0.2, self.t_rest[idx] + dt, 0.0)
        age = now - self.t_spawn[idx]
        landed = (pos[:, 2] - 0.3 * r < h) & (h > t.ground_level + 0.03) & ~in_bucket & (vel[:, 2] < 0.5)
        self.t_in[idx] = np.where(in_bucket, self.t_in[idx] + dt, 0.0)
        rest = (self.t_rest[idx] > 0.6) & ~in_bucket
        fell = pos[:, 2] < -1.0
        lost = fell | (age > 12.0)
        # rocks that stayed in the bucket become payload (grain_settle_mask)
        n_free = int((~self.active).sum())
        settle = grain_settle_mask(in_bucket, rel_v, age, self.t_in[idx], n_free,
                                  self.be.cfg.grain_settle_time)
        merge_ground = (landed | rest | lost) & ~settle
        to_vessel = np.zeros(len(idx), bool)
        # the truck bed only takes grains that came to rest / landed in it: a grain that fell
        # through or timed out (still airborne, jittering) goes to the terrain where it is
        bed_ok = (rest | landed) & ~fell
        for k in np.flatnonzero(merge_ground):
            v = float(self.vol[idx[k]])
            if self.vessel_sink is not None and bed_ok[k] and self.vessel_sink(pos[k], v):
                to_vessel[k] = True
                continue
            t.deposit(pos[k, 0], pos[k, 1], v, radius=0.25)
        if settle.any():
            if self.payload_sink is None:
                t.payload_volume += float(self.vol[idx[settle]].sum())
            for o in np.unique(own[settle]):
                m = settle & (own == o)
                if self.payload_sink is not None:
                    self.payload_sink(int(o), float(self.vol[idx[m]].sum()))
                self._owner_count(int(o), "to_payload", int(m.sum()))
        done = merge_ground | settle
        if done.any():
            gone = idx[done]
            t.dynamic_volume -= float(self.vol[gone].sum())
            self.active[gone] = False
            self._set(gone, self.park[gone], np.zeros((len(gone), 3)))
            st = self.stats
            st["to_ground"] += int((merge_ground & ~to_vessel).sum())
            st["to_vessel"] += int(to_vessel.sum())
            st["to_payload"] += int(settle.sum())
            # tunnelling / stuck grains (merged where they are, ledger exact): fell below the
            # ground, or still flying / jittering after 12 s
            st["lost_fell"] += int((fell & merge_ground).sum())
            st["lost_age"] += int((lost & ~fell & ~landed & ~rest & merge_ground).sum())
        self.in_bucket_volume = float(self.vol[idx[in_bucket & ~done]].sum())
        for o in set(tools) | {int(x) for x in np.unique(own)}:
            self._set_count(o, int((in_bucket & ~done & (own == o)).sum()))

    in_bucket_volume = 0.0
