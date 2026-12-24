"""Free-joint tool proxies that let kinematically posed site-machine tools touch Genesis particles
(particle mode of `genesis_site` only).

The display URDF of a site machine is fixed and collision-free, so the particle
solver cannot see it. A `ToolProxy` is a separate MJCF body with a free joint whose collision
geometry is a set of plates (`coaria.terrain.tool_plates`). Every control tick it is driven from
the kinematic tool pose:

    set_qpos([p_k, quat_k], zero_velocity=False)
    set_dofs_velocity([v_world, R_k^T w_world])      (free-joint dofs: linear world, angular body)

with (v, w) the twist from pose k to pose k+1 (`tool_plates.proxy_twist`). The particle
coupling reads the link velocity, so a proxy that is only re-posed (zero velocity) does not push
the material (probe, plan §1.1). `gravity_compensation=1` keeps it from falling between the
re-poses; the scene must be built with `RigidOptions(enable_collision=False)` so the proxy does
not collide with the ground plane (MJCF contype masks only filter pairs inside one entity).

The reaction of the particles on the proxy is NOT fed back to the machine; it only
shows up as a small tracking error, which is measured here (position / angle after the step vs.
the commanded pose).

Genesis is imported lazily; the MJCF / STL writing needs only NumPy (+ trimesh for the prism
plates, a Genesis dependency).
"""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from coaria.terrain.tool_plates import BoxPlate, PrismPlate, ToolPlates, proxy_twist, quat_wxyz

# contype / conaffinity bit of the proxy geoms (the plane uses bit 0); with
# RigidOptions(enable_collision=False) rigid contacts are off anyway
PROXY_MASK = 1 << 16


def _quat_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def prism_trimesh(plate: PrismPlate):
    """Closed trimesh of a convex x-z polygon extruded over [y0, y1] (tool frame)."""
    import trimesh
    p = np.asarray(plate.poly_xz, float)
    n = len(p)
    V = plate.vertices()
    F = []
    for k in range(1, n - 1):
        F += [[0, k, k + 1], [n, n + k + 1, n + k]]
    for k in range(n):
        a, b = k, (k + 1) % n
        F += [[a, b + n, b], [a, a + n, b + n]]
    m = trimesh.Trimesh(V, np.array(F), process=True)
    m.fix_normals()
    return m


def prism_stl(plate: PrismPlate, path: Path) -> Path:
    """Closed STL of a convex x-z polygon extruded over [y0, y1]."""
    path.parent.mkdir(parents=True, exist_ok=True)
    prism_trimesh(plate).export(path)
    return path


def plate_trimeshes(plates: ToolPlates) -> list:
    """One closed convex trimesh per plate, vertices in the tool frame (for `gs.morphs.MeshSet`)."""
    import trimesh
    out = []
    for pl in plates:
        if isinstance(pl, BoxPlate):
            T = np.eye(4)
            T[:3, :3] = pl.rotation
            T[:3, 3] = np.asarray(pl.center, float)
            out.append(trimesh.creation.box(extents=np.asarray(pl.size, float), transform=T))
        else:
            out.append(prism_trimesh(pl))
    return out


def proxy_mjcf(plates: ToolPlates, name: str, out_dir: Path, density: float = 20000.0,
               rgba: str = "0.95 0.45 0.1 1") -> Path:
    """MJCF of one free body carrying the plates (geoms in the body = tool link frame)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    assets, geoms = [], []
    common = f'density="{density}" contype="{PROXY_MASK}" conaffinity="{PROXY_MASK}" ' \
             f'rgba="{rgba}"'
    for pl in plates:
        if isinstance(pl, BoxPlate):
            c, h = np.asarray(pl.center, float), pl.half
            geoms.append(f'<geom name="{pl.name}" type="box" pos="{c[0]:.6f} {c[1]:.6f} '
                         f'{c[2]:.6f}" size="{h[0]:.6f} {h[1]:.6f} {h[2]:.6f}" '
                         f'euler="0 {pl.pitch:.8f} 0" {common}/>')
        else:
            f = prism_stl(pl, out_dir / f"{name}_{pl.name}.stl")
            assets.append(f'<mesh name="{name}_{pl.name}" file="{f.resolve()}"/>')
            geoms.append(f'<geom name="{pl.name}" type="mesh" mesh="{name}_{pl.name}" '
                         f'{common}/>')
    xml = (f'<mujoco model="{name}"><compiler angle="radian"/><asset>{"".join(assets)}</asset>'
           f'<worldbody><body name="{name}" pos="0 0 0"><freejoint/>{"".join(geoms)}</body>'
           f'</worldbody></mujoco>')
    path = out_dir / f"{name}.xml"
    path.write_text(xml)
    return path


class ToolProxy:
    """One free-joint proxy body. Create before `scene.build()`, call `post_build()` after."""

    BODIES = ("mjcf", "meshset")

    def __init__(self, scene, plates: ToolPlates, name: str, out_dir: Path,
                 density: float = 20000.0, coup_friction: float = 0.5,
                 visible: bool = False, body: str = "mjcf") -> None:
        """body "mjcf": MJCF free body (its contype mask is local to the entity, so the scene needs
        `RigidOptions(enable_collision=False)`); "meshset": `gs.morphs.MeshSet`, one convex geom per
        plate with the global contype `PROXY_MASK` and conaffinity 0. A pair collides when
        (contype_a & conaffinity_b) | (contype_b & conaffinity_a) != 0, so it skips rigid
        contacts with URDF / Plane / Terrain entities (masks 0xFFFF / 1) and with the other
        proxies; the non-zero contype keeps the geoms as collision geoms, which the particle
        coupling uses. MJCF entities would still collide with it (their masks are local)."""
        import genesis as gs
        if body not in self.BODIES:
            raise ValueError(f"body {body!r} not in {self.BODIES}")
        self.name = name
        self.plates = plates
        self.body = body
        # MJCF: density in the XML (material unchanged from the site version)
        mat = gs.materials.Rigid(rho=None if body == "mjcf" else density,
                                 coup_friction=coup_friction, gravity_compensation=1.0)
        if body == "mjcf":
            xml = proxy_mjcf(plates, name, Path(out_dir), density)
            morph = gs.morphs.MJCF(file=str(xml), convexify=True, align=False,
                                   visualization=visible)  # align=False: body origin = tool frame
        else:
            morph = gs.morphs.MeshSet(files=plate_trimeshes(plates), convexify=True, align=False,
                                      decimate=False, contype=PROXY_MASK, conaffinity=0,
                                      visualization=visible)
        self.entity = scene.add_entity(morph, material=mat)
        self._dofs: list[int] = []
        self._cmd_next: np.ndarray | None = None
        self.stats = {"drives": 0, "drive_ms": 0.0, "checks": 0, "pos_err_max_m": 0.0,
                      "pos_err_sum_m": 0.0, "ang_err_max_deg": 0.0, "pos_err_over_5mm": 0}

    def post_build(self) -> None:
        self._dofs = list(range(self.entity.n_dofs))

    def drive(self, T_a: np.ndarray, T_b: np.ndarray, dt: float) -> None:
        """Pose T_a now, velocity that reaches T_b after dt (4x4 world poses)."""
        t0 = time.perf_counter()
        v, w_body = proxy_twist(T_a, T_b, dt)
        self.entity.set_qpos(np.r_[T_a[:3, 3], quat_wxyz(T_a[:3, :3])], zero_velocity=False)
        self.entity.set_dofs_velocity(np.r_[v, w_body], self._dofs)
        self._cmd_next = np.asarray(T_b, float)
        self.stats["drives"] += 1
        self.stats["drive_ms"] += (time.perf_counter() - t0) * 1e3

    def pose(self) -> np.ndarray:
        """Current 4x4 pose of the proxy (one GPU->CPU read)."""
        lk = self.entity.base_link
        p = lk.get_pos()
        q = lk.get_quat()
        p = p.detach().cpu().numpy() if hasattr(p, "detach") else np.asarray(p)
        q = q.detach().cpu().numpy() if hasattr(q, "detach") else np.asarray(q)
        T = np.eye(4)
        T[:3, :3] = _quat_to_R(np.asarray(q, float).ravel()[:4])
        T[:3, 3] = np.asarray(p, float).ravel()[:3]
        return T

    def check(self) -> tuple[float, float]:
        """Tracking error after a step: |p - p_cmd| (m) and the rotation angle (deg) between the
        proxy and the commanded pose of the last `drive`. Accumulated in `stats`."""
        if self._cmd_next is None:
            return 0.0, 0.0
        T = self.pose()
        C = self._cmd_next
        e_p = float(np.linalg.norm(T[:3, 3] - C[:3, 3]))
        c = float(np.clip((np.trace(T[:3, :3] @ C[:3, :3].T) - 1.0) / 2.0, -1.0, 1.0))
        e_a = float(np.degrees(np.arccos(c)))
        s = self.stats
        s["checks"] += 1
        s["pos_err_sum_m"] += e_p
        s["pos_err_max_m"] = max(s["pos_err_max_m"], e_p)
        s["ang_err_max_deg"] = max(s["ang_err_max_deg"], e_a)
        s["pos_err_over_5mm"] += int(e_p > 0.005)
        return e_p, e_a

    def summary(self) -> dict:
        s = dict(self.stats)
        s["name"] = self.name
        s["plates"] = [p.name for p in self.plates]
        s["pos_err_mean_m"] = s.pop("pos_err_sum_m") / max(s["checks"], 1)
        s["drive_ms_mean"] = s["drive_ms"] / max(s["drives"], 1)
        return s


__all__ = ["PROXY_MASK", "ToolProxy", "plate_trimeshes", "prism_stl", "prism_trimesh", "proxy_mjcf"]
