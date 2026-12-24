"""See how the roof 3D LiDAR captures the machine models.

  # site machines (SiteJointBackend, the run_site scenarios), kinematic or dynamic
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --machine cad_backhoe
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --machine cad_backhoe --motion dynamic
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --machine cad_backhoe20 --motion dynamic
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --machine cad_dozer
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --machine cad_truck
  # wheel loader truck loading (GenesisWheelLoaderBackend: cad_wl + cad_truck)
  PYTHONPATH=src .venv/bin/python scripts/viz_lidar.py --scene truck_loading --motion dynamic

One roof LiDAR (`coaria.robots.lidar_mounts` "roof"), `lidar_objects="all"` (the machine's own
links, the truck and its bed load, rigid rocks), pattern
generic32 (`--pattern generic16` for the default 16-channel preset), lockstep (`lidar_wait`:
every 10 Hz scan is kept), the debug hit labels of each point (`enable_lidar_debug`).

Site machines are driven through `SiteJointBackend.send_command` by a fixed showcase joint-rate
sequence (swing / boom / arm / bucket, blade, bed, short travel: not a work plan, demos only
check sensing and rendering). The site terrain is enlarged to at least `--grid` m square around
the machine start (default 30 m; the cad_backhoe scenario grid is 10 m x 10 m, so the lower
rings would otherwise land on the flat plane outside the grid). The truck-loading scene runs the
existing demo policy (`coaria.backends.truck_scenario.make_policy`, one pass by default).

The own links and the parked truck are seen as their visual triangle meshes (cylinders and rods
included; numba from the sim extra, else the slow NumPy kernel).

Outputs in outputs/lidar_viz/<machine|truck_loading>_<motion>[_tag]/:
- lidar.mp4 (10 fps, one frame per scan): left = the Genesis camera (`--camera`, default chase,
  rendered in sync mode at the scan's tick) with the points projected through the backend's
  pinhole intrinsics (`camera_intrinsics`) and the camera pose; right = a world-aligned 3D
  perspective view (`--view-dist`; it follows the site machine, fixed for truck_loading) and a
  30 m bird's-eye view of the cloud, legend, sim time, point counts per label, scan ms.
- still_<k>.png: a few frames of the same layout; report.json: counts, `lidar_stats`, the time
  of each scan (`scan_ms`: mean / median / p95 / max, from the cumulative scan time between
  control steps), config.

Colours: own machine links in warm colours by part, the same in every run (base / swing body
red, boom orange, arm magenta, bucket white, blade and bed yellow), the truck in blues
(chassis light blue, hoist cylinder cyan, bed and tailgate blue, wheels dark blue), bed load sand, rigid rocks deep pink, terrain
inside the grid in greens by height (dark at the floor), the ground plane outside the grid grey.
Points are drawn far to near without a depth test against the camera image (a point the LiDAR
sees may be hidden from the camera). The pit walls and other scenery are not in the LiDAR
model, so the grey plane points can appear drawn over them in the camera image.

The world pose used to draw the cloud (the sensor pose of the scan, the camera pose) and the
labels are rendering-only ground truth: never an observation or a policy input. The published
cloud is unchanged by the debug labels. Run Genesis jobs one at a time (GPU / GL).
"""
from __future__ import annotations

import argparse
import importlib.metadata as md
import json
import sys
import time
from dataclasses import replace
from pathlib import Path

import cv2
import imageio
import numpy as np

from coaria.cli_compat import add_renamed_option, check_renamed
from coaria.core.naming import LEGACY_MOTION
from coaria.rendering.lidar_mesh import kernel_name
from coaria.rendering.lidar_model import LABEL_GROUND_PLANE, LABEL_TERRAIN
from coaria.robots.registry import (
    DOZER,
    DUMP_TRUCK,
    EXCAVATOR,
    SITE_KINDS,
    builtin_kind,
    list_machines,
)

SITE_MACHINES = list_machines(SITE_KINDS)  # the built-in site machines
CONTROL_HZ = 20

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
g = ap.add_mutually_exclusive_group()
g.add_argument("--machine", choices=SITE_MACHINES, default=None)
g.add_argument("--scene", choices=["truck_loading"], default=None)
add_renamed_option(ap, "--motion", "--dynamics", LEGACY_MOTION,
                   choices=["kinematic", "dynamic"], default=None,
                   help="motion model; default: kinematic for the site machines, dynamic for "
                        "truck_loading (formerly --dynamics physical|kinematic)")
ap.add_argument("--pattern", choices=["generic32", "generic16"], default="generic32")
ap.add_argument("--seconds", type=float, default=None,
                help="sim seconds (default 30 site, 70 truck_loading)")
ap.add_argument("--camera", default="chase", help="Genesis camera preset of the left panel")
ap.add_argument("--res", default="896x504", help="camera (and right panel) size")
ap.add_argument("--grid", type=float, default=30.0,
                help="site: enlarge the terrain to at least this square (m) around the start")
add_renamed_option(ap, "--grains", "--rocks", type=int, default=None,
                help="rigid grain pool (default: 0 site, the scene default for truck_loading)")
ap.add_argument("--passes", type=int, default=1, help="truck_loading passes")
ap.add_argument("--quality", default="fast", choices=["fast", "balanced"])
ap.add_argument("--view-dist", type=float, default=None,
                help="distance (m) of the 3D view from its focus (default: by machine size)")
ap.add_argument("--stills", type=int, default=4)
ap.add_argument("--out", default="outputs/lidar_viz")
ap.add_argument("--tag", default="")
args = ap.parse_args()
check_renamed(ap, args)
if args.machine is None and args.scene is None:
    args.machine = "cad_backhoe"
site = args.machine is not None
dyn = args.motion or ("kinematic" if site else "dynamic")
seconds = args.seconds or (30.0 if site else 70.0)
W, H = (int(v) for v in args.res.split("x"))
lidar_kw = {"lidars": ("roof",), "lidar_wait": True, "lidar_pattern": args.pattern,
            "lidar_objects": "all", "lidar_hz": 10}
render_kw = {"cameras": (args.camera,), "camera_res": (W, H), "render_quality": args.quality,
             "render_mode": "sync", "camera_hz": CONTROL_HZ}
name = (args.machine or args.scene) + f"_{dyn}" + (f"_{args.tag}" if args.tag else "")
out = Path(args.out) / name
out.mkdir(parents=True, exist_ok=True)


# ------------------------------------------------------------------ backends
def enlarge(cfg, side: float):
    """The site terrain grown to contain a `side` m square around the start (union)."""
    (ox, oy), (sx, sy) = cfg.terrain_origin, cfg.terrain_size
    cx, cy = cfg.start[0], cfg.start[1]
    x0, y0 = min(ox, cx - side / 2), min(oy, cy - side / 2)
    x1, y1 = max(ox + sx, cx + side / 2), max(oy + sy, cy + side / 2)
    return replace(cfg, terrain_origin=(round(x0, 3), round(y0, 3)),
                   terrain_size=(round(x1 - x0, 3), round(y1 - y0, 3)))


def showcase_rates(machine: str, t: float, lo_hi: dict[str, tuple[float, float]]) -> dict:
    """Fixed demo joint rates at time t (fractions of the schema limits; not a work plan)."""
    def f(n, a):
        lo, hi = lo_hi[n]
        return float(np.clip(a * (hi if a >= 0 else -lo), lo, hi))
    v = {n: 0.0 for n in lo_hi}
    s = np.sin
    kind = builtin_kind(machine)
    if kind == EXCAVATOR:
        v["swing_joint"] = f("swing_joint", 0.5 * s(2 * np.pi * t / 16.0))
        v["boom_joint"] = f("boom_joint", 0.6 * s(2 * np.pi * t / 10.0))
        v["arm_joint"] = f("arm_joint", 0.6 * s(2 * np.pi * t / 8.0 + 1.0))
        v["bucket_joint"] = f("bucket_joint", 0.7 * s(2 * np.pi * t / 6.0))
        if t > 22.0:  # short travel at the end
            v["track_left"] = f("track_left", 0.4)
            v["track_right"] = f("track_right", 0.4)
    elif kind == DOZER:
        v["blade_lift_joint"] = f("blade_lift_joint", 0.6 * s(2 * np.pi * t / 8.0))
        v["blade_tilt_joint"] = f("blade_tilt_joint", 0.6 * s(2 * np.pi * t / 6.0))
        a, b = (0.5, 0.5) if t < 12.0 else (-0.3, 0.3) if t < 18.0 else (0.4, 0.4)
        v["track_left"] = f("track_left", a)
        v["track_right"] = f("track_right", b)
    elif kind == DUMP_TRUCK:
        w = 0.4 if t < 10.0 else 0.0
        for n in lo_hi:
            if n.startswith("wheel_"):
                v[n] = f(n, w)
        v["bed_joint"] = f("bed_joint", 1.0 if 11.0 <= t < 19.0 else -1.0 if t >= 21.0 else 0.0)
    return v


class Site:
    def __init__(self):
        from coaria.backends.genesis_site import SiteSimulator
        from coaria.backends.site_joint import SiteJointBackend
        from coaria.backends.site_scenarios import build_scenario
        cfg, _ = build_scenario(args.machine, grain_pool=args.grains or 0, motion=dyn,
                                out_dir=str(out), **render_kw, **lidar_kw)
        self.cfg = cfg = enlarge(cfg, args.grid)
        self.be = SiteJointBackend(SiteSimulator(cfg))
        self.be.enable_lidar_drain(64)
        self.be.enable_lidar_debug(64)
        t0 = time.perf_counter()
        self.be.connect()
        self.build_s = time.perf_counter() - t0
        self.lo_hi = {c.name: (c.lo, c.hi) for c in self.be.schema.inputs}
        self.names = [c.name for c in self.be.schema.inputs]
        self.seq = 0
        self.terrain = self.be.sim.terrain
        self.view_dist = {"cad_backhoe": 11.0, "cad_dozer": 14.0}.get(args.machine, 17.0)

    def focus(self):  # rendering only: the 3D / BEV views follow the machine
        T = self.be.sim.base_T()
        return T[:3, 3] + T[:3, :3] @ np.array([1.5, 0.0, 0.0]) * np.array([1, 1, 0])

    def step(self, t: float):
        from coaria.core.machine import MachineCommand
        be = self.be
        st = be.observe().stamp
        rates = showcase_rates(args.machine, t, self.lo_hi)
        be.send_command(MachineCommand(st, st.ns + 10**9, self.seq, be.schema.id,
                                       tuple(rates[n] for n in self.names)))
        self.seq += 1
        be.step(be.sim.cfg.physics_hz // CONTROL_HZ)

    def image(self):
        return self.be.sim.frames.get(args.camera)

    def cam_pose(self):  # rendering-only ground truth (the pose the camera was drawn from)
        p, look, *up = self.be.sim._camera_pose(args.camera)
        return p, look, (up[0] if up else (0.0, 0.0, 1.0))

    def phase(self):
        return "showcase"


class TruckLoading:
    def __init__(self):
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
        from coaria.backends.truck_scenario import make_policy, truck_loading_config
        kw = {} if args.grains is None else {"grain_pool": args.grains}
        cfg, params = truck_loading_config("cad_wl", "crushed_stone", args.passes,
                                           truck="cad_truck", plant="cad", motion=dyn,
                                           out_dir=str(out), **render_kw, **lidar_kw, **kw)
        self.cfg = cfg
        self.be = be = GenesisWheelLoaderBackend(cfg)
        self.pol = make_policy(be, params, CONTROL_HZ)
        be.enable_lidar_drain(64)
        be.enable_lidar_debug(64)
        t0 = time.perf_counter()
        be.connect()
        self.build_s = time.perf_counter() - t0
        self.obs = be.reset()
        self.pol.reset()
        self.terrain = be.terrain
        self.view_dist = 17.0
        self._img = None

    def focus(self):  # fixed: between the loader's work area and the truck
        return np.array([4.0, -5.0, 1.0])

    def step(self, t: float):
        be = self.be
        be.send_action(self.pol.act(self.obs))
        self.obs = be.step(be.cfg.physics_hz // CONTROL_HZ)
        for sf in self.obs.sensors:
            if sf.name == f"camera_{args.camera}":
                self._img = sf.payload

    def image(self):
        return self._img

    def cam_pose(self):  # rendering-only ground truth
        p, look, *up = self.be._camera_poses()[args.camera]
        return p, look, (up[0] if up else (0.0, 0.0, 1.0))

    def phase(self):
        return self.pol.phase


# ------------------------------------------------------------------ drawing
# own machine: warm colours by part (keyword of the link name, so a link has the same colour in
# every run and both motion models); other links from LINK_COLOURS in name order
PART_COLOURS = (("bucket", (255, 255, 255)), ("arm", (255, 80, 220)), ("boom", (255, 150, 40)),
                ("blade", (255, 240, 60)), ("bed", (255, 240, 60)),
                ("wheel", (190, 120, 255)), ("track", (190, 120, 255)),
                ("swing", (255, 60, 60)), ("base", (255, 60, 60)), ("body", (255, 60, 60)))
LINK_COLOURS = [(255, 120, 120), (255, 190, 190), (200, 150, 255), (255, 170, 90)]
# the truck in blues, the bed load sand, rocks deep pink; terrain green by height, plane grey
FIXED = {"truck:chassis": (110, 170, 255), "truck:cab": (0, 230, 255),
         "truck:wall": (40, 80, 255), "load": (215, 165, 95), "rock": (255, 0, 140)}
# the parked truck's URDF links by keyword in these blues (the cab is
# part of base_link_2 of the CAD truck, so "truck:cab" colours the hoist cylinder)
TRUCK_LINK_COLOURS = (("bed", "truck:wall"), ("tailgate", "truck:wall"), ("hoist", "truck:cab"),
                      ("wheel", "truck:wheel"), ("steer", "truck:wheel"))
FIXED["truck:wheel"] = (60, 60, 160)
PLANE = (120, 120, 120)


def look_at(pos, look, up):
    """Rows: camera right, down, forward (world) and the camera position."""
    pos = np.asarray(pos, float)
    f = np.asarray(look, float) - pos
    f /= np.linalg.norm(f)
    r = np.cross(f, np.asarray(up, float))
    r /= np.linalg.norm(r)
    return np.stack([r, np.cross(f, r), f]), pos


def project(P, R, pos, K):
    c = (P - pos) @ R.T
    z = c[:, 2]
    ok = z > 0.2
    zs = np.where(ok, z, 1.0)
    return K[0, 0] * c[:, 0] / zs + K[0, 2], K[1, 1] * c[:, 1] / zs + K[1, 2], z, ok


def splat(img, u, v, z, ok, rgb, size):
    """Draw points (far to near) as size x size squares."""
    h, w = img.shape[:2]
    ui, vi = np.round(u).astype(int), np.round(v).astype(int)
    keep = ok & (ui >= 0) & (ui < w) & (vi >= 0) & (vi < h)
    o = np.argsort(-z[keep], kind="stable")
    ui, vi, col, sz = ui[keep][o], vi[keep][o], rgb[keep][o], size[keep][o]
    for d in range(int(sz.max()) if len(sz) else 0):
        for e in range(int(sz.max()) if len(sz) else 0):
            m = (sz > max(d, e))
            uu, vv = np.clip(ui[m] + d, 0, w - 1), np.clip(vi[m] + e, 0, h - 1)
            img[vv, uu] = col[m]


def text(img, s, xy, scale=0.45, col=(235, 235, 235), th=1):
    x, y = xy
    for dx, dy in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (1, 1), (-1, 1), (1, -1)):
        cv2.putText(img, s, (x + dx, y + dy), cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), th,
                    cv2.LINE_AA)
    cv2.putText(img, s, xy, cv2.FONT_HERSHEY_SIMPLEX, scale, col, th, cv2.LINE_AA)


class Painter:
    def __init__(self, terrain, K, view_dist):
        import matplotlib
        # terrain by height: greens (dark at the floor, light at floor + 2.5 m), apart from
        # the warm own-machine and blue truck colours
        self.cmap = (matplotlib.colormaps["Greens"](np.linspace(0.85, 0.3, 256))[:, :3] * 255
                     ).astype(np.uint8)
        h = np.asarray(terrain.height)
        self.zlo = float(np.percentile(h, 2))
        self.zhi = self.zlo + 2.5
        self.dist = view_dist
        self.K = K
        self.link_col: dict[str, tuple] = {}
        self.grid = (float(terrain.x0), float(terrain.y0),
                     float(terrain.x0 + h.shape[0] * terrain.cell),
                     float(terrain.y0 + h.shape[1] * terrain.cell))
        self.bev_half = 15.0

    def category(self, nm: str) -> str:
        if nm.startswith("link:"):
            return nm
        if nm.startswith("truck:"):
            if nm in FIXED:
                return nm
            low = nm.lower()
            return next((c for key, c in TRUCK_LINK_COLOURS if key in low), "truck:chassis")
        return nm if nm in FIXED else "other"

    def link_colour(self, nm: str) -> tuple:
        if nm not in self.link_col:
            low = nm.lower()
            c = next((col for key, col in PART_COLOURS if key in low), None)
            if c is None:
                c = LINK_COLOURS[sum(map(ord, nm)) % len(LINK_COLOURS)]
            self.link_col[nm] = c
        return self.link_col[nm]

    def colours(self, w, labels, names):
        """(N, 3) uint8 colour and (N,) category string per point."""
        n = len(w)
        rgb = np.empty((n, 3), np.uint8)
        cat = np.empty(n, object)
        ter = labels == LABEL_TERRAIN
        zi = np.clip((w[ter, 2] - self.zlo) / (self.zhi - self.zlo) * 255, 0, 255).astype(int)
        rgb[ter] = self.cmap[zi]
        cat[ter] = "terrain"
        pl = labels == LABEL_GROUND_PLANE
        rgb[pl] = PLANE
        cat[pl] = "ground plane"
        for k in np.unique(labels[labels >= 0]):
            nm = self.category(names[k])
            if nm.startswith("link:"):
                c = self.link_colour(nm)
            else:
                c = FIXED.get(nm, (255, 255, 0))
            m = labels == k
            rgb[m] = c
            cat[m] = nm
        return rgb, cat

    def frame(self, cam_img, cam_pose, focus, w, labels, names, info):
        rgb, cat = self.colours(w, labels, names)
        self.focus = focus = np.asarray(focus, float)
        # virtual 3D view: oblique from behind-left (world axes), looking at the focus
        self.view = look_at(focus + self.dist * np.array([-0.57, -0.64, 0.51]), focus,
                            (0, 0, 1))
        size = np.where(labels >= 0, 3, 2)
        # left: the camera image with the points
        left = np.array(cam_img[..., :3], dtype=np.uint8, copy=True) if cam_img is not None \
            else np.zeros((H, W, 3), np.uint8)
        left = (left * 0.85).astype(np.uint8)
        R, p = look_at(*cam_pose)
        u, v, z, ok = project(w, R, p, self.K)
        splat(left, u, v, z, ok, rgb, size)
        text(left, f"{args.camera} camera + LiDAR points (labels)", (10, 22), 0.55)
        # right: perspective view (left part) + BEV and legend (right column)
        right = np.full((H, W, 3), 18, np.uint8)
        pw = W - H // 2 - 40
        persp = np.full((H, pw, 3), 18, np.uint8)
        Kp = np.array([[0.8 * pw, 0, pw / 2], [0, 0.8 * pw, H / 2], [0, 0, 1.0]])
        Rv, pv = self.view
        # ground reference grid (5 m) at the terrain floor
        gz = self.zlo
        for x in np.arange(np.floor(self.focus[0] - 20), self.focus[0] + 21, 5.0):
            seg = np.array([[x, self.focus[1] - 20, gz], [x, self.focus[1] + 20, gz]])
            self._line(persp, seg, Rv, pv, Kp)
        for y in np.arange(np.floor(self.focus[1] - 20), self.focus[1] + 21, 5.0):
            seg = np.array([[self.focus[0] - 20, y, gz], [self.focus[0] + 20, y, gz]])
            self._line(persp, seg, Rv, pv, Kp)
        uu, vv, zz, okk = project(w, Rv, pv, Kp)
        splat(persp, uu, vv, zz, okk, rgb, np.where(labels >= 0, 3, 2))
        text(persp, "3D view (world-aligned, " + ("follows the machine)" if site else
                                                  "fixed)"), (8, 20))
        right[:, :pw] = persp
        col = right[:, pw:]
        cw = W - pw
        bev = np.full((cw, cw, 3), 30, np.uint8)
        s = cw / (2 * self.bev_half)
        bu = (w[:, 0] - (self.focus[0] - self.bev_half)) * s
        bv = ((self.focus[1] + self.bev_half) - w[:, 1]) * s
        x0, y0, x1, y1 = self.grid
        cv2.rectangle(bev, (int((x0 - self.focus[0] + self.bev_half) * s),
                            int((self.focus[1] + self.bev_half - y1) * s)),
                      (int((x1 - self.focus[0] + self.bev_half) * s),
                       int((self.focus[1] + self.bev_half - y0) * s)), (90, 90, 90), 1)
        splat(bev, bu, bv, w[:, 2] * -1.0, np.ones(len(w), bool), rgb,
              np.where(labels >= 0, 2, 1))
        text(bev, f"BEV {2 * self.bev_half:.0f} m (box: grid)", (4, 14), 0.4)
        col[:cw] = bev
        # legend + info
        y = cw + 16
        text(col, info["title"], (6, y), 0.42)
        y += 16
        for line in info["lines"]:
            text(col, line, (6, y), 0.38)
            y += 14
        counts = {}
        for c in cat:
            counts[c] = counts.get(c, 0) + 1
        order = (["terrain", "ground plane"] + sorted(k for k in counts if k.startswith("link:"))
                 + [k for k in ("truck:chassis", "truck:cab", "truck:wall", "truck:wheel",
                                "load", "rock", "other") if k in counts])
        for k in order:
            if k not in counts or y > H - 4:
                continue
            if k == "terrain":  # height ramp
                for i in range(10):
                    c = self.cmap[int(i * 25.5)]
                    cv2.rectangle(col, (6 + i, y - 9), (7 + i, y + 1), tuple(int(x) for x in c),
                                  -1)
            else:
                c = PLANE if k == "ground plane" else self.link_colour(k) \
                    if k.startswith("link:") else FIXED.get(k, (255, 255, 0))
                cv2.rectangle(col, (6, y - 9), (16, y + 1), tuple(int(x) for x in c), -1)
            text(col, f"{k.removeprefix('link:')} {counts[k]}", (22, y), 0.38)
            y += 14
        right[:, pw:] = col
        return np.concatenate([left, right], axis=1), counts

    def _line(self, img, seg, R, p, K):
        u, v, _, ok = project(seg, R, p, K)
        if ok.all():
            cv2.line(img, (int(u[0]), int(v[0])), (int(u[1]), int(v[1])), (45, 45, 45), 1,
                     cv2.LINE_AA)


# ------------------------------------------------------------------ run
run = Site() if site else TruckLoading()
be = run.be
K = be.camera_intrinsics()[args.camera]["K"]
painter = Painter(run.terrain, K, args.view_dist or run.view_dist)
writer = imageio.get_writer(out / "lidar.mp4", fps=10, macro_block_size=8)
n_steps = int(seconds * CONTROL_HZ)
n_scans = n_steps * 10 // CONTROL_HZ  # 10 Hz scans
still_at = set(np.linspace(n_scans * 0.15, n_scans - 1, max(args.stills, 0)).astype(int))
scans = []
stills = []
scan_ms = []  # per scan: from the cumulative scan time of lidar_stats between steps
prev = (0.0, 0)
wall0 = time.perf_counter()
for k in range(n_steps):
    t = k / CONTROL_HZ
    run.step(t)
    st0 = be.lidar_stats()
    tot = (st0["scan_ms_mean"] * st0["scans"], st0["scans"])
    if tot[1] - prev[1] == 1:
        scan_ms.append(tot[0] - prev[0])
    prev = tot
    clouds = be.drain_lidar()
    dbgs = be.drain_lidar_debug()
    for (f, _), d in zip(clouds, dbgs, strict=True):
        assert f.stamp.ns == d.stamp_ns and len(f.payload) == len(d.labels)
        T = d.sensor_T  # rendering-only ground truth: the pose of this scan
        w = f.payload[:, :3].astype(float) @ T[:3, :3].T + T[:3, 3]
        st = be.lidar_stats()
        info = {"title": f"{name}  t={d.stamp_ns / 1e9:5.1f} s",
                "lines": [(f"{args.pattern} mesh, {len(w)} pts, objects "
                           f"{st['objects_n']}"),
                          f"scan {st['scan_ms_mean']:.1f} ms mean, phase {run.phase()}"]}
        img, counts = painter.frame(run.image(), run.cam_pose(), run.focus(), w, d.labels,
                                    d.object_names, info)
        writer.append_data(img)
        ids, nid = np.unique(d.labels[d.labels >= 0], return_counts=True)
        per_obj = {}  # per object name (a mesh link, a box part, "rock", ...)
        for i, c in zip(ids, nid, strict=True):
            per_obj[d.object_names[i]] = per_obj.get(d.object_names[i], 0) + int(c)
        scans.append({"t": d.stamp_ns / 1e9, "n": len(w), "counts": counts,
                      "objects": per_obj})
        if len(scans) - 1 in still_at:
            p = out / f"still_{len(stills)}.png"
            imageio.imwrite(p, img)
            stills.append(str(p))
writer.close()
wall = time.perf_counter() - wall0
st = be.lidar_stats()
cats = sorted({c for s in scans for c in s["counts"]})
objn = sorted({c for s in scans for c in s["objects"]})
report = {
    "scene": args.machine or args.scene, "motion": dyn, "pattern": args.pattern,
    "lidar_objects": "all", "camera": args.camera,
    "res": [W, H], "sim_s": seconds,
    "wall_s": wall, "build_s": run.build_s, "scans": len(scans),
    "terrain_origin": list(run.cfg.terrain_origin), "terrain_size": list(run.cfg.terrain_size),
    "lidar_stats": st,
    "scan_ms": ({"n": len(scan_ms), "mean": float(np.mean(scan_ms)),
                 "median": float(np.median(scan_ms)), "p95": float(np.percentile(scan_ms, 95)),
                 "max": float(np.max(scan_ms))} if scan_ms else {}),
    # sim s per wall s of the whole loop, drawing and video encoding included (not a run RTF)
    "sim_per_wall_incl_drawing": seconds / wall if wall > 0 else None,
    "points_mean": float(np.mean([s["n"] for s in scans])) if scans else 0.0,
    # per colour category of the legend (the truck links are grouped by colour:
    # e.g. the hoist cylinder is drawn in the cab's colour); per object name below
    "counts_mean": {c: float(np.mean([s["counts"].get(c, 0) for s in scans])) for c in cats},
    "object_counts_mean": {c: float(np.mean([s["objects"].get(c, 0) for s in scans]))
                           for c in objn},
    "stills": stills, "note": "labels and world poses are rendering-only ground truth",
    "versions": {"python": sys.version.split()[0]},
}
report["mesh_kernel"] = kernel_name()
for pkg in ("genesis-world", "numpy", "numba"):
    try:
        report["versions"][pkg] = md.version(pkg)
    except md.PackageNotFoundError:
        report["versions"][pkg] = "not installed"
(out / "report.json").write_text(json.dumps(report, indent=1, default=str))
print(json.dumps({k: report[k] for k in ("scene", "motion", "mesh_kernel", "scans",
                                         "wall_s", "build_s", "points_mean", "counts_mean",
                                         "scan_ms", "lidar_stats")},
                 indent=1, default=str))
be.disconnect()
print("outputs:", out)
