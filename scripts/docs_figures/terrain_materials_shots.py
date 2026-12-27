"""Genesis screenshots for docs/terrain_materials.md (docs/images/terrain_materials/*.jpg).

GPU; one Genesis process at a time (check that no other Genesis job / docker container runs).

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/terrain_materials_shots.py <shot>

Shots (same building blocks as scripts/run_dig.py / run_site.py / run_truck_loading.py; frames
are kept in memory every few control steps and written to outputs/docs_shots/tm_<run>/, then the
doc image is composed from frames picked by policy phase):

  materials     cad_wl dig in soil / crushed_stone / coarse_rock, same closeup camera (3 runs)
                -> materials_side_by_side.jpg
  rocks         cad_wl coarse_rock full cycle; at each kept frame the active GrainPool rocks (Genesis
                rigid bodies) are re-rendered with a translucent magenta marker at the same tick
                -> coarse_rock_closeup.jpg, rocks_marked.jpg
  grid          cad_wl soil; fixed near view, re-rendered at the same tick with the heightfield
                columns (0.1 m cells, coloured by height change) and the bucket envelope prism
                -> heightfield_grid.jpg
  conveyor      cad_truck under the belt conveyor (site scenario; visual-only rocks on the belt)
                -> conveyor_closeup.jpg
  vessel        truck-loading scenario (cad_wl, crushed_stone, cad_truck, 2 passes)
                -> vessel_heap.jpg
  scenery       cad_wl soil overview with scenery on / off (2 short runs, same tick)
                -> scenery_vs_ledger.jpg
  --compose-only  re-compose from the saved candidates (no Genesis run)

The overlays (cells, prism, markers) are debug meshes drawn only for the extra render; they are
not colliders and do not change the simulation. Public CAD models only (cad_wl, cad_truck) with
the CAD plant (plant="cad") beside the floor.
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from genesis_shots import (
    CONTROL_HZ,
    IMAGES,
    Frames,
    _font,
    check_docker,
    frame,
    label,
    load_index,
    pick,
    save_jpeg,
    tile,
)

OUT = IMAGES / "terrain_materials"


def color_key(img, items, size: int = 24):
    """Bottom-left key on a dark box: [(rgb, text)] (English labels)."""
    from PIL import ImageDraw
    img = img.copy()
    d = ImageDraw.Draw(img)
    f = _font(size)
    sw, pad = size, 10
    widths = [sw + 6 + d.textlength(t, font=f) for _, t in items]
    w = int(sum(widths) + 18 * (len(items) - 1) + 2 * pad)
    h = size + 2 * pad
    x0, y0 = 8, img.height - h - 8
    d.rectangle((x0, y0, x0 + w, y0 + h), fill=(0, 0, 0))
    x = x0 + pad
    for (rgb, t), wd in zip(items, widths):
        d.rectangle((x, y0 + pad, x + sw, y0 + pad + sw), fill=rgb, outline=(255, 255, 255))
        d.text((x + sw + 6, y0 + pad - 2), t, font=f, fill=(255, 255, 255))
        x += int(wd) + 18
    return img


def inset(img, box, zoom: float, text: str):
    """Paste an enlarged crop `box` (x0, y0, x1, y1) of `img` into its bottom-right corner, with
    a white frame and a red outline of the cropped area."""
    from PIL import Image, ImageDraw
    img = img.copy()
    crop = img.crop(box)
    crop = crop.resize((round(crop.width * zoom), round(crop.height * zoom)), Image.LANCZOS)
    d = ImageDraw.Draw(img)
    d.rectangle(box, outline=(230, 30, 30), width=3)
    x, y = img.width - crop.width - 12, img.height - crop.height - 12
    d.rectangle((x - 4, y - 4, x + crop.width + 3, y + crop.height + 3), fill=(255, 255, 255))
    img.paste(crop, (x, y))
    return label_at(img, text, x, y)


def label_at(img, text, x, y, size: int = 22):
    from PIL import ImageDraw
    d = ImageDraw.Draw(img)
    f = _font(size)
    x0, y0, x1, y1 = d.textbbox((x + 8, y + 6), text, font=f)
    d.rectangle((x0 - 6, y0 - 4, x1 + 6, y1 + 4), fill=(0, 0, 0))
    d.text((x + 8, y + 6), text, font=f, fill=(255, 255, 255))
    return img


# ----------------------------------------------------------------------------- run helpers
def run_wl(shot: str, cams: tuple[str, ...], res: tuple[int, int], quality: str, seconds: float,
           stride: int, stop_phase: str | None = None, extra=None, model: str = "cad_wl",
           material: str = "soil", camera_fixed: dict | None = None, plant: str = "cad",
           **cfg_kw) -> None:
    """scripts/run_dig.py set-up. extra(be, k) -> {name: rgb}: additional images of the same
    tick (called only for kept frames, after the normal render)."""
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    from coaria.robots.wheel_loader import MODELS
    penetration = 3.0  # as scripts/run_dig.py
    cfg = GenesisWLConfig(model=model, material=material, cameras=cams, camera_res=res,
                          render_quality=quality, render_mode="sync", device="cpu",
                          plant=plant, camera_fixed=dict(camera_fixed or {}), **cfg_kw)
    be = GenesisWheelLoaderBackend(cfg)
    ticks = cfg.physics_hz // CONTROL_HZ
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(
        dig_boom=MODELS[model].dig_boom,
        approach_distance=cfg.pile_center[0] - cfg.pile_radius + penetration
        - MODELS[model].edge_x0))
    be.connect()
    obs = be.reset()
    pol.reset()
    fr = Frames(shot, stride)
    t0 = time.perf_counter()
    for k in range(int(seconds * CONTROL_HZ)):
        act = pol.act(obs)
        be.send_action(act)
        obs = be.step(ticks)
        imgs = {sf.name.removeprefix("camera_"): sf.payload for sf in obs.sensors}
        if extra is not None and k % stride == 0:
            imgs.update(extra(be, k))
        g = be.ground_truth()
        fr.add(k, obs.stamp.ns / 1e9, pol.phase, imgs, payload_m3=g.payload_volume,
               active_rocks=int(g.active_rocks))
        if (pol.phase == "done" and pol.phase_t > 1.0) or (stop_phase and pol.phase == stop_phase):
            break
    fr.save(model=model, plant=plant, material=material, quality=quality, cameras=list(cams),
            res=list(res), wall_s=time.perf_counter() - t0, phases=pol.log)
    be.disconnect()


def _np(x) -> np.ndarray:
    return np.asarray(x.cpu() if hasattr(x, "cpu") else x, dtype=float)


def rerender(be, meshes) -> dict[str, np.ndarray]:
    """Draw the overlay meshes, render every camera again at the same tick, remove them."""
    objs = [be.vis.scene.draw_debug_mesh(m) for m in meshes]
    be._render_cameras()
    out = {f"{n}_ov": np.asarray(rgb).copy() for n, (rgb, _) in be._frames.items()}
    for o in objs:
        be.vis.scene.clear_debug_object(o)
    return out


# ----------------------------------------------------------------------------- overlays
def rock_markers(be):
    """Translucent magenta spheres (radius r + 0.03) on the active GrainPool rocks."""
    import trimesh
    rp = be.grains
    idx = np.flatnonzero(rp.active)
    if len(idx) == 0:
        return []
    pos = _np(be.scene.sim.rigid_solver.get_links_pos(rp.links[idx])).reshape(-1, 3)
    parts = []
    for p, r in zip(pos, rp.radius[idx]):
        s = trimesh.creation.icosphere(subdivisions=1, radius=float(r) + 0.03)
        s.apply_translation(p)
        parts.append(s)
    m = trimesh.util.concatenate(parts)
    m.visual.face_colors = (255, 0, 220, 150)
    return [m]


def cell_columns(terrain, h0, h_prev, x_rng, y_rng, shrink=0.085):
    """One box per heightfield cell (top = h + 0.05 m, bottom = base), coloured by the change:
    grey unchanged, orange lowered since the start, green raised, red cut in the last step."""
    import trimesh
    c = terrain.cell
    ox, oy = terrain.x0, terrain.y0
    i0, i1 = int((x_rng[0] - ox) / c), int((x_rng[1] - ox) / c)
    j0, j1 = int((y_rng[0] - oy) / c), int((y_rng[1] - oy) / c)
    H = terrain.height[i0:i1, j0:j1]
    B = terrain.base[i0:i1, j0:j1]
    D = H - h0[i0:i1, j0:j1]
    S = H - h_prev[i0:i1, j0:j1]
    keep = (H - B > 0.005) | (h0[i0:i1, j0:j1] - B > 0.005)
    ii, jj = np.nonzero(keep)
    n = len(ii)
    if n == 0:
        return []
    cx = ox + (i0 + ii + 0.5) * c
    cy = oy + (j0 + jj + 0.5) * c
    top = H[ii, jj] + 0.05  # above the textured mesh (h + 0.02, smooth between cells)
    bot = B[ii, jj]
    hs = shrink / 2
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * hs
    v = np.zeros((n, 8, 3))
    v[:, :4, 0] = cx[:, None] + corners[:, 0]
    v[:, :4, 1] = cy[:, None] + corners[:, 1]
    v[:, :4, 2] = bot[:, None]
    v[:, 4:, :2] = v[:, :4, :2]
    v[:, 4:, 2] = top[:, None]
    f1 = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                   [0, 1, 5], [0, 5, 4], [1, 2, 6], [1, 6, 5],
                   [2, 3, 7], [2, 7, 6], [3, 0, 4], [3, 4, 7]])
    faces = (f1[None] + 8 * np.arange(n)[:, None, None]).reshape(-1, 3)
    col = np.tile([190, 190, 190, 255], (n, 1))
    d, s = D[ii, jj], S[ii, jj]
    col[d < -0.01] = [245, 140, 30, 255]
    col[d > 0.01] = [40, 170, 80, 255]
    col[s < -1e-4] = [225, 20, 20, 255]
    m = trimesh.Trimesh(v.reshape(-1, 3), faces, process=False)
    m.visual.face_colors = np.repeat(col, 12, axis=0)
    return [m]


def bucket_prism(be):
    """The bucket envelope used by interact(): profile_xz extruded over the width (bucket pose)."""
    import trimesh
    geom = be.spec.bucket
    pose = be._bucket_pose()
    pr = np.asarray(geom.profile_xz, float)
    w = geom.width / 2
    pts = np.concatenate([np.column_stack([pr[:, 0], np.full(len(pr), y), pr[:, 1]])
                          for y in (-w, w)])
    m = trimesh.convex.convex_hull(pts @ pose.rotation.T + pose.origin)
    m.visual.face_colors = (40, 200, 255, 90)
    return [m]


# ----------------------------------------------------------------------------- shots
MAT_RUNS = ("soil", "crushed_stone", "coarse_rock")


def shot_materials(compose_only: bool) -> None:
    for mat in MAT_RUNS:
        s = f"tm_mat_{mat}"
        if not compose_only:
            run_wl(s, ("closeup",), (1280, 720), "balanced", 24.0, 2, stop_phase="reverse",
                   material=mat)
    ims = []
    for mat in MAT_RUNS:
        s = f"tm_mat_{mat}"
        f = pick(s, "crowd", 0.6)
        ims.append(label(frame(s, f, "closeup"), f"{mat}  crowd  t={f['t']:.2f}s", 30))
    save_jpeg(tile(ims, 1, width=900), OUT / "materials_side_by_side.jpg")


def shot_rocks(compose_only: bool) -> None:
    s = "tm_rocks"
    if not compose_only:
        def extra(be, k):
            return rerender(be, rock_markers(be))
        run_wl(s, ("closeup", "side"), (1280, 720), "balanced", 60.0, 2, extra=extra,
               material="coarse_rock")
    fc = pick(s, "crowd", 0.6)
    fd = pick(s, "dump", 1.0)
    a = label(frame(s, fc, "closeup"), f"coarse_rock  crowd  t={fc['t']:.2f}s", 30)
    b = label(frame(s, fd, "closeup"), f"dump  t={fd['t']:.2f}s", 30)
    # 1100 px wide so that q85 stays under 350 KB (the rock texture compresses poorly)
    save_jpeg(tile([a, b], 1, width=1100), OUT / "coarse_rock_closeup.jpg")
    # rigid (marked) vs display-only rocks: early dump (cad_wl: the rocks in the tipping bucket;
    # at crowd / curl / reverse the few active ones are hidden by the bucket and the pile) and
    # while they pour out
    ims = []
    for f in (pick(s, "dump", 0.5), pick(s, "dump", 1.3)):
        ims.append(label(frame(s, f, "closeup"), f"{f['phase']}  t={f['t']:.2f}s", 26))
        ims.append(label(frame(s, f, "closeup_ov"),
                         f"magenta = Genesis rigid rock ({f['active_rocks']} active)", 26))
    save_jpeg(tile(ims, 2), OUT / "rocks_marked.jpg")


GRID_CAM = {"grid": ((7.6, -5.2, 4.6), (11.2, 0.0, 0.9))}


def shot_grid(compose_only: bool) -> None:
    s = "tm_grid"
    if not compose_only:
        st = {}

        def extra(be, k):
            t = be.terrain
            if "h0" not in st:
                st["h0"] = t.height.copy()
            h_prev = st.get("prev", t.height)
            st["prev"] = t.height.copy()
            e = np.asarray(be.gt.edge_pos, float)
            xr = (e[0] - 1.6, e[0] + 1.6)
            meshes = cell_columns(t, st["h0"], h_prev, xr, (-1.8, 1.8)) + bucket_prism(be)
            return rerender(be, meshes)
        # stride 1: the 'cut in the last step' colour compares consecutive control steps
        run_wl(s, ("grid",), (1280, 720), "balanced", 20.0, 1, stop_phase="reverse", extra=extra,
               camera_fixed=GRID_CAM)
    f = pick(s, "crowd", 1.0)
    a = label(frame(s, f, "grid"), f"textured view  crowd  t={f['t']:.2f}s", 26)
    b = label(frame(s, f, "grid_ov"), "same tick: heightfield cells (0.1 m) + bucket envelope", 26)
    b = color_key(b, [((190, 190, 190), "unchanged"), ((245, 140, 30), "lower than start"),
                      ((40, 170, 80), "higher than start"), ((225, 20, 20), "cut in last step")])
    save_jpeg(tile([a, b], 1), OUT / "heightfield_grid.jpg")


SITE_CAMS = {"belt": ((7.0, -7.5, 5.8), (2.0, -4.0, 3.4)),
             "near": ((7.5, 4.5, 5.0), (2.0, -0.8, 2.2))}


def shot_conveyor(compose_only: bool) -> None:
    s = "tm_conveyor"
    if not compose_only:
        from genesis_shots import run_site
        run_site(s, "cad_truck", ("belt", "near"), (1280, 720), 45.0, 4,
                 extra_cameras=SITE_CAMS)
    f1 = pick(s, "load", 3.0)
    f2 = pick(s, "load", 12.0)
    a = label(frame(s, f1, "belt"), f"belt  load+3s  t={f1['t']:.0f}s  (visual-only rocks)", 26)
    b = label(frame(s, f2, "near"),
              f"near  load+12s  vessel {f2['vessel_m3']:.1f} m3  feed = scalar 0.25 m3/s", 26)
    save_jpeg(tile([a, b], 1), OUT / "conveyor_closeup.jpg")


VESSEL_CAMS = ("bed", "rim")
RIM_CAM = {"rim": ((-1.5, -16.0, 2.6), (3.0, -10.0, 1.9))}


def shot_vessel(compose_only: bool) -> None:
    s = "tm_vessel"
    if not compose_only:
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
        from coaria.backends.truck_scenario import make_policy, truck_loading_config
        cfg, params = truck_loading_config("cad_wl", "crushed_stone", 2, truck="cad_truck",
                                           plant="cad", cameras=VESSEL_CAMS,
                                           camera_res=(1280, 720), render_quality="balanced",
                                           render_mode="sync")
        cfg.camera_fixed.update(RIM_CAM)
        be = GenesisWheelLoaderBackend(cfg)
        ticks = cfg.physics_hz // CONTROL_HZ
        pol = make_policy(be, params, CONTROL_HZ)
        be.connect()
        obs = be.reset()
        pol.reset()
        fr = Frames(s, 5)
        for k in range(int(160 * CONTROL_HZ)):
            act = pol.act(obs)
            be.send_action(act)
            obs = be.step(ticks)
            g = be.ground_truth()
            fr.add(k, obs.stamp.ns / 1e9, pol.phase,
                   {sf.name.removeprefix("camera_"): sf.payload for sf in obs.sensors},
                   pass_k=pol.pass_k, truck_m3=g.truck_volume,
                   rim_over_m=float(be.truck_load.hf.height.max() - be.truck_load.floor
                                    - cfg.truck.side_height),
                   rim_overflow_m3=float(g.truck_rim_overflow))
            if pol.phase == "back_off" and pol.pass_k >= 1 and pol.phase_t > 3.5:
                break
        fr.save(model="cad_wl", plant="cad", material="crushed_stone", truck="cad_truck",
                rim_m=float(cfg.truck.side_height), phases=pol.log)
        be.disconnect()
    f = pick(s, "back_off", 3.0, nth=1)
    a = label(frame(s, f, "bed").crop((160, 0, 1120, 540)),
              f"bed  after pass 2  {f['truck_m3']:.2f} m3", 30)
    b = label(frame(s, f, "rim").crop((160, 0, 1120, 540)),
              f"low side view  peak {f['rim_over_m']:+.2f} m vs rim", 30)
    save_jpeg(tile([a, b], 1, width=960), OUT / "vessel_heap.jpg")


def shot_scenery(compose_only: bool) -> None:
    for on in (True, False):
        s = f"tm_scenery_{int(on)}"
        if not compose_only:
            run_wl(s, ("overview",), (1280, 720), "balanced", 12.0, 2, stop_phase="crowd",
                   scenery=on)
    ims = []
    for on in (True, False):
        s = f"tm_scenery_{int(on)}"
        f = load_index(s)[-1]
        im = frame(s, f, "overview")
        # the loader and the T0 pile are small in the overview: enlarge them (same box both runs)
        im = inset(im, (560, 300, 800, 420), 2.2, "zoom x2.2")
        ims.append(label(im, f"scenery={on}  t={f['t']:.2f}s" + ("" if on else "  (T0 pile only)"),
                         30))
    save_jpeg(tile(ims, 1, width=960), OUT / "scenery_vs_ledger.jpg")


SHOTS = {n.removeprefix("shot_"): f for n, f in globals().items() if n.startswith("shot_")}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("shots", nargs="+", choices=sorted(SHOTS) + ["all"])
    ap.add_argument("--compose-only", action="store_true")
    args = ap.parse_args()
    for n in (sorted(SHOTS) if "all" in args.shots else args.shots):
        if not args.compose_only:
            check_docker()
        SHOTS[n](args.compose_only)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
