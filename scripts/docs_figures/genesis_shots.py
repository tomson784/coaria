"""Genesis screenshots for the docs (docs/images/<doc>/*.jpg). GPU; one Genesis process at a time.

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/genesis_shots.py <shot>

Shots (each runs one short scenario with the same building blocks as the scripts/run_*.py entry
points, keeps a frame every few control steps in memory, writes the candidates and an index to
outputs/docs_shots/<shot>/ and composes the doc image from frames picked by policy phase):

  dig_crowd       cad_wl in the soil pile at crowd/curl, closeup + side    -> algorithms/
  support_boxes   cad_wl at crowd/curl, wheel-support boxes drawn translucent (frame with the highest
                  support)
  camera_presets  the six wheel-loader camera presets at one tick (3 x 2), cad_wl
  ego_cameras     body-fixed forward-facing robot ego camera "ego" (VLA policy view) of cad_wl (crowd / reverse),
                  cad_backhoe (dig / dump), cad_dozer, cad_truck (3 x 2)
  truck_bed       cad_wl + cad_truck: truck bed after pass 1 / pass 2 and the side view at the dump
  backhoe_strip   cad_backhoe penetrate / curl / swing_dump / dump (2 x 2)  -> demo_motion/
  dozer_berm      cad_dozer mid-push
  truck_conveyor  cad_truck under the belt conveyor (load) and at the tip
  fleet           public CAD fleet overview while both trucks load (report.json kept)
  fleet_gantt     phase chart + bed loads of that fleet run (matplotlib; run after fleet)
  cad_lineup      cad_wl / cad_backhoe / cad_dozer / cad_truck (scripts/preview_cad_models.py)
                                                                           -> extending/
  --compose-only  re-compose from the saved candidates (no Genesis run)

Only the public models (assets/models cad_*).
The wheel-loader shots use cad_wl with the assets/models plant (plant="cad"), the defaults of
scripts/run_dig.py and scripts/run_truck_loading.py.
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
SCRATCH = ROOT / "outputs" / "docs_shots"
IMAGES = ROOT / "docs" / "images"
CONTROL_HZ = 20


# ----------------------------------------------------------------------------- image helpers
def _font(size: int):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def label(img: Image.Image, text: str, size: int = 30) -> Image.Image:
    """Top-left label on a dark box (English: matplotlib/PIL may lack Japanese fonts)."""
    img = img.copy()
    d = ImageDraw.Draw(img)
    f = _font(size)
    x0, y0, x1, y1 = d.textbbox((12, 8), text, font=f)
    d.rectangle((x0 - 8, y0 - 6, x1 + 8, y1 + 6), fill=(0, 0, 0))
    d.text((12, 8), text, font=f, fill=(255, 255, 255))
    return img


def tile(imgs: list[Image.Image], cols: int, width: int = 1280, gap: int = 4) -> Image.Image:
    tw = (width - gap * (cols - 1)) // cols
    ims = [im.resize((tw, round(im.height * tw / im.width)), Image.LANCZOS) for im in imgs]
    rows = [ims[j:j + cols] for j in range(0, len(ims), cols)]
    hs = [max(im.height for im in r) for r in rows]
    sheet = Image.new("RGB", (width, sum(hs) + gap * (len(rows) - 1)), (255, 255, 255))
    y = 0
    for r, h in zip(rows, hs):
        for i, im in enumerate(r):
            sheet.paste(im, (i * (tw + gap), y))
        y += h + gap
    return sheet


def save_jpeg(img: Image.Image, path: Path, max_kb: int = 350) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if img.width > 1280:
        img = img.resize((1280, round(img.height * 1280 / img.width)), Image.LANCZOS)
    for q in (85, 80, 75, 70):
        img.save(path, quality=q, optimize=True)
        if path.stat().st_size <= max_kb * 1024:
            break
    print(f"{path.relative_to(ROOT)} {img.size} {path.stat().st_size / 1024:.0f} KB q{q}")


class Frames:
    """Frames kept every `stride` control steps plus their time and phase; saved as candidates."""

    def __init__(self, shot: str, stride: int):
        self.dir = SCRATCH / shot
        self.dir.mkdir(parents=True, exist_ok=True)
        self.stride = stride
        self.index: list[dict] = []

    def add(self, k: int, t: float, phase: str, imgs: dict[str, np.ndarray], **extra) -> None:
        if k % self.stride:
            return
        for cam, a in imgs.items():
            Image.fromarray(np.asarray(a)[..., :3]).save(self.dir / f"{k:05d}_{cam}.jpg",
                                                         quality=92)
        self.index.append({"k": k, "t": round(t, 2), "phase": phase, "cams": list(imgs),
                           **extra})

    def save(self, **meta) -> None:
        (self.dir / "index.json").write_text(json.dumps({"frames": self.index, **meta},
                                                        indent=1, default=float))


def load_index(shot: str) -> list[dict]:
    return json.loads((SCRATCH / shot / "index.json").read_text())["frames"]


def pick(shot: str, phase: str, after_s: float = 0.0, nth: int = 0, key: str = "phase") -> dict:
    """Frame `after_s` seconds after the nth start of `phase` (by the index)."""
    idx = load_index(shot)
    starts = [i for i, f in enumerate(idx) if f[key] == phase
              and (i == 0 or idx[i - 1][key] != phase)]
    if len(starts) <= nth:
        raise SystemExit(f"{shot}: phase {phase!r} #{nth} not found")
    t0 = idx[starts[nth]]["t"]
    return min(idx, key=lambda f: abs(f["t"] - (t0 + after_s)))


def frame(shot: str, f: dict, cam: str) -> Image.Image:
    return Image.open(SCRATCH / shot / f"{f['k']:05d}_{cam}.jpg").convert("RGB")


def check_docker() -> None:
    out = subprocess.run(["docker", "ps", "-q"], check=False, capture_output=True,
                         text=True).stdout.strip()
    if out:
        raise SystemExit("docker containers are running (bench/profile?): wait for them to end")


# ----------------------------------------------------------------------------- wheel loader dig
def run_dig(shot: str, cams: tuple[str, ...], res: tuple[int, int], quality: str,
            seconds: float, stride: int, stop_phase: str | None = None, on_step=None,
            model: str = "cad_wl", material: str = "soil", camera_fixed: dict | None = None,
            plant: str = "cad") -> None:
    """Same set-up as scripts/run_dig.py (GenesisWheelLoaderBackend + WheelLoaderDigPolicy)."""
    sys.path.insert(0, str(ROOT / "scripts"))
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    from coaria.robots.wheel_loader import MODELS
    penetration = 3.0  # as scripts/run_dig.py
    cfg = GenesisWLConfig(model=model, material=material, cameras=cams, camera_res=res,
                          render_quality=quality, render_mode="sync", device="cpu",
                          camera_fixed=dict(camera_fixed or {}), plant=plant)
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
    t_start = time.perf_counter()
    for k in range(int(seconds * CONTROL_HZ)):
        act = pol.act(obs)
        be.send_action(act)
        obs = be.step(ticks)
        if on_step is not None:
            on_step(be, k)
        imgs = {sf.name.removeprefix("camera_"): sf.payload for sf in obs.sensors}
        gt = be.ground_truth()
        fr.add(k, obs.stamp.ns / 1e9, pol.phase, imgs, payload_kg=gt.payload_mass,
               support_max_m=float(np.max(gt.wheel_support_h)))
        if (pol.phase == "done" and pol.phase_t > 1.0) or (stop_phase and pol.phase == stop_phase):
            break
    fr.save(model=model, material=material, plant=plant, quality=quality, cameras=list(cams),
            res=list(res), wall_s=time.perf_counter() - t_start, phases=pol.log)
    be.disconnect()


# ----------------------------------------------------------------------------- shots
def shot_dig_crowd(compose_only: bool) -> None:
    s = "dig_crowd"
    if not compose_only:
        run_dig(s, ("closeup", "side"), (1280, 720), "balanced", 22.0, 2, stop_phase="reverse")
    f1 = pick(s, "crowd", 0.6)
    f2 = pick(s, "curl", 0.2)
    a = label(frame(s, f1, "closeup"), f"closeup  crowd  t={f1['t']:.1f}s")
    # the fixed side camera is far: crop around the machine and the pile
    b = label(frame(s, f2, "side").crop((200, 105, 1040, 578)), f"side  curl  t={f2['t']:.1f}s")
    save_jpeg(tile([a, b], 1), IMAGES / "algorithms" / "cad_wl_crowd_closeup.jpg")


def shot_support_boxes(compose_only: bool) -> None:
    """Wheel-support boxes (normally invisible colliders) drawn as translucent debug meshes."""
    s = "support_boxes"
    if not compose_only:
        import trimesh
        drawn: list = []

        def on_step(be, k):
            for o in drawn:
                be.vis.scene.clear_debug_object(o)
            drawn.clear()
            if not np.any(be.gt.wheel_support_h > 0):
                return
            for e in be.patches:
                p = np.asarray(e.get_pos().cpu() if hasattr(e.get_pos(), "cpu") else e.get_pos(),
                               dtype=float).reshape(-1)[:3]
                q = np.asarray(e.get_quat().cpu() if hasattr(e.get_quat(), "cpu") else e.get_quat(),
                               dtype=float).reshape(-1)[:4]
                if p[0] < -100:  # parked
                    continue
                T = trimesh.transformations.quaternion_matrix(q)  # (w, x, y, z)
                T[:3, 3] = p
                m = trimesh.creation.box(extents=(2.0, 0.8, 1.0))
                m.visual.face_colors = (255, 40, 200, 150)
                drawn.append(be.vis.scene.draw_debug_mesh(m, T=T))
                lo, hi = np.array([-1.0, -0.4, -0.5]), np.array([1.0, 0.4, 0.5])
                w = trimesh.creation.box(bounds=np.stack([lo, hi]))
                for a, b in w.edges_unique:  # outline (the 12 box edges, not the diagonals)
                    if np.sum(np.abs(w.vertices[a] - w.vertices[b]) > 1e-6) != 1:
                        continue
                    p0, p1 = (T[:3, :3] @ w.vertices[[a, b]].T).T + T[:3, 3]
                    seg = trimesh.creation.cylinder(radius=0.02, segment=np.stack([p0, p1]))
                    seg.visual.face_colors = (255, 0, 160, 255)
                    drawn.append(be.vis.scene.draw_debug_mesh(seg))

        run_dig(s, ("support",), (1280, 720), "fast", 14.0, 2, stop_phase="curl",
                on_step=on_step, camera_fixed={"support": ((3.5, -10.6, 1.8), (8.6, -0.5, 0.6))})
    f = max(load_index(s), key=lambda f: f["support_max_m"])
    img = label(frame(s, f, "support").crop((0, 0, 1280, 580)),
                f"wheel support boxes  t={f['t']:.1f}s")
    save_jpeg(img, IMAGES / "algorithms" / "wheel_support_boxes.jpg")


def shot_camera_presets(compose_only: bool) -> None:
    s = "camera_presets"
    cams = ("side", "front", "chase", "closeup", "overview", "cab")
    if not compose_only:
        run_dig(s, cams, (640, 360), "fast", 16.0, 10, stop_phase="curl")
    f = pick(s, "crowd", 1.5)
    save_jpeg(tile([label(frame(s, f, c), c, 26) for c in cams], 3),
              IMAGES / "algorithms" / "camera_presets.jpg")


def shot_ego_cameras(compose_only: bool) -> None:
    """Forward-facing robot ego camera "ego" (coaria.robots.camera_mounts) beside chase, per machine."""
    cams = ("ego", "chase")
    runs = {"ego_cad_wl": ("dig", "cad_wl"),
            "ego_backhoe": ("site", "cad_backhoe"), "ego_dozer": ("site", "cad_dozer"),
            "ego_truck": ("site", "cad_truck")}
    if not compose_only:
        for shot, (kind, m) in runs.items():
            if kind == "dig":
                # past curl: the second wheel-loader tile shows the filled bucket
                run_dig(shot, cams, (640, 360), "fast", 22.0, 5, stop_phase="dump_raise",
                        model=m)
            elif m == "cad_backhoe":
                run_site(shot, m, cams, (640, 360), 40.0, 4, cycles=1)
            else:
                run_site(shot, m, cams, (640, 360), 30.0, 5)
    sel = [("ego_cad_wl", pick("ego_cad_wl", "crowd", 1.0), "cad_wl  crowd"),
           ("ego_cad_wl", pick("ego_cad_wl", "reverse", 1.0), "cad_wl  reverse"),
           ("ego_backhoe", pick("ego_backhoe", "penetrate", 0.4), "cad_backhoe  penetrate"),
           ("ego_backhoe", pick("ego_backhoe", "dump", 1.0), "cad_backhoe  dump"),
           ("ego_dozer", pick("ego_dozer", "push", 6.0), "cad_dozer  push"),
           ("ego_truck", pick("ego_truck", "load", 10.0), "cad_truck  load")]
    save_jpeg(tile([label(frame(s, f, "ego"), f"ego  {t}  t={f['t']:.1f}s", 24)
                    for s, f, t in sel], 3), IMAGES / "algorithms" / "ego_cameras.jpg")
    s, f, t = sel[2]
    save_jpeg(tile([label(frame(s, f, "ego"), f"ego  {t}", 24),
                    label(frame(s, f, "chase"), "chase  (same tick)", 24)], 2),
              IMAGES / "algorithms" / "ego_vs_chase.jpg")


def shot_truck_bed(compose_only: bool) -> None:
    """Same set-up as scripts/run_truck_loading.py (cad_wl, crushed stone, cad_truck, plant cad,
    2 passes)."""
    s = "truck_bed"
    cams = ("bed", "truck_side")
    if not compose_only:
        from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
        from coaria.backends.truck_scenario import make_policy, truck_loading_config
        cfg, params = truck_loading_config("cad_wl", "crushed_stone", 2, truck="cad_truck",
                                           plant="cad", cameras=cams,
                                           camera_res=(960, 540), render_quality="fast",
                                           render_mode="sync")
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
                   pass_k=pol.pass_k, truck_m3=g.truck_volume)
            if pol.phase == "done" and pol.phase_t > 1.0:
                break
        fr.save(model="cad_wl", material="crushed_stone", truck="cad_truck", plant="cad",
                phases=pol.log)
        be.disconnect()
    # after each pass: back_off + 3 s (the bucket has left the bed)
    a1, a2 = pick(s, "back_off", 3.0, nth=0), pick(s, "back_off", 3.0, nth=1)
    mid = pick(s, "dump", 1.5, nth=1)
    bed = (270, 30, 890, 525)  # cad_truck + cad_wl in the fixed bed camera
    a = label(frame(s, a1, "bed").crop(bed), f"pass 1  {a1['truck_m3']:.1f} m3", 30)
    b = label(frame(s, a2, "bed").crop(bed), f"pass 2  {a2['truck_m3']:.1f} m3", 30)
    c = label(frame(s, mid, "truck_side").crop((250, 100, 890, 460)),
              f"truck_side  dump (pass 2)  t={mid['t']:.0f}s", 18)
    save_jpeg(tile([tile([a, b], 2), c], 1), IMAGES / "algorithms" / "truck_bed_passes.jpg")


def run_site(shot: str, machine: str, cams: tuple[str, ...], res: tuple[int, int],
             seconds: float, stride: int, extra_cameras: dict | None = None, **kw) -> None:
    """Same set-up as scripts/run_site.py (build_scenario + SiteSimulator)."""
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(machine, cameras=cams, camera_res=res, render_quality="fast",
                                 **{"motion": "kinematic", **kw})
    cfg.camera_fixed.update(extra_cameras or {})
    sim = SiteSimulator(cfg)
    ticks = cfg.physics_hz // CONTROL_HZ
    sim._build()
    st = sim.state()
    fr = Frames(shot, stride)
    for k in range(int(seconds * CONTROL_HZ)):
        sim.send(policy.act(st))
        st = sim.step(ticks)
        g = sim.ground_truth()
        fr.add(k, st.t, policy.phase, {c: sim.frames[c] for c in cams},
               payload_m3=g.payload_volume, vessel_m3=g.vessel_volume, conveyor=int(st.conveyor_on))
        if policy.phase == "done" and policy.phase_t > 1.0:
            break
    fr.save(machine=machine, phases=policy.log)


def shot_backhoe_strip(compose_only: bool) -> None:
    s = "backhoe_strip"
    if not compose_only:
        run_site(s, "cad_backhoe", ("side",), (960, 540), 40.0, 4, cycles=1)
    fs = [pick(s, "penetrate", 0.4), pick(s, "curl", 0.8), pick(s, "swing_dump", 1.5),
          pick(s, "dump", 1.5)]
    crop = (150, 90, 790, 450)
    save_jpeg(tile([label(frame(s, f, "side").crop(crop), f"{f['phase']}  t={f['t']:.1f}s", 30)
                    for f in fs], 2), IMAGES / "demo_motion" / "cad_backhoe_strip.jpg")


def shot_dozer_berm(compose_only: bool) -> None:
    s = "dozer_berm"
    if not compose_only:
        run_site(s, "cad_dozer", ("chase", "closeup"), (1280, 720), 40.0, 4)
    f = pick(s, "push", 6.0)
    a = label(frame(s, f, "chase").crop((240, 140, 1040, 590)), f"chase  push  t={f['t']:.0f}s")
    b = label(frame(s, f, "closeup").crop((140, 60, 940, 510)), "closeup  (same tick)")
    save_jpeg(tile([a, b], 1), IMAGES / "demo_motion" / "cad_dozer_berm.jpg")


def shot_truck_conveyor(compose_only: bool) -> None:
    s = "truck_conveyor"
    if not compose_only:
        # "near": a fixed view closer than the scenario's side camera (stream and vessel heap)
        run_site(s, "cad_truck", ("near", "chase"), (1280, 720), 90.0, 5,
                 extra_cameras={"near": ((9.0, 9.0, 6.5), (2.0, -0.8, 1.8))})
    fl = pick(s, "load", 10.0)
    ft = pick(s, "tip", 4.0)
    a = label(frame(s, fl, "near"), f"load  t={fl['t']:.0f}s  vessel {fl['vessel_m3']:.1f} m3")
    b = label(frame(s, ft, "chase"), f"chase  tip  t={ft['t']:.0f}s")
    save_jpeg(tile([a, b], 1), IMAGES / "demo_motion" / "cad_truck_conveyor.jpg")


def shot_fleet(compose_only: bool) -> None:
    """Same set-up as scripts/run_fleet.py --models cad; keeps report.json for the Gantt chart."""
    s = "fleet"
    if not compose_only:
        from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
        cfg = FleetConfig(cameras=("overview",), camera_res=(1280, 720),
                          out_dir=str(SCRATCH / s), excavator="cad_backhoe", loader="cad_wl",
                          truck="cad_truck", plant="cad", motion="kinematic")
        sim = FleetSimulator(cfg)
        sim._render()
        fr = Frames(s, 10)
        k, t_done = 0, None
        while sim.t < 150.0 and (t_done is None or sim.t < t_done + 3.0):
            if t_done is None and sim.finished():
                t_done = sim.t
            sim.step()
            ta, tb = sim.trucks
            fr.add(k, sim.t, f"{ta.phase}/{tb.phase}", {"overview": sim.frames["overview"]},
                   truck_a=ta.phase, truck_b=tb.phase, a_m3=ta.load.volume, b_m3=tb.load.volume)
            k += 1
        rho = sim.material.density
        report = {
            "models": {"excavator": cfg.excavator, "loader": cfg.loader, "truck": cfg.truck,
                       "plant": cfg.plant}, "sim_s": sim.t,
            "excavator_cycles": cfg.excavator_cycles, "loader_passes": cfg.loader_passes,
            "truck_a": {"log": ta.log, "load_m3": ta.load.volume, "load_kg": ta.load.volume * rho},
            "truck_b": {"log": tb.log, "load_m3": tb.load.volume, "load_kg": tb.load.volume * rho},
            "events": sim.events, "excavator_phases": sim.exc_policy.log,
            "loader_phases": sim.loader_policy.log,
            "note": "kinematic machines (no dynamics); demo layout, not site data"}
        (SCRATCH / s / "report.json").write_text(json.dumps(report, indent=1, default=float))
        fr.save()
    idx = load_index(s)
    # both trucks parked and already holding material (both machines loading)
    cand = [f for f in idx if f["truck_a"] == f["truck_b"] == "parked"
            and min(f["a_m3"], f["b_m3"]) > 0.5] or idx
    f = cand[len(cand) // 2]
    img = label(frame(s, f, "overview"),
                f"t={f['t']:.0f}s  truck A {f['a_m3']:.1f} m3  truck B {f['b_m3']:.1f} m3", 28)
    save_jpeg(img, IMAGES / "demo_motion" / "fleet_cad_overview.jpg")


def shot_fleet_gantt(compose_only: bool) -> None:
    """Phase chart of the fleet run above (reads outputs/docs_shots/fleet/report.json and
    index.json; no Genesis). Phases grouped into four kinds; dispatch events as vertical lines."""
    sys.path.insert(0, str(Path(__file__).parent))
    import _style  # noqa: F401  (rcParams)
    import matplotlib.pyplot as plt
    from _style import INK2, C, save
    r = json.loads((SCRATCH / "fleet" / "report.json").read_text())
    idx = load_index("fleet")
    end = r["sim_s"]
    kind = {"dig / fill": ("penetrate", "dig", "curl", "crowd"),
            "dump": ("dump",),
            "parked / idle": ("parked", "park", "done"),
            "move / swing": ()}
    col = {"dig / fill": C[1], "dump": C[2], "parked / idle": "#bbbbbb", "move / swing": C[0]}

    def k_of(ph):
        return next((k for k, v in kind.items() if ph in v), "move / swing")

    rows = [("excavator", [(t, ph) for ph, t in r["excavator_phases"]]),
            ("loader", [(t, ph) for t, ph in r["loader_phases"]]),
            ("truck A", [tuple(x) for x in r["truck_a"]["log"]]),
            ("truck B", [tuple(x) for x in r["truck_b"]["log"]])]
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(10, 6.2), sharex=True,
                                  gridspec_kw={"height_ratios": [3, 2]})
    for y, (name, log) in enumerate(rows):
        if name.startswith("truck"):
            log = [(0.0, "approach")] + log
        for i, (t0, ph) in enumerate(log):
            t1 = log[i + 1][0] if i + 1 < len(log) else end
            if ph == "gone":
                continue
            ax.barh(y, t1 - t0, left=t0, height=0.6, color=col[k_of(ph)], edgecolor="white",
                    linewidth=0.6)
    ax.set_yticks(range(len(rows)), [n for n, _ in rows])
    ax.invert_yaxis()
    ax.grid(axis="y", visible=False)
    for t, ev in r["events"]:
        for a in (ax, ax2):
            a.axvline(t, color=INK2, ls="--", lw=1.2)
        ax.text(t, -0.55, ev, rotation=0, ha="center", va="bottom", fontsize=11, color=INK2)
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=col[k]) for k in col],
              labels=list(col), ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.02),
              fontsize=11)
    ts = [f["t"] for f in idx]
    ax2.plot(ts, [f["a_m3"] for f in idx], color=C[5], label="truck A (excavator)")
    ax2.plot(ts, [f["b_m3"] for f in idx], color=C[6], label="truck B (loader)")
    ax2.set_ylabel("bed load [m3]")
    ax2.set_xlabel("sim time [s]")
    ax2.legend(loc="upper left")
    ax.set_title("Fleet (public CAD models, kinematic): phases and dispatch", pad=26)
    fig.tight_layout()
    save(fig, "demo_motion", "fleet_gantt.png")


def shot_cad_lineup(compose_only: bool) -> None:
    s = "cad_lineup"
    names = ["cad_wl", "cad_backhoe", "cad_dozer", "cad_truck"]
    out = SCRATCH / s
    if not compose_only:
        subprocess.run([sys.executable, str(ROOT / "scripts" / "preview_cad_models.py"),
                        "--out", str(out), "--models", ",".join(names), "--res", "640x420"],
                       check=True, cwd=ROOT)
    sheet = np.asarray(Image.open(out / "preview.jpg").convert("RGB"))
    h = sheet.shape[0] // len(names)
    tiles = []
    for i, n in enumerate(names):  # three-quarter view of the default pose (column 2 of 6)
        tiles.append(label(Image.fromarray(sheet[i * h:(i + 1) * h, 640:2 * 640]), n, 30))
    save_jpeg(tile(tiles, 2), IMAGES / "extending" / "cad_models_lineup.jpg")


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
