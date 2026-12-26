"""Check a machine package before using it (docs/extending/tutorial_own_machine.md).

    python -m coaria.machines.check examples/machine_package/sample_excavator [--run 20]

1. reads and validates `coaria_machine.toml` (every key) and registers the package;
2. prints the joints of each role: URDF joint, axis, limits and rate limit after COARIA's
   preparation (frames turned to the machine axes, `flip`), and what a positive value must do;
3. builds the machine (URDF names against the manifest, tool outline from the tool mesh) and
   prints what the kind needs checked: excavator / dozer: the drives; wheel loader: the wheel
   contact at the spawn height and the cutting-edge height over the dig demo's boom angles
   (the start for scripts/calibrate_dig_boom.py); dump truck: the vessel joint's sign, the
   hinge and the [bed] floor against the bed mesh;
4. draws `check.png` in the output directory (default outputs/machine_check/<name>/): side
   views of the machine (zero pose and the demo pose, joint origins marked; the ground at
   z = 0) and a section: excavator / dozer / wheel loader: the tool mesh cut at y = 0 against
   the T0 outline (envelope), the drawn inner outline, the MPM collision plates, the cutting
   edge and the lip; dump truck: the bed mesh cut at y = 0 against the [bed] floor box;
5. loads the package's converter and sensor suites with the machine's joint schema;
6. `--run S`: S seconds of the kinematic demo, headless on the CPU (excavator / dozer / dump
   truck: no Genesis scene unless the grain pool is on, `--grains 0` keeps it off; wheel
   loader: a Genesis CPU scene), and prints the carried volume. A custom machine
   (`coaria.machines.check_custom`): the report of step 3 adds the drive modes, efforts against
   the holding torques and the tool capacity per joint limit; the figure adds a front view;
   `--run` is a joint-level step procedure (`--motion`, dynamic by default when a joint is in
   torque mode).

Exit code 0 when every step passed, 1 otherwise (the failing step is printed).
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

# what a positive joint value does (the COARIA conventions, docs/extending/
# machine_package_format.md)
POSITIVE = {"swing": "turns the upper structure left (counter-clockwise from above)",
            "boom": "raises the boom", "arm": "swings the arm out (away from the machine)",
            "bucket": "curls the bucket (closes it)", "lift": "lowers the blade",
            "tilt": "rolls the blade about the forward axis (left end up)",
            "steer": "turns the front frame left (articulation)",
            "vessel": "lowers the bed (negative tips it up: the front rises)"}
DIG_BOOMS = (-0.10, -0.05, 0.0, 0.05, 0.10, 0.15)  # rad: the edge-height table (wheel loader)


def _step(n: int, text: str) -> None:
    print(f"\n[{n}] {text}")


def describe(spec) -> list[str]:
    """Joint table of a site machine spec (normalised URDF). A custom machine: its
    [joints.<role>] positive text and drive mode."""
    kin = spec.kinematics()
    rows = []
    drive = spec.extra.get("drive", {}) if getattr(spec, "kind", "") == "custom" else {}
    for role, jn in spec.joints.items():
        j = kin.joints[jn]
        lo, hi = (j.lower, j.upper) if j.type != "continuous" else (-np.inf, np.inf)
        if role in drive:
            pos = drive[role]["positive"] or "(no `positive` text in the manifest)"
            mode = f" [{drive[role]['mode']}]"
        else:
            pos, mode = POSITIVE.get(role, ""), ""
        rows.append(f"  {role:<7} {jn:<16} {j.type:<10} axis {np.round(j.axis, 3).tolist()!s:<18}"
                    f" limits [{lo:+.3f}, {hi:+.3f}] rad  rate <= {spec.joint_speed[role]:.2f}"
                    f" rad/s{mode}  + {pos}")
    return rows


def _side_view(ax, spec, q: dict, title: str, z0: float = 0.0, marks=()) -> None:
    """Side view seen from the right (-y); the root link at height z0 (the ground at z = 0);
    `marks`: (x, z, label) points in the root frame."""
    from coaria.robots.cad_models import cad_model, merged_mesh
    m = cad_model(spec.cad)
    mesh = merged_mesh(m, q)
    v, f = np.asarray(mesh.vertices) + [0.0, 0.0, z0], np.asarray(mesh.faces)
    col = np.asarray(mesh.visual.vertex_colors)[f[:, 0], :3] / 255.0
    depth = v[f].mean(axis=1)[:, 1]
    order = np.argsort(-depth)  # far side (+y) first: seen from -y (the machine's right)
    from matplotlib.collections import PolyCollection
    ax.add_collection(PolyCollection(v[f][order][:, :, [0, 2]], facecolors=col[order],
                                     edgecolors=col[order], linewidths=0.2))
    kin = spec.kinematics()
    for role, jn in spec.joints.items():
        j = kin.joints[jn]
        T = kin.link_transform(j.child, q)
        ax.plot(T[0, 3], T[2, 3] + z0, "o", color="crimson", ms=4)
        ax.annotate(role, (T[0, 3], T[2, 3] + z0), textcoords="offset points", xytext=(4, 4),
                    fontsize=8, color="crimson")
    for x, z, label in marks:
        ax.plot(x, z + z0, "v", color="purple", ms=7)
        ax.annotate(label, (x, z + z0), textcoords="offset points", xytext=(4, -12),
                    fontsize=8, color="purple")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("x forward [m]")
    ax.set_ylabel("z up [m]")


def _tool_view(ax, spec) -> None:
    from coaria.robots.cad_models import cad_model, mesh_dir
    g = spec.tool.geometry
    path = mesh_dir(cad_model(spec.cad)) / f"{spec.tool.link}_visual.stl"
    import trimesh
    mesh = trimesh.load(path, force="mesh")
    sec = mesh.section(plane_origin=[0, 0, 0], plane_normal=[0, 1, 0])
    if sec is not None:
        for e in sec.discrete:
            ax.plot(e[:, 0], e[:, 2], color="0.35", lw=1.2)
        ax.plot([], [], color="0.35", lw=1.2, label="mesh section y = 0")

    def ring(p, **kw):
        p = np.asarray(p, float)
        ax.plot(np.r_[p[:, 0], p[0, 0]], np.r_[p[:, 1], p[0, 1]], **kw)

    ring(g.profile_xz, color="tab:blue", lw=1.5, label="T0 outline (envelope, ledger)")
    if g.inner_profile_xz is not None:
        ring(g.inner_profile_xz, color="tab:green", lw=1.0, ls="--", label="inner outline (drawn)")
    from coaria.terrain import tool_plates as TP
    if g.mode == "push":
        if g.blade_face_xz is not None:
            f = np.asarray(g.blade_face_xz, float)
            ax.plot(f[:, 0], f[:, 1], color="tab:orange", lw=2, label="blade face (MPM proxy)")
    else:
        for k, p in enumerate(TP.bucket_plates(g)):
            if isinstance(p, TP.PrismPlate):
                ring(p.poly_xz, color="tab:orange", lw=0.8,
                     label="MPM collision plates" if k == 0 else None)
            else:
                c, h, R = np.asarray(p.center, float), p.half, p.rotation
                corners = np.array([[sx * h[0], 0, sz * h[2]] for sx, sz in
                                    ((-1, -1), (1, -1), (1, 1), (-1, 1))]) @ R.T + c
                ring(corners[:, [0, 2]], color="tab:orange", lw=0.8,
                     label="MPM collision plates" if k == 0 else None)
    ax.plot(*g.edge_xz, "v", color="crimson", ms=8, label=f"edge_xz {tuple(g.edge_xz)}")
    ax.plot(*g.lip_xz, "^", color="purple", ms=8, label=f"lip_xz {tuple(g.lip_xz)}")
    ax.set_aspect("equal")
    ax.set_title(f"tool section: {spec.tool.link} (mode {g.mode}, width {g.width:.2f} m)",
                 fontsize=10)
    ax.set_xlabel("x [m] (tool link frame)")
    ax.set_ylabel("z [m]")
    ax.legend(fontsize=7, loc="best")


def figure(spec, init: dict, out: Path, kind: str = "", pkg=None) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 3, figsize=(17, 5.5))
    q0 = {jn: 0.0 for jn in spec.joints.values()}
    qi = {**q0, **{spec.joints[r]: v for r, v in init.items() if r in spec.joints}}
    z0 = getattr(spec, "z0", 0.0)
    if kind == "dump_truck":
        _truck_side(axs[0], spec, pkg, q0, f"{spec.name}: zero pose with [bed] (seen from -y)")
        _side_view(axs[1], spec, qi, f"demo tip pose {init}")
        _bed_view(axs[2], spec, pkg)
    else:
        marks0 = getattr(spec, "marks0", ())
        marks1 = getattr(spec, "marks1", ())
        _side_view(axs[0], spec, q0, f"{spec.name}: zero pose (seen from the right, -y)", z0,
                   marks0)
        _side_view(axs[1], spec, qi, f"demo pose {init}", z0, marks1)
        _tool_view(axs[2], spec)
    fig.tight_layout()
    out.mkdir(parents=True, exist_ok=True)
    p = out / "check.png"
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def _truck_side(ax, spec, pkg, q: dict, title: str) -> None:
    """Side view with the [bed] numbers drawn over the mesh: inner floor box up to the rim, the
    front guard, the cab box and the wheels of axles_x / wheel_radius."""
    _side_view(ax, spec, q, title)
    b = pkg.bed
    (x0, x1), fz, rim = b["floor_x"], b["floor_z"], b["floor_z"] + b["side_height"]
    ax.plot([x0, x0, x1, x1], [rim, fz, fz, b["floor_z"] + b["guard_height"]],
            color="tab:blue", lw=1.5, label="[bed] floor, tailgate / guard")
    ax.plot([x0, x1], [rim, rim], color="tab:blue", lw=0.8, ls="--", label="rim (side boards)")
    cx, cz = b["cab_x"], b["cab_z"]
    ax.plot([cx[0], cx[1], cx[1], cx[0], cx[0]], [cz[0], cz[0], cz[1], cz[1], cz[0]],
            color="tab:orange", lw=1.0, label="[bed] cab box")
    t = np.linspace(0, 2 * np.pi, 48)
    r = b["wheel_radius"]
    for k, ax_x in enumerate(b["axles_x"]):
        ax.plot(ax_x + r * np.cos(t), r + r * np.sin(t), color="tab:green", lw=1.0,
                label="[bed] axles_x / wheel_radius" if k == 0 else None)
    ax.legend(fontsize=7, loc="upper left")


def _bed_view(ax, spec, pkg) -> None:
    """The bed link mesh cut at y = 0 (bed link frame: the hinge at the origin) against the
    inner floor box the load ledger uses (vessel_box) and the pour lip."""
    import trimesh

    from coaria.robots.cad_models import cad_model, mesh_dir
    link = pkg.bed["link"]
    mesh = trimesh.load(mesh_dir(cad_model(spec.cad)) / f"{link}_visual.stl", force="mesh")
    sec = mesh.section(plane_origin=[0, 0, 0], plane_normal=[0, 1, 0])
    if sec is not None:
        for e in sec.discrete:
            ax.plot(e[:, 0], e[:, 2], color="0.35", lw=1.2)
        ax.plot([], [], color="0.35", lw=1.2, label="bed mesh section y = 0")
    (x0, x1), _, fz = spec.extra["vessel_box"]
    rim = fz + pkg.bed["side_height"]
    ax.plot([x0, x0, x1, x1, x0], [rim, fz, fz, rim, rim], color="tab:blue", lw=1.5,
            label="ledger floor box (floor_x, floor_z .. rim)")
    lx, _, lz = spec.extra["vessel_lip"]
    ax.plot(lx, lz, "v", color="crimson", ms=8, label=f"pour lip ({lx:.2f}, {lz:.2f})")
    ax.plot(0, 0, "o", color="purple", ms=6, label="vessel joint (hinge)")
    ax.set_aspect("equal")
    ax.set_title(f"bed section: {link} (bed link frame)", fontsize=10)
    ax.set_xlabel("x [m] (bed link frame)")
    ax.set_ylabel("z [m]")
    ax.legend(fontsize=7, loc="best")


class _WLView:
    """What the figure / joint table need of a wheel loader (WheelLoaderSpec + its package)."""

    def __init__(self, spec, pkg) -> None:
        from coaria.robots.site_machines import ToolSpec
        self.name, self.cad, self.wl = spec.name, spec.cad, spec
        self.joints = dict(pkg.joints)
        self.joint_speed = dict(pkg.joint_speed)
        self.tool = ToolSpec(spec.bucket_link, spec.bucket)
        self.z0 = spec.spawn_height

    def kinematics(self):
        from coaria.robots.cad_models import cad_model, urdf_text
        from coaria.robots.kinematics import URDFKinematics
        return URDFKinematics(urdf_text(cad_model(self.cad)))


def edge_point(view, q: dict) -> tuple[float, float]:
    """(x, z) of the cutting edge in the root frame for joint values q."""
    s = view.wl
    T = view.kinematics().link_transform(s.bucket_link, q)
    e = T[:3, :3] @ np.array([s.bucket.edge_xz[0], 0.0, s.bucket.edge_xz[1]]) + T[:3, 3]
    return float(e[0]), float(e[2])


def wheel_loader_report(view, pkg) -> list[str]:
    """Wheel contact at the spawn height and the edge height over the dig demo's boom angles."""
    from coaria.robots.packaged import DIG_ATTACK
    s, kin = view.wl, view.kinematics()
    rows = [(f"  spawn height {s.spawn_height:.3f} m (root link), wheel radius "
             f"{s.wheel_radius:.3f} m")]
    for jn in s.wheel_joints:
        T = kin.link_transform(kin.joints[jn].child, {})
        gap = s.spawn_height + T[2, 3] - s.wheel_radius
        rows.append(f"  {jn:<22} centre x {T[0, 3]:+.3f} z {T[2, 3] + s.spawn_height:.3f} m, "
                    f"bottom {gap:+.3f} m above the ground at spawn")
    rows.append("  (bottom should be 0 .. +0.05 m: below 0 the machine starts in the ground, "
                "more drops it)")
    rows.append(f"  cutting edge at the dig approach pose (bucket floor {DIG_ATTACK} rad down), "
                "kinematic, no tyre sag:")
    for b in DIG_BOOMS:
        x, z = edge_point(view, {s.boom_joint: b, s.bucket_joint: -b - DIG_ATTACK})
        rows.append(f"    boom {b:+.2f} rad: edge x {x:5.2f} m, z {z + s.spawn_height:+.3f} m")
    x, z = edge_point(view, {s.boom_joint: s.dig_boom,
                             s.bucket_joint: -s.dig_boom - DIG_ATTACK})
    src = "[demo] dig_boom" if "dig_boom" in pkg.demo else "default dig_boom"
    rows.append(f"  {src} {s.dig_boom:+.3f}: edge z {z + s.spawn_height:+.3f} m, edge_x0 "
                f"{s.edge_x0:.2f} m{' ([demo] edge_x0)' if 'edge_x0' in pkg.demo else ' (computed)'}")
    rows.append("  next: scripts/calibrate_dig_boom.py <name> <angles> measures the front-wheel "
                "and bucket loads in Genesis (tutorial)")
    return rows


def truck_report(spec, pkg) -> list[str]:
    """Vessel joint sign, the hinge and the [bed] floor against the bed mesh."""
    from coaria.robots.cad_models import cad_model, mesh_dir
    from coaria.robots.packaged import vessel_hinge
    kin = spec.kinematics()
    jn, link, b = spec.joints["vessel"], pkg.bed["link"], pkg.bed
    lo, hi = kin.limits(jn)
    hx, hz = vessel_hinge(pkg, spec.urdf_text())
    (x0, x1), _, fz = spec.extra["vessel_box"]
    front = np.array([x1, 0.0, fz, 1.0])
    z_lo = (kin.link_transform(link, {jn: lo}) @ front)[2]
    z_0 = (kin.link_transform(link, {}) @ front)[2]
    ok = z_lo > z_0 + 0.05
    sign = "(OK: negative tips it up)" if ok else "(WRONG: add the joint to [model] flip)"
    rows = [(f"  vessel joint {jn}: limits [{lo:+.3f}, {hi:+.3f}] rad; at {lo:+.3f} the bed "
             f"front is {z_lo - z_0:+.2f} m higher {sign}"),
            (f"  hinge at x {hx:+.3f} z {hz:.3f} m (truck frame); floor box in the bed frame x "
             f"[{x0:.3f}, {x1:.3f}], floor {fz:.3f} m above the hinge")]
    import trimesh
    mesh = trimesh.load(mesh_dir(cad_model(spec.cad)) / f"{link}_visual.stl", force="mesh")
    v = np.asarray(mesh.vertices)
    rows.append(f"  bed mesh x [{v[:, 0].min():.3f}, {v[:, 0].max():.3f}] (floor box with "
                f"walls [{x0 - b['wall']:.3f}, {x1 + b['wall']:.3f}]), y "
                f"[{v[:, 1].min():.3f}, {v[:, 1].max():.3f}] (floor_y {b['floor_y']} + walls)")
    sec = mesh.section(plane_origin=[(x0 + x1) / 2, 0, 0], plane_normal=[1, 0, 0])
    if sec is not None:
        pts = np.vstack(sec.discrete)
        mid = pts[np.abs(pts[:, 1]) < 0.25 * (b["floor_y"][1] - b["floor_y"][0])]
        under = mid[mid[:, 2] < fz + b["side_height"] / 2][:, 2] if len(mid) else []
        if len(under):
            top = float(np.max(under))
            verdict = ("OK" if abs(top - fz) < 0.03 else
                       f"differs by {top - fz:+.3f} m: set floor_z / floor_top_z to the drawn floor")
            rows.append(f"  mesh floor top under the bed centre {top:.3f} m (floor_z in the bed "
                        f"frame {fz:.3f}: {verdict})")
    return rows, ok


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m coaria.machines.check",
                                 description="check a COARIA machine package")
    ap.add_argument("package", help="package directory or its coaria_machine.toml")
    ap.add_argument("--out", default=None, help="output directory (default "
                    "outputs/machine_check/<name>)")
    ap.add_argument("--run", type=float, default=0.0, metavar="S",
                    help="also run S seconds of the kinematic demo (CPU, headless)")
    ap.add_argument("--grains", type=int, default=0,
                    help="rigid grain pool size for --run (default 0: no Genesis scene)")
    ap.add_argument("--motion", choices=["kinematic", "dynamic"], default=None,
                    help="custom machines: motion model of --run (default: dynamic "
                         "when a joint is in torque mode, else kinematic)")
    ap.add_argument("--no-figure", action="store_true")
    a = ap.parse_args(argv)
    from coaria.machines.package import PackageError, add_machine_file
    _step(1, f"manifest {a.package}")
    try:
        pkg = add_machine_file(a.package)
    except PackageError as e:
        print(f"FAILED: {e}")
        return 1
    print(f"  name {pkg.name}, kind {pkg.kind}, urdf {pkg.urdf}")
    _step(2, "joints after COARIA's preparation (normalised frames, flip applied)")
    try:
        if pkg.kind == "wheel_loader":
            from coaria.robots.wheel_loader import MODELS
            spec = _WLView(MODELS[pkg.name], pkg)  # step 3 as well: names, tool outline
        else:
            from coaria.robots.site_machines import site_machine
            spec = site_machine(pkg.name)
    except (ValueError, KeyError, OSError) as e:
        print(f"FAILED: {e}")
        return 1
    print("\n".join(describe(spec)))
    _step(3, {"wheel_loader": "wheel loader", "dump_truck": "dump truck",
              "custom": "custom machine"}.get(pkg.kind, "site machine"))
    failed = False
    if spec.tool is not None:
        g = spec.tool.geometry
        print(f"  tool {spec.tool.link}: mode {g.mode}, width {g.width:.3f} m, envelope "
              f"{len(g.profile_xz)} points, inner outline "
              f"{'yes' if g.inner_profile_xz else 'no'}, MPM plate outline "
              f"{'yes' if g.plate_outline_xz else 'no (envelope / shell)'}")
        given = [f"{k} {v:g}" for k in ("edge_thickness", "rake_deg", "edge_width")
                 if (v := getattr(g, k)) is not None]
        if given:
            if g.rake_deg is not None:
                from dataclasses import replace

                from coaria.terrain.resistance import tool_shape
                drawn = math.degrees(tool_shape(replace(g, rake_deg=None)).floor_angle)
                given.append(f"plate angle of the outline {drawn:.1f} deg")
            print(f"  tool for the wedge digging resistance: {', '.join(given)}")
    if pkg.kind == "wheel_loader":
        print("\n".join(wheel_loader_report(spec, pkg)))
    else:
        from coaria.backends.site_joint import drive_layout
        lay = drive_layout(pkg.name)
        print(f"  drives {lay.names}: radius {lay.radius} m, track {lay.track} m, limit "
              f"{lay.limit:.2f} rad/s")
    if pkg.kind == "dump_truck":
        rows, ok = truck_report(spec, pkg)
        print("\n".join(rows))
        failed = not ok
    if pkg.kind == "custom":
        from coaria.machines.check_custom import custom_report
        rows, ok = custom_report(spec, pkg)
        print("\n".join(rows))
        failed = failed or not ok
    out = Path(a.out) if a.out else Path("outputs") / "machine_check" / pkg.name
    if not a.no_figure:
        _step(4, "figure")
        init = {"excavator": {"boom": 0.4, "arm": -0.6, "bucket": 1.2},
                "dozer": {"lift": -0.3}}.get(pkg.kind, {})
        if pkg.kind == "wheel_loader":
            from coaria.robots.packaged import DIG_ATTACK
            w = spec.wl
            init = {"boom": round(w.dig_boom, 3), "bucket": round(-w.dig_boom - DIG_ATTACK, 3)}
            q = {w.boom_joint: init["boom"], w.bucket_joint: init["bucket"]}
            spec.marks1 = ((*edge_point(spec, q), "edge"),)
        elif pkg.kind == "dump_truck":
            lo = spec.kinematics().limits(spec.joints["vessel"])[0]
            init = {"vessel": max(-0.85, lo)}
        else:
            init.update(pkg.demo.get("init_joints", {}))
        if pkg.kind == "custom":
            from coaria.machines.check_custom import custom_figure
            print(f"  {custom_figure(spec, out, pkg.demo.get('init_joints'))}")
        else:
            print(f"  {figure(spec, init, out, pkg.kind, pkg)}")
    _step(5, "control I/O")
    try:
        from coaria.adapters.ros2.samples.teleop_mapping import machine_info
        from coaria.joint_io import load_converter
        info = machine_info(pkg.name)
        print(f"  joint schema {info.joint_schema.id}: "
              f"{[c.name for c in info.joint_schema.inputs]}")
        if pkg.converter:
            conv = load_converter("package", info)
            print(f"  converter {pkg.converter}: {conv.schema.id} "
                  f"{[c.name for c in conv.schema.inputs]} (neutral / fallback checked)")
        else:
            print("  no converter in [control] (the bridge's 'package' converter is identity)")
        from coaria.machine_io import load_suite
        for s in pkg.suites:
            suite = load_suite(s)
            print(f"  suite {suite.full_id}: {len(suite.sensors)} sensors "
                  f"({', '.join(x.name for x in suite.sensors)})")
    except (ValueError, TypeError, RuntimeError, FileNotFoundError) as e:
        print(f"FAILED: {e}")
        return 1
    if a.run > 0 and pkg.kind == "custom":
        from coaria.machines.check_custom import run_custom
        motion = a.motion or ("dynamic" if any(d["mode"] == "torque"
                                               for d in pkg.drive.values()) else "kinematic")
        _step(6, f"joint-level step procedure, {motion}, up to {a.run:g} s (CPU)")
        try:
            r = run_custom(pkg.name, a.run, motion)
        except ValueError as e:
            print(f"FAILED: {e}")
            return 1
        print("\n".join(r["rows"]))
        print(f"  simulated {r['sim_s']:.1f} s, wall {r['wall_s']:.1f} s")
    elif a.run > 0:
        _step(6, f"kinematic demo, {a.run:g} s (CPU)")
        try:
            r = (run_wl_demo(pkg.name, a.run) if pkg.kind == "wheel_loader"
                 else run_demo(pkg.name, a.run, a.grains))
        except ValueError as e:
            print(f"FAILED: {e}")
            return 1
        what = "bed load" if pkg.kind == "dump_truck" else "payload"
        print(f"  max {what} {r['max_payload_m3']:.3f} m3, volume error "
              f"{r['volume_rel_error']:.1e}, wall {r['wall_s']:.1f} s")
    if failed:
        print("\nFAILED (see step 3)")
        return 1
    print("\nOK")
    return 0


def run_demo(name: str, seconds: float, grains: int = 0) -> dict:
    """Headless kinematic demo of a site machine (the run_site.py loop without cameras)."""
    import time

    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(name, grain_pool=grains, device="cpu", motion="kinematic")
    sim = SiteSimulator(cfg)
    ticks = cfg.physics_hz // 20
    st = sim.state()
    if sim.n_grains:
        sim._build()
    peak, t0 = 0.0, time.perf_counter()
    for _ in range(int(seconds * 20)):
        sim.send(policy.act(st))
        st = sim.step(ticks)
        peak = max(peak, float(sim.ground_truth().payload_volume),
                   float(sim.vessel.volume) if sim.vessel is not None else 0.0)
        if policy.phase == "done":
            break
    sim.release_patch()
    v1 = sim.total_volume()
    fed = float(sim.gt.fed_volume)  # the conveyor's inflow (dump truck scene)
    return {"max_payload_m3": peak,
            "volume_rel_error": abs(v1 - sim.v0 - fed) / max(sim.v0 + fed, 1e-9),
            "wall_s": time.perf_counter() - t0}


def run_wl_demo(name: str, seconds: float) -> dict:
    """The kinematic dig of run_dig.py (Genesis CPU scene, no grains, no scenery)."""
    import time

    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model=name, motion="kinematic", grain_pool=0,
                                                   scenery=False))
    t0 = time.perf_counter()
    be.connect()
    obs = be.reset()
    c = be.cfg
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(
        dig_boom=be.spec.dig_boom,
        approach_distance=c.pile_center[0] - c.pile_radius + 3.0 - be.spec.edge_x0))
    v0 = be.terrain.total_volume()
    peak = 0.0
    for _ in range(int(seconds * 20)):
        be.send_action(pol.act(obs))
        obs = be.step(5)
        g = be.ground_truth()
        peak = max(peak, float(g.payload_mass) / be.material.density)
        if pol.phase == "done":
            break
    v1 = be.terrain.total_volume()
    be.disconnect()
    return {"max_payload_m3": peak, "volume_rel_error": abs(v1 - v0) / max(v0, 1e-9),
            "wall_s": time.perf_counter() - t0}


if __name__ == "__main__":
    sys.exit(main())
