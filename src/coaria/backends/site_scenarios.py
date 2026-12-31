"""Demo scenarios for the kinematic site machines (shared by scripts/run_site.py and tests).

Scenario geometry (pile sizes, conveyor position, camera poses) is demo data, not site data.
"""
from __future__ import annotations

import math
import tempfile
from dataclasses import replace
from pathlib import Path

import numpy as np

from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.parts.conveyor import ConveyorConfig
from coaria.backends.site_config import (  # noqa: F401 - re-exported
    PACKAGE_START_JOINTS,
    SITE_GRANULAR_SCENES,
    START_JOINTS,
    Pile,
    SiteConfig,
    granular_scenes,
    start_joints,
)
from coaria.core.naming import motion_arg
from coaria.policies.site_scripts import (
    DozerCutPolicy,
    DozerCutScenario,
    DozerPushPolicy,
    DozerScenario,
    DumpTruckLoadPolicy,
    DumpTruckScenario,
    ExcavatorDigPolicy,
    ExcavatorScenario,
    ExcavatorTrenchPolicy,
    TrenchScenario,
)
from coaria.robots.registry import DOZER, EXCAVATOR, WHEEL_LOADER, default_motion, machine_kind
from coaria.robots.site_machines import CAD_SITE_MACHINES as SITE_MACHINE_NAMES
from coaria.robots.site_machines import site_machine
from coaria.terrain.dig_area import check_dig_area, dig_rectangle


def build_scenario(machine: str, cycles: int = 3, **common):
    """Return (SiteConfig, policy). `common` goes to SiteConfig (cameras, camera_res, ...,
    granular options). With granular != "t0" (or an explicit granular_scene) the machine's
    particle scene is used: cad_backhoe "small_pile",
    cad_dozer "small_windrow", cad_truck "dump"; it sets the particle region / domain
    (cad_backhoe20 has none: ValueError). With `dig_area` an excavator digs a trench in the
    ground instead of a pile."""
    common = {"material": "crushed_stone", **common, "machine": machine}
    common["motion"] = motion_arg(common.get("motion"), common.pop("dynamics", None),
                                  "build_scenario", default=default_motion(machine))
    gscene = common.get("granular_scene", "")
    if common.get("granular", "t0") != "t0" or gscene:
        scenes = granular_scenes(machine)
        if scenes is None:
            raise ValueError(f"no particle scene for {machine!r} (available for "
                             f"{tuple(SITE_GRANULAR_SCENES)} and the machine packages)")
        gscene = gscene or scenes[0]
        if gscene not in scenes:
            raise ValueError(f"granular_scene {gscene!r} is not available for {machine} "
                             f"(available: {scenes})")
        common["granular_scene"] = gscene
    spec = site_machine(machine)
    from coaria.machines.package import find
    pkg = find(machine) if machine not in SITE_MACHINE_NAMES else None
    if common.get("dig_area") is not None:
        if spec.kind == DOZER and common.get("pit_entry"):
            return _cut_scenario(machine, spec, common, cycles, {} if pkg is None else pkg.demo)
        if spec.kind != EXCAVATOR:
            raise ValueError(f"dig_area is only for excavators, and with pit_entry for bulldozers, not "
                             f"{machine!r}")
        cfg, policy = build_scenario(cycles=cycles, **{**common, "dig_area": None})
        demo = {} if pkg is None else pkg.demo
        return _trench_scenario(replace(cfg, dig_area=common["dig_area"]), policy,
                                float(demo.get("scale", 1.0)), demo.get("scenario", {}))
    if pkg is not None:
        return _package_scenario(pkg, spec, common, gscene, cycles)
    if machine == "cad_backhoe":
        return _excavator_scenario(machine, spec, common, gscene, cycles)
    if machine == "cad_backhoe20":
        # 20 t class: the cad_backhoe cycle scaled by k = 2.2,
        # the ratio of the boom + arm lengths at q = 0 (boom pivot -> arm pivot -> bucket pin:
        # 5.70 + 2.90 = 8.60 m vs 2.47 + 1.43 = 3.90 m; boom pivot height 1.9 vs 0.9 m, bucket
        # pin -> tooth tip 1.66 vs 0.71 m). Lengths below = cad_backhoe x 2.2, rounded. The
        # zero-pose attitudes match (boom 30.0 vs 31.8 deg above level, bucket edge 47.7 vs
        # 47.0 deg from the arm line), so the bucket joint targets are cad_backhoe's except the
        # curl: 1.5, inside this bucket's upper limit 1.571 (cad_backhoe's 1.6 was clipped to the
        # limit, and the physical bucket held against it through curl and swing_dump); the arm
        # sits 0.14 rad further in at q = 0 (105 vs 97 deg below the boom line), so the start
        # pose has the arm 0.15 rad further out. Drag speed: 0.5 x 2.2 = 1.1 m/s at the same
        # joint speeds would leave little margin, so 0.9 m/s (provisional demo values).
        # The dump point is the scaled one (7.0 / 5.1 m). Until the upper structure's mass was
        # redistributed (scripts/fix_backhoe20_mass.py) the front-heavy export needed it
        # closer and lower (5.5 / 4.6 m): at 7.0 / 5.1 the physical machine rolled 1.3 deg
        # during the swing; with the counterweight 0.03 deg. Not scaled, for the
        # dynamic variant: the cuts are shallower (0.45 m + 0.2 m per pass, not 0.55 + 0.45),
        # which keeps the dig reaction below what the tracks hold (with the scaled cuts the
        # machine slid forward / tipped). Re-tried after the mass fix (2026-12-16): on
        # coarse_rock the scaled cuts rolled it 2-10 deg (one run each; 99 m/s^2 landings,
        # swing / boom at their limits for over 1,000 ticks), 0.5 + 0.3 m 6.7 deg; the carried
        # volume per cycle is the same with all of them (about 0.82 m3, the full bucket).
        k = 2.2
        sc = ExcavatorScenario(pile_center=(7.9, 0.0), pile_radius=4.4, pile_height=2.4,
                               pile_top_radius=1.1, dump_r=7.0, dump_z=5.1, depth0=0.45,
                               depth_step=0.2, dig_r0=8.6, dig_r1=4.8, dig_speed=0.9,
                               size=0.55 * k, bucket_angles=(-0.2, 1.0, 1.5, -0.6, 1.4),
                               home_rz=(5.7, 3.1))
        cfg = SiteConfig(**common, terrain_origin=(-6.5, -11.0), terrain_size=(22.0, 22.0),
                         piles=(Pile(sc.pile_center, sc.pile_radius, sc.pile_height,
                                     sc.pile_top_radius),),
                         start=(0.0, 0.0, 0.0),
                         init_joints=start_joints(machine),
                         camera_fixed={"side": ((4.5, -14.5, 6.0), (4.0, 2.0, 2.0)),
                                       "front": ((18.7, 9.9, 9.9), (3.3, 2.2, 2.2)),
                                       "overview": ((-16.5, -22.0, 19.8), (4.4, 2.2, 0.0))})
        return cfg, ExcavatorDigPolicy(spec, sc, cycles=cycles)
    if machine == "cad_dozer":
        return _dozer_scenario(machine, spec, common, gscene)
    if machine == "cad_truck":
        return _truck_scenario(spec, common, gscene)
    raise ValueError(f"unknown site machine {machine!r}")


def _truck_scenario(spec, common: dict, gscene: str, over: dict | None = None, src=None):
    """The dump-truck demo (cad_truck, a dump-truck package): loaded under the assets/models
    belt conveyor (head over the lane edge), then driven off and tipped. The load and dump
    points follow the truck's bed (vessel_box). `over`: a package's [demo.scenario]."""
    # dump truck loaded from the assets/models belt conveyor (head over the lane edge),
    # then driven off and tipped
    from coaria.backends import scene_assets as A
    T = A.cad_conveyor_pose(head=(2.0, -1.7, 0.0), tail=(2.0, -12.0, 0.0))
    tail, head = A.cad_conveyor_points(T)
    cv = ConveyorConfig(tail=tuple(map(float, tail)), head=tuple(map(float, head)),
                        model="cad")
    cfg = SiteConfig(**common, terrain_origin=(-14.0, -8.0), terrain_size=(36.0, 16.0),
                     conveyor=cv, start=(-12.0, 0.0, 0.0),
                     camera_fixed={"side": ((6.0, 19.0, 7.0), (6.0, 0.0, 2.0)),
                                   "front": ((18.0, -11.0, 8.0), (5.0, -1.0, 2.5)),
                                   "overview": ((-12.0, -26.0, 18.0), (6.0, -2.0, 1.0))})
    sim0 = SiteSimulator(replace(cfg, granular="t0", granular_scene=""))  # geometry only
    land = sim0.landing_point()
    box = spec.extra["vessel_box"]
    vT = sim0.vessel_T()
    vc = vT[:3, :3] @ np.array([(box[0][0] + box[0][1]) / 2, 0, 0]) + vT[:3, 3]
    load_x = float(cfg.start[0] + (land[0] - vc[0]))
    dump_x = load_x + 12.0
    if gscene == "dump":
        # particle domain around the bed at the dump spot, extended behind the bed (the
        # load pours out over the tailgate; probe: the flow reached a wall 4 m behind)
        hx = dump_x + (vT[0, 3] - cfg.start[0])  # hinge x when the base is at dump_x
        cfg = replace(cfg, granular_region=(round(float(hx) - 7.5, 1), -2.6,
                                                round(float(hx) + 6.3, 1), 2.6),
                      granular_z=(0.0, 6.5))
    sc = _scenario(DumpTruckScenario, {"load_x": load_x, "dump_x": dump_x, "creep": 1.2,
                                       "tip": -0.85}, over or {}, src)
    return cfg, DumpTruckLoadPolicy(spec, sc)


def _scaled(v, k: float):
    return tuple(_scaled(x, k) for x in v) if isinstance(v, tuple) else v * k


def _scaled_views(views: dict, k: float) -> dict:
    return {name: _scaled(v, k) for name, v in views.items()}


def _scenario(cls, defaults: dict, over: dict, src):
    """`cls(**defaults)` with the manifest's [demo.scenario] keys (unknown keys: ValueError)."""
    import dataclasses
    names = {f.name for f in dataclasses.fields(cls)} - {"truck"}
    bad = sorted(set(over) - names)
    if bad:
        raise ValueError(f"{src}: unknown [demo.scenario] key(s) {bad} for {cls.__name__} "
                         f"(fields: {sorted(names)})")
    kw = dict(defaults)
    for k, v in over.items():
        kw[k] = tuple(tuple(x) if isinstance(x, list) else x for x in v) \
            if isinstance(v, list) else v
    return cls(**kw)


def _custom_scenario(pkg, spec, common: dict):
    """Scene of a custom machine: flat ground of [demo] terrain_size with the [demo]
    piles, the machine at the origin facing +x, the idle policy (a custom machine has no
    built-in demo motion: its control is the developer's, through joint-level commands)."""
    from coaria.policies.idle import IdleSitePolicy
    demo = pkg.demo
    sx, sy = demo["terrain_size"]
    L = float(spec.track_length)
    piles = tuple(Pile((x, y), r, h) for x, y, r, h in demo["piles"])
    cfg = SiteConfig(**common, terrain_origin=(-sx / 3, -sy / 2), terrain_size=(sx, sy),
                     piles=piles, start=(0.0, 0.0, 0.0),
                     init_joints=start_joints(pkg.name),
                     camera_fixed={"side": ((L, -2.5 * L - 4.0, 2.5), (L, 0.0, 1.0)),
                                   "front": ((3.0 * L + 4.0, 2.0 * L, 3.0), (L, 0.0, 1.0)),
                                   "overview": ((-2.0 * L - 4.0, -3.0 * L - 5.0, 3.0 * L + 4.0),
                                                (L, 0.0, 0.0))})
    return cfg, IdleSitePolicy()


def _excavator_scenario(machine: str, spec, common: dict, gscene: str, cycles: int,
                        k: float = 1.0, over: dict | None = None, src=None):
    """Digging at a pile and dumping beside it: the scene of cad_backhoe (mini excavator class,
    about 3.9 t), lengths scaled by `k`. `over`: a package's [demo.scenario]."""
    d = {"pile_center": (3.6, 0.0), "pile_radius": 2.0, "pile_height": 1.1,
         "pile_top_radius": 0.5, "dump_r": 3.2, "dump_z": 2.3, "depth0": 0.25,
         "depth_step": 0.2, "dig_r0": 3.9, "dig_r1": 2.2, "dig_speed": 0.5, "size": 0.55,
         "home_rz": (2.6, 1.4)}
    if gscene == "small_pile":  # about 2.0 m3: fits the particle budget (24576 x 0.05^3)
        d.update(pile_radius=1.4, pile_height=0.7, pile_top_radius=0.4)
        common.update(granular_region=_scaled((-0.5, -2.0, 5.6, 4.5), k),
                      granular_z=_scaled((0.0, 3.2), k))
    d = {n: _scaled(v, k) for n, v in d.items()}
    d["bucket_angles"] = (-0.2, 1.0, 1.6, -0.6, 1.4)
    sc = _scenario(ExcavatorScenario, d, over or {}, src)
    cfg = SiteConfig(**common, terrain_origin=_scaled((-3.0, -5.0), k),
                     terrain_size=_scaled((10.0, 10.0), k),
                     piles=(Pile(sc.pile_center, sc.pile_radius, sc.pile_height,
                                 sc.pile_top_radius),),
                     start=(0.0, 0.0, 0.0), init_joints=start_joints(machine),
                     camera_fixed=_scaled_views({"side": ((2.0, -8.0, 3.5), (2.0, 1.0, 1.0)),
                                                 "front": ((8.5, 4.5, 4.5), (1.5, 1.0, 1.0)),
                                                 "overview": ((-7.5, -10.0, 9.0),
                                                              (2.0, 1.0, 0.0))}, k))
    return cfg, ExcavatorDigPolicy(spec, sc, cycles=cycles)


def _trench_scenario(cfg: SiteConfig, dig: ExcavatorDigPolicy, k: float, over: dict):
    """The scene `cfg` of an excavator at a pile (its policy `dig`) without the pile: the built-in
    motion digs a trench into the ground of `cfg.dig_area`. The terrain grows to hold the area.
    `k`: the lengths against those of cad_backhoe; `over`: a package's [demo.scenario]."""
    area = check_dig_area(cfg.dig_area, cfg.ground_soil)
    sc, big = dig.sc, cfg.machine == "cad_backhoe20"
    own = {"reach": (8.0, 5.0), "lift_rz": (5.6, 4.2), "layer": 0.25, "dig_speed": 0.7,
           "dump_z": 3.6, "depth": 1.5} if big else \
        {"reach": (3.6 * k, 2.5 * k), "lift_rz": (2.4 * k, 1.6 * k), "layer": 0.2 * k,
         "dig_speed": 0.45, "dump_z": 1.6 * k, "depth": 1.0 * k}
    own["depth"] = min(own["depth"], area[4])
    own.update({n: v for n, v in over.items() if n in own})
    sc = TrenchScenario(**{**vars(sc), **own}, area=area)
    sc = replace(sc, pile_height=0.0, dig_azimuths=(0.0,), dump_azimuths=(1.4, 1.55, 1.7, 1.85))
    (x0, x1), (y0, y1) = dig_rectangle(area)
    (ox, oy), (lx, ly) = cfg.terrain_origin, cfg.terrain_size
    m = 7.0 * k if cfg.pit_entry else 1.0  # room to drive out of the pit
    low = min(ox, math.floor(x0 - m)), min(oy, math.floor(y0 - m))
    high = max(ox + lx, math.ceil(x1 + m)), max(oy + ly, math.ceil(y1 + m))
    # from the front and above: into the trench
    r0, r1 = sc.reach
    mid, far = 0.5 * (r0 + r1), 1.2 * r0
    views = {**cfg.camera_fixed, "front": ((mid + 0.6 * far, -0.9 * far, 0.85 * far),
                                           (mid - 0.1 * far, 0.0, -0.1 * far))}
    cfg = replace(cfg, piles=(), camera_fixed=views, terrain_origin=low,
                  terrain_size=(high[0] - low[0], high[1] - low[1]))
    return cfg, ExcavatorTrenchPolicy(dig.spec, sc, cycles=dig.cycles)


def _cut_scenario(machine: str, spec, common: dict, cycles: int, demo: dict):
    """Flat ground of the `dig_area` that a bulldozer cuts in thin layers, one per cycle.
    demo: [demo] of a machine package."""
    area = check_dig_area(common["dig_area"], common.get("ground_soil", "firm"))
    k = float(demo.get("scale", 1.0))
    own = {"layer": 0.1 * k, "clear": 2.0 * k, "lane_y": 0.0, "return_speed": -1.4}
    own.update({n: v for n, v in demo.get("scenario", {}).items() if n in own})
    policy = DozerCutPolicy(spec, DozerCutScenario(area, passes=max(1, min(cycles, CUT_PASSES)), **own))
    (x0, x1), (y0, y1) = dig_rectangle(area)
    m = 7.0 * k  # room for the machine and the soil it pushes out
    low = min(math.floor(-6.0 * k), math.floor(x0 - m)), math.floor(y0 - 4.0)
    size = math.ceil(x1 + m) - low[0], math.ceil(y1 + 4.0) - low[1]
    mid = 0.5 * (x0 + x1)
    cfg = SiteConfig(**common, terrain_origin=low, terrain_size=size, piles=(),
                     start=(-1.0 * k, 0.0, 0.0), init_joints={"lift": policy._up},
                     camera_fixed={"side": ((mid, y0 - 9.0, 4.5), (mid, 0.0, 0.0)),
                                   "front": ((x1 + 9.0, 6.0, 4.5), (mid + 1.0, 0.0, 0.0)),
                                   "overview": ((x0 - 8.0, y0 - 12.0, 13.0), (mid, 0.0, 0.0))})
    return cfg, policy


CUT_PASSES = 2
TRENCH_CYCLES = 5
# of the built-in trench beside a truck: excavator, truck, the distance of the bucket pin beyond the
# middle of the bed where the bucket opens, and its height (m)
TRENCH_LOADING = ("cad_backhoe20", "cad_truck", 1.1, 4.4)


def trench_loading(cfg):
    """(name of the excavator, `ExcavatorTrenchPolicy`) of the sample that digs a trench into
    `cfg.dig_area` and fills the truck beside it, for a `MachineSceneConfig`. Everything is planned
    from the places in `cfg`; ValueError if they do not fit the sample."""
    from coaria.robots.clearance import TruckSite
    from coaria.robots.dump_truck import TRUCKS
    model, truck_model, beyond, dump_z = TRENCH_LOADING
    diggers = [m for m in cfg.machines if m.model == model]
    trucks = [m for m in cfg.machines if m.model == truck_model]
    if len(diggers) != 1 or len(trucks) != 1:
        raise ValueError(f"--policy trench needs one {model} and one {truck_model}")
    if cfg.dig_area is None:
        raise ValueError("--policy trench needs the ground that it digs (--dig-area)")
    x0, y0, yaw = diggers[0].pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = trucks[0].pose[0] - x0, trucks[0].pose[1] - y0
    tx, ty, tyaw = c * dx + s * dy, c * dy - s * dx, trucks[0].pose[2] - yaw
    if not (abs(tx) <= 1.0 + 1e-6 and 5.4 - 1e-6 <= abs(ty) <= 6.0 + 1e-6
            and abs(math.sin(tyaw)) <= 0.06):
        raise ValueError(f"--policy trench needs the truck beside the excavator: 5.4 to 6 m to its "
                         "left or right, at most 1 m ahead or behind, parallel to it (it is "
                         f"{abs(ty):.2f} m beside, {tx:.2f} m ahead)")
    sc = build_scenario(model, cycles=TRENCH_CYCLES, material=cfg.material, motion="kinematic",
                        dig_area=cfg.dig_area, ground_soil=cfg.ground_soil)[1].sc
    spec = site_machine(model)
    (ax0, ax1), (ay0, ay1) = dig_rectangle(cfg.dig_area)
    half = 0.5 * spec.tool.geometry.width
    for r in sc.reach:
        for side in (-half, half):
            x, y = x0 + c * r - s * side, y0 + s * r + c * side
            if not (ax0 - 1e-6 <= x <= ax1 + 1e-6 and ay0 - 1e-6 <= y <= ay1 + 1e-6):
                raise ValueError("--policy trench: dig_area does not hold the trench, "
                                 f"{min(sc.reach):g} to {max(sc.reach):g} m in front of "
                                 f"{diggers[0].name!r}")
    # along the bed, one place per cycle
    places = [(tx + a, ty) for a in (-0.6, 0.6, 0.0, -1.2, 1.2)]
    sc = replace(sc, area=None, dump_r=abs(ty) + beyond, dump_z=dump_z,
                 dump_azimuths=tuple(math.atan2(y, x) for x, y in places),
                 truck=TruckSite(TRUCKS[truck_model], (tx, ty, tyaw)))
    return diggers[0].name, ExcavatorTrenchPolicy(spec, sc, cycles=TRENCH_CYCLES)


PIT_CLEAR = 5.0  # m that `--policy pit` drives on beyond the end of the pit


def _pit_route(model: str, middle: float, end: float):
    """`PitRoute` of a model, with its blade or loader arm up."""
    from coaria.policies.pit_drive import PitRoute
    if machine_kind(model) == WHEEL_LOADER:
        from coaria.robots.wheel_loader import MODELS
        s = MODELS[model]
        return PitRoute(middle, end, tuple(s.wheel_joints), s.wheel_radius, {s.boom_joint: 0.3})
    from coaria.backends.site_joint import drive_layout
    spec, drives = site_machine(model), drive_layout(model)
    lift = {}
    if "lift" in spec.joints:  # a blade: lifting is the negative direction
        joint = spec.joints["lift"]
        lift = {joint: spec.kinematics().limits(joint)[0] + 0.01}
    return PitRoute(middle, end, tuple(drives.names), drives.radius, lift)


def pit_routes(cfg) -> dict:
    """name -> `PitRoute` of the machines of a `MachineSceneConfig` that `--policy pit` drives through
    `cfg.dig_area`: those that start beside its end and look along x across it. ValueError if there
    is none."""
    if not cfg.pit_entry:
        raise ValueError("--policy pit needs machines that go down into the ground that can be dug "
                         "(--pit-entry)")
    (x0, x1), (y0, y1) = dig_rectangle(cfg.dig_area)
    out = {}
    for m in cfg.machines:
        x, y, yaw = m.pose
        ahead = math.cos(yaw)
        if abs(math.sin(yaw)) > 0.06 or not y0 < y < y1 or x0 < x < x1:
            continue
        near, far = (x0 - x, x1 - x) if ahead > 0 else (x - x1, x - x0)
        route = _pit_route(m.model, 0.5 * (near + far), far + PIT_CLEAR)
        if near > 0 and route.drives:
            out[m.name] = route
    if not out:
        raise ValueError("--policy pit: no machine starts beside an end of dig_area and looks along x "
                         "across it")
    return out


STRIP_ROOM = 4.0  # m of terrain that `--policy strip` needs beyond the place where the bucket opens
STRIP_SIDE = 0.1  # m of its area that stay free on each side of the bucket


def strip_cuts(cfg) -> dict:
    """name -> (`LoaderCutPolicy`, direction along x) of the wheel loaders of a `MachineSceneConfig`
    that `--policy strip` lets cut the ground of `cfg.dig_area`: those that start before an end of it and
    look along x across it (within 1 deg). ValueError if there is none or the cut does not fit."""
    from coaria.policies.loader_cut import LoaderCutPolicy, LoaderCutScenario
    from coaria.robots.kinematics import URDFKinematics
    from coaria.robots.wheel_loader import MODELS
    if not cfg.pit_entry:
        raise ValueError("--policy strip needs machines that go down into the ground that can be dug "
                         "(--pit-entry)")
    if cfg.dig_ramp is not None:
        raise ValueError("--policy strip cuts flat ground: not with --dig-ramp")
    (x0, x1), (y0, y1) = dig_rectangle(cfg.dig_area)
    ox, lx = cfg.terrain_origin[0], cfg.terrain_size[0]
    out = {}
    for m in cfg.machines:
        x, y, yaw = m.pose
        way = math.copysign(1.0, math.cos(yaw))
        ends = (x0, x1) if way > 0 else (-x1, -x0)
        if machine_kind(m.model) != WHEEL_LOADER or abs(math.sin(yaw)) > 0.0175 or not y0 < y < y1 \
                or way * x > ends[0]:
            continue
        spec = MODELS[m.model]
        with tempfile.TemporaryDirectory() as tmp:
            kin = URDFKinematics(spec.urdf_path(Path(tmp)))
        policy = LoaderCutPolicy(spec, kin, LoaderCutScenario(ends, cfg.dig_area[4], lane_y=way * y))
        sc, half = policy.sc, 0.5 * spec.bucket.width + STRIP_SIDE
        try:
            policy.check()
        except ValueError as e:
            raise ValueError(f"--policy strip: {m.name!r} ({m.model}): {e}") from e
        need = policy.x0 - ends[0] + 2.0 * policy.deepest / sc.slope + 2.0
        if ends[1] - ends[0] < need or y - half < y0 - 1e-6 or y + half > y1 + 1e-6:
            raise ValueError(f"--policy strip: dig_area does not hold the cut of {m.name!r} (at least "
                             f"{need:.1f} m long, y {y - half:.2f} to {y + half:.2f} m)")
        if way * x > ends[0] - policy.reach:
            raise ValueError(f"--policy strip: {m.name!r} must start at least {policy.reach:.1f} m "
                             "before dig_area (its bucket reaches that far)")
        room = ox + lx - x1 if way > 0 else x0 - ox
        if room < sc.clear + STRIP_ROOM:
            raise ValueError(f"--policy strip: {m.name!r} tips the soil behind dig_area: the terrain "
                             f"must reach {sc.clear + STRIP_ROOM:g} m past it (it is {room:.1f} m)")
        out[m.name] = policy, way
    if not out:
        raise ValueError("--policy strip: no wheel loader starts before an end of dig_area and looks "
                         "along x across it (within 1 deg)")
    return out


def _dozer_scenario(machine: str, spec, common: dict, gscene: str, k: float = 1.0,
                    over: dict | None = None, src=None):
    """A windrow about one blade wide, pushed into a stockpile (blade lift: positive lowers): the
    scene of cad_dozer, lengths scaled by `k`. `over`: a package's [demo.scenario]. The dynamic
    dozer can stall against the berm: the stall rule of the plan (DozerScenario.stall_retry)."""
    passes = ((0.0, 13.0), (0.0, 14.5))
    xs, size = (3.5, 4.5, 5.5, 6.5, 7.5, 8.5), (1.5, 0.8, 0.3)
    if gscene == "small_windrow":
        # about 2.6 m3 windrow, one push pass (cutting edge from x 2.4 to 9.4), then the
        # raised blade backs out of the region (the particles go back to T0 there)
        passes = ((0.0, 7.0),)
        xs, size = (3.5, 4.25, 5.0, 5.75), (1.1, 0.55, 0.3)
        common.update(granular_region=_scaled((2.0, -2.5, 12.5, 2.5), k),
                      granular_z=_scaled((0.0, 2.0), k))
    sc = _scenario(DozerScenario, {"passes": _scaled(passes, k),
                                   "stall_retry": common["motion"] == "dynamic"}, over or {}, src)
    cfg = SiteConfig(**common, terrain_origin=_scaled((-4.0, -7.0), k),
                     terrain_size=_scaled((28.0, 14.0), k),
                     piles=tuple(Pile((x * k, 0.0), *_scaled(size, k)) for x in xs),
                     start=(-1.0 * k, 0.0, 0.0), init_joints=start_joints(machine),
                     camera_fixed=_scaled_views({"side": ((9.0, -13.0, 5.0), (9.0, 0.0, 1.0)),
                                                 "front": ((25.0, 7.0, 6.0), (10.0, 0.0, 1.0)),
                                                 "overview": ((-8.0, -18.0, 15.0),
                                                              (9.0, 0.0, 0.0))}, k))
    return cfg, DozerPushPolicy(spec, sc)


def _package_scenario(pkg, spec, common: dict, gscene: str, cycles: int):
    """Demo scene of a machine package: the built-in demo of its kind (excavator:
    cad_backhoe's dig, dozer: cad_dozer's push), lengths scaled by [demo] scale; [demo]
    init_joints and [demo.scenario] (fields of the scenario dataclass) override. Demo data,
    not site data."""
    k = float(pkg.demo.get("scale", 1.0))
    over = pkg.demo.get("scenario", {})
    if pkg.kind == "excavator":
        return _excavator_scenario(pkg.name, spec, common, gscene, cycles, k, over, pkg.manifest)
    if pkg.kind == "dozer":
        return _dozer_scenario(pkg.name, spec, common, gscene, k, over, pkg.manifest)
    if pkg.kind == "dump_truck":  # cad_truck's conveyor scene; the points follow the bed
        return _truck_scenario(spec, common, gscene, over, pkg.manifest)
    if pkg.kind == "custom":
        return _custom_scenario(pkg, spec, common)
    raise ValueError(f"{pkg.manifest}: no demo scene for kind {pkg.kind!r}")
