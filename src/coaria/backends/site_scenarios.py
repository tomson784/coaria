"""Demo scenarios for the kinematic site machines (shared by scripts/run_site.py and tests).

Scenario geometry (pile sizes, conveyor position, camera poses) is demo data, not site data.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from coaria.backends.genesis_site import (
    SITE_GRANULAR_SCENES,
    ConveyorConfig,
    Pile,
    SiteConfig,
    SiteSimulator,
    granular_scenes,
)
from coaria.core.naming import motion_arg
from coaria.policies.site_scripts import (
    DozerPushPolicy,
    DozerScenario,
    DumpTruckLoadPolicy,
    DumpTruckScenario,
    ExcavatorDigPolicy,
    ExcavatorScenario,
)
from coaria.robots.site_machines import CAD_SITE_MACHINES as SITE_MACHINE_NAMES
from coaria.robots.site_machines import site_machine

# start joints (role -> value) of the site machines, and of a machine package by its kind
START_JOINTS = {"cad_backhoe": {"boom": 0.4, "arm": -0.6, "bucket": 1.2},
                "cad_backhoe20": {"boom": 0.4, "arm": -0.45, "bucket": 1.2},
                "cad_dozer": {"lift": -0.3}}
PACKAGE_START_JOINTS = {"excavator": START_JOINTS["cad_backhoe"],
                        "dozer": START_JOINTS["cad_dozer"]}


def start_joints(machine: str) -> dict[str, float]:
    """Start joints (role -> value) of a site machine; a machine package: those of its kind with
    its [demo] init_joints. Joints without an entry start at 0."""
    from coaria.machines.package import find
    pkg = find(machine) if machine not in SITE_MACHINE_NAMES else None
    if pkg is None:
        return dict(START_JOINTS.get(machine, {}))
    return {**PACKAGE_START_JOINTS.get(pkg.kind, {}), **pkg.demo.get("init_joints", {})}


def build_scenario(machine: str, cycles: int = 3, **common):
    """Return (SiteConfig, policy). `common` goes to SiteConfig (cameras, camera_res, ...,
    granular options). With granular != "t0" (or an explicit granular_scene) the machine's
    particle scene is used: cad_backhoe "small_pile",
    cad_dozer "small_windrow", cad_truck "dump"; it sets the particle region / domain
    (cad_backhoe20 has none: ValueError)."""
    common = {"material": "crushed_stone", **common, "machine": machine}
    if "dynamics" in common or "motion" in common:  # old keyword dynamics=
        common["motion"] = motion_arg(common.get("motion"), common.pop("dynamics", None),
                                      "build_scenario", default="kinematic")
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
    if pkg is not None:
        return _package_scenario(pkg, spec, common, gscene, cycles)
    if machine == "cad_backhoe":
        # mini excavator class (assets/models, about 3.9 t)
        pile = {"pile_center": (3.6, 0.0), "pile_radius": 2.0, "pile_height": 1.1,
                "pile_top_radius": 0.5}
        if gscene == "small_pile":  # about 2.0 m3: fits the particle budget (24576 x 0.05^3)
            pile = {"pile_center": (3.6, 0.0), "pile_radius": 1.4, "pile_height": 0.7,
                    "pile_top_radius": 0.4}
            common.update(granular_region=(-0.5, -2.0, 5.6, 4.5), granular_z=(0.0, 3.2))
        sc = ExcavatorScenario(**pile, dump_r=3.2, dump_z=2.3, depth0=0.25,
                               depth_step=0.2, dig_r0=3.9, dig_r1=2.2, dig_speed=0.5, size=0.55,
                               bucket_angles=(-0.2, 1.0, 1.6, -0.6, 1.4), home_rz=(2.6, 1.4))
        cfg = SiteConfig(**common, terrain_origin=(-3.0, -5.0), terrain_size=(10.0, 10.0),
                         piles=(Pile(sc.pile_center, sc.pile_radius, sc.pile_height,
                                     sc.pile_top_radius),),
                         start=(0.0, 0.0, 0.0),
                         init_joints=start_joints(machine),
                         camera_fixed={"side": ((2.0, -8.0, 3.5), (2.0, 1.0, 1.0)),
                                       "front": ((8.5, 4.5, 4.5), (1.5, 1.0, 1.0)),
                                       "overview": ((-7.5, -10.0, 9.0), (2.0, 1.0, 0.0))})
        return cfg, ExcavatorDigPolicy(spec, sc, cycles=cycles)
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
        # windrow of crushed stone about one blade wide, pushed into a stockpile (blade lift:
        # positive lowers); the dynamic dozer can stall against the berm: the stall rule of the plan (DozerScenario.stall_retry)
        retry = common.get("motion", "kinematic") == "dynamic"
        sc = DozerScenario(stall_retry=retry)
        piles = tuple(Pile((float(x), 0.0), 1.5, 0.8, 0.3) for x in np.arange(3.5, 8.6, 1.0))
        if gscene == "small_windrow":
            # about 2.6 m3 windrow, one push pass (cutting edge from x 2.4 to 9.4), then the
            # raised blade backs out of the region (the particles go back to T0 there)
            sc = DozerScenario(passes=((0.0, 7.0),), stall_retry=retry)
            piles = tuple(Pile((float(x), 0.0), 1.1, 0.55, 0.3) for x in (3.5, 4.25, 5.0, 5.75))
            common.update(granular_region=(2.0, -2.5, 12.5, 2.5), granular_z=(0.0, 2.0))
        cfg = SiteConfig(**common, terrain_origin=(-4.0, -7.0), terrain_size=(28.0, 14.0),
                         piles=piles,
                         start=(-1.0, 0.0, 0.0), init_joints=start_joints(machine),
                         camera_fixed={"side": ((9.0, -13.0, 5.0), (9.0, 0.0, 1.0)),
                                       "front": ((25.0, 7.0, 6.0), (10.0, 0.0, 1.0)),
                                       "overview": ((-8.0, -18.0, 15.0), (9.0, 0.0, 0.0))})
        return cfg, DozerPushPolicy(spec, sc)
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


def _package_scenario(pkg, spec, common: dict, gscene: str, cycles: int):
    """Demo scene of a machine package: the built-in demo of its kind (excavator:
    cad_backhoe's dig, dozer: cad_dozer's push), lengths scaled by [demo] scale; [demo]
    init_joints and [demo.scenario] (fields of the scenario dataclass) override. Demo data,
    not site data."""
    demo = pkg.demo
    k = float(demo.get("scale", 1.0))
    over = demo.get("scenario", {})
    if pkg.kind == "excavator":
        d = {"pile_center": (3.6, 0.0), "pile_radius": 2.0, "pile_height": 1.1,
             "pile_top_radius": 0.5, "dump_r": 3.2, "dump_z": 2.3, "depth0": 0.25,
             "depth_step": 0.2, "dig_r0": 3.9, "dig_r1": 2.2, "dig_speed": 0.5, "size": 0.55,
             "home_rz": (2.6, 1.4)}
        if gscene == "small_pile":  # the particle scene: cad_backhoe's small pile, scaled
            d.update(pile_radius=1.4, pile_height=0.7, pile_top_radius=0.4)
            common.update(granular_region=_scaled((-0.5, -2.0, 5.6, 4.5), k),
                          granular_z=_scaled((0.0, 3.2), k))
        d = {n: _scaled(v, k) for n, v in d.items()}
        d["bucket_angles"] = (-0.2, 1.0, 1.6, -0.6, 1.4)
        sc = _scenario(ExcavatorScenario, d, over, pkg.manifest)
        init = start_joints(pkg.name)
        cfg = SiteConfig(**common, terrain_origin=_scaled((-3.0, -5.0), k),
                         terrain_size=_scaled((10.0, 10.0), k),
                         piles=(Pile(sc.pile_center, sc.pile_radius, sc.pile_height,
                                     sc.pile_top_radius),),
                         start=(0.0, 0.0, 0.0), init_joints=init,
                         camera_fixed={"side": (_scaled((2.0, -8.0, 3.5), k),
                                                _scaled((2.0, 1.0, 1.0), k)),
                                       "front": (_scaled((8.5, 4.5, 4.5), k),
                                                 _scaled((1.5, 1.0, 1.0), k)),
                                       "overview": (_scaled((-7.5, -10.0, 9.0), k),
                                                    _scaled((2.0, 1.0, 0.0), k))})
        return cfg, ExcavatorDigPolicy(spec, sc, cycles=cycles)
    if pkg.kind == "dozer":
        retry = common.get("motion", "kinematic") == "dynamic"
        sc = _scenario(DozerScenario, {"passes": ((0.0, 13.0 * k), (0.0, 14.5 * k)),
                                       "stall_retry": retry}, over, pkg.manifest)
        xs = np.arange(3.5, 8.6, 1.0)
        size = (1.5, 0.8, 0.3)
        if gscene == "small_windrow":
            sc = _scenario(DozerScenario, {"passes": ((0.0, 7.0 * k),), "stall_retry": retry},
                           over, pkg.manifest)
            xs, size = np.array([3.5, 4.25, 5.0, 5.75]), (1.1, 0.55, 0.3)
            common.update(granular_region=_scaled((2.0, -2.5, 12.5, 2.5), k),
                          granular_z=_scaled((0.0, 2.0), k))
        piles = tuple(Pile((float(x) * k, 0.0), *_scaled(size, k)) for x in xs)
        init = start_joints(pkg.name)
        cfg = SiteConfig(**common, terrain_origin=_scaled((-4.0, -7.0), k),
                         terrain_size=_scaled((28.0, 14.0), k), piles=piles,
                         start=(-1.0 * k, 0.0, 0.0), init_joints=init,
                         camera_fixed={"side": (_scaled((9.0, -13.0, 5.0), k),
                                                _scaled((9.0, 0.0, 1.0), k)),
                                       "front": (_scaled((25.0, 7.0, 6.0), k),
                                                 _scaled((10.0, 0.0, 1.0), k)),
                                       "overview": (_scaled((-8.0, -18.0, 15.0), k),
                                                    _scaled((9.0, 0.0, 0.0), k))})
        return cfg, DozerPushPolicy(spec, sc)
    if pkg.kind == "dump_truck":  # cad_truck's conveyor scene; the points follow the bed
        return _truck_scenario(spec, common, gscene, demo.get("scenario", {}), pkg.manifest)
    if pkg.kind == "custom":
        return _custom_scenario(pkg, spec, common)
    raise ValueError(f"{pkg.manifest}: no demo scene for kind {pkg.kind!r}")
