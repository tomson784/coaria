"""Behaviour figures for docs/demo_motion.md (C06-C09). CPU only, no Genesis.

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/demo_motion.py [names]

Every figure is one run of the real COARIA code:
- dig_phases_mock:    WheelLoaderDigPolicy -> TargetTracker -> MockMachineBackend (no terrain)
- truck_loading_path: TruckLoadingPolicy + KinematicLoader (genesis_fleet, kinematic, no slip)
                      on HeightfieldTerrain laid out by truck_scenario.truck_loading_config
- backhoe_phases:     SiteSimulator(build_scenario("cad_backhoe")), cameras=() (no scene built)
- dozer_push:         SiteSimulator(build_scenario("cad_dozer")), cameras=()
"""
from __future__ import annotations

import math
import sys
from dataclasses import replace

import numpy as np
from _style import INK, INK2, SCRATCH, C, gantt, phase_colors, phase_legend, plt, save

DOC = "demo_motion"


# ---------------------------------------------------------------------------- C06
def fig_dig_mock():
    from coaria.backends.mock_machine import MockMachineBackend
    from coaria.control import TargetTracker, observation_from_feedback
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy

    period_ns = 50_000_000  # 20 Hz as the demos
    be = MockMachineBackend()
    be.connect()
    obs = be.observe()
    tr = TargetTracker()
    p = DigParams()
    pol = WheelLoaderDigPolicy(period_ns, p)
    ticks = period_ns // be.tick_ns
    rec = []
    for _ in range(int(60e9 // period_ns)):
        o = observation_from_feedback(obs.machine)
        a = pol.act(o)
        s = o.state
        rec.append((o.stamp.ns / 1e9, pol.phase, a.target_vehicle_velocity, s.vehicle_velocity,
                    s.boom_angle, s.boom_angle + s.bucket_angle))
        be.send_command(tr.command(obs.machine, a))
        obs = be.step(ticks)
        if pol.phase == "done" and rec[-1][0] - pol.log[-1][0] > 1.5:
            break
    t, _ph, vt, v, boom, rel = zip(*rec)
    t = np.array(t)
    log = [(0.0, "prepare")] + [(tt, pp) for tt, pp in pol.log]
    cols = phase_colors([x for _, x in log])
    fig, axes = plt.subplots(4, 1, figsize=(9.0, 8.6), sharex=True,
                             gridspec_kw={"height_ratios": [0.55, 1, 1, 1]})
    gantt(axes[0], log, t[-1], cols, label=False)
    phase_legend(axes[0], cols)
    fig.suptitle("WheelLoaderDigPolicy on the Mock machine (no pile)", x=0.02, ha="left", fontsize=15)
    axes[1].plot(t, vt, color=C[1], ls="--", label="target")
    axes[1].plot(t, v, color=C[0], label="actual")
    axes[1].set_ylabel("speed [m/s]")
    axes[1].legend(loc="upper right", ncol=2)
    axes[2].plot(t, boom, color=C[0])
    for y, name in ((p.dig_boom, "dig_boom"), (p.carry_boom, "carry_boom"), (p.dump_boom, "dump_boom")):
        axes[2].axhline(y, color=INK2, ls=":", lw=1.3)
        axes[2].text(t[-1], y, f" {name}", va="center", fontsize=10.5, color=INK2)
    axes[2].set_ylabel("boom [rad]")
    axes[3].plot(t, rel, color=C[2])
    for y, name in ((0.7 * p.curl_rel, "0.7 x curl_rel"), (p.curl_rel, "curl_rel"),
                    (p.dump_bucket_rel, "dump_bucket_rel")):
        axes[3].axhline(y, color=INK2, ls=":", lw=1.3)
        axes[3].text(t[-1], y, f" {name}", va="center", fontsize=10.5, color=INK2)
    axes[3].set_ylabel("rel = boom + bucket\n[rad]")
    axes[3].set_xlabel("simulated time [s]")
    for ax in axes[1:]:
        for tt, _ in pol.log:
            ax.axvline(tt, color="#bbbbbb", lw=0.8, zorder=0)
    fig.tight_layout()
    save(fig, DOC, "dig_phases_mock.png")
    print("  dig phases:", pol.log)


# ---------------------------------------------------------------------------- C07
GROUPS = {"prepare": "dig", "approach": "dig", "crowd": "dig", "curl": "dig",
          "reverse_turn": "reverse", "back_off": "reverse", "return_turn": "reverse",
          "to_truck": "to truck", "dump": "dump", "prepare_dig": "back to dig line",
          "park": "park / done", "done": "park / done"}
GROUP_COL = {"dig": C[0], "reverse": C[1], "to truck": C[2], "dump": C[3],
             "back to dig line": C[4], "park / done": "#999999"}


def fig_truck_loading():
    from coaria.backends.genesis_fleet import KinematicLoader, KinematicLoaderConfig
    from coaria.backends.truck_scenario import truck_loading_config
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.policies.truck_loading import LoaderGeometry, TruckLoadingPolicy
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

    cfg, params = truck_loading_config("cad_wl", passes=2)
    loader = KinematicLoader(KinematicLoaderConfig(model="cad_wl"), MATERIALS[cfg.material],
                             SCRATCH / "truck")
    geom = LoaderGeometry.from_spec(loader.spec, loader.urdf, params.dump_boom, params.dump_rel)
    x0 = geom.base_to_rear_axle  # as truck_scenario.make_policy
    params = replace(params, start_pose=(x0, 0.0, 0.0), dig_end_x=params.dig_end_x + x0,
                     yaw_rate_scale=1.0)  # kinematic loader: no slip
    loader.cfg = replace(loader.cfg, start=(x0, 0.0, 0.0))
    loader.reset()
    control_hz = 20
    ticks = cfg.physics_hz // control_hz
    dt = 1.0 / cfg.physics_hz
    pol = TruckLoadingPolicy(ticks * int(1e9 // cfg.physics_hz), geom, params)
    terr = HeightfieldTerrain(cfg.terrain_size[0], cfg.terrain_size[1], cfg.cell,
                              cfg.terrain_origin, MATERIALS[cfg.material])
    terr.add_pile(cfg.pile_center, cfg.pile_radius, cfg.pile_height, cfg.pile_top_radius,
                  cfg.pile_length)
    h0 = terr.height.copy()
    t_ns, tick = 0, 0
    rec = []
    while t_ns < 200e9:
        st = Stamp(t_ns, ClockDomain.SIM, 0)
        loader.action = pol.act(loader.observe(st))
        rec.append((t_ns / 1e9, pol.phase, loader.x, loader.y, *pol.pose()[:2]))
        for _ in range(ticks):
            loader.tick(dt, t_ns, terr)
            tick += 1
            t_ns += int(1e9 // cfg.physics_hz)
            if tick % (cfg.physics_hz // cfg.terrain_hz) == 0:
                terr.relax(iterations=2)
        if pol.phase == "done":
            break
    t, ph, x, y, xd, yd = zip(*rec)
    x, y = np.array(x), np.array(y)
    print("  truck loading phases:", pol.log[:6], "... end", t[-1])
    print("  final dead-reckoning error [m]:", math.hypot(x[-1] - xd[-1], y[-1] - yd[-1]))

    fig = plt.figure(figsize=(9.0, 10.0))
    ax = fig.add_axes([0.09, 0.30, 0.88, 0.66])
    xs, ys = terr.xs, terr.ys
    ax.contourf(xs, ys, h0.T, levels=[0.05, 0.5, 1.0, 1.5, 2.0, 2.5], cmap="Greys", alpha=0.55)
    dh = terr.height - h0
    ax.contour(xs, ys, dh.T, levels=[-0.15], colors=[C[7]], linewidths=1.2)
    # truck (cad_truck, outline of the bed and cab; not simulated here)
    tx, ty, _ = params.truck_pose
    trk = params.truck
    w = trk.outer_half_width
    ax.add_patch(plt.Rectangle((tx + trk.bed_x[0], ty - w), trk.bed_x[1] - trk.bed_x[0], 2 * w,
                               fc="#fbe3d1", ec=INK, lw=1.6))
    ax.add_patch(plt.Rectangle((tx + trk.cab_x[0], ty - trk.cab_width / 2), trk.cab_x[1] - trk.cab_x[0],
                               trk.cab_width, fc="#dddddd", ec=INK, lw=1.6))
    ax.text(tx + 1.0, ty - w - 0.3, "truck (outline only, not simulated)", ha="center", va="top",
            fontsize=11)
    ax.text(cfg.pile_center[0] + 2.6, cfg.pile_center[1] - 4.2, "pile", ha="center",
            fontsize=13, color=INK)
    # dig lines and dump goals
    for k, yl in enumerate(params.dig_line_ys[:len(params.bed_x_targets)]):
        ax.plot([x0, params.dig_end_x], [yl, yl], ls=(0, (4, 3)), color=C[0], lw=1.4)
    for k in range(len(params.bed_x_targets)):
        g, hd = pol.dump_goal(k)
        d = np.array([math.cos(hd), math.sin(hd)])
        edge = g + (geom.rear_axle_to_hitch + geom.hitch_to_front_axle + geom.edge_reach_dump) * d
        ax.plot(*zip(g, edge), color=INK2, lw=1.2, ls="--", zorder=4)
        ax.plot(*edge, marker="v", ms=9, color=INK2, zorder=4)
        ax.plot(*g, marker="*", ms=17, color=C[3], mec=INK, zorder=5)
        ax.text(g[0] + (0.3 if k == 0 else -0.3), g[1] + 0.5, f"goal {k}", fontsize=11,
                ha="left" if k == 0 else "right")
    ax.text(5.0, -7.2, "dashed: reach to the bucket edge\nat the dump stop", fontsize=10.5,
            color=INK2, va="top")
    # path coloured by phase group
    grp = [GROUPS.get(p, "park / done") for p in ph]
    i0 = 0
    for i in range(1, len(grp) + 1):
        if i == len(grp) or grp[i] != grp[i0]:
            ax.plot(x[i0:i + 1], y[i0:i + 1], color=GROUP_COL[grp[i0]], lw=3.0, solid_capstyle="round")
            i0 = i
    ax.plot(x[0], y[0], "o", color=INK, ms=8)
    ax.text(x[0] - 0.4, y[0] + 0.6, "start", fontsize=11)
    ax.set_aspect("equal")
    ax.set_xlim(-3, 19)
    ax.set_ylim(-13.5, 5)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Rear-axle path (true pose), 2 passes, cad_wl, kinematic loader", loc="left",
                 fontsize=13.5)
    from matplotlib.lines import Line2D
    hs = [Line2D([], [], color=c, lw=3, label=g) for g, c in GROUP_COL.items()]
    hs.append(Line2D([], [], color=C[7], lw=1.2, label="cut > 0.15 m"))
    ax.legend(handles=hs, loc="lower right", ncol=2, fontsize=10.5, frameon=True, framealpha=0.9)
    # gantt
    gx = fig.add_axes([0.09, 0.07, 0.88, 0.12])
    glog = [(0.0, "prepare")] + list(pol.log)
    t_end = t[-1]
    for k, (ta, p) in enumerate(glog):
        tb = glog[k + 1][0] if k + 1 < len(glog) else t_end
        gx.axvspan(ta, tb, color=GROUP_COL[GROUPS.get(p, "park / done")], lw=0)
        if tb - ta > 6:
            gx.text((ta + tb) / 2, 0.5, p, ha="center", va="center", fontsize=9.5, color="white",
                    fontweight="bold", transform=gx.get_xaxis_transform())
    gx.set_yticks([])
    gx.grid(False)
    gx.set_xlim(0, t_end)
    gx.set_xlabel("simulated time [s]")
    gx.set_title("phases over time", loc="left", fontsize=12)
    save(fig, DOC, "truck_loading_path.png")


# ---------------------------------------------------------------------------- site machines
def _site(machine):
    from coaria.robots import site_machines as SM
    # register the assets/models machines (site_machines._cad_specs)
    if not SM._CACHE:
        SM._CACHE.update(SM._cad_specs())
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, pol = build_scenario(machine, cameras=(), out_dir=str(SCRATCH / machine),
                              motion="kinematic")
    sim = SiteSimulator(cfg)
    assert "genesis" not in sys.modules
    return cfg, pol, sim


def fig_backhoe():
    cfg, pol, sim = _site("cad_backhoe")
    targets = {}
    orig = pol._track

    def track(s, q_t, swing_t, gain=2.5):  # record the targets the policy tracks
        targets["q"], targets["sw"] = np.array(q_t, float), float(swing_t)
        return orig(s, q_t, swing_t, gain)
    pol._track = track
    ticks = cfg.physics_hz // 20
    rec = []
    for _ in range(20 * 120):
        st = sim.state()
        cmd = pol.act(st)
        q = targets.get("q", np.full(3, np.nan))
        rec.append((st.t, st.joints["swing"], st.joints["boom"], st.joints["arm"],
                    st.joints["bucket"], targets.get("sw", np.nan), *q,
                    sim.ground_truth().payload_volume))
        sim.send(cmd)
        sim.step(ticks)
        if pol.phase == "done":
            break
    r = np.array(rec)
    t = r[:, 0]
    log = [(tt, p) for p, tt in pol.log]  # site policies log [phase, time]
    cols = phase_colors([p for _, p in log])
    fig, axes = plt.subplots(6, 1, figsize=(9.0, 11.0), sharex=True,
                             gridspec_kw={"height_ratios": [0.6, 1, 1, 1, 1, 1.1]})
    gantt(axes[0], log, t[-1], cols, label=False)
    phase_legend(axes[0], cols)
    fig.suptitle("ExcavatorDigPolicy, cad_backhoe, 3 cycles (kinematic)", x=0.02, ha="left", fontsize=15)
    names = ["swing", "boom", "arm", "bucket"]
    for k, n in enumerate(names):
        ax = axes[k + 1]
        ax.plot(t, r[:, 5 + k], color=C[1], ls="--", lw=1.6, label="target")
        ax.plot(t, r[:, 1 + k], color=C[0], label="actual")
        ax.set_ylabel(f"{n}\n[rad]")
        if k == 0:
            ax.legend(loc="upper right", ncol=2, fontsize=11)
    axes[5].fill_between(t, r[:, 9] * 1000, color=C[2], alpha=0.35, lw=0)
    axes[5].plot(t, r[:, 9] * 1000, color=C[2])
    axes[5].set_ylabel("bucket\npayload [L]")
    axes[5].set_xlabel("simulated time [s]")
    for ax in axes[1:]:
        for tt, _ in log:
            ax.axvline(tt, color="#cccccc", lw=0.8, zorder=0)
    fig.tight_layout()
    save(fig, DOC, "backhoe_phases.png")
    print("  backhoe phases:", pol.log)


def fig_dozer():
    cfg, pol, sim = _site("cad_dozer")
    h0 = sim.terrain.height.copy()
    ticks = cfg.physics_hz // 20
    rec = []
    for _ in range(20 * 120):
        st = sim.state()
        cmd = pol.act(st)
        rec.append((st.t, st.x, st.joints["lift"]))
        sim.send(cmd)
        sim.step(ticks)
        if pol.phase == "done":
            break
    r = np.array(rec)
    t = r[:, 0]
    log = [(tt, p) for p, tt in pol.log]
    cols = phase_colors([p for _, p in log])
    fig = plt.figure(figsize=(9.0, 10.0))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.3, 0.8, 1.5], hspace=0.6)
    ax = fig.add_subplot(gs[0])
    for k, (ta, p) in enumerate(log):
        tb = log[k + 1][0] if k + 1 < len(log) else t[-1]
        ax.axvspan(ta, tb, color=cols[p], alpha=0.3, lw=0)
    ax.plot(t, r[:, 1], color=INK, lw=2.2)
    for x0, x1 in pol.sc.passes:
        ax.axhline(x1, color=INK2, ls=":", lw=1.2)
        ax.text(t[-1], x1, f" end {x1:g} m", va="center", fontsize=10.5, color=INK2)
    ax.set_ylabel("x [m]")
    ax.set_xlim(0, t[-1])
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=c, alpha=0.3, label=p) for p, c in cols.items()
                       if p != "done"], ncol=4,
              loc="lower left", bbox_to_anchor=(0.0, 1.0), fontsize=11)
    fig.suptitle("DozerPushPolicy, cad_dozer, 2 passes (kinematic)", x=0.02, y=0.99, ha="left",
                 fontsize=15)
    ax2 = fig.add_subplot(gs[1], sharex=ax)
    ax2.plot(t, r[:, 2], color=C[0])
    for y, n in ((pol.sc.blade_down, "blade_down"), (pol.sc.blade_up, "blade_up")):
        ax2.axhline(y, color=INK2, ls=":", lw=1.2)
        ax2.text(t[-1], y, f" {n}", va="center", fontsize=10.5, color=INK2)
    ax2.set_ylabel("blade lift\n[rad, + = down]")
    ax2.set_xlabel("simulated time [s]")
    ax3 = fig.add_subplot(gs[2])
    terr = sim.terrain
    dh = terr.height - h0
    lim = float(np.abs(dh).max())
    im = ax3.pcolormesh(terr.xs, terr.ys, dh.T, cmap="RdBu", vmin=-lim, vmax=lim, shading="auto")
    ax3.contour(terr.xs, terr.ys, h0.T, levels=[0.05], colors=[INK2], linewidths=1.0,
                linestyles="--")
    ax3.set_aspect("equal")
    ax3.set_ylim(-4, 4)
    ax3.set_xlim(-2, 20)
    ax3.set_xlabel("x [m]  (push direction ->)")
    ax3.set_ylabel("y [m]")
    ax3.set_title("height change after all passes (blue = added, red = removed)\n"
                  "dashed = initial windrow outline", loc="left", fontsize=12)
    cb = fig.colorbar(im, ax=ax3, orientation="horizontal", fraction=0.08, pad=0.25)
    cb.set_label("height change [m]")
    save(fig, DOC, "dozer_push.png")
    print("  dozer phases:", pol.log)


FIGS = {"dig": fig_dig_mock, "truck": fig_truck_loading, "backhoe": fig_backhoe,
        "dozer": fig_dozer}

if __name__ == "__main__":
    for name in (sys.argv[1:] or FIGS):
        FIGS[name]()
