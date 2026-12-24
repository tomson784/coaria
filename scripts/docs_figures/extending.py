"""Figures for docs/extending/*.md (C20-C22). CPU only, no Genesis.

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/extending.py

- materials_effect.png:     HeightfieldTerrain.relax on the same pile for each MATERIALS entry,
                            and HeightfieldTerrain.bucket_capacity of the cad_wl bucket at the
                            carry pose of DigParams (one computation, no simulation noise)
- terrain_calls_hooks.png:  schematic (graphviz), what a backend calls and the hook contract
- two_layer_commands.png:   schematic (graphviz), the two command layers
"""
from __future__ import annotations

import subprocess
from dataclasses import replace

import numpy as np
from _style import IMAGES, INK2, ROOT, SCRATCH, C, plt, save

DOC = "extending"


# ---------------------------------------------------------------------------- C20
def fig_materials():
    from coaria.policies.wheel_loader_dig import DigParams
    from coaria.robots.kinematics import URDFKinematics
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain

    names = ["soil", "crushed_stone", "coarse_rock"]
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9.0, 8.6), gridspec_kw={"height_ratios": [1.25, 1]})
    # the same steep cone (about 60 deg flanks) relaxed to rest for each material
    for k, n in enumerate(names):
        m = MATERIALS[n]
        t = HeightfieldTerrain(10.0, 10.0, 0.1, (-5.0, -5.0), m)
        t.add_pile((0.0, 0.0), 2.0, 3.0, 0.3)
        if k == 0:
            j = int(np.argmin(np.abs(t.ys)))
            a1.fill_between(t.xs, t.height[:, j], color="#eeeeee", lw=0)
            a1.plot(t.xs, t.height[:, j], color=INK2, ls=":", lw=1.6, label="initial cone")
        v0 = t.total_volume()
        for _ in range(400):
            if t.relax(iterations=10) < 1e-7:
                break
        assert abs(t.total_volume() - v0) < 1e-6 * v0
        j = int(np.argmin(np.abs(t.ys)))
        a1.plot(t.xs, t.height[:, j], color=C[k], lw=2.4,
                label=f"{n} (repose {m.repose_angle_deg:g} deg): top {t.height.max():.2f} m")
    a1.set_xlim(-4.5, 4.5)
    a1.set_ylim(0, 3.3)
    a1.set_xlabel("x [m]  (section through the pile centre)")
    a1.set_ylabel("height [m]")
    a1.set_title("Same pile (same volume) after relax() to rest", loc="left")
    a1.legend(loc="upper right", fontsize=11)
    # bucket capacity at the carry pose
    spec = MODELS["cad_wl"]
    k = URDFKinematics(spec.urdf_path(SCRATCH / "urdf"))
    p = DigParams()
    q = {spec.boom_joint: p.carry_boom, spec.bucket_joint: p.curl_rel - p.carry_boom}
    base = np.eye(4)
    base[2, 3] = spec.wheel_radius
    T = k.link_transform(spec.bucket_link, q, base)
    pose = BucketPose(T[:3, 3], T[:3, :3])
    struck, heaped = [], []
    for n in names:
        m = MATERIALS[n]
        flat = HeightfieldTerrain(4.0, 4.0, 0.1, (-50.0, -50.0), replace(m, repose_angle_deg=0.0))
        hf = HeightfieldTerrain(4.0, 4.0, 0.1, (-50.0, -50.0), m)
        s = flat.bucket_capacity(spec.bucket, pose, confined=False)
        struck.append(s)
        heaped.append(hf.bucket_capacity(spec.bucket, pose, confined=False) - s)
    y = np.arange(len(names))[::-1]
    a2.barh(y, struck, color="#bbbbbb", height=0.6, label="struck (below the lip)", edgecolor="white")
    a2.barh(y, heaped, left=struck, color=[C[i] for i in range(3)], height=0.6,
            label="heap at the repose angle", edgecolor="white")
    for yy, s, h, n in zip(y, struck, heaped, names):
        a2.text(s + h + 0.02, yy, f"{s + h:.2f} m3  ({(s + h) * MATERIALS[n].density / 1000:.1f} t)",
                va="center", fontsize=11.5)
    a2.set_yticks(y)
    a2.set_yticklabels(names)
    a2.set_xlim(0, max(np.add(struck, heaped)) * 1.8)
    a2.set_xlabel("bucket_capacity [m3]  (mass = volume x density)")
    a2.set_title("cad_wl bucket capacity at the carry pose (boom 0.35, boom+bucket 0.8 rad)",
                 loc="left", fontsize=12.5)
    a2.legend(loc="upper center", bbox_to_anchor=(0.5, -0.28), ncol=2, fontsize=11)
    a2.grid(axis="y", visible=False)
    fig.tight_layout()
    save(fig, DOC, "materials_effect.png")
    print("  capacity struck/heap:", [round(v, 3) for v in struck], [round(v, 3) for v in heaped])


# ---------------------------------------------------------------------------- graphviz
def _dot(src: str, name: str):
    out = IMAGES / DOC / name
    out.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["dot", "-Tpng", "-Gdpi=110", "-o", str(out)], input=src.encode(), check=True)
    from PIL import Image  # fails loudly: an unoptimised PNG must not slip through
    im = Image.open(out).convert("RGB")
    im.quantize(colors=64).save(out, optimize=True)
    print(f"{out.relative_to(ROOT)}  {out.stat().st_size / 1024:.0f} KB  {im.size}")


HEAD = """digraph G {
  graph [fontname="DejaVu Sans", fontsize=16, rankdir=%s, nodesep=0.35, ranksep=0.45, pad=0.2, newrank=true];
  node  [fontname="DejaVu Sans", fontsize=15, shape=box, style="rounded,filled", fillcolor="white", color="#666666", penwidth=1.4, margin="0.18,0.08"];
  edge  [fontname="DejaVu Sans", fontsize=13, color="#333333", penwidth=1.4, arrowsize=0.9];
"""


def fig_terrain_calls():
    src = HEAD % "TB" + """
  subgraph cluster_tick {
    label="every physics tick (100 Hz)"; labeljust=l; style="rounded,filled"; fillcolor="#e3eefb"; color="#257de0";
    pose [label="backend: tool pose\\n(bucket / blade, edge velocity)"];
    interact [label="terrain.interact(geom, pose, dt)", fillcolor="#fdeccd"];
    subgraph cluster_hook {
      label="hooks inside interact (if set)"; labeljust=l; style="rounded,filled"; fillcolor="#f3f3f3"; color="#666666";
      sink [label="cut_sink / spill_sink\\n(volume, geom, pose) -> taken\\nclamped to 0 ... volume", fillcolor="#fdeccd"];
      owner [label="hook owner's ledger\\nGrainPool, VesselLoad,\\ndynamic_volume"];
      t0 [label="stays in T0\\npayload / pushed /\\nground"];
      sink -> owner [label=" taken"];
      sink -> t0 [label=" volume - taken"];
    }
    rep [label="StepReport\\ncut_volume, to_payload, pushed,\\nspilled, capacity, force"];
    local [label="relax_local(edge, 3 m)\\nonly if cut / pushed /\\nspilled > 0"];
    force [label="backend applies\\nthe force (one wrench\\non the tool link)"];
    pose -> interact -> sink;
    interact -> rep [weight=10];
    owner -> rep [style=invis]; t0 -> rep [style=invis];
    rep -> local; rep -> force;
  }
  subgraph cluster_slow {
    label="every terrain_hz tick (20 Hz = every 5th physics tick)"; labeljust=l; style="rounded,filled"; fillcolor="#d2f2ea"; color="#00b894";
    relax [label="terrain.relax(iterations=2)\\nwhole grid"];
    rocks [label="GrainPool.update\\n(coarse rock), vessel relax"];
  }
  local -> relax [style=invis];
  force -> rocks [style=invis];
}
"""
    _dot(src, "terrain_calls_hooks.png")


def fig_two_layers():
    src = HEAD % "TB" + """
  policy [label="Policy (scripts; learned later)", fillcolor="#fdeccd"];
  action [label="Action: 4 targets\\nspeed, articulation, boom rate, bucket rate", shape=note, fillcolor="#e3eefb"];
  policy -> action;
  subgraph cluster_a {
    label="layer 1: target values"; labeljust=l; style="rounded"; color="#257de0"; penwidth=2;
    gwl [label="Genesis WL\\ncontrol_mode=action"];
    mock [label="MockBackend"];
    fleet [label="fleet\\nKinematicLoader"];
    gwl -> mock -> fleet [style=invis];
  }
  action -> gwl; action -> mock; action -> fleet;
  tracker [label="TargetTracker\\n(coaria.control,\\nROS 2 tracker node)", fillcolor="#d2f2ea"];
  action -> tracker;
  cmd [label="MachineCommand wheel_loader/0.1\\npedals, levers, switches", shape=note, fillcolor="#e3eefb"];
  tracker -> cmd;
  subgraph cluster_b {
    label="layer 2: machine level"; labeljust=l; style="rounded"; color="#00b894"; penwidth=2;
    drive [label="drive model (machines.wheel_loader)\\nengine, hydraulics, travel"];
    mm [label="MockMachineBackend"];
    gm [label="Genesis WL\\ncontrol_mode=machine"];
    drive -> mm; drive -> gm;
  }
  cmd -> drive;
  ecu [label="real-machine ECU\\nintegrator side (not included)", style="rounded,dashed", color="#aaaaaa", fontcolor="#999999"];
  cmd -> ecu [style=dashed, color="#aaaaaa", label=" same command", fontcolor="#999999"];
  obs [label="Observation / MachineFeedback\\nonly what a real machine measures (no ground truth)", shape=note, fillcolor="#fff6d6"];
  mm -> obs [style=dashed]; gm -> obs [style=dashed];
  fleet -> obs [style=dashed, ltail=cluster_a];
  obs -> tracker [style=dashed, constraint=false, color="#b08a00"];
  obs -> policy [style=dashed, constraint=false, color="#b08a00"];
}
"""
    _dot(src.replace("newrank=true", "newrank=true, compound=true"), "two_layer_commands.png")


if __name__ == "__main__":
    fig_materials()
    fig_terrain_calls()
    fig_two_layers()
