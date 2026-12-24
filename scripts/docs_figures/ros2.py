"""Figures for docs/ros2.md and docs/interface_contract.md.

Run from the repository root (host .venv, CPU only, no ROS, no Genesis):

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/ros2.py [names...]

Without names every figure is made. Names: bridge_graph m4_graph latest_slot fifo_lockstep
expiry domain signs validation terminal.

- Behaviour plots use the real COARIA classes (LatestSlot, CommandFifo, MockMachineBackend,
  validate_command). Arrival times in latest_slot / fifo_lockstep are synthetic (fixed lists).
- Bench plots read the CSVs in docs/bench/ (nothing is re-measured here).
- Diagrams (graphviz /usr/bin/dot) are schematic (模式図).
- `terminal` renders a text capture made inside the Mock image coaria:ros2-jazzy:
    scripts/docs_figures/ros2.py capture   # runs docker compose (Mock only), writes outputs/
  then `terminal` turns outputs/docs_figures/ros2_terminal.txt into a PNG.
Labels are English (no Japanese font in matplotlib on this host); captions in the docs are
Japanese. Outputs: docs/images/ros2/, docs/images/interface/.
"""
from __future__ import annotations

import csv
import subprocess
import sys
from collections import defaultdict
from html import escape
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.patches import FancyArrowPatch, Rectangle

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
BENCH = ROOT / "docs" / "bench"
OUT = ROOT / "docs" / "images" / "ros2"
OUT_IF = ROOT / "docs" / "images" / "interface"
SCRATCH = ROOT / "outputs" / "docs_figures"

# palette (dataviz reference instance, light mode)
BLUE, ORANGE, AQUA, YELLOW, MAGENTA, GREEN, VIOLET, RED = (
    "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
DPI = 110

plt.rcParams.update({
    "font.size": 14, "axes.titlesize": 16, "axes.labelsize": 14, "xtick.labelsize": 12,
    "ytick.labelsize": 12, "legend.fontsize": 12, "axes.edgecolor": INK2,
    "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
    "axes.spines.right": False, "figure.dpi": DPI, "savefig.dpi": DPI,
})


def save(fig, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, bbox_inches="tight", pad_inches=0.15, facecolor="white")
    plt.close(fig)
    _quantize(path)
    print(f"{path.relative_to(ROOT)}  {path.stat().st_size / 1024:.0f} KB")


def _quantize(path: Path) -> None:
    """Shrink a PNG with a 256-colour palette (diagrams and plots have few colours)."""
    from PIL import Image
    im = Image.open(path).convert("RGB")
    im.quantize(colors=256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE).save(
        path, optimize=True)


# ------------------------------------------------------------------------------- graphviz
def dot(src: str, path: Path, dpi: int = 96) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["dot", "-Tpng", f"-Gdpi={dpi}", "-o", str(path)], input=src.encode(),
                   check=True)
    _quantize(path)
    from PIL import Image
    w, h = Image.open(path).size
    print(f"{path.relative_to(ROOT)}  {path.stat().st_size / 1024:.0f} KB  {w}x{h}")


GV_HEAD = ('fontname="DejaVu Sans"; bgcolor="white"; pad=0.3; nodesep=0.35; ranksep=0.5;\n'
           'node [fontname="DejaVu Sans", fontsize=18, color="#666666", penwidth=1.6];\n'
           'edge [fontname="DejaVu Sans", fontsize=14, color="#444444", penwidth=1.8, '
           'arrowsize=1.1];\n')


def _topic(name: str, qos: str, color: str = "#e8f1fc") -> str:
    return (f'[shape=box, style="rounded,filled", fillcolor="{color}", '
            f'label=<<b>{name}</b><br/><font point-size="15" color="#444444">{qos}</font>>]')


def fig_bridge_graph() -> None:
    node = 'shape=box, style="filled", fillcolor="#fff1e8", color="#f47230", penwidth=2.2'
    src = ("digraph G {\nrankdir=LR;\n" + GV_HEAD + f"""
sender [{node}, label=<<b>client</b><br/><font point-size="13">tracker / bench</font>>];
subgraph cluster_b {{ label=<<b>SIM bridge node</b>>; fontsize=18; style="rounded,filled";
  fillcolor="#f4f4f4"; color="#999999";
  backend [shape=box, style="filled", fillcolor="white",
           label=<<b>Backend</b><br/><font point-size="13">Mock or Genesis wheel loader</font>>];
}}
cmd {_topic("/wheel_loader/command", "reliable, last 10 (RT)<br/>reliable, keep all (LS)")};
step {_topic("/wheel_loader/step", "service, lockstep only", "#fdf3d9")};
fb {_topic("/wheel_loader/feedback", "reliable, last 1, transient local")};
js {_topic("/wheel_loader/joint_states", "default, depth 10")};
clk {_topic("/clock", "best effort, last 1 (sim time)")};
st {_topic("/wheel_loader/bridge_status", "reliable, last 1, transient local")};
sender -> cmd; cmd -> backend [lhead=cluster_b];
sender -> step [style=dashed]; step -> backend [style=dashed, dir=both];
backend -> fb; backend -> js; backend -> clk; backend -> st;
}}""")
    dot(src, OUT / "bridge_topics.png")


def fig_m4_graph() -> None:
    proc = 'shape=box, style="filled", fillcolor="#fff1e8", color="#f47230", penwidth=2.2'
    src = ("digraph G {\nrankdir=TB; compound=true; newrank=true;\n" + GV_HEAD + f"""
subgraph cluster_rt {{ label=<<b>ros2_realtime</b>  (3 processes)>; fontsize=20;
  style="rounded"; color="#257de0"; penwidth=2;
  planner [{proc}, label=<<b>planner</b><br/><font point-size="16">rule (dig)</font>>];
  tgt {_topic("/target", "MachineCommand<br/>wheel_loader_target/0.1")};
  tracker [{proc}, label=<<b>tracker</b><br/><font point-size="16">TargetTracker, 20 ms</font>>];
  cmd {_topic("/command", "wheel_loader/0.1")};
  bridge [{proc}, label=<<b>bridge</b><br/><font point-size="16">physics thread</font>>];
  fb {_topic("/feedback", "MachineFeedback only")};
  planner -> tgt -> tracker -> cmd -> bridge -> fb;
  fb -> tracker [constraint=false, color="#00a888"];
  fb -> planner [constraint=false, color="#00a888"];
}}
subgraph cluster_ls {{ label=<<b>ros2_lockstep</b>  (2 processes)>; fontsize=20;
  style="rounded"; color="#6a4ce2"; penwidth=2;
  tr2 [{proc}, label=<<b>tracker</b><br/><font point-size="16">rule + TargetTracker<br/>in one process</font>>];
  stp {_topic("/step service", "with_command = true", "#fdf3d9")};
  br2 [{proc}, label=<<b>bridge</b><br/><font point-size="16">advances only on step</font>>];
  tr2 -> stp [label="request"]; stp -> br2;
  br2 -> tr2 [label="response: feedback", style=dashed, color="#00a888", constraint=false];
}}
}}""")
    dot(src, OUT / "m4_planner_tracker.png")


def fig_domain() -> None:
    src = ("digraph G {\nrankdir=LR; compound=true;\n" + GV_HEAD + """
subgraph cluster_c { label=<<b>Docker container</b><br/><font point-size="15">network_mode: none (loopback only)</font>>;
  style="rounded,filled"; fillcolor="#eef7ee"; color="#008a17"; penwidth=2.4;
  br [shape=box, style=filled, fillcolor=white, label=<<b>SIM bridge</b>>];
  cl [shape=box, style=filled, fillcolor=white, label=<<b>client</b>>];
  br -> cl [dir=both, label="DDS on lo"];
  chk [shape=note, style=filled, fillcolor="#ffffff", fontsize=15, label=<<b>start-up checks</b> (else exit 2)<br align="left"/>ROS_DOMAIN_ID set<br align="left"/>in COARIA_SIM_DOMAIN_IDS (42)<br align="left"/>not in DENIED (0)<br align="left"/>DISCOVERY_RANGE = LOCALHOST<br align="left"/>ROS_STATIC_PEERS empty<br align="left"/>>];
}
host [shape=box, style="filled,dashed", fillcolor="#f4f4f4", label=<<b>host ROS</b><br/><font point-size="13">Humble etc.</font>>];
real [shape=box, style="filled", fillcolor="#fdecec", color="#ec4647", penwidth=2,
      label=<<b>real machine</b><br/><font point-size="13">its own domain</font>>];
cl -> host [style=dashed, color="#ec4647", arrowhead=tee, label=<<font color="#ec4647">no route</font>>, ltail=cluster_c];
cl -> real [style=dashed, color="#ec4647", arrowhead=tee, label=<<font color="#ec4647">no route</font>>, ltail=cluster_c];
}""")
    dot(src, OUT / "domain_isolation.png")


def fig_validation() -> None:
    chk = 'shape=box, style="rounded,filled", fillcolor="#e8f1fc", color="#257de0"'
    rej = ('shape=box, style="filled", fillcolor="#fdecec", color="#ec4647", fontsize=14, '
           'fontcolor="#b3262a", label="REJECT"')
    steps = [
        ("schema_id is the machine's schema", "validate_command"),
        ("names / length", "no unknown or duplicate names (ROS msg)"),
        ("values finite", "no NaN / inf"),
        ("range / discrete values", "outside -> reject, never clamped"),
        ("clock_domain and epoch", "same as now (reset -> new epoch)"),
        ("stamp <= now < valid_until", "not expired, not future-dated"),
        ("sequence > last accepted", "strictly increasing"),
    ]
    lines = ["digraph G {\nrankdir=TB; ranksep=0.28;\n" + GV_HEAD]
    for i, (a, b) in enumerate(steps):
        lines.append(f'c{i} [{chk}, label=<<b>{i + 1}. {escape(a)}</b><br/>'
                     f'<font point-size="13" color="#444444">{escape(b)}</font>>, width=5.2];')
        lines.append(f'r{i} [{rej}];')
        lines.append(f'{{rank=same; c{i}; r{i};}}')
        lines.append(f'c{i} -> r{i} [label="no", color="#ec4647", fontcolor="#b3262a"];')
        if i:
            lines.append(f'c{i - 1} -> c{i} [label=" yes"];')
    lines.append('acc [shape=box, style="rounded,filled", fillcolor="#e6f4e9", color="#008a17", '
                 'penwidth=2, label=<<b>ACCEPT</b><br/><font point-size="13">'
                 'applied at the next tick: ACTIVE</font>>, width=5.2];')
    lines.append(f'c{len(steps) - 1} -> acc [label=" yes"];')
    lines.append('exp [shape=box, style="rounded,filled", fillcolor="#fdf3d9", color="#d28e05", '
                 'penwidth=2, label=<<b>EXPIRED</b><br/><font point-size="13">'
                 'fallback: service_brake 1, direction 0</font>>];')
    lines.append('{rank=same; acc; exp;}')
    lines.append('acc -> exp [label=<now &gt;= valid_until>];')
    lines.append("}")
    dot("\n".join(lines), OUT_IF / "command_validation.png")


# ------------------------------------------------------------------------------- buffers
def fig_latest_slot() -> None:
    from coaria.adapters.ros2.buffers import LatestSlot

    tick = 10.0  # ms
    # synthetic arrivals: about one per tick with jitter; two ticks get two commands, two get none
    arrivals = np.array([3.0, 14.0, 22.0, 33.0, 41.0, 52.0, 57.5, 74.0, 83.0, 91.5, 97.0, 113.0])
    n = 12
    ticks = np.arange(0.0, n * tick + 1, tick)
    slot: LatestSlot[int] = LatestSlot()
    events = sorted([(t, 1, i) for i, t in enumerate(arrivals)] + [(t, 0, -1) for t in ticks])
    taken: dict[int, int] = {}  # seq -> tick index
    took_at: list[tuple[float, int | None]] = []
    over_after: list[tuple[float, int]] = []
    for t, kind, seq in events:
        if kind == 1:
            before = slot.overwritten
            slot.put(seq)
            if slot.overwritten > before:
                over_after.append((t, slot.overwritten))
        else:
            s = slot.take()
            took_at.append((t, s))
            if s is not None:
                taken[s] = t
    fig, ax = plt.subplots(figsize=(8, 3.9))
    ax.set_ylim(-0.7, 1.9)
    ax.set_yticks([0, 1], ["physics tick\n(take)", "command\narrives (put)"])
    ax.grid(axis="y", visible=False)
    for t, s in took_at:
        ax.plot([t, t], [-0.15, 0.15], color=INK2, lw=2)
        ax.text(t, -0.42, "-" if s is None else f"#{s}", ha="center", fontsize=12,
                color=INK2 if s is None else INK)
    for i, t in enumerate(arrivals):
        used = i in taken
        ax.plot(t, 1, "o" if used else "X", ms=11, color=BLUE if used else RED,
                mec="white", mew=1.5, zorder=3)
        ax.text(t, 1.22 if used else 0.62, f"#{i}", ha="center", fontsize=12,
                color=INK if used else "#b3262a")
        if used:
            ax.add_patch(FancyArrowPatch((t, 0.93), (taken[i], 0.2), arrowstyle="-|>",
                                         mutation_scale=14, color=BLUE, lw=1.5))
    for t, c in over_after:
        ax.text(t, 1.6, f"overwritten = {c}", ha="center", fontsize=12, color="#b3262a")
    ax.set_xlim(-3, ticks[-1] + 3)
    ax.set_xlabel("time (ms)  -  synthetic arrivals, real LatestSlot class")
    ax.plot([], [], "o", color=BLUE, ms=10, label="taken by a tick")
    ax.plot([], [], "X", color=RED, ms=10, label="replaced before use")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.25), ncol=2, frameon=False)
    ax.set_title("ros2_realtime: LatestSlot (latest wins, 1 item)")
    save(fig, OUT / "latest_slot.png")


def fig_fifo_lockstep() -> None:
    from coaria.adapters.ros2.buffers import CommandFifo

    fifo: CommandFifo[int] = CommandFifo(8)
    # synthetic schedule: ("cmd", count) bursts from the topic and ("step",) calls
    schedule = [("cmd", 3), ("step",), ("cmd", 5), ("cmd", 6), ("step",), ("cmd", 2),
                ("step",), ("cmd", 10), ("step",)]
    seq = 0
    xs, occ, refused, steps = [0], [0], [], []
    x = 0
    applied = 0
    for ev in schedule:
        if ev[0] == "cmd":
            for _ in range(ev[1]):
                x += 1
                if not fifo.put(seq, seq):
                    refused.append((x, len(fifo)))
                seq += 1
                xs.append(x)
                occ.append(len(fifo))
        else:
            x += 1
            n = len(fifo.drain())
            applied += n
            steps.append((x, n))
            xs.append(x)
            occ.append(0)
    fig = plt.figure(figsize=(8, 9.2))
    ax = fig.add_axes([0.1, 0.62, 0.86, 0.32])
    ax.step(xs, occ, where="post", color=BLUE, lw=2.2)
    ax.axhline(fifo.maxlen, color=INK2, ls="--", lw=1.2)
    ax.text(xs[-1] + 3.8, fifo.maxlen + 0.9, f"capacity {fifo.maxlen} (bridge default 1024)",
            color=INK2, fontsize=12, ha="right")
    for i, (xr, y) in enumerate(refused):
        ax.plot(xr, y, "X", color=RED, ms=11, mec="white", mew=1.2, zorder=3,
                label="refused when full (counted as rejected)" if i == 0 else None)
    for i, (xs_, n) in enumerate(steps):
        ax.axvline(xs_, color=VIOLET, lw=1.4, alpha=0.6,
                   label="step call: apply all queued" if i == 0 else None)
        ax.text(xs_, -1.3, f"{n}", ha="center", color=VIOLET, fontsize=12)
    ax.text(xs[-1] + 0.8, -1.3, "applied", color=VIOLET, fontsize=12, va="center")
    ax.set_ylim(-2.2, 13.5)
    ax.set_xlim(-0.5, xs[-1] + 4)
    ax.set_ylabel("commands queued")
    ax.set_xlabel("event (synthetic schedule, real CommandFifo class)")
    ax.set_title(f"ros2_lockstep: CommandFifo  (refused {len(refused)}, applied {applied})")
    ax.legend(loc="upper left", frameon=False, fontsize=11, ncol=2)

    # bottom: sequence diagram (schematic, single executor)
    bx = fig.add_axes([0.02, 0.0, 0.96, 0.52])
    bx.set_axis_off()
    bx.set_xlim(0, 10)
    bx.set_ylim(0, 10)
    lanes = {"client": 1.3, "bridge executor": 5.0, "backend": 8.7}
    for name, xl in lanes.items():
        bx.add_patch(Rectangle((xl - 1.15, 9.0), 2.3, 0.8, fc="#fff1e8", ec=ORANGE, lw=1.8))
        bx.text(xl, 9.4, name, ha="center", va="center", fontsize=13, weight="bold")
        bx.plot([xl, xl], [0.3, 9.0], color=INK2, lw=1.2, ls=":")

    def arrow(a, b, y, text, color=INK, dashed=False, above=True):
        bx.add_patch(FancyArrowPatch((lanes[a], y), (lanes[b], y), arrowstyle="-|>",
                                     mutation_scale=16, color=color, lw=1.8,
                                     ls="--" if dashed else "-"))
        xm = (lanes[a] + lanes[b]) / 2
        bx.text(xm, y + (0.18 if above else -0.45), text, ha="center", fontsize=12,
                color=color)

    def note(lane, y, text, color=INK):
        bx.text(lanes[lane] + 0.15, y, text, fontsize=12, color=color, va="center")

    arrow("client", "bridge executor", 8.1, "step(ticks, with_command)")
    arrow("bridge executor", "backend", 7.1, "1. apply FIFO commands (arrival order)")
    arrow("bridge executor", "backend", 6.1, "2. apply request command")
    arrow("bridge executor", "backend", 5.1, "3. step(ticks)")
    arrow("backend", "bridge executor", 4.1, "observation", color=AQUA, dashed=True)
    arrow("bridge executor", "client", 3.1, "response (feedback)", color=GREEN)
    bx.add_patch(Rectangle((lanes["bridge executor"] - 0.3, 0.6), 2.7, 1.9, fc="#e8f1fc",
                           ec=BLUE, lw=1.5))
    note("bridge executor", 2.2, "4. then publish", BLUE)
    note("bridge executor", 1.55, "/feedback, /clock,", BLUE)
    note("bridge executor", 0.95, "joint_states", BLUE)
    bx.text(0.1, 0.0, "schematic (single executor; multi publishes before the response)",
            fontsize=11, color=INK2)
    save(fig, OUT / "fifo_lockstep.png")


# ------------------------------------------------------------------------------- expiry
def fig_expiry() -> None:
    from coaria.backends.mock_machine import MockMachineBackend
    from coaria.core.contracts import Stamp
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    from coaria.core.machine import CommandState

    be = MockMachineBackend(tick_ns=10_000_000)
    be.connect()
    obs = be.observe()
    state_code = {CommandState.NO_COMMAND: 0, CommandState.ACTIVE: 1, CommandState.EXPIRED: 2}
    i_acc, i_brk = S.input_index("accelerator"), S.input_index("service_brake")
    i_v = S.output_index("vehicle_speed")
    seq = 0
    rec = defaultdict(list)
    last_cmd = None
    sends = []
    for k in range(300):  # 3 s at 10 ms
        t_ns = obs.machine.stamp.ns
        if k % 2 == 0 and t_ns < 2_000_000_000:  # 50 Hz until t = 2 s
            cmd = S.command(obs.machine.stamp, t_ns + 100_000_000, seq, accelerator=0.6,
                            direction=1.0)
            be.send_command(cmd)
            last_cmd = cmd
            sends.append(t_ns / 1e9)
            seq += 1
        obs = be.step(1)
        fb = obs.machine
        rec["t"].append(t_ns / 1e9)  # start of the tick the inputs were applied in
        rec["v"].append(fb.values[i_v])  # speed at the end of that tick
        rec["state"].append(state_code[fb.command_state])
        rec["acc"].append(fb.applied_inputs[i_acc])
        rec["brk"].append(fb.applied_inputs[i_brk])
    t_exp = next(t for t, s in zip(rec["t"], rec["state"]) if s == 2)
    epoch1 = obs.machine.stamp.epoch
    # reset: new epoch; a command stamped in the old epoch is rejected
    obs2 = be.reset()
    epoch2 = obs2.machine.stamp.epoch
    old = S.command(Stamp(0, last_cmd.stamp.domain, epoch1), 100_000_000, seq + 1,
                    accelerator=0.6, direction=1.0)
    try:
        be.send_command(old)
        old_result = "accepted"
    except ValueError as e:
        old_result = f"rejected: {e}"
    new = S.command(obs2.machine.stamp, 100_000_000, seq + 2, accelerator=0.6, direction=1.0)
    be.send_command(new)
    print(f"expiry: last command at {sends[-1]:.2f} s, EXPIRED from {t_exp:.2f} s; "
          f"epoch {epoch1} -> {epoch2}; old-epoch command {old_result}")

    t = np.array(rec["t"])
    fig, axs = plt.subplots(3, 1, figsize=(8, 7.2), sharex=True,
                            gridspec_kw={"height_ratios": [1.3, 0.9, 1.0], "hspace": 0.18})
    for ax in axs:
        ax.axvspan(sends[-1], t_exp, color=YELLOW, alpha=0.18, lw=0)
        ax.axvline(t_exp, color="#d28e05", lw=1.5, ls="--")
    axs[0].plot(t, rec["v"], color=BLUE, lw=2.2)
    axs[0].set_ylabel("speed (m/s)")
    axs[0].set_title("Mock: commands 50 Hz, valid_until = stamp + 100 ms, stop at 2 s",
                     fontsize=14)
    axs[0].annotate("last command", (sends[-1], 0.1), (sends[-1] - 0.95, 0.35),
                    fontsize=12, arrowprops={"arrowstyle": "-|>", "color": INK2})
    axs[0].annotate(f"EXPIRED (+{(t_exp - sends[-1]) * 1000:.0f} ms)", (t_exp, 0.1),
                    (t_exp + 0.15, 0.6), fontsize=12, color="#9a6a00",
                    arrowprops={"arrowstyle": "-|>", "color": "#d28e05"})
    axs[1].step(t, rec["state"], where="post", color=VIOLET, lw=2.2)
    axs[1].set_yticks([0, 1, 2], ["NO_CMD", "ACTIVE", "EXPIRED"])
    axs[1].set_ylim(-0.3, 2.4)
    axs[1].set_ylabel("command_state")
    axs[2].step(t, rec["acc"], where="post", color=ORANGE, lw=2.2, label="accelerator")
    axs[2].step(t, rec["brk"], where="post", color=RED, lw=2.2, label="service_brake")
    axs[2].set_ylabel("applied input")
    axs[2].set_ylim(-0.1, 1.4)
    axs[2].legend(loc="upper left", frameon=False, ncol=2)
    axs[2].text(t_exp + 0.05, 1.08, "fallback", color="#b3262a", fontsize=12)
    axs[2].set_xlabel("simulation time (s)")
    fig.text(0.5, -0.04,
             f"then reset(): epoch {epoch1} -> {epoch2}, clock back to 0. "
             f"A command stamped with epoch {epoch1} is rejected;\n"
             f"one stamped from the new feedback (epoch {epoch2}) is accepted.",
             ha="center", fontsize=12, color=INK)
    save(fig, OUT / "expiry_epoch_mock.png")


# ------------------------------------------------------------------------------- signs
def fig_signs() -> None:
    import xml.etree.ElementTree as ET

    import trimesh

    from coaria.robots.cad_models import mimic_q
    from coaria.robots.kinematics import URDFKinematics
    from coaria.robots.wheel_loader import MODELS

    spec = MODELS["cad_wl"]
    urdf = spec._base_urdf_path(SCRATCH / "urdf", False)  # visual bucket (no collision plates)
    text = urdf.read_text(encoding="utf-8")
    kin = URDFKinematics(text)
    root = ET.fromstring(text)
    meshes = defaultdict(list)
    for link in root.findall("link"):
        for vis in link.findall("visual"):
            m = vis.find("geometry/mesh")
            if m is not None:
                meshes[link.get("name")].append(trimesh.load(m.get("filename"), force="mesh"))
    # cad_wl links; cylinders, bellcrank and tilt link follow as URDF mimic joints
    shade = {"base_link_2": "#bfc7d1", "front_frame": "#9fb3c8", "boom": "#f2b27a",
             "bucket": "#e8935a", "bellcrank": "#d99a66", "tilt_link": "#d99a66"}

    def draw(ax, q, axes_idx, alpha=1.0, ghost=False):
        q = {**q, **mimic_q(kin, text, q)}
        for link, ms in meshes.items():
            T = kin.link_transform(link, q)
            col = shade.get(link, "#555555")
            for m in ms:
                v = (T[:3, :3] @ m.vertices.T).T + T[:3, 3]
                tri = v[m.faces][:, :, axes_idx]
                pc = PolyCollection(tri, facecolors="#ececec" if ghost else col,
                                    edgecolors="none", alpha=alpha,
                                    zorder=1 if ghost else 2)
                ax.add_collection(pc)

    def arc(ax, c, r, a0, a1, color, text, tpos, ha="left"):
        th = np.linspace(a0, a1, 40)
        ax.plot(c[0] + r * np.cos(th[:-3]), c[1] + r * np.sin(th[:-3]), color=color, lw=3,
                zorder=9, solid_capstyle="round")
        ax.add_patch(FancyArrowPatch((c[0] + r * np.cos(th[-4]), c[1] + r * np.sin(th[-4])),
                                     (c[0] + r * np.cos(th[-1]), c[1] + r * np.sin(th[-1])),
                                     arrowstyle="-|>", mutation_scale=26, color=color, lw=3,
                                     zorder=9))
        ax.text(*tpos, text, color=color, fontsize=15, weight="bold", ha=ha, va="center")

    fig, (ax, bx) = plt.subplots(2, 1, figsize=(8, 7.6), gridspec_kw={"hspace": 0.1, "height_ratios": [5.7, 4.2]})
    a = 0.3
    # top view (x forward, y left): looking down, x to the right, y up
    draw(ax, {}, [0, 1], ghost=True)
    draw(ax, {spec.steer_joint: a}, [0, 1])
    def ref(ax, c, ang, length, color):
        """Reference lines from joint c: dashed at joint 0, solid at the posed angle."""
        for k, (th, ls) in enumerate(((ang[0], "--"), (ang[1], "-"))):
            ax.plot([c[0], c[0] + length * np.cos(th)], [c[1], c[1] + length * np.sin(th)],
                    ls=ls, color=INK if k == 0 else color, lw=2, zorder=7)
        ax.plot(*c, "o", color=INK, ms=8, zorder=8)

    hinge = kin.link_transform("front_frame", {})[:3, 3]
    ref(ax, hinge[:2], (0.0, a), 4.3, VIOLET)
    arc(ax, hinge[:2], 3.0, 0.02, a, VIOLET, "+articulation\n(front body left)",
        (hinge[0] + 3.3, 2.4))
    ax.add_patch(FancyArrowPatch((-3.0, -1.9), (-0.8, -1.9), arrowstyle="-|>",
                                 mutation_scale=26, lw=3, color=BLUE))
    ax.text(-0.6, -1.9, "+velocity (forward)", color=BLUE, fontsize=15, weight="bold",
            va="center")
    _axes(ax, (-3.6, 1.2), "x", "y")
    ax.set_title("top view  (x forward, y left; + = counter-clockwise)", fontsize=14)
    # side view (x forward, z up)
    a_b = 0.4
    draw(bx, {}, [0, 2], ghost=True)
    q = {spec.boom_joint: a_b, spec.bucket_joint: 0.6}
    draw(bx, q, [0, 2])
    pb = kin.link_transform("boom", {})[:3, 3]
    pk0 = kin.link_transform("bucket", {})[:3, 3]
    a_boom = np.arctan2(pk0[2] - pb[2], pk0[0] - pb[0])
    L = float(np.hypot(pk0[2] - pb[2], pk0[0] - pb[0]))
    ref(bx, (pb[0], pb[2]), (a_boom, a_boom + a_b), L, ORANGE)
    arc(bx, (pb[0], pb[2]), 1.8, a_boom + 0.02, a_boom + a_b, ORANGE, "+boom (up)",
        (pb[0] - 1.2, pb[2] + 1.15))
    pk = kin.link_transform("bucket", q)[:3, 3]
    ex, ez = spec.bucket.edge_xz
    a_edge = np.arctan2(ez, ex) + a_b  # edge direction with the boom raised, bucket at 0
    ref(bx, (pk[0], pk[2]), (a_edge, a_edge + 0.6), float(np.hypot(ex, ez)), RED)
    arc(bx, (pk[0], pk[2]), 0.9, a_edge + 0.02, a_edge + 0.6, RED,
        "+bucket\n(curl / tilt back)", (pk[0] + 1.4, pk[2] - 0.75))
    _axes(bx, (-3.6, -0.8), "x", "z")  # cad_wl base frame: rear axle, ground at z -0.8
    bx.set_title("side view  (x forward, z up)", fontsize=14)
    for x in (ax, bx):
        x.set_aspect("equal")
        x.set_axis_off()
    ax.set_xlim(-3.9, 8.6)
    ax.set_ylim(-2.4, 3.3)
    bx.set_xlim(-3.9, 8.6)
    bx.set_ylim(-1.1, 3.4)
    fig.text(0.5, 0.02, "cad_wl (COARIA CAD wheel loader). Grey: all joints 0.\n"
             "Coloured: articulation +0.3, boom +0.4, bucket +0.6 rad (dashed: joint at 0). Provisional contract.",
             ha="center", fontsize=12, color=INK2)
    save(fig, OUT_IF / "sign_conventions.png")


def _axes(ax, o, a, b):
    for d, lab in (((1, 0), a), ((0, 1), b)):
        ax.add_patch(FancyArrowPatch(o, (o[0] + 1.1 * d[0], o[1] + 1.1 * d[1]),
                                     arrowstyle="-|>", mutation_scale=16, lw=2, color=INK))
        ax.text(o[0] + 1.3 * d[0] + (0.05 if d[0] else -0.1), o[1] + 1.3 * d[1] - 0.1 * d[0],
                lab, fontsize=14, weight="bold", va="center")


# ------------------------------------------------------------------------------- terminal
CAPTURE = SCRATCH / "ros2_terminal.txt"
CAPTURE_SH = r"""
set -e
python3 -m coaria.adapters.ros2.bridge --mode ros2_lockstep >/tmp/bridge.log 2>&1 &
sleep 5
echo '$ ros2 topic list'
ros2 topic list
echo
echo '$ ros2 service list | grep -v parameter'
ros2 service list | grep -v parameter || true
echo
echo '$ ros2 topic echo --once /wheel_loader/feedback'
ros2 topic echo --once /wheel_loader/feedback
kill %1
"""


def capture() -> None:
    """Mock bridge (lockstep) inside coaria:ros2-jazzy; writes outputs/docs_figures/."""
    busy = subprocess.run(["docker", "ps", "-q"], capture_output=True, text=True,
                          check=False).stdout.strip()
    if busy:
        sys.exit("another container is running; not starting the capture")
    SCRATCH.mkdir(parents=True, exist_ok=True)
    r = subprocess.run(["docker", "compose", "-f", "docker/compose.ros2.yaml", "run", "--rm",
                        "ros2", "bash", "-c", CAPTURE_SH], cwd=ROOT, capture_output=True,
                       text=True, timeout=180, check=False)
    CAPTURE.write_text(r.stdout)
    print(r.stdout[-3000:], r.stderr[-1500:], sep="\n")


def fig_terminal() -> None:
    lines: list[str] = []
    for ln in CAPTURE.read_text().splitlines():
        if ln.strip() == "---":
            continue
        if ln.startswith("- ") and lines and lines[-1].rstrip().endswith((":", "]")):
            # fold YAML lists onto the key line: "values: [800.0, 0.0, ...]"
            head = lines[-1]
            item = ln[2:]
            lines[-1] = (head[:-1] + ", " + item + "]") if head.endswith("]") else \
                head + " [" + item + "]"
            continue
        lines.append(ln)
    wrapped = []
    for ln in lines:
        while len(ln) > 76:
            cut = ln.rfind(", ", 0, 76) + 1 or 76
            wrapped.append(ln[:cut])
            ln = "    " + ln[cut:].lstrip()
        wrapped.append(ln)
    lines = wrapped
    fig_h = 0.215 * len(lines) + 0.4
    fig = plt.figure(figsize=(8, fig_h))
    fig.patch.set_facecolor("#1e1e1e")
    for i, ln in enumerate(lines):
        color = "#7ec8ff" if ln.startswith("$") else "#e6e6e6"
        fig.text(0.02, 1 - (i + 0.8) / (len(lines) + 1.2), ln, family="DejaVu Sans Mono",
                 fontsize=11.5, color=color, va="center")
    path = OUT / "topic_list_echo.png"
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, facecolor=fig.get_facecolor())
    plt.close(fig)
    _quantize(path)
    print(f"{path.relative_to(ROOT)}  {path.stat().st_size / 1024:.0f} KB")


# ------------------------------------------------------------------------------- latency
def _rows(name: str) -> list[dict]:
    with open(BENCH / name, newline="") as f:
        return list(csv.DictReader(f))


RMW = {"rmw_fastrtps_cpp": "Fast DDS", "rmw_cyclonedds_cpp": "Cyclone"}


def fig_latency() -> None:
    mock, gen = _rows("ros2_bridge_latency.csv"), _rows("ros2_bridge_genesis_cad_wl.csv")
    fig, axs = plt.subplots(1, 2, figsize=(9, 5.6), sharey=True,
                            gridspec_kw={"width_ratios": [2, 1.1], "wspace": 0.06})
    for ax, rows, title in ((axs[0], mock, "Mock"), (axs[1], gen, "Genesis cad_wl (CPU)")):
        conds = []
        for r in rows:
            c = (int(r["tick_ns"]) // 1_000_000, r["rmw"], r["bridge_executor"])
            if c not in conds:
                conds.append(c)
        conds.sort(key=lambda c: (-c[0], c[1] != "rmw_fastrtps_cpp", c[2] != "single"))
        for i, c in enumerate(conds):
            sel = [r for r in rows if (int(r["tick_ns"]) // 1_000_000, r["rmw"],
                                       r["bridge_executor"]) == c]
            bad = c[1] == "rmw_fastrtps_cpp" and c[2] == "multi"
            if bad:
                ax.axvspan(i - 0.45, i + 0.45, color=RED, alpha=0.08, lw=0)
            off = np.linspace(-0.12, 0.12, len(sel))
            ax.scatter(i + off, [float(r["p50_ms"]) for r in sel], s=60, color=BLUE,
                       edgecolor="white", zorder=3, label="p50" if i == 0 else None)
            ax.scatter(i + off, [float(r["p99_ms"]) for r in sel], s=70, marker="^",
                       color=ORANGE, edgecolor="white", zorder=3,
                       label="p99" if i == 0 else None)
        short = {"rmw_fastrtps_cpp": "Fast", "rmw_cyclonedds_cpp": "Cyc."}
        ax.set_xticks(range(len(conds)), [f"{short[c[1]]}\n{c[2]}" for c in conds],
                      fontsize=12)
        ax.set_xlim(-0.6, len(conds) - 0.4)
        for k, tick_ms in enumerate(sorted({c[0] for c in conds}, reverse=True)):
            idx = [i for i, c in enumerate(conds) if c[0] == tick_ms]
            ax.text(np.mean(idx), 0.3, f"tick {tick_ms} ms", ha="center", fontsize=13,
                    weight="bold", color=INK2)
            if k:
                ax.axvline(idx[0] - 0.5, color=INK2, lw=1)
        ax.set_title(title)
        ax.set_yscale("log")
    axs[0].set_ylabel("command -> feedback (ms, log)")
    axs[0].set_ylim(0.25, 400)
    fig.legend(*axs[0].get_legend_handles_labels(), loc="lower center", ncol=2,
               frameon=False, bbox_to_anchor=(0.5, -0.07))
    fig.text(0.5, -0.1, "x: RMW / bridge executor.  3 runs each (dots).",
             ha="center", fontsize=12, color=INK2)
    fig.suptitle("Round trip, 100 Hz commands, realtime (red band: Fast DDS + multi)",
                 fontsize=14, y=0.98)
    save(fig, OUT / "latency.png")



FIGS = {"bridge_graph": fig_bridge_graph, "m4_graph": fig_m4_graph,
        "latest_slot": fig_latest_slot, "fifo_lockstep": fig_fifo_lockstep,
        "expiry": fig_expiry, "domain": fig_domain,
        "signs": fig_signs, "validation": fig_validation, "terminal": fig_terminal,
        "latency": fig_latency}

if __name__ == "__main__":
    names = sys.argv[1:] or [n for n in FIGS if n != "terminal" or CAPTURE.exists()]
    for n in names:
        if n == "capture":
            capture()
        else:
            FIGS[n]()
