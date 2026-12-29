"""Convert recorded episodes (`coaria.adapters.lerobot.recording`) to a LeRobot dataset, and read
it back to check it. Run it in an environment with LeRobot, not in the one of the simulator:

    python scripts/lerobot_convert.py --out DATASET EPISODE [EPISODE ...]

Checked with lerobot 0.7.1 (dataset format v3.0). Nothing is uploaded: the script sets LeRobot to
offline and never pushes. `result.json` of a recording (may hold ground truth) is not read."""
from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from coaria.adapters.lerobot.recording import load_episode

SAME = ("machine", "schema", "actuators", "fps", "state", "action", "cameras")  # one per dataset


def features(meta: dict) -> dict:
    """LeRobot features of a recording. The names of the stamp columns must not contain
    "image": LeRobot takes the statistics of such a column for those of pictures."""
    def vector(cols):
        return {"dtype": "float32", "shape": (len(cols),), "names": [c["name"] for c in cols]}
    f = {"observation.state": vector(meta["state"]), "action": vector(meta["action"]),
         "coaria.stamp_ns": {"dtype": "int64", "shape": (1,), "names": None}}
    for c, d in meta["cameras"].items():
        f[f"observation.images.{c}"] = {"dtype": "video", "shape": tuple(d["shape"]),
                                        "names": ["height", "width", "channels"]}
        f[f"coaria.{c}_stamp_ns"] = {"dtype": "int64", "shape": (1,), "names": None}
    return f


def rows(meta: dict, cols: dict, images: dict):
    """The frames of one episode, as `LeRobotDataset.add_frame` takes them."""
    for k in range(meta["steps"]):
        row = {"observation.state": cols["state"][k].astype(np.float32),
               "action": cols["action"][k].astype(np.float32),
               "coaria.stamp_ns": cols["stamp_ns"][k:k + 1], "task": meta["task"]}
        for c, a in images.items():
            row[f"observation.images.{c}"] = np.array(a[k])
            row[f"coaria.{c}_stamp_ns"] = cols[f"{c}_stamp_ns"][k:k + 1]
        yield row


def check(ds, episodes: list) -> dict[str, float]:
    """Compare the dataset read back with the recordings: numbers exactly, images by their mean
    difference (0 to 255; the video is lossy). Raises on the first difference."""
    i, worst = 0, {}
    for e, (meta, cols, images) in enumerate(episodes):
        for k, want in enumerate(rows(meta, cols, images)):
            got = ds[i]
            if (int(got["episode_index"]), int(got["frame_index"])) != (e, k):
                raise ValueError(f"row {i}: wrong episode or frame index")
            for name, v in want.items():
                if name == "task":
                    ok = got["task"] == v
                elif name.startswith("observation.images."):
                    g = got[name].numpy().transpose(1, 2, 0) * 255.0
                    worst[name] = max(worst.get(name, 0.0), float(np.abs(g - v).mean()))
                    ok = True
                else:
                    ok = np.array_equal(np.atleast_1d(got[name].numpy()), v)
                if not ok:
                    raise ValueError(f"row {i}: {name} differs after reading back")
            i += 1
    if i != len(ds):
        raise ValueError(f"{len(ds)} rows in the dataset, {i} recorded")
    return worst


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("episodes", nargs="+", type=Path)
    ap.add_argument("--out", required=True, type=Path, help="dataset folder (must not exist)")
    ap.add_argument("--name", default="local/coaria", help="dataset name (not uploaded)")
    a = ap.parse_args()
    os.environ["HF_HUB_OFFLINE"] = "1"  # before LeRobot is imported
    os.environ["HF_HUB_DISABLE_TELEMETRY"] = "1"
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    eps = [load_episode(p) for p in a.episodes]
    first = eps[0][0]
    for p, (m, _, _) in zip(a.episodes, eps, strict=True):
        if diff := [k for k in SAME if m[k] != first[k]]:
            ap.error(f"{p}: {', '.join(diff)} differ from {a.episodes[0]}")
    ds = LeRobotDataset.create(a.name, fps=first["fps"], features=features(first), root=a.out,
                               robot_type=first["machine"], image_writer_threads=4)
    for ep in eps:
        for row in rows(*ep):
            ds.add_frame(row)
        ds.save_episode()
    ds.finalize()
    worst = check(LeRobotDataset(a.name, root=a.out), eps)
    print(f"{len(eps)} episodes, {sum(e[0]['steps'] for e in eps)} frames -> {a.out}; read back: "
          "state, action and stamps identical"
          + "".join(f", {k} mean difference at most {v:.2f}/255" for k, v in worst.items()))


if __name__ == "__main__":
    main()
