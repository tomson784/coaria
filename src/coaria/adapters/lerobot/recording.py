"""Record an episode of joint-level commands for a LeRobot dataset (provisional, NumPy only).

One folder per episode:

- `meta.json`: format, machine, command schema, response of the machine to its commands
  (`actuators`), fps, task text, names and units of the columns, cameras (size, optional static
  calibration);
- `steps.npz`: one row per control period: `state` (the feedback of the joint command schema:
  what joint and wheel encoders report), `action` (the command computed from that observation),
  `stamp_ns` (of the observation) and `<camera>_stamp_ns` (acquisition of its image);
- `<camera>.rgb`: the images, raw uint8 (rows, height, width, 3);
- `result.json` (optional, `EpisodeRecorder.close(result=...)`): how the work went. It may hold
  ground truth, and the conversion does not read it.

Only the joint feedback and the camera images of an `Observation` are read: never
`Observation.state`, a pose or the terrain. The recorder loses nothing: a late, missing or
non-finite value is an error.
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from coaria.core.actuator_table import actuators_table
from coaria.core.contracts import INTERFACE_VERSION, Observation
from coaria.core.joint_response import NO_RESPONSE, ActuatorConfig
from coaria.core.machine import MachineCommand, MachineSchema

FORMAT = "coaria-episode/0.1"
CAMERA_PREFIX = "camera_"


class EpisodeRecorder:
    """`add(obs, cmd)` once per control period with the command computed from `obs`, then
    `close()`. `cameras`: names without the `camera_` prefix. An image may be at most
    `max_image_age_ns` older than its observation (0: rendered at the same tick). `actuators`:
    the response that the machine ran with (`machines.package.machine_actuators`)."""

    def __init__(self, out: Path, schema: MachineSchema, *, machine: str, fps: int, task: str,
                 actuators: ActuatorConfig,
                 cameras: tuple[str, ...] = (), max_image_age_ns: int = 0,
                 calibration: dict | None = None) -> None:
        if fps < 1 or 1_000_000_000 % fps:
            raise ValueError("fps must divide one second in ns")
        if not task.strip():
            raise ValueError("task text is empty")
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        if any(self.out.iterdir()):
            raise FileExistsError(f"{self.out} is not empty")
        self.schema, self.machine, self.fps, self.task = schema, machine, fps, task
        self.cameras, self.max_age = tuple(cameras), max_image_age_ns
        self.calibration = calibration or {}
        self.actuators = actuators_table(actuators)
        self.period_ns = 1_000_000_000 // fps
        self._epoch: tuple | None = None
        self._state: list[tuple] = []
        self._action: list[tuple] = []
        self._ns: list[int] = []
        self._cam_ns: dict[str, list[int]] = {c: [] for c in self.cameras}
        self._shape: dict[str, tuple] = {}
        self._files = {c: (self.out / f"{c}.rgb").open("wb") for c in self.cameras}

    def __len__(self) -> int:
        return len(self._ns)

    def add(self, obs: Observation, cmd: MachineCommand) -> None:
        fb, S, st = obs.machine, self.schema, obs.stamp
        if fb is None or fb.schema_id != S.id or cmd.schema_id != S.id:
            raise ValueError(f"the recording takes the feedback and commands of {S.id}")
        if fb.stamp != st or cmd.stamp != st:
            raise ValueError("feedback, command and observation must have the same stamp")
        clock = (st.domain, st.epoch)
        if self._ns and (clock != self._epoch or st.ns - self._ns[-1] != self.period_ns):
            raise ValueError(f"observations must be {self.period_ns} ns apart in one epoch")
        S.check_inputs(cmd.values)
        if len(fb.values) != len(S.outputs) or not np.isfinite(fb.values).all():
            raise ValueError("feedback values must be finite and complete")
        frames = {f.name.removeprefix(CAMERA_PREFIX): f for f in obs.sensors}
        images = {}
        for c in self.cameras:
            f = frames.get(c)
            if f is None:
                raise ValueError(f"no image of camera {c}")
            if f.encoding != "rgb8" or not f.stamp.same_clock(st):
                raise ValueError(f"camera {c}: needs an rgb8 image of the same clock")
            if not 0 <= st.ns - f.stamp.ns <= self.max_age:
                raise ValueError(f"camera {c}: the image is {st.ns - f.stamp.ns} ns older than "
                                 f"the observation (at most {self.max_age})")
            a = np.ascontiguousarray(f.payload)
            if a.dtype != np.uint8 or a.shape != self._shape.get(c, a.shape):
                raise ValueError(f"camera {c}: the images must be uint8 of one size")
            images[c] = (a, f.stamp.ns)
        for c, (a, ns) in images.items():
            self._shape[c] = a.shape
            self._files[c].write(a.tobytes())
            self._cam_ns[c].append(ns)
        self._epoch = clock
        self._ns.append(st.ns)
        self._state.append(tuple(fb.values))
        self._action.append(tuple(cmd.values))

    def close(self, result: dict | None = None) -> Path:
        for f in self._files.values():
            f.close()
        if not self._ns:
            raise ValueError("the episode has no steps")
        S = self.schema
        np.savez(self.out / "steps.npz", state=np.asarray(self._state, np.float64),
                 action=np.asarray(self._action, np.float64),
                 stamp_ns=np.asarray(self._ns, np.int64),
                 **{f"{c}_stamp_ns": np.asarray(v, np.int64) for c, v in self._cam_ns.items()})
        if result is not None:
            (self.out / "result.json").write_text(json.dumps(result, indent=1))
        meta = {"format": FORMAT, "interface": INTERFACE_VERSION, "machine": self.machine,
                "schema": S.id, "actuators": self.actuators, "fps": self.fps, "steps": len(self), "task": self.task,
                "state": [{"name": c.name, "unit": c.unit} for c in S.outputs],
                "action": [{"name": c.name, "unit": c.unit, "low": c.lo, "high": c.hi}
                           for c in S.inputs],
                "cameras": {c: {"shape": list(self._shape[c]),
                                "calibration": self.calibration.get(c)} for c in self.cameras}}
        # last: a folder without meta.json is an unfinished recording
        (self.out / "meta.json").write_text(json.dumps(meta, indent=1, default=lambda a: a.tolist()))
        return self.out


def load_episode(folder: Path) -> tuple[dict, dict[str, np.ndarray], dict[str, np.ndarray]]:
    """(meta, columns, images) of a recording; the images are memory-mapped."""
    folder = Path(folder)
    meta = json.loads((folder / "meta.json").read_text())
    if meta["format"] != FORMAT:
        raise ValueError(f"{folder}: format {meta['format']!r}, expected {FORMAT!r}")
    meta.setdefault("actuators", {"model": NO_RESPONSE})  # recorded without a response
    with np.load(folder / "steps.npz") as z:
        cols = {k: z[k] for k in z.files}
    n = meta["steps"]
    if any(len(v) != n for v in cols.values()):
        raise ValueError(f"{folder}: columns of different length")
    images = {}
    for c, d in meta["cameras"].items():
        a = np.memmap(folder / f"{c}.rgb", np.uint8, "r")
        images[c] = a.reshape(n, *d["shape"])
    return meta, cols, images


__all__ = ["FORMAT", "EpisodeRecorder", "load_episode"]
