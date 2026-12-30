"""Videos and stills of a recorded run (`scripts/run_*.py`).

The tiled video is composed and written frame by frame, so its frames are never held in memory
next to those of the cameras.
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence
from pathlib import Path

import numpy as np


def tile(images: Sequence[np.ndarray]) -> np.ndarray:
    """Images of one size side by side, two in a row; an odd one out gets a black neighbour."""
    images = [*images, *[np.zeros_like(images[0])] * (len(images) % 2)]
    return np.concatenate([np.concatenate(images[j:j + 2], 1)
                           for j in range(0, len(images), 2)], 0)


def write_videos(out: Path, prefix: str, frames: Mapping[str, Sequence[np.ndarray]], fps: int,
                 stills: Mapping[str, int]) -> None:
    """Write `<prefix>_<view>.mp4` of every camera and, from two cameras on, the tiled
    `<prefix>_grid.mp4`. `stills`: phase -> frame index (the last frame if there are fewer), written
    as `frame_<phase>.png` from the tiled frames, or from those of a single camera."""
    import imageio
    for view, images in frames.items():
        imageio.mimsave(out / f"{prefix}_{view}.mp4", images, fps=fps, macro_block_size=8)
    n = min(len(images) for images in frames.values())
    names: dict[int, list[str]] = {}
    for phase, i in stills.items():
        names.setdefault(min(i, n - 1), []).append(phase)

    def save(i: int, image: np.ndarray) -> None:
        for phase in names.get(i, ()):
            imageio.imwrite(out / f"frame_{phase}.png", image)

    views = list(frames.values())
    if len(views) == 1:
        for i in names:
            save(i, views[0][i])
        return
    with imageio.get_writer(out / f"{prefix}_grid.mp4", fps=fps, macro_block_size=8) as video:
        for i in range(n):
            image = tile([images[i] for images in views])
            video.append_data(image)
            save(i, image)
