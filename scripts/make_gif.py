"""Cut a clip from a video into an animated GIF (README / docs), without the ffmpeg CLI.

  .venv/bin/python scripts/make_gif.py outputs/fleet/fleet_overview.mp4 docs/images/fleet.gif \
      --start 20 --end 32 --fps 10 --width 640

Frames are taken at --fps from [start, end) seconds of the source and resized to --width.
One shared palette (from a sample of the frames) keeps the GIF small and stable.
`make_gif()` is also used by scripts/make_gallery.py (docs/gallery.md).
"""
from __future__ import annotations

import argparse
from pathlib import Path


def make_gif(src: str | Path, dst: str | Path, start: float = 0.0, end: float | None = None,
             fps: float = 10.0, width: int = 640, speed: float = 1.0, colors: int = 128
             ) -> tuple[int, int]:
    """Write the GIF; returns (frames, ms per frame). Raises ValueError when the range is empty."""
    import imageio.v3 as iio
    import numpy as np
    from PIL import Image

    meta = iio.immeta(src)
    src_fps = float(meta.get("fps", 20.0))
    step = max(1, round(src_fps / fps))
    frames = []
    for k, frame in enumerate(iio.imiter(src)):
        t = k / src_fps
        if t < start:
            continue
        if end is not None and t >= end:
            break
        if (k - round(start * src_fps)) % step:
            continue
        im = Image.fromarray(np.asarray(frame)).convert("RGB")
        h = round(im.height * width / im.width)
        frames.append(im.resize((width, h), Image.LANCZOS))
    if not frames:
        raise ValueError("no frames in the requested range")
    # shared palette from a mosaic of sampled frames
    sample = frames[:: max(1, len(frames) // 8)]
    mosaic = Image.new("RGB", (width, sum(f.height for f in sample)))
    y = 0
    for f in sample:
        mosaic.paste(f, (0, y))
        y += f.height
    pal = mosaic.quantize(colors=colors, method=Image.Quantize.MEDIANCUT)
    out = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    duration = round(1000 * step / src_fps / speed)
    Path(dst).parent.mkdir(parents=True, exist_ok=True)
    out[0].save(dst, save_all=True, append_images=out[1:], duration=duration, loop=0,
                optimize=True)
    return len(out), duration


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--end", type=float, default=None)
    ap.add_argument("--fps", type=float, default=10.0)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed factor")
    ap.add_argument("--colors", type=int, default=128)
    args = ap.parse_args()
    try:
        n, duration = make_gif(args.src, args.dst, args.start, args.end, args.fps, args.width,
                               args.speed, args.colors)
    except ValueError as e:
        raise SystemExit(str(e)) from None
    print(f"{args.dst}: {n} frames, {duration} ms/frame, "
          f"{Path(args.dst).stat().st_size / 1e6:.2f} MB")


if __name__ == "__main__":
    main()
