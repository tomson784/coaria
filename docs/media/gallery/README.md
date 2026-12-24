# Demo gallery GIFs

English | [日本語](README.ja.md)

This directory holds the GIFs (`<cell id>.gif`) used by [docs/gallery.md](../../gallery.md).

- `scripts/make_gallery.py --gifs` cuts them from the recordings in `outputs/videos/demos/<cell id>/`. Do not place them by hand.
- The entries and how each one is cut (start, length, frame count, width) are in `configs/demos/gallery.toml`. Width is 360 to 480 px, and each GIF is at most 1.5 MB (if it is larger, the GIF is cut again with fewer frames, fewer colors or a smaller width; the width does not go below 360 px; if it is still too large, the GIF is kept with a warning, so shorten the length).
- The multi-machine telemetry entry (`fleet_cad_pool_telemetry_fast_ego`) is cut from the overlay video `telemetry_overview.mp4`. `demos.py record` does not make this video, so make it first with `scripts/make_fleet_telemetry_video.py <recording folder> --view overview`.
- Each GIF shows one cycle of the scene's work from start to end (example: for loading, scoop, carry, dump into the truck bed, and the payload in the bed). The range is set per entry by `start_s` and `duration_s` in gallery.toml, and playback is at normal speed (`speed` 1.0).
- Only the GIFs of the gallery.toml entries are tracked in git (20 to 30 GIFs). There are currently 29 (the 29 cells of gallery.toml; about 17 MB in total).
- The YouTube video (the representative clips joined into one video) is made separately from the GIFs by `scripts/make_youtube_reel.py`. Videos are not tracked in git (["YouTube video" in demo_videos.md](../../demo_videos.md#youtube-video)).
