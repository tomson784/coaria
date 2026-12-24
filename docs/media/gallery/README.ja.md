# デモ動画集の GIF

[English](README.md) | 日本語

[docs/gallery.ja.md](../../gallery.ja.md) の GIF（`<セルの id>.gif`）を置く場所。

- `scripts/make_gallery.py --gifs` が `outputs/videos/demos/<セルの id>/` の撮影から切り出す。手で置かない。
- 項目と切り出し方（開始・長さ・コマ数・幅）は `configs/demos/gallery.toml`。幅は 360〜480 px、1 本 1.5 MB まで（超えるとコマ数・色数・幅を下げて切り直す。幅は 360 px より下げない。それでも超えるときは警告を出して残すので、長さを縮める）。
- 複数台のテレメトリの項目（`fleet_cad_pool_telemetry_fast_ego`）は、重ね描きの動画 `telemetry_overview.mp4` から切り出す。この動画は `demos.py record` では作られないので、先に `scripts/make_fleet_telemetry_video.py <撮影のフォルダ> --view overview` で作る。
- 各 GIF は場面の作業を始めから終わりまで 1 サイクル見せる（例: 積込みは、すくい・運搬・荷台への放土・荷台の積荷まで）。範囲は gallery.toml の項目ごとの `start_s`・`duration_s` で、再生は等速（`speed` 1.0）。
- git に入れるのは gallery.toml の項目の GIF だけ（20〜30 本）。今は 29 本（gallery.toml の 29 セル。合計約 17 MB）。
- YouTube の動画（代表を 1 本につないだもの）は GIF とは別に `scripts/make_youtube_reel.py` が作る。動画は git に入れない（[demo_videos.md の「YouTube の動画」](../../demo_videos.ja.md#youtube-の動画)）。
