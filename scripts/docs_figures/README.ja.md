# 文書の図を作るスクリプト

[English](README.md) | 日本語

`docs/images/<文書>/` の図を作り直すためのスクリプトです。リポジトリの根から実行します。

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/<スクリプト>.py [名前 ...]
```

- 名前を省くと、そのスクリプトの図をすべて作ります（`genesis_shots.py` と `terrain_materials_shots.py` は名前が必須で、`all` で全部）。
- 図の中の文字は英語です（日本語のフォントがあることを前提にしないため）。説明は文書の日本語の説明文にあります。
- 作業用のファイルは `outputs/docs_figures/` と `outputs/docs_shots/` に出ます（git の対象外）。
- 値は暫定のパラメータの結果です。Mock の図は Mock、模式図は模式図と、文書の説明文に書いています。

## 目次

<!-- toc:start -->
- [一覧](#一覧)
- [名前の一覧](#名前の一覧)
- [1回の実行かどうか](#1回の実行かどうか)
- [注意](#注意)
<!-- toc:end -->

## 一覧

| スクリプト | 作る図（出力先） | 種類 | 実行時間 |
|---|---|---|---|
| `algorithms.py` | `docs/images/algorithms/*.png`、`camera_model_variants.jpg`（algorithms.md） | CPU（Genesis を読み込まない） | 約 7 s |
| `ros2.py` | `docs/images/ros2/*.png`（ros2.md、ros2_measurements.md）、`docs/images/interface/*.png`（interface_contract.md） | CPU。`capture` だけ Docker（Mock） | 約 2.5 s（`capture` なし） |
| `architecture.py` | `docs/images/architecture/*.png`（architecture.md） | CPU | 約 0.8 s |
| `demo_motion.py` | `docs/images/demo_motion/` の `dig_phases_mock.png`、`truck_loading_path.png`、`backhoe_phases.png`、`dozer_push.png`（demo_motion.md） | CPU（運動学の計算だけ。Genesis のシーンを作らない） | 約 16 s |
| `extending.py` | `docs/images/extending/` の `materials_effect.png`、`terrain_calls_hooks.png`、`two_layer_commands.png`（extending/） | CPU | 約 2.6 s |
| `terrain_materials.py` | `docs/images/terrain_materials/*.png`（terrain_materials.md） | CPU（Genesis を読み込まない） | 約 10.6 s |
| `terrain_materials_shots.py` | `docs/images/terrain_materials/*.jpg`（terrain_materials.md） | GPU（Genesis 1.5、ラスタライザ、1 本ずつ） | 未計測 |
| `genesis_shots.py` | Genesis の画面の JPEG（algorithms/、demo_motion/、extending/ と `fleet_gantt.png`） | GPU（Genesis 1.5、ラスタライザ） | 未計測（Genesis の初期化を含む） |
| `render_compare.py` | `docs/images/render_quality_presets.jpg`、`raytrace_compare.jpg`（manual.md 5.4・5.5） | GPU（Genesis、`run_dig.py` を cad_wl で 3 本 + 5 本、1 本ずつ。レイトレーサ（`--renderer raytracer`）は OptiX が要る。`--compose-only` で保存済みのフレームから並べるだけ） | 未計測 |
| `granular.py` | `docs/images/granular/granular_*.png・jpg`、`docs/bench/granular_compare.csv`（granular_entities.md §4.1）、`coarse_sheet` で `docs/images/granular/coarse_cad_wl_closeup_p*.jpg` | CPU（`outputs/videos/granular/` と `outputs/docs_shots/granular_coarse_p*/` の実行結果を読むだけ） | 未計測 |
| `site_granular.py` | `docs/images/granular/site_*.png・jpg`、`docs/bench/site_granular_compare.csv`（granular_entities.md §6） | CPU（`outputs/videos/site_granular/` の実行結果を読むだけ。`csv` で表、引数なしで図） | 未計測 |
| `rtf_matrix.py` | `docs/images/rtf_matrix/*.png`（rtf_matrix.md） | CPU（`docs/bench/rtf_matrix.csv` を読むだけ） | 未計測 |
| `ext_topics.py` | `docs/images/ext_topics/*.png`（ext_topics_bridge.md） | CPU（ROS・Genesis・Docker なし） | 未計測 |
| `ego_demo_frames.py` | `docs/images/algorithms/` の `ego_demo_views.jpg`、`ego_fleet_grid.jpg`（algorithms.md） | CPU（`outputs/videos/ego/<実行>/` の ego のデモ動画からフレームを選ぶだけ。`--videos <フォルダ>`） | 未計測 |
| `_style.py` | 共通の見た目（色の順、PNG の減色、段階の帯） | — | — |

模式図の graphviz は `/usr/bin/dot` を使います。実行時間は各 1 回の実行の値です。

## 名前の一覧

- `algorithms.py`: `ledger`、`cut_section`、`bucket_profiles`、`capacity`、`tool_modes`、`relax`、`vessel`、`wheel_support`、`valve`、`traction`、`camera_model`、`excavator_ik`、`tracker_step`、`machine_response`、`tracker_overshoot`、`dig_stall`
- `ros2.py`: `bridge_graph`、`m4_graph`、`latest_slot`、`fifo_lockstep`、`expiry`、`domain`、`signs`、`validation`、`terminal`、`latency`。`capture` は Mock のコンテナ（`docker/compose.ros2.yaml`）で端末の出力を取り、`terminal` がそれを画像にします。
- `demo_motion.py`: `dig`、`truck`、`backhoe`、`dozer`
- `terrain_materials.py`: `layers`、`ledger_flow`、`params`、`column_cut`、`relax`、`reaction`、`grain_pool`（`rock_pool` は非推奨の別名）、`conveyor`（`vessel_heap.png` も作る）、`tiles`、`rates`
- `terrain_materials_shots.py`: `materials`、`rocks`、`grid`、`conveyor`、`vessel`、`scenery`、`all`（`--compose-only` で保存済みのフレームから作り直す）
- `genesis_shots.py`: `dig_crowd`、`support_boxes`、`camera_presets`、`ego_cameras`、`truck_bed`、`backhoe_strip`、`dozer_berm`、`truck_conveyor`、`fleet`、`fleet_gantt`、`cad_lineup`、`all`
  - `fleet_gantt` は `fleet` が残した `outputs/docs_shots/fleet/report.json` を読みます。先に `fleet` を実行してください。
  - `--compose-only` を付けると、Genesis を動かさずに、保存済みの候補のフレームから画像だけを作り直します。
- `ext_topics.py`: `fig_topics`、`fig_joint_map`、`fig_steering`、`fig_ttl`、`fig_odom`

## 1回の実行かどうか

- **1回の実行（シミュレーション1本）の図**:
  - `algorithms.py` の `ledger`、`cut_section`、`tool_modes`、`vessel`、`excavator_ik`、`tracker_step`（Mock）
  - `ros2.py` の `expiry`（Mock、ROS なし）、`terminal`（Mock のコンテナでの1回の出力）
  - `demo_motion.py` の4つすべて（`dig` は Mock）
  - `genesis_shots.py` のすべて（各ショットが Genesis の1回の実行。`fleet_gantt` は `fleet` と同じ実行）
  - `ego_demo_frames.py`（機械ごとに、撮影したデモの 1 回の実行のフレーム）
- **`docs/bench/` の計測データの図**: `algorithms.py` の `machine_response`、`tracker_overshoot`、`dig_stall`、`ros2.py` の `latency`、`rtf_matrix.py` のすべて
- **乱数を使わない計算の図**（何度実行しても同じ）: `algorithms.py` の `bucket_profiles`、`capacity`、`relax`、`wheel_support`、`valve`、`traction`、`camera_model`（シード固定）、`extending.py` の `materials_effect.png`
- **模式図**: `ros2.py` の `bridge_graph`、`m4_graph`、`domain`、`validation`、`signs`、`fifo_lockstep` の下段、`architecture.py` の `layers.png`、`rates.png`、`async_render_timeline.png`（棒の長さは説明用の値）、`extending.py` の `terrain_calls_hooks.png`、`two_layer_commands.png`、`ext_topics.py` の `fig_topics`。`latest_slot` と `fifo_lockstep` の到着時刻は手で決めた固定の列で、クラスは本物です。

## 注意

- `genesis_shots.py` は GPU を使います。実行の前に `docker ps` でベンチマークのコンテナが動いていないことを確かめます（スクリプトも確かめます）。Genesis は1つずつ実行します。
- 使う機械は公開のモデルだけです（`assets/models` の cad_*）。
- `algorithms.py`、`demo_motion.py`、`genesis_shots.py` は cad_* の機種だけを使います。手元の機械モデル（配布しないモデル。`coaria.local_models` のマニフェストに書いたもの）は図に使いません。
