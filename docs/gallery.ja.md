# デモ動画集

[English](gallery.md) | 日本語

<!-- このページ（と英語版の gallery.md）は scripts/make_gallery.py が作る。手で直さない（configs/demos/gallery.toml・youtube.toml・youtube_series.toml を直して作り直す） -->

COARIA のデモから、場面と建機ごとに代表を選んだ動画集。各項目に短い GIF、条件の説明、YouTube の動画へのリンクを載せる。YouTube は代表をつないだ 1 本の動画で、各項目のリンクはその項目の開始時刻に飛ぶ。
デモは紹介用で、物理の挙動と描画を確かめるためのもの。デモの上位の制御は参照実装ではない（作業手順や動きは組み込みのもので、ここでは調整しない）。

- 建機のモデルはすべて、シミュレーションのデモのために作った**架空の機械**で、パラメータはおおよその値（[README.ja.md の「建機のモデルについて」](../README.ja.md#建機のモデルについて)、[dynamics_scope.ja.md](dynamics_scope.ja.md)）。
- 動力学的な型と運動学的な型の違いは [dynamics_scope.ja.md](dynamics_scope.ja.md)、土砂の手法は [terrain_materials.ja.md](terrain_materials.ja.md) と [granular_entities.ja.md](granular_entities.ja.md)。
- 項目は撮影計画（[demo_videos.ja.md](demo_videos.ja.md)、`configs/demos/manifest.toml`）のセルから選ぶ。全セルの一覧と撮影の状況は `scripts/demos.py` が作る `outputs/videos/GALLERY.md`・`DEMOS.md`（ローカル、git の管理外）にある。

## 目次

<!-- toc:start -->
- [このページの作り方](#このページの作り方)
- [掘削（ホイールローダー cad_wl）](#掘削ホイールローダー-cad_wl)
- [ダンプへの積込み（cad_wl → cad_truck）](#ダンプへの積込みcad_wl--cad_truck)
- [バックホウ（油圧ショベル。cad_backhoe・cad_backhoe20）](#バックホウ油圧ショベルcad_backhoecad_backhoe20)
- [ブルドーザー（cad_dozer）](#ブルドーザーcad_dozer)
- [ダンプ（cad_truck）](#ダンプcad_truck)
- [複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）](#複数台cad_backhoecad_wlcad_truck-2-台)
- [そのほかの条件](#そのほかの条件)
- [シリーズ: タスクごとに全条件を並べた動画](#シリーズ-タスクごとに全条件を並べた動画)
<!-- toc:end -->

## このページの作り方

- 載せる項目と順序、GIF の切り出し方、日本語と英語の説明文: `configs/demos/gallery.toml`
- YouTube の動画: `scripts/make_youtube_reel.py` が代表をつないだ 1 本を作る（[demo_videos.ja.md の「YouTube の動画」](demo_videos.ja.md#youtube-の動画)）。URL と各項目の開始時刻は `configs/demos/youtube.toml`（URL が空か、開始時刻のない項目は「動画 準備中」）
- シリーズの動画: タスクごとに全条件を並べた動画の URL は `configs/demos/youtube_series.toml` の各 `[[video]]` の `url`（空なら「動画 準備中」）。ページ末尾に並ぶ
- GIF: `docs/media/gallery/<セルの id>.gif`。`outputs/videos/demos/<セルの id>/` の撮影から切り出す。ない項目は「GIF 準備中」

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py          # このページと英語版を作り直す
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --gifs   # GIF を切り出してから作り直す
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --check  # 古くないか、設定に誤りがないか
```

いまの項目は 29 本（GIF 29 本、YouTube のリンク 29 本）。

## 掘削（ホイールローダー cad_wl）

`run_dig.py`。ホイールローダーが山に入ってすくい、後退して放土する。既定は動力学的な型と剛体粒プール。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/cad_wl_pool_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール"> | **ホイールローダー cad_wl・剛体粒プール**<br>動力学的な型、剛体粒プール、土砂（粘着あり）。土砂は T0 の高さ場と剛体粒プール。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 土砂（粘着あり）、品質: fast<br>▶ [YouTube で見る（0:00〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=0s) |
| <img src="media/gallery/cad_wl_t0_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・T0 だけ"> | **ホイールローダー cad_wl・T0 だけ**<br>粒なし（`--grains 0`）。土砂は T0 の高さ場だけ。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: T0 だけ（高さ場、`--grains 0`）、材料: 土砂、品質: fast<br>▶ [YouTube で見る（0:24〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=24s) |
| <img src="media/gallery/cad_wl_mpm_region_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・MPM 局所パッチ"> | **ホイールローダー cad_wl・MPM 局所パッチ**<br>Genesis の MPM の粒子を局所のパッチに置く（region）。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: MPM 局所パッチ（region）、材料: 土砂、品質: fast<br>▶ [YouTube で見る（0:42〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=42s) |
| <img src="media/gallery/cad_wl_mpm_cut_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・MPM 削った分だけ"> | **ホイールローダー cad_wl・MPM 削った分だけ**<br>削った分だけ MPM の粒子にする（cut）。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: MPM 削った分だけ（cut）、材料: 土砂、品質: fast<br>▶ [YouTube で見る（0:57〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=57s) |
| <img src="media/gallery/cad_wl_mpm_coarse_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・MPM 大きな粒子"> | **ホイールローダー cad_wl・MPM 大きな粒子**<br>MPM の粒子を 0.1 m に大きくした版。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: MPM 大きな粒子（0.1 m）、材料: 土砂、品質: fast<br>▶ [YouTube で見る（1:12〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=72s) |
| <img src="media/gallery/cad_wl_pool_coarse_rock_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール・粗い岩"> | **ホイールローダー cad_wl・剛体粒プール・粗い岩**<br>材料を粗い岩にしたもの。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 粗い岩、品質: fast<br>▶ [YouTube で見る（1:28〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=88s) |
| <img src="media/gallery/cad_wl_pool_kinematic_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール・運動学的"> | **ホイールローダー cad_wl・剛体粒プール・運動学的**<br>運動学的な型（指令から姿勢を直接決め、反力は返さない）。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 土砂（粘着あり）、品質: fast<br>▶ [YouTube で見る（1:46〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=106s) |
| <img src="media/gallery/cad_wl_pool_photo_ego.gif" width="360" alt="ホイールローダー cad_wl・剛体粒プール・camera"> | **ホイールローダー cad_wl・剛体粒プール・camera**<br>ラスタライザーで見た目 camera（カメラらしい後処理: レンズのゆがみ・もや・JPEG など）。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 土砂（粘着あり）、品質: camera<br>▶ [YouTube で見る（2:03〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=123s) |
| <img src="media/gallery/cad_wl_pool_raytrace_ego.gif" width="360" alt="ホイールローダー cad_wl・剛体粒プール・raytracer + camera"> | **ホイールローダー cad_wl・剛体粒プール・raytracer + camera**<br>レイトレーサー（パストレース、オフライン）で見た目 camera。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 土砂（粘着あり）、品質: raytracer + camera<br>▶ [YouTube で見る（2:21〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=141s) |

## ダンプへの積込み（cad_wl → cad_truck）

`run_truck_loading.py`。cad_wl が砕石をすくい、cad_truck の荷台に積む。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/truck_loading_cad_wl_pool_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール"> | **ホイールローダー cad_wl・剛体粒プール**<br>cad_wl は動力学的な型、剛体粒プール、砕石。砕石は T0 の高さ場と剛体粒プール。<br>ダンプ積込み（run_truck_loading）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（2:39〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=159s) |
| <img src="media/gallery/truck_loading_cad_wl_t0_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・T0 だけ"> | **ホイールローダー cad_wl・T0 だけ**<br>粒なし（`--grains 0`）。荷台の積荷も高さ場。<br>ダンプ積込み（run_truck_loading）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: T0 だけ（高さ場、`--grains 0`）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（2:59〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=179s) |
| <img src="media/gallery/truck_loading_cad_wl_pool_kinematic_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール・運動学的"> | **ホイールローダー cad_wl・剛体粒プール・運動学的**<br>cad_wl を運動学的な型にしたもの。<br>ダンプ積込み（run_truck_loading）、ホイールローダー cad_wl<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（3:17〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=197s) |

## バックホウ（油圧ショベル。cad_backhoe・cad_backhoe20）

`run_site.py`。1 台で動かす。既定は動力学的な型。運動学的な型の動画は `--motion kinematic` で撮影。cad_backhoe20 は 20t クラスで、MPM の粒子の場面はない。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/cad_backhoe_pool_fast_ego.gif" width="400" alt="バックホウ cad_backhoe・剛体粒プール"> | **バックホウ cad_backhoe・剛体粒プール**<br>運動学的な型、剛体粒プール、砕石。<br>1 台の建機（run_site）、バックホウ cad_backhoe<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（3:35〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=215s) |
| <img src="media/gallery/cad_backhoe_pool_physical_fast_ego.gif" width="400" alt="バックホウ cad_backhoe・剛体粒プール・動力学的"> | **バックホウ cad_backhoe・剛体粒プール・動力学的**<br>動力学的な型（Genesis の剛体、反力を返す）。<br>1 台の建機（run_site）、バックホウ cad_backhoe<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（3:55〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=235s) |
| <img src="media/gallery/cad_backhoe_mpm_cut_fast_ego.gif" width="400" alt="バックホウ cad_backhoe・MPM 削った分だけ"> | **バックホウ cad_backhoe・MPM 削った分だけ**<br>削った分だけ MPM の粒子にする（cut）。<br>1 台の建機（run_site）、バックホウ cad_backhoe<br>運動モデル: 運動学的、土砂: MPM 削った分だけ（cut）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（4:13〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=253s) |
| <img src="media/gallery/cad_backhoe20_pool_fast_ego.gif" width="400" alt="バックホウ 20t cad_backhoe20・剛体粒プール"> | **バックホウ 20t cad_backhoe20・剛体粒プール**<br>20t クラスのバックホウ。運動学的な型、剛体粒プール、砕石。<br>1 台の建機（run_site）、バックホウ 20t cad_backhoe20<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（4:31〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=271s) |
| <img src="media/gallery/cad_backhoe20_pool_physical_fast_ego.gif" width="400" alt="バックホウ 20t cad_backhoe20・剛体粒プール・動力学的"> | **バックホウ 20t cad_backhoe20・剛体粒プール・動力学的**<br>20t クラスのバックホウの動力学的な型。<br>1 台の建機（run_site）、バックホウ 20t cad_backhoe20<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（4:49〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=289s) |

## ブルドーザー（cad_dozer）

`run_site.py`。ブレードで切った土を前に三日月形の押土として押す。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/cad_dozer_pool_fast_ego.gif" width="400" alt="ブルドーザー cad_dozer・剛体粒プール"> | **ブルドーザー cad_dozer・剛体粒プール**<br>運動学的な型、剛体粒プール、砕石。<br>1 台の建機（run_site）、ブルドーザー cad_dozer<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（5:07〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=307s) |
| <img src="media/gallery/cad_dozer_pool_physical_fast_ego.gif" width="400" alt="ブルドーザー cad_dozer・剛体粒プール・動力学的"> | **ブルドーザー cad_dozer・剛体粒プール・動力学的**<br>動力学的な型。<br>1 台の建機（run_site）、ブルドーザー cad_dozer<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（5:27〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=327s) |
| <img src="media/gallery/cad_dozer_mpm_cut_fast_ego.gif" width="400" alt="ブルドーザー cad_dozer・MPM 削った分だけ"> | **ブルドーザー cad_dozer・MPM 削った分だけ**<br>ブレードの前の帯を MPM の粒子にする（cut）。<br>1 台の建機（run_site）、ブルドーザー cad_dozer<br>運動モデル: 運動学的、土砂: MPM 削った分だけ（cut）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（5:45〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=345s) |

## ダンプ（cad_truck）

`run_site.py`。コンベヤの下で積込み、荷台を傾けて排出する。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/cad_truck_pool_fast_ego.gif" width="400" alt="ダンプ cad_truck・剛体粒プール"> | **ダンプ cad_truck・剛体粒プール**<br>運動学的な型、剛体粒プール、砕石。<br>1 台の建機（run_site）、ダンプ cad_truck<br>運動モデル: 運動学的、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（6:03〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=363s) |
| <img src="media/gallery/cad_truck_pool_physical_fast_ego.gif" width="400" alt="ダンプ cad_truck・剛体粒プール・動力学的"> | **ダンプ cad_truck・剛体粒プール・動力学的**<br>動力学的な型。<br>1 台の建機（run_site）、ダンプ cad_truck<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（6:23〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=383s) |
| <img src="media/gallery/cad_truck_mpm_region_fast_ego.gif" width="400" alt="ダンプ cad_truck・MPM 局所パッチ"> | **ダンプ cad_truck・MPM 局所パッチ**<br>荷台から降ろすところを MPM の局所パッチにする（region）。<br>1 台の建機（run_site）、ダンプ cad_truck<br>運動モデル: 運動学的、土砂: MPM 局所パッチ（region）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（6:41〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=401s) |

## 複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）

`run_fleet.py --models cad`。1 枚の地形を共有し、配車の合図で協調して積み込む。バックホウとホイールローダーの既定は動力学的な型で、運動学的な型の動画は `--motion kinematic` で撮影。ダンプは動力学的な型（Genesis の剛体）で、`--motion` では変わらない。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/fleet_cad_pool_fast_ego.gif" width="400" alt="複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール"> | **複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール**<br>バックホウとホイールローダーは運動学的な型、ダンプは動力学的な型。剛体粒プール、砕石。<br>複数台（run_fleet）、複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）<br>運動モデル: バックホウ・ホイールローダーは運動学的な型、ダンプは動力学的な型、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（6:59〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=419s) |
| <img src="media/gallery/fleet_cad_pool_physical_fast_ego.gif" width="400" alt="複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール・動力学的"> | **複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール・動力学的**<br>バックホウとホイールローダーも動力学的な型にしたもの（ダンプはいつも動力学的な型）。<br>複数台（run_fleet）、複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（7:19〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=439s) |
| <img src="media/gallery/fleet_cad_mpm_region_fast_ego.gif" width="400" alt="複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・MPM 局所パッチ"> | **複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・MPM 局所パッチ**<br>MPM の局所パッチ（region）を置いた版。<br>複数台（run_fleet）、複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）<br>運動モデル: バックホウ・ホイールローダーは運動学的な型、ダンプは動力学的な型、土砂: MPM 局所パッチ（region）、材料: 砕石、品質: fast<br>▶ [YouTube で見る（7:37〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=457s) |
| <img src="media/gallery/fleet_cad_pool_telemetry_fast_ego.gif" width="400" alt="複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール・バケットにかかる力・関節角・リアルタイム性の重ね描き"> | **複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）・剛体粒プール・バケットにかかる力・関節角・リアルタイム性の重ね描き**<br>`--telemetry` でバケットにかかる力（T0 の地形モデル。運動学的な型では機械に返さない）・関節角・リアルタイム性を telemetry.csv に記録し、`make_fleet_telemetry_video.py` で俯瞰の映像に重ね描きした動画。重ね描きは撮影の後に別に作る。<br>複数台（run_fleet）、複数台（cad_backhoe＋cad_wl＋cad_truck 2 台）<br>運動モデル: バックホウ・ホイールローダーは運動学的な型、ダンプは動力学的な型、土砂: 剛体粒プール（既定）、材料: 砕石、品質: fast、条件: バケットにかかる力・関節角・リアルタイム性の重ね描き（`--telemetry`）<br>▶ [YouTube で見る（7:55〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=475s) |

## そのほかの条件

場面と建機は上と同じで、フィールドや地形の格子を変えたもの。

| GIF | 内容 |
|---|---|
| <img src="media/gallery/cad_wl_pool_river_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・剛体粒プール・河川跡のフィールド"> | **ホイールローダー cad_wl・剛体粒プール・河川跡のフィールド**<br>背景のフィールドを河川跡にしたもの。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: 剛体粒プール（既定）、材料: 土砂（粘着あり）、品質: fast、条件: 河川跡のフィールド（`--field river`）<br>▶ [YouTube で見る（8:13〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=493s) |
| <img src="media/gallery/cad_wl_t0_cell03_fast_ego.gif" width="400" alt="ホイールローダー cad_wl・T0 だけ・T0 の格子 0.3 m"> | **ホイールローダー cad_wl・T0 だけ・T0 の格子 0.3 m**<br>T0 の高さ場の格子を 0.3 m にしたもの（既定は 0.1 m）。<br>掘削（run_dig）、ホイールローダー cad_wl<br>運動モデル: 動力学的（既定）、土砂: T0 だけ（高さ場、`--grains 0`）、材料: 土砂、品質: fast、条件: T0 の格子 0.3 m（`--cell 0.3`）<br>▶ [YouTube で見る（8:33〜）](https://www.youtube.com/watch?v=odLvFnK9Bow&t=513s) |

## シリーズ: タスクごとに全条件を並べた動画

タスクごとに 1 本、そのタスクの全セルをタイルで並べて比べる動画（`scripts/make_youtube_series.py`、設定は `configs/demos/youtube_series.toml`）。上の各項目のリンクの先の動画（代表をつないだ 1 本）とは別の動画。

- COARIA デモ: ホイールローダーの掘削（41 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=nXv5PUrDU8g)
- COARIA デモ: ホイールローダーのダンプへの積み込み（15 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=CRltBEVSDi0)
- COARIA デモ: バックホウの掘削と排土（64 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=FfJu3KfXvTY)
- COARIA デモ: ブルドーザーの押土（41 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=b3q974zJf4A)
- COARIA デモ: ダンプの積み込み・運搬・荷下ろし（35 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=rik9cfTbOgg)
- COARIA デモ: 4 台の建機（42 条件を並べて比較）: [YouTube で見る](https://www.youtube.com/watch?v=hLhABSwvasI)
