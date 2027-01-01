# デモ動画の撮影計画（マニフェスト）

[English](demo_videos.md) | 日本語

デモ動画（`outputs/videos`、GALLERY.md）を「何を撮るか」「いつ撮り直すか」で管理する仕組み。
修正のたびに全部を撮り直さず、影響のある動画だけを、決めた時点でまとめて撮る。
デモは紹介用で、動作やパラメータの調整はしない（ここで選ぶのは場面・手法・品質・カメラだけ）。

## 目次

<!-- toc:start -->
- [1 つの設定ファイル: `configs/demos/manifest.toml`](#1-つの設定ファイル-configsdemosmanifesttoml)
- [機械の運動モデルの軸](#機械の運動モデルの軸)
- [T0 の格子の軸](#t0-の格子の軸)
- [古いかどうかの判定](#古いかどうかの判定)
- [使い方](#使い方)
- [撮る時点](#撮る時点)
- [YouTube の動画](#youtube-の動画)
<!-- toc:end -->

## 1 つの設定ファイル: `configs/demos/manifest.toml`

| 部分 | 内容 |
|---|---|
| `[scripts]` | 場面ごとのデモスクリプトと既定の引数、カメラ（ego あり／なし）、場面の基本の運動モデル（`motion`） |
| `[machines]` | 建機（表の行）。場面と表示名 |
| `[methods]` | 土砂の手法（表の列）。場面ごとの追加引数。引数がない場面は非対応 |
| `[qualities]` | 描画の品質 |
| `[motion]` | 機械の運動モデル: `dynamic`、`kinematic` と、その引数（`--motion ...`）、セル id の接尾辞（`id_suffix`） |
| `[[unsupported]]` | 非対応の組み合わせと理由（GALLERY.md の表の脚注になる） |
| `[[unsupported_motion]]` | 対応していない運動モデル（建機 × 型、`methods` で手法も絞れる）と理由 |
| `[[unsupported_quality]]` | 建機と手法の組で撮れない描画設定と理由。`demos.py record` はこのセルを飛ばす。撮影済みの動画は残す |
| `[[matrix]]` / `[[cell]]` | 撮る動画（セル。この文書のセルは撮影の 1 項目で、T0 の格子のセルではない。T0 の格子は「セルの大きさ」、`--cell`）。matrix は掛け合わせから非対応を除いたもの |
| `[[milestone]]` | 実装の段階（main に入った日時つき）と、その段階で見た目が変わるセル（`affects`） |

公開用の動画集 [gallery.ja.md](gallery.ja.md) は、このマニフェストのセルから代表（約 30 本）を `configs/demos/gallery.toml` で選び、GIF と YouTube のリンク（`configs/demos/youtube.toml`）を付けたもの（`scripts/make_gallery.py` が作る）。YouTube は代表を 1 本につないだ動画で、下の「[YouTube の動画](#youtube-の動画)」で作る。全セルを並べるローカルの GALLERY.md・DEMOS.md とは別。

撮るのは assets/models の CAD モデルだけ（cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、cad_truck、複数台は `--models cad`）。cad_backhoe20（20t）は粒子の場面がなく、MPM の 3 手法は `[[unsupported]]`。
これまでに撮った動画は、履歴としてギャラリーに残す。

いまのセルは 238 本。下の表の本数は、`scripts/demo_manifest.py` の `cells()` と同じ展開で数えたマトリクスごとの数で、合計 238 本。GALLERY.md の表は次のとおり。

| マトリクス | 内容 | 本数 |
|---|---|---|
| `all` | 全建機 × 対応する全手法 × 全描画設定（セルの名前は fast・balanced・photo・raytrace。photo は `--quality camera`、raytrace は `--renderer raytracer --quality camera`）。どれも ego カメラ（機械に固定した前向きのカメラ。固定視点の `front` ではない）と場面のカメラで撮る | 104 |
| `materials` | 場面の既定以外の材料（土砂の粘着あり・なし、砕石、粗い岩）を fast で。粘着は剛体粒プールだけ、粗い岩は粒子モードと併用できない | 44 |
| `variants` | 河川跡のフィールド、カメラ画像の後処理のばらつき、複数台の計測値の重ね描き。既定の手法、fast | 13 |
| `truck_loading` | cad_wl から cad_truck への積込み。T0・剛体粒プール × 材料 | 7 |
| `motion` | 場面の基本でない運動モデル。T0 と建機の既定の手法、fast、ego カメラ付き。いまは掘削の cad_wl の運動学的な型と、site の場面の cad_truck・cad_backhoe・cad_dozer・cad_backhoe20・複数台 fleet_cad の動力学的な型 | 12 |
| `truck_loading_motion` | 同じことを積込みで（cad_wl の運動学的な型） | 2 |
| `motion_mpm` | 場面の基本でない運動モデル × MPM の粒子。建機が持つ `mpm_region`・`mpm_cut`・`mpm_coarse`、fast、ego カメラ付き。掘削の cad_wl の運動学的な型と、site の場面の cad_truck・cad_backhoe・cad_dozer と複数台 fleet_cad の動力学的な型 | 14 |
| `cell` | T0 の高さ場の格子 0.1・0.2・0.3 m（`--cell`）。T0 だけ（`--grains 0`）、場面の基本の運動モデル、fast、ego カメラ付き。掘削・cad_backhoe・cad_backhoe20・cad_dozer・cad_truck・複数台 | 18 |
| `truck_loading_cell` | 同じことを積込みで | 3 |
| `cell_motion` | `cell` の 3 つの格子を、場面の基本でない運動モデルで（掘削は運動学的、cad_backhoe・cad_backhoe20・cad_dozer・cad_truck・複数台は動力学的） | 18 |
| `truck_loading_cell_motion` | 同じことを積込みで（運動学的） | 3 |

## 機械の運動モデルの軸

- どの機械にも動力学的（`--motion dynamic`）と運動学的（`--motion kinematic`）の型を用意する。スクリプトの既定はどれも動力学的。マニフェストの場面の基本は、掘削・ダンプ積込みは動力学的、site の場面（`run_site.py`: cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）・複数台は運動学的（`[scripts.*].motion`）。契約 0.4.0 より前のマニフェストのキーは `[dynamics.physical|kinematic]`・`[scripts.*].dynamics`・`[[unsupported_dynamics]]` で、古いキーもいまも読む（同じキーの新旧の両方があれば誤り）。
- どのセルの引数にも `--motion <型>` を書く。基本の型のセルは、id に型を付けない。もう一方の型のセルは、id に `_<id_suffix>` を付ける（例 `cad_wl_pool_kinematic_fast_ego`、`truck_loading_cad_wl_t0_kinematic_fast_ego`）。動力学的な型の接尾辞は `physical` のまま（`cad_backhoe_pool_physical_fast_ego`）。セル id が録画の鍵だから。
- 撮るのは fast・ego カメラ付きで、T0 と建機の既定の手法と、MPM の手法（`mpm_region`・`mpm_cut`・`mpm_coarse`）だけ。ほかの品質・材料・条件は基本の型だけ。
- 実行とセルは report.json の `motion` で突き合わせる（契約 0.4.0 より前の実行は `dynamics` で、`physical` は `dynamic` のこと。記録した引数の `--dynamics physical` は `--motion dynamic` と同じとみなす）。どちらのキーもない実行（古い実行）は場面の基本とみなす。
- 動力学的な型は site の場面の cad_truck・cad_backhoe・cad_dozer・cad_backhoe20・複数台 fleet_cad（`fleet_cad_t0_physical_fast_ego`、`fleet_cad_pool_physical_fast_ego`）。いまは全機種が両方の型を持つので、`[[unsupported_motion]]` の規則はない（規則があれば、表に「— 非対応」と理由を出す）。`[[unsupported_motion]]` には手法を絞る `methods` を書ける（書いた規則は、その手法のセル・行にだけ当たる）。
- GALLERY.md には「機械の運動モデル：動力学的と運動学的」の表（場面 × 建機 × 手法、列が型）と、手法 × 建機の実施状況の 4 つ目の表（列が型）が出る。手法・品質・正面カメラの 3 つの表は基本の型の実行だけを数える。DEMOS.md の一覧には「運動モデル」の列がある。
- 自動検査（`scripts/demo_checks.py`）は、作業手順の段階がタイムアウトで終わった実行（report.json の `phase_timeouts`）を「注意」にする。
- 自動検査は、接触の監視（report.json の `machine_contacts`、[contacts.ja.md](contacts.ja.md) §3）で作業具の衝突形状がダンプの部品の箱に入った実行を、深さ 0.05 m 超（`machine_contact_m`）で NG、0 超で「注意」にする。保守的な箱の重なりだけ（`box_overlap_ticks`）は出さない。動力学的な型で作業具に物理の接触力が出た実行（`machine_contacts.physics.ticks` > 0）は NG。

## T0 の格子の軸

4 つのスクリプトの `--cell`（m）で T0 の高さ場の格子を変える。場面の既定は 0.1 m（掘削・積込み・現場）、0.2 m（複数台）で、マニフェストの `[scripts.*].cell` に書く。セルの `[variants.cell01|cell02|cell03]` は既定と同じ値でも `--cell` を明示して撮り、`report.json` の `cell` で照合する。普通のセル（格子の軸なし）は、`--cell` を明示した実行と、場面の既定と違う格子の実行を拾わない（`--cell` を足す前の実行は `cell` がないので拾う）。GALLERY.md の「T0 の格子の大きさ」の表に、動力学的・運動学的の行に分けて、各実行の RTF と並べて載せる。

## 古いかどうかの判定

実行の report.json から撮影時刻（`provenance.recorded_at`）を取る。記録がない古い実行は report.json の更新時刻を使う（`scripts/video_milestones.py`）。git の履歴は見ない。段階の `date` 以後に撮った実行がその段階を含む。

セルは次のどちらかに当たると古い（🟡）。
- 撮影が、セルに影響する段階の `date` より前である。影響は `affects` の machines・methods・qualities・scenes で決まり、書いていない項目は全部に当たる。
- 記録された引数（report.json の `provenance.argv`）が、マニフェストの今の引数と違う。

見た目が変わる変更をマージしたら、`[[milestone]]` を 1 つ足して `date` と `affects` を書く。たとえば
ホイールローダーの剛体粒プールを既定にする milestone は `machines = ["@wl"], methods = ["pool"]` なので、古くなるのは
ホイールローダーのプールのセルだけになる。T0・粒子・`@site` の建機（cad_backhoe・cad_backhoe20・cad_dozer・cad_truck）・複数台は撮り直さない。

## 使い方

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py status          # 全セル: ✅ / 🟡（理由）/ ❌
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --dry-run  # 撮るものと所要時間の目安
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record            # 未撮影と古いものを撮る → GALLERY.md, DEMOS.md
env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --ids cad_wl_pool_fast_ego --force
```

- 撮影は 1 本ずつ行う（描画が GPU を共有するため）。GPU のロックが要るときは `--wrapper <ロックスクリプト>` を指定し、各コマンドの前に付ける。
- 出力先は `outputs/videos/demos/<セル id>/`。前の撮影は `outputs/videos/previous_demos/<id>_<時刻>/` に移す。`--root <フォルダ>`（サブコマンドの前に書く）を付けると、どちらもそのフォルダの下（`<フォルダ>/demos/`、`<フォルダ>/previous_demos/`）になる。`status` が読むのと同じ場所である。
- 撮ったあとに report.json を分類し直して、セルと合っているか確かめる。合わない場合は失敗として報告し、間違ったラベルの動画は残さない。
- 所要時間は前回の `wall_s` に、場面の構築と書き出しの分として 30 秒を足した目安で、実測ではない。

## 撮る時点

修正のたびには撮らない。区切りのよい時点で `status` を見て、🟡 と ❌ をまとめて `record` する。

## YouTube の動画

YouTube には、[gallery.ja.md](gallery.ja.md) の代表（`configs/demos/gallery.toml` の項目）を 1 本につないだ動画を載せる。全セル（238 本）をつなぐと数時間になるので載せない。全条件はこのページと GALLERY.md の表で見る。

`scripts/make_youtube_reel.py` が作る。録画は撮り直さず、各項目のセルの最新の撮影（`demos.py status` と同じ判定）から、gallery.toml の GIF と同じカメラの映像を切り出す。

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --dry-run      # 構成とチャプターだけ
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py                # outputs/youtube/reel.mp4
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --ids cad_wl_pool_fast_ego cad_dozer_pool_fast_ego --res 1280x720 --out /tmp/reel/reel.mp4
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --update-toml  # youtube.toml の開始時刻を reel.json から
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_reel.py --texts-only --repository https://github.com/<owner>/coaria  # description.md などだけ。動画はそのまま
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py                     # gallery.md のリンクを更新
```

- 説明文: `description.md` には撮影日、計測環境、genesis-world の版を書く。撮影のコミット ID は `reel.json` にだけ残す。リンクの行は、gallery.toml の `[reel].repository` か `--repository` を与えたときだけ出す（`make_youtube_series.py` も同じく `[series].repository` か `--repository`、`--texts-only` を持つ）。
- 構成: 最初に表紙（4 秒）、節ごとに節の見出し（2 秒）、そのあと各項目の切り出し（既定 18 秒、音声なし）。既定は 1920×1080、20 fps（カメラと同じ）、libx264。`--encoder h264_nvenc`、`--fps`、`--res`、`--corner`（重ね書きの隅）を選べる。元の映像は縦横比を保って拡大し、余りは黒で埋める。
- 切り出す範囲: 項目の `reel_start_s`・`reel_duration_s`（gallery.toml、省略すると GIF の `start_s` と `[reel].duration_s`）。映像が短いときは開始を前にずらし、それでも 10 秒に満たないときは最後のコマを止めて 10 秒にする（YouTube のチャプターは 1 つ 10 秒以上）。
- 隅の重ね書き（既定は左上、半透明の箱。項目の `reel_box` で項目ごとに `tl`・`tr`・`bl`・`br` か `above` を選べる。`above` は映像を縮めて上に空けた帯に箱を置く。四隅に元の映像の文字や図がある `telemetry_overview` で使う）:
  1. 題目: 場面と項目の題（gallery.ja.md と同じ）。例「掘削: ホイールローダー cad_wl・剛体粒プール」
  2. 条件: 土砂の手法、画質、動力学的か運動学的か（スクリプトの既定の動力学的なら「（既定）」）、撮影したカメラの台数・解像度・周期
  3. その撮影の RTF（report.json の `rtf`）と、計測の環境（`[reel].environment`）、Genesis の計算機（report.json の `device`。例「Genesis は CPU」）、撮影日
  4. 注記「シミュレーション時刻で等倍再生（RTF は計算の速さで、再生速度ではない）」
- 書き出すもの（`--out` と同じフォルダ）: `chapters.txt`（YouTube のチャプター。最初は 0:00、1 つ 10 秒以上を確かめる）、`description.md`（概要欄の案。チャプター、条件の見方、計測環境、リポジトリへのリンクの空欄。5000 字を超えると警告）、`reel.json`（項目ごとの動画の中の開始時刻、セル、撮影のフォルダ、RTF、撮影のコード）。
- 撮影がない項目、映像がない項目、コードにないモデル（`legacy_*`）や手元の機械モデル（`local_*`）が撮影のフォルダか report.json に出てくる項目は WARNING を出して飛ばし、最後に一覧を出す。古い撮影（`demos.py status` の 🟡）は使うが、構成の一覧に理由を出す。複数台のテレメトリの項目は `telemetry_overview.mp4` がないと俯瞰の映像（重ね描きなし）で代え、作り方を出す。
- 日本語のフォント: `--font`、なければ環境変数 `COARIA_REEL_FONT`、なければ Noto CJK（Linux）か `/mnt/c/Windows/Fonts` の BIZ UD ゴシック・メイリオ・游ゴシック（WSL）の順に探す。フォントは描画のときに読むだけで、リポジトリには入れない。
- 動画と書き出したものは `outputs/youtube/`（git の管理外）。アップロードは手で行う。

**RTF について**

- 動画はシミュレーション時刻で等倍に再生する。RTF は計算の速さ（シミュレーション時間 ÷ 実時間）で、動画の再生速度ではない。これを重ね書きと概要欄の両方に書く。
- 載せる RTF は、公開する時点のコードで撮り直した撮影の値にする。RTF はコードで変わる（例: numba の CPU カーネル）。古い撮影から作った動画は試し用で、公開しない。

**gallery.md のリンク**

`configs/demos/youtube.toml` は動画 1 本の `url`（と任意の `title`）と、項目ごとの開始時刻 `[start]`（秒）を持つ。手順は、動画を作る → アップロードする → `url` を書く → `--update-toml`（アップロードしたのと同じ書き出しの reel.json から `[start]` を書く）→ `make_gallery.py`。gallery.md の各項目は `url` に `t=<秒>s` を付けたリンク（その項目のチャプターの頭）になる。`url` が空か、`[start]` にない項目は「動画 準備中」。

**シリーズ（タスクごとに 1 本）**

リールのほかに、`scripts/make_youtube_series.py` がタスクごとに 1 本、全 6 本（dig、truck_loading、backhoe、dozer、dump_truck、fleet）の動画を作る。各動画はそのタスクの全セルをタイルで並べて比べるもの（設定: `configs/demos/youtube_series.toml`）。動画をアップロードしたら、その URL を `youtube_series.toml` の該当する `[[video]]` の `url` に貼る（空はまだアップロードしていないこと。YouTube の動画の URL だけ受け付ける）。`scripts/make_gallery.py` が、gallery.ja.md の末尾の「シリーズ: タスクごとに全条件を並べた動画」にシリーズの動画をリンク付きで並べる（`url` が空の間は「動画 準備中」）。説明文は再エンコードせずに書ける:

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_youtube_series.py --texts-only --repository https://github.com/<owner>/coaria  # chapters.txt、description.md、series.json
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py                     # gallery.ja.md のシリーズのリンクを更新
```
