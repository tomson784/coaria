# アセット

[English](README.md) | 日本語

git で管理するのは `models/`、このファイル、その英語版（`README.md`）だけです。`.gitignore` が `assets/` の下のほかのものをすべて無視するので、手元の機械モデル（配布しないモデル）を、管理するものの隣に commit せずに置けます。

## 目次

<!-- toc:start -->
- [`models/` — 管理する、Apache-2.0](#models--管理するapache-20)
- [手元の機械モデル（配布しないモデル） — commit しません](#手元の機械モデル配布しないモデル--commit-しません)
<!-- toc:end -->

## `models/` — 管理する、Apache-2.0

これらはシミュレーションのデモのために作った架空の機械で、実在の製品を表すものではありません。寸法、質量、慣性、関節の範囲などのパラメータは、おおよその値か仮に決めた値です（README の [建機のモデルについて](../README.ja.md#建機のモデルについて) を参照）。

このプロジェクトのために CAD の書き出しとして作った架空の建設機械です。機械ごとに ROS 形式の機械モデル（URDF などの description パッケージ）が 1 つあります（`<package>/urdf/*.urdf`、`<package>/meshes/*.stl`。82 ファイル、約 190 MB）。COARIA のほかの部分と同じ Apache License 2.0 で配布します（リポジトリの直下の `LICENSE` と `NOTICE` を参照）。

| パッケージ | 機械 | COARIA での名前 |
|---|---|---|
| `wheel_loader_description` | ホイールローダー（約 20 t） | `cad_wl` |
| `backhoe_description` | バックホウ / ミニショベル（約 3.9 t） | `cad_backhoe` |
| `backhoe20_description` | バックホウ / 油圧ショベル（20t クラス、モデルでは 19.5 t） | `cad_backhoe20` |
| `bulldozer_description` | ブルドーザー（URDF のロボット名とパッケージは `robot`） | `cad_dozer` |
| `dump_truck_description` | 3 軸のダンプトラック（10t クラス） | `cad_truck` |
| `belt_conveyor_description` | 投入ホッパー付きのベルトコンベヤ（静止） | `cad_conveyor` |

パッケージは、パスの修正 1 つと下の backhoe20 の変更のほかは、そのまま使っています。ホイールローダーの URDF はメッシュを `package://wheel_loader_description/urdf/` で参照していました。メッシュを `meshes/` に移し、URI もそれに合わせて変えました。`backhoe20_description` も、ほかのモデルと同じくこのプロジェクトのために作り、CAD から MJCF（MuJoCo XML）として書き出したものです。出どころを残すため `mjcf/excavator.xml` に置いています（`meshdir`、メッシュのファイル名（今は `backhoe20-*.stl`）、下の上部旋回体の慣性を変えています）。`urdf/backhoe20.urdf` は、これから `scripts/mjcf_to_urdf.py` で生成します（`--check` で commit したファイルと比べます）。シリンダーのメッシュのうち 6 つは、書き出しのあとで、ロッドとバレルのすき間をなくすように `scripts/fix_backhoe20_cylinders.py` で編集しました（4 本のロッドを内側の端で長くし、ブームの 2 本のバレルを口の側で 0.06 m 長くしました。見た目だけ）。このスクリプトは、元の書き出しではないメッシュ（SHA-256 で判定）を受け付けません。`--check` で、commit したメッシュが編集後のものであることを確かめます。MJCF の `upper_structure` の慣性も置き換えました。書き出しはメッシュ全体を 1 つの一様な密度で計算していました。`scripts/fix_backhoe20_mass.py` は、同じ 8,200 kg をカウンターウェイト、エンジンルーム、デッキ、キャブ、タンクの箱に分け（部品の質量は仮に決めた値）、その結果の重心と慣性を書きます（`--check` で確かめます）。URDF は MJCF から生成し直します。`coaria.robots.cad_models` は、シミュレーター用の写し（座標を正規化し、メッシュを間引いたもの）を `outputs/cache/cad_models/` に書きます（docs/algorithms.ja.md §10）。

## 手元の機械モデル（配布しないモデル） — commit しません

管理するコードは、これらの名前を知りません。名前（`local_` で始めます）、フォルダとファイルの名前、COARIA がこれらに使う数値は、git の管理外の手元のマニフェスト `configs/local/local_models.toml`（または `$COARIA_LOCAL_MODELS` で指定したファイル。モジュールは `coaria.local_models`。プレースホルダの例は `configs/local_models.example.toml`。詳しくは `docs/machine_io.ja.md` §11）に書きます。項目が使われるのは、マニフェストに書かれていて、値が正しく、そのフォルダがあるときだけです。項目はどれも配布しないモデルとして扱います。マニフェストがなければ、関係するテストはスキップします。

- 置き場所は `assets/<名前>`（既定 `assets/local`）です。Docker では、環境変数 `COARIA_LOCAL_ASSETS` でこのフォルダを指します。
- ROS 2 のブリッジと機械の入出力の層は、`COARIA_ALLOW_PRIVATE_MODELS=1` が設定されていなければ、これらを受け付けません（`coaria.private_models`）。
- これらや、これらで作った画像やデータを commit しないでください。
- 自分の機械を持ち込む一般の方法は、リポジトリの外に置く機械パッケージです（[docs/extending/tutorial_own_machine.ja.md](../docs/extending/tutorial_own_machine.ja.md)）。

ほかの CAD、テクスチャ、校正、現場のデータは、ここ（無視されます）か外部のディレクトリに置いてください。commit するのは、Apache-2.0 で再配布する権利を持つものだけにしてください。
