# TerrainCore

[English](README.md) | 日本語

T0 は `heightfield.py`（NumPy だけ）に実装しています: 高さ場の台帳、バケットの外形による切削、姿勢に応じた容量、前への押し出し、こぼれ / 放土、安息角による緩和、暫定の反力。docs/algorithms.ja.md §1 を参照してください。材料 `soil`、`crushed_stone`、`coarse_rock` のパラメータは説明用の値で、校正していません。

`vessel.py`: ダンプトラックの荷台の中の積荷（荷台の座標の小さな高さ場）。

`protocol.py`: `TerrainModel`（バックエンドが使うメンバー。地形を置き換えるときは、これらを用意します）、`ledger_errors`（テスト用の不変条件の確認）、`validate_material` / `register_material`。

T1: Genesis のバックエンドの剛体粒プール（`backends/parts/grain_pool.py` の `GrainPool`。台帳では `dynamic_volume`）は、`Material.grain`（`GrainSpec`: 大きさ、間隙率、摩擦、形、粘着）を持つすべての材料で、既定の動く層です。`grain_pool=0` で T0 だけにできます。site のシーンの建機（`genesis_site.SITE_POOL_MACHINES`）と複数台（`genesis_fleet`。2 つの道具で 1 つのプールを共有）も同じプールを使います。`grain_cohesion.py`: 粒どうしの粘着と粘性の減衰（NumPy だけ。Genesis の剛体にはありません）。`display_stone_diameter` は表示用の石（coarse_rock）だけに使います。局所の MPM / PBD のパッチは実験的な opt-in（`backends/genesis_granular.py`）で、TerrainCore の一部ではありません。

材料や地形のアルゴリズムの足し方: docs/extending/materials.ja.md、docs/extending/terrain_algorithms.ja.md。
