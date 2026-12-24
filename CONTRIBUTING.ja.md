# COARIA への参加の仕方

[English](CONTRIBUTING.md) | 日本語

COARIA に関心を持っていただき、ありがとうございます。

- COARIA は Apache License 2.0 で公開しています（[LICENSE](LICENSE)、[NOTICE](NOTICE)）。
- 貢献は fork と pull request で受け付けます。貢献も同じ Apache-2.0 で受け取ります（Apache-2.0 第5条、inbound = outbound）。CLA はありません。
- commit には sign-off を付けてください（`git commit -s`、[DCO 1.1](https://developercertificate.org/)）。
- 開発には AI の支援（Claude Code）を使っています。commit には `Co-Authored-By` の行が付いています。

## 目次

<!-- toc:start -->
- [開発の環境](#開発の環境)
- [テストと lint](#テストと-lint)
- [ブランチと commit](#ブランチと-commit)
- [設計の判断](#設計の判断)
- [守ること（設計の原則）](#守ること設計の原則)
- [ライセンスの表記](#ライセンスの表記)
- [文書の書き方](#文書の書き方)
  - [文書のサイト](#文書のサイト)
- [セキュリティと行動規範](#セキュリティと行動規範)
<!-- toc:end -->

## 開発の環境

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
source .venv/bin/activate   # 以下のコマンドは venv を有効にしたシェルで実行します
export PYTHONPATH=src
```

- Core だけを触るなら `python -m pip install -e '.[dev]'` で足ります（Python 3.11 以上）。
- GPU も Genesis も使わないテストの環境は `python -m pip install -e '.[dev,test]'` です。
- `sim` と `test` の extra は Python 3.12 以上が要ります（numpy 2.5.5 と genesis-world 1.5.0 の要件）。
- 詳しくは [docs/manual.ja.md](docs/manual.ja.md) §2 にあります。Docker は §2.5、ROS 2 は [docs/ros2.ja.md](docs/ros2.ja.md) にあります。
- 全体の設計は [docs/architecture.ja.md](docs/architecture.ja.md)、計算の中身は [docs/algorithms.ja.md](docs/algorithms.ja.md)、機械・材料・上位の制御などを足すときは [docs/extending/README.ja.md](docs/extending/README.ja.md) を見てください。

## テストと lint

```bash
python -m pytest -q
ruff check src tests scripts
```

- push の前に、テストと `ruff` を流してください。
- テストが何を確かめているか、要る環境、Docker の中の ROS 2 のテストは [docs/testing.ja.md](docs/testing.ja.md) にあります。
- 全体のテストは `[sim]` の環境（GPU と Genesis）で流します。
- numpy・trimesh・PyYAML・Genesis・ROS 2 がない環境では、それを使うテストが自動でスキップされます。`[dev]` だけの環境でも、すべてのテストのモジュールを収集できます。
- CI（[.github/workflows/ci.yml](.github/workflows/ci.yml)）は、main への push（プルリクエストのマージを含む）と、main に向けたプルリクエストのときだけ動きます。GPU・Genesis・ROS 2 は使いません。`lint`（ruff）、`core`（`[dev]` だけ。標準ライブラリだけで動く Core のテスト）、`test`（`[dev,test]`）の3つです。Genesis・GPU の描画・ROS 2 のブリッジのテストは CI では流れません。手元か Docker のイメージで流してください。
- ROS 2 の環境を `source` したシェルでは、ROS の `PYTHONPATH` の pytest プラグインが読まれて、収集で止まることがあります。`env -u PYTHONPATH PYTHONPATH=src python -m pytest -q` で避けられます。
- 手元にない機械モデル（URDF などの description パッケージ。`assets/` の管理外のもの）に関係するテストは、自動でスキップされます。
- 行の長さは 100 文字です（`pyproject.toml` の `[tool.ruff]`）。
- 性能は計測してから書きます。計測していない値や、流していないテストを、結果として書きません。

## ブランチと commit

- fork して、`main` から `feature/<内容>` のブランチを作り、`main` へ pull request を出します（例: `feature/machine-command-contract`）。
- commit のメッセージは英語で、1行目に何をしたかを短く書きます（例: `Wheel suspension`）。
- 1つの commit には、1つのまとまった変更を入れます。テストと文書の更新も一緒に入れます。
- commit には sign-off（`Signed-off-by:`）を付けます。
- pull request には、したこと、実行したコマンドと結果、確認していないことを書きます（[PULL_REQUEST_TEMPLATE](.github/PULL_REQUEST_TEMPLATE.md)）。

## 設計の判断

- 設計の判断は、いまの状態として `docs/` の文書に書いてあります。変えたいときは、先に issue で提案してください。
- 契約を変えるときは [docs/interface_contract.ja.md](docs/interface_contract.ja.md) も更新し、版を上げます。

## 守ること（設計の原則）

1. **Core を独立に保つ。** `src/coaria/core`、`machines`、`terrain`、`policies` では、Genesis・ROS 2・torch・LeRobot を import しません。Backend と Policy は独立に交換できるようにします。SimulationBackend の `step` / `reset` を実機に求めません。`coaria.core.machine` と駆動モデルは、テスト（`tests/test_machine_contract.py`）で確かめています。ほかのモジュールは、レビューで確かめます。
2. **同じ契約を使う。** 直接の Tensor の経路、ROS 2、LeRobot で、同じ Action / Observation の契約を使います。指令の意味・正負・正規化・周期・センサー・時刻は、連携先（実機側）と合意するまで暫定です。変えるときは [docs/interface_contract.ja.md](docs/interface_contract.ja.md) を更新し、版を上げます。
3. **ROS 2 は外部の Adapter。** 物理のループで publish・spin・画像の変換を待ちません。学習は ROS なしの直接の経路を優先します。GPU から CPU への同期・コピーは計測し、ゼロコピーと決めつけません。
4. **時刻と順序を持たせる。** 指令と観測には、時刻領域・epoch・sequence・有効期限を持たせます。Realtime モードは最新を優先する有界のキュー、lockstep と学習の記録は明示的に待って欠けを防ぎます。バッファの寿命・所有権・CUDA event を明示します。
5. **Terrain は T0 から。** 高さ場・体積台帳（かさ体積）・簡易反力（T0）を先に使います。局所の粒子（T1）や局所の MPM（T2）は、必要性と速度で決めます。山全体の MPM を既定にせず、毎フレームの scene の作り直しをしません。
6. **上位の制御の入力に Ground Truth を入れない。** 実機で得られない量（正確な土量、真の地形、真の姿勢など）は、上位の制御用の観測に入れません。評価用には分けて持ちます。センサーの時刻は取得した時刻です。
7. **SIM の ROS domain を使う。** ブリッジと各ノードは、シミュレーションの ROS domain（既定の `ROS_DOMAIN_ID` は 42、発見の範囲は `LOCALHOST`）でだけ起動します。
8. **計測してから書く。** 確かめていない API、計測していない性能、流していないテストを、事実として書きません。
9. **アセットの権利を確かめる。** Apache-2.0 で再配布できない CAD、メッシュ、テクスチャ、画像、現場データ、rosbag を commit しません。`assets/` の管理外の機械モデル（[assets/README.ja.md](assets/README.ja.md)）は、commit も公開もしません。それらを写した画像・動画も同じように扱います。
10. **秘密を入れない。** `.env`、鍵、個人の絶対パス、個人の連絡先を commit しません。

## ライセンスの表記

- 新しいファイルも Apache-2.0 です。リポジトリ全体を [REUSE.toml](REUSE.toml) で覆っているので、既存のファイルにヘッダーを足す必要はありません。
- 新しいソースファイルには、次の SPDX ヘッダーを付けてかまいません（C++ は `//`）。著作権者には、あなた自身の名前を書きます。

  ```
  # SPDX-FileCopyrightText: 2026 <あなたの名前>
  # SPDX-License-Identifier: Apache-2.0
  ```

- 第三者のコードや資産を入れるときは、出所とライセンスを確かめ、pull request に書きます。

## 文書の書き方

- 利用者向けの文書は、英語（`foo.md`）と日本語（`foo.ja.md`）の両方があります。変えるときは、同じ pull request で両方を変えます。
- `tests/test_docs_pairing.py` で、両方があること、見出しがそろっていること、管理下の `.md` の相対リンクの先が管理下にあることを確かめます。
- どの文書にも目次（`## 目次`）を入れます。`<!-- toc:start -->` と `<!-- toc:end -->` の間は自動で作ります。見出しを足したり変えたりしたら `scripts/update_doc_toc.py` を実行します。目次が古いと `tests/test_docs_toc.py` が失敗します。手では直しません。
- 短く平易な文で書きます。既存の [docs/manual.ja.md](docs/manual.ja.md) に合わせます。
- コードのコメントと docstring は英語で書きます。
- 文書の一覧は [docs/README.ja.md](docs/README.ja.md) にあります。新しい文書を足したら、一覧も更新します。
- 文書には、いまの状態だけを書きます。メンテナーの作業の記録は、リポジトリの外の手元に置いています。

### 文書のサイト

文書は、Sphinx で作るサイト（GitHub Pages）としても公開します。言語ごとに別のサイト（`/en/`、`/ja/`）です。

```bash
pip install -e '.[docs]'
python scripts/build_docs_site.py                    # 両方の言語を build/docs_site/html へ
python -m http.server -d build/docs_site/html        # http://localhost:8000/ を開く
python scripts/build_docs_site.py --serve --lang ja  # 直しながら見る（1 言語）
```

- `.md` は書き換えません。スクリプトが `build/docs_site/stage/` に写し、そこでリンクを直します（もう一方の言語へのリンクはその言語のサイトへ、ソースなどサイトにないファイルへのリンクは GitHub へ）。ページの中の目次は、左の目次と重なるので外します。
- 左の目次は [docs/README.ja.md](docs/README.ja.md) の表の見出しと順に従います。表にない文書は最後の「プロジェクト」に入ります。
- Sphinx は `-W` で動かします。警告が 1 つでも出ると失敗です（壊れたリンクや見出しへのリンク、`##` の次が `####` のような見出しの飛びなど）。
- mermaid のラベルに半角の `( )` を書くときは、`A["ラベル (x)"]` のように引用符で囲みます。囲まないと、サイトでも GitHub でも図がエラーの表示になります。
- [.github/workflows/docs.yml](.github/workflows/docs.yml) が、main 向けの pull request でビルドし、main への push でビルドして公開します。リポジトリの設定 Settings → Pages → Source を「GitHub Actions」にします。

## セキュリティと行動規範

- 脆弱性は公開の issue ではなく、[SECURITY.ja.md](SECURITY.ja.md) の方法で報告してください。
- 行動規範は [CODE_OF_CONDUCT.ja.md](CODE_OF_CONDUCT.ja.md)（Contributor Covenant 2.1）です。
