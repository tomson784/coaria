# 参考文献

[English](references.md) | 日本語

この文書は、COARIA のアルゴリズムが参考にした文献・ソフトウェアの一覧です。本文（[algorithms.ja.md](algorithms.ja.md) など）では `[n]` の番号で引きます。

## 目次

<!-- toc:start -->
- [1. 一覧](#1-一覧)
  - [AGX Terrain（Algoryx）](#agx-terrainalgoryx)
  - [OPERA（国立研究開発法人 土木研究所）](#opera国立研究開発法人-土木研究所)
  - [標準の方法](#標準の方法)
  - [比較のための文献](#比較のための文献)
  - [機械の入出力の例の信号の形式](#機械の入出力の例の信号の形式)
- [2. COARIA のどこで使っているか](#2-coaria-のどこで使っているか)
<!-- toc:end -->

## 1. 一覧

### AGX Terrain（Algoryx）

**[1]** M. Servin, T. Berglund, S. Nystedt, "A multiscale model of terrain dynamics for real-time earthmoving simulation", *Advanced Modeling and Simulation in Engineering Sciences*, 8, Article 11, 2021. doi:[10.1186/s40323-021-00196-3](https://doi.org/10.1186/s40323-021-00196-3)（CC BY 4.0）。プレプリント: arXiv:[2011.00459](https://arxiv.org/abs/2011.00459)（v2、2021-05-15）。

- 参考にしたもの: 高さ場を土の台帳にし、刃先の前の能動域の土だけを粒子にして、止まったら地形に戻す構成。刃先・上縁・切削方向による道具の定義。安息角を超えた斜面の崩し（avalanching）。

**[2]** Algoryx Simulation AB, *AGX Dynamics User Manual*, "AGX Terrain"（agxTerrain）の章, AGX Dynamics 2.50.0.0. https://www.algoryx.se/documentation/complete/agx/html/doc/UserManual/source/agxTerrain.html

- 参考にしたもの: [1] と同じ構成の実装の説明。固体のセルを dynamic mass（土粒子）に変え、定常に近づいた土を地形へ戻す（merge）。道具は shovel（刃先・上縁・切削方向）。

### OPERA（国立研究開発法人 土木研究所）

OPERA は Open Platform for Earthwork with Robotics and Autonomy の略です [3]。OperaSim には AGX Dynamics 版（OperaSim-AGX）と PhysX 版（OperaSim-PhysX）があります。

**[3]** G. Yamauchi, D. Endo, H. Suzuki, T. Hashimoto, "Proposal of an Open Platform for Autonomous Construction Machinery Development", *Proceedings of the 40th International Symposium on Automation and Robotics in Construction (ISARC 2023)*, Chennai, pp. 186–191, 2023. doi:[10.22260/ISARC2023/0027](https://doi.org/10.22260/ISARC2023/0027)

- 参考にしたもの: OPERA の全体の構成と、PhysX 版の簡略化した土のモデルの考え方。

**[4]** D. Endo, Y. Matsusaka, G. Yamauchi, T. Hashimoto, "Research on an Open Source Physical Simulator for the Autonomous Construction Machinery Development", *Proceedings of the 41st ISARC (ISARC 2024)*, pp. 1303–1306, 2024. https://www.iaarc.org/publications/fulltext/168_ISARC_2024_Paper_312.pdf

- 参考にしたもの: PhysX 版の土。地形から体積を取って粒子にし、戻すときに体積を返す。

**[5]** 遠藤大輔, 松坂要佐, 山内元貴, 橋本毅, 「自動建設ロボット開発のためのオープンソース型物理シミュレータの研究」, 日本建設機械施工協会（JCMA）のシンポジウム 2023, 論文 39, pp. 1–6. https://jcmanet.or.jp/bunken/symposium/2023/ronbun39.pdf

- 参考にしたもの: [4] の詳しい版。バケットと地形が重なった体積を高さ場から除いて同じ体積の粒子を作り、地形の上で止まった粒子を高さ場へ戻す流れ。

**[6]** 土木研究所（PWRI）, OperaSim-PhysX, GitHub リポジトリ, main, Apache-2.0（Copyright 2022 Public Works Research Institute, Japan）. https://github.com/pwri-opera/OperaSim-PhysX 。マニュアルの原稿: https://github.com/pwri-opera/OperaSim-PhysX-doc

- 参考にしたもの: 高さ場と剛体の粒を行き来させる実装。バケットが地形に触れると剛体の粒を作り、止まった粒を高さ場へ戻す。斜面の崩しは熱侵食（8 近傍）。

**[7]** 土木研究所（PWRI）, OperaSim-AGX, GitHub リポジトリ, main, Apache-2.0（Copyright 2022 Public Works Research Institute, Japan）. https://github.com/pwri-opera/OperaSim-AGX 。マニュアルの原稿: https://github.com/pwri-opera/OperaSim-AGX-doc

- 内容: AGX Terrain [1][2] を使う OperaSim。バケットを shovel（上縁・刃先・切削方向）として設定する。

### 標準の方法

**[8]** F. K. Musgrave, C. E. Kolb, R. S. Mace, "The synthesis and rendering of eroded fractal terrains", *Computer Graphics (SIGGRAPH '89)*, 23(3), pp. 41–50, 1989. doi:[10.1145/74334.74337](https://doi.org/10.1145/74334.74337)

- 用いたもの: 熱侵食（thermal erosion）。安息角（talus angle）を超えた高さの差の一部を低い方へ移す。

**[9]** W. J. M. Rankine, "On the Stability of Loose Earth", *Philosophical Transactions of the Royal Society of London*, 147, pp. 9–27, 1857. doi:[10.1098/rstl.1857.0003](https://doi.org/10.1098/rstl.1857.0003)

- 用いたもの: 受働土圧の係数 $K_p = (1+\sin\varphi)/(1-\sin\varphi)$。

**[10]** A. M. Andrew, "Another efficient algorithm for convex hulls in two dimensions", *Information Processing Letters*, 9(5), pp. 216–219, 1979. doi:[10.1016/0020-0190(79)90072-3](https://doi.org/10.1016/0020-0190(79)90072-3)

- 用いたもの: 道具の断面の凸包。

**[11]** G. Klár, T. Gast, A. Pradhana, C. Fu, C. Schroeder, C. Jiang, J. Teran, "Drucker-Prager Elastoplasticity for Sand Animation", *ACM Transactions on Graphics*, 35(4), 2016. doi:[10.1145/2897824.2925906](https://doi.org/10.1145/2897824.2925906)

- Genesis 1.5.0 の `MPM.Sand` の方法。COARIA はこれを呼ぶだけです。

**[12]** Y. Hu, Y. Fang, Z. Ge, Z. Qu, Y. Zhu, A. Pradhana, C. Jiang, "A moving least squares material point method with displacement discontinuity and two-way rigid body coupling"（MLS-MPM）, *ACM Transactions on Graphics*, 37(4), 2018. doi:[10.1145/3197517.3201293](https://doi.org/10.1145/3197517.3201293)

- [11] と同じく、Genesis の MPM のソルバーの方法。

### 比較のための文献

**[13]** A. R. Reece, "Paper 2: The Fundamental Equation of Earth-Moving Mechanics", *Proceedings of the Institution of Mechanical Engineers, Conference Proceedings*, 179(6), pp. 16–22, 1964. doi:[10.1243/PIME_CONF_1964_179_134_02](https://doi.org/10.1243/PIME_CONF_1964_179_134_02)

- 切削抵抗の基本式 FEE（Fundamental Earthmoving Equation）。[1] がくさびの形に用いる。COARIA の掘削抵抗 `wedge` は、これを簡略化して用いています。`simple` は暫定の式で、FEE は用いていません（[algorithms.md §1.9](algorithms.ja.md#19-簡易の反力)）。

**[16]** S. B. Savage, K. Hutter, "The motion of a finite mass of granular material down a rough incline", *Journal of Fluid Mechanics*, 199, pp. 177–215, 1989. doi:[10.1017/S0022112089000340](https://doi.org/10.1017/S0022112089000340)

- 使っている場所: 傾けた荷台の積荷の流れ（algorithms.ja.md §1.11）。

**[17]** Caterpillar, "Earthwork Volumes: Reference Tables", web page. <https://www.cat.com/en_US/articles/ci-articles/earthwork-volumes-reference-tables.html>

- 使っている場所: 材料 `soil` の固い土のほぐし率 1.25（algorithms.ja.md §1.12）。表の土の値は、掘る前が 1900〜2020 kg/m³、ゆるい状態が 1510〜1600 kg/m³ です。

**[18]** Table of the coefficient of traction for tires and tracks, in: ENCE 420, lecture notes, chapter 6, PDF. <http://assakkaf.com/Courses/ENCE420/Lectures/Chapter6.pdf>

- 使っている場所: `--ground-grip soil` での車輪と履帯の摩擦（manual.ja.md 6.8節）。COARIA の値は、この講義資料から取りました。表の元の出典は確かめていません。

### 機械の入出力の例の信号の形式

**[14]** Danfoss, "PVE Series 4 for PVG 32/100/120 and PVHC, Technical Information", BC152886484010en-000910, April 2020.

- 用いたもの: 節 "PVE Control" の電気油圧の弁のアクチュエータの指令。電圧比 U<sub>S</sub>/U<sub>DC</sub>（中立 0.5、P→A 0.5〜0.25、P→B 0.5〜0.75）か PWM のデューティ比（中立 50 %、A 25 %、B 75 %。PVEA/H/S/U では PWM の周波数 1 kHz より上を推奨）。`wl_ecu_example` の弁のチャネルはデューティ比を使う（[machine_io.md §4.1](machine_io.ja.md#41-ecu-の例wl_ecu_exampleyaml弁の-pwm-デューティ--と-j1939-のアクセル-)）。

**[15]** FMS-Standard, "FMS-Standard description", version 02.00, 2010-11-11.

- 用いたもの: SAE J1939 SPN 91 "Accelerator Pedal Position 1"（EEC2、PGN 61443 = 0xF003）、0〜100 %、0.4 %/bit、オフセット 0、2 バイト目。`wl_ecu_example` の `accel_pedal_pct` とその CAN フレームの例で使う。

## 2. COARIA のどこで使っているか

詳しくは [algorithms.md §12](algorithms.ja.md#12-出典) にあります。

| COARIA の部分 | 文献 | 関係 |
|---|---|---|
| 高さ場を土の台帳にし、道具が動かす所の土だけを動的な土にする構成（T0 → T1 → T2） | [1][2]、[6]（[3][5]） | 参考にした。高さ場は 2 次元だけで、ボクセル・締固めはない |
| 道具を刃先・上縁で定義する | [1][2] | 参考にした。断面の形は凸包（[10]） |
| 切削（道具の外形と重なった柱を取る） | [1][2] | 簡略化した（破壊くさびがない） |
| 剛体粒プール（刃先の近くで粒を作り、着地・静止したら高さ場へ戻す） | [1][2]、[6]（[4][5]） | 参考にした。粒は代表の粒で、数・しきい値は COARIA の値 |
| 粒子モード（`region`・`cut`、MPM） | [1][2]。ソルバー: [11][12]（Genesis） | 簡略化した。能動域は破壊くさびではなく、固定の箱か切った体積 |
| 安息角の緩和（4 近傍） | [8]。同じ種類: [1] の avalanching、[6] の熱侵食 | [8] の熱侵食の方法に倣う |
| 受働土圧 | [9] | 式をそのまま用いる。バケットへの当て方は COARIA の近似 |
| 傾けた荷台の積荷の流れ | [16] | 簡略化。前後方向の流れだけで、幅方向の速さの違いはない。摩擦角は未校正 |
| 固い土（`--pile-soil firm`）: `soil` のほぐし率 | [17] | 代表的な値。セルごとに高さを 2 つ持つこと、角度、粘着力は COARIA が決めたもので、校正していない |
| 土による車輪と履帯の摩擦（`--ground-grip soil`） | [18] | 代表的な値。固い地面は表の「dry clay loam」、`crushed_stone` のゆるい土は「wet sand and gravel」の行。`soil` のゆるい土は、「wet clay loam」と「loose dry sand」の間で仮定した。校正していない |
| 切削抵抗・充填の抵抗（`--resistance simple`） | — | COARIA の暫定の式。FEE（[13]）でも [1][2] の集約剛体でもない |
| 道具の前の土のくさび（`--resistance wedge`） | [13] | 簡略化。土の値は未校正。運動学的な型では、力は記録するだけ。動力学的な型では `cad_wl`、`cad_backhoe`、`cad_backhoe20`、`cad_dozer` で使え、力を機械に加える |
| 容量・道具のモード・押し出し・こぼれ・車輪の支持・粒どうしの粘着 | — | COARIA の独自の近似（値は暫定） |
| 機械の入出力の例のプロファイル `wl_ecu_example` の生指令の信号の形式 | [14][15] | 弁のデューティ比とアクセルのペダル位置は [14] と [15] に従う。例は特定の機械に対応しない。ほかの値は例として作った値 |
