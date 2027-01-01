# COARIA のための描画の基礎

[English](rendering_basics.md) | 日本語

このページは、COARIA のカメラ画像の背景にある言葉と考え方を説明します。レンダラー、ラスタライザ、レイトレーサ、パストレーシング、OptiX、Vulkan、Nyx、後処理などです。コンピュータグラフィックスに触れたことのない、ロボットや建設の技術者を読み手に想定しています。説明するのは COARIA の今の状態だけです。動かし方は [manual.ja.md](manual.ja.md) の 5 章、コードの作りは [architecture.ja.md の 8 章](architecture.ja.md#8-描画ソフト) と [algorithms.ja.md の 8 章](algorithms.ja.md#8-描画の処理) にあります。

[1] のような角括弧の番号は、10 章の一覧を指します。性能の数値はここには書きません。数値は [rtf_matrix.ja.md](rtf_matrix.ja.md) だけにあります。

## 目次

<!-- toc:start -->
- [1. COARIA にとってなぜ大事か](#1-coaria-にとってなぜ大事か)
- [2. 言葉と層](#2-言葉と層)
- [3. ラスタライズ](#3-ラスタライズ)
- [4. レイトレーシングとパストレーシング](#4-レイトレーシングとパストレーシング)
  - [4.1 レンダリング方程式](#41-レンダリング方程式)
  - [4.2 パストレーシング、画素あたりのサンプル数とノイズ](#42-パストレーシング画素あたりのサンプル数とノイズ)
  - [4.3 ノイズ除去](#43-ノイズ除去)
- [5. カメラ風の後処理](#5-カメラ風の後処理)
  - [5.1 各段階が何をまねるか](#51-各段階が何をまねるか)
  - [5.2 これが写実ではない理由](#52-これが写実ではない理由)
  - [5.3 レンズ歪みと ROS の CameraInfo](#53-レンズ歪みと-ros-の-camerainfo)
- [6. COARIA にあるもの](#6-coaria-にあるもの)
  - [6.1 レンダラーと品質](#61-レンダラーと品質)
  - [6.2 描画の方式: いつ画像を読むか](#62-描画の方式-いつ画像を読むか)
  - [6.3 レイトレーサに要るもの（CUDA、OptiX、WSL2）](#63-レイトレーサに要るものcudaoptixwsl2)
  - [6.4 Nyx と Madrona](#64-nyx-と-madrona)
  - [6.5 画面なしの描画（EGL）](#65-画面なしの描画egl)
- [7. 深度画像と LiDAR](#7-深度画像と-lidar)
- [8. 設定の選び方](#8-設定の選び方)
- [9. 用語集](#9-用語集)
- [10. 参考文献](#10-参考文献)
<!-- toc:end -->

## 1. COARIA にとってなぜ大事か

- カメラ画像は上位の制御（たとえば学習した制御器）の入力になりえます。画像の見え方が変わると、上位の制御が学ぶことも変わりえます。
- 実物に近い見た目には時間がかかります。20 Hz では、1 回の制御の周期（物理、地形、描画をすべて合わせて）の持ち時間が 50 ms です（[realtime_performance.ja.md](realtime_performance.ja.md) の 2 章）。描画に使えるのはその一部で、描画が遅いと RTF（実時間比）が下がります。
- 描画の設定で変わるのは、画素と描画時間だけです。物理、地形の台帳、センサーの時刻、`Observation` の契約は変わりません（`src/coaria/rendering/quality.py`）。
- 画像の時刻は取得時刻です。描いた状態のシミュレーション時刻であり、送信した時刻ではありません。ROS も同じ決まりです。"Header timestamp should be acquisition time of image"（画像のヘッダーの時刻は取得時刻とする）[35]。

## 2. 言葉と層

描画（レンダリング、rendering）とは、3D の場面の記述から画像を作ることです。標準的な教科書の PBRT は次のように定義しています [1]。

> Rendering is the process of producing an image from the description of a 3D scene.
>
> （描画とは、3D の場面の記述から画像を作る処理である。）

COARIA が使うシミュレータの Genesis は、カメラ画像を作る部分をレンダラー（renderer）と呼びます [23]。

> A renderer is the backend that the scene's cameras use to turn a scene into images.
>
> （レンダラーとは、場面のカメラが場面を画像に変えるために使う裏側の仕組みである。）

取り違えやすい言葉がいくつかあります。層に分けて見ると分かりやすくなります。

| 層 | 答える問い | COARIA では |
|---|---|---|
| 描画方式（レンダラー） | 絵をどう計算するか | ラスタライザ（Genesis の既定、OpenGL）。レイトレーサ（Genesis の `RayTracer` = LuisaRender）。Nyx（実験的）。使っていないもの: BatchRenderer（Madrona） |
| レンダラーの下の GPU の仕組み | どのプログラミングの仕組みで GPU に仕事をさせるか | EGL 経由の OpenGL（ラスタライザ。WSL2 では Mesa の d3d12 を通る、6.5 節）。CUDA と OptiX（LuisaRender）。Vulkan（Nyx、実験的） |
| 品質の設定 | 細かさ、光、カメラらしさをどこまで入れるか | レンダラー（`--renderer rasterizer`、`raytracer`、`nyx`）と見た目（`--quality fast`、`balanced`、`camera`）の 2 つの選択と、項目ごとの上書き（`--quality-set`） |
| 後処理 | 描いた後の画像に何をするか | カメラ画像の後処理（`CameraModel`）: 露出、ノイズ、レンズ歪み、JPEG など |

```text
scene (machines, terrain, rocks, background, camera pose)
   |
   v
renderer ----------------------------------------------+
   | rasterizer (OpenGL via EGL)          <- --renderer rasterizer: fast, balanced, camera
   | ray tracer (LuisaRender, CUDA+OptiX) <- --renderer raytracer: camera
   | Nyx (path tracer, Vulkan; experimental) <- --renderer nyx: balanced, camera
   v
raw RGB image
   |
   v
camera image post-processing (CameraModel)   <- none in fast
   |
   v
camera image in the Observation / ROS image topic
```

- 利用者が OpenGL、CUDA、OptiX を直接選ぶことはありません。`--renderer` で選んだレンダラーで決まります。
- OpenGL は広く使われているグラフィックスの仕組み（API）です [20]。EGL を使うと、OpenGL はウィンドウなしで描けます（"For pixel buffers, no underlying native resource is required."、画素バッファには元になるウィンドウなどが要らない [19]）。COARIA は画面のない計算機でもこの方法で描画します。
- CUDA は NVIDIA の汎用の GPU 計算の基盤で、グラフィックスの仕組みではありません [16]。
- OptiX は NVIDIA の GPU 向けのレイトレーシングのエンジンです [13][14]。光線が物体のどこに当たるかを求めます。ノイズ除去の機能も付いています（4.3 節）。
- Vulkan は "a cross-platform, open-standard 3D graphics and parallelized compute API"（OS をまたいで使える、公開標準の 3D グラフィックスと並列計算の API）です [17]。レイトレーシングの拡張があります [18]。

## 3. ラスタライズ

ラスタライザ（rasterizer）は物体から出発します。3D の三角形を 1 つずつ画像に投影し、覆った画素を塗ります。NVIDIA は "Computers convert the triangles of the 3D models into pixels, or dots, on a 2D screen."（計算機は 3D モデルの三角形を 2D の画面の画素、つまり点に変える）と説明しています [12]。入門の解説は、レイトレーシングとの違いを次のように述べています [11]。

> This algorithm is object-centric because it starts with the geometry and works its way back to the image.
>
> （この方法は形状から出発して画像へ戻っていくので、物体が中心である。）

実際には次のことを意味します。

- 速く、GPU はこのために作られています。リアルタイム描画（real-time rendering）とは、"fast enough that the viewer can interact with a virtual environment"（見る人が仮想の環境とやりとりできるほど速く）画像を作ることです。これは出版社による書籍『Real-Time Rendering』の紹介文の言葉です [10]。Genesis はラスタライザを "The default renderer: fast, GPU-accelerated rasterization for real-time viewing, control loops, and reinforcement-learning rollouts."（既定のレンダラー。リアルタイムの表示、制御ループ、強化学習の試行のための、GPU で速いラスタライズ）と書いています [24]。
- 画素の色は、表面と、そこに直接届く光から計算します。面と面の間で跳ね返る光（間接光、indirect light）は計算しません。代わりに一定の「環境光」（ambient light）を足します（COARIA では既定で灰色 0.35、`balanced` と `camera` では青みがかった色）。
- 影はラスタライザの別の機能です。COARIA では `shadow`（`--no-shadow`）で入れたり切ったりします。
- 柔らかい影、地面から照り返す光、遠くの空の色など、実際のカメラに写るものは欠けるか、まねになります。COARIA はその一部をまねています。地形の細かい色（`rendering/shading.py`、表示だけ）、深度から作る空ともや（ラスタライザの `camera`）、5 章の後処理です。

COARIA のラスタライザは、Genesis 1.5.0 に入っている pyrender（`genesis/ext/pyrender`）で、OpenGL で描きます。COARIA は `gs.Scene` に `renderer=` を渡さないので、Genesis の既定が使われます。Genesis の対話型のビューアーは常にラスタライザを使います [23]。

## 4. レイトレーシングとパストレーシング

レイトレーサ（ray tracer）は画像から出発します。画素ごとにカメラから場面へ光線（レイ、ray）を出し、その行方を追います。PBRT はこれを "based on following the path of a ray of light through a scene"（場面の中を進む光線の経路を追うことにもとづく）と説明しています [2]。Whitted の古典的な方法は "a tree of “rays” extending from the viewer to the first surface encountered"（見る人から最初に当たる面まで伸びる「光線」の木）を作り、反射と屈折を追います（SIGGRAPH '79 の要旨より [8]）。

### 4.1 レンダリング方程式

ある点からカメラの方へどれだけの光が出るかは、1 つの式で表されます。レンダリング方程式（rendering equation）です [7]。ここでは PBRT の書き方で示します。PBRT は光輸送方程式（light transport equation）とも呼びます [2]。

$$
L_o(p,\omega_o) = L_e(p,\omega_o) + \int_{\Omega} f(p,\omega_o,\omega_i)\, L_i(p,\omega_i)\, |\cos\theta_i|\, d\omega_i
$$

言葉で言うと次のとおりです。点 $p$ からカメラの方へ出る光（$L_o$）は、その点が自分で出す光（$L_e$、たとえば太陽や光る空）に、あらゆる方向から届く光（$L_i$）を足したものです。届く光には、面がどう反射するか（$f$）と角度（$\cos\theta_i$）で重みを付けます。$p$ に届く光も、別の点から出た光なので、同じ式がもう一度当てはまります。このため、レイトレーシングは間接光や柔らかい影を表せます。

このように光の物理に従う描画を、物理ベースレンダリング（physically based rendering）と呼びます。こうしたレンダラーは "use principles of physics to model the interaction of light and matter"（物理の原理を使って光と物質のやりとりを表す）[1]。COARIA でこれを行うのは、レイトレーサ（`--renderer raytracer`）と Nyx（`--renderer nyx`、実験的）です。ラスタライザは、どの `--quality` でも、後処理を入れても写実的（photorealistic）ではありません。

### 4.2 パストレーシング、画素あたりのサンプル数とノイズ

上の積分は式で解けません。パストレーシング（path tracing）は、乱数のサンプルでこれを見積もります（モンテカルロ法）。画素ごとに多くの光の経路をでたらめに選んで追い、平均します [3]。

> Path tracing was the first general-purpose unbiased Monte Carlo light transport algorithm used in graphics.
>
> （パストレーシングは、グラフィックスで使われた最初の、汎用で偏りのないモンテカルロ法の光輸送の方法である。）

画素あたりの経路の数を spp（samples per pixel）と呼びます。サンプルが少ないと、ざらざらしたノイズが残ります。"At low numbers of samples, sampling error manifests itself as grainy high-frequency noise in images"（サンプルが少ないと、サンプリングの誤差が画像のざらついた細かいノイズとして現れる）[4]。きれいな画像には "hundreds or thousands of samples per pixel"（画素あたり数百から数千のサンプル）が要ることがあります [3]。画素ごとに多くの光線を出すことで、柔らかい影、動きのぶれ、被写界深度も作れます [9]。サンプルを増やすほど時間がかかります。

COARIA のレイトレーサは既定で `spp=64` です（`--quality-set spp=256` などで変えます）。画像 [images/raytrace_compare.jpg](images/raytrace_compare.jpg) は `raytracer / camera` の spp 16、64、256 を比べています。場面は cad_wl・土の掘削（`scripts/run_dig.py`、`--motion dynamic`（動力学的な型）、物理は CPU、剛体粒プールあり）、`side` カメラです（[manual.ja.md](manual.ja.md) の 5.5 節）。

### 4.3 ノイズ除去

ノイズ除去（デノイザー、denoiser）は、パストレーシングのざらざらしたノイズを取るフィルターです。これでサンプルを減らせます。Intel の Open Image Denoise は役目を "It filters out the Monte Carlo noise inherent to stochastic ray tracing methods like path tracing"（パストレーシングのような確率的なレイトレーシングにつきもののモンテカルロのノイズを取り除く）と説明しています [15]。OptiX には AI で高速化したノイズ除去が付いています [14]。COARIA のレイトレーサは既定で OptiX のノイズ除去を使います（`denoise=1`。`--quality-set denoise=0` で切ります）。

## 5. カメラ風の後処理

### 5.1 各段階が何をまねるか

実際のカメラは、センサーに当たった光をそのまま出しません。"There are a number of processing steps applied onboard a digital camera that collectively make up the camera imaging pipeline"（デジタルカメラの中でいくつもの処理が行われ、それらがまとめてカメラの画像処理の流れを作る）[32]。COARIA は描画の後でその一部をまねます（`CameraModel`、`src/coaria/rendering/camera_model.py`）。合成画像にこうしたセンサーの効果を足すことは、視覚モデルの学習のために研究されています [31]。

| 段階（この順） | まねるもの | 品質 |
|---|---|---|
| 空ともや | 空の色と、距離による空気のかすみ（深度の描画を使う。450 m で 63% がもや） | `camera`（ラスタライザだけ） |
| 縮小 | アンチエイリアス: 2 倍で描いて出力の大きさに平均して縮める | `camera`（ラスタライザだけ） |
| レンズ歪み、倍率色収差 | 端の近くで直線が曲がる（k1、k2）。端で赤と青が少しずれる | `camera`（どちらのレンダラーでも） |
| ぼけ | 少しのピンぼけ | `balanced`、`camera` |
| 露出、ホワイトバランス、周辺減光 | 明るさ、色かぶり、四隅が暗くなること（周辺減光 [6]） | `balanced`、`camera` |
| ノイズ | ショットノイズ（光から）と読み出しノイズ（電子回路から） | `balanced`、`camera` |
| コントラスト、彩度 | カメラの階調の曲線 | `balanced`、`camera` |
| 8 ビット、JPEG | 8 ビットへの丸めと、非可逆の圧縮 [40] | 8 ビットは常に。JPEG は `camera` |

- `fast` には後処理がありません。
- 値は仮の値です。実際のカメラには合わせていません。
- `--randomize-camera` は、カメラごとに値を範囲から引きます（シードで再現できます）。変わるのは見た目だけで、カメラの姿勢や画角は変わりません。シミュレーションで描画をでたらめに変えることをドメインランダマイゼーション（domain randomization）と呼びます [30]。COARIA の上位の制御が実際の画像でこれにより良くなるかは確かめていません。
- 後処理は投影のモデルではありません。内部パラメータ（焦点距離、画像の中心）は、ピンホールカメラと同じく、カメラの画角から決まります [5]。

### 5.2 これが写実ではない理由

後処理は、描いた後の画像の見え方を変えます。間接光や正しい柔らかい影のように、レンダラーが計算しなかったものは足せません。`balanced` と `camera` の「実物に近い見た目」はカメラらしいという意味で、物理として正しいという意味ではありません。

### 5.3 レンズ歪みと ROS の CameraInfo

ROS は `sensor_msgs/CameraInfo` でカメラを表します。3x3 の行列 K（fx、fy、cx、cy）と歪みのモデルです。ほとんどのカメラでモデルは `plumb_bob` で、"a simple model of radial and tangential distortion"（放射方向と接線方向の歪みの簡単なモデル）、パラメータは (k1, k2, t1, t2, k3) です [34]。OpenCV も同じ系統のモデルを使います。"Real lenses usually have some distortion, mostly radial distortion, and slight tangential distortion."（実際のレンズにはたいてい歪みがあり、主に放射方向の歪みと、わずかな接線方向の歪みである）[33]。

- COARIA の ROS ブリッジは、`pinhole_K`（正方形の画素、中心は画像の中心）の K と、係数がすべて 0 の `plumb_bob` を出します。
- `--quality camera` の歪み（どちらのレンダラーでも）は、出力の各画素を元の位置へ写し、四隅が内側に収まるように拡大し、赤と青を別々にずらします。これを正確に表す `plumb_bob` の係数はありません。
- そのためブリッジ（`--renderer`、`--render-quality`）は、カメラについて `camera` とレイトレーサを拒みます（終了コード 2。古い名前の `photo`／`raytrace` も同じ）。ブリッジにはランダム化の設定がありません。Python の API では、バックエンドの `camera_intrinsics()` が `render_randomize` を拒みます（安全側で止める）。`fast` と `balanced` は通ります。`balanced` は色を変えますが、画素を動かしません。詳しくは [ros2_sensors.ja.md](ros2_sensors.ja.md) の 15 章にあります。

## 6. COARIA にあるもの

### 6.1 レンダラーと品質

設定は 2 つの軸です。`--renderer` で描画方式を、`--quality` で見た目を選びます。レイトレーサの見た目は `camera` だけです。`--renderer raytracer` に `fast` か `balanced` を付けると拒み、`--quality` を付けなければ `camera` になります。Nyx（`--renderer nyx`、実験的）の見た目は `balanced`（既定）と `camera` です（[architecture.ja.md](architecture.ja.md#85-nyx実験的) §8.5）。

| `--renderer`／`--quality` | レンダラー | 光 | 地形の細かい色 | 内部の解像度 | 後処理 |
|---|---|---|---|---|---|
| `rasterizer`／`fast`（既定） | ラスタライザ | Genesis の既定の光 | なし | 1 倍 | なし |
| `rasterizer`／`balanced` | ラスタライザ | 太陽（仰角 42°、暖かい色）と青みの環境光 | あり | 1 倍 | 軽め: 露出、ホワイトバランス、コントラスト、彩度、周辺減光、少しのぼけ、ノイズ。レンズ歪みと JPEG はなし |
| `rasterizer`／`camera` | ラスタライザ | 太陽と青みの環境光 | あり | 2 倍で描いて縮小 | すべて: 上に加えて深度から作る空ともや、レンズ歪み、色収差、JPEG |
| `raytracer`／`camera` | レイトレーサ（LuisaRender） | 太陽 = 遠くの球の光源、空 = 光る環境の球 | あり | 1 倍、画素あたり `spp` サンプルとノイズ除去 | すべて。ただし深度から作る空ともやはなし |

- `--renderer <方式> --quality <見た目>` で選びます。`--quality-set "key=value,..."` で項目ごとに変えます（たとえば `supersample=1`、`camera_model=none`、`sun=default`、`spp=256`）。`--no-shadow` はどの設定でも影を切ります（[manual.ja.md](manual.ja.md) の 5.4 節）。
- 非推奨の別名（0.4.x の間）: 1 語のプリセット `--quality photo`（= `--quality camera`）と `--quality raytrace`（= `--renderer raytracer --quality camera`）（[interface_contract.ja.md](interface_contract.ja.md#契約-040-で変えた名前)）。
- 光の向きは、場面を作るときに決まります。
- `camera` のラスタライザもラスタライザです。光を追うのはレイトレーサと Nyx だけです。
- 比べた画像（cad_wl・土の掘削。`scripts/run_dig.py`、`--motion dynamic`（動力学的な型）、物理は CPU、剛体粒プールあり）: [images/render_quality_presets.jpg](images/render_quality_presets.jpg)（`rasterizer / fast`、`rasterizer / balanced`、`rasterizer / camera`。`side` と `chase` カメラ）と [images/raytrace_compare.jpg](images/raytrace_compare.jpg)（`rasterizer / camera` と、`raytracer / camera` の spp 16／64／256、spp 64 のノイズ除去なし。`side` カメラ）。

### 6.2 描画の方式: いつ画像を読むか

描画の方式（`--render`）は画素を変えません。いつ描いて読み出すか、それが物理とどう重なるかを変えます。

| 方式 | 何が起きるか |
|---|---|
| `sync` | `step()` の中で描いて画像を読む。物理は GPU を待つ |
| `deferred`（スクリプトの既定） | `step()` の中で描き、次のカメラの周期で画像を読む。画像は 1 周期遅れて、取得時刻を持って届く。各カメラの最初の画像はすぐ読む |
| `async` | 別の描画プロセスで描く。前のフレームを待つ（欠けない）。`run_dig.py`・`run_truck_loading.py` だけ（`run_site.py`・`run_fleet.py`・`run_scene.py` は `sync`／`deferred`） |
| `async-drop` | `async` と同じだが、描画が忙しいときはそのカメラの周期を飛ばす（最新優先）。`run_dig.py`・`run_truck_loading.py` だけ |

- `deferred` は「読み出しを後にする」（deferred readback）という意味です。名前の似た別のグラフィックスの技法、ディファードシェーディング（deferred shading）ではありません。
- レイトレーサのカメラ、Nyx のカメラと、後処理に深度が要るカメラ（ラスタライザの `camera`）は、いつもすぐ読みます。
- ROS ブリッジには別の `--render-mode` があり、値も別です（`auto`、`sync`、`deferred`、`split`）。既定は `auto` です（[ros2_sensors.ja.md](ros2_sensors.ja.md) の 15 章）。ブリッジの旧値 `async` は `auto` の非推奨の別名です（スクリプトの `--render async` とは別）。
- Python API の既定は `sync` です（`render_mode`）。`deferred` が既定なのはスクリプトだけで、`--viewer` を付けたときは `sync` を使います（`run_fleet.py` には `--viewer` がありません。[manual.ja.md](manual.ja.md) の 5.3 節）。

### 6.3 レイトレーサに要るもの（CUDA、OptiX、WSL2）

- Genesis の `RayTracer` は "A path-tracing renderer backed by LuisaRender, for photorealistic stills with global illumination, reflections, and refractions."（LuisaRender による、大域照明・反射・屈折を含む写実的な静止画のためのパストレーシングのレンダラー）です [25]。LuisaRender は研究から生まれた描画の枠組みです [21]。NVIDIA の GPU では OptiX を使います [22]。
- LuisaRender は pip では入りません。COARIA は、Genesis 1.5.0 のサブモジュールと同じコミットを、リポジトリの外で手元でビルドして使います（[manual.ja.md](manual.ja.md) の 5.5 節）。
- 物理を CPU で動かしていても、LuisaRender は CUDA で動きます。レイトレーサが受け取るのは NumPy の配列だけです。
- WSL2 では、Windows のドライバーに Linux 用の OptiX のライブラリがありません。COARIA は、同じ系列の Linux のドライバーから取り出した OptiX のファイルを `$COARIA_OPTIX_DIR` から読み込みます（再配布はしません）。OptiX が使えないと、`--renderer raytracer` は [manual.ja.md](manual.ja.md) の 5.5 節を示す `RuntimeError` で止まります。
- 初回は OptiX がシェーダーをコンパイルするので遅く、2 回目からはキャッシュを使います（[manual.ja.md](manual.ja.md) の 5.5 節）。
- レイトレーサは、Genesis のデバッグメッシュも頂点の色も描きません。COARIA の地形、積荷、表示用の石、背景はデバッグメッシュなので、LuisaRender の側に写して描きます（`RayTraceMirror`、[algorithms.ja.md](algorithms.ja.md) の 8.6 節）。
- Genesis は LuisaRender を非推奨にし、代わりに Nyx を勧めています [25]。

### 6.4 Nyx と Madrona

- **Nyx** は "a GPU-accelerated path tracer built in-house for Genesis World"（Genesis World のために自前で作った、GPU で速いパストレーサ）で [27]、自分のレンダラーを持つセンサーとしてカメラに付けます [28]。Genesis のプラグイン（`gs-nyx-plugin`／`gs-nyx`）で、Vulkan で動きます。COARIA では実験の opt-in（`--renderer nyx`）で、素の Linux と、別の venv か Docker のイメージが要ります（[architecture.ja.md の 8.5 節](architecture.ja.md#85-nyx実験的)）。WSL2 では使えません（Vulkan の GPU デバイス／RT 拡張がない）。デバッグメッシュは、LuisaRender と同じように写して描きます。

  ![Nyx とラスタライザの比較](images/nyx_compare.jpg)

  cad_wl が土を掘る場面の同じ時刻を、2 つの描画で並べたものです（左: `--renderer nyx`、右: `--renderer rasterizer`。どちらも画質は既定、動力学的な型）。違うのは絵だけで、機械と土の動きは同じです。
- **BatchRenderer** は "many parallel environments together on the GPU, for large-scale data collection"（大規模なデータ収集のために、並列の多くの環境を GPU でまとめて）描きます [26]。もとになっているのは、多数の世界のシミュレーションの基盤 Madrona [29] で、`gs_madrona` パッケージを通して使います。パッケージは入っていますが、COARIA は使っておらず、一括描画は確かめていません。

### 6.5 画面なしの描画（EGL）

- Genesis 1.5.0 は、Linux で `PYOPENGL_PLATFORM` が設定されていないとき EGL を使います。COARIA は `PYOPENGL_PLATFORM` を設定しません。Docker のイメージには OSMesa も入っていますが、COARIA は使っておらず、確かめてもいません。
- WSL2 では、Mesa の d3d12 ドライバーが GPU で描きます。Docker ではこのために `docker/compose.wsl.yaml` が要ります。ないと llvmpipe（CPU による描画）になります。
- 素の Linux での NVIDIA の EGL は確かめていません。

## 7. 深度画像と LiDAR

- **深度カメラ**（opt-in）: 深度は、色の画像と同じラスタライザの描画から得ます。カメラの光軸に沿った z 方向の深度で、単位はメートル、`32FC1`、何にも当たらない所は `+inf` です。ROS の深度画像の決まりと同じです。"Each pixel is a depth (along the camera Z axis) in meters."（各画素はカメラの Z 軸に沿った深度で、単位はメートル）[36]。後処理は通しません。レイトレーサと、`supersample` が 1 以外のときは拒みます（出荷時の設定のうち使えるのはラスタライザの `fast` と `balanced` です）。
- **COARIA の LiDAR は描画ではありません。** レイキャスト（ray casting）です。ビームを 1 本ずつ光線とし、最初に当たった所だけを返します。レイキャストは、LiDAR の点群をシミュレーションするよく使われる方法です [37][38]。こうした光線は "do not bounce, nor are they affected by things like materials or opacity"（跳ね返らず、材質や不透明度の影響も受けない）[39]。
  - ビームは T0 の高さ場と、その外の平らな地面に当たります。
  - 物体は opt-in です（`lidar_objects`、既定は `off` で地形だけ）。機械のリンクとトラックには、表示用の三角形のメッシュとして当たります。粒には球として当たります。トラックの荷台の積荷は小さな高さ場です。
  - 反射強度は入射角と距離だけで決まります。既定ではノイズはありません。返りの欠けやノイズのような実際の効果には、別のモデルが要ります [38]。
  - 描画の設定は LiDAR を変えません。

## 8. 設定の選び方

| 目的 | まず試す設定 | 補足 |
|---|---|---|
| 大規模な学習、テスト、リアルタイムの実行 | `fast` | 既定。計算する画素が少なく、後処理もない |
| カメラらしく見せたい学習データ | `balanced`、必要なら `--randomize-camera` | `balanced` は ROS ブリッジでも使える。`--randomize-camera` はスクリプトだけ |
| 評価用のデータ、見た目を優先 | `--quality camera` | ROS のカメラには使えない（5.3 節） |
| 光を計算したオフラインの画像 | `--renderer raytracer`（品質は `camera`） | LuisaRender と OptiX が要る。リアルタイムよりずっと遅い |

- 描画の設定、カメラの台数、解像度、描画の方式のどの組み合わせがリアルタイムに届くか: [rtf_matrix.ja.md](rtf_matrix.ja.md) の 4.1 節（描画の設定。(c) がレイトレーサで、ラベルは `raytrace`）と 4.2 節（描画の方式）。
- 用途ごとの設定: [realtime_performance.ja.md](realtime_performance.ja.md) の 7 章。オプション: [manual.ja.md](manual.ja.md) の 5.3 節から 5.5 節。
- 見た目をばらつかせること（ドメインランダマイゼーション [30]、カメラの効果 [31]）は、視覚モデルが 1 つの見た目に頼りすぎないようにする方法として知られています。COARIA には後処理の値に対する `--randomize-camera` があります。実際の画像への効果は確かめていません。

## 9. 用語集

| 用語 | 意味 |
|---|---|
| 描画（レンダリング、rendering） | 3D の場面の記述から画像を作ること [1] |
| レンダラー（renderer） | カメラ画像を描くソフトウェア（Genesis では、ラスタライザ、レイトレーサ、一括描画） [23] |
| ラスタライズ（rasterization） | 三角形を画像に投影し、覆った画素を塗ること [11][12] |
| レイトレーシング（ray tracing） | カメラから場面へ光線を追うこと [2][8] |
| パストレーシング（path tracing） | 画素ごとに多くの光の経路をでたらめに選んで平均し、レンダリング方程式を解くレイトレーシング [3] |
| レンダリング方程式（rendering equation） | 面の点から出る光を表す式（4.1 節） [7] |
| 物理ベースレンダリング（physically based rendering） | 光と物質を物理で表す描画 [1] |
| 間接光、大域照明（indirect light, global illumination） | 他の面で跳ね返ってから届く光 |
| 環境光（ambient light） | ラスタライザが間接光の代わりに足す一定の光 |
| spp | 画素あたりのサンプル（光の経路）の数 [4] |
| ノイズ除去（denoiser） | パストレーシングのノイズを取るフィルター [15] |
| スーパーサンプリング、アンチエイリアス（supersampling, anti-aliasing） | 高い解像度で描いて平均して縮め、ぎざぎざの縁をなめらかにすること（`supersample`） |
| OpenGL、EGL | グラフィックスの仕組み [20] と、それをウィンドウなしで使う方法 [19] |
| CUDA | NVIDIA の GPU 計算の基盤 [16] |
| OptiX | NVIDIA の GPU のレイトレーシングのエンジン。ノイズ除去も持つ [13][14] |
| Vulkan | OS をまたぐグラフィックスと計算の仕組み。レイトレーシングの拡張がある [17][18] |
| LuisaRender | Genesis の `RayTracer` の中にある描画の枠組み [21][22] |
| Nyx | Genesis のパストレーサのプラグイン [27]。Vulkan で動く。COARIA では実験の opt-in |
| Madrona、BatchRenderer | 並列の多くの環境のための一括描画 [26]。もとはシミュレーションの基盤 Madrona [29]。COARIA では使っていない |
| デバッグメッシュ（debug mesh） | Genesis の表示だけのメッシュ。COARIA は地形、積荷、背景をこれで描く |
| カメラ画像の後処理（`CameraModel`） | 描画の後に加えるカメラらしい変化（5 章） [31][32] |
| 画像信号処理（ISP）、カメラの画像処理の流れ | 実際のカメラの中で、センサーから出力の画像までに行う処理 [32] |
| レンズ歪み（k1、k2）、`plumb_bob` | レンズで直線が曲がること。ROS でのそのモデル [33][34] |
| 倍率色収差（lateral chromatic aberration） | 画像の端に向かって色が少しずつずれること |
| 周辺減光（vignetting） | 画像の四隅が暗くなること [6] |
| 遅延読み出し（deferred readback） | COARIA の `deferred`: 画像を 1 カメラ周期後に読むこと。ディファードシェーディングではない |
| レイキャスト（ray casting） | 光線を出し、最初に当たった所だけを返すこと。COARIA の LiDAR [37][39] |
| ドメインランダマイゼーション（domain randomization） | モデルが実際の画像でも働くように、シミュレーションで描画をでたらめに変えること [30] |

## 10. 参考文献

Genesis の文書 [23]〜[28] はオンラインの「latest」版で、COARIA が使う 1.5.0 より新しい Genesis の版に合わせてあります。COARIA の動作についての記述は、これらのページではなく、COARIA のソースとリンク先の文書にもとづきます。

1. M. Pharr, W. Jakob, G. Humphreys. *Physically Based Rendering: From Theory to Implementation*, 4th ed. MIT Press, 2023. Ch. 1 "Introduction". https://pbr-book.org/4ed/Introduction
2. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 1.2 "Photorealistic Rendering and the Ray-Tracing Algorithm". https://pbr-book.org/4ed/Introduction/Photorealistic_Rendering_and_the_Ray-Tracing_Algorithm
3. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 13.1 "Path Tracing". https://pbr-book.org/4ed/Light_Transport_I_Surface_Reflection/Path_Tracing
4. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 1.3 "pbrt: System Overview". https://pbr-book.org/4ed/Introduction/pbrt_System_Overview
5. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 5.2 "Projective Camera Models". https://pbr-book.org/4ed/Cameras_and_Film/Projective_Camera_Models
6. M. Pharr, W. Jakob, G. Humphreys. PBRT 4th ed., Sec. 5.4 "Film and Imaging". https://pbr-book.org/4ed/Cameras_and_Film/Film_and_Imaging
7. J. T. Kajiya. The rendering equation. *Proc. SIGGRAPH '86* (Computer Graphics 20(4)), pp. 143–150, 1986. DOI 10.1145/15922.15902. https://history.siggraph.org/?p=116033
8. T. Whitted. An improved illumination model for shaded display. *Communications of the ACM* 23(6):343–349, 1980. DOI 10.1145/358876.358882 (abstract also in SIGGRAPH '79, DOI 10.1145/800249.807419). https://history.siggraph.org/?p=104559
9. R. L. Cook, T. Porter, L. Carpenter. Distributed ray tracing. *Proc. SIGGRAPH '84*, pp. 137–145, 1984. DOI 10.1145/800031.808590. https://history.siggraph.org/?p=107452
10. T. Akenine-Möller, E. Haines, N. Hoffman, A. Pesce, M. Iwanicki, S. Hillaire. *Real-Time Rendering*, 4th ed. A K Peters/CRC Press, 2018. ISBN 978-1138627000. https://www.routledge.com/Real-Time-Rendering-Fourth-Edition/Akenine-Moller-Haines-Hoffman/p/book/9781138627000
11. Scratchapixel. An Overview of the Rasterization Algorithm. https://www.scratchapixel.com/lessons/3d-basic-rendering/rasterization-practical-implementation/overview-rasterization-algorithm.html
12. NVIDIA. Ray Tracing (developer "Discover" page). https://developer.nvidia.com/discover/ray-tracing
13. S. G. Parker et al. OptiX: A General Purpose Ray Tracing Engine. *ACM Transactions on Graphics* 29(4), Article 66, 2010. DOI 10.1145/1778765.1778803. https://research.nvidia.com/publication/2010-08_optix-general-purpose-ray-tracing-engine
14. NVIDIA. NVIDIA OptiX Ray Tracing Engine. https://developer.nvidia.com/rtx/ray-tracing/optix
15. Intel. Intel Open Image Denoise. https://www.openimagedenoise.org/
16. NVIDIA. CUDA Programming Guide. https://docs.nvidia.com/cuda/cuda-programming-guide/index.html
17. Khronos Group. Vulkan. https://www.vulkan.org/
18. D. Koch, T. Hector, J. Barczak, E. Werness. Ray Tracing In Vulkan. Khronos Blog, 15 Dec 2020. https://www.khronos.org/blog/ray-tracing-in-vulkan
19. Khronos Group. EGL Reference Pages, eglIntro. https://registry.khronos.org/EGL/sdk/docs/man/html/eglIntro.xhtml
20. Khronos Group. OpenGL. https://www.opengl.org/
21. S. Zheng, Z. Zhou, X. Chen, D. Yan, C. Zhang, Y. Geng, Y. Gu, K. Xu. LuisaRender: A High-Performance Rendering Framework with Layered and Unified Interfaces on Stream Architectures. *ACM Transactions on Graphics* 41(6), 2022. DOI 10.1145/3550454.3555463. https://luisa-render.com/
22. LuisaGroup. LuisaRender README. https://github.com/LuisaGroup/LuisaRender
23. Genesis World documentation. API reference: Renderers. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/index.html
24. Genesis World documentation. API reference: Rasterizer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/rasterizer.html
25. Genesis World documentation. API reference: RayTracer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/raytracer.html
26. Genesis World documentation. API reference: BatchRenderer. https://genesis-world.readthedocs.io/en/latest/api_reference/visualization/renderers/batch_renderer.html
27. Genesis World documentation. User guide: Nyx renderer. https://genesis-world.readthedocs.io/en/latest/user_guide/rendering/nyx_renderer.html
28. Genesis World documentation. User guide: Rendering. https://genesis-world.readthedocs.io/en/latest/user_guide/rendering/index.html
29. B. Shacklett, L. G. Rosenzweig, Z. Xie, B. Sarkar, A. Szot, E. Wijmans, V. Koltun, D. Batra, K. Fatahalian. An Extensible, Data-Oriented Architecture for High-Performance, Many-World Simulation. *ACM Transactions on Graphics* 42(4), 2023. DOI 10.1145/3592427. https://madrona-engine.github.io/
30. J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, P. Abbeel. Domain Randomization for Transferring Deep Neural Networks from Simulation to the Real World. *IEEE/RSJ IROS 2017*, pp. 23–30. DOI 10.1109/IROS.2017.8202133. https://arxiv.org/abs/1703.06907
31. A. Carlson, K. A. Skinner, R. Vasudevan, M. Johnson-Roberson. Modeling Camera Effects to Improve Visual Learning from Synthetic Data. arXiv:1803.07721, 2018. https://arxiv.org/abs/1803.07721
32. H. C. Karaimer, M. S. Brown. A Software Platform for Manipulating the Camera Imaging Pipeline. *ECCV 2016*, LNCS 9905, pp. 429–444. DOI 10.1007/978-3-319-46448-0_26. https://mlanthology.org/eccv/2016/karaimer2016eccv-software
33. OpenCV. calib3d module (source of the documentation, 4.x). https://github.com/opencv/opencv/blob/4.x/modules/calib3d/include/opencv2/calib3d.hpp
34. ROS 2 common_interfaces. sensor_msgs/msg/CameraInfo.msg. https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/CameraInfo.msg
35. ROS 2 common_interfaces. sensor_msgs/msg/Image.msg. https://github.com/ros2/common_interfaces/blob/rolling/sensor_msgs/msg/Image.msg
36. P. Mihelich. REP 118: Depth Images. ROS Enhancement Proposal, 2011. https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst
37. G. F. Gusmão, C. R. H. Barbosa, A. B. Raposo. Development and Validation of LiDAR Sensor Simulators Based on Parallel Raycasting. *Sensors* 20(24):7186, 2020. DOI 10.3390/s20247186. https://pmc.ncbi.nlm.nih.gov/articles/PMC7765299/
38. S. Manivasagam, S. Wang, K. Wong, W. Zeng, M. Sazanovich, S. Tan, B. Yang, W.-C. Ma, R. Urtasun. LiDARsim: Realistic LiDAR Simulation by Leveraging the Real World. *CVPR 2020*, pp. 11164–11173. DOI 10.1109/CVPR42600.2020.01118. https://arxiv.org/abs/2006.09348
39. NVIDIA. Isaac Lab documentation 2.3: Ray Caster. https://docs.nvidia.com/isaaclab/2.3/overview/ray-caster
40. ITU-T Recommendation T.81 (09/92) | ISO/IEC 10918-1. Digital compression and coding of continuous-tone still images – Requirements and guidelines (JPEG). https://www.itu.int/rec/T-REC-T.81-199209-I/en
