[English](README.en.md) | **日本語**

# dynamic-bipedal-walkers

**2脚歩行ロボットの動力学シミュレーション — 受動歩行から劣駆動制御まで**

JAIST 浅野文彦研究室における2脚歩行ロボット研究の動力学モデルを、C++ で実装したシミュレーションコード集です。リムレスホイールの受動歩行から、滑り接触を伴う受動歩行、膝関節・動吸振器を持つ劣駆動2脚ロボット、その階段昇段と腕振り歩行、3次元の走行、その場でのバク宙まで、10のモデルを収録しています。

---

## 本リポジトリの位置づけ

**理論・モデル・成果は原著論文に帰属します。** 浅野文彦先生・坂利昭・大島正嵩・阿久津行裕の各氏による研究成果（[原著論文一覧](#原著論文)を参照）を土台とし、本リポジトリの貢献はそのモデルを **C++ で書き起こし、Eigen と Dormand-Prince RK45（適応ステップ）による高速シミュレーションとして整備したこと** に限定されます。

このリポジトリは、これらのモデルを使って今後の研究を進めたい方のための実装基盤として公開しています。

![研究の系譜](docs/figures/research_lineage.png)

---

## 収録モデル

研究の系譜に沿って、受動歩行から劣駆動制御へと並んでいます。

| # | ディレクトリ | モデル | 駆動の種類 | 実行ファイル名 | 対応論文 |
|---|---|---|---|---|---|
| 1 | [`1_Rimless`](1_Rimless/) | リムレスホイールの受動歩行 | 受動歩行 | `rimless_wheel` | 浅野 (2013) |
| 2 | [`2_PassiveWalking_Non_Semicircular`](2_PassiveWalking_Non_Semicircular/) | 点足コンパス型2脚ロボットの受動歩行 | 受動歩行 | `passive_walker` | 坂 (2015), 第2章 |
| 3 | [`3_PassiveWalking_Semicircular`](3_PassiveWalking_Semicircular/) | 半円足コンパス型2脚ロボットの滑りあり受動歩行 | 受動歩行 | `sc_walker` | 坂 (2015), 第3-4章 |
| 4 | [`4_Underactuated_DVA`](4_Underactuated_DVA/) | 動吸振器を持つ劣駆動2脚ロボットの動歩行 | 劣駆動制御 | `dva_semicircular` | 阿久津 (2014) |
| 5 | [`5_Underactuated_Knee`](5_Underactuated_Knee/) | 膝関節を持つ劣駆動2脚ロボットの動歩行 | 劣駆動制御 | `walking_robot` | 大島 (2013) |
| 6 | [`6_Underactuated_Knee_Stairs`](6_Underactuated_Knee_Stairs/) | モデル5の機体による階段昇段 | 劣駆動制御 | `stair_walker` | なし（モデル5の拡張） |
| 7 | [`7_Underactuated_Knee_ArmSwing`](7_Underactuated_Knee_ArmSwing/) | モデル5に上半身と両腕を加えた腕振り歩行 | 劣駆動制御 | `arm_swing_walker` | なし（モデル5の拡張） |
| 8 | [`8_Underactuated_Knee_Running`](8_Underactuated_Knee_Running/) | モデル7の機体による走行（飛行期あり） | 劣駆動制御 | `biped_runner` | なし（モデル7の拡張） |
| 9 | [`9_Running_3D`](9_Running_3D/) | モデル8の3次元への拡張（左右の安定、体のねじれ） | 劣駆動制御 | `biped_runner_3d` | なし（モデル8の拡張） |
| 10 | [`10_Backflip_3D`](10_Backflip_3D/) | モデル9の機体によるその場でのバク宙（後方宙返り） | 劣駆動制御 | `biped_backflip` | なし（モデル9の拡張） |

「受動歩行」は重力ポテンシャルだけで歩くモデル、「劣駆動制御」は系の自由度より少ない数のアクチュエータで歩容を生成するモデルを指します。「動歩行（dynamic walking）」は受動・能動のいずれも含む中立的な呼称です。

各モデルの理論的背景・数式の導出・コードとの対応については、[`docs/ja/`](docs/ja/) 配下の解説を参照してください。

> **動作確認**: 全10モデルを GitHub Actions で **Ubuntu と Windows** の両方でビルドし、各モデルを実行してリミットサイクル歩容の不変量が基準値と一致することを回帰テスト（[`tests/`](tests/)）で自動検証しています。歩容の収束は位相平面・時系列プロットでも定性的に確認済みです（[`docs/ja/`](docs/ja/) 配下の各章「結果の例」を参照）。

---

## クイックスタート

各モデルは独立した CMake プロジェクトです。

### 必要環境

- C++20 対応コンパイラ（GCC 11+ / Clang 14+ / MSVC 2022+）
- CMake 3.16 以上
- [Eigen 3.4+](https://eigen.tuxfamily.org/)（線形代数）
- Python 3.8+ ＋ matplotlib（可視化、任意）

### ビルドと実行

**Windows (PowerShell)** — 各モデルディレクトリの `build_and_run.ps1` が、ビルド → シミュレーション実行 → （任意で）可視化までを一括で行います。

```powershell
cd 1_Rimless                 # 任意のモデルディレクトリへ
.\build_and_run.ps1          # ビルドしてシミュレーションを実行
.\build_and_run.ps1 -Analyze # さらに analyze.py でグラフ表示・アニメーション
```

| オプション | 説明 |
|---|---|
| `-Analyze` | 実行後に `analyze.py` を起動して結果を可視化する |
| `-Config Debug` | Debug 構成でビルドする（既定は `Release`） |
| `-Clean` | `build/` を削除してからビルドする |
| `-NoBuild` | ビルドを省略し、既存の実行ファイルをそのまま実行する |

**Linux / macOS (bash)** — 各モデルディレクトリの `build_and_run.sh` が同様に、ビルド → シミュレーション実行 → （任意で）可視化までを一括で行います（オプションは PowerShell 版と同じ `--config Debug` / `--clean` / `--no-build` / `--analyze`）。

```bash
cd 1_Rimless                  # 任意のモデルディレクトリへ
./build_and_run.sh            # ビルドしてシミュレーションを実行
./build_and_run.sh --analyze  # さらに analyze.py でグラフ表示
```

**CMake を直接使う場合**

```bash
cd 1_Rimless                            # 任意のモデルディレクトリへ
cmake -S . -B build
cmake --build build
./build/<実行ファイル名>                  # 例: ./build/rimless_wheel
python3 analyze.py                       # 結果の可視化（任意）
```

実行すると、歩行のシミュレーション結果が CSV 形式（`result.csv` など）で出力されます。可視化は各モデルディレクトリ内の `analyze.py`（全モデル共通）で行えます。

詳細は [`docs/ja/build_and_run.md`](docs/ja/build_and_run.md) を参照してください。

---

## ドキュメント

| ファイル | 内容 |
|---|---|
| [`docs/ja/00_overview.md`](docs/ja/00_overview.md) | 研究の系譜と各モデルの位置づけ |
| [`docs/ja/fundamentals.md`](docs/ja/fundamentals.md) | マルチボディダイナミクスの基礎（ラグランジュ方程式、衝突理論など） |
| [`docs/ja/01_rimless.md`](docs/ja/01_rimless.md) | モデル1の理論と実装 |
| [`docs/ja/02_passive_pointfoot.md`](docs/ja/02_passive_pointfoot.md) | モデル2の理論と実装 |
| [`docs/ja/03_passive_semicircular.md`](docs/ja/03_passive_semicircular.md) | モデル3の理論と実装 |
| [`docs/ja/04_underactuated_dva.md`](docs/ja/04_underactuated_dva.md) | モデル4の理論と実装 |
| [`docs/ja/05_underactuated_knee.md`](docs/ja/05_underactuated_knee.md) | モデル5の理論と実装 |
| [`docs/ja/06_stair_climbing.md`](docs/ja/06_stair_climbing.md) | モデル6（階段昇段）の理論と実装 |
| [`docs/ja/07_arm_swing.md`](docs/ja/07_arm_swing.md) | モデル7（上半身と腕振り）の理論と実装 |
| [`docs/ja/08_running.md`](docs/ja/08_running.md) | モデル8（走行）の理論と実装 |
| [`docs/ja/09_running_3d.md`](docs/ja/09_running_3d.md) | モデル9（3次元の走行）の理論と実装 |
| [`docs/ja/10_backflip.md`](docs/ja/10_backflip.md) | モデル10（その場でのバク宙）の理論と実装 |
| [`docs/ja/build_and_run.md`](docs/ja/build_and_run.md) | ビルド・実行手順の詳細 |
| [`docs/ja/extending.md`](docs/ja/extending.md) | このコードを土台に研究を拡張するためのガイド |
| [`docs/ja/references.md`](docs/ja/references.md) | 文献一覧 |

---

## 原著論文

本リポジトリのモデルは、以下の原著論文に基づいて実装されています。**理論・モデル・解析結果のすべては、これら原著の研究者に帰属します。**

1. **浅野文彦** (2013): 「受動・能動 Rimless Wheel の動的歩容に内在する安定原理とその有限整定歩容生成への応用」, *日本ロボット学会誌*, **31**(4), 435-445.
   <https://hdl.handle.net/10119/12193>

2. **坂利昭** (2015): 「支持脚接地点の滑り接触を考慮したコンパス型2脚ロボットの3自由度受動歩行」, JAIST 修士論文.
   <https://hdl.handle.net/10119/12924>

3. **大島正嵩** (2013): 「両脚支持期を生成する劣駆動2脚ロボットの動歩行解析と転倒に関する考察」, JAIST 修士論文.
   <https://hdl.handle.net/10119/11305>

4. **阿久津行裕** (2014): 「脚部に動吸振器を持つ2脚ロボットの高速かつロバストな歩容生成に関する研究」, JAIST 修士論文.
   <https://hdl.handle.net/10119/12016>

---

## 引用

本リポジトリのコードを研究で利用される場合は、**該当する原著論文に加えて**、本リポジトリも併せて引用していただけると幸いです。引用情報は [`CITATION.cff`](CITATION.cff) に記載しています。GitHub のリポジトリページ右上の "Cite this repository" からも利用できます。

---

## ライセンス

本リポジトリのソースコードは [Apache License 2.0](LICENSE) のもとで公開されています。原著論文の内容（数式・図・本文）は各論文の著作権者に帰属しますので、その点はご留意ください。

---

## 謝辞

本リポジトリの実装は、JAIST 浅野文彦研究室での研究成果に基づいています。原著の研究を行われた浅野文彦先生、大島正嵩氏、阿久津行裕氏に深く感謝申し上げます。

---

## 貢献

本リポジトリの C++ 実装およびシミュレーション高速化は **坂利昭** が担当しました。バグ報告・改善提案は Issues / Pull Requests でお寄せください。詳細は [`CONTRIBUTING.md`](CONTRIBUTING.md) を参照してください。

---

## 開発について

本リポジトリの開発には [Claude Code](https://claude.com/claude-code) を併用しています。設計・実装・検証の最終的な判断は著者によるものです。
