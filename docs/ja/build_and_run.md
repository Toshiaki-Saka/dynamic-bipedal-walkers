# ビルドと実行手順

本リポジトリの10のモデルは、いずれも独立した CMake プロジェクトとして構成されています。本ドキュメントでは、共通のビルド手順と各モデル固有の注意点をまとめます。

---

## 1. 必要な環境

### 1.1 必須

- **C++20 対応コンパイラ**
  - GCC 11 以降（推奨: 12 以降）
  - Clang 14 以降
  - MSVC 2022（17.0 以降）
- **CMake 3.16 以上**
- **Eigen 3.4 以降** — C++ ヘッダオンリーの線形代数ライブラリ

### 1.2 任意（可視化用）

- **Python 3.8 以上** + `numpy`, `matplotlib`, `pandas`

---

## 2. Eigen のインストール

### Ubuntu / Debian

```bash
sudo apt install libeigen3-dev
```

### macOS（Homebrew）

```bash
brew install eigen
```

### Windows（vcpkg を使う場合）

```powershell
vcpkg install eigen3
```

CMake 実行時に toolchain ファイルを指定します:

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/path/to/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

各プロジェクトには `build_and_run.ps1` という PowerShell ヘルパーが用意されており、ビルド → シミュレーション実行 →（任意で）可視化までを一括で行います。vcpkg ツールチェーンは環境変数 `VCPKG_ROOT` などから自動検出されます（`-Toolchain` で明示指定も可）。

```powershell
.\build_and_run.ps1            # ビルドしてシミュレーションを実行
.\build_and_run.ps1 -Analyze   # さらに analyze.py で可視化
.\build_and_run.ps1 -Config Debug -Clean   # クリーンな Debug ビルド
.\build_and_run.ps1 -NoBuild -Analyze       # ビルド省略、実行 + 可視化
```

| オプション | 説明 |
|---|---|
| `-Analyze` | 実行後に `analyze.py` を起動して結果を可視化する |
| `-Config` | ビルド構成（`Release`（既定） / `Debug`） |
| `-Clean` | `build/` を削除してからビルドする |
| `-NoBuild` | ビルドを省略し、既存の実行ファイルをそのまま実行する |
| `-Toolchain` | vcpkg の toolchain ファイルパスを明示指定する |

### 手動インストール

Eigen はヘッダオンリーなので、公式サイト <https://eigen.tuxfamily.org/> からダウンロードして任意の場所に展開し、CMake に `-DEIGEN3_INCLUDE_DIR=<path>` で指定する方法もあります。

---

## 3. 共通のビルド手順

各モデルディレクトリ（`1_Rimless/`, `2_PassiveWalking_Non_Semicircular/` など）で以下を実行します。

```bash
cd <モデルディレクトリ>
cmake -S . -B build
cmake --build build
```

`-S .` は「ソースは現在のディレクトリ」、`-B build` は「ビルドディレクトリは `./build`」を意味します。`build/` ディレクトリは自動生成されます。

### 並列ビルド

```bash
cmake --build build -j$(nproc)        # Linux/macOS
cmake --build build -j%NUMBER_OF_PROCESSORS%   # Windows
```

### リリースビルド（最適化あり）

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

シミュレーション時間を短縮したい場合は Release ビルドを推奨します。Debug ビルドに比べて5〜10倍程度高速になります。

---

## 4. 実行

ビルド後、`build/` ディレクトリ内に実行ファイルが生成されます。

```bash
./build/<実行ファイル名>
```

実行ファイル名は各モデルの `CMakeLists.txt` で定義されています。

| ディレクトリ | 実行ファイル名 |
|---|---|
| `1_Rimless` | `rimless_wheel` |
| `2_PassiveWalking_Non_Semicircular` | `passive_walker` |
| `3_PassiveWalking_Semicircular` | `sc_walker` |
| `4_Underactuated_DVA` | `dva_semicircular` |
| `5_Underactuated_Knee` | `walking_robot` |
| `6_Underactuated_Knee_Stairs` | `stair_walker` |
| `7_Underactuated_Knee_ArmSwing` | `arm_swing_walker` |
| `8_Underactuated_Knee_Running` | `biped_runner` |
| `9_Running_3D` | `biped_runner_3d` |
| `10_Backflip_3D` | `biped_backflip` |

### 出力ファイル

実行すると、シミュレーション結果が CSV 形式で出力されます。主な出力ファイルは以下のとおりです。

| ファイル | 内容 |
|---|---|
| `result.csv` | 時系列の状態データ（時刻と一般化座標・速度） |
| `energy.csv` | 力学的エネルギーの時系列（モデル2・3） |
| `lambda.csv` | 拘束力（未定乗数）の時系列（モデル3・5） |
| `period.csv` | 各歩の周期と歩幅 |

出力ファイルの列構成は各モデルの `main.cpp` 内の CSV 書き込み部分を参照してください。

---

## 5. 可視化

各モデルディレクトリには可視化スクリプト `analyze.py`（全モデル共通の名称）が含まれています。

```bash
python3 analyze.py
```

これにより、`result.csv`（モデル4は `data/output_cpp.csv`）を読み込んで歩行軌跡や位相平面プロット、歩行アニメーションが生成されます。Windows では `build_and_run.ps1 -Analyze` を使えばシミュレーション実行に続けて自動で起動されます。

> モデル4にはこのほか補助的な `compare.py`（状態変数の時系列・位相平面プロットと基本統計を PNG 保存）も含まれています。

---

## 6. 各モデル固有の注意点

### モデル1（`1_Rimless`）

- 単一の実行ファイルが生成されます
- 既定パラメータでは 15 秒間のシミュレーションを実行
- `parameter.hpp` の `phi`（斜面傾斜）を変えると歩容が大きく変わります

### モデル2（`2_PassiveWalking_Non_Semicircular`）

- `null` ファイルは旧バージョンの名残です（無視してください）

### モデル3（`3_PassiveWalking_Semicircular`）

- 出力データが大きいため、初回実行時は `data.zip` を展開しておいてください
- `lambda_theory.csv` には理論値、`lambda.csv` には数値計算値が記録されます

### モデル4（`4_Underactuated_DVA`）

- ソースは `src/` ディレクトリ配下にあります
- 動吸振器のロック/解除を `parameters.hpp` で切り替えられます
- 出力は `../data/output_cpp.csv` に書かれるため、**`build/` ディレクトリから実行してください**（`./build/dva_semicircular` ではなく `cd build && ./dva_semicircular`）

### モデル5（`5_Underactuated_Knee`）

- 制御パラメータ（KP, KD, T1, T2）は `parameter.hpp` で調整できます
- 両脚支持期（DLS）と単脚支持期（SLS）の切り替えが歩容を決めます
- `input.csv` には制御トルクの時系列が記録されます

### モデル6（`6_Underactuated_Knee_Stairs`）

- 段差の形状はコマンドラインで指定できます: `stair_walker --rise 0.09 --tread 0.5 --steps 8`
- つまずき・転倒を検出すると、その時点までの CSV を書き出して終了コード 1 で終了します
- 歩容パラメータは `gait_table.hpp` にあります

### モデル7（`7_Underactuated_Knee_ArmSwing`）

- 腕振りの振幅はコマンドラインで指定できます: `arm_swing_walker --arm 0`（0 で腕を固定、負で同じ側の脚と同位相）
- `arm_swing_walker --sweep` は振幅を変えた計算を行い、`arm_sweep.csv` に書き出します

### モデル8（`8_Underactuated_Knee_Running`）

- 目標速度はコマンドラインで指定できます: `biped_runner --speed 3.5`（2.5〜3.5 m/s）
- 出発時の速度は `--v0` で指定します。静止状態からは走り出せません

### モデル9（`9_Running_3D`）

- 目標速度は `--speed`（2.5〜3.1 m/s）、横から押す強さは `--push`（N·s、正が左向き）で指定します
- 関節の3次元位置を `links.csv` に書き出します

### モデル10（`10_Backflip_3D`）

- 離地の瞬間に加える乱れは `--push-x`・`--push-y`（N·s）と `--twist`（rad/s）、着地する床の高さは `--floor`（m）で指定します
- 結果のまとめを `summary.csv` に書き出します

---

## 7. トラブルシューティング

### Eigen が見つからない

```
CMake Error: Could not find Eigen3
```

→ Eigen がインストールされていないか、CMake が見つけられていません。§2 を参照してインストールするか、`-DEIGEN3_INCLUDE_DIR=<path>` で明示指定してください。

### C++20 のコンパイルエラー

```
error: 'numbers' is not a namespace name
```

→ コンパイラが古い可能性があります。GCC 11以降、Clang 14以降が必要です。

### シミュレーションが終わらない

→ 数値積分が衝突を検出できずに発散している可能性があります。`parameter.hpp` の `phi`（傾斜角）が大きすぎるか、初期条件が極端である可能性があります。既定値に戻して再実行してください。

### 結果が論文と異なる

→ パラメータが論文と一致しているか確認してください。各 `parameter.hpp` のコメントに、論文上の対応記号を記載しています。

---

## 8. 全モデルをまとめてビルドするスクリプト

すべてのモデルを一度にビルドしたい場合は、リポジトリルートで次のようなシェルスクリプトを実行できます。

```bash
#!/bin/bash
set -e
for d in 1_Rimless 2_PassiveWalking_Non_Semicircular 3_PassiveWalking_Semicircular 4_Underactuated_DVA 5_Underactuated_Knee 6_Underactuated_Knee_Stairs 7_Underactuated_Knee_ArmSwing 8_Underactuated_Knee_Running 9_Running_3D 10_Backflip_3D; do
    echo "==> Building $d"
    cmake -S "$d" -B "$d/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$d/build" -j$(nproc)
done
echo "All builds completed."
```

保存して `chmod +x build_all.sh` の後、`./build_all.sh` で実行できます。
