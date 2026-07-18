[English](README.en.md) | **日本語**

# 5_Underactuated_Knee — 膝関節を持つ劣駆動2脚ロボットの動歩行

各脚に膝関節を持ち、両脚支持期 (DLS) を含む動歩行を行う劣駆動2脚ロボットを C++ で実装したものです。自由関節 → 一定トルク → 出力 PD 制御の3相切り替え制御により、平地での歩容を生成します。

- **対応論文**: 大島正嵩 (2013), JAIST 修士論文
- **詳細解説**: [../docs/ja/05_underactuated_knee.md](../docs/ja/05_underactuated_knee.md)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/walking_robot
python3 analyze.py
```

## 主要ファイル

- `parameter.hpp` — 物理パラメータ、制御ゲイン（K_P, K_D, T₁, T₂, β）
- `get_M.hpp` — 5×5 慣性行列 $M(q)$
- `get_h.hpp` — 非線形項 $h(q, \dot{q})$
- `jacobians.hpp` — 各種ヤコビ行列（J_DLS, J_SLS）
- `get_v.hpp` / `get_v2.hpp` — 単脚支持期・両脚支持期の速度更新
- `dynamics.hpp` — 立脚相の ODE 右辺、3相制御の切り替え
- `change_DLS.hpp` — 衝突方程式と状態遷移判定（DLS/SLS）
- `main.cpp` — メインループ
- `analyze.py` — 可視化（グラフ表示・アニメーション）
- `build_and_run.ps1` — ビルド＋実行＋可視化をまとめた PowerShell スクリプト

## 出力ファイル

- `result.csv` — 状態時系列
- `input.csv` — 制御トルク時系列
- `lambda.csv` — 衝突時の未定乗数（状態遷移の判定根拠）

## 注目すべき点

- 一般化座標は 5 次元: $[x, z, \theta_1, \theta_2, \theta_3]$
- 両脚支持期 (DLS) と単脚支持期 (SLS) の切り替えにより、両脚支持を含む動歩行を実現
- 衝突時の未定乗数の符号で次の相を判定（[3] の核心的貢献）
- 入出力線形化 → PD 制御の2段階で出力 (両膝角) を制御

詳細は [../docs/ja/05_underactuated_knee.md](../docs/ja/05_underactuated_knee.md) を参照してください。
