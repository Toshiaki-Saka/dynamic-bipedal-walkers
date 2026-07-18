[English](README.en.md) | **日本語**

# 4_Underactuated_DVA — 動吸振器を持つ劣駆動2脚ロボットの動歩行

各脚に動吸振器（質量・バネ・ダンパ）を持つ劣駆動2脚ロボットの動歩行を C++ で実装したものです。入出力線形化制御により分岐現象を抑制し、剛体脚の速度性能と粘弾性脚の不整地適応能力を両立します。

- **対応論文**: 阿久津行裕 (2014), JAIST 修士論文
- **詳細解説**: [../docs/ja/04_underactuated_dva.md](../docs/ja/04_underactuated_dva.md)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
cd build && ./dva_semicircular && cd ..   # 実行ファイルは data/ を cwd 基準で書き出すため build/ から実行
python3 analyze.py                         # data/output_cpp.csv を可視化
```

> 本モデルの結果は `data/output_cpp.csv` に出力されます。`analyze.py` は歩行アニメーション、補助的な `compare.py` は状態変数の時系列・位相平面プロットと基本統計（PNG 保存）を行います。

## ディレクトリ構成

ソースは `src/` 配下に整理されています。

- `src/parameters.hpp` — 物理パラメータ、制御ゲイン
- `src/dynamics.cpp` / `dynamics.hpp` — 動力学（慣性行列・バイアス項・バネダンパ項・衝突処理）
- `src/ode45.cpp` / `ode45.hpp` — Dormand-Prince RK45 適応ステップ積分器
- `src/main.cpp` — メインループ
- `analyze.py` — 可視化（歩行アニメーション）
- `compare.py` — 補助的な解析（時系列・位相平面プロット、基本統計の PNG 保存）
- `build_and_run.ps1` — ビルド＋実行＋可視化をまとめた PowerShell スクリプト

## 注目すべき点

- 一般化座標は 6 次元: $[x, z, \theta_1, \theta_2, l_{w1}, l_{w2}]$
- 動吸振器のロック/解除をパラメータで切り替えられます
- 入出力線形化 → PD 制御の2段階で動吸振器を制御し、分岐現象を抑制
- 段差プロファイルを設定すれば不整地歩行も解析できます

詳細は [../docs/ja/04_underactuated_dva.md](../docs/ja/04_underactuated_dva.md) を参照してください。
