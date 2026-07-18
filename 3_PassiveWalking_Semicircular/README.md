[English](README.en.md) | **日本語**

# 3_PassiveWalking_Semicircular — 半円足コンパス型2脚ロボットの滑りあり受動歩行

半円足を持つコンパス型2脚ロボットが、滑り接触を伴いながら下り斜面を歩く3自由度受動歩行を C++ で実装したものです。

- **対応論文**: 坂利昭 (2015), JAIST 修士論文（第3〜4章）
- **詳細解説**: [../docs/ja/03_passive_semicircular.md](../docs/ja/03_passive_semicircular.md)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/sc_walker
python3 analyze.py
```

## 主要ファイル

- `parameter.hpp` — 物理パラメータ、状態定義（摩擦係数 μ₀、半円足半径 R を含む）
- `get_M.hpp` — 4×4 慣性行列 $M(q)$（半円足対応）
- `get_h.hpp` — 非線形項 $h(q, \dot{q})$
- `get_N.hpp` — 拘束ヤコビ行列と摩擦項
- `dynamics.hpp` — 立脚相の ODE 右辺、衝突検知
- `change.hpp` — 衝突方程式（滑り対応）
- `main.cpp` — メインループ
- `analyze.py` — 可視化（グラフ表示・アニメーション）
- `build_and_run.ps1` — ビルド＋実行＋可視化をまとめた PowerShell スクリプト

## 出力ファイル

- `result.csv` — 状態時系列
- `energy.csv` — 力学的エネルギー
- `lambda.csv` / `lambda_theory.csv` — 衝突時の未定乗数（数値値と理論値）
- `period.csv` — 各歩の周期と歩幅

## 注意点

データ量が多いため、初回実行前にディスク容量をご確認ください。`data.zip` は過去の参考結果を圧縮したものです。

詳細は [../docs/ja/03_passive_semicircular.md](../docs/ja/03_passive_semicircular.md) を参照してください。
