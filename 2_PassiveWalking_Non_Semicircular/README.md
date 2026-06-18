# 2_PassiveWalking_Non_Semicircular — 点足コンパス型2脚ロボットの受動歩行

下り斜面を重力だけで歩く、点足コンパス型2脚ロボットの受動歩行を C++ で実装したものです。

- **対応論文**: 坂利昭 (2015), JAIST 修士論文（第2章）
- **詳細解説**: [../docs/ja/02_passive_pointfoot.md](../docs/ja/02_passive_pointfoot.md)

## クイックスタート

```bash
cmake -S . -B build
cmake --build build
./build/passive_walker
python3 visualize.py
```

MATLAB の `gui.m` では初期条件を対話的に変更してシミュレーションを試せます。

## 主要ファイル

- `parameter.hpp` — 物理パラメータ、状態定義
- `get_M.hpp` — 4×4 慣性行列 M(q)
- `get_h.hpp` — 非線形項 h(q, q̇)
- `get_N.hpp` — 速度拘束のヤコビ行列
- `dynamics.hpp` — 立脚相の ODE 右辺、衝突検知
- `change.hpp` — 衝突方程式と脚の入れ替え
- `main.cpp` — メインループ
- `visualize.py`, `animation.m`, `gui.m` — 可視化

## 出力ファイル

- `result.csv` — 状態時系列
- `energy.csv` — 力学的エネルギー
- `period.csv` — 各歩の周期と歩幅

詳細は [../docs/ja/02_passive_pointfoot.md](../docs/ja/02_passive_pointfoot.md) を参照してください。
