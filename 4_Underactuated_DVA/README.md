# 4_Underactuated_DVA — 動吸振器を持つ劣駆動2脚ロボットの動歩行

各脚に動吸振器（質量・バネ・ダンパ）を持つ劣駆動2脚ロボットの動歩行を C++ で実装したものです。入出力線形化制御により分岐現象を抑制し、剛体脚の速度性能と粘弾性脚の不整地適応能力を両立します。

- **対応論文**: 阿久津行裕 (2014), JAIST 修士論文
- **詳細解説**: [../docs/ja/04_underactuated_dva.md](../docs/ja/04_underactuated_dva.md)

## クイックスタート

```bash
cmake -S . -B build
cmake --build build
./build/dva_semicircular
```

## ディレクトリ構成

ソースは `src/` 配下に整理されています。

- `src/parameters.hpp` — 物理パラメータ、制御ゲイン
- `src/dynamics.cpp` / `dynamics.hpp` — 動力学（慣性行列・バイアス項・バネダンパ項・衝突処理）
- `src/ode45.cpp` / `ode45.hpp` — Dormand-Prince RK45 適応ステップ積分器
- `src/main.cpp` — メインループ

## 注目すべき点

- 一般化座標は 6 次元: $[x, z, \theta_1, \theta_2, l_{w1}, l_{w2}]$
- 動吸振器のロック/解除をパラメータで切り替えられます
- 入出力線形化 → PD 制御の2段階で動吸振器を制御し、分岐現象を抑制
- 段差プロファイルを設定すれば不整地歩行も解析できます

詳細は [../docs/ja/04_underactuated_dva.md](../docs/ja/04_underactuated_dva.md) を参照してください。
