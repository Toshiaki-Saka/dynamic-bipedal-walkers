# 1_Rimless — リムレスホイールの受動歩行

下り斜面を重力だけで転がり落ちる8脚リムレスホイールの受動歩行を C++ で実装したものです。

- **対応論文**: 浅野文彦 (2013), 日本ロボット学会誌 31(4): 435-445
- **詳細解説**: [../docs/ja/01_rimless.md](../docs/ja/01_rimless.md)

## クイックスタート

```bash
cmake -S . -B build
cmake --build build
./build/rimless_wheel
python3 visualize.py
```

## 主要ファイル

- `parameter.hpp` — 物理パラメータ、状態定義
- `dynamics.hpp` — 慣性行列、バイアス項、立脚相の ODE 右辺、衝突検知
- `change_leg.hpp` — 衝突方程式と脚の入れ替え
- `main.cpp` — メインループ（数値積分＋衝突処理）
- `visualize.py`, `createFigure.m`, `createAnimation.m` — 可視化

詳細は [../docs/ja/01_rimless.md](../docs/ja/01_rimless.md) を参照してください。
