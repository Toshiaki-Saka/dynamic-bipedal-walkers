[English](README.en.md) | **日本語**

# 8_Underactuated_Knee_Running — 2脚ロボットの走行

モデル7（[`7_Underactuated_Knee_ArmSwing`](../7_Underactuated_Knee_ArmSwing/)）の機体をもとに、両足が床から離れる飛行期を持つ走行を行うシミュレーションです。既定の速度は 3.0 m/s（時速 10.8 km）です。

- **対応論文**: なし（本リポジトリ独自の拡張。脚のばねは Blickhan (1989)、着地位置による速度調整は Raibert (1986) の考え方に基づく）
- **機体の変更点**: 足の円弧の半径を 0.5 m から 0.15 m に変更（元の足では脚が縮まず、走れないため）
- **詳細解説**: [../docs/ja/08_running.md](../docs/ja/08_running.md)

![走行](../docs/figures/running_strobe.png)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/biped_runner
python3 analyze.py
```

## オプション

| オプション | 意味 | 既定値 |
|---|---|---|
| `--speed V` | 目標速度 [m/s]（2.5〜3.5） | 3.0 |
| `--v0 V` | 出発時の速度 [m/s] | 目標速度と同じ |
| `--steps N` | 歩数 | 20 |
| `--arm A` | 腕の振幅 [rad]。正: 同じ側の脚と逆向き、負: 同じ向き、0: 固定 | 速度に応じた値（約 0.27） |
| `--quiet` | 1歩ごとの表を出さない | — |

目標 3.0 m/s のとき、出発時の速度は 2.0〜4.0 m/s で走り続けられます。つまずき・転倒を検出すると終了コード 1 を返します。

## 主要ファイル

- `parameter.hpp` — 機体パラメータ、状態、歩容パラメータの型
- `gait_table.hpp` — 歩容パラメータの値
- `body.hpp` / `jacobians.hpp` — 慣性行列、重心、エネルギー、拘束
- `gait.hpp` — 運動学と目標軌道
- `dynamics.hpp` — 運動方程式と制御則
- `change.hpp` — 着地の衝突と左右の入れ替え
- `simulation.hpp` — 相の切り替え、着地・離地の検出、失敗判定
- `main.cpp` — コマンドラインと CSV 出力
- `analyze.py` — 可視化（`--save DIR` で画像、`--gif` で GIF も保存）
