[English](README.en.md) | **日本語**

# 9_Running_3D — 3次元の走行

モデル8（[`8_Underactuated_Knee_Running`](../8_Underactuated_Knee_Running/)）を3次元に拡張したシミュレーションです。左右のバランスと、体のねじれ・横への傾きを含みます。既定の速度は 3.0 m/s です。

- **対応論文**: なし（本リポジトリ独自の拡張。着地位置による速度調整は Raibert (1986) の考え方に基づく）
- **モデル8からの変更点**: 股関節を3軸で駆動し、足裏を球面とした。脚の長さ・質量・足の半径は同じ
- **詳細解説**: [../docs/ja/09_running_3d.md](../docs/ja/09_running_3d.md)

![3次元の走行](../docs/figures/running3d_views.png)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/biped_runner_3d
python3 analyze.py
```

## オプション

| オプション | 意味 | 既定値 |
|---|---|---|
| `--speed V` | 目標速度 [m/s]（2.5〜3.1） | 3.0 |
| `--v0 V` | 出発時の速度 [m/s] | 目標速度と同じ |
| `--steps N` | 歩数 | 20 |
| `--arm A` | 腕の振幅 [rad]。正: 同じ側の脚と逆向き、負: 同じ向き、0: 固定 | 約 0.38 |
| `--push J` | 横から押す強さ [N·s]。正: 左へ、負: 右へ | 0 |
| `--push-step N` | 押す時点（この歩の離地） | 8 |
| `--quiet` | 1歩ごとの表を出さない | — |

目標 3.0 m/s のとき、左右どちらへ 9 N·s で押しても走り続けられます。つまずき・転倒を検出すると終了コード 1 を返します。

## 主要ファイル

- `parameter.hpp` — 機体パラメータ、状態、歩容パラメータの型
- `gait_table.hpp` — 歩容パラメータの値
- `body.hpp` — 3次元の運動学、慣性行列、拘束、重心、角運動量、エネルギー
- `gait.hpp` — 制御する量と目標軌道
- `dynamics.hpp` — 運動方程式と制御則
- `change.hpp` — 着地の衝突と左右の入れ替え
- `simulation.hpp` — 相の切り替え、着地・離地の検出、失敗判定
- `main.cpp` — コマンドラインと CSV 出力
- `analyze.py` — 可視化（`--save DIR` で画像、`--gif` で GIF も保存）
