[English](README.en.md) | **日本語**

# 6_Underactuated_Knee_Stairs — 膝関節を持つ劣駆動2脚ロボットの階段昇段

モデル5（[`5_Underactuated_Knee`](../5_Underactuated_Knee/)）の機体で階段を上るシミュレーションです。平地を数歩歩き、階段を上り、最上段の平地を歩きます。

- **対応論文**: なし（本リポジトリ独自の拡張。機体・衝突モデル・3つの制御相は大島 (2013) に基づく）
- **詳細解説**: [../docs/ja/06_stair_climbing.md](../docs/ja/06_stair_climbing.md)

![階段昇段](../docs/figures/stairs_strobe.png)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/stair_walker
python3 analyze.py
```

## オプション

| オプション | 意味 | 既定値 |
|---|---|---|
| `--rise H` | 蹴上げ [m] | 0.10 |
| `--tread D` | 踏面 [m] | 0.50 |
| `--steps N` | 段数 | 6 |
| `--approach N` | 階段前の平地の歩数（2以上） | 2 |
| `--exit N` | 最上段に着いた後の歩数 | 3 |
| `--quiet` | 1歩ごとの表を出さない | — |

既定の歩容で上れるのは、踏面 0.50 m のとき蹴上げ 0.07〜0.11 m です。つまずき・転倒を検出すると終了コード 1 を返します。

## 主要ファイル

- `parameter.hpp` — 機体パラメータ（モデル5と同一）、足の長さ、膝の可動域
- `gait_table.hpp` — 既定の階段と歩容パラメータ
- `terrain.hpp` — 階段の形状
- `gait.hpp` — 運動学、足の位置の計画、目標軌道
- `dynamics.hpp` — 運動方程式と制御則
- `change_stairs.hpp` — 衝突方程式と脚の入れ替え
- `simulation.hpp` — 相の切り替え、接地検出、つまずき・転倒の判定
- `get_M.hpp` / `get_h.hpp` / `jacobians.hpp` — モデル5と同一
- `main.cpp` — コマンドラインと CSV 出力
- `analyze.py` — 可視化（`--save DIR` で画像、`--gif` で GIF も保存）

## 出力ファイル

`result.csv`（状態）、`input.csv`（トルク）、`lambda.csv`（床反力）、`phase.csv`（制御相・クリアランス・エネルギー）、`steps.csv`（1歩ごとの要約）、`terrain.csv`（階段の形状）
