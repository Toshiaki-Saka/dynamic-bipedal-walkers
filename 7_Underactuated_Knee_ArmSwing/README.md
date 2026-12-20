[English](README.en.md) | **日本語**

# 7_Underactuated_Knee_ArmSwing — 上半身と腕振りを持つ劣駆動2脚ロボット

モデル5（[`5_Underactuated_Knee`](../5_Underactuated_Knee/)）の脚に胴体と2本の腕を加え、腕振りが歩行に何をもたらすかを調べるシミュレーションです。

- **対応論文**: なし（本リポジトリ独自の拡張。脚の機体と制御相は大島 (2013)、腕振りの効果の見方は Collins ら (2009) を参考）
- **詳細解説**: [../docs/ja/07_arm_swing.md](../docs/ja/07_arm_swing.md)

![腕振り歩行](../docs/figures/arm_strobe.png)

同じ歩容パラメータで腕を固定した場合と比べ、人と同じ向きに 0.30 rad 振ると、支持足に必要なねじりモーメントの最大値が約 31 % 減ります。歩行速度は変わらず、移動仕事率は 1.7 % 増えます。

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/arm_swing_walker
python3 analyze.py
```

## オプション

| オプション | 意味 | 既定値 |
|---|---|---|
| `--arm A` | 腕の振幅 [rad]。正: 同じ側の脚と逆向き、負: 同じ向き、0: 固定 | 0.30 |
| `--mu MU` | 床の摩擦係数（ねじり滑りの計算にだけ使用） | 0.6 |
| `--steps N` | 歩数 | 12 |
| `--fixed-gait` | 腕を固定して探索した歩容を使う | — |
| `--quiet` | 1歩ごとの表を出さない | — |
| `--sweep` | 振幅を −1〜1 rad で変えて `arm_sweep.csv` に書き出す | — |

つまずき・転倒を検出すると終了コード 1 を返します。

## 主要ファイル

- `parameter.hpp` — 機体パラメータ、状態、歩容パラメータの型
- `gait_table.hpp` — 歩容パラメータの値
- `body.hpp` — 慣性行列、重心、エネルギー、鉛直軸まわりのモーメント
- `jacobians.hpp` / `gait.hpp` — 拘束、運動学、目標軌道
- `dynamics.hpp` — 運動方程式と制御則
- `change.hpp` — 衝突方程式と左右の入れ替え
- `simulation.hpp` — 相の切り替え、接地検出、ねじり滑り、失敗判定
- `main.cpp` — コマンドラインと CSV 出力
- `analyze.py` — 可視化（`--save DIR` で画像、`--gif` で GIF も保存）
