[English](README.en.md) | **日本語**

# 10_Backflip_3D — その場でのバク宙

モデル9（[`9_Running_3D`](../9_Running_3D/)）の機体で、立った姿勢からその場で後方宙返りを1回行い、両足で着地して立つまでのシミュレーションです。

- **対応論文**: なし（本リポジトリ独自の拡張。Boston Dynamics 社の Atlas のバク宙に着想を得たもので、同社の機体や制御の再現ではなく、同社とは関係ありません）
- **モデル9からの変更点**: 球面の足を平らな足裏に変え、足首を駆動する。脚の長さ・質量・胴体・腕は同じ
- **詳細解説**: [../docs/ja/10_backflip.md](../docs/ja/10_backflip.md)

![バク宙](../docs/figures/backflip_snapshots.png)

## クイックスタート

Windows (PowerShell):

```powershell
.\build_and_run.ps1 -Analyze   # ビルド → 実行 → analyze.py で可視化
```

Linux / macOS ほか:

```bash
cmake -S . -B build
cmake --build build
./build/biped_backflip
python3 analyze.py
```

## オプション

| オプション | 意味 | 既定値 |
|---|---|---|
| `--push-x J` | 離地の瞬間に前後へ押す強さ [N·s]。正: 前へ | 0 |
| `--push-y J` | 離地の瞬間に横へ押す強さ [N·s]。正: 左へ | 0 |
| `--twist W` | 離地の瞬間に体全体へ加えるヨー角速度 [rad/s] | 0 |
| `--floor H` | 着地する床の高さ [m] | 0 |
| `--time T` | 計算する時間 [s] | 3.5 |
| `--quiet` | 結果のまとめを出さない | — |

転倒などで失敗すると終了コード 1 を返します。

## 主要ファイル

- `parameter.hpp` — 機体パラメータ、状態、動作パラメータの型
- `motion.hpp` — 動作パラメータの値
- `body.hpp` — 3次元の運動学、慣性行列、接地の拘束、重心、角運動量、エネルギー
- `control.hpp` — 動作の段階、運動方程式、接地中と飛行中の制御
- `simulation.hpp` — 数値積分、離地・着地の検出、衝突、失敗判定
- `main.cpp` — コマンドラインと CSV 出力
- `analyze.py` — 可視化（`--save DIR` で画像、`--gif` で GIF も保存）
