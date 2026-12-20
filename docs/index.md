# Dynamic Bipedal Walkers — Documentation

Theory and C++ implementation notes for a series of passive / underactuated bipedal walking robot models (rimless wheel, compass biped, semicircular foot, dynamic vibration absorber, knee joint).

The documentation is available in two languages:

- **English** — see the *English* section in the navigation.
- **日本語** — ナビゲーションの *日本語* セクションを参照してください。

---

## English documentation

| Document | Contents |
|---|---|
| [Overview](en/00_overview.md) | Research lineage and where each model fits |
| [Fundamentals](en/fundamentals.md) | Multibody-dynamics fundamentals (Lagrange equations, impact theory) |
| [Model 1 — Rimless wheel](en/01_rimless.md) | Theory and implementation of the rimless wheel |
| [Model 2 — Point-foot compass biped](en/02_passive_pointfoot.md) | Point-foot passive walking |
| [Model 3 — Semicircular-foot compass biped](en/03_passive_semicircular.md) | Semicircular foot, with slip |
| [Model 4 — Dynamic vibration absorber](en/04_underactuated_dva.md) | Underactuated biped with a DVA |
| [Model 5 — Knee joint](en/05_underactuated_knee.md) | Underactuated biped with a knee |
| [Model 6 — Stair climbing](en/06_stair_climbing.md) | The robot of model 5 climbing stairs |
| [Model 7 — Torso and arm swing](en/07_arm_swing.md) | Model 5 with a torso and two arms |
| [Model 8 — Running](en/08_running.md) | Running with a flight phase |
| [Model 9 — Running in 3D](en/09_running_3d.md) | Lateral balance and body twist |
| [Model 10 — Backflip on the spot](en/10_backflip.md) | Takeoff, tuck and landing with flat feet |
| [Build and run](en/build_and_run.md) | Build and run details |
| [Extending](en/extending.md) | Guide to extending this code |
| [References](en/references.md) | Bibliography |

## 日本語ドキュメント

| ドキュメント | 内容 |
|---|---|
| [概要](ja/00_overview.md) | 研究の系譜と各モデルの位置づけ |
| [基礎理論](ja/fundamentals.md) | マルチボディダイナミクスの基礎（ラグランジュ方程式・衝突理論） |
| [モデル1 — リムレスホイール](ja/01_rimless.md) | リムレスホイールの理論と実装 |
| [モデル2 — 点足コンパス型](ja/02_passive_pointfoot.md) | 点足の受動歩行 |
| [モデル3 — 半円足コンパス型](ja/03_passive_semicircular.md) | 半円足・滑りあり |
| [モデル4 — 動吸振器](ja/04_underactuated_dva.md) | 動吸振器付き劣駆動二足 |
| [モデル5 — 膝関節](ja/05_underactuated_knee.md) | 膝付き劣駆動二足 |
| [モデル6 — 階段昇段](ja/06_stair_climbing.md) | モデル5の機体で階段を上る |
| [モデル7 — 上半身と腕振り](ja/07_arm_swing.md) | モデル5に胴体と両腕を追加 |
| [モデル8 — 走行](ja/08_running.md) | 飛行期を持つ走行 |
| [モデル9 — 3次元の走行](ja/09_running_3d.md) | 左右の安定と体のねじれ |
| [モデル10 — その場でのバク宙](ja/10_backflip.md) | 平らな足での踏み切り・抱え込み・着地 |
| [ビルドと実行](ja/build_and_run.md) | ビルド・実行の詳細 |
| [拡張](ja/extending.md) | コード拡張のガイド |
| [参考文献](ja/references.md) | 参考文献 |
