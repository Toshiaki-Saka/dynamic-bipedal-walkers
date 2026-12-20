[English](CHANGELOG.en.md) | **日本語**

# 変更履歴

本プロジェクトの主な変更は本ファイルに記録します。
バージョン番号は [Semantic Versioning](https://semver.org/lang/ja/) に従います。

## [Unreleased]

### 追加
- 初版公開に向けた準備
  - 5つの動力学モデル（リムレスホイール、点足/半円足コンパス型2脚の受動歩行、動吸振器/膝関節を持つ劣駆動2脚）の C++ 実装
  - Eigen による線形代数演算と Dormand-Prince RK45（適応ステップ）による数値積分
  - 各モデルの可視化スクリプト（Python）
  - 日本語ドキュメント一式（`docs/ja/`）
  - 英語ドキュメント一式（`docs/en/`）、および README・CONTRIBUTING・CHANGELOG・各モデル README の英語版（`*.en.md`）とソースコードコメントの英語化
  - Apache-2.0 ライセンスでの公開
- モデル6（`6_Underactuated_Knee_Stairs`）: モデル5の機体で階段を上るシミュレーション
- モデル7（`7_Underactuated_Knee_ArmSwing`）: モデル5の機体に胴体と両腕を加え、腕振りの寄与を調べるシミュレーション
- モデル8（`8_Underactuated_Knee_Running`）: モデル7の機体（足の円弧を小さくしたもの）による、飛行期を持つ走行のシミュレーション
- モデル9（`9_Running_3D`）: モデル8の3次元への拡張。着地位置による左右の安定化と、体のねじれ・傾きを含む
- モデル10（`10_Backflip_3D`）: モデル9の機体によるその場でのバク宙。平らな足裏と足首の駆動、踏み切り・抱え込み・着地の制御を含む
