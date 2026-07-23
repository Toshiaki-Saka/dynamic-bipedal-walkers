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
