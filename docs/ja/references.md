# 文献一覧

本リポジトリで参照している原著論文と関連資料の一覧です。本リポジトリのコードを研究で利用される場合は、該当するモデルの原著論文を引用してください。

---

## 原著論文（本リポジトリの理論的基盤）

### [1] 浅野文彦 (2013)

> **浅野 文彦**「受動・能動 Rimless Wheel の動的歩容に内在する安定原理とその有限整定歩容生成への応用」, *日本ロボット学会誌*, **31**(4), 435-445, 2013.
>
> DOI: <https://doi.org/10.7210/jrsj.31.435>
> JAIST Repository: <https://hdl.handle.net/10119/11545>
> PDF: [`papers/023_asano.pdf`](papers/023_asano.pdf)

**対応モデル**: モデル1（リムレスホイール）／[`docs/ja/01_rimless.md`](01_rimless.md)

**主な内容**: 8脚リムレスホイールの受動歩行に内在する漸近安定原理を、状態誤差の遷移関数として定式化。さらに足首トルクを加えた能動リムレスホイールについて、線形化モデルにおける有限整定（デッドビート）歩容生成の条件を導いている。胴体リンクを持つ劣駆動リムレスホイールへの拡張も論じられている。

---

### [2] 坂利昭 (2015)

> **坂 利昭**「支持脚接地点の滑り接触を考慮したコンパス型2脚ロボットの3自由度受動歩行」, JAIST 修士論文, 2015.
>
> JAIST Repository: <https://hdl.handle.net/10119/12924>
> PDF: [`papers/026,7_saka.pdf`](papers/026,7_saka.pdf)

**対応モデル**:
- モデル2（点足コンパス型）／[`docs/ja/02_passive_pointfoot.md`](02_passive_pointfoot.md)（第2章）
- モデル3（半円足・滑りあり）／[`docs/ja/03_passive_semicircular.md`](03_passive_semicircular.md)（第3-4章）

**主な内容**: 従来の受動歩行モデルが暗黙に置いてきた「支持脚の接地点は滑らない」という前提を外し、滑り接触を考慮した3自由度受動歩行モデルを提案。クーロン摩擦をモデルに取り込み、半円足の付加による歩行性能の向上を数値解析で示している。

---

### [3] 大島正嵩 (2013)

> **大島 正嵩**「両脚支持期を生成する劣駆動2脚ロボットの動歩行解析と転倒に関する考察」, JAIST 修士論文, 2013.
>
> JAIST Repository: <https://hdl.handle.net/10119/11305>
> PDF: [`papers/025_ohshima.pdf`](papers/025_ohshima.pdf)

**対応モデル**: モデル5（膝関節を持つ劣駆動2脚）／[`docs/ja/05_underactuated_knee.md`](05_underactuated_knee.md)

**主な内容**: 各脚に膝関節を持つ劣駆動2脚ロボットの動歩行を解析。従来は瞬間的とされてきた両脚支持期が有限の長さを持つことを示し、衝突時の未定乗数の符号で状態遷移を判定する手法を確立。自由関節・一定トルク・出力PD制御の3相を切り替える制御系設計を提案している。

---

### [4] 阿久津行裕 (2014)

> **阿久津 行裕**「脚部に動吸振器を持つ2脚ロボットの高速かつロバストな歩容生成に関する研究」, JAIST 修士論文, 2014.
>
> JAIST Repository: <https://hdl.handle.net/10119/12016>
> PDF: [`papers/024_akutsu.pdf`](papers/024_akutsu.pdf)

**対応モデル**: モデル4（動吸振器を持つ劣駆動2脚）／[`docs/ja/04_underactuated_dva.md`](04_underactuated_dva.md)

**主な内容**: 脚部に動吸振器（Dynamic Vibration Absorber, DVA）を組み込んだ劣駆動2脚ロボットを提案。剛体脚の速度性能と粘弾性脚の不整地適応能力の両立をめざし、入出力線形化による制御で分岐現象を抑え、段差乗り越え・連続不整地歩行への適応を解析している。

---

## 引用方法

本リポジトリのコードを研究で利用される場合は、**該当する原著論文に加えて**、本リポジトリも引用していただけると幸いです。BibTeX 形式と CFF 形式の引用情報は、リポジトリルートの [`CITATION.cff`](../../CITATION.cff) に記載しています。

GitHub のリポジトリページでは、右上の "Cite this repository" ボタンからも引用情報を取得できます。

---

## 関連する技術的背景

本リポジトリの実装で用いている主な技術要素は次のとおりです。

- **Eigen** — C++ 用の線形代数ライブラリ。<https://eigen.tuxfamily.org/>
- **Dormand-Prince 法（DOPRI5, RK45）** — 適応ステップ型の Runge-Kutta 法。MATLAB の `ode45` と同じ方式。
  Dormand, J. R., & Prince, P. J. (1980). "A family of embedded Runge-Kutta formulae". *Journal of Computational and Applied Mathematics*, **6**(1), 19-26.

これらは本リポジトリの理論的基盤ではなく、実装の道具として用いているものです。
