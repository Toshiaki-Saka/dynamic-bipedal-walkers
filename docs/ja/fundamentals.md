# 基礎理論 — ロボット制御とマルチボディダイナミクス

本ドキュメントは、本リポジトリで扱う二足歩行ロボットの理論的基盤を解説するものです。  
資料は浅野文彦研究室（JAIST）での講義資料「運動方程式について」（2020-01-02）および「大学院修士課程における研究成果報告」をもとにまとめています。

---

## 1. マルチボディダイナミクスとは

**マルチボディダイナミクス（Multi-Body Dynamics; MBD）** とは、複数の剛体（ボディ）で構成される機械システムに対して、各剛体の質量特性値・ジョイント拘束・強制運動・荷重を入力し、機構の時間応答（位置・速度・加速度・関節反力）を計算する学問です。

二重剛体振り子を例にとると、「天井と2つの剛体が2つのヒンジで結合されたシステム」において：

- 時間と共に振り子の位置・速度がどう変化するか
- 2箇所のヒンジにどのような力がかかるか

をMBDにより解析できます。

### MBD解析の一般的手順

1. 各剛体の特性（質量 $`m`$、重心位置、慣性テンソル）を定義する
2. 剛体間の作用条件（力・拘束条件）を定義する
3. ラグランジュ方程式などに基づいて運動方程式を機械的に生成する
4. ODEソルバー（MATLAB の `ode45` 等）を用いて数値的に積分する

本リポジトリが扱う二足歩行ロボットはすべてこの枠組みで記述されています。

---

## 2. 一般化座標

系の状態を記述するために選んだ独立な変数の組を **一般化座標（generalized coordinates）** と呼びます。コンパス型2脚ロボットでは

$$
q = \begin{bmatrix} x & z & \theta_1 & \theta_2 \end{bmatrix}^\top
$$

が典型的な選択です。ここで $`(x, z)`$ は支持脚先端位置、$`\theta_1`$ は支持脚の絶対角、$`\theta_2`$ は遊脚の絶対角です。

一般化座標を選ぶ際の原則：

- **独立性**：冗長な変数を含まない
- **完全性**：系の全自由度を記述できる
- **便利さ**：拘束条件が簡単に表現できる

各質量の直交座標位置（重心座標）を一般化座標で表すと、運動エネルギー $`T`$ と位置エネルギー $`U`$ を $`q`$ と $`\dot{q}`$ の式として書き下せます。

---

## 3. ニュートンの運動方程式

物理学の基本法則として、質量 $`m`$ の物体に力 $`F`$ が作用するとき

$$
F = ma = m\ddot{x}
$$

が成り立ちます（ニュートンの第二法則）。ここで $`\ddot{x}`$ は加速度（位置の2階時間微分）です。

### 位置・速度・加速度の関係

$$
\text{位置} \ x(t) \xrightarrow{\text{微分}} \text{速度} \ \dot{x}(t) = \frac{dx}{dt} \xrightarrow{\text{微分}} \text{加速度} \ \ddot{x}(t) = \frac{d^2x}{dt^2}
$$

加速度を時間積分すると速度が、速度を時間積分すると位置が得られます。

ニュートンの方程式はそのまま二足歩行の並進運動に使えますが、**回転運動・重力成分・関節拘束を体系的に扱う**ためには次節のラグランジュ方程式が強力です。

---

## 4. ラグランジュ方程式

### 4.1 定義

ラグランジアン $`L = T - U`$（運動エネルギー − 位置エネルギー）を用いると、一般化座標 $`q_i`$ に関するラグランジュ方程式は

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_i} - \frac{\partial L}{\partial q_i} = \tau_i
$$

と書けます。$`\tau_i`$ は一般化座標 $`q_i`$ に共役な一般化力（関節トルクや外力の成分）です。

### 4.2 ニュートンとの等価性

ラグランジュ方程式はニュートンの運動方程式と数学的に等価です。利点は：

- **2階微分を直接求めなくてよい**（エネルギーの偏微分だけで済む）
- 回転・並進を統一的に扱える
- 拘束条件を系統的に導入できる

### 4.3 二重振り子への適用 — 完全導出

2リンク（二重振り子）の運動方程式を、各リンクの重心座標 → 速度 → ラグランジアン → ラグランジュ方程式への代入という流れで導出します。対象とするモデルは次の図のとおりです。

![2リンク（二重振り子）モデルの各パラメータ（リンク長 r・l、質量 m、角度 θ、重力 g）](../figures/lagrange_two_link.png)

#### 4.3.1 モデルの設定

鉛直平面内の二重振り子を考えます。

```
 O (固定端)
 |
 | l₁, m₁
 |
 P₁ (関節)
 |
 | l₂, m₂
 |
 P₂ (先端)
```

**パラメータ**：

| 記号 | 意味 |
|------|------|
| $`l_1,\ l_2`$ | リンク1、2の長さ |
| $`m_1,\ m_2`$ | リンク1、2の先端に集中した質点質量 |
| $`q_1,\ q_2`$ | 鉛直下向きからの各リンクの角度（右回り正） |
| $`g`$ | 重力加速度 |

**一般化座標**：$`q = (q_1,\ q_2)^\top`$

---

#### 4.3.2 ステップ1：各質点の位置

固定端 O を原点、$`x`$ 軸を水平右向き、$`y`$ 軸を鉛直上向きとします。

**質点 $`m_1`$（リンク1先端 $`P_1`$）の位置**：

$$
x_1 = l_1 \sin q_1, \qquad y_1 = -l_1 \cos q_1
$$

**質点 $`m_2`$（リンク2先端 $`P_2`$）の位置**：

$$
x_2 = l_1 \sin q_1 + l_2 \sin q_2, \qquad y_2 = -l_1 \cos q_1 - l_2 \cos q_2
$$

---

#### 4.3.3 ステップ2：各質点の速度

位置を時間微分します。

**質点 $`m_1`$ の速度**：

$$
\dot{x}_1 = l_1 \dot{q}_1 \cos q_1, \qquad \dot{y}_1 = l_1 \dot{q}_1 \sin q_1
$$

速さの二乗：

$$
v_1^2 = \dot{x}_1^2 + \dot{y}_1^2 = l_1^2 \dot{q}_1^2
$$

**質点 $`m_2`$ の速度**：

$$
\dot{x}_2 = l_1 \dot{q}_1 \cos q_1 + l_2 \dot{q}_2 \cos q_2
$$

$$
\dot{y}_2 = l_1 \dot{q}_1 \sin q_1 + l_2 \dot{q}_2 \sin q_2
$$

速さの二乗（加法定理 $`\cos A \cos B + \sin A \sin B = \cos(A - B)`$ を利用）：

$$
v_2^2 = \dot{x}_2^2 + \dot{y}_2^2 = l_1^2 \dot{q}_1^2 + l_2^2 \dot{q}_2^2 + 2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)
$$

---

#### 4.3.4 ステップ3：運動エネルギー $`T`$

$$
T = \frac{1}{2} m_1 v_1^2 + \frac{1}{2} m_2 v_2^2
$$

それぞれを代入して展開します。

$$
T = \frac{1}{2} m_1 l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 \Bigl(l_1^2 \dot{q}_1^2 + l_2^2 \dot{q}_2^2 + 2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)\Bigr)
$$

整理すると：

$$
T = \frac{1}{2}(m_1 + m_2) l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 l_2^2 \dot{q}_2^2 + m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2)
$$

---

#### 4.3.5 ステップ4：ポテンシャルエネルギー $`U`$

基準高さを固定端 O とすると：

$$
U = m_1 g y_1 + m_2 g y_2 = -m_1 g l_1 \cos q_1 - m_2 g (l_1 \cos q_1 + l_2 \cos q_2)
$$

$$
U = -(m_1 + m_2)\thinspace  g\thinspace  l_1 \cos q_1 - m_2\thinspace  g\thinspace  l_2 \cos q_2
$$

---

#### 4.3.6 ステップ5：ラグランジアン

$$
L = T - U = \frac{1}{2}(m_1 + m_2) l_1^2 \dot{q}_1^2 + \frac{1}{2} m_2 l_2^2 \dot{q}_2^2 + m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \cos(q_1 - q_2) + (m_1 + m_2) g l_1 \cos q_1 + m_2 g l_2 \cos q_2
$$

---

#### 4.3.7 ステップ6：ラグランジュ方程式の適用

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_i} - \frac{\partial L}{\partial q_i} = \tau_i \qquad (i = 1, 2)
$$

**$`q_1`$ に関する各項**：

$$
\frac{\partial L}{\partial \dot{q}_1} = (m_1 + m_2) l_1^2 \dot{q}_1 + m_2 l_1 l_2 \dot{q}_2 \cos(q_1 - q_2)
$$

時間微分（$`\frac{d}{dt}\cos(q_1 - q_2) = -\sin(q_1 - q_2)(\dot{q}_1 - \dot{q}_2)`$ に注意）：

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_1} = (m_1 + m_2) l_1^2 \ddot{q}_1 + m_2 l_1 l_2 \ddot{q}_2 \cos(q_1 - q_2) - m_2 l_1 l_2 \dot{q}_2 (\dot{q}_1 - \dot{q}_2) \sin(q_1 - q_2)
$$

$$
\frac{\partial L}{\partial q_1} = -m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \sin(q_1 - q_2) - (m_1 + m_2) g l_1 \sin q_1
$$

速度依存項をまとめます（$`\sin(q_1-q_2)`$ で括り出す）：

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_1} - \frac{\partial L}{\partial q_1} \ni -m_2 l_1 l_2 \sin(q_1 - q_2)\bigl[\dot{q}_2(\dot{q}_1 - \dot{q}_2) - \dot{q}_1 \dot{q}_2\bigr] = m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_2^2
$$

**$`q_1`$ の運動方程式**：

$$
(m_1 + m_2) l_1^2\thinspace  \ddot{q}_1 + m_2 l_1 l_2 \cos(q_1 - q_2)\thinspace  \ddot{q}_2 + m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_2^2 + (m_1 + m_2) g l_1 \sin q_1 = \tau_1 \qquad (A)
$$

---

**$`q_2`$ に関する各項**：

$$
\frac{\partial L}{\partial \dot{q}_2} = m_2 l_2^2 \dot{q}_2 + m_2 l_1 l_2 \dot{q}_1 \cos(q_1 - q_2)
$$

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_2} = m_2 l_2^2 \ddot{q}_2 + m_2 l_1 l_2 \ddot{q}_1 \cos(q_1 - q_2) - m_2 l_1 l_2 \dot{q}_1 (\dot{q}_1 - \dot{q}_2) \sin(q_1 - q_2)
$$

$$
\frac{\partial L}{\partial q_2} = m_2 l_1 l_2 \dot{q}_1 \dot{q}_2 \sin(q_1 - q_2) - m_2 g l_2 \sin q_2
$$

速度依存項をまとめます：

$$
\frac{d}{dt}\frac{\partial L}{\partial \dot{q}_2} - \frac{\partial L}{\partial q_2} \ni -m_2 l_1 l_2 \sin(q_1 - q_2)\bigl[\dot{q}_1(\dot{q}_1 - \dot{q}_2) + \dot{q}_1 \dot{q}_2\bigr] = -m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_1^2
$$

**$`q_2`$ の運動方程式**：

$$
m_2 l_1 l_2 \cos(q_1 - q_2)\thinspace  \ddot{q}_1 + m_2 l_2^2\thinspace  \ddot{q}_2 - m_2 l_1 l_2 \sin(q_1 - q_2)\thinspace  \dot{q}_1^2 + m_2 g l_2 \sin q_2 = \tau_2 \qquad (B)
$$

---

#### 4.3.8 ステップ7：行列形式 $`M(q)\ddot{q} + h(q,\dot{q}) = \tau`$

(A)(B) を行列でまとめると：

$$
\underbrace{ \begin{bmatrix} (m_1+m_2)\thinspace l_1^2 & m_2\thinspace l_1 l_2 \cos(q_1-q_2)  \cr m_2\thinspace l_1 l_2 \cos(q_1-q_2) & m_2\thinspace l_2^2 \end{bmatrix} }_{M(q)} \begin{bmatrix} \ddot{q}_1  \cr  \ddot{q}_2 \end{bmatrix} + \underbrace{ \begin{bmatrix} m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_2^2 + (m_1+m_2)\thinspace g\thinspace l_1 \sin q_1  \cr -m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_1^2 + m_2\thinspace g\thinspace l_2 \sin q_2 \end{bmatrix} }_{h(q,\dot{q})} = \begin{bmatrix} \tau_1  \cr  \tau_2 \end{bmatrix}
$$

**慣性行列 $`M(q)`$（対称正定値）の各成分**：

$$
M_{11} = (m_1 + m_2)\thinspace l_1^2, \quad M_{22} = m_2\thinspace l_2^2, \quad M_{12} = M_{21} = m_2\thinspace l_1 l_2 \cos(q_1 - q_2)
$$

$`M_{12}`$ は姿勢 $`q_1 - q_2`$ に依存するため、2リンク間の慣性結合の強さが姿勢によって変化します。

**非線形項 $`h(q,\dot{q})`$ の各成分**：

$$
h_1 = m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_2^2 + (m_1+m_2)\thinspace g\thinspace l_1 \sin q_1
$$

$$
h_2 = -m_2\thinspace l_1 l_2 \sin(q_1-q_2)\thinspace \dot{q}_1^2 + m_2\thinspace g\thinspace l_2 \sin q_2
$$

$`h`$ の第1項（$`\propto \dot{q}_j^2`$）が**遠心力項**、第2項（$`\propto g \sin q_i`$）が**重力項**です。受動歩行では $`\tau_1 = \tau_2 = 0`$ として数値積分します。

> **実用上の注意**：多リンク・複数質量のロボットモデルでは三角関数の積と連鎖律が複雑に絡み合うため、手計算は非現実的です。Mathematica・SymPy などのシンボリック計算ツールで $`M(q)`$ と $`h(q,\dot{q})`$ を自動生成し、C++ コードに変換するのが標準的な手法です。

### 4.4 二足歩行ロボットへの適用

コンパス型2脚ロボットでは、一般化座標を $`q = (x, z, \theta_1, \theta_2)^\top`$ と定義し、各リンクの重心座標を $`q`$ で書き下します。ラグランジュ方程式から得られる運動方程式を**標準形**にまとめると次節のようになります。

---

## 5. 運動方程式の標準形

マルチリンク系（ロボット）の運動方程式は一般に次の標準形で表されます：

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = S\thinspace u + J(q)^\top \lambda
$$

各項の意味：

| 項 | 名称 | 内容 |
|----|------|------|
| $`M(q)`$ | 慣性行列 | 質量・慣性を表す対称正定値行列 |
| $`h(q,\dot{q})`$ | 非線形項 | コリオリ力・遠心力・重力をまとめたベクトル |
| $`S\thinspace u`$ | 制御入力項 | $`S`$ が入力選択行列、$`u`$ が制御トルクベクトル |
| $`J^\top\lambda`$ | 拘束力項 | ホロノミック拘束力（床反力など） |

受動歩行（駆動なし）では $`S\thinspace u = 0`$。

---

## 6. ホロノミック拘束とラグランジュ未定乗数法

### 6.1 ホロノミック拘束とは

拘束条件が位置（と時間）のみで表せる場合を **ホロノミック拘束** といいます。

例：支持脚先端が床面に固定されている（滑らない）とき、$`z = \text{const}`$ → $`\dot{z} = 0`$ であり、速度拘束条件は

$$
J(q)\thinspace \dot{q} = 0
$$

と表せます（$`J`$ はヤコビ行列）。

### 6.2 非ホロノミック拘束

拘束条件が速度を含み、積分できない場合を **非ホロノミック拘束** といいます。接地点が斜面に沿って**滑る**場合（坂 2015 の研究）はこの扱いが必要になります。

### 6.3 ラグランジュ未定乗数法

ホロノミック拘束 $`J(q)\dot{q} = 0`$ を運動方程式に組み込むには、ラグランジュ未定乗数 $`\lambda`$ を導入します：

$$
M(q)\thinspace \ddot{q} + h(q,\dot{q}) = J^\top\lambda
$$

$$
J(q)\thinspace \ddot{q} = -\dot{J}(q,\dot{q})\thinspace \dot{q}
$$

この連立方程式から $`\lambda`$ を消去すると

$$
\lambda = \bigl(J M^{-1} J^\top\bigr)^{-1}\bigl(J M^{-1} h + \dot{J}\thinspace \dot{q}\bigr)
$$

$`\lambda`$ は床反力（法線方向）に相当し、$`\lambda > 0`$ であれば床が脚を支えている（浮上していない）ことを意味します。$`\lambda < 0`$ となれば脚は床面から浮き上がると判定できます。

---

## 7. 衝突方程式

受動歩行では、遊脚が地面に衝突する瞬間に速度が不連続に変化します。この瞬間を **非弾性衝突（inelastic impact）** としてモデル化します。

### 7.1 非弾性衝突モデル

衝突前後の運動量保存（力積）から次の方程式が成り立ちます：

$$
M(q)\thinspace \dot{q}^{+} = M(q)\thinspace \dot{q}^{-} + J_I(q)^\top \lambda_I \qquad (\text{衝突方程式})
$$

$$
J_I(q)\thinspace \dot{q}^{+} = 0 \qquad (\text{衝突後速度拘束})
$$

ここで上付き文字 $`^-`$ と $`^+`$ はそれぞれ衝突直前・直後を表します。

連立して $`\lambda_I`$ と $`\dot{q}^+`$ を解くと：

$$
\lambda_I = -\bigl(J_I M^{-1} J_I^\top\bigr)^{-1} J_I\thinspace \dot{q}^{-}
$$

$$
\dot{q}^{+} = \Bigl(I - M^{-1} J_I^\top \bigl(J_I M^{-1} J_I^\top\bigr)^{-1} J_I\Bigr)\thinspace \dot{q}^{-}
$$

### 7.2 衝突後の位置更新

衝突と同時に支持脚と遊脚を入れ替えます（脚長 $`l`$、斜面角 $`\phi`$）：

$$
q^+ = \begin{bmatrix} x^- + l\sin\theta_1^- - l\sin\theta_2^-  \cr z^- + l\cos\theta_1^- - l\cos\theta_2^-  \cr \theta_2^-  \cr \theta_1^- \end{bmatrix}
$$

### 7.3 衝突検知

遊脚先端の床面接触条件として、関数

$$
f(\theta_1, \theta_2) := \theta_1 + \theta_2 - 2\phi
$$

が負の方向からゼロクロスする（かつ $`\dot{f} > 0`$）瞬間に衝突と判定します（$`\phi`$ は斜面角）。

---

## 8. 微分方程式の解法

導出した運動方程式（微分方程式）を解く方法は主に4つあります。ここでは**単振動**

$$
m\ddot{x} + kx = 0, \qquad \omega_n = \sqrt{\frac{k}{m}} \qquad (\text{単振動})
$$

を共通の例として、各手法を詳細に説明します。初期条件は $`x(0) = a`$、$`\dot{x}(0) = 0`$（初速度ゼロ）とします。

---

### 8.1 求積法

**ポイント**：式を**変数分離**して定積分可能な形に変形し、直接積分で解を得ます。ここで扱う単振動系（質量 $`m`$・ばね定数 $`k`$）のモデルは次の図のとおりです。

![単振動系のモデル（質量 m とばね定数 k、変位 x）](../figures/quadrature_shm.png)

#### ステップ1：1階ODE系への置換

$`p = \dot{x}`$ と置くと、連鎖律より

$$
\ddot{x} = \frac{dp}{dt} = \frac{dp}{dx}\frac{dx}{dt} = p\frac{dp}{dx}
$$

単振動の方程式 $`\ddot{x} + \omega_n^2 x = 0`$ に代入すると：

$$
p\thinspace \frac{dp}{dx} + \omega_n^2 x = 0
$$

#### ステップ2：$`p`$–$`x`$ 関係の積分

両辺を変数分離して積分します：

$$
p\thinspace dp = -\omega_n^2 x\thinspace dx \quad\Longrightarrow\quad \frac{p^2}{2} = -\frac{\omega_n^2 x^2}{2} + C_1
$$

初期条件 $`x(0)=a`$、$`p(0)=0`$ を代入すると $`C_1 = \dfrac{\omega_n^2 a^2}{2}`$、したがって

$$
p^2 = \omega_n^2\bigl(a^2 - x^2\bigr) \quad\Longrightarrow\quad \frac{dx}{dt} = -\omega_n\sqrt{a^2 - x^2}
$$

（マイナス符号は $`x`$ が $`a`$ から減少し始めることに対応します。）

#### ステップ3：$`x`$–$`t`$ 関係の積分

変数分離してさらに積分します：

$$
\frac{dx}{\sqrt{a^2 - x^2}} = -\omega_n\thinspace dt
$$

$`x = a\sin\varphi`$ と置換すると $`dx = a\cos\varphi\thinspace d\varphi`$、$`\sqrt{a^2-x^2} = a\cos\varphi`$ なので

$$
d\varphi = -\omega_n\thinspace dt \quad\Longrightarrow\quad \varphi = -\omega_n t + C_2
$$

初期条件 $`x(0)=a`$ より $`\sin\varphi(0)=1`$、すなわち $`C_2 = \dfrac{\pi}{2}`$。

#### 解（求積法）

$$
\boxed{x(t) = a\sin\negthinspace \left(-\omega_n t + \frac{\pi}{2}\right) = a\cos\omega_n t}
$$

---

### 8.2 級数展開法

**ポイント**：解を**べき級数**に展開できると仮定し、方程式に代入して係数を逐次決定します。

#### ステップ1：べき級数の仮定

$$
x(t) = \sum_{n=0}^{\infty} a_n\thinspace t^n = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + \cdots
$$

2階微分は

$$
\ddot{x}(t) = \sum_{n=2}^{\infty} n(n-1)\thinspace a_n\thinspace t^{n-2} = 2a_2 + 6a_3 t + 12a_4 t^2 + \cdots
$$

#### ステップ2：方程式への代入

$`\ddot{x} + \omega_n^2 x = 0`$ に代入し、指数を揃えます（第1和で $`m = n-2`$ と置換）：

$$
\sum_{m=0}^{\infty}\bigl[(m+2)(m+1)\thinspace a_{m+2} + \omega_n^2\thinspace a_m\bigr]\thinspace t^m = 0
$$

すべての $`t^m`$ の係数がゼロであるから、漸化式：

$$
a_{m+2} = -\frac{\omega_n^2}{(m+2)(m+1)}\thinspace a_m
$$

#### ステップ3：係数の決定

初期条件より $`a_0 = x(0) = a`$、$`a_1 = \dot{x}(0) = 0`$。  
$`a_1 = 0`$ のため奇数次の係数はすべてゼロ（$`a_1 = a_3 = a_5 = \cdots = 0`$）。  
偶数次の係数を逐次計算します：

$$
a_2 = -\frac{\omega_n^2}{2}\thinspace a, \quad a_4 = \frac{\omega_n^4}{24}\thinspace a, \quad a_6 = -\frac{\omega_n^6}{720}\thinspace a, \quad \ldots
$$

一般項：

$$
a_{2k} = \frac{(-1)^k\thinspace \omega_n^{2k}}{(2k)!}\thinspace a
$$

#### ステップ4：Taylor 展開との対応

べき級数の式に代入すると：

$$
x(t) = a\sum_{k=0}^{\infty} \frac{(-1)^k}{(2k)!}\thinspace (\omega_n t)^{2k}
$$

これは $`\cos`$ の Taylor 展開と一致します。

#### 解（級数展開法）

$$
\boxed{x(t) = a\cos\omega_n t}
$$

> **フーリエ展開との関係**：フーリエ級数・フーリエ変換も原理的に同じ枠組みです。フーリエ変換はフーリエ級数で表現した関数を**周波数領域**で表現したものです。

---

### 8.3 演算子法（ラプラス変換）

**ポイント**：時間領域の微分方程式を**ラプラス変換**で代数方程式に変換してから解き、逆変換で時間解を得ます。

#### ラプラス変換の基本公式

$$
\mathcal{L}\bigl\lbrace \dot{f}(t)\bigr\rbrace  = s\thinspace F(s) - f(0)
$$

$$
\mathcal{L}\bigl\lbrace \ddot{f}(t)\bigr\rbrace  = s^2\thinspace F(s) - s\thinspace f(0) - \dot{f}(0)
$$

$$
\mathcal{L}\bigl\lbrace \cos\omega t\bigr\rbrace  = \frac{s}{s^2 + \omega^2}
$$

#### ステップ1：ラプラス変換の適用

$`\ddot{x} + \omega_n^2 x = 0`$ の両辺をラプラス変換し、$`X(s) = \mathcal{L}\lbrace x(t)\rbrace `$ とします。  
初期条件 $`x(0)=a`$、$`\dot{x}(0)=0`$ を代入すると：

$$
\bigl[s^2 X(s) - sa - 0\bigr] + \omega_n^2\thinspace X(s) = 0
$$

$$
(s^2 + \omega_n^2)\thinspace X(s) = sa
$$

$$
X(s) = \frac{as}{s^2 + \omega_n^2}
$$

微分方程式が **代数方程式** に変換されました。

#### ステップ2：逆ラプラス変換

標準公式 $`\mathcal{L}^{-1}\negthinspace \left\lbrace \dfrac{s}{s^2+\omega^2}\right\rbrace  = \cos\omega t`$ を用いて：

$$
x(t) = \mathcal{L}^{-1}\negthinspace \left\lbrace \frac{as}{s^2+\omega_n^2}\right\rbrace  = a\thinspace \mathcal{L}^{-1}\negthinspace \left\lbrace \frac{s}{s^2+\omega_n^2}\right\rbrace 
$$

#### 解（演算子法）

$$
\boxed{x(t) = a\cos\omega_n t}
$$

> ラプラス変換は微分方程式を代数方程式として扱えるため、線形定係数系の計算が非常に楽になります。ただし非線形系への適用は限定的です。

---

### 8.4 数値解析（オイラー法・Runge-Kutta法）

複雑な非線形微分方程式は解析的に解けない場合が多く、数値積分を用います。

**前進オイラー法**（最も単純な例）：

$$
x(t + \tau) \approx x(t) + \tau\thinspace  f\bigl(t,\thinspace  x(t)\bigr)
$$

時間刻み $`\tau`$ が小さいほど精度は上がりますが計算コストも増えます。

本リポジトリで使用している **Dormand-Prince RK45** は4次・5次のルンゲ-クッタ法を組み合わせた適応ステップ制御で、MATLAB の `ode45` と同等のアルゴリズムです。

| ソルバー | 次数 | 特徴 |
|---------|------|------|
| オイラー法 | 1次 | 最も単純、誤差大 |
| RK4 | 4次 | 固定ステップ、広く使用 |
| RK45 (Dormand-Prince) | 4/5次 | 適応ステップ、精度と速度のバランスが良い |
| `ode23` | 2/3次 | 低精度・高速 |

---

## 9. リミットサイクル歩行と安定性

### 9.1 リミットサイクル

歩行ロボットの定常歩容は、位相平面上で閉じた軌道（**リミットサイクル**）を描きます。外乱が加わっても自然にこの軌道へ収束するとき、その歩容は **漸近安定** です。

### 9.2 ポアンカレ写像

1歩ごとの状態変化を記述する離散写像を **ポアンカレ写像（Poincaré map）** といいます：

$$
x_{i+1} = P(x_i)
$$

定常歩容は不動点 $`x^{\ast} = P(x^{\ast})`$ に対応します。この写像のヤコビアンの固有値の絶対値がすべて 1 未満ならば、定常歩容は漸近安定です。

### 9.3 状態誤差遷移関数

浅野（2013）の分析では、ポアンカレ写像を立脚相と衝突相の状態誤差遷移関数の積に分解しています：

$$
\Delta\dot{\theta}^+_{i+1} = \bar{Q}\thinspace \bar{R}\thinspace \Delta\dot{\theta}^+_i
$$

- $`\bar{R} = \cos\alpha`$：衝突相での状態誤差遷移係数
- $`\bar{Q}`$：立脚相での状態誤差遷移係数

$`|\bar{Q}\thinspace \bar{R}| < 1`$ ならば歩容は漸近安定です。受動リムレスホイールでは $`\bar{Q}\thinspace \bar{R} = \cos^2\alpha`$ が常に成り立ちます。

---

## 10. シミュレーションの構造（まとめ）

本リポジトリのすべてのモデルに共通するシミュレーションのループ構造は次のとおりです：

```
loop:
    1. ODE ソルバー（RK45）で運動方程式を数値積分
    2. 衝突検知条件 f(θ₁, θ₂) のゼロクロスを監視
    3. 衝突検知 → ODE 積分を停止
    4. 衝突方程式を解いて速度を更新
    5. 支持脚と遊脚を入れ替え（位置・速度の更新）
    6. 1 に戻る
```

床反力 $`\lambda`$ が負になれば「浮上」と判定して歩行不成立とします。動吸振器の変位が許容範囲を超えた場合も同様です。

---

## 参考文献

- **浅野文彦**「運動方程式について」講義資料，JAIST，2020年1月2日
- **坂利昭**「大学院修士課程における研究成果報告」，JAIST，2015年
- T. McGeer: "Passive dynamic walking," *Int. J. Robotics Research*, 9(2), 62-82, 1990.
- A. Goswami, B. Thuilot, B. Espiau: "A study of the passive gait of a compass-like biped robot," *Int. J. Robotics Research*, 17(12), 1282-1301, 1998.

---

**次のステップ**: 各研究モデルの詳細は [`01_rimless.md`](01_rimless.md)（リムレスホイール）、[`02_passive_pointfoot.md`](02_passive_pointfoot.md)（コンパス型受動歩行・点接触）等をご参照ください。
