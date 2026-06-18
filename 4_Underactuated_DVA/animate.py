#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
DVA 半円足歩行ロボット アニメーション
=====================================

使い方（プロジェクトルートから）:
    python animate.py                          # output.csv で表示
    python animate.py --fps 60 --save walk.gif # GIF 保存
    python animate.py --save walk.mp4          # MP4 保存 (ffmpeg 要)

CSV 列マッピング (MATLAB state vector に対応):
    time
    result_01 = X   : スタンス足の半円中心 x
    result_02 = Z   : スタンス足の半円中心 z  (≈ 0)
    result_03 = Th1 : スタンス脚の傾き角 [rad]
    result_04 = Th2 : スウィング脚の傾き角 [rad]
    result_05 = Lw1 : スタンス脚 DVA 変位 [m]
    result_06 = Lw2 : スウィング脚 DVA 変位 [m]
    result_07..12   : 速度 (アニメーションでは未使用)

幾何学 (main.m アニメーションブロックと同一):
    スタンス足底  = (X - R·sin(Th1),   Z - R·cos(Th1))
    腰            = (X + (L-R)·sin(Th1), Z + (L-R)·cos(Th1))
    スウィング足首中心 = 腰 - (L-R)·(sin(Th2), cos(Th2))
    DVA 質量1     = スタンス足首 + (a-R+Lw1)·(sin(Th1), cos(Th1))
    DVA 質量2     = 腰 - (b-Lw2)·(sin(Th2), cos(Th2))
"""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib
import matplotlib.pyplot as plt
import matplotlib.animation as animation

# ── 物理パラメータ (parameter.m と同一) ──────────────────────────
L = 1.0
R = 0.178
a = 0.5
b = L - a   # 0.5

N_ARC = 80  # 半円を近似する点数


# ─────────────────────────────────────────────────────────────────
# ジオメトリ計算
# ─────────────────────────────────────────────────────────────────

def foot_arc_xy(cx: float, cy: float, theta_leg: float):
    """ローリング足の下半円弧 (X, Y 配列を返す)。"""
    t = np.linspace(np.pi - theta_leg, 2.0 * np.pi - theta_leg, N_ARC)
    return cx + R * np.cos(t), cy + R * np.sin(t)


def compute_frame(row: pd.Series) -> dict:
    X   = float(row["result_01"])
    Z   = float(row["result_02"])
    Th1 = float(row["result_03"])
    Th2 = float(row["result_04"])
    Lw1 = float(row["result_05"])
    Lw2 = float(row["result_06"])

    # 腰
    xh = X + (L - R) * np.sin(Th1)
    zh = Z + (L - R) * np.cos(Th1)

    # スタンス足底 (脚の描画エンドポイント)
    xf1 = X - R * np.sin(Th1)
    zf1 = Z - R * np.cos(Th1)

    # スウィング足首中心
    xc2 = xh - (L - R) * np.sin(Th2)
    zc2 = zh - (L - R) * np.cos(Th2)

    # スウィング足底
    xf2 = xc2 - R * np.sin(Th2)
    zf2 = zc2 - R * np.cos(Th2)

    # DVA 質量位置
    xw1 = X  + (a - R + Lw1) * np.sin(Th1)
    zw1 = Z  + (a - R + Lw1) * np.cos(Th1)
    xw2 = xh - (b - Lw2)     * np.sin(Th2)
    zw2 = zh - (b - Lw2)     * np.cos(Th2)

    # 足弧
    ax1, az1 = foot_arc_xy(X,   Z,   Th1)
    ax2, az2 = foot_arc_xy(xc2, zc2, Th2)

    return dict(
        xh=xh, zh=zh,
        xf1=xf1, zf1=zf1,
        xf2=xf2, zf2=zf2,
        xw1=xw1, zw1=zw1,
        xw2=xw2, zw2=zw2,
        ax1=ax1, az1=az1,
        ax2=ax2, az2=az2,
    )


# ─────────────────────────────────────────────────────────────────
# アニメーション構築
# ─────────────────────────────────────────────────────────────────

def build_animation(df: pd.DataFrame, fps: int = 30):
    # 地面の高さ (最初のフレームのスタンス足底)
    row0      = df.iloc[0]
    ground_z  = float(row0["result_02"]) - R * np.cos(float(row0["result_03"]))

    # 実時間 fps でサブサンプリング
    frame_dt    = 1.0 / fps
    frame_times = np.arange(df["time"].iloc[0], df["time"].iloc[-1], frame_dt)
    indices     = np.searchsorted(df["time"].values, frame_times)
    indices     = np.clip(indices, 0, len(df) - 1)
    frames_df   = df.iloc[indices].reset_index(drop=True)

    g0 = compute_frame(frames_df.iloc[0])

    # ── Figure / Axes ─────────────────────────────────────────────
    fig, ax = plt.subplots(figsize=(11, 5))
    fig.patch.set_facecolor("#0d1117")
    ax.set_facecolor("#0d1117")
    for spine in ax.spines.values():
        spine.set_color("#30363d")
    ax.tick_params(colors="#8b949e")
    ax.set_aspect("equal")

    y_lo = ground_z - 0.18
    y_hi = ground_z + 1.35
    ax.set_ylim(y_lo, y_hi)
    ax.set_xlim(g0["xh"] - 0.9, g0["xh"] + 0.7)
    ax.set_xlabel("x [m]", color="#8b949e")
    ax.set_ylabel("z [m]", color="#8b949e")
    ax.set_title("DVA Semicircular-Feet Walker", color="#e6edf3", fontsize=13)

    # 地面
    ground_line, = ax.plot([], [], color="#58a6ff", lw=2, zorder=1)

    # 脚 (赤=スタンス, 青=スウィング)
    leg1, = ax.plot([], [], color="#ff7b72", lw=3.5, solid_capstyle="round", zorder=4)
    leg2, = ax.plot([], [], color="#79c0ff", lw=2.5, solid_capstyle="round", zorder=4)

    # 半円足弧
    foot1, = ax.plot([], [], color="#ff7b72", lw=2.5, zorder=3)
    foot2, = ax.plot([], [], color="#79c0ff", lw=2.0, zorder=3)

    # 腰 (黄色大丸)
    hip_dot, = ax.plot([], [], "o", color="#ffa657", ms=14, zorder=6, label="hip")

    # DVA 質量 (スタンス/スウィング)
    dva1, = ax.plot([], [], "o", color="#ff7b72", ms=9, zorder=5,
                    markeredgecolor="#e6edf3", markeredgewidth=0.8, label="DVA-stance")
    dva2, = ax.plot([], [], "o", color="#79c0ff", ms=9, zorder=5,
                    markeredgecolor="#e6edf3", markeredgewidth=0.8, label="DVA-swing")

    ax.legend(loc="upper right", framealpha=0.3, fontsize=9,
              labelcolor="#e6edf3", facecolor="#161b22")

    time_text = ax.text(0.02, 0.96, "", transform=ax.transAxes,
                        color="#e6edf3", fontsize=11, va="top",
                        fontfamily="monospace")

    # ── 更新関数 ──────────────────────────────────────────────────
    def update(i: int):
        row = frames_df.iloc[i]
        g   = compute_frame(row)

        # カメラを腰に追従
        cx = g["xh"]
        ax.set_xlim(cx - 0.9, cx + 0.7)

        ground_line.set_data([cx - 1.8, cx + 1.8], [ground_z, ground_z])

        # スタンス脚: 足底 → 腰
        leg1.set_data([g["xf1"], g["xh"]], [g["zf1"], g["zh"]])
        # スウィング脚: 足底 → 腰
        leg2.set_data([g["xf2"], g["xh"]], [g["zf2"], g["zh"]])

        foot1.set_data(g["ax1"], g["az1"])
        foot2.set_data(g["ax2"], g["az2"])

        hip_dot.set_data([g["xh"]], [g["zh"]])

        dva1.set_data([g["xw1"]], [g["zw1"]])
        dva2.set_data([g["xw2"]], [g["zw2"]])

        time_text.set_text(f"t = {float(row['time']):.3f} s")

        return (ground_line, leg1, leg2, foot1, foot2,
                hip_dot, dva1, dva2, time_text)

    ani = animation.FuncAnimation(
        fig, update,
        frames=len(frames_df),
        interval=int(1000 / fps),
        blit=True,
        repeat=False,
    )
    return fig, ani


# ─────────────────────────────────────────────────────────────────
# エントリポイント
# ─────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="DVA 半円足歩行アニメーション")
    parser.add_argument("--csv",  default="output_cpp.csv",
                        help="data/ 以下の CSV ファイル名 (default: output.csv)")
    parser.add_argument("--fps",  type=int, default=30,
                        help="アニメーションの FPS (default: 30)")
    parser.add_argument("--save", default=None,
                        help="ファイルに保存 (例: walk.gif, walk.mp4)")
    args = parser.parse_args()

    script_dir = Path(__file__).resolve().parent
    csv_path   = script_dir / "data" / args.csv

    if not csv_path.exists():
        raise FileNotFoundError(f"CSV が見つかりません: {csv_path}")

    print(f"読み込み中: {csv_path}")
    df = pd.read_csv(csv_path)
    print(f"  行数={len(df)},  時間={df['time'].iloc[0]:.3f}..{df['time'].iloc[-1]:.3f} s")

    fig, ani = build_animation(df, fps=args.fps)

    if args.save:
        save_path = script_dir / "data" / args.save
        suffix    = save_path.suffix.lower()
        print(f"保存中: {save_path}")
        if suffix == ".mp4":
            writer = animation.FFMpegWriter(fps=args.fps, bitrate=2000)
        elif suffix == ".gif":
            writer = animation.PillowWriter(fps=args.fps)
        else:
            raise ValueError(f"未対応の拡張子: {suffix}  (.mp4 か .gif を指定してください)")
        ani.save(str(save_path), writer=writer)
        print("保存完了。")
    else:
        plt.tight_layout()
        plt.show()


if __name__ == "__main__":
    main()
