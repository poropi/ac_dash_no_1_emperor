"""足まわりの取付点（ハードポイント表）。物理（suspensions.ini）とモデル（関節の位置）の両方がここから値を取る。

table(s) は Blender の世界座標（Z 上・+Y 前・+X 右、原点は前後車軸の中点の真下の地面）。左右は車の左右で、
LF・LR は車の左 = Blender の −X。値はすべて M1 の仮定（計画 Task 2 Step 5）。下の数字は車輪中心から:

**倍率**: この docstring の数字はすべて倍率 1（全長 2.80 m の車）の値。2026-11-29 に車全体を原点まわりに一様に拡大すると決め
（docs/progress/m3_scale_study.md）、長さの定数には spec.json の scale（1.30）を掛けている（K）。表も JSON も、
倍率 1 の値のちょうど K 倍になる（tests/test_scale.py が 4ef1ddc の JSON と照合する）。角度・比・てこ比は変わらない。

- 上下アームの内側ピボット: |x| 前 0.22・後 0.28。高さは下 −0.10・上 +0.12、静止時に水平。
  前後の位置は、上アームが車軸の ±0.15。下アームは前の脚 +0.30・後ろの脚 −0.15 の非対称（下のダンパーの所を参照）。
- 球関節: |x| = トレッド/2 − 0.10、車軸の位置。上下の内外の |x| が同じ = 等長平行アーム（キャンバーは変わらない）。
- ダンパー（2026-11-29 M2: 完成イメージに合わせて低く短く）: 上は |x| 0.265・+0.22（前）／+0.21（後）・車軸の +0.20（前）／+0.24（後）、
  下は下アームのヒンジ軸から 35%（前）／30%（後）の |x|。
  M1 の表（上 |x| 0.30・+0.45／+0.50・+0.28、下 50%）で外装を作ると、前のダンパーの上の端がヘッドライトの高さまで来て
  ノーズの「496」の両脇に立った。完成イメージでは短く低く、ノーズと車輪の間の下アームの近くにある。
  front.png・side_left.png・rear.png で測った取付（docs/research/measurements.md の「2026-11-29 M2」）:
    前 上 |x| 0.265・ハブ +0.20〜+0.26・車軸の 0.24 前、下 |x| 0.333・ハブ −0.06〜+0.02（側面では車軸の 0.43 前）
    後 上 |x| 0.262〜0.269・ハブ +0.21〜+0.22、下 |x| 0.343〜0.351・ハブ −0.04（前後の位置は写っていない）
  - 上: 測った値どおり。前の上を車軸の +0.20 にしたのは、側面で下の端が上より前に来る傾き（画像は上ほど後ろ）に寄せるため
    （+0.24 では上が前）。上アームの前の脚との距離は 0.077（+0.18 では 0.064）。
  - 下: 下アームの前の脚の上の点から前へ 0.02 の張り出し（脚からの距離 前 0.015・後 0.013）。高さは下アームのまま（−0.10）。
    |x| は前 0.332（測った 0.333）、後 0.358（測った 0.343〜0.351。30% は 25% より 0.013 外。25% だとてこ比が 0.24 と
    小さくなりすぎるので、測った値の誤差（遠近で ±5%、±0.017）の中で 30% にした）。
    下の取付は車軸の +0.215（前）／+0.23（後）。側面の画像の 0.43 前は、下アームの前の脚（+0.30）の外なので届かない。
  - 前後の位置: 前は side_left.png で車軸より前。後ろは rear.png でダンパーの下の目玉が駆動軸の手前に写り、車軸より
    後ろに見えるが、後ろへ置くと下の取付が下アームの後ろの脚（−0.15）の上になり、トーリンク（車軸の −0.12）と
    0.041 以上離せない（上を −0.30〜−0.40 で探した）。後ろも車軸より前（0.08 以上）に置く。
  - 側面ではほぼ鉛直（前は上が 2.7° 後ろ、後は 1.8° 前）。正面では上が内へ 前 11.8°・後 16.7°（画像は前 14.6°）。
  - 軸線どうしの最短距離（静止・上下端）: 上アームの前の脚と 前 0.077・後 0.087（いちばん近い）、駆動軸と 0.21〜0.23、
    下アームの後ろの脚と 0.28〜0.29、上アームの後ろの脚と 0.28 以上、タイロッドと 0.33 以上。
  - ダンパーの取付間の長さ（縮み端・静止・伸び端）: 前 0.277／0.327／0.373（てこ比 0.34）、後 0.277／0.324／0.364（0.29）。
    M1 は 前 0.497／0.567／0.633、後 0.543／0.620／0.689（てこ比 約 0.5）。物理は車輪のばね定数で書くので、てこ比が
    下がっても suspensions.ini のばね・ダンパーは変わらない。
  - 前輪の舵角: ダンパーの下が内へ寄ったので、リムとのすき間が増えた。27° まで切れるが、22° のまま（physics.steer_lock）。
  - M1 の経緯: 下を 70% から 50% にした（70% では前輪の舵角が 10° しか取れなかった、Task 4）。下アームの前の脚を
    +0.15 から +0.30 に出したのは、下の取付を車軸より前へ出すため（そのまま使う）。
- 駆動軸: 内側 |x| 0.15、外側は車輪中心の |x| − 0.08、どちらも車輪中心の高さ・車軸の位置。
- タイロッド（後輪はトーリンク）: 内側 |x| 0.20・車軸の 0.12 後ろ・上下アームの中間の高さ（車輪中心 +0.01）。外側は内側からアームと同じ長さ
  （前は球関節の |x| − 0.02、後ろは − 0.08）で、アームと平行。等長平行アームなので、上下に動いてもトーが変わらない。

ストロークは spec の travel_f/r を travel_bump_share（0.5）で上下に分ける。下アームの角度は 前 ±25.9°・後 ±35.2°。
後ろの下アームは 0.26 m と短く、40° に収まるのは片側 0.167 m まで（上下 6:4 に分けると上側 0.18 で超える）。

to_ac(table, wheel) は suspensions.ini 用（車輪中心からの相対・x は内向き正・y 上・z 前、キーは AC の名前）。
"""
import math

import spec

WHEELS = ("LF", "RF", "LR", "RR")

# 長さの定数は倍率 1（元の 2.80 m の車）の値で書き、spec の scale（2026-11-29 ユーザー決定 1.30）を掛ける。
# 上の docstring の数字も倍率 1 の値。比（DAMPER_BOT_FRAC）は掛けない。
K = spec.scale()
_m = lambda v: spec.scaled(v, K)

PIVOT_X = {"f": _m(0.22), "r": _m(0.28)}       # 上下アームの内側ピボットの |x|
ARM_UP_PIVOT_DY = (_m(0.15), _m(-0.15))        # 上アームの内側ピボットの前後（車軸から。前の脚, 後ろの脚）
ARM_LO_PIVOT_DY = (_m(0.30), _m(-0.15))        # 下アームの同じもの。前の脚を前へ出し、ダンパーの下の受けを車軸より前に置く
ARM_LO_DZ, ARM_UP_DZ = _m(-0.10), _m(0.12)     # 車輪中心からの高さ
BALL_IN = _m(0.10)                             # 球関節はトレッド/2 からこれだけ内側
DAMPER_TOP_X = _m(0.265)                       # ダンパーの上の |x|（2026-11-29 M2: 完成イメージに合わせて低く短く。前 0.30 から）
DAMPER_TOP_DZ = {"f": _m(0.22), "r": _m(0.21)}  # ダンパーの上: 車輪中心からの高さ（前 0.45・後 0.50 から）
DAMPER_TOP_DY = {"f": _m(0.20), "r": _m(0.24)}  # ダンパーの上: 車軸から前へ（前後とも 0.28 から）
DAMPER_BOT_FRAC = {"f": 0.35, "r": 0.30}   # 下アームのヒンジ軸から球関節へ、この割合の |x|（比なので倍率を掛けない）
DAMPER_BRACKET_DY = _m(0.02)                   # ダンパーの下: 下アームの前の脚（DAMPER_BOT_FRAC の |x| の所）からの前への張り出し
SPRING_COIL_R, SPRING_WIRE = _m(0.045), _m(0.008)   # ばね（モデルの SPRING_<w>）の螺旋の中心線の半径と角線材の太さ
SPRING_OUTER_R = _m(0.045 + 0.008 / 2)   # ばねの外側の面の半径（倍率 1 で 0.049。physics の舵角のすき間はこれで測る）
# ばね受け（2026-11-29 astra の外装 依頼 01b。design/exterior/report.md「依頼 01b」2 の表、4 輪同じ。値は倍率 1 の外装の値）。
# コイルは上のばね受け（黄色いキャップの下面）から下のばね受け（受け皿の上面）の間だけにあり、SPRING_<w> の原点は上のばね受け。
SPRING_SEAT_TOP = _m(0.072)   # 上の取付アイ → 上のばね受け [m]（ダンパーの軸の上、下のアイの方へ）
SPRING_SEAT_BOT = _m(0.032)   # 下のばね受け → 下の取付アイ [m]
SHAFT_IN_X, SHAFT_OUT_IN = _m(0.15), _m(0.08)
TIEROD_IN_X, TIEROD_DY = _m(0.20), _m(-0.12)
TIEROD_DZ = (ARM_LO_DZ + ARM_UP_DZ) / 2   # 上下アームの中間。後輪で下アームの後ろの脚と近づきすぎないように

AC_NAMES = {
    "ARM_UP_IN_F": "WBCAR_TOP_FRONT", "ARM_UP_IN_R": "WBCAR_TOP_REAR",
    "ARM_LO_IN_F": "WBCAR_BOTTOM_FRONT", "ARM_LO_IN_R": "WBCAR_BOTTOM_REAR",
    "ARM_UP_OUT": "WBTYRE_TOP", "ARM_LO_OUT": "WBTYRE_BOTTOM",
    "TIEROD_IN": "WBCAR_STEER", "TIEROD_OUT": "WBTYRE_STEER",
}


def _axle(w):
    return "f" if w[1] == "F" else "r"


def _side(w):
    return -1.0 if w[0] == "L" else 1.0     # 車の左 = Blender の −X


def wheel_centre(s, w):
    """車輪中心（Blender の世界座標）。"""
    a, d = _axle(w), spec.derived(s)
    return (_side(w) * s["track_" + a] / 2, d["axle_y_" + a], d["wheel_z_" + a])


def table(s):
    out = {}
    for w in WHEELS:
        a, sx = _axle(w), _side(w)
        _, ay, wz = wheel_centre(s, w)
        xin = PIVOT_X[a]
        ball = s["track_" + a] / 2 - BALL_IN
        zl, zu = wz + ARM_LO_DZ, wz + ARM_UP_DZ
        frac = DAMPER_BOT_FRAC[a]
        pts = {
            "ARM_UP_IN_F": (xin, ay + ARM_UP_PIVOT_DY[0], zu), "ARM_UP_IN_R": (xin, ay + ARM_UP_PIVOT_DY[1], zu),
            "ARM_UP_OUT": (ball, ay, zu),
            "ARM_LO_IN_F": (xin, ay + ARM_LO_PIVOT_DY[0], zl), "ARM_LO_IN_R": (xin, ay + ARM_LO_PIVOT_DY[1], zl),
            "ARM_LO_OUT": (ball, ay, zl),
            "DAMPER_TOP": (DAMPER_TOP_X, ay + DAMPER_TOP_DY[a], wz + DAMPER_TOP_DZ[a]),
            # 前の脚は (xin, ARM_LO_PIVOT_DY[0]) から (ball, 0) へ。DAMPER_BOT_FRAC の |x| での脚の y に張り出しを足す
            "DAMPER_BOT": (xin + frac * (ball - xin),
                           ay + (1 - frac) * ARM_LO_PIVOT_DY[0] + DAMPER_BRACKET_DY, zl),
            "SHAFT_IN": (SHAFT_IN_X, ay, wz),
            "SHAFT_OUT": (s["track_" + a] / 2 - SHAFT_OUT_IN, ay, wz),
            "TIEROD_IN": (TIEROD_IN_X, ay + TIEROD_DY, wz + TIEROD_DZ),
            "TIEROD_OUT": (TIEROD_IN_X + (ball - xin), ay + TIEROD_DY, wz + TIEROD_DZ),
        }
        out[w] = {k: (round(sx * x, 6), round(y, 6), round(z, 6)) for k, (x, y, z) in pts.items()}
    return out


def to_ac(table, wheel, s=None):
    """suspensions.ini 用: 車輪中心からの相対、x は内向き正・y 上・z 前。キーは AC の名前。"""
    cx, cy, cz = wheel_centre(s if s is not None else spec.load(), wheel)
    sx = _side(wheel)
    pts = table[wheel]
    return {ac: (round(sx * (cx - pts[k][0]), 6), round(pts[k][2] - cz, 6), round(pts[k][1] - cy, 6))
            for k, ac in AC_NAMES.items()}


def damper_lengths(s, w):
    """ダンパーの取付間の長さ (縮み端, 静止, 伸び端)。下アームをヒンジ軸（ARM_LO_IN_F→R）まわりに回し、
    球関節の高さが +travel*share（バンプ）／−travel*(1-share)（リバウンド）動く角度で DAMPER_BOT を回して測る。"""
    h = table(s)[w]
    a = _axle(w)
    p0 = h["ARM_LO_IN_F"]
    ax = tuple(h["ARM_LO_IN_R"][i] - p0[i] for i in range(3))
    ln = math.sqrt(sum(c * c for c in ax)); ax = tuple(c / ln for c in ax)

    def rot(p, th):
        v = tuple(p[i] - p0[i] for i in range(3))
        dot = sum(v[i] * ax[i] for i in range(3))
        cr = (ax[1] * v[2] - ax[2] * v[1], ax[2] * v[0] - ax[0] * v[2], ax[0] * v[1] - ax[1] * v[0])
        c, sn = math.cos(th), math.sin(th)
        return tuple(p0[i] + v[i] * c + cr[i] * sn + ax[i] * dot * (1 - c) for i in range(3))

    def angle_for(dz):
        lo, hi = -1.0, 1.0
        z0 = h["ARM_LO_OUT"][2]
        up = rot(h["ARM_LO_OUT"], 0.01)[2] > z0
        for _ in range(60):
            m = (lo + hi) / 2
            if ((rot(h["ARM_LO_OUT"], m)[2] - z0) < dz) == up: lo = m
            else: hi = m
        return (lo + hi) / 2

    tr = s["travel_" + a]; share = s["travel_bump_share"]
    top = h["DAMPER_TOP"]
    dist = lambda th: math.dist(top, rot(h["DAMPER_BOT"], th))
    return (dist(angle_for(tr * share)), dist(0.0), dist(angle_for(-tr * (1 - share))))


def spring_lengths(s, w):
    """ばね受けの間の長さ (縮み端, 静止, 伸び端) = damper_lengths − (SPRING_SEAT_TOP + SPRING_SEAT_BOT)。
    静止は倍率 1 で 前 0.223283・後 0.219804（外装 01b の報告の値と同じ）。倍率を掛けるとその K 倍。"""
    return tuple(L - SPRING_SEAT_TOP - SPRING_SEAT_BOT for L in damper_lengths(s, w))


def export(s, out_dir):
    """design/hardpoints.json（Blender の世界座標、輪ごとの全キー、SPRING_*、タイヤ半径）と hardpoints.png を書く。"""
    import json
    from pathlib import Path
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    d = spec.derived(s)
    doc = {
        "units": "m", "axes": "Blender world: Z up, +Y front, +X car-right (car-left = -X). Origin: ground under midpoint of axles",
        "wheels": {w: {"wheel_centre": list(wheel_centre(s, w)), "points": {k: list(v) for k, v in p.items()}}
                   for w, p in table(s).items()},
        "tyre_radius": {"f": d["r_f"], "r": d["r_r"]},
        "spring": {"coil_r": SPRING_COIL_R, "wire": SPRING_WIRE, "outer_r": SPRING_OUTER_R},
    }
    (out / "hardpoints.json").write_text(json.dumps(doc, indent=1, ensure_ascii=False) + "\n")
    _plot(s, out / "hardpoints.png")


def _plot(s, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t, d = table(s), spec.derived(s)
    col = {"ARM_UP": "tab:blue", "ARM_LO": "tab:green", "DAMPER": "tab:orange", "SHAFT": "tab:red", "TIEROD": "tab:purple"}
    views = (("top (X right, Y front)", 0, 1, False), ("side (Y front, Z up)", 1, 2, True), ("front (X right, Z up)", 0, 2, True))
    fig, axs = plt.subplots(1, 3, figsize=(24, 9))
    for ax, (title, i, j, eq) in zip(axs, views):
        for w in WHEELS:
            cx = wheel_centre(s, w)
            r = d["r_" + _axle(w)]
            # tyre outline: top = circle in (i,j) only for side/front; top view shows tyre width as bar
            if title.startswith("top"):
                tw = s["tyre_width_" + _axle(w)]
                ax.add_patch(plt.Rectangle((cx[0] - tw / 2, cx[1] - r), tw, 2 * r, fill=False, ec="gray", lw=0.8))
            elif title.startswith("side"):
                ax.add_patch(plt.Circle((cx[1], cx[2]), r, fill=False, ec="gray", lw=0.8))
            else:
                tw = s["tyre_width_" + _axle(w)]
                ax.add_patch(plt.Rectangle((cx[0] - tw / 2, 0), tw, 2 * r, fill=False, ec="gray", lw=0.8))
            for k, p in t[w].items():
                c = col[k.split("_")[0] if k.split("_")[0] != "ARM" else "_".join(k.split("_")[:2])]
                ax.plot(p[i], p[j], "o", color=c, ms=4)
                if title.startswith("side") and w[0] == "R":
                    continue          # side view: left and right overlap
                if title.startswith("front") and w[1] == "R":
                    continue          # front view: front and rear overlap
                ax.annotate(str(list(t[w]).index(k) + 1), (p[i], p[j]), fontsize=7, xytext=(2, 2), textcoords="offset points")
            ax.plot(cx[i], cx[j], "k+", ms=8)
        ax.axhline(0, color="k", lw=0.5) if title.startswith(("side", "front")) else None
        ax.set_title(title)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
    legend = "   ".join(f"{n + 1}={k}" for n, k in enumerate(t["LF"]))
    fig.text(0.5, 0.01, "Point numbers: " + legend, ha="center", fontsize=9)
    fig.suptitle("dash_emperor hardpoints (Blender world, m). + = wheel centre. LF/LR = car-left = -X. "
                 "Colours: blue ARM_UP, green ARM_LO, orange DAMPER, red SHAFT, purple TIEROD")
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    fig.savefig(path, dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="ハードポイント表を json と図に書く")
    ap.add_argument("--out", default="design", help="出力フォルダ（hardpoints.json / hardpoints.png）")
    export(spec.load(), ap.parse_args().out)
