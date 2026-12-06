#!/usr/bin/env python3
"""物理 ini 一式（data/）を tools/spec.json の諸元とハードポイント表から生成する。

出典: ~/Documents/develop/ac_kanachu_bus/tools/physics.py（ゲームで走らせた data 一式）。ファイルの組と節の並びはバスのまま。
バスから変えたところ（M1 計画 Task 4）:
- suspensions.ini: 前後とも DWB。取付点は hardpoints.to_ac（表から取る。ここで値を作らない）。STRUT_* はダンパーの上下。
- tyres.ini: 前後で半径が違う（0.315／0.355）。RIM_RADIUS は 14 インチのふちまで 0.1905。
- drivetrain.ini: AWD。節とキーの並びはゲーム PC の Kunos の ks_audi_sport_quattro の data.acd（tools/acd.py で展開）から写した。
- 車高: 前後で BASEY を変え、静止時に床（箱の底）が前後とも地上高 ground_clearance になる（_geometry）。
- 舵角: 前のダンパーにリムが当たらない角度にする（steer_lock）。

PHYS は物理だけで使う仮定の値（spec.json に無いもの）。M1 の試走（Task 7）で直す。

使い方: python3 tools/physics.py --out build/data
"""
import argparse
import math
from pathlib import Path

import cockpit_points
import hardpoints
import lights
import naming
import own_values
import spec as _spec
import tyres

G = 9.81
CAR_KN5 = "dash_emperor.kn5"
# 外装（M2）の LOD A〜D: (ファイル, IN, OUT) [m]。距離はこの車の全長（倍率込み）から、画面で車が占める画素で決める
# （own_values.lod_distances。2026-11-30 に Kunos の ks_mazda_mx5_nd と同じ 12/40/200/2000 から作り直した）。
EXTERIOR_LODS = [(f, a, b) for f, (a, b) in zip(
    (CAR_KN5, "dash_emperor_lod_b.kn5", "dash_emperor_lod_c.kn5", "dash_emperor_lod_d.kn5"),
    own_values.lod_distances(_spec.load()["length"]))]
INCH = 0.0254
# 車全体の倍率（tools/spec.json の scale、2026-11-29 ユーザー決定 1.30）。spec に無い直書きの長さのうち、車の大きさに比例するもの
# （重心の高さ・慣性の箱・当たり判定・外のカメラ・燃料タンクの位置・舵角のすき間）は倍率 1 の値で書いてこれを掛ける。
# 掛けないもの（運転手の目とそこから出すボンネットのカメラ・鏡、タイヤのつぶれ、LOD の距離、MIN_HEIGHT）は理由を各所に書いた。
K = _spec.scale()
_m = lambda v: _spec.scaled(v, K)
# 重さの比（2026-11-29 物理の決め直し）。M1 で決めた重さに比例する直書きの値（ばね下・トルク・慣性）は、M1 の設計点
# REF_TOTAL（倍率 1、車体 520＋運転手 75 = 595 kg）の値で書き、M = いまの総重量 / REF_TOTAL を掛ける。
# 決め方の筋（docs/superpowers/specs の §7）: 拡大前と「加速度（減速度・重さあたりの出力）が同じで、長さが K 倍」の相似にする。
# この相似では時間が √K 倍になるので、ばねの固有振動数は 1/√K 倍（静止の沈み込みとストロークの比が同じになる）。
REF_TOTAL = 595
_S = _spec.load()
M = (_S["mass_body"] + _S["driver_mass"]) / REF_TOTAL
_w = lambda v, nd=1: round(v * M, nd)

# 物理だけの仮定（M1）。どれも「この仮定で出した」値で、測っていない
PHYS = {
    "cg_height": _m(0.45),        # 重心の地上高（倍率 1 で 0.45）。床 0.22・箱の高さ 0.60・後ろ置きのエンジンと座席から。
                                  # tools/ac/EmperorProbe/EmperorProbe.lua の FORCE_Y と同じ量。重さを足しても置き場の割合は同じとみなす
    "hub_mass_f": _w(25), "hub_mass_r": _w(30),   # 輪あたりのばね下（倍率 1・595 kg で 25／30）。ばね下と車重の比を保つ（× M）
    # ---- ダート向けの足まわり（2026-11-30 M5 で決め直し。設計書 §7「ダート向けの決め直し」）。計算は _axle・_suspensions_ini
    # ばねの固有振動数（Hz）。前 1.15・後 1.30（前の版は前後とも 1.316 = 1.5/√K）。仮定: ダートでは柔らかく（凹凸に輪を沿わせる）、
    # 後ろを前より約 13% 高くする（「フラットライド」: 前輪が越えた凹凸を後輪が WB / 速さ だけ遅れて越えるので、後ろの揺れが追いついて
    # ピッチが早く消える。乗用車・ラリー車の一般的な考え方）。静的たわみ g/(2πf)² は前 0.188・後 0.147 m
    "spring_freq_hz": {"f": 1.15, "r": 1.30},
    # 減衰比（低い速さの側）。縮み 0.30・伸び 0.50（前の版は 0.30・0.45）。伸びを縮みの約 1.7 倍にして、凹凸で縮んだ後に車体が跳ね返らない。
    # 速い側（DAMP_FAST_*）: 縮みは 0.12 m/s を超えた分を 0.5 倍（石・わだちの鋭い突き上げを逃がす）、伸びは 0.20 m/s を超えた分を 0.8 倍
    # （伸びが遅すぎると続く凹凸で縮んだまま沈み込む「パックダウン」になる）。どれも仮定（ラリー車・UTV の一般的な考え方。数値の資料は無い）
    "damp_ratio_bump": 0.30, "damp_ratio_rebound": 0.50,
    "damp_fast_bump": (0.12, 0.5), "damp_fast_rebound": (0.20, 0.8),   # (折れ点 m/s, 折れ点から先の係数の倍率)
    # スタビ: 1 g あたりのロール角 6.0°（前の版は同じ式で 4.5°）と、ロールの硬さの前の割合 0.36 から逆算する（_arb）。
    # 2026-11-30 に 0.48 → 0.36 に直した（ユーザーの指摘「ハンドルをきってもあまり曲がらない」。峠の試走で前の滑り角が後ろの約 3 倍あり、
    # 旋回の荷重の移りの前の分担が 0.50 まで上がっていた）。重さの割合 0.40 より少し後ろに寄せて、前の外輪に荷重を集めすぎない
    "roll_deg_per_g": 6.0, "roll_front_share": 0.36,
    # バンプストップ: 4 g の着地（静止荷重の 4 倍が 1 輪のばね上に掛かる）を、パッカーに当たってから 0.03 m で受け止める硬さ（_bump_stop）。
    # 4 g・0.03 m は仮定（ジャンプの着地で底を打ち続けない）
    "landing_g": 4.0, "bump_stop_travel": 0.03,
    "tyre_deflection": _m(0.010), # 静止時のタイヤのつぶれ（倍率 1 で 0.010、低圧のオフロードタイヤ）。半径に対するつぶれの割合と、
                                  # タイヤの縦のばね（静止荷重 / つぶれ）と車輪の位置のばね定数の比を、拡大前と同じにする（どちらも K 倍で保つ）
    # 輪の回転の慣性（倍率 1・595 kg で 1.0／1.6 ≈ 0.7 × 質量 × 半径²、前 14 kg・後 18 kg）。半径の K² と重さの M を掛ける:
    # 慣性を半径²で割った「車輪の回転の相当質量」と車重の比が同じ（拡大前と同じ加速・制動の配分）
    "wheel_inertia_f": round(1.0 * M * K * K, 2), "wheel_inertia_r": round(1.6 * M * K * K, 2),
    "torque_idle": _w(60),        # アイドル 1,200 rpm のクランクトルク（N·m。595 kg で 60）。トルクは spec の torque_peak と同じく重さの比で上げる
    "torque_loss_factor": 0.80,   # power.lut は駆動損失を掛けた値（バスと同じ流儀）
    # エンジンの慣性（595 kg で 0.09）とエンジンブレーキ（25 N·m）。トルクを M 倍にしたので慣性も M 倍にして、空ぶかしの回転の上がり方を同じに。
    # 最終比も半径も K 倍なので、タイヤから見たエンジンの相当質量と車重の比も同じ。変速機の慣性（0.02）も同じ扱い
    "engine_inertia": _w(0.09, 4), "engine_coast_nm": _w(25), "gearbox_inertia": _w(0.02, 4),
    "shift_up_rpm": 8500, "shift_down_rpm": 6000,
    "gear_top": 1.000,            # 6 速の比（FINAL をこれに合わせて決める）
    "grade": 0.30, "launch_accel": 1.5, "rolling_coeff": 0.015,   # 1 速の決め方（gearing の docstring）
    # ブレーキ: 最大の減速度 1.0 g（前の版と同じ）。前後の配分は、ダートの減速度 0.80 g で前後が同時に止まる（ロックする）理想の配分
    # （_brake_split）。滑りやすいダートでは止まるときの荷重の移りが小さいので、舗装（1.0 g で理想は前 0.63）より後ろへ寄せる
    "brake_decel_g": 1.0, "brake_design_g": 0.80,
    # ダートでの机上の最高速・惰行に使う転がり抵抗の係数（ブロックタイヤで締まった砂利: 仮定）。gearing（1 速の決め方）の rolling_coeff とは別
    "rolling_coeff_dirt": 0.030,
    "fuel_l": 30,
    "eye": (0.0, 1.10, -0.10),    # kn5 座標（x 左・y 上・z 前）。M1 の箱の目。ボンネットのカメラ・鏡の位置もこれから出す（外装でも同じ値のまま）。
                                  # 運転手まわりの値なので倍率を掛けない（運転席を作り直すときに決める）
    # 運転席（M3）の目 = 運転席の作者の空 DRIVER_EYE（依頼 03: Blender (0, −0.181, 0.842) -> kn5 (0, 0.842, −0.181)）。値は tools/cockpit_points.py。
    # 腰の基準点 SEAT_H_POINT の 0.357 m 後ろ・0.443 m 上（寝た背もたれ）。真上の最初の外装は Intake bellows（作者の report: 約 0.19 m）、
    # 真正面は風防を通る。検査は tools/validate.py の eye_problems。
    # M2 の仮の目は (0, 0.93, −0.04)（仮の床の 0.575 m 上）だった。
    "eye_cockpit": cockpit_points.DRIVER_EYE,
    "steer_lock_wheel": 270,      # ハンドルの切れ角（中心から片側、度）。前輪 22° で比 約 12.3:1
    "steer_clearance": _m(0.02),  # ハンドルいっぱいでのリムとダンパーの最小のすき間（倍率 1 で 0.02。部品と一緒に大きくなる）
    "steer_lock_max": 22,         # 前輪の切れ角の上限（度）。M1 で決めた 22°。M2 のダンパーでは 27° まで切れる（steer_lock）
    "inertia_box": (_m(1.40), _m(0.90), _m(2.60)),   # 慣性を出す箱の寸法 [m]（倍率 1 の値に K）
    "body_w": _m(0.90),           # 当たり判定の板の幅（倍率 1 で 0.90。M1 の箱 blender/m1_collider.py と同じ値）
}

# 差動（[AWD]）: (POWER, COAST, PRELOAD N·m)。ダート向け（2026-11-30 M5。どれも仮定。ラリー車・UTV の一般的な考え方）。
# 同じ日に、曲がらない指摘で前を開いた差動に近く（0.20/0.10/30 → 0.05/0.03/0）、後ろを緩めた（0.45/0.25/80 → 0.25/0.12/30）:
# - 前: ほぼ開いた差動。締めた前の差動はアクセルを踏むと車をまっすぐ引っぱり、曲がりにくくする（POWER 0.05・COAST 0.03・PRELOAD 0）。
# - 中央: 前後のタイヤ径が違い、同じ車速で前の軸が 12.7% 速く回る（gearing の docstring）ので、中央は常に滑っている。締めるほど
#   前から後ろへトルクが移り、タイヤを引きずる。そこで弱いまま（POWER 0.12・COAST 0.05）、PRELOAD は 0（常に滑るので、プリロードは
#   その分ずっと抵抗になる）。
# - 後ろ: 中くらいの LSD（POWER 0.25・COAST 0.12）。駆動の 60% を受け持ち、片輪が浮いたり砂利で空転しても進む。締めすぎると旋回で内外の
#   輪の回転差を許さず曲がりにくい。PRELOAD 30 は、跳ねて片輪の荷重が抜けたときにも反対の輪へ最低限のトルクを残す
DIFF = {"FRONT": (0.05, 0.03, 0), "CENTRE": (0.12, 0.05, 0), "REAR": (0.25, 0.12, 30)}
# 車体の空力の表（wing_body_AOA_*.lut、2026-11-30 に自作の形へ作り直した。前の版は他の作者の HT81S MOD の表を CD の比で縮めた物）。
# 箱形のバギーは角ばった物体なので、迎え角 α で風を受ける面積が「前面 × |cos α| ＋ 上から見た面積 × |sin α|」に増え、
# その面積あたりの抵抗係数は CD のまま、とみなす（仮定）。上から見た面積は 全長 × 当たり判定の板の幅（PHYS body_w）、
# 基準の面積は前面面積（aero.ini の SPAN × CHORD）なので、CD(α) = CD × (|cos α| + r |sin α|)、r = 上 / 前（1.38）。
# 持ち上がり CL(α) = CD × r × sin α |sin α| cos α（上から見た面に直角に受ける力の上向きの成分）。CL_GAIN 0 で使っていない。
# 角度は −30〜30°（ジャンプで機首が上下する幅）。0° の行は CD（spec の cd 0.8）そのもの
AERO_ANGLES = (-30, -20, -14, -9, -5, -2.5, 0, 2.5, 5, 9, 14, 20, 30)


# ---------------------------------------------------------------- 読み書き（バスのまま）
def read_ini(path, strict=False):
    """ini を dict[section][key] -> str で返す。`;` 以降は注釈。
    strict=True なら重複セクション・重複キーで ValueError。"""
    out, cur = {}, None
    for n, raw in enumerate(Path(path).read_text(encoding="utf8").splitlines(), 1):
        line = raw.split(";", 1)[0].strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            cur = line[1:-1].strip()
            if cur in out and strict:
                raise ValueError("%s:%d duplicate section [%s]" % (path, n, cur))
            out.setdefault(cur, {})
        elif "=" in line and cur is not None:
            k, v = line.split("=", 1)
            k = k.strip()
            if k in out[cur] and strict:
                raise ValueError("%s:%d duplicate key [%s] %s" % (path, n, cur, k))
            out[cur][k] = v.strip()
    return out


def read_lut(path):
    """lut を [(x, y), ...] で返す（`;` 注釈と空行を無視）。"""
    pts = []
    for raw in Path(path).read_text(encoding="utf8").splitlines():
        line = raw.split(";", 1)[0].strip()
        if "|" in line:
            a, b = line.split("|", 1)
            pts.append((float(a), float(b)))
    return pts


def _f(v, nd=6):
    """数を短く書く（整数なら整数、それ以外は有効 6 桁）。"""
    if isinstance(v, str):
        return v
    if isinstance(v, int) or float(v) == int(v) and abs(v) < 1e12:
        return str(int(v))
    return "%.*g" % (nd, v)


def _vec(*xs):
    return ",".join(_f(round(x, 5)) for x in xs)


def _ini(sections):
    """[(name, [(key, value), ...]), ...] -> 本文。"""
    parts = []
    for name, kvs in sections:
        parts.append("[%s]\n" % name + "".join("%s=%s\n" % (k, _f(v)) for k, v in kvs))
    return "\n".join(parts)


def _lut(pts, crlf=False):
    nl = "\r\n" if crlf else "\n"
    return "".join("%s|%s%s" % (_f(x), _f(y), nl) for x, y in pts)


# ---------------------------------------------------------------- 幾何（AC の車輪ローカル: x 内向き正・y 上・z 前）
def _sub(a, b): return tuple(a[i] - b[i] for i in range(3))
def _add(a, b): return tuple(a[i] + b[i] for i in range(3))
def _dot(a, b): return sum(a[i] * b[i] for i in range(3))
def _norm(a): return math.sqrt(_dot(a, a))


def _rotate(p, p0, axis, th):
    """点 p を p0 を通る軸 axis（向きの右ねじ）まわりに th（rad）回す（Rodrigues）。"""
    n = _norm(axis); k = tuple(c / n for c in axis)
    v = _sub(p, p0)
    c, s = math.cos(th), math.sin(th)
    cr = (k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0])
    d = _dot(k, v)
    return tuple(p0[i] + v[i] * c + cr[i] * s + k[i] * d * (1 - c) for i in range(3))


def rel_ac(s, w, p):
    """表の点（Blender の世界座標）を to_ac と同じ変換で車輪ローカルへ（to_ac に無いダンパー用）。"""
    cx, cy, cz = hardpoints.wheel_centre(s, w)
    sx = -1.0 if w[0] == "L" else 1.0
    return (round(sx * (cx - p[0]), 6), round(p[2] - cz, 6), round(p[1] - cy, 6))


def _kingpin_rot(p, pts, deg):
    """操舵: 球関節 2 点（WBTYRE_BOTTOM→WBTYRE_TOP）を通る軸まわり。+deg で車輪の前（+z）が内（+x）へ入る。"""
    return _rotate(p, pts["WBTYRE_BOTTOM"], _sub(pts["WBTYRE_TOP"], pts["WBTYRE_BOTTOM"]), math.radians(deg))


def wheel_angle(pts, rack):
    """ラック（WBCAR_STEER）を x に rack（m、内向き正）動かしたときの車輪の切れ角（度、+ は前が内へ）。
    タイロッドの長さ |WBCAR_STEER − WBTYRE_STEER| を保つ角度のうち 0 に近いものを解く。"""
    car = _add(pts["WBCAR_STEER"], (rack, 0.0, 0.0))
    L0 = _norm(_sub(pts["WBCAR_STEER"], pts["WBTYRE_STEER"]))
    f = lambda a: _norm(_sub(_kingpin_rot(pts["WBTYRE_STEER"], pts, a), car)) - L0
    if abs(f(0.0)) < 1e-12:
        return 0.0
    for sgn in (1, -1):                      # 0 から外へ 0.05° ずつ、符号が変わる所を探して二分法
        prev = 0.0
        for i in range(1, 1201):
            a = sgn * i * 0.05
            if f(prev) * f(a) <= 0:
                lo, hi = prev, a
                for _ in range(60):
                    m = (lo + hi) / 2
                    if f(lo) * f(m) <= 0: hi = m
                    else: lo = m
                return (lo + hi) / 2
            prev = a
    raise ValueError("tie rod: no solution for rack %r" % rack)


def rack_for_angle(pts, deg):
    """wheel_angle の逆: 車輪を deg（度）切ったときのラックの変位（m、内向き正）。タイロッドの長さを保つ
    (c.x + r − q.x)² + (c.y − q.y)² + (c.z − q.z)² = L0² の 2 つの根のうち 0 に近いほう（q は回した WBTYRE_STEER）。"""
    c = pts["WBCAR_STEER"]
    q = _kingpin_rot(pts["WBTYRE_STEER"], pts, deg)
    L0 = _norm(_sub(c, pts["WBTYRE_STEER"]))
    disc = L0 ** 2 - (c[1] - q[1]) ** 2 - (c[2] - q[2]) ** 2
    if disc < 0:
        raise ValueError("tie rod: cannot reach %r deg" % deg)
    roots = [q[0] - c[0] + sg * math.sqrt(disc) for sg in (1, -1)]
    return min(roots, key=abs)


def _travel_states(pts, s, axle):
    """静止・バンプ端・リバウンド端での (車輪の並進 T, ダンパー下の位置) を返す（車体に固定した車輪ローカル）。
    下アームを WBCAR_BOTTOM_FRONT→REAR の軸まわりに回し、球関節の高さが +travel×share／−travel×(1−share) 動く角度を
    二分法で探す（hardpoints.damper_lengths と同じ）。上下アームは等長平行なので、アップライト（と車輪）は回らずに
    球関節と同じだけ並進する。ダンパー下は下アームに付いて同じ角度だけ回る。"""
    p0, p1 = pts["WBCAR_BOTTOM_FRONT"], pts["WBCAR_BOTTOM_REAR"]
    ax = _sub(p1, p0); ball = pts["WBTYRE_BOTTOM"]
    up = _rotate(ball, p0, ax, 0.01)[1] > ball[1]

    def angle_for(dy):
        lo, hi = -1.0, 1.0
        for _ in range(60):
            m = (lo + hi) / 2
            if ((_rotate(ball, p0, ax, m)[1] - ball[1]) < dy) == up: lo = m
            else: hi = m
        return (lo + hi) / 2

    tr, share = s["travel_" + axle], s["travel_bump_share"]
    out = []
    for dy in (0.0, tr * share, -tr * (1 - share)):
        th = angle_for(dy) if dy else 0.0
        out.append((_sub(_rotate(ball, p0, ax, th), ball), _rotate(pts["STRUT_TYRE"], p0, ax, th)))
    return out


def _dist_wheel(p, r_bead, r_tyre, width):
    """車輪ローカルの点から、車輪の内側の面（x = +width/2、半径 r_bead〜r_tyre の輪＝リムのふちとタイヤの側面）と
    リムの筒（半径 r_bead、x = ±width/2）までの最短距離。リムの内側（r_bead より内）はハブの空間として空けておく。"""
    x, rho = p[0], math.hypot(p[1], p[2])
    h = x - width / 2
    d_face = math.hypot(h, rho - min(max(rho, r_bead), r_tyre))
    d_barrel = math.hypot(x - min(max(x, -width / 2), width / 2), rho - r_bead)
    return min(d_face, d_barrel)


def rim_damper_clearance(pts, deg, s, axle="f", n=200, static_only=False):
    """切れ角 deg（度）のときの、車輪（リム・タイヤの内側）とダンパーの表面のすき間（m）。静止と上下端の最小。
    ダンパーは STRUT_CAR（上、車体）〜STRUT_TYRE（下、下アーム）の線分に、ばねの外側の面の半径
    hardpoints.SPRING_OUTER_R（螺旋の中心線 0.045 ＋ 角線材の半分 0.004 = 0.049、モデルと同じ定数）の円柱。
    static_only=True なら静止だけを見る。
    車輪は spec の 14 インチ（ビードの座の半径 rim_inch/2）・外径・幅。"""
    r_bead = s["rim_inch"] * INCH / 2
    r_tyre = s["tyre_diameter_" + axle] / 2
    width = s["tyre_width_" + axle]
    best = float("inf")
    states = _travel_states(pts, s, axle)
    for T, bot in (states[:1] if static_only else states):
        a, b = _sub(pts["STRUT_CAR"], T), _sub(bot, T)          # 車輪（アップライト）から見た位置
        for i in range(n + 1):
            p = tuple(a[k] + (b[k] - a[k]) * i / n for k in range(3))
            q = _kingpin_rot(p, pts, -deg)                       # 車輪を +deg 回す = ダンパーを −deg 回して見る
            best = min(best, _dist_wheel(q, r_bead, r_tyre, width))
    return best - hardpoints.SPRING_OUTER_R


def front_points(s):
    """suspensions.ini の [FRONT] に書く点（WBCAR_*・WBTYRE_* は to_ac、STRUT_* はダンパーの上下）。"""
    return _points(s, "LF")


def _points(s, w):
    tbl = hardpoints.table(s)
    pts = dict(hardpoints.to_ac(tbl, w, s))      # 必ず表を作った s を渡す（省くと spec.load() の車輪中心になる）
    pts["STRUT_CAR"] = rel_ac(s, w, tbl[w]["DAMPER_TOP"])
    pts["STRUT_TYRE"] = rel_ac(s, w, tbl[w]["DAMPER_BOT"])
    return pts


def steer_lock(s, max_deg=None):
    """前輪の切れ角（度）と、そのときのラックの変位（m）。前のダンパーとのすき間が足りる範囲で、max_deg（省略時は
    PHYS["steer_lock_max"] = 22°）までの最大の角度を採る。max_deg=45 でダンパーが許す最大（steer_lock_available）。

    幾何（2026-11-29 M2 の表）: キングピンは球関節 2 点を通る鉛直の軸で、車輪中心から内へ 0.10（= 前輪の幅の半分。
    車輪の内側の面の上にある）。ダンパーの下は内へ 0.308・下へ 0.10・前へ 0.215（|x| 0.332、下アームの 35% の所）で、
    リムの半径 0.178 より内側を通っている。車輪を「前が内へ入る」向き（旋回の外側の輪）に切ると、内側の面の前半分が
    内へ回り込み、リムのふち（ビードの座 0.1778、ふちの外 0.1905、タイヤの側面 0.315 まで）がダンパーの下の端に近づく。
    すき間（ばねの外側の面の半径 0.049 を引いた値）は rim_damper_clearance で数える。いちばん近いのはダンパーの下の端。
      静止のみ:       0° 0.159、20° 0.073、22° 0.063、25° 0.049、27° 0.039、30° 0.024
      バンプ端・リバウンド端（ほぼ同じ値）: 0° 0.138、20° 0.053、22° 0.044、25° 0.030、27° 0.020、28° 0.015
    上下に動くと、ダンパーの下は下アームの 35% の所なので車輪の 35% しか動かず、車輪から見て上下（バンプ −0.09・
    リバウンド +0.09）と外（内側の面へ 0.021）へずれる。旋回の外側の輪は「前が内へ入る」向きに切れて、しかも上下に動くので、
    この組み合わせが効く。1° 刻みで、静止・上下端の最小が PHYS["steer_clearance"]（0.02）以上の角度を探すと
    ダンパーが許す最大は 外側の輪 27°（すき間 0.020）。採るのは 22° のまま（M1 で決めた値。上げるかはユーザーが決める）
    → 外側の輪 22°（すき間 0.044）、内側の輪 23.9°（0.209）。外側の前輪の回転半径は WB / sin 22° ≈ 4.7 m
    （後軸の中心で WB / tan 22° ≈ 4.3 m）。
    （ダンパーの下が下アームの 70% のときは 10°、50%（M1）のときは 22° がダンパーの許す最大だった。2026-11-29 M2 に
      完成イメージに合わせてダンパーを低く短くし、下を 35% にしたので、余裕が増えた）

    ラック: タイロッドは車軸の後ろ（WBTYRE_STEER の z = −0.12、キングピンから 0.02 内）。ラックを外へ動かすと前が内へ入る。
    採った角度になるラックの変位を wheel_angle の逆で解く。反対の向き（前が外へ出る、旋回の内側の輪）は同じ変位で
    少し大きく切れる（アッカーマン）。その角度でもすき間を確かめる。

    car.ini へは AC の流儀（バスの式。ラックの変位 = 切れ角(度) × LINEAR_STEER_ROD_RATIO）で、
    STEER_RATIO = −STEER_LOCK / 角度（タイロッドが車軸の後ろなので負、バスと同じ）、LINEAR = 変位 / 角度。
    バスの steer_rod_gain（1.097）はバスのゲーム内で測った補正なので持ち込まない。ゲームでの実際の角度は Task 7 で見る。"""
    pts = front_points(s)
    C = PHYS["steer_clearance"]
    best = None
    for deg in range(1, (PHYS["steer_lock_max"] if max_deg is None else max_deg) + 1):
        rack = rack_for_angle(pts, deg)
        inner = wheel_angle(pts, -rack)
        if rim_damper_clearance(pts, deg, s) < C or rim_damper_clearance(pts, inner, s) < C:
            break
        best = (deg, rack)
    if best is None:
        raise ValueError("front damper is hit at 1 deg of steer")
    return best


def steer_lock_available(s):
    """前のダンパーが許す最大の切れ角（度）とラックの変位。2026-11-29 M2 の表で 27°（採っているのは 22°）。"""
    return steer_lock(s, max_deg=45)


def make_power_lut(s, factor=None):
    """rpm|N·m。アイドル〜リミッターを 100 rpm 刻み（＋power_rpm）。
    アイドル（PHYS torque_idle）→ 最大トルク（torque_peak @torque_rpm）→ 最高出力の点（power_kw @power_rpm）は直線、
    その先は出力をほぼ保ってリミッターで 10% 落とす（バスと同じ）。駆動損失 factor を掛ける。"""
    t_peak, r_peak = s["torque_peak"], s["torque_rpm"]
    p_w, r_p = s["power_kw"] * 1000, s["power_rpm"]
    t_pow = p_w / (r_p * 2 * math.pi / 60)
    idle, lim = int(s["idle_rpm"]), int(s["limiter_rpm"])
    factor = PHYS["torque_loss_factor"] if factor is None else factor
    t_idle = PHYS["torque_idle"]

    def torque(r):
        if r <= r_peak:
            return t_idle + (t_peak - t_idle) * (r - idle) / (r_peak - idle)
        if r <= r_p:
            return t_peak + (t_pow - t_peak) * (r - r_peak) / (r_p - r_peak)
        x = (r - r_p) / (lim - r_p)
        return p_w * (1 - 0.10 * x * x) / (r * 2 * math.pi / 60)

    rpms = sorted(set(range(idle, lim + 1, 100)) | {int(r_p)})
    return [(r, round(torque(r) * factor, 2)) for r in rpms]


def gearing(s, total):
    """ギア比（6 速）と最終比を返す: (GEAR_1..6 のリスト, FINAL, GEAR_R)。

    実効半径: AC の最終比は 1 つで、前後のタイヤ径が違う（前 0.315・後 0.355）。同じ車速で前輪は後輪の
    r_r / r_f = 0.355 / 0.315 = 1.127 倍で回る（12.7% の回転差）。前後で比を変えることはしない（AC は 1 つ）。
    回転差はセンターデフで吸収する（ロックは弱く DIFF["CENTRE"]、PRELOAD 0）。エンジン回転はセンターデフの入力で、
    トルク配分の重み（前 0.40）で前後の軸の回転を平均したものとみなす:
      r_eff = 1 / (share / r_f + (1 − share) / r_r) = 0.3379 m（AC の AWD の中の作りは資料が無く、仮定）。
    ゲームの drag400 で、速度の記録に段差・前後輪の空転が無いかを見る（設計書の Review Focus 4）。

    最終比: 6 速（PHYS gear_top = 1.000）・power_rpm 8,500 rpm で最高速 top_speed_kmh 130 km/h:
      FINAL = ω(8500) × r_eff / (v_top × gear_top)
    （リミッター 9,000 rpm では 130 × 9000/8500 ≈ 138 km/h。倍率 1・80 kW のときは前面 1.83 m² で 130 km/h に要る出力が
      約 45 kW、lut は 64 kW で、6 速でリミッターまで回った。×1.30・104 kW（2026-11-29）では前面 3.09 m²（K² 倍）で約 75 kW、
      lut は 83 kW（104 × 0.8）。130 km/h には届くが、釣り合いはリミッターの手前（top_speed で解く。机上 133.5 km/h。M1 の drag400 の
      6 速の加速度で較正すると、ゲームの抵抗は机上の約 1.03 倍・回転数あたりの速度は 2.5% 低く、約 131 km/h）
    1 速: アイドル（1,200 rpm）でクラッチをつないだまま、30% 勾配（θ = atan 0.30）を 1.5 m/s² で加速しながら登れる比:
      GEAR_1 = m (g (sin θ + c_rr) + a) × r_eff / (T_lut(idle) × FINAL)
      （m = TOTALMASS、c_rr = 0.015、T_lut は駆動損失を掛けた lut の値）。ピークトルクで見ると 6 速でも 30% を登れて
      比が決まらないので、つないだ直後のアイドルのトルクで見る。
    2〜5 速は 1 速と 6 速の間の等比。後退は −GEAR_1。"""
    share = s["awd_front_share"]
    r_eff = 1 / (share / (s["tyre_diameter_f"] / 2) + (1 - share) / (s["tyre_diameter_r"] / 2))
    w = s["power_rpm"] * 2 * math.pi / 60
    g6 = PHYS["gear_top"]
    final = round(w * r_eff / (s["top_speed_kmh"] / 3.6 * g6), 3)
    t_idle = dict(make_power_lut(s))[int(s["idle_rpm"])]
    th = math.atan(PHYS["grade"])
    need = total * (G * (math.sin(th) + PHYS["rolling_coeff"]) + PHYS["launch_accel"]) * r_eff
    g1 = need / (t_idle * final)
    n = int(s["gear_count"])
    step = (g1 / g6) ** (1 / (n - 1))
    ratios = [round(g1 / step ** i, 3) for i in range(n)]
    return ratios, final, -ratios[0]


RHO = 1.225          # 空気の密度（kg/m³、15 °C の海面）。top_speed の机上の計算だけで使う（AC は自分の値を使う）


def frontal_area(s):
    """前面面積 [m²] ≒ 全幅 ×（全高 − 地上高）。aero.ini の SPAN（CHORD 1）。長さから出すので倍率の 2 乗で増える。"""
    return s["width"] * (s["height"] - s["ground_clearance"])


def resist_n(s, total, kmh, crr=None):
    """平らな道を kmh で走るときの抵抗 [N]: 空気 ½ρ CD A v² ＋ 転がり c_rr m g（c_rr は省くと PHYS rolling_coeff、1 速の決め方と同じ値。
    ダートの見積もりは crr=PHYS["rolling_coeff_dirt"]）。"""
    v = kmh / 3.6
    c = PHYS["rolling_coeff"] if crr is None else crr
    return 0.5 * RHO * s["cd"] * frontal_area(s) * v * v + c * total * G


def top_speed(s, total, crr=None):
    """6 速での最高速の机上の値: (km/h, その回転数, リミッターで止まったか)。
    6 速で回転数を 1 rpm ずつ上げ、タイヤの駆動力（power.lut の駆動損失を掛けたトルク × 6 速 × FINAL / 実効半径）が
    抵抗（resist_n）を上回る最後の回転数の速度。リミッターまで上回ればリミッターの速度。
    AC の転がり抵抗（tyres.ini の ROLLING_RESISTANCE_*）と空気の密度は AC の中の式で、ここの c_rr・ρ とは違う（試走で確かめる）。"""
    ratios, final, _ = gearing(s, total)
    share = s["awd_front_share"]
    r_eff = 1 / (share / (s["tyre_diameter_f"] / 2) + (1 - share) / (s["tyre_diameter_r"] / 2))
    lut = make_power_lut(s)
    k = ratios[-1] * final

    def t_at(r):
        for (r0, t0), (r1, t1) in zip(lut, lut[1:]):
            if r0 <= r <= r1:
                return t0 + (t1 - t0) * (r - r0) / (r1 - r0)
        raise ValueError(r)

    lim = int(s["limiter_rpm"])
    best = None
    for rpm in range(int(s["idle_rpm"]), lim + 1):
        kmh = rpm * 2 * math.pi / 60 / k * r_eff * 3.6
        if t_at(rpm) * k / r_eff < resist_n(s, total, kmh, crr):
            break
        best = (kmh, rpm, rpm == lim)
    return best


# ---------------------------------------------------------------- 計算
def _axle(s):
    """前後軸それぞれの質量・ばね・減衰・タイヤ荷重の値。ばねの振動数は軸ごと（PHYS spring_freq_hz）。"""
    total = s["mass_body"] + s["driver_mass"]
    out = {}
    for ax, share in (("f", s["cg_front"]), ("r", 1 - s["cg_front"])):
        k = (2 * math.pi * PHYS["spring_freq_hz"][ax]) ** 2
        hub = PHYS["hub_mass_" + ax]
        wheel_mass = total * share / 2                  # 輪あたりの質量（ハブ込み）
        sprung = wheel_mass - hub
        rate = sprung * k
        defl = sprung * G / rate                        # 静的たわみ = g/(2πf)²
        fz0 = wheel_mass * G
        out[ax] = dict(wheel_mass=wheel_mass, sprung=sprung, rate=rate, defl=defl, fz0=fz0, hub=hub,
                       bump=2 * PHYS["damp_ratio_bump"] * math.sqrt(rate * sprung),
                       rebound=2 * PHYS["damp_ratio_rebound"] * math.sqrt(rate * sprung),
                       tyre_rate=fz0 / PHYS["tyre_deflection"],
                       r=s["tyre_diameter_" + ax] / 2)
    return total, out


def _geometry(s):
    """物理原点（重心）と kn5 原点（前後車軸の中点の真下の地面）の関係。物理ローカル = kn5 + GRAPHICS_OFFSET。
      y: 重心の高さぶん下げる（地面が物理 y = −cg_height）
      z: 前軸の物理 z = (1 − CG_LOCATION) × WB（AC の流儀）に kn5 の前軸 z（WB/2）を合わせる
    BASEY（前後で別）: 静止時の車輪中心（kn5 の高さ = その軸のタイヤ半径）の物理 y = −cg_height + r。
      後輪が大きいので後ろの BASEY が 0.040 高い。ROD_LENGTH = 静的たわみ + タイヤのつぶれ にすると
      静止時の車輪中心 = BASEY − (ROD_LENGTH − たわみ) = BASEY − つぶれ、接地点 = それ − (r − つぶれ) = −cg_height で、
      前後とも地面が kn5 の地面に来る → 床（kn5 の高さ ground_clearance）は前後とも地上高 ground_clearance（バスと同じ式）。"""
    d = _spec.derived(s)
    go = (0.0, -PHYS["cg_height"], (1 - s["cg_front"]) * s["wheelbase"] - d["axle_y_f"])
    basey = {"f": go[1] + d["r_f"], "r": go[1] + d["r_r"]}
    return d, go, basey


def roll_stiffness(s, ax, arb):
    """ロールの硬さ（N·m/rad）= Σ軸 (ばね / 2 + スタビ) × トレッド²。スタビは「左右の travel の差 × ARB」の力を左右へ逆向きに
    掛けると読んだ（AC の式は未確認。tools/ride_sim.py も同じ読み）。タイヤのたわみは入れない。"""
    return sum((ax[a]["rate"] / 2 + arb[a]) * s["track_" + a] ** 2 for a in "fr")


def roll_per_g(s, ax, arb, total):
    """1 g の横の加速度でのロール角（度）= 総重量 × g × 重心の高さ / ロールの硬さ（ロール軸の高さは入れない。大きめに出る）。"""
    return math.degrees(total * G * PHYS["cg_height"] / roll_stiffness(s, ax, arb))


def _arb(s, ax, total):
    """スタビ（N/m、輪の位置）を、PHYS の 1 g あたりのロール角と前の割合から逆算する（roll_stiffness の式）。"""
    kphi = total * G * PHYS["cg_height"] / math.radians(PHYS["roll_deg_per_g"])
    out = {}
    for a, sh in (("f", PHYS["roll_front_share"]), ("r", 1 - PHYS["roll_front_share"])):
        out[a] = round(sh * kphi / s["track_" + a] ** 2 - ax[a]["rate"] / 2, -1)
        if out[a] < 0:
            raise ValueError("ばねだけでロールが硬すぎる: %s" % a)
    return out


def _bump_stop(s, ax):
    """バンプストップの硬さ（N/m、軸ごと）: 1 輪のばね上に PHYS landing_g 倍の重さが掛かったとき、パッカーに当たってから
    bump_stop_travel で受け止める = (n g m − ばね × パッカーの位置) / 距離。パッカーの位置は travel（ばねの縮み）で
    静的たわみ + 縮み側のストローク（_suspensions_ini）。ダンパーとスタビの分は入れない（安全側）。"""
    out = {}
    for a in "fr":
        x = ax[a]
        packer = x["defl"] + s["travel_" + a] * s["travel_bump_share"]
        need = PHYS["landing_g"] * x["sprung"] * G - x["rate"] * packer
        out[a] = round(need / PHYS["bump_stop_travel"], -2)
    return out


def brake_split(s, decel_g=None):
    """前後のブレーキの配分（brakes.ini FRONT_SHARE。輪あたり 前 = MAX × share・後 = MAX × (1 − share) のトルク）を、減速度 decel_g
    （省くと PHYS brake_design_g）で前後が同時にロックする理想の配分から出す。止まるときの前の荷重の割合 = cg_front + a × 重心の高さ / WB、
    前の制動力の割合 = (share / r_f) / (share / r_f + (1 − share) / r_r) を等しくおく。"""
    a = PHYS["brake_design_g"] if decel_g is None else decel_g
    phi = s["cg_front"] + a * PHYS["cg_height"] / s["wheelbase"]
    r_f, r_r = s["tyre_diameter_f"] / 2, s["tyre_diameter_r"] / 2
    q = phi / (1 - phi) * r_f / r_r                     # share / (1 − share)
    return q / (1 + q)


# ---------------------------------------------------------------- 各ファイル
def _car_ini(s, d, go, total, exterior=False):
    pick = go[1] + s["ground_clearance"]                 # 床（箱の底）の物理 y
    deg, rack = steer_lock(s)
    lock = PHYS["steer_lock_wheel"]
    ex, ey, ez = PHYS["eye_cockpit"] if exterior else PHYS["eye"]
    _bx, by, bz = PHYS["eye"]                                     # ボンネットのカメラ・鏡は M1 の値のまま
    zf = d["axle_y_f"]
    return _ini([
        ("HEADER", [("VERSION", "extended-2")]),
        ("INFO", [("SCREEN_NAME", naming.CAR_TITLE if exterior else "Dash Emperor Buggy (M1 box)"),
                  ("SHORT_NAME", naming.SHORT_NAME)]),
        ("BASIC", [("GRAPHICS_OFFSET", _vec(*go)), ("GRAPHICS_PITCH_ROTATION", 0.0),
                   ("TOTALMASS", total), ("INERTIA", _vec(*PHYS["inertia_box"]))]),
        ("GRAPHICS", [("DRIVEREYES", _vec(ex, ey, ez)),
                      # 露出（2026-11-30 に自作の値へ。前の版は HT81S と同じ 22・31）。運転席は屋根の台座の下だが横が開いていて明るい
                      # ので車内を少し上げ、車外は白い車体が飛ばないよう少し下げる（仮定。ゲームの写真で見る）
                      ("ONBOARD_EXPOSURE", 24), ("OUTBOARD_EXPOSURE", 30),
                      # 完成イメージの見え方に近づけ、屋根の台座 Scoop plinth が視界の上端に映らないよう。2026-11-29 ユーザー決定（負 = 下向き）
                      ("ON_BOARD_PITCH_ANGLE", -14),
                      ("BUMPER_CAMERA_POS", _vec(0, _m(0.6), s["length"] / 2 - _m(0.2))),
                      ("BONNET_CAMERA_POS", _vec(0, by + 0.15, zf - 0.3)),
                      ("MIRROR_POSITION", _vec(0, by, bz + 0.5)),
                      ("VIRTUAL_MIRROR_ENABLED", 1), ("USE_ANIMATED_SUSPENSIONS", 0), ("SHAKE_MUL", 1),
                      ("FUEL_LIGHT_MIN_LITERS", 4),
                      ("BONNET_CAMERA_PITCH", -2.0), ("BUMPER_CAMERA_PITCH", -2.0)]),
        # 前輪の切れ角 deg とラックの変位 rack は steer_lock（前のダンパーに当たらない角度）
        ("CONTROLS", [("FFMULT", 1.0), ("STEER_ASSIST", 1.0), ("STEER_LOCK", lock),
                      ("STEER_RATIO", -round(lock / deg, 3)),
                      ("LINEAR_STEER_ROD_RATIO", round(abs(rack) / deg, 7))]),
        ("FUEL", [("CONSUMPTION", 0.003), ("FUEL", round(PHYS["fuel_l"] * 0.75)), ("MAX_FUEL", PHYS["fuel_l"])]),
        ("FUELTANK", [("POSITION", _vec(0, _m(-0.15), _m(-0.5) + go[2]))]),
        ("RIDE", [("PICKUP_FRONT_HEIGHT", round(pick, 5)), ("PICKUP_REAR_HEIGHT", round(pick, 5))]),
        ("RULES", [("MIN_HEIGHT", 0.1)]),          # 規則の値。倍率を掛けない（地上高は 0.286 で十分上）
        # ピットの秒数（2026-11-30 に自作の値へ。前の版は HT81S・Kunos と同じ 10・0.6・20・2・30）。仮定: 手工具でナット留めの 4 輪 14 秒、
        # 携行缶で 1 L 0.5 秒、パイプの枠の車体 25 秒、むき出しのエンジン 3、長いアームの足まわり 40
        ("PIT_STOP", [("TYRE_CHANGE_TIME_SEC", 14), ("FUEL_LITER_TIME_SEC", 0.5), ("BODY_REPAIR_TIME_SEC", 25),
                      ("ENGINE_REPAIR_TIME_SEC", 3), ("SUSP_REPAIR_TIME_SEC", 40)]),
    ])


def _suspensions_ini(s, basey, ax):
    """suspensions.ini。ストロークの端（バンプストップ・パッカー）の決め方:

    AC の travel（Lua の suspensionTravel、パッカーの PACKER_RANGE）は「ばねの縮み」= ばねの力が 0 の位置からの長さと読む。
    根拠（2026-11-29。推測を含む）:
      - この車の試走 1 本目の静止の travel は 前 0.116・後 0.112。計算の静的たわみ（ばね上の荷重 / SPRING_RATE）は前後とも 0.110。
        ほぼ一致し、ROD_LENGTH（0.120 = たわみ＋タイヤのつぶれ 0.010）とは合わない。
      - Kunos の ks_audi_sport_quattro（refs/borrowed、ゲーム PC から読み取りで写した）は ROD_LENGTH が静的たわみと一致する
        （前 0.080 対 0.0797、後 0.058 対 0.0585）。Kunos は ROD_LENGTH を「静止で設計の位置に来るばねの縮み」として置いている。
        その PACKER_RANGE は 前 0.100・後 0.160（たわみ＋0.020・＋0.10）で、ini の注記は「Total suspension movement range, before
        hitting packers」。
      - 一方 ks_mazda_mx5_nd は 前 たわみ 0.229・PACKER_RANGE 0.200、後 0.177・0.160 で、この読みだと静止でパッカーに少し乗る
        （意図したバンプラバーかもしれないが、確かめていない）。したがって「PACKER_RANGE は travel と同じ物差し」は推測。
      - バス MOD（~/Documents/develop/ac_kanachu_bus/tools/physics.py）は PACKER_RANGE 0.2 の決め打ちで、根拠にならない。
      - 1 本目の travel は 前 −0.021〜0.231 まで動いた（芝・縁石の上を含む）。旧 PACKER_RANGE 0.14 を大きく超えたのは、
        BUMP_STOP_RATE で押し込んだと読める（読みを否定しない）。
    そこでパッカーは、設計のストロークの縮み側の端（静止から travel × share = 前 0.14・後 0.15 縮んだ所）で効くよう
    PACKER_RANGE = 静的たわみ ＋ travel × share（前 0.250・後 0.260）にする。以前の travel × share（0.14）は静止から +0.03 で効いていた。
    BUMPSTOP_UP / BUMPSTOP_DN は Kunos の注記どおり「設計の 0（BASEY の位置）からの上下の距離」と読み、travel × share・
    travel × (1 − share) のまま。静止は設計の位置よりタイヤのつぶれ 0.010 だけ下なので、上の端は静止から約 0.15。これも推測。"""
    total = s["mass_body"] + s["driver_mass"]
    arb, bs = _arb(s, ax, total), _bump_stop(s, ax)
    (fb_v, fb_k), (fr_v, fr_k) = PHYS["damp_fast_bump"], PHYS["damp_fast_rebound"]
    out = [
        ("HEADER", [("VERSION", 4)]),
        ("_EXTENSION", [("TORQUE_MODE_EX", 2), ("FIX_PROGRESSIVE_RATE", 1)]),
        ("BASIC", [("WHEELBASE", s["wheelbase"]), ("CG_LOCATION", s["cg_front"])]),
        ("ARB", [("FRONT", arb["f"]), ("REAR", arb["r"])]),
    ]
    share = s["travel_bump_share"]
    for sec, a, w in (("FRONT", "f", "LF"), ("REAR", "r", "LR")):
        x = ax[a]
        rod = x["defl"] + PHYS["tyre_deflection"]       # = 静的たわみ + タイヤのつぶれ（_geometry）
        pts = _points(s, w)
        tr = s["travel_" + a]
        out.append((sec, [("TYPE", "DWB"), ("BASEY", round(basey[a], 5)), ("TRACK", s["track_" + a]),
                          ("ROD_LENGTH", round(rod, 5)), ("HUB_MASS", x["hub"]), ("RIM_OFFSET", 0.0)]
                    + [(k, _vec(*v)) for k, v in pts.items()]
                    + [("TOE_OUT", 0.0), ("STATIC_CAMBER", 0.0),
                       ("SPRING_RATE", round(x["rate"])), ("PROGRESSIVE_SPRING_RATE", 0),
                       ("BUMP_STOP_RATE", bs[a]), ("BUMPSTOP_UP", round(tr * share, 5)),
                       ("BUMPSTOP_DN", round(tr * (1 - share), 5)), ("PACKER_RANGE", round(x["defl"] + tr * share, 5)),
                       ("DAMP_BUMP", round(x["bump"])), ("DAMP_FAST_BUMP", round(x["bump"] * fb_k)),
                       ("DAMP_FAST_BUMPTHRESHOLD", fb_v),
                       ("DAMP_REBOUND", round(x["rebound"])), ("DAMP_FAST_REBOUND", round(x["rebound"] * fr_k)),
                       ("DAMP_FAST_REBOUNDTHRESHOLD", fr_v)]))
    out += [
        ("GRAPHICS_OFFSETS", [(k, 0.0) for k in ("WHEEL_LF", "SUSP_LF", "WHEEL_RF", "SUSP_RF",
                                                 "WHEEL_LR", "SUSP_LR", "WHEEL_RR", "SUSP_RR")]),
        # 足まわりの傷み（2026-11-30 に自作の値へ。前の版は HT81S と同じ 40・0.0004・0.05・1）。仮定: オフロードの太いアームは
        # 50 km/h までの当たりでは曲がらず、曲がり方も小さめ。ログは配る版では出さない（DEBUG_LOG 0）
        ("DAMAGE", [("MIN_VELOCITY", 50), ("GAIN", 0.0003), ("MAX_DAMAGE", 0.04), ("DEBUG_LOG", 0)]),
    ]
    return _ini(out)


def _tyres_ini(s, ax):
    """tyres.ini。値と決め方は tools/tyres.py（ダートのブロックタイヤ、2026-11-30 M5 に自作の値へ作り直した）。"""
    secs = [("HEADER", [("VERSION", 10)]), ("VIRTUALKM", [("USE_LOAD", 1)]), ("COMPOUND_DEFAULT", [("INDEX", 0)])]
    secs += tyres.sections(s, ax, {"f": PHYS["wheel_inertia_f"], "r": PHYS["wheel_inertia_r"]})
    return _ini(secs)


def _drivetrain_ini(s, total):
    """節とキーの並びは Kunos の ks_audi_sport_quattro（AWD）の drivetrain.ini と同じ。
    [AWD] FRONT_SHARE は百分率（quattro は 50）。[DIFFERENTIAL] は quattro と同じく 0 にし、差動は [AWD] で決める。"""
    ratios, final, rev = gearing(s, total)
    n = int(s["gear_count"])
    awd = [("FRONT_SHARE", round(s["awd_front_share"] * 100))]
    for name in ("FRONT", "CENTRE", "REAR"):
        p, c, pre = DIFF[name]
        awd += [(name + "_DIFF_POWER", p), (name + "_DIFF_COAST", c), (name + "_DIFF_PRELOAD", pre)]
    return _ini([
        ("HEADER", [("VERSION", 3)]),
        ("TRACTION", [("TYPE", s["drive"])]),
        ("GEARS", [("COUNT", n), ("GEAR_R", rev)] + [("GEAR_%d" % (i + 1), g) for i, g in enumerate(ratios)]
         + [("FINAL", final)]),
        ("DIFFERENTIAL", [("POWER", 0.0), ("COAST", 0.0), ("PRELOAD", 0)]),
        ("AWD", awd),
        # シーケンシャル: H シフターは使わない
        ("GEARBOX", [("CHANGE_UP_TIME", 100), ("CHANGE_DN_TIME", 150), ("AUTO_CUTOFF_TIME", 100),
                     ("SUPPORTS_SHIFTER", 0 if s["gearbox"] == "sequential" else 1),
                     # 変速の窓（2026-11-30 に自作の値へ。前の版は HT81S と同じ 1000・0.4）。仮定: シーケンシャルのドグは回転を合わせなくても
                     # 入りやすいので窓を広く（1,200 rpm）、操作の影響は小さく（0.3）
                     ("VALID_SHIFT_RPM_WINDOW", 1200), ("CONTROLS_WINDOW_GAIN", 0.3), ("INERTIA", PHYS["gearbox_inertia"])]),
        ("CLUTCH", [("MAX_TORQUE", 250)]),
        ("AUTOCLUTCH", [("UPSHIFT_PROFILE", "NONE"), ("DOWNSHIFT_PROFILE", "DOWNSHIFT_PROFILE"),
                        ("USE_ON_CHANGES", 1), ("MIN_RPM", 2000), ("MAX_RPM", 3000), ("FORCED_ON", 0)]),
        ("UPSHIFT_PROFILE", [("POINT_0", 20), ("POINT_1", 60), ("POINT_2", 100)]),
        ("DOWNSHIFT_PROFILE", [("POINT_0", 30), ("POINT_1", 120), ("POINT_2", 200)]),
        ("AUTOBLIP", [("ELECTRONIC", 1), ("POINT_0", 10), ("POINT_1", 100), ("POINT_2", 130), ("LEVEL", 0.6)]),
        ("DAMAGE", [("RPM_WINDOW_K", 100)]),
        ("AUTO_SHIFTER", [("UP", PHYS["shift_up_rpm"]), ("DOWN", PHYS["shift_down_rpm"]), ("SLIP_THRESHOLD", 0.95),
                          ("GAS_CUTOFF_TIME", 0.1)]),
    ])


def _coast_line(s):
    """engine.ini の COAST_DATA: アイドルで 6 N·m（仮定）、リミッターで PHYS engine_coast_nm を通る直線（COAST = 2 乗の項は 0）。"""
    idle, lim, top = s["idle_rpm"], s["limiter_rpm"], PHYS["engine_coast_nm"]
    c1 = (top - 6.0) / (lim - idle)
    return [("COAST0", round(6.0 - c1 * idle, 3)), ("COAST1", round(c1, 6)), ("COAST", 0)]


def _engine_ini(s):
    lim = s["limiter_rpm"]
    return _ini([
        ("HEADER", [("VERSION", 1), ("POWER_CURVE", "power.lut"), ("COAST_CURVE", "FROM_COAST_REF")]),
        # ALTITUDE_SENSITIVITY: 自然吸気の出力は空気の密度に比例し、標準大気で 1,000 m 上がると密度が 9.6% 減る → 0.096（1,000 m あたりの
        # 出力の減りと読んだ。単位は未確認）。LIMITER_HZ: 点火を切る周期。9,000 rpm でクランク 150 回転/秒の 5 回転ごと → 30 Hz（仮定）。
        # 前の版は HT81S・Kunos と同じ 0.1・40
        ("ENGINE_DATA", [("ALTITUDE_SENSITIVITY", 0.096), ("INERTIA", PHYS["engine_inertia"]), ("LIMITER", lim),
                         ("LIMITER_HZ", 30), ("MINIMUM", s["idle_rpm"])]),
        ("COAST_REF", [("RPM", lim), ("TORQUE", PHYS["engine_coast_nm"]), ("NON_LINEARITY", 0)]),
        # COAST_DATA（エンジンブレーキ = COAST0 + COAST1 × rpm + COAST × rpm²。COAST_CURVE が FROM_COAST_REF なので使われないとみなした）:
        # COAST_REF と合う直線（アイドルで 6 N·m・リミッターで engine_coast_nm）にした。前の版は Kunos・HT81S と同じ 0・0・1.5e-06
        ("COAST_DATA", _coast_line(s)),
        ("DAMAGE", [("RPM_THRESHOLD", lim + 400), ("RPM_DAMAGE_K", 0.5)]),
    ])


BRAKE_TEMP_CURVE = [(0, 0.88), (120, 0.95), (220, 1.0), (420, 1.0), (520, 0.93), (620, 0.8), (720, 0.62), (800, 0.5)]


def _brakes_ini(s, total):
    """MAX_TORQUE はバスの読み方（輪あたり 前 = MAX×share・後 = MAX×(1−share)）。前後で半径が違うので
    制動力の合計 2·MAX·(share/r_f + (1−share)/r_r) = m g × brake_decel_g から MAX を出す。配分 share は brake_split（ダートの 0.80 g）。"""
    sh = round(brake_split(s), 2)
    r_f, r_r = s["tyre_diameter_f"] / 2, s["tyre_diameter_r"] / 2
    mx = round(total * G * PHYS["brake_decel_g"] / (2 * (sh / r_f + (1 - sh) / r_r)))
    # ディスクの温度（°C）→ 効きの倍率（2026-11-30 に自作の形へ作り直した。前の版は HT81S と同じ表）。仮定: 公道用のパッド。
    # 冷えて 0.88、220 °C で 1.00、420 °C まで保ち、その先は熱で落ちて 800 °C で 0.50
    curve = "(|" + "|".join("%s=%s" % (_f(c), _f(m)) for c, m in BRAKE_TEMP_CURVE) + "|)"
    return _ini([
        ("HEADER", [("VERSION", 1)]),
        ("DATA", [("MAX_TORQUE", mx), ("FRONT_SHARE", sh), ("HANDBRAKE_TORQUE", round(mx * 0.6, -1)),
                  ("COCKPIT_ADJUSTABLE", 0), ("ADJUST_STEP", 0.5)]),
        # COOL_SPEED_FACTOR（速さで増える冷え）: 車輪がむき出しで、ディスクに風が当たる。前は後ろより大きく（仮定。前の版は HT81S と同じ
        # 0.015・0.010）。COOL_TRANSFER・TORQUE_K は神奈中バス MOD で決めた値のまま（HT81S とは違う）
        ("TEMPS_FRONT", [("COOL_TRANSFER", 0.013), ("TORQUE_K", 0.15), ("PERF_CURVE", curve),
                         ("COOL_SPEED_FACTOR", 0.021)]),
        ("TEMPS_REAR", [("COOL_TRANSFER", 0.009), ("TORQUE_K", 0.20), ("PERF_CURVE", curve),
                        ("COOL_SPEED_FACTOR", 0.016)]),
    ])


def _aero_ini(s, go):
    area = frontal_area(s)                                           # 前面面積（CHORD 1 × SPAN）
    return _ini([
        ("HEADER", [("VERSION", 3)]),
        ("WING_0", [("NAME", "BODY"), ("CHORD", 1), ("SPAN", round(area, 3)),
                    ("POSITION", _vec(0, (s["height"] + s["ground_clearance"]) / 2 + go[1], 0)),
                    ("LUT_AOA_CL", "wing_body_AOA_CL.lut"), ("LUT_GH_CL", ""), ("CL_GAIN", 0),
                    ("LUT_AOA_CD", "wing_body_AOA_CD.lut"), ("LUT_GH_CD", ""), ("CD_GAIN", 1), ("ANGLE", 0),
                    # 壊れたときに足す抵抗（ZONE_*_CD）: 前が潰れると前面の形が崩れるので最も大きく、横はパイプのバンパー・翼端板が
                    # 曲がる分、後ろはエンジンがむき出しで形が変わりにくい（仮定。前の版は HT81S と同じ 0.005・0.01）。持ち上がりは足さない
                    ("ZONE_FRONT_CL", 0), ("ZONE_FRONT_CD", 0.008), ("ZONE_REAR_CL", 0), ("ZONE_REAR_CD", 0.003),
                    ("ZONE_LEFT_CL", 0), ("ZONE_LEFT_CD", 0.006), ("ZONE_RIGHT_CL", 0), ("ZONE_RIGHT_CD", 0.006),
                    ("YAW_CL_GAIN", 0)]),
    ])


def plan_ratio(s):
    """上から見た面積 / 前面面積（AERO_ANGLES の注釈）。"""
    return s["length"] * PHYS["body_w"] / frontal_area(s)


def _body_cd_lut(s):
    r = plan_ratio(s)
    return [(a, round(s["cd"] * (abs(math.cos(math.radians(a))) + r * abs(math.sin(math.radians(a)))), 4)) for a in AERO_ANGLES]


def _body_cl_lut(s):
    r = plan_ratio(s)
    out = []
    for a in AERO_ANGLES:
        if a == 0:
            continue                                   # 0° は前後の点の間（0）で足りる
        x = math.radians(a)
        out.append((a, round(s["cd"] * r * math.sin(x) * abs(math.sin(x)) * math.cos(x), 4)))
    return out


# 運転席の作者の文字盤（design/cockpit/report.md「文字盤の角度と針の初期位置」）。運転席から見て 12 時が 0°、時計回りが +。
# 針は .blend で静止値を指す姿勢で作ってある。RPM・TEMP は (静止値, 静止の角度, 目盛りの終わりの値, その角度)、
# FUEL は (E の角度, F の角度, 静止（⅛）の角度)
DIALS = {"RPM": (0, -132.0, 10000, 132.0), "TEMP": (40, -90.0, 120, 90.0), "FUEL": (-90.0, 90.0, -67.5)}


def _analog_ini():
    """針の設定（Kunos の ks_audi_sport_quattro・ks_mazda_mx5_nd の analog_instruments.ini と同じ並び）。
    AC は値 MIN_VALUE のときに ZERO 度、そこから値 1 あたり STEP 度、ノードのローカル Z まわりに回す（tools/kn5_axes.py で Z は
    運転手から遠ざかる向きにしてあるので、運転手から見て + が時計回り。バス MOD と同じ流儀で、ゲームで確認済みなのは ZERO=0 の形）。
    - 回転計 ARROW_RPM: 0 r/min が −132°（静止）、10,000 r/min が +132° → ZERO 0・STEP 264/10000 = 0.0264 度/rpm。
    - 水温計 ARROW_TEMP（AC の [WATER_TEMP]、値は °C）: 40 °C が −90°（静止）、120 °C が +90° → MIN_VALUE 40・ZERO 0・STEP 2.25 度/°C。
    - 燃料計 ARROW_FUEL（[FUEL_INDICATOR]、値はリットル。借り物の STEP × MAX_FUEL が振れ幅の度になる: MX-5 −2.0222 × 45 = −91°、
      quattro 0.95 × 90 = 85.5°）: E（0 L）が −90°、F（MAX_FUEL 30 L）が +90° → STEP 180/30 = 6 度/L。針は ⅛（−67.5°）で
      静止しているので、0 L のときの角度は静止から −22.5° → ZERO −22.5（ZERO が STEP と同じ向きに足されることはゲームで未確認）。
    - 油圧計 ARROW_OIL: AC の analog_instruments.ini に油圧の項目が無いので動かさない（静止の 0 kPa のまま）。"""
    rpm0, rpm_a0, rpm1, rpm_a1 = DIALS["RPM"]
    t0, t_a0, t1, t_a1 = DIALS["TEMP"]
    e_a, f_a, rest_a = DIALS["FUEL"]
    return _ini([
        ("RPM_INDICATOR", [("OBJECT_NAME", "ARROW_RPM"), ("ZERO", 0), ("MIN_VALUE", rpm0),
                           ("STEP", round((rpm_a1 - rpm_a0) / (rpm1 - rpm0), 6)), ("OBJECT_NAME_MAX", "")]),
        ("WATER_TEMP", [("OBJECT_NAME", "ARROW_TEMP"), ("ZERO", 0), ("MIN_VALUE", t0),
                        ("STEP", round((t_a1 - t_a0) / (t1 - t0), 6)),
                        # AC は [WATER_TEMP] に LUT が無いと `KEY_NOT_FOUND: [WATER_TEMP] LUT` を出す（M3〜M5 の試走のログ）。
                        # LUT は「°C=静止からの角度」。文字盤は 40 °C が −90°（静止）・120 °C が +90° で等分なので 2 点の直線で足りる
                        ("LUT", "(%s=0|%s=%s)" % (_f(t0), _f(t1), _f(t_a1 - t_a0)))]),
        ("FUEL_INDICATOR", [("OBJECT_NAME", "ARROW_FUEL"), ("ZERO", round(e_a - rest_a, 6)), ("MIN_VALUE", 0),
                            ("STEP", round((f_a - e_a) / PHYS["fuel_l"], 6)), ("OBJECT_NAME_MAX", "")]),
    ])


def _cameras_ini(s, d):
    """F6 の 6 台（AC は 6 台まで読む。バスの調べ）。kn5 座標。小さな車なので車のまわりに近く置く。"""
    H, L = s["height"], s["length"]

    def cam(pos, fwd, fov, exp, snd):
        n = math.sqrt(sum(c * c for c in fwd)); f = [c / n for c in fwd]
        up = [-f[1] * f[0], 1 - f[1] * f[1], -f[1] * f[2]]
        m = math.sqrt(sum(c * c for c in up)); up = [c / m for c in up]
        return [("POSITION", _vec(*pos)), ("FORWARD", _vec(*f)), ("UP", _vec(*up)), ("FOV", fov),
                ("EXPOSURE", exp), ("EXTERNAL_SOUND", snd)]

    zf, zr = d["axle_y_f"], d["axle_y_r"]
    m = _m                                    # 直書きの距離は倍率 1 の値（車の大きさに合わせて K 倍）
    cams = [
        cam((0, H + m(0.4), -L / 2 - m(2.5)), (0, -0.25, 0.97), 60, 27, 1),          # 後ろ上から前
        cam((m(1.3), m(0.5), zf + m(0.6)), (-0.6, -0.15, -0.78), 60, 25, 1),         # 前の左外から車体を見る
        cam((m(-1.3), m(0.5), zf + m(0.6)), (0.6, -0.15, -0.78), 60, 25, 1),         # 前の右外
        cam((m(1.5), m(0.4), zf), (-1, -0.1, 0), 50, 25, 1),                          # 前輪の左横（足まわり）
        cam((m(1.5), m(0.4), zr), (-1, -0.1, 0), 50, 25, 1),                          # 後輪の左横
        cam((0, m(0.6), L / 2 + m(2.0)), (0, -0.1, -1), 60, 27, 1),                   # 前から後ろ
    ]
    return _ini([("CAMERA_%d" % i, c) for i, c in enumerate(cams)])


def _colliders_ini(s, d, go):
    """箱の底の薄い板（バスと同じ作り）。底面は kn5 の高さ ground_clearance。幅は M1 の箱、長さは全長 − 0.4（倍率 1 の値。厚さとも K 倍）。"""
    t = _m(0.1)
    return _ini([("COLLIDER_0", [("CENTRE", _vec(0, s["ground_clearance"] + t / 2 + go[1], go[2])),
                                  ("SIZE", _vec(PHYS["body_w"], t, s["length"] - _m(0.4))),
                                  ("GROUND_ENABLE", 1)])])


def _setup_ini(n_gears):
    """n_gears: 前進の段数。ギア比の節（[GEARS]・[GEAR_n]、own_values）を足す。無いと AC が GEAR COULD NOT FIND GEAR_n を出す。"""
    def pr(n, x, y):
        # 空気圧の幅（psi）: ダートの既定 13 psi（tools/tyres.py P_STATIC）の前後。下は 8（砂・泥で接地を広げる）、上は 22（舗装・高速）
        return (n, [("SHOW_CLICKS", 0), ("TAB", "TYRES"), ("NAME", "Pressure " + n[-2:]), ("MIN", 8), ("MAX", 22),
                    ("STEP", 1), ("POS_X", x), ("POS_Y", y), ("HELP", "HELP_%s_PRESSURE" % n[-2:])])
    return _ini([
        ("DISPLAY_METHOD", [("SHOW_CLICKS", 1)]),
    ] + own_values.gear_setup_sections(n_gears) + [
        pr("PRESSURE_LF", 0, 2), pr("PRESSURE_RF", 1, 2), pr("PRESSURE_LR", 0, 4), pr("PRESSURE_RR", 1, 4),
        ("FUEL", [("SHOW_CLICKS", 0), ("TAB", "GENERIC"), ("NAME", "Fuel"), ("MIN", 2), ("MAX", PHYS["fuel_l"]),
                  ("STEP", 1), ("POS_X", 0.5), ("POS_Y", 0), ("HELP", "HELP_FUEL")]),
        ("BRAKE_POWER_MULT", [("SHOW_CLICKS", 0), ("TAB", "GENERIC"), ("NAME", "Brake power"), ("MIN", 80),
                              ("MAX", 100), ("STEP", 1), ("POS_X", 0.5), ("POS_Y", 1), ("HELP", "HELP_BRAKE_POWER_MULT")]),
    ])


def _damage_ini():
    # 2026-11-30 に自作の値へ（前の版は HT81S・Kunos と同じ 0・20・20・20・80）。仮定: パイプのバンパーが当たるので 4 km/h まではこすり傷が付かず、
    # 30 km/h で最大。INITIAL_LEVEL は意味を確かめられず仮置き（25）。キャノピーはガラスでなく樹脂なので 25 km/h から割れ始め 90 km/h で全部
    secs = [("SCRATCHES", [("MIN_SPEED", 4), ("MAX_SPEED", 30)]), ("DAMAGE", [("INITIAL_LEVEL", 25)])]
    for z in ("FRONT", "REAR", "LEFT", "RIGHT", "CENTER"):
        secs.append(("DAMAGE_GLASS_" + z, [("MIN_SPEED", 25), ("FULL_SPEED", 90)]))
    secs.append(("OSCILLATIONS", [("ENABLED", 0)]))
    return _ini(secs)


def build(out_dir, lods=None):
    """data/ 一式を out_dir に書き、書いたファイル名の一覧を返す。lods は [(ファイル, IN, OUT), ...]（既定は主 kn5 の 1 段、M1 の箱）。"""
    lods = lods or [(CAR_KN5, 0, 2000)]
    s = _spec.load()
    d, go, basey = _geometry(s)
    total, ax = _axle(s)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    exterior = lods is not None and lods is EXTERIOR_LODS
    eye = PHYS["eye_cockpit"] if exterior else PHYS["eye"]
    files = {
        "car.ini": _car_ini(s, d, go, total, exterior=exterior),
        "suspensions.ini": _suspensions_ini(s, basey, ax),
        "tyres.ini": _tyres_ini(s, ax),
        "drivetrain.ini": _drivetrain_ini(s, total),
        "engine.ini": _engine_ini(s),
        "brakes.ini": _brakes_ini(s, total),
        "aero.ini": _aero_ini(s, go),
        "electronics.ini": _ini([
            # ABS・TC は付けない（PRESENT 0）。値は、付けたときのダート向け（2026-11-30 に自作の値へ。前の版は HT81S と同じ）: 緩い路面では
            # 力が最大になる滑り率が舗装より大きい（0.15〜0.25 と言われる）ので 0.17・0.18、働く速さは簡単な装置として 120・80 Hz、TC は 10 km/h から
            ("ABS", [("SLIP_RATIO_LIMIT", 0.17), ("CURVE", ""), ("PRESENT", 1 if s["abs"] else 0),
                     ("ACTIVE", 1 if s["abs"] else 0), ("RATE_HZ", 120)]),
            ("TRACTION_CONTROL", [("SLIP_RATIO_LIMIT", 0.18), ("CURVE", ""), ("PRESENT", 0), ("ACTIVE", 0),
                                  ("RATE_HZ", 80), ("MIN_SPEED_KMH", 10)])]),
        "damage.ini": _damage_ini(),
        "setup.ini": _setup_ini(int(s["gear_count"])),
        # セットアップのギア比の候補（段ごとの ratios_n.rto。今の比を必ず含む。own_values.ratio_files）
        **own_values.ratio_files(gearing(s, total)[0]),
        "lods.ini": _ini([("COCKPIT_HR", [("DISTANCE_SWITCH", own_values.cockpit_switch(lods))])] +
                         [("LOD_%d" % i, [("FILE", f), ("IN", a), ("OUT", b)]) for i, (f, a, b) in enumerate(lods)]),
        "colliders.ini": _colliders_ini(s, d, go),
        "cameras.ini": _cameras_ini(s, d),
        # M1 の箱には針・鏡・灯火のノードが無いので中身は空。外装（M3 の運転席つき）は ARROW_RPM・ARROW_TEMP・ARROW_FUEL を動かす
        "analog_instruments.ini": _analog_ini() if exterior else "; M1 の箱には針が無い\n",
        "dash_cam.ini": _ini([("DASH_CAM", [("POS", _vec(eye[0], eye[1], eye[2] + 0.04)), ("EXP", 26)])]),
        "mirrors.ini": "; M1 の箱には鏡が無い\n",
        # 外装は灯火（LIGHT_HEAD/TAIL/BRAKE。tools/lights.py）。M1 の箱には灯火のノードが無いのでヘッダだけ
        "lights.ini": lights.lights_ini() if exterior else _ini([("HEADER", [("VERSION", 3)])]),
        # 係数はこの車の最高速・タイヤの大きさから決めた自作の値（own_values.sounds_sections。2026-11-30 に作り直した）
        "sounds.ini": _ini(own_values.sounds_sections(s)),
        "ambient_shadows.ini": _ini([("SETTINGS", [("WIDTH", round(s["width"] * 0.62, 2)),
                                                    ("LENGTH", round(s["length"] * 0.72, 2))])]),
        "ai.ini": _ini([
            ("HEADER", [("VERSION", 4)]),
            ("GEARS", [("UP", PHYS["shift_up_rpm"]), ("DOWN", PHYS["shift_down_rpm"]), ("SLIP_THRESHOLD", 0.95),
                       ("GAS_CUTOFF_TIME", 0.1)]),
            # AI（2026-11-30 に自作の値へ。前の版は HT81S と同じ 3.0・0.96・1.7）。仮定: ダートのタイヤは横 0.93 で、配分 0.58 では舗装の強い
            # 制動で後輪が先にロックするので、早めに穏やかに止める（BRAKE_HINT 0.90）。アクセルの踏み方も穏やかに（2.6）、舵は少し弱く（1.6）
            ("PEDALS", [("GASGAIN", 2.6), ("BRAKE_HINT", 0.90), ("TRAIL_HINT", 1)]),
            ("LOOKAHEAD", [("BASE", 30), ("GAS_BRAKE_LOOKAHEAD", 0)]),
            ("STEER", [("STEER_GAIN", 1.6)]),
            ("ULTRA_GRIP", [("VALUE", 1.0)]),
            ("PHYSICS_HINTS", [("AERO_HINT", 1)]),
            ("TYRES", [("HINT", 1.0)])]),
        "fuel_cons.ini": _ini([("FUEL_EVAL", [("KM_PER_LITER", 10)])]),
    }
    luts = {
        "power.lut": _lut(make_power_lut(s), crlf=True),
        **{n: _lut(pts) for n, pts in tyres.luts().items()},     # 摩耗（前・後）と温度（tools/tyres.py）
        "wing_body_AOA_CD.lut": _lut(_body_cd_lut(s)),
        "wing_body_AOA_CL.lut": _lut(_body_cl_lut(s)),
    }
    names = []
    for n, t in {**files, **luts}.items():
        (out / n).write_text(t, encoding="utf8", newline="")
        names.append(n)
    return names


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="build/data")
    a = ap.parse_args()
    for n in build(a.out):
        print(n)
