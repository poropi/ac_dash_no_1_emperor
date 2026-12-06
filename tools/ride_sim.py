#!/usr/bin/env python3
"""止まった車の揺れの収まり（設計書 §8 の 2「2 秒以内」）を机上で確かめる、車全体の上下の模型。

ゲームの susp モード（tools/ac/EmperorProbe）と同じ流れ: 止まった車の 4 輪の位置に上下の力を加えて、travel を静止から約 0.10 m
（または左右で逆向き）動かし、力をなだらかに抜いてから、収まるまでの時間を測る。収まりの閾値は M5 の照合と同じ
（4 輪の travel が最終値 ±1 mm、ピッチ・ロールが ±0.05° に入り、そのまま出ない。docs/progress/m5_report.md の §8 の 2）。

模型（自分で組んだ。AC の中の式ではない）:
- 車体: 上下 z・ピッチ θ（前が上 +）・ロール φ（左が上 +）。ばね上の質量 = TOTALMASS − ばね下 4 輪。慣性は AC と同じ箱
  （car.ini INERTIA の幅・高さ・長さ、質量 TOTALMASS）の I = m (a² + b²) / 12。
- 輪: ばね下（HUB_MASS）の上下。タイヤは縦ばね RATE と減衰 DAMP の一方向（地面から離れると力 0）。
- ばね: SPRING_RATE × travel（travel = ばねの縮み。静止で静的たわみ）。
- ダンパー: 縮み DAMP_BUMP・伸び DAMP_REBOUND。速さが DAMP_FAST_*THRESHOLD を超えた分は DAMP_FAST_*（折れ線で続く）。
- スタビ: 軸ごとに ARB × (travel 左 − travel 右) を左右に逆向き（AC の式は未確認。輪の位置での N/m と読んだ）。
- パッカー: travel > PACKER_RANGE で BUMP_STOP_RATE。伸び側は静止から BUMPSTOP_DN の所で同じ硬さの止め（読みは physics._suspensions_ini）。
- 輪の位置: 重心から前 (1 − CG_LOCATION) × WB、後 CG_LOCATION × WB、左右 ± TRACK / 2（前後はばね上の重心からに直す）。
限界: 車輪の前後・横の動き（ブレーキで止めたタイヤの横滑り）とアームの角度は入れていない。M5 の「引き上げた後に後輪が伸びたまま
止まる」（タイヤが横に滑れない、と推測）はこの模型には出ない。

使い方: python3 tools/ride_sim.py [data のフォルダ]（省くと build/dash_emperor/data）
"""
import math
import sys
from pathlib import Path

import physics

G = 9.81
WHEELS = ("LF", "RF", "LR", "RR")
TRAVEL_TOL = 0.001
ANGLE_TOL = 0.05        # 度
DISP = 0.10             # 力で動かす travel（m）
HOLD_S, RAMP_S, AFTER_S = 3.0, 0.5, 5.0
DT = 2e-4


def load(data):
    data = Path(data)
    car = physics.read_ini(data / "car.ini"); sus = physics.read_ini(data / "suspensions.ini")
    ty = physics.read_ini(data / "tyres.ini")
    total = float(car["BASIC"]["TOTALMASS"])
    w, h, l = (float(v) for v in car["BASIC"]["INERTIA"].split(","))
    wb = float(sus["BASIC"]["WHEELBASE"]); cg = float(sus["BASIC"]["CG_LOCATION"])
    p = {"total": total, "Ixx": total * (w * w + h * h) / 12, "Iyy": total * (h * h + l * l) / 12, "wheels": []}
    hubs = 0
    for i, name in enumerate(WHEELS):
        S = sus["FRONT" if i < 2 else "REAR"]; T = ty["FRONT" if i < 2 else "REAR"]
        hub = float(S["HUB_MASS"]); hubs += hub
        x = (1 - cg) * wb if i < 2 else -cg * wb
        y = float(S["TRACK"]) / 2 * (1 if i % 2 == 0 else -1)
        share = cg if i < 2 else 1 - cg
        sprung_w = total * share / 2 - hub
        k = float(S["SPRING_RATE"])
        p["wheels"].append(dict(
            name=name, x=x, y=y, hub=hub, k=k, sag=sprung_w * G / k,
            cb=float(S["DAMP_BUMP"]), cfb=float(S["DAMP_FAST_BUMP"]), tb=float(S["DAMP_FAST_BUMPTHRESHOLD"]),
            cr=float(S["DAMP_REBOUND"]), cfr=float(S["DAMP_FAST_REBOUND"]), tr=float(S["DAMP_FAST_REBOUNDTHRESHOLD"]),
            arb=float(sus["ARB"]["FRONT" if i < 2 else "REAR"]), packer=float(S["PACKER_RANGE"]),
            bs=float(S["BUMP_STOP_RATE"]), dn=float(S["BUMPSTOP_DN"]),
            kt=float(T["RATE"]), ct=float(T["DAMP"]), tdefl0=total * share / 2 * G / float(T["RATE"])))
    p["ms"] = total - hubs
    # 輪の前後の位置を、ばね上の重心（ばね下を除いた重さの釣り合いの点）からの距離に直す。総重量の重心のままだと、前後のばね下の
    # 重さの違いの分だけ静止でピッチの力が残る
    xs = sum((w["sag"] * w["k"]) * w["x"] for w in p["wheels"]) / sum(w["sag"] * w["k"] for w in p["wheels"])
    for w in p["wheels"]:
        w["x"] -= xs
    return p


def _damper(w, v):
    """縮みの速さ v（m/s、+ が縮み）でダンパーが車体を押し上げる力（N）。"""
    if v >= 0:
        return w["cb"] * v if v <= w["tb"] else w["cb"] * w["tb"] + w["cfb"] * (v - w["tb"])
    a = -v
    f = w["cr"] * a if a <= w["tr"] else w["cr"] * w["tr"] + w["cfr"] * (a - w["tr"])
    return -f


def run(p, kind, ramp_s=RAMP_S):
    """kind: bump（4 輪を押し下げ）・droop（引き上げ）・roll（左を下げ右を上げる）。
    戻り値: dict(settle_s, peak_disp（力を加えていた間の travel の静止からの最大の変化）, travels（最後）, overshoot_mm)。"""
    W = p["wheels"]
    # 1 輪あたりの力: その輪だけを DISP 動かすのに要る力の目安（ばねとタイヤの直列。スタビはロールのとき足す）
    sign = {"bump": [1, 1, 1, 1], "droop": [-1, -1, -1, -1], "roll": [1, -1, 1, -1]}[kind]
    force = []
    for w, sg in zip(W, sign):
        k = w["k"] + (2 * w["arb"] if kind == "roll" else 0)
        keff = 1 / (1 / k + 1 / w["kt"])
        force.append(-sg * keff * DISP)                  # 上向き +。bump は下向きに押す
    z = th = ph = vz = vth = vph = 0.0
    zu = [0.0] * 4; vu = [0.0] * 4
    t_hold = HOLD_S + 0.5
    t_end = t_hold + ramp_s + AFTER_S
    hist = []
    t = 0.0
    trav_prev = None
    while t < t_end:
        if t < 0.5:
            s = t / 0.5
        elif t < t_hold:
            s = 1.0
        elif t < t_hold + ramp_s:
            s = 1 - (t - t_hold) / ramp_s
        else:
            s = 0.0
        trav = []; vtrav = []
        for i, w in enumerate(W):
            zb = z + w["x"] * th + w["y"] * ph
            vb = vz + w["x"] * vth + w["y"] * vph
            trav.append(w["sag"] + zu[i] - zb); vtrav.append(vu[i] - vb)
        fb = [0.0] * 4
        for i, w in enumerate(W):
            j = i ^ 1                                    # 同じ軸の反対の輪
            f = w["k"] * trav[i] + _damper(w, vtrav[i]) + w["arb"] * (trav[i] - trav[j])
            if trav[i] > w["packer"]:
                f += w["bs"] * (trav[i] - w["packer"])
            lo = w["sag"] - w["dn"]
            if trav[i] < lo:
                f -= w["bs"] * (lo - trav[i])
            fb[i] = f
        az = (sum(fb) + s * sum(force)) / p["ms"] - G
        ath = sum((fb[i] + s * force[i]) * W[i]["x"] for i in range(4)) / p["Iyy"]
        aph = sum((fb[i] + s * force[i]) * W[i]["y"] for i in range(4)) / p["Ixx"]
        for i, w in enumerate(W):
            defl = w["tdefl0"] - zu[i]
            ft = max(0.0, w["kt"] * defl - w["ct"] * vu[i]) if defl > 0 else 0.0
            au = (ft - fb[i]) / w["hub"] - G
            vu[i] += au * DT; zu[i] += vu[i] * DT
        vz += az * DT; vth += ath * DT; vph += aph * DT
        z += vz * DT; th += vth * DT; ph += vph * DT
        t += DT
        hist.append((t, trav, math.degrees(th), math.degrees(ph)))
    rest = [w["sag"] for w in W]
    held = [h for h in hist if 0.5 + 2.0 < h[0] < t_hold]
    peak = max(abs(h[1][i] - rest[i]) for h in held for i in range(4))
    t0 = t_hold + ramp_s
    fin = hist[-1]
    last_out = t0
    for tt, tr, pi, ro in hist:
        if tt < t0:
            continue
        if (any(abs(tr[i] - fin[1][i]) > TRAVEL_TOL for i in range(4)) or abs(pi - fin[2]) > ANGLE_TOL
                or abs(ro - fin[3]) > ANGLE_TOL):
            last_out = tt
    over = max((max(fin[1][i] - tr[i], tr[i] - fin[1][i]) for tt, tr, _, _ in hist if tt >= t0 for i in range(4)), default=0)
    return {"settle_s": round(last_out - t0, 3), "peak_disp": round(peak, 4), "final": [round(v, 4) for v in fin[1]],
            "max_dev_after_mm": round(over * 1000, 1)}


def brake_dive(data, decel_g=1.0, t_end=3.0):
    """全制動の前のめり: 減速度 decel_g を一気に掛けたとき（ブレーキの踏み始め）の前の travel の最大と、パッカーまでの余り（m）。
    荷重の移り（総重量 × g × 減速度 × 重心の高さ / WB）を、前の 2 輪を押し下げ・後ろの 2 輪を引き上げる力の対として車体に掛ける
    （アームの幾何によるアンチダイブは入れない。この車の DWB は上下のアームが平行で、アンチダイブは無いとみなした）。
    戻り値: dict(static_front（釣り合いの前の travel）, max_front, packer_front, margin（パッカー − 最大）, max_rear_extension)。"""
    p = load(data)
    car = physics.read_ini(Path(data) / "car.ini")
    h = -float(car["BASIC"]["GRAPHICS_OFFSET"].split(",")[1])
    W = p["wheels"]
    wb = W[0]["x"] - W[2]["x"]
    df = p["total"] * G * decel_g * h / wb / 2
    force = [-df, -df, df, df]
    z = th = ph = vz = vth = vph = 0.0
    zu = [0.0] * 4; vu = [0.0] * 4
    t, mx, mn, last = 0.0, -1.0, 9.0, None
    while t < t_end:
        trav = []; vtrav = []
        for i, w in enumerate(W):
            zb = z + w["x"] * th + w["y"] * ph
            vb = vz + w["x"] * vth + w["y"] * vph
            trav.append(w["sag"] + zu[i] - zb); vtrav.append(vu[i] - vb)
        fb = [0.0] * 4
        for i, w in enumerate(W):
            j = i ^ 1
            f = w["k"] * trav[i] + _damper(w, vtrav[i]) + w["arb"] * (trav[i] - trav[j])
            if trav[i] > w["packer"]:
                f += w["bs"] * (trav[i] - w["packer"])
            lo = w["sag"] - w["dn"]
            if trav[i] < lo:
                f -= w["bs"] * (lo - trav[i])
            fb[i] = f
        az = (sum(fb) + sum(force)) / p["ms"] - G
        ath = sum((fb[i] + force[i]) * W[i]["x"] for i in range(4)) / p["Iyy"]
        aph = sum((fb[i] + force[i]) * W[i]["y"] for i in range(4)) / p["Ixx"]
        for i, w in enumerate(W):
            defl = w["tdefl0"] - zu[i]
            ft = max(0.0, w["kt"] * defl - w["ct"] * vu[i]) if defl > 0 else 0.0
            vu[i] += ((ft - fb[i]) / w["hub"] - G) * DT; zu[i] += vu[i] * DT
        vz += az * DT; vth += ath * DT; vph += aph * DT
        z += vz * DT; th += vth * DT; ph += vph * DT
        t += DT
        mx = max(mx, trav[0]); mn = min(mn, trav[2]); last = trav
    return {"static_front": round(last[0], 4), "max_front": round(mx, 4), "packer_front": W[0]["packer"],
            "margin": round(W[0]["packer"] - mx, 4), "rear_min": round(mn, 4), "rear_droop_end": round(W[2]["sag"] - W[2]["dn"], 4)}


def settle_all(data, ramp_s=RAMP_S):
    p = load(data)
    return {k: run(p, k, ramp_s) for k in ("bump", "droop", "roll")}


if __name__ == "__main__":
    d = sys.argv[1] if len(sys.argv) > 1 else physics.Path(__file__).resolve().parents[1] / "build" / "dash_emperor" / "data"
    for ramp in (RAMP_S, 0.0):
        for k, r in settle_all(d, ramp).items():
            print("ramp %.1f s %-5s %s" % (ramp, k, r))
    for g in (0.8, 1.0):
        print("brake %.1f g %s" % (g, brake_dive(d, g)))
