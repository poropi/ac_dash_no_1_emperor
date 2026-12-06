#!/usr/bin/env python3
"""extension/ext_config.ini（CSP）と、ばねを縮める animations/spring_<w>.ksanim を作る。外装では灯火の節（tools/lights.py）も足す。

ばね（SPRING_<w>）の決まりはモデルで 2 通り（build の seats）:
- 外装（M2、seats=True。astra の外装 依頼 01b から）: コイルは上のばね受けから下のばね受けの間だけ。kn5 のローカル Y が
  ダンパーの軸（上→下）、原点は上のばね受け（上の取付アイから軸に沿って hardpoints.SPRING_SEAT_TOP 0.072 m）。
  長さは hardpoints.spring_lengths（受けから受けまで = 取付アイ間 − 0.104 m）。
- M1 の箱（seats=False、回帰の確認用）: コイルは取付アイからアイまで、原点は上の取付。長さは hardpoints.damper_lengths。
ksanim は 2 コマ: コマ 0 = 伸び切り（Y のスケール = L伸び / L静止）、コマ 1 = 縮み切り（Y のスケール = L縮み / L静止）。
L は上に書いた長さ（外装は受けの間）。拡大はばね自身の原点（外装は上のばね受け）まわりなので、コイルの上端は上の受けに残り、
下端が下の受けを追う。回転・位置は kn5 の SPRING_<w> の静止位置のまま、X・Z のスケールは 1。
CSP の [ANIMATION_n] は INPUT=SUSP_TRAVEL を INPUT_AS_PROGRESS=1 で 0〜1 の進みとして読み、ksanim のコマ 0〜1 に当てる。

【試走 1 本目 susp_drift_20261129_075253 の測定に合わせる】SUSP_TRAVEL（CSP wiki「Cars – Instruments inputs」:
「suspension travel, four values, meters」としか書かれていない）は、Lua の car.wheels[i].suspensionTravel と同じ値とみなす。
**正 = 縮みは確認済み**（ブレーキで前が 0.116 → 0.12〜0.13 に増え、後ろが 0.112 → 0.045〜0.07 に減った）。
**ゼロ点は使わない**（0 は静止ではなく、1 本目の記録では前が −0.021 まで下がったので「0 = 伸び切り」とも言えない）。
代わりに、1 本目の静止の値 t_rest（前 0.116・後 0.112。still の 5 枚の平均）を、モデルのばねの静止の進み
p_rest = (L伸び − L静止) / (L伸び − L縮み)（hardpoints.damper_lengths。2026-11-29 M2 の表で 前 0.479・後 0.459。M1 は 前 0.487・後 0.476）に当て、傾きは 1 / ストローク
（spec の travel_f 0.280・travel_r 0.300）とする。INPUT_LUT の 2 点は
  travel = t_rest − p_rest × ストローク → 進み 0（伸び切り）、 travel = t_rest + (1 − p_rest) × ストローク → 進み 1（縮み切り）。
静止ではばねの Y の倍率がちょうど 1（静止の長さ）になる。
2026-11-29 の物理の決め直し（×1.30 の車にばねを合わせた）から、t_rest は 1 本目の実測そのままではなく、ばねを替えたぶんの
静的たわみの差を足した見積もり（rest_travel。×1.30 の決め直しで 前 0.149・後 0.145、2026-11-30 のダート向けのばね（前 1.15・後 1.30 Hz）で 前 0.194・後 0.149）。
**進み（LUT）は取付アイ間の damper_lengths で決め、受けの間の長さは Y の倍率だけに使う。** 受けの間 = アイ間 − 0.104 m の
一定のずれなので、p_rest はどちらで計算しても同じ（(L伸び − L静止) の差でずれが消える）。ext_config.ini は 01b の前と同じ。
コマ 0 = 伸び切り、コマ 1 = 縮み切りは前のまま。
ゲームで、ブレーキや旋回でばねの端が取付からずれて見えるなら、傾き（ストローク）を直す。
INPUT_SELECTOR は 4 輪の値のうちの番号: LF=0, RF=1, LR=2, RR=3（wiki: 数字は N 番目の値）。
"""
import argparse
import math
from pathlib import Path

import numpy as np

import hardpoints
import kn5io
import ksanim
import lights
import paths
import physics
import spec

WHEELS = ("LF", "RF", "LR", "RR")      # INPUT_SELECTOR の番号の順


def _ratios(s, w, seats=True):
    """(コマ 0 の Y, コマ 1 の Y, 静止位置の進み)。Y は seats なら受けの間の長さ（外装）、でなければ取付アイ間（M1 の箱）の比。
    進みはいつも取付アイ間で決める（受けの間で計算しても同じ値）。"""
    bump, rest, droop = hardpoints.damper_lengths(s, w)
    p_rest = (droop - rest) / (droop - bump)
    if seats:
        bump, rest, droop = hardpoints.spring_lengths(s, w)
    return droop / rest, bump / rest, p_rest


# 試走 1 本目（susp_drift_20261129_075253、2026-11-29）の still 5 枚の suspensionTravel の平均 [m]（左右も平均）。
# 出典: export/ac/susp_drift_20261129_075253/log-*.txt の saved susp_still_* 行（docs/progress/m1_report.md）
RUN1_REST_TRAVEL = {"F": 0.116, "R": 0.112}
# 1 本目のばね（倍率 1・1.5 Hz）の静的たわみ g/(2π·1.5)² = 0.110。1 本目の静止の travel はこれと 0.006 以内で合った
# （travel はばねの縮みと読む。tools/physics.py の _suspensions_ini）。2026-11-29 の物理の決め直しでばねの振動数を 1/√K にしたので、
# 静止の travel は「1 本目の実測 ＋（いまの静的たわみ − 1 本目の静的たわみ）」と見積もる（×1.30 で 前 0.149・後 0.145、M5 のゲームで 0.147・0.145。
# 2026-11-30 のダート向けのばねで 前 0.194・後 0.149。ゲームでは未確認）
RUN1_DEFL = physics.G / (2 * math.pi * 1.5) ** 2


def rest_travel(s, w):
    """静止の suspensionTravel の見積もり [m]: 1 本目の実測に、ばねを替えたぶんの静的たわみの差を足す。"""
    return RUN1_REST_TRAVEL[w[1]] + physics._axle(s)[1]["f" if w[1] == "F" else "r"]["defl"] - RUN1_DEFL


def stroke(s, w):
    return s["travel_" + ("f" if w[1] == "F" else "r")]


def lut_points(s, w):
    """((進み 0 の travel, 0), (進み 1 の travel, 1))。静止の travel が静止の進みに当たり、傾きは 1 / ストローク。"""
    t_rest, p_rest, st = rest_travel(s, w), _ratios(s, w)[2], stroke(s, w)
    return (t_rest - p_rest * st, 0.0), (t_rest + (1 - p_rest) * st, 1.0)


def lut(s, w):
    (x0, _), (x1, _) = lut_points(s, w)
    return "(|%.5f=0|%.5f=1|)" % (x0, x1)


def rest_progress(s, w, seats=True):
    """(静止の travel の見積もり rest_travel がこの LUT で当たる進み, モデルの静止の進み, その進みでのばねの Y の倍率)。前 2 つは一致し、Y は 1。"""
    y0, y1, p_model = _ratios(s, w, seats)
    (x0, _), (x1, _) = lut_points(s, w)
    p = (rest_travel(s, w) - x0) / (x1 - x0)
    return p, p_model, y0 + (y1 - y0) * p


def ext_config(s=None, lights_text=None):
    """lights_text は灯火の節（lights.ext_config_for の値）。外装のときだけ末尾に足す（M1 の箱には灯火が無い）。"""
    s = s or spec.load()
    out = []
    for i, w in enumerate(WHEELS):
        out += ["[ANIMATION_%d]" % i, "FILE=spring_%s.ksanim" % w, "INPUT=SUSP_TRAVEL", "INPUT_SELECTOR=%d" % i,
                "INPUT_AS_PROGRESS=1", "INPUT_LUT=" + lut(s, w), ""]
    for w in WHEELS:
        out += ["[WHEEL_%s]" % w, "IS_OPEN=1", ""]
    if lights_text:
        out += [lights_text]
    return "\n".join(out)


def spring_tracks(s, main_kn5, seats=True):
    """{w: {"SPRING_<w>": [コマ 0, コマ 1]}}。静止位置は主 kn5 の SPRING_<w> のローカル行列から読む。seats は _ratios と同じ。"""
    nodes = {n.name: n for n in kn5io.walk(kn5io.read(main_kn5).root)}
    out = {}
    for w in WHEELS:
        n = nodes["SPRING_" + w]
        rest = ksanim.from_matrix(np.array(n.matrix, dtype=float).reshape(4, 4))
        y0, y1, _ = _ratios(s, w, seats)
        out[w] = {n.name: [rest._replace(scale=(rest.scale[0], rest.scale[1] * y, rest.scale[2])) for y in (y0, y1)]}
    return out


def build(out, main_kn5, seats=True):
    """seats=True は外装（ばねは受けの間、灯火の節を足す）、False は M1 の箱（取付アイ間、灯火なし）。"""
    out = Path(out)
    s = spec.load()
    (out / "animations").mkdir(parents=True, exist_ok=True)
    (out / "extension").mkdir(parents=True, exist_ok=True)
    for w, tr in spring_tracks(s, main_kn5, seats).items():
        ksanim.write(tr, out / "animations" / ("spring_%s.ksanim" % w))
        p, p_model, y = rest_progress(s, w, seats)
        y0, y1, _ = _ratios(s, w, seats)
        print("SPRING_%s: LUT %s; rest travel (run 1 + spring change) %.3f -> progress %.3f (model rest %.3f), spring Y %.4f; "
              "Y droop %.4f bump %.4f (%s)" % (w, lut(s, w), rest_travel(s, w), p, p_model, y, y0, y1,
                                               "seat to seat" if seats else "eye to eye"))
    lt = lights.ext_config_for(main_kn5) if seats else None
    (out / "extension" / "ext_config.ini").write_text(ext_config(s, lt), encoding="utf8", newline="\n")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(paths.BUILD))
    o = Path(ap.parse_args().out)
    build(o, o / (paths.CAR_NAME + ".kn5"))
