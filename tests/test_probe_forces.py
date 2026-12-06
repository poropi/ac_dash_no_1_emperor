"""EmperorProbe.lua の susp モードで車体に加える力の大きさ（SUSP_K・AIM・TARGET_*）を、tools/physics.py から計算し直して確かめる。

- SUSP_K: ばね（SPRING_RATE、AC では車輪の位置でのばね定数）とスタビ（ARB）。physics._axle と physics._arb から。
- 押し下げ（bump）の帯の上の端 TARGET_HI は、パッカー（静止から travel × share = 前 0.14・後 0.15）より手前。
- 力の合計は車重より小さい（引き上げで車ごと浮かせない。1 回の呼び出しが丸ごと効く場合でも）。
  2026-11-29 の物理の決め直し（775 kg・ばねの振動数 1.5/√1.30 Hz）で、ばね定数は重さ ×1.30・重さあたり ÷1.30 でほぼ同じ（8350 → 8363）。
  2026-11-30 のダート向けの決め直し（ばね 前 1.15・後 1.30 Hz、スタビは 1 g あたり 6.0° から逆算）で 前 6391・後 12903、スタビ 4170・1520。
  同じ日に曲がらない指摘でロールの硬さの前の割合を 0.48 → 0.36 にして、スタビ 2330・3370。
"""
import re
from pathlib import Path

import pytest

import physics
import spec

LUA = Path(__file__).resolve().parents[1] / "tools" / "ac" / "EmperorProbe" / "EmperorProbe.lua"
SRC = LUA.read_text()
S = spec.load()
G = 9.81


def _table(name):
    m = re.search(r"^local %s = \{(.*)\}\s*(?:--.*)?$" % name, SRC, re.M)
    assert m, name
    return {k: float(v) for k, v in re.findall(r"(\w+) = (-?[\d.]+)", m.group(1))}


def _locals(names):
    m = re.search(r"^local %s = ([-\d., ]+?)\s*(?:--.*)?$" % ", ".join(names), SRC, re.M)
    assert m, names
    return dict(zip(names, (float(x) for x in m.group(1).split(","))))


def test_spring_and_bar_rates_match_physics():
    total, ax = physics._axle(S)
    k = _table("SUSP_K")
    assert total == 775
    assert k["f"] == round(ax["f"]["rate"]) and k["r"] == round(ax["r"]["rate"])
    arb = physics._arb(S, ax, total)
    assert (k["arbF"], k["arbR"]) == (arb["f"], arb["r"])


def total_mass():
    return S["mass_body"] + S["driver_mass"]


def test_force_sizes():
    k = _table("SUSP_K")
    t = _locals(["AIM", "TARGET_LO", "TARGET_HI"])
    assert t == {"AIM": 0.10, "TARGET_LO": 0.08, "TARGET_HI": 0.13}
    heave_f, heave_r = 2 * k["f"] * t["AIM"], 2 * k["r"] * t["AIM"]        # 1 軸ぶん（N）
    assert heave_f == pytest.approx(1278.2) and heave_r == pytest.approx(2580.6)
    assert heave_f + heave_r < 0.8 * total_mass() * G                     # 車重 7603 N の 0.51
    roll_f = (k["f"] + 2 * k["arbF"]) * t["AIM"] / 2                      # 1 輪ぶんの対の力
    roll_r = (k["r"] + 2 * k["arbR"]) * t["AIM"] / 2
    assert roll_f == pytest.approx(552.55) and roll_r == pytest.approx(982.15)
    assert "rollF = (SUSP_K.f + 2 * SUSP_K.arbF) * AIM / 2" in SRC and "heaveF = SUSP_K.f * AIM" in SRC


def test_bump_band_stays_below_the_packers():
    t = _locals(["AIM", "TARGET_LO", "TARGET_HI"])
    for a in ("f", "r"):
        packer_from_rest = S["travel_" + a] * S["travel_bump_share"]      # PACKER_RANGE − 静的たわみ
        assert t["TARGET_HI"] < packer_from_rest
    assert t["TARGET_LO"] < t["AIM"] < t["TARGET_HI"]


def test_guards():
    g = _locals(["GUARD_DIST", "GUARD_DEG", "GUARD_LIFT"])
    assert g == {"GUARD_DIST": 1.0, "GUARD_DEG": 20.0, "GUARD_LIFT": 0.20}
