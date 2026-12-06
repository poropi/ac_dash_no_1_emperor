"""extension/ext_config.ini（CSP）の中身。ばねの ksanim は assemble 済みの build で見る（test_assemble.py）。"""
import math
import re

import pytest

import csp
import hardpoints
import physics
import spec

WHEELS = ("LF", "RF", "LR", "RR")


def _parse(text):
    out, cur = {}, None
    for line in text.splitlines():
        line = line.strip()
        if not line or line.startswith(";"):
            continue
        m = re.match(r"\[(.+)\]$", line)
        if m:
            cur = out.setdefault(m.group(1), {})
        else:
            k, _, v = line.partition("=")
            cur[k.strip()] = v.strip()
    return out


def test_spring_animations():
    sec = _parse(csp.ext_config())
    for i, w in enumerate(WHEELS):
        a = sec["ANIMATION_%d" % i]
        assert a["FILE"] == "spring_%s.ksanim" % w
        assert a["INPUT"] == "SUSP_TRAVEL"
        assert a["INPUT_SELECTOR"] == str(i)      # LF=0 RF=1 LR=2 RR=3
        assert a["INPUT_AS_PROGRESS"] == "1"
    assert "ANIMATION_4" not in sec


def test_spring_lut_maps_travel_to_progress():
    """INPUT_LUT は (|入力[m]=進み|...|)。静止の travel の見積もり（1 本目の静止 前 0.116・後 0.112 ＋ ばねを替えたぶん）→ モデルの静止の進み、傾き 1 / ストローク
    （倍率 1 で 前 0.280・後 0.300、spec の travel に倍率を掛けた値）。静的たわみは倍率ではなくばねの振動数で決まる。
    ゼロ点は使わない（0 が伸び切りとは限らない）。"""
    s = spec.load()
    sec = _parse(csp.ext_config())
    for i, w in enumerate(WHEELS):
        pts = re.findall(r"([-0-9.]+)=([-0-9.]+)", sec["ANIMATION_%d" % i]["INPUT_LUT"])
        (x0, y0), (x1, y1) = [(float(x), float(y)) for x, y in pts]
        stroke = {"F": 0.280, "R": 0.300}[w[1]] * spec.scale()
        # 1 本目の実測（前 0.116・後 0.112、倍率 1・1.5 Hz のばね）に、ばねを替えたぶんの静的たわみの差を足した見積もり
        # （2026-11-30 のダート向けの決め直し: ばねは前 1.15・後 1.30 Hz、静的たわみ 前 0.188・後 0.147、静止の travel 前 0.194・後 0.149）
        f = physics.PHYS["spring_freq_hz"]["f" if w[1] == "F" else "r"]
        t_rest = {"F": 0.116, "R": 0.112}[w[1]] + 9.81 / (2 * math.pi * f) ** 2 - 9.81 / (2 * math.pi * 1.5) ** 2
        assert t_rest == pytest.approx({"F": 0.1935, "R": 0.1486}[w[1]], abs=5e-4)
        bump, rest, droop = hardpoints.damper_lengths(s, w)
        p_rest = (droop - rest) / (droop - bump)
        assert (y0, y1) == (0.0, 1.0)
        assert x1 - x0 == pytest.approx(stroke, abs=2e-5)
        assert x0 == pytest.approx(t_rest - p_rest * stroke, abs=1e-5)
        assert (t_rest - x0) / (x1 - x0) == pytest.approx(p_rest, abs=1e-4)      # 静止の travel → 静止の進み
        assert x0 != 0.0


def test_rest_progress_from_run1():
    """1 本目の静止はモデルの静止の進みに当たり、ばねの Y はちょうど 1（取付の間の長さ）。"""
    s = spec.load()
    for w in WHEELS:
        p, p_model, y = csp.rest_progress(s, w)
        assert p == pytest.approx(p_model, abs=1e-9)
        assert y == pytest.approx(1.0, abs=1e-9)


def test_spring_y_uses_seat_lengths():
    """外装（seats=True）は Y を受けの間の長さの比に、M1 の箱は取付アイ間の比に。静止の進み（LUT）はどちらも同じ。
    受けの間 = アイ間 − 0.104 なので、外装の倍率のほうが 1 から遠い。"""
    s = spec.load()
    for w in WHEELS:
        sb, sr, sd = hardpoints.spring_lengths(s, w)
        eb, er, ed = hardpoints.damper_lengths(s, w)
        y0, y1, p = csp._ratios(s, w)
        assert (y0, y1) == pytest.approx((sd / sr, sb / sr), abs=1e-12)
        e0, e1, pe = csp._ratios(s, w, seats=False)
        assert (e0, e1) == pytest.approx((ed / er, eb / er), abs=1e-12)
        assert p == pytest.approx(pe, abs=1e-12) == pytest.approx((sd - sr) / (sd - sb), abs=1e-12)
        assert y0 > e0 > 1 > e1 > y1
        assert (y0, y1) == pytest.approx({"F": (1.2069, 0.7751), "R": (1.1818, 0.7854)}[w[1]], abs=1e-4)
        for seats in (True, False):
            assert csp.rest_progress(s, w, seats)[2] == pytest.approx(1.0, abs=1e-9)


def test_wheels_open():
    sec = _parse(csp.ext_config())
    for w in WHEELS:
        assert sec["WHEEL_" + w]["IS_OPEN"] == "1"
