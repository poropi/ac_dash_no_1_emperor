"""ダートのタイヤ（tools/tyres.py）の検査。

1. Kunos の車と一致する値が無いこと（配布のため。2026-11-30 M5 の照合で、前の版は MX-5 の Street タイヤと 46 値が同じだった）。
   相手は refs/borrowed の 2 台（ks_audi_sport_quattro の data/、ks_mazda_mx5_nd の data.acd を tools/acd.py で展開）の
   tyres.ini の全コンパウンド（[FRONT]・[FRONT_n]・[REAR]・[REAR_n]）と全 [THERMAL_*] 節、それらが指す摩耗・温度の lut 全部。
   refs/borrowed は git に入れていない（.gitignore）ので、無ければ skip。
   - ini: こちらのタイヤの節の数値の鍵ごとに、Kunos の同じ鍵が取る値のどれとも、数として等しくない。
     除くのは書式の鍵だけ（[HEADER] VERSION・[VIRTUALKM] USE_LOAD・[COMPOUND_DEFAULT] INDEX。AC が読む版の番号と切り替えで、
     タイヤの性格を表す値ではない）。文字列の鍵（NAME・WEAR_CURVE など）は数でないので比べない。
   - lut: こちらの行 (x, y) のどれも、Kunos のタイヤの lut のどの行とも同じでない（表全体だけでなく 1 行も一致させない）。
2. Kunos・HT81S（神奈中バス MOD の元）の値から倍率で作る式が、タイヤの道具に残っていないこと。
3. ダートの狙い（tools/tyres.py の docstring の表）が値に出ていること。
"""
import math
import re
from pathlib import Path

import pytest

import acd
import physics
import tyres

ROOT = Path(__file__).resolve().parents[1]
BORROWED = ROOT / "refs" / "borrowed"
FORMAT_KEYS = {("HEADER", "VERSION"), ("VIRTUALKM", "USE_LOAD"), ("COMPOUND_DEFAULT", "INDEX")}
TYRE_SEC = re.compile(r"^(FRONT|REAR)(_\d+)?$|^THERMAL_(FRONT|REAR)(_\d+)?$")


@pytest.fixture(scope="module")
def ours(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    physics.build(out)
    return out


@pytest.fixture(scope="module")
def kunos(tmp_path_factory):
    """[(車名, data のフォルダ), ...]。MX-5 は data.acd を展開する。"""
    q = BORROWED / "ks_audi_sport_quattro" / "data"
    m = BORROWED / "ks_mazda_mx5_nd" / "data.acd"
    if not (q.is_dir() and m.is_file()):
        pytest.skip("refs/borrowed が無い（git に入れていない）")
    out = tmp_path_factory.mktemp("mx5")
    for name, b in acd.read_acd(str(m), "ks_mazda_mx5_nd"):
        (out / name).write_bytes(b)
    return [("ks_audi_sport_quattro", q), ("ks_mazda_mx5_nd", out)]


def _num(v):
    try:
        return float(v)
    except ValueError:
        return None


def _kunos_values(kunos):
    """鍵 -> {値: [出どころ, ...]}（タイヤの節だけ）と、タイヤの lut の行 -> [出どころ]。"""
    vals, rows = {}, {}
    for car, d in kunos:
        t = physics.read_ini(d / "tyres.ini")
        luts = set()
        for sec, kv in t.items():
            if not TYRE_SEC.match(sec):
                continue
            for k, v in kv.items():
                x = _num(v)
                if x is not None:
                    vals.setdefault(k, {}).setdefault(x, []).append("%s [%s]" % (car, sec))
                elif k in ("WEAR_CURVE", "PERFORMANCE_CURVE"):
                    luts.add(v)
        for name in sorted(luts):
            for p in physics.read_lut(d / name):
                rows.setdefault(p, []).append("%s %s" % (car, name))
    return vals, rows


def test_kunos_comparison_sees_tyre_values(kunos):
    """比べる相手が空でないこと（展開に失敗して素通りしないように）。前の版の値（MX-5 の Street）が相手の中にある。"""
    vals, rows = _kunos_values(kunos)
    assert 0.001113 in vals["FLEX"] and 4668 in vals["ROLLING_RESISTANCE_SLIP"] and 2.51 in vals["COOL_FACTOR"]
    assert len(vals) >= 50 and len(rows) >= 30


def test_no_tyre_value_equals_kunos(ours, kunos):
    vals, _ = _kunos_values(kunos)
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    hits, n = [], 0
    for sec, kv in t.items():
        for k, v in kv.items():
            x = _num(v)
            if x is None or (sec, k) in FORMAT_KEYS:
                continue
            n += 1
            if x in vals.get(k, {}):
                hits.append("[%s] %s=%s は %s と同じ" % (sec, k, v, vals[k][x][0]))
    assert n >= 80, n                       # 前後 2 節 × 約 40 鍵 + 熱 2 節 × 13 鍵
    assert hits == [], "\n".join(hits)


def test_no_lut_row_equals_kunos(ours, kunos):
    _, rows = _kunos_values(kunos)
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    names = {kv[k] for sec, kv in t.items() for k in ("WEAR_CURVE", "PERFORMANCE_CURVE") if k in kv}
    assert len(names) == 3, names           # 前の摩耗・後の摩耗・温度
    hits = []
    for name in sorted(names):
        for p in physics.read_lut(ours / name):
            if p in rows:
                hits.append("%s の %s|%s は %s と同じ" % (name, p[0], p[1], rows[p][0]))
    assert hits == [], "\n".join(hits)


def test_lut_names_are_not_kunos_names(ours):
    """lut のファイル名も Kunos の street_*.lut・tcurve_street.lut とは別にする。"""
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    for sec in ("FRONT", "REAR"):
        assert not t[sec]["WEAR_CURVE"].startswith("street")
    for sec in ("THERMAL_FRONT", "THERMAL_REAR"):
        assert "street" not in t[sec]["PERFORMANCE_CURVE"]
    assert not any((ours / n).exists() for n in ("street_front.lut", "street_rear.lut", "tcurve_street.lut"))


def test_no_borrowed_scaling_constants():
    """前の版は Kunos・HT81S の値を倍率で伸ばしていた（FZ0 の基準 2317、DAMP 500、RELAXATION 0.07137/0.292、
    PRESSURE_SPRING_GAIN 7834/250675、転がり抵抗 10・0.000973・4668）。その数がタイヤの道具に残っていない。"""
    src = (ROOT / "tools" / "tyres.py").read_text(encoding="utf8") + (ROOT / "tools" / "physics.py").read_text(encoding="utf8")
    code = "\n".join(l.split("#", 1)[0] for l in src.splitlines())      # 注釈の中の経緯の数は数えない
    for c in ("2317", "0.07137", "0.292", "7834", "250675", "0.000973", "4668", "0.001113", "1.27072", "1.25644"):
        assert c not in code, c


# ---------------------------------------------------------------- ダートの狙い
def test_dirt_aims(ours):
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    for sec in ("FRONT", "REAR"):
        T = t[sec]
        assert T["TYPE_HINT"] == "GRAVEL"                                     # CSP 0.2.4 以降のオフロードタイヤ
        assert float(T["DX_REF"]) > float(T["DY_REF"])                        # 横より縦が強い
        assert float(T["DX0"]) == float(T["DX_REF"]) and float(T["DY0"]) == float(T["DY_REF"])
        assert float(T["LS_EXPX"]) > float(T["LS_EXPY"]) > 0.85               # 荷重に比例に近い（緩い路面のせん断）
        assert float(T["FALLOFF_LEVEL"]) >= 0.9                               # 滑ってからの落ち込みが小さい
        assert float(T["FRICTION_LIMIT_ANGLE"]) >= 7.0                        # 力の山の滑り角（前 7.0・後 11.0）
        assert 10 <= float(T["PRESSURE_STATIC"]) < float(T["PRESSURE_IDEAL"]) <= float(T["PRESSURE_STATIC"]) + 2   # 低圧
    # 2026-11-30 に曲がらない指摘で前 11.0 → 7.0°・後 10.2 → 11.0°: 前が先に力を出し、後ろは大きな角度まで粘る（後ろから滑り出す）
    assert float(t["FRONT"]["FRICTION_LIMIT_ANGLE"]) < float(t["REAR"]["FRICTION_LIMIT_ANGLE"])


def test_tyre_damping_from_ratio(ours):
    """DAMP = 2 ζ √(RATE × ばね下)、ζ = tyres.DAMP_RATIO。"""
    t = physics.read_ini(ours / "tyres.ini", strict=True); sus = physics.read_ini(ours / "suspensions.ini", strict=True)
    for sec in ("FRONT", "REAR"):
        c = 2 * tyres.DAMP_RATIO * math.sqrt(float(t[sec]["RATE"]) * float(sus[sec]["HUB_MASS"]))
        assert float(t[sec]["DAMP"]) == pytest.approx(c, abs=1)


def test_relaxation_and_flex_from_geometry(ours):
    """RELAXATION_LENGTH = 断面の高さ × RELAX_PER_SIDEWALL、FLEX = 静止荷重で足す滑り角 / FZ0。"""
    s = physics._spec.load()
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    for sec, a in (("FRONT", "f"), ("REAR", "r")):
        h = tyres.sidewall(s, a)
        assert float(t[sec]["RELAXATION_LENGTH"]) == pytest.approx(h * tyres.RELAX_PER_SIDEWALL, abs=1e-5)
        assert float(t[sec]["FLEX"]) * float(t[sec]["FZ0"]) == pytest.approx(tyres.FLEX_DEG_AT_FZ0[a], rel=1e-3)
    assert tyres.sidewall(s, "f") == pytest.approx(0.1784, abs=1e-3) and tyres.sidewall(s, "r") == pytest.approx(0.2304, abs=1e-3)


def test_pressure_spring_gain_survives_either_reference(ours):
    """PRESSURE_SPRING_GAIN の基準の空気圧は資料で確かめられない（Kunos の注記は「26psi reference」、PRESSURE_STATIC の読みもある）。
    26 psi 基準だったとしても、冷えた既定圧で縦ばねが RATE の 60% より下がらない。"""
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    for sec in ("FRONT", "REAR"):
        T = t[sec]
        rate, gain, p = float(T["RATE"]), float(T["PRESSURE_SPRING_GAIN"]), float(T["PRESSURE_STATIC"])
        assert rate + (p - 26) * gain >= 0.6 * rate


def test_setup_pressure_range_holds_dirt_default(ours):
    """setup.ini の空気圧の幅（8〜22 psi、1 刻み）に、ダートの既定の冷えた空気圧（PRESSURE_STATIC 13）が入る。"""
    st = physics.read_ini(ours / "setup.ini", strict=True); t = physics.read_ini(ours / "tyres.ini", strict=True)
    for w, sec in (("LF", "FRONT"), ("RF", "FRONT"), ("LR", "REAR"), ("RR", "REAR")):
        P = st["PRESSURE_" + w]
        lo, hi, step = float(P["MIN"]), float(P["MAX"]), float(P["STEP"])
        p0 = float(t[sec]["PRESSURE_STATIC"])
        assert (lo, hi, step) == (8, 22, 1) and lo < p0 < hi and (p0 - lo) % step == 0


HT81S = Path.home() / "Documents" / "develop" / "ac_swift_zc32s" / "docs" / "research" / "ht81s_data_unpacked"


def test_no_tyre_value_or_lut_row_equals_ht81s(ours):
    """前の版の型の元、他の作者の HT81S MOD（展開済みの data はこのリポジトリの外。無ければ skip）とも、タイヤの数値の鍵
    （書式の鍵を除く）と lut の行が 1 つも一致しない。"""
    if not HT81S.is_dir():
        pytest.skip("HT81S の展開済みの data が無い")
    vals, rows = _kunos_values([("nix_suzuki_swift_sport_ht81s", HT81S)])
    assert vals and rows
    t = physics.read_ini(ours / "tyres.ini", strict=True)
    hits = ["[%s] %s=%s" % (sec, k, v) for sec, kv in t.items() for k, v in kv.items()
            if _num(v) is not None and (sec, k) not in FORMAT_KEYS and _num(v) in vals.get(k, {})]
    assert hits == [], hits
    names = {kv[k] for sec, kv in t.items() for k in ("WEAR_CURVE", "PERFORMANCE_CURVE") if k in kv}
    lhits = [(n, p) for n in names for p in physics.read_lut(ours / n) if p in rows]
    assert lhits == [], lhits
