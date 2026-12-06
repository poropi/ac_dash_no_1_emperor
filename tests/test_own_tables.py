"""空力の表（wing_body_AOA_CD/CL.lut）とブレーキの温度の曲線（brakes.ini の PERF_CURVE）が自作の形であること（2026-11-30、配布のため）。

前の版は、空力の CD の表が他の作者の HT81S MOD の wing_body_AOA_CD.lut を CD の比で縮めた物、CL の表とブレーキの温度の曲線・
COOL_SPEED_FACTOR が HT81S と同じ値だった（神奈中バス MOD を経て来た）。
比べる相手:
- HT81S: ~/Documents/develop/ac_swift_zc32s/docs/research/ht81s_data_unpacked（このリポジトリの外。無ければ skip）
- Kunos: refs/borrowed の 2 台（quattro の data/、MX-5 の data.acd を展開）の空力の lut 全部（無ければ skip）
"""
import math
from pathlib import Path

import pytest

import acd
import physics
import spec

ROOT = Path(__file__).resolve().parents[1]
HT81S = Path.home() / "Documents" / "develop" / "ac_swift_zc32s" / "docs" / "research" / "ht81s_data_unpacked"
BORROWED = ROOT / "refs" / "borrowed"


@pytest.fixture(scope="module")
def ours(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    physics.build(out)
    return out


def _curve(v):
    return [tuple(float(x) for x in p.split("=")) for p in v.strip("()").split("|") if p]


def _ht81s():
    if not HT81S.is_dir():
        pytest.skip("HT81S の展開済みの data が無い（このリポジトリの外）")
    return HT81S


@pytest.fixture(scope="module")
def kunos_aero(tmp_path_factory):
    q = BORROWED / "ks_audi_sport_quattro" / "data"
    m = BORROWED / "ks_mazda_mx5_nd" / "data.acd"
    if not (q.is_dir() and m.is_file()):
        pytest.skip("refs/borrowed が無い（git に入れていない）")
    out = tmp_path_factory.mktemp("mx5")
    for name, b in acd.read_acd(str(m), "ks_mazda_mx5_nd"):
        (out / name).write_bytes(b)
    rows = {}
    for d in (q, out):
        for f in d.glob("wing_*_AOA_*.lut"):
            for p in physics.read_lut(f):
                rows.setdefault(p, f.name)
    assert len(rows) > 20
    return rows


def test_body_cd_from_shape(ours):
    """CD(α) = CD × (|cos α| + r |sin α|)、r = 全長 × 当たり判定の板の幅 / 前面面積（1.38）。0° は spec の cd 0.8。左右対称。"""
    s = spec.load()
    r = s["length"] * physics.PHYS["body_w"] / physics.frontal_area(s)
    assert r == pytest.approx(1.378, abs=0.001)
    pts = physics.read_lut(ours / "wing_body_AOA_CD.lut")
    assert [a for a, _ in pts] == list(physics.AERO_ANGLES)
    for a, c in pts:
        x = math.radians(a)
        assert c == pytest.approx(s["cd"] * (abs(math.cos(x)) + r * abs(math.sin(x))), abs=1e-4)
    assert dict(pts)[0] == s["cd"] and dict(pts)[-30] == dict(pts)[30]


def test_body_cl_from_shape_and_unused(ours):
    """CL(α) = CD × r × sin α |sin α| cos α（0° の行は無い）。aero.ini の CL_GAIN は 0 で使っていない。"""
    s = spec.load(); r = physics.plan_ratio(s)
    pts = physics.read_lut(ours / "wing_body_AOA_CL.lut")
    assert 0 not in [a for a, _ in pts]
    for a, c in pts:
        x = math.radians(a)
        assert c == pytest.approx(s["cd"] * r * math.sin(x) * abs(math.sin(x)) * math.cos(x), abs=1e-4)
    assert physics.read_ini(ours / "aero.ini")["WING_0"]["CL_GAIN"] == "0"


def test_no_ht81s_name_in_code():
    code = "\n".join(l.split("#", 1)[0] for l in (ROOT / "tools" / "physics.py").read_text(encoding="utf8").splitlines())
    assert "HT81S" not in code and "/ 0.36" not in code       # 前の版の _BODY_CD_HT81S と「CD / 0.36」の縮め方


def test_aero_tables_differ_from_ht81s(ours):
    h = _ht81s()
    for name in ("wing_body_AOA_CD.lut", "wing_body_AOA_CL.lut"):
        theirs = set(physics.read_lut(h / name))
        mine = physics.read_lut(ours / name)
        assert not [p for p in mine if p in theirs], name
    # 形も違う: HT81S の CD を 0° で割った比と、こちらの比が、同じ角度で 1% 以上違う
    th = dict(physics.read_lut(h / "wing_body_AOA_CD.lut")); mi = dict(physics.read_lut(ours / "wing_body_AOA_CD.lut"))
    common = [a for a in mi if a in th and a not in (0,) and th[a] < 0.9]
    assert common and all(abs(mi[a] / mi[0] - th[a] / th[0]) > 0.01 for a in common)


def test_aero_zone_drag_differs_from_ht81s(ours):
    h = physics.read_ini(_ht81s() / "aero.ini")
    a = physics.read_ini(ours / "aero.ini")["WING_0"]
    for k in ("ZONE_FRONT_CD", "ZONE_REAR_CD", "ZONE_LEFT_CD", "ZONE_RIGHT_CD"):
        assert all(float(a[k]) != float(w[k]) for w in h.values() if k in w), k


def test_brake_temps_differ_from_ht81s(ours):
    h = physics.read_ini(_ht81s() / "brakes.ini")
    b = physics.read_ini(ours / "brakes.ini")
    for sec in ("TEMPS_FRONT", "TEMPS_REAR"):
        theirs = set(_curve(h[sec]["PERF_CURVE"]))
        mine = _curve(b[sec]["PERF_CURVE"])
        assert mine == [(float(c), float(m)) for c, m in physics.BRAKE_TEMP_CURVE]
        assert not [p for p in mine if p in theirs], sec
        for k in ("COOL_TRANSFER", "TORQUE_K", "COOL_SPEED_FACTOR"):
            assert float(b[sec][k]) != float(h[sec][k]), (sec, k)


def test_aero_tables_differ_from_kunos(ours, kunos_aero):
    for name in ("wing_body_AOA_CD.lut", "wing_body_AOA_CL.lut"):
        hits = [p for p in physics.read_lut(ours / name) if p in kunos_aero]
        assert hits == [], (name, hits)
