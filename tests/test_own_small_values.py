"""HT81S MOD（神奈中バス MOD を経て来た型）と同じだった小さな係数を、この車の自作の値に直したこと（2026-11-30、配布のため）。

対象（指示役の判断で全部直す）: ai.ini の GASGAIN・BRAKE_HINT・STEER_GAIN、electronics.ini の SLIP_RATIO_LIMIT・RATE_HZ・MIN_SPEED_KMH、
engine.ini の ALTITUDE_SENSITIVITY・LIMITER_HZ・COAST_DATA、suspensions.ini の [DAMAGE]、damage.ini、car.ini の PIT_STOP と露出、
drivetrain.ini の変速の窓、driver3d.ini の変速の動きの時間。値と決め方は tools/physics.py・tools/driver.py の注釈。
HT81S（~/Documents/develop/ac_swift_zc32s/docs/research/ht81s_data_unpacked）と Kunos の 2 台（refs/borrowed）の同じ節・同じ鍵の値の
どれとも、数として一致しない。相手が無ければ skip。
"""
from pathlib import Path

import pytest

import acd
import driver
import physics

ROOT = Path(__file__).resolve().parents[1]
HT81S = Path.home() / "Documents" / "develop" / "ac_swift_zc32s" / "docs" / "research" / "ht81s_data_unpacked"
BORROWED = ROOT / "refs" / "borrowed"
GLASS = ["DAMAGE_GLASS_" + z for z in ("FRONT", "REAR", "LEFT", "RIGHT", "CENTER")]
KEYS = {
    "ai.ini": [("PEDALS", "GASGAIN"), ("PEDALS", "BRAKE_HINT"), ("STEER", "STEER_GAIN")],
    "electronics.ini": [("ABS", "SLIP_RATIO_LIMIT"), ("ABS", "RATE_HZ"), ("TRACTION_CONTROL", "SLIP_RATIO_LIMIT"),
                        ("TRACTION_CONTROL", "RATE_HZ"), ("TRACTION_CONTROL", "MIN_SPEED_KMH")],
    "engine.ini": [("ENGINE_DATA", "ALTITUDE_SENSITIVITY"), ("ENGINE_DATA", "LIMITER_HZ"),
                   ("COAST_DATA", "COAST0"), ("COAST_DATA", "COAST1"), ("COAST_DATA", "COAST")],
    "suspensions.ini": [("DAMAGE", k) for k in ("MIN_VELOCITY", "GAIN", "MAX_DAMAGE", "DEBUG_LOG")],
    "damage.ini": [("SCRATCHES", "MIN_SPEED"), ("SCRATCHES", "MAX_SPEED"), ("DAMAGE", "INITIAL_LEVEL")]
                  + [(g, k) for g in GLASS for k in ("MIN_SPEED", "FULL_SPEED")],
    "car.ini": [("PIT_STOP", k) for k in ("TYRE_CHANGE_TIME_SEC", "FUEL_LITER_TIME_SEC", "BODY_REPAIR_TIME_SEC",
                                          "ENGINE_REPAIR_TIME_SEC", "SUSP_REPAIR_TIME_SEC")]
               + [("GRAPHICS", "ONBOARD_EXPOSURE"), ("GRAPHICS", "OUTBOARD_EXPOSURE")],
    "drivetrain.ini": [("GEARBOX", "VALID_SHIFT_RPM_WINDOW"), ("GEARBOX", "CONTROLS_WINDOW_GAIN")],
}


@pytest.fixture(scope="module")
def ours(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    physics.build(out, lods=physics.EXTERIOR_LODS)
    return out


@pytest.fixture(scope="module")
def others(tmp_path_factory):
    dirs = []
    if HT81S.is_dir():
        dirs.append(("HT81S", HT81S))
    q, m = BORROWED / "ks_audi_sport_quattro" / "data", BORROWED / "ks_mazda_mx5_nd" / "data.acd"
    if q.is_dir() and m.is_file():
        out = tmp_path_factory.mktemp("mx5")
        for name, b in acd.read_acd(str(m), "ks_mazda_mx5_nd"):
            (out / name).write_bytes(b)
        dirs += [("ks_audi_sport_quattro", q), ("ks_mazda_mx5_nd", out)]
    if len(dirs) < 3:
        pytest.skip("HT81S か refs/borrowed が無い")
    return dirs


def _theirs(others, fname, sec, key):
    vals = []
    for name, d in others:
        p = d / fname
        if not p.exists():
            continue
        t = physics.read_ini(p)
        for s, kv in t.items():
            if (s == sec or (sec.startswith("DAMAGE_GLASS_") and s.startswith("DAMAGE_GLASS_"))) and key in kv:
                try:
                    vals.append((float(kv[key]), name))
                except ValueError:
                    pass
    return vals


def test_small_values_differ_from_ht81s_and_kunos(ours, others):
    hits, n = [], 0
    for fname, keys in KEYS.items():
        t = physics.read_ini(ours / fname, strict=True)
        for sec, key in keys:
            v = float(t[sec][key]); n += 1
            for x, who in _theirs(others, fname, sec, key):
                if x == v:
                    hits.append("%s [%s] %s=%s は %s と同じ" % (fname, sec, key, t[sec][key], who))
    assert n == 39
    assert hits == [], "\n".join(hits)


def test_shift_animation_differs(others):
    mine = dict(driver.SHIFT)
    for k in ("BLEND_TIME", "POSITIVE_TIME", "STATIC_TIME", "NEGATIVE_TIME"):
        for x, who in _theirs(others, "driver3d.ini", "SHIFT_ANIMATION", k):
            assert float(mine[k]) != x, (k, who)
    assert mine["STATIC_TIME"] == 100         # 変速機の CHANGE_UP_TIME と同じ


def test_coast_line_matches_coast_ref(ours):
    """COAST_DATA の直線は、アイドル 1,200 rpm で 6 N·m、リミッター 9,000 rpm で COAST_REF の TORQUE を通る。"""
    e = physics.read_ini(ours / "engine.ini", strict=True)
    c0, c1 = float(e["COAST_DATA"]["COAST0"]), float(e["COAST_DATA"]["COAST1"])
    assert c0 + c1 * 1200 == pytest.approx(6.0, abs=0.01)
    assert c0 + c1 * 9000 == pytest.approx(float(e["COAST_REF"]["TORQUE"]), abs=0.01)
    assert float(e["COAST_DATA"]["COAST"]) == 0
