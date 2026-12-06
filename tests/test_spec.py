import json

import pytest

import spec


def test_every_entry_has_value_and_known_source():
    raw = json.load(open(spec.PATH))
    assert raw
    for k, e in raw.items():
        assert set(e) == {"v", "src"}, k
        assert e["src"] in ("user", "image", "assumption"), k


def test_scale_is_the_user_choice():
    """2026-11-29 ユーザー決定: 車全体を原点まわりに一様に 1.30 倍（docs/progress/m3_scale_study.md）。"""
    raw = json.load(open(spec.PATH))
    assert raw["scale"] == {"v": 1.30, "src": "user"}
    assert spec.scale() == 1.30


def test_every_key_is_classified():
    """全キーが「長さ（倍率を掛ける）」「長さでない（掛けない）」のどちらか一方にだけ入っている（新しいキーの入れ忘れを防ぐ）。"""
    raw = json.load(open(spec.PATH))
    assert not set(spec.LENGTHS) & set(spec.UNSCALED)
    assert set(raw) == set(spec.LENGTHS) | set(spec.UNSCALED)


def test_load_scales_lengths_only():
    """load() は長さにだけ倍率を掛ける。重さ・出力・回転数・比・空力係数・速度は spec.json の値のまま。"""
    raw, s, k = json.load(open(spec.PATH)), spec.load(), spec.scale()
    for key, e in raw.items():
        if key in spec.LENGTHS:
            assert s[key] == pytest.approx(e["v"] * k, abs=1e-9), key
        else:
            assert s[key] == e["v"], key
    assert spec.base()["length"] == 2.8 and s["length"] == pytest.approx(3.64)
    assert s["rim_inch"] == pytest.approx(18.2)


def test_values_without_scale_is_scale_one():
    """"scale" の無い中身（tools/ac/summarize.py の読み方）は倍率 1。"""
    assert spec.values({"wheelbase": {"v": 1.75, "src": "user"}}) == {"wheelbase": 1.75}


def test_user_values():
    """spec.json に残す倍率 1 の元の値（ユーザー指定）。ツールが使う値は load() でこれに倍率を掛けたもの。"""
    raw = json.load(open(spec.PATH))
    for k, v in {"length": 2.800, "width": 1.550, "height": 1.400, "wheelbase": 1.750,
                 "tyre_diameter_f": 0.630, "tyre_diameter_r": 0.710}.items():
        assert raw[k] == {"v": v, "src": "user"}, k


def test_image_values():
    raw = json.load(open(spec.PATH))
    for k in ("ground_clearance", "rim_inch", "tyre_width_r"):
        assert raw[k]["src"] == "image", k
    assert 0.18 <= raw["ground_clearance"]["v"] <= 0.26
    assert raw["rim_inch"]["v"] == 14
    assert 0.20 <= raw["tyre_width_r"]["v"] <= 0.32


def test_assumptions():
    raw = json.load(open(spec.PATH))
    # 重さ・出力・トルクは ×1.30 の車に合わせて決め直した値（2026-11-29。倍率 1 の車は 520 kg・80 kW・100 N·m）
    for k, v in {"mass_body": 700, "driver_mass": 75, "cg_front": 0.40,
                 "power_kw": 104, "power_rpm": 8500, "torque_peak": 130, "torque_rpm": 6500,
                 "idle_rpm": 1200, "limiter_rpm": 9000, "gearbox": "sequential", "gear_count": 6,
                 "drive": "AWD", "awd_front_share": 0.40, "travel_f": 0.280, "travel_r": 0.300,
                 "cd": 0.8, "abs": 0, "tyre_width_f": 0.20}.items():
        assert raw[k] == {"v": v, "src": "assumption"}, k


def test_track_is_width_minus_rear_tyre():
    s = spec.load()
    assert s["track_r"] == pytest.approx(s["width"] - s["tyre_width_r"], abs=1e-9)
    assert s["track_f"] == pytest.approx(s["track_r"], abs=1e-9)


def test_load_returns_plain_values():
    s = spec.load()
    assert s["wheelbase"] == pytest.approx(1.75 * 1.30)
    assert s["gearbox"] == "sequential"


def test_derived_blender_coords():
    d = spec.derived(spec.load())
    k = spec.scale()                       # 下の数字は倍率 1 の値
    assert set(d) == {"r_f", "r_r", "axle_y_f", "axle_y_r", "wheel_z_f", "wheel_z_r"}
    assert d["r_f"] == pytest.approx(0.315 * k)
    assert d["r_r"] == pytest.approx(0.355 * k)
    assert d["axle_y_f"] == pytest.approx(0.875 * k)
    assert d["axle_y_r"] == pytest.approx(-0.875 * k)
    # 後輪が大きいので、後ろの車輪中心が 0.040（倍率 1）高い
    assert d["wheel_z_f"] == pytest.approx(0.315 * k)
    assert d["wheel_z_r"] == pytest.approx(0.355 * k)
