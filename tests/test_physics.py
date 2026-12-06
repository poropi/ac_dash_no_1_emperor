import math

import pytest

import hardpoints
import physics
import spec

WB_KEYS = ("WBCAR_TOP_FRONT WBCAR_TOP_REAR WBCAR_BOTTOM_FRONT WBCAR_BOTTOM_REAR "
           "WBTYRE_TOP WBTYRE_BOTTOM WBCAR_STEER WBTYRE_STEER").split()
# ゲーム PC の Kunos の ks_audi_sport_quattro（AWD）の drivetrain.ini の節とキーの並び（値は写さない）
KUNOS_AWD_SECTIONS = ["HEADER", "TRACTION", "GEARS", "DIFFERENTIAL", "AWD", "GEARBOX", "CLUTCH", "AUTOCLUTCH",
                      "UPSHIFT_PROFILE", "DOWNSHIFT_PROFILE", "AUTOBLIP", "DAMAGE", "AUTO_SHIFTER"]
# 車全体の倍率（spec.json の scale、2026-11-29 ユーザー決定 1.30）。このファイルの長さの数字は倍率 1（全長 2.80 m）の値で書き、K を掛ける
K = spec.scale()
KUNOS_AWD_KEYS = ["FRONT_SHARE", "FRONT_DIFF_POWER", "FRONT_DIFF_COAST", "FRONT_DIFF_PRELOAD",
                  "CENTRE_DIFF_POWER", "CENTRE_DIFF_COAST", "CENTRE_DIFF_PRELOAD",
                  "REAR_DIFF_POWER", "REAR_DIFF_COAST", "REAR_DIFF_PRELOAD"]


@pytest.fixture(scope="module")
def data(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    names = physics.build(out)
    return out, names


def ini(data, name):
    return physics.read_ini(data[0] / name, strict=True)


def vec(v):
    return tuple(float(x) for x in v.split(","))


def test_wbcar_from_hardpoints(data):
    """suspensions.ini の WBCAR_*／WBTYRE_* が hardpoints.to_ac（同じ s で作った表）と一致。前後とも DWB。"""
    s = spec.load(); tbl = hardpoints.table(s)
    sus = ini(data, "suspensions.ini")
    for sec, w, mirror in (("FRONT", "LF", "RF"), ("REAR", "LR", "RR")):
        S = sus[sec]
        assert S["TYPE"] == "DWB"
        want = hardpoints.to_ac(tbl, w, s)
        assert want == hardpoints.to_ac(tbl, mirror, s)          # 左右で同じ値（ini は 1 組しか書けない）
        for k in WB_KEYS:
            assert vec(S[k]) == pytest.approx(want[k], abs=1e-5), (sec, k)
        assert float(S["TRACK"]) == s["track_" + sec[0].lower()]


def test_strut_points_are_the_damper(data):
    """STRUT_CAR／STRUT_TYRE（バスの並び）はダンパーの上下の取付。表から to_ac と同じ変換で出す。"""
    s = spec.load(); tbl = hardpoints.table(s)
    sus = ini(data, "suspensions.ini")
    for sec, w in (("FRONT", "LF"), ("REAR", "LR")):
        cx, cy, cz = hardpoints.wheel_centre(s, w)
        rel = lambda p: (-1 * (cx - p[0]), p[2] - cz, p[1] - cy)   # LF/LR は sx = −1
        assert vec(sus[sec]["STRUT_CAR"]) == pytest.approx(rel(tbl[w]["DAMPER_TOP"]), abs=1e-5)
        assert vec(sus[sec]["STRUT_TYRE"]) == pytest.approx(rel(tbl[w]["DAMPER_BOT"]), abs=1e-5)


def test_radii(data):
    t = ini(data, "tyres.ini")
    assert float(t["FRONT"]["RADIUS"]) == pytest.approx(0.315 * K) and float(t["REAR"]["RADIUS"]) == pytest.approx(0.355 * K)
    # 倍率 1 の 14 インチ（measurements.md）: リムのふちまで (14+1)/2 インチ = 0.1905。拡大後はその K 倍（18.2 インチ）
    assert float(t["FRONT"]["RIM_RADIUS"]) == float(t["REAR"]["RIM_RADIUS"]) == pytest.approx(0.1905 * K, abs=1e-4)
    s = spec.load()
    assert float(t["FRONT"]["WIDTH"]) == s["tyre_width_f"] and float(t["REAR"]["WIDTH"]) == s["tyre_width_r"]


def test_awd_front_share(data):
    d = ini(data, "drivetrain.ini")
    assert d["TRACTION"]["TYPE"] == "AWD"
    assert float(d["AWD"]["FRONT_SHARE"]) / 100 == pytest.approx(0.40)    # Kunos は百分率（quattro は 50）
    assert list(d) == KUNOS_AWD_SECTIONS
    assert list(d["AWD"]) == KUNOS_AWD_KEYS


def test_centre_diff_loose(data):
    a = ini(data, "drivetrain.ini")["AWD"]
    assert float(a["CENTRE_DIFF_POWER"]) <= 0.2
    assert float(a["CENTRE_DIFF_COAST"]) <= 0.2
    assert float(a["CENTRE_DIFF_PRELOAD"]) == 0


def test_level_at_rest(data):
    """静止時の車体の床（kn5 の高さ ground_clearance の箱の底）の地上高を ini の値から出し直す。
    物理の原点は重心。kn5 → 物理は GRAPHICS_OFFSET を足す。輪ごとに:
      ばね上質量 m = TOTALMASS × 配分 / 2 − HUB_MASS、静的たわみ = m g / SPRING_RATE
      静止時の車輪中心 y = BASEY − (ROD_LENGTH − たわみ)、接地点 y = それ − (RADIUS − FZ0/RATE)
      床の地上高 = (GRAPHICS_OFFSET.y + ground_clearance) − 接地点 y"""
    s = spec.load()
    car = ini(data, "car.ini"); sus = ini(data, "suspensions.ini"); t = ini(data, "tyres.ini")
    total = float(car["BASIC"]["TOTALMASS"]); cg = float(sus["BASIC"]["CG_LOCATION"])
    go = vec(car["BASIC"]["GRAPHICS_OFFSET"])
    floor_y = go[1] + s["ground_clearance"]
    h = {}
    for sec, share in (("FRONT", cg), ("REAR", 1 - cg)):
        S, T = sus[sec], t[sec]
        m = total * share / 2 - float(S["HUB_MASS"])
        defl = m * 9.81 / float(S["SPRING_RATE"])
        assert float(T["FZ0"]) == pytest.approx(total * share / 2 * 9.81, rel=1e-3)
        wheel_y = float(S["BASEY"]) - (float(S["ROD_LENGTH"]) - defl)
        ground = wheel_y - (float(T["RADIUS"]) - float(T["FZ0"]) / float(T["RATE"]))
        h[sec] = floor_y - ground
        assert float(car["RIDE"]["PICKUP_%s_HEIGHT" % sec]) == pytest.approx(floor_y, abs=1e-5)
        assert float(S["BUMPSTOP_UP"]) == pytest.approx(s["travel_" + sec[0].lower()] * s["travel_bump_share"])
        assert float(S["BUMPSTOP_DN"]) == pytest.approx(s["travel_" + sec[0].lower()] * (1 - s["travel_bump_share"]))
    assert abs(h["FRONT"] - h["REAR"]) <= 0.010
    for v in h.values():
        assert v == pytest.approx(s["ground_clearance"], abs=0.010)
    # 前後で径が違うので BASEY は前後で違う（後ろが 倍率 1 で 0.040 高い）
    assert float(sus["REAR"]["BASEY"]) - float(sus["FRONT"]["BASEY"]) == pytest.approx(0.040 * K, abs=1e-4)
    # 前軸の物理 z = (1 − CG_LOCATION) × WB = kn5 の前軸 z（WB/2）+ GRAPHICS_OFFSET.z
    assert go[2] + s["wheelbase"] / 2 == pytest.approx((1 - cg) * s["wheelbase"], abs=1e-6)


def test_packer_at_bump_end(data):
    """パッカーは設計のストロークの縮み側の端で効く: PACKER_RANGE（ばねの縮みの物差し）= 静止の縮み（静的たわみ）＋ travel × share。
    静止から前 0.14・後 0.15（倍率 1。拡大後は K 倍）縮んだ所。
    「travel はばねの縮み」の読みの根拠: 試走 1 本目（倍率 1・1.5 Hz）の静止の travel 前 0.116・後 0.112 が、そのときの静的たわみ
    g/(2π·1.5)² = 0.110 と 0.006 以内で合った（いまの静的たわみは振動数を 1/√K にしたので 0.144。test_ride_keeps_sag_ratio）。"""
    s = spec.load()
    sus = ini(data, "suspensions.ini"); car = ini(data, "car.ini")
    total = float(car["BASIC"]["TOTALMASS"]); cg = float(sus["BASIC"]["CG_LOCATION"])
    for sec, share in (("FRONT", cg), ("REAR", 1 - cg)):
        S = sus[sec]
        defl = (total * share / 2 - float(S["HUB_MASS"])) * 9.81 / float(S["SPRING_RATE"])
        bump = s["travel_" + sec[0].lower()] * s["travel_bump_share"]
        assert float(S["PACKER_RANGE"]) == pytest.approx(defl + bump, abs=1e-4)
        assert float(S["PACKER_RANGE"]) - defl == pytest.approx({"FRONT": 0.14, "REAR": 0.15}[sec] * K, abs=1e-4)
    run1_defl = 9.81 / (2 * math.pi * 1.5) ** 2
    assert abs(0.116 - run1_defl) <= 0.006 and abs(0.112 - run1_defl) <= 0.006


# ---------------------------------------------------------------- ×1.30 の車に合わせた物理（2026-11-29）
# 拡大前（倍率 1、車体 520＋運転手 75 = 595 kg、80 kW、ばね 1.5 Hz、ばね下 25／30 kg、タイヤのつぶれ 0.010）と比べる。
# 筋: 加速度（減速度・重さあたりの出力）が同じで長さが K 倍の相似。時間は √K 倍なので、ばねの振動数は 1/√K 倍。
BASE = {"total": 595, "power_w": 80000, "freq": 1.5, "hub_f": 25, "hub_r": 30, "tyre_defl": 0.010,
        "r_f": 0.315, "r_r": 0.355, "track": 1.28, "cg_h": 0.45, "inertia_f": 1.0, "inertia_r": 1.6}


def _wheel_loads(data):
    car = ini(data, "car.ini"); sus = ini(data, "suspensions.ini")
    total = float(car["BASIC"]["TOTALMASS"]); cg = float(sus["BASIC"]["CG_LOCATION"])
    return total, {"FRONT": total * cg / 2, "REAR": total * (1 - cg) / 2}


def test_total_mass_and_power_to_weight(data):
    """車体 700＋運転手 75 = 775 kg。重さあたりの出力は拡大前（80 kW / 595 kg = 134.5 W/kg）と同じ（104 kW は丸めた値で −0.2%）。
    トルク（山 130 N·m・アイドル）も同じ比で上げ、山の回転数・最高出力の回転数・リミッターは変えない。"""
    s = spec.load(); f = physics.PHYS["torque_loss_factor"]
    total, _ = _wheel_loads(data)
    assert total == 775 == s["mass_body"] + s["driver_mass"]
    m = total / BASE["total"]
    assert s["power_kw"] * 1000 / total == pytest.approx(BASE["power_w"] / BASE["total"], rel=0.005)
    assert s["torque_peak"] / total == pytest.approx(100 / BASE["total"], rel=0.005)
    lut = dict(physics.read_lut(data[0] / "power.lut"))
    assert lut[1200] == pytest.approx(60 * m * f, rel=0.002)              # アイドルのトルク（595 kg で 60 N·m）
    assert (s["power_rpm"], s["torque_rpm"], s["limiter_rpm"]) == (8500, 6500, 9000)
    e = ini(data, "engine.ini")
    assert float(e["ENGINE_DATA"]["INERTIA"]) == pytest.approx(0.09 * m, rel=0.002)   # トルクと同じ比で、回転の上がり方が同じ
    assert float(e["COAST_REF"]["TORQUE"]) == pytest.approx(25 * m, rel=0.005)
    assert float(ini(data, "drivetrain.ini")["CLUTCH"]["MAX_TORQUE"]) > s["torque_peak"]


# ---------------------------------------------------------------- ダート向けの足まわり・ブレーキ・差動（2026-11-30 M5）
# 決め方は tools/physics.py の PHYS（ばねの振動数・減衰比・1 g あたりのロール角・着地の g）と設計書 §7「ダート向けの決め直し」。
def test_springs_for_dirt(data):
    """ばね: 前 1.15・後 1.30 Hz（後ろを約 13% 高くする「フラットライド」）。静的たわみ = g/(2πf)²（前 0.188・後 0.147 m）。
    パッカーは静的たわみ + 縮み側のストロークの所（test_packer_at_bump_end）。ばね下の割合は拡大前と同じ（× M）。"""
    sus = ini(data, "suspensions.ini")
    _, wm = _wheel_loads(data)
    f = {}
    for sec in ("FRONT", "REAR"):
        S = sus[sec]; a = sec[0].lower()
        sprung = wm[sec] - float(S["HUB_MASS"])
        k = float(S["SPRING_RATE"])
        f[a] = math.sqrt(k / sprung) / (2 * math.pi)
        assert f[a] == pytest.approx(physics.PHYS["spring_freq_hz"][a], rel=1e-3)
        assert sprung * 9.81 / k == pytest.approx({"f": 0.188, "r": 0.147}[a], abs=1e-3)
        assert float(S["HUB_MASS"]) / wm[sec] == pytest.approx(BASE["hub_" + a] / (BASE["total"] * (0.4 if a == "f" else 0.6) / 2),
                                                               rel=0.005)
    assert 1.10 <= f["r"] / f["f"] <= 1.20


def test_damping_for_dirt(data):
    """減衰比 縮み 0.30・伸び 0.50（ζ = c / (2√(k m))）。速い側は縮み 0.12 m/s から 0.5 倍、伸び 0.20 m/s から 0.8 倍。"""
    sus = ini(data, "suspensions.ini")
    _, wm = _wheel_loads(data)
    for sec in ("FRONT", "REAR"):
        S = sus[sec]
        sprung = wm[sec] - float(S["HUB_MASS"]); k = float(S["SPRING_RATE"])
        crit = 2 * math.sqrt(k * sprung)
        assert float(S["DAMP_BUMP"]) / crit == pytest.approx(0.30, abs=0.002)
        assert float(S["DAMP_REBOUND"]) / crit == pytest.approx(0.50, abs=0.002)
        assert float(S["DAMP_FAST_BUMP"]) / float(S["DAMP_BUMP"]) == pytest.approx(0.5, abs=0.003)
        assert float(S["DAMP_FAST_REBOUND"]) / float(S["DAMP_REBOUND"]) == pytest.approx(0.8, abs=0.003)
        assert (float(S["DAMP_FAST_BUMPTHRESHOLD"]), float(S["DAMP_FAST_REBOUNDTHRESHOLD"])) == (0.12, 0.20)


def test_roll_per_g_and_bump_stop(data):
    """スタビ: 1 g あたり 6.0°、ロールの硬さの前の割合 0.36（ロールの硬さ = Σ(ばね / 2 + スタビ) × トレッド²。スタビは左右の travel の差に
    掛かると読んだ。tools/ride_sim.py と同じ）。2026-11-30 に曲がらない指摘で 0.48 → 0.36（重さの割合 0.40 より後ろ寄り）。
    バンプストップ: 4 g の着地をパッカーから 0.03 m で受け止める（(4 g m − ばね × パッカーの位置) / 0.03）。"""
    sus = ini(data, "suspensions.ini"); car = ini(data, "car.ini")
    total = float(car["BASIC"]["TOTALMASS"]); h = -vec(car["BASIC"]["GRAPHICS_OFFSET"])[1]
    _, wm = _wheel_loads(data)
    per = {sec: (float(sus[sec]["SPRING_RATE"]) / 2 + float(sus["ARB"][sec])) * float(sus[sec]["TRACK"]) ** 2
           for sec in ("FRONT", "REAR")}
    kphi = sum(per.values())
    assert math.degrees(total * 9.81 * h / kphi) == pytest.approx(6.0, abs=0.02)
    assert per["FRONT"] / kphi == pytest.approx(0.36, abs=0.002)
    assert per["FRONT"] / kphi < 0.40                                   # 重さの割合より後ろ寄り（前の外輪に荷重を集めすぎない）
    for sec in ("FRONT", "REAR"):
        S = sus[sec]
        sprung = wm[sec] - float(S["HUB_MASS"]); k = float(S["SPRING_RATE"])
        need = 4 * sprung * 9.81 - k * float(S["PACKER_RANGE"])
        assert float(S["BUMP_STOP_RATE"]) == pytest.approx(need / 0.03, rel=0.002)


def test_settles_within_2s_on_desk(data):
    """§8 の 2: 止まった車を押し下げ・引き上げ・左右に傾けて離したとき、2 秒以内に収まる（机上の模型 tools/ride_sim.py。閾値は M5 と同じ
    travel ±1 mm・ピッチ／ロール ±0.05°）。力はゲームの susp と同じく 0.5 秒でなだらかに抜く場合と、一気に抜く場合の両方。
    この模型は前の版の設定で 1.15・1.19・0.72 秒（なだらか）と出て、ゲームの実測 0.75・1.06・0.52 秒（susp 005424）より長めに出る。"""
    import ride_sim
    for ramp in (ride_sim.RAMP_S, 0.0):
        for kind, r in ride_sim.settle_all(data[0], ramp).items():
            assert r["settle_s"] < 2.0, (ramp, kind, r)
            assert r["peak_disp"] == pytest.approx(0.10, abs=0.012)          # 押していた間に約 0.10 m 動いた


def test_full_braking_dive_on_desk(data):
    """全制動の前のめり（tools/ride_sim.brake_dive。減速度を一気に掛け、アンチダイブなし）。前のばねを 1.15 Hz に柔らかくしたので、
    舗装の 1.0 g では踏み始めの行き過ぎでパッカーを約 17 mm 越える（バンプストップが受ける。4 g の着地を 30 mm で受ける硬さの範囲）が、
    釣り合った後はパッカーの手前に収まる。ダートの 0.8 g では越えても約 5 mm。前の版（1.316 Hz）は 1.0 g で 8 mm 手前だった。"""
    import ride_sim
    g10 = ride_sim.brake_dive(data[0], 1.0); g08 = ride_sim.brake_dive(data[0], 0.8)
    assert g10["static_front"] < g10["packer_front"] - 0.02
    assert -0.03 < g10["margin"] < 0 and g10["margin"] == pytest.approx(-0.017, abs=0.003)
    assert g08["margin"] > -0.01
    assert g10["rear_min"] > g10["rear_droop_end"]                   # 後ろは伸び切らない


def test_brakes_for_dirt(data):
    """ブレーキ: 最大の減速度 1.0 g は前の版と同じ。前後の配分はダートの 0.80 g で前後が同時にロックする理想（physics.brake_split）。
    止まるときの前の荷重の割合 0.40 + 0.80 × 0.585 / 2.275 = 0.606 を、前の制動力の割合 (sh/r_f) / (sh/r_f + (1−sh)/r_r) に等しくおく。
    ハンドブレーキの減速度（HANDBRAKE_TORQUE / r_r / 総重量）は拡大前と同じ（595 kg・半径 0.355 で 580）。"""
    b = ini(data, "brakes.ini")["DATA"]; t = ini(data, "tyres.ini")
    total, _ = _wheel_loads(data)
    sh = float(b["FRONT_SHARE"]); mx = float(b["MAX_TORQUE"]); hb = float(b["HANDBRAKE_TORQUE"])
    r_f, r_r = float(t["FRONT"]["RADIUS"]), float(t["REAR"]["RADIUS"])
    assert 2 * mx * (sh / r_f + (1 - sh) / r_r) / (total * 9.81) == pytest.approx(1.0, abs=0.002)
    phi = 0.40 + 0.80 * 0.45 * K / (1.75 * K)
    assert (sh / r_f) / (sh / r_f + (1 - sh) / r_r) == pytest.approx(phi, abs=0.005)     # FRONT_SHARE を 2 桁に丸めた分
    assert sh == 0.58
    assert physics.brake_split(spec.load(), 1.0) == pytest.approx(0.63, abs=0.005)      # 舗装の 1.0 g なら前 0.63
    assert (hb / r_r / total) == pytest.approx(580 / BASE["r_r"] / BASE["total"], rel=0.01)


def test_diffs_for_dirt(data):
    """差動: 前はほぼ開いた差動、後ろは中くらいの LSD、中央は弱く PRELOAD 0（前後のタイヤ径の違いで中央は常に滑るため）。
    2026-11-30 に曲がらない指摘で 前 0.20/0.10/30 → 0.05/0.03/0、後 0.45/0.25/80 → 0.25/0.12/30。"""
    a = ini(data, "drivetrain.ini")["AWD"]
    v = {k: float(a[k]) for k in KUNOS_AWD_KEYS}
    assert v["FRONT_DIFF_POWER"] < v["REAR_DIFF_POWER"] and v["FRONT_DIFF_COAST"] < v["REAR_DIFF_COAST"]
    assert v["CENTRE_DIFF_PRELOAD"] == 0 and v["CENTRE_DIFF_POWER"] <= 0.2
    assert v["REAR_DIFF_COAST"] < v["REAR_DIFF_POWER"] and v["FRONT_DIFF_COAST"] < v["FRONT_DIFF_POWER"]
    assert (v["FRONT_DIFF_POWER"], v["FRONT_DIFF_PRELOAD"], v["REAR_DIFF_POWER"], v["REAR_DIFF_PRELOAD"]) == (0.05, 0, 0.25, 30)


def test_top_speed_reaches_130(data):
    """最高速: 6 速で 130 km/h に届く（CD 0.8 のまま）。前面面積は寸法から 3.091 m²（倍率 1 で 1.829、K² 倍）。
    130 km/h に要る出力は 空気 ½·1.225·0.8·3.091·36.1³ ≈ 71.3 kW ＋ 転がり 0.015·775·9.81·36.1 ≈ 4.1 kW = 75.4 kW。
    power.lut（駆動損失 0.8 を掛けた値）は 8,500 rpm で 104 × 0.8 = 83.2 kW。釣り合いは 8,727 rpm・133.5 km/h でリミッターの手前。
    ダートの転がり抵抗（c_rr 0.030、仮定）でも 131.8 km/h で、§8 の 5 の 120〜140 km/h に入り、リミッターに当たらない。"""
    s = spec.load()
    total, _ = _wheel_loads(data)
    a = ini(data, "aero.ini")["WING_0"]
    assert float(a["SPAN"]) * float(a["CHORD"]) == pytest.approx(physics.frontal_area(s), abs=1e-3) == pytest.approx(3.091, abs=1e-3)
    cd0 = dict(physics.read_lut(data[0] / "wing_body_AOA_CD.lut"))[0]
    assert cd0 == pytest.approx(s["cd"], abs=1e-3) == pytest.approx(0.8)
    need = physics.resist_n(s, total, 130) * 130 / 3.6
    assert need == pytest.approx(75.4e3, rel=0.005)
    lut = dict(physics.read_lut(data[0] / "power.lut"))
    assert lut[8500] * 8500 * 2 * math.pi / 60 > need
    kmh, rpm, limited = physics.top_speed(s, total)
    assert kmh >= s["top_speed_kmh"] and not limited
    assert kmh == pytest.approx(133.5, abs=0.3) and 8500 < rpm < 9000
    kmh, rpm, limited = physics.top_speed(s, total, physics.PHYS["rolling_coeff_dirt"])
    assert 120 <= kmh <= 140 and not limited
    assert kmh == pytest.approx(131.8, abs=0.3)


def test_tyres_keep_contact_per_weight(data):
    """タイヤ: 静止のつぶれ（FZ0 / RATE）と半径の比が拡大前と同じ（0.010/0.315）、FZ0 は静止荷重。
    縦のばねは車輪の位置のばねの 10 倍以上（ダートでばねを柔らかくしたので、前の版の比より大きい）。
    回転の慣性は「慣性 / 半径²」と総重量の比が同じ（倍率 1 で 1.0／1.6）。摩擦・荷重の感度は tests/test_tyres.py。"""
    t = ini(data, "tyres.ini"); sus = ini(data, "suspensions.ini")
    total, wm = _wheel_loads(data)
    for sec in ("FRONT", "REAR"):
        T = t[sec]; a = sec[0].lower()
        fz0, rate, r = float(T["FZ0"]), float(T["RATE"]), float(T["RADIUS"])
        assert fz0 == pytest.approx(wm[sec] * 9.81, rel=1e-3)
        assert fz0 / rate / r == pytest.approx(BASE["tyre_defl"] / BASE["r_" + a], rel=2e-3)
        assert rate / float(sus[sec]["SPRING_RATE"]) >= 10
        assert float(T["ANGULAR_INERTIA"]) / r ** 2 / total == pytest.approx(BASE["inertia_" + a] / BASE["r_" + a] ** 2 / BASE["total"],
                                                                            rel=0.01)


def test_inertia_and_cg_follow_scale(data):
    """重心の高さと慣性の箱は長さから（倍率 1 の 0.45 と 1.40×0.90×2.60 に K）。重さを変えても値は変わらない
    （AC は INERTIA の箱の寸法と TOTALMASS から慣性を出すので、慣性は重さに比例して増える）。"""
    c = ini(data, "car.ini")["BASIC"]
    assert float(c["TOTALMASS"]) == 775
    assert vec(c["GRAPHICS_OFFSET"])[1] == pytest.approx(-0.45 * K)
    assert vec(c["INERTIA"]) == pytest.approx((1.40 * K, 0.90 * K, 2.60 * K))


def test_limiter_and_shift(data):
    e = ini(data, "engine.ini")["ENGINE_DATA"]
    assert float(e["LIMITER"]) == 9000 and float(e["MINIMUM"]) == 1200
    for a in (ini(data, "drivetrain.ini")["AUTO_SHIFTER"], ini(data, "ai.ini")["GEARS"]):
        assert float(a["UP"]) < 9000 and float(a["DOWN"]) > 1200


def test_power_curve(data):
    """104 kW @8,500・130 N·m @6,500（クランク。倍率 1・595 kg では 80 kW・100 N·m）。lut は駆動損失を掛けた値。"""
    s = spec.load(); f = physics.PHYS["torque_loss_factor"]
    assert (s["power_kw"], s["torque_peak"]) == (104, 130)
    d = dict(physics.read_lut(data[0] / "power.lut"))
    assert d[6500] == pytest.approx(130 * f, abs=0.1)
    assert d[8500] == pytest.approx(104000 / (8500 * 2 * math.pi / 60) * f, abs=0.1)
    assert min(d) == 1200 and max(d) == 9000
    power = {r: v * r * 2 * math.pi / 60 for r, v in d.items()}
    assert max(power, key=power.get) == 8500
    assert max(d, key=d.get) == 6500


def test_gearing(data):
    """6 速・8,500 rpm で 130 km/h（前後の配分で重みを付けた半径）。1 速はアイドルのトルクで 30% 勾配を登れる。"""
    s = spec.load()
    g = ini(data, "drivetrain.ini")["GEARS"]
    assert int(g["COUNT"]) == 6
    ratios = [float(g["GEAR_%d" % i]) for i in range(1, 7)]
    assert ratios == sorted(ratios, reverse=True) and float(g["GEAR_R"]) < 0
    fin = float(g["FINAL"])
    share = s["awd_front_share"]
    r_eff = 1 / (share / (0.315 * K) + (1 - share) / (0.355 * K))
    v6 = 8500 * 2 * math.pi / 60 / (ratios[5] * fin) * r_eff * 3.6
    assert v6 == pytest.approx(130, abs=0.5)
    lut = dict(physics.read_lut(data[0] / "power.lut"))
    m = float(ini(data, "car.ini")["BASIC"]["TOTALMASS"])
    th = math.atan(0.30)
    need = m * 9.81 * (math.sin(th) + physics.PHYS["rolling_coeff"])
    assert lut[1200] * ratios[0] * fin / r_eff > need


def test_graphics_offsets_zero(data):
    g = ini(data, "suspensions.ini")["GRAPHICS_OFFSETS"]
    keys = ["WHEEL_LF", "SUSP_LF", "WHEEL_RF", "SUSP_RF", "WHEEL_LR", "SUSP_LR", "WHEEL_RR", "SUSP_RR"]
    assert sorted(g) == sorted(keys)
    assert all(float(g[k]) == 0 for k in keys)


def test_no_animated_suspension(data):
    assert ini(data, "car.ini")["GRAPHICS"]["USE_ANIMATED_SUSPENSIONS"] == "0"


def test_steer_lock_clears_damper(data):
    """ハンドルいっぱいのとき、前輪のリム・タイヤの内側の面とダンパー（ばねの外側の面の半径 0.049）のすき間が 0.02 以上。
    切れ角は car.ini の値からラックの変位 = STEER_LOCK / |STEER_RATIO| × LINEAR_STEER_ROD_RATIO を出し、
    suspensions.ini のタイロッドの点から左右の向き（±変位）で解き直す。上下端（バンプ・リバウンド）でも見る。"""
    s = spec.load()
    c = ini(data, "car.ini")["CONTROLS"]
    F = ini(data, "suspensions.ini")["FRONT"]
    pts = {k: vec(F[k]) for k in WB_KEYS + ["STRUT_CAR", "STRUT_TYRE"]}
    rack = float(c["STEER_LOCK"]) / abs(float(c["STEER_RATIO"])) * float(c["LINEAR_STEER_ROD_RATIO"])
    angles = [physics.wheel_angle(pts, d) for d in (rack, -rack)]
    assert min(angles) < -5 and max(angles) > 5        # 両方向に切れる
    for a in angles:
        cl = physics.rim_damper_clearance(pts, a, s, "f")
        assert cl >= physics.PHYS["steer_clearance"] == pytest.approx(0.02 * K), (a, cl)
    # 切れ角は上限の 22°（PHYS["steer_lock_max"]）。2026-11-29 M2 にダンパーを低く短くしてからは、ダンパーが許す最大
    # （steer_lock_available、27°）より小さいので、「1.5° 余計に切ると 0.02 を割る」はもう成り立たない。
    # 代わりに、採った角度が上限と一致し、ダンパーが許す最大がそれ以上であることを見る
    worst = max(angles)
    assert worst == pytest.approx(physics.PHYS["steer_lock_max"], abs=0.01)
    avail, _ = physics.steer_lock_available(s)
    assert avail >= physics.PHYS["steer_lock_max"]
    assert physics.rim_damper_clearance(pts, avail + 1, s, "f") < physics.PHYS["steer_clearance"]   # 許す最大の 1° 先で割る


def test_required_files(data):
    names = data[1]
    for n in ("car.ini suspensions.ini tyres.ini drivetrain.ini engine.ini power.lut brakes.ini aero.ini "
              "electronics.ini damage.ini setup.ini lods.ini colliders.ini cameras.ini dash_cam.ini mirrors.ini "
              "lights.ini sounds.ini ambient_shadows.ini ai.ini fuel_cons.ini analog_instruments.ini").split():
        assert n in names and (data[0] / n).is_file(), n
    assert ini(data, "lods.ini")["LOD_0"]["FILE"] == "dash_emperor.kn5"
    e = ini(data, "electronics.ini")
    assert e["ABS"]["PRESENT"] == "0"                 # spec の abs = 0


def test_all_files_parse(data):
    out, names = data
    for n in names:
        p = out / n
        if n.endswith(".ini"):
            physics.read_ini(p, strict=True)
        elif n.endswith(".lut"):
            assert physics.read_lut(p)
    t = physics.read_ini(out / "tyres.ini")
    for sec in ("FRONT", "REAR"):
        assert (out / t[sec]["WEAR_CURVE"]).is_file()
    for sec in ("THERMAL_FRONT", "THERMAL_REAR"):
        assert (out / t[sec]["PERFORMANCE_CURVE"]).is_file()
    assert (out / physics.read_ini(out / "engine.ini")["HEADER"]["POWER_CURVE"]).is_file()


def test_rim_damper_clearance_known_values():
    """手で出した値と照合（静止のみ、許容 0.002）。キングピンは車輪中心から内へ 0.10（車輪の内側の面の上）、鉛直。
    ダンパーの下の端（いちばん近い所）は車輪ローカルで (0.308, −0.10, 0.215)、ばねの外側の半径 0.049
    （2026-11-29 M2: 完成イメージに合わせて低く短く。M1 は (0.26, −0.10, 0.17)）。
    0°: 下の端の半径 √(0.10² + 0.215²) = 0.237 はリムのふち〜タイヤ（0.178〜0.315）の輪の中なので、
        すき間 = 内側の面からの距離 0.308 − 0.10 − 0.049 = 0.159。
    22°: キングピンから見た下の端 (0.208, ·, 0.215) を −22° 回すと、面からの距離 0.208 cos22° − 0.215 sin22° = 0.1123、
        前へ 0.208 sin22° + 0.215 cos22° = 0.2773（半径 0.295 で輪の中）→ すき間 0.1123 − 0.049 = 0.0633。
    ダンパーの上へ行くほど面から離れるので、最小は下の端。
    上の数字は倍率 1 の値。拡大後は幾何が一様に K 倍なので、すき間も K 倍（角度は同じ）。"""
    s = spec.load()
    pts = physics.front_points(s)
    assert physics.rim_damper_clearance(pts, 0, s, static_only=True) == pytest.approx(0.159 * K, abs=0.002 * K)
    assert physics.rim_damper_clearance(pts, 22, s, static_only=True) == pytest.approx(0.0633 * K, abs=0.002 * K)


def test_lods_ini_four_lods(tmp_path):
    """外装（M2）: LOD A〜D の 4 段。LOD_0 は主 kn5、距離は全長 3.64 m から画面の画素で決めた 0/11/43/213/1702 m
    （own_values.lod_distances。2026-11-30 に Kunos の ks_mazda_mx5_nd と同じ 12/40/200/2000 から作り直した）。
    COCKPIT_HR の DISTANCE_SWITCH は LOD B の終わり（COCKPIT_LR が無く、運転席は LOD B まで描く）。
    lods.ini 以外のファイルは 1 段のとき（箱）と 1 文字も変わらない（物理は M1 のまま）。目の位置（car.ini・dash_cam.ini）は運転席の
    DRIVER_EYE に合わせて違い（test_screen_name_depends_on_model）、針（analog_instruments.ini）は運転席のある外装だけ。
    灯火（lights.ini、M4）も灯火のノードがある外装だけ（中身は tests/test_lights.py）。"""
    one = tmp_path / "one"; four = tmp_path / "four"
    physics.build(one)
    physics.build(four, lods=physics.EXTERIOR_LODS)
    L = physics.read_ini(four / "lods.ini", strict=True)
    assert [L["LOD_%d" % i]["FILE"] for i in range(4)] == [
        "dash_emperor.kn5", "dash_emperor_lod_b.kn5", "dash_emperor_lod_c.kn5", "dash_emperor_lod_d.kn5"]
    assert [(L["LOD_%d" % i]["IN"], L["LOD_%d" % i]["OUT"]) for i in range(4)] == [
        ("0", "11"), ("11", "43"), ("43", "213"), ("213", "1702")]
    assert L["COCKPIT_HR"]["DISTANCE_SWITCH"] == "43"
    for f in one.iterdir():
        if f.name not in ("lods.ini", "car.ini", "dash_cam.ini", "analog_instruments.ini", "lights.ini"):
            assert f.read_bytes() == (four / f.name).read_bytes(), f.name
    assert list(physics.read_ini(one / "lights.ini")) == ["HEADER"]
    assert "LIGHT_BRAKE_L" in (four / "lights.ini").read_text()
    one_l = physics.read_ini(one / "lods.ini")
    assert list(one_l) == ["COCKPIT_HR", "LOD_0"] and one_l["LOD_0"]["OUT"] == "2000"


def test_screen_name_depends_on_model(tmp_path):
    """外装は naming.CAR_TITLE（"Dash No01 Emperor"、2026-11-30 ユーザー決定）、箱は M1 の表記のまま。car.ini の違いは SCREEN_NAME と DRIVEREYES（運転席の作者の DRIVER_EYE、
    依頼 04b（案 A）: Blender (0, −0.039407, 1.2180845) -> kn5 (0, 1.21808, −0.03941)。car.ini は 5 桁）だけ。ボンネットのカメラ・鏡の位置は箱と同じ。dash_cam.ini は目の 0.04 m 前。"""
    one = tmp_path / "one"; four = tmp_path / "four"
    physics.build(one)
    physics.build(four, lods=physics.EXTERIOR_LODS)
    a = (one / "car.ini").read_text().splitlines(); b = (four / "car.ini").read_text().splitlines()
    assert [(x, y) for x, y in zip(a, b) if x != y] == [("SCREEN_NAME=Dash Emperor Buggy (M1 box)", "SCREEN_NAME=Dash No01 Emperor"),
                                                        ("DRIVEREYES=0,1.1,-0.1", "DRIVEREYES=0,1.21808,-0.03941")]
    assert physics.read_ini(four / "dash_cam.ini")["DASH_CAM"]["POS"] == "0,1.21808,0.00059"
    assert physics.read_ini(one / "dash_cam.ini")["DASH_CAM"]["POS"] == "0,1.1,-0.06"


def test_analog_instruments(tmp_path):
    """針（運転席の作者の report.md「文字盤の角度と針の初期位置」。12 時 0°、時計回り +）。AC の角度 = ZERO + (値 − MIN_VALUE) × STEP。
    回転計: 0 r/min −132°（静止）→ 10,000 r/min +132°。水温: 40 °C −90°（静止）→ 120 °C +90°。燃料: ⅛（静止 −67.5°）、E −90°・F +90°、
    満タン 30 L。油圧は AC に項目が無いので書かない。箱には針が無い。"""
    one = tmp_path / "one"; four = tmp_path / "four"
    physics.build(one)
    physics.build(four, lods=physics.EXTERIOR_LODS)
    assert "[" not in (one / "analog_instruments.ini").read_text()
    a = physics.read_ini(four / "analog_instruments.ini", strict=True)
    assert sorted(a) == ["FUEL_INDICATOR", "RPM_INDICATOR", "WATER_TEMP"]
    ang = lambda sec, v: float(a[sec]["ZERO"]) + (v - float(a[sec]["MIN_VALUE"])) * float(a[sec]["STEP"])   # 静止からの角度
    r, t, f = a["RPM_INDICATOR"], a["WATER_TEMP"], a["FUEL_INDICATOR"]
    assert (r["OBJECT_NAME"], t["OBJECT_NAME"], f["OBJECT_NAME"]) == ("ARROW_RPM", "ARROW_TEMP", "ARROW_FUEL")
    assert float(r["STEP"]) == pytest.approx(0.0264) and float(r["ZERO"]) == 0 and float(r["MIN_VALUE"]) == 0
    assert ang("RPM_INDICATOR", 0) == pytest.approx(0) and -132 + ang("RPM_INDICATOR", 10000) == pytest.approx(132)
    assert -132 + ang("RPM_INDICATOR", 8000) == pytest.approx(79.2)                   # 赤の始まり（report: +79.2°）
    assert ang("WATER_TEMP", 40) == pytest.approx(0) and -90 + ang("WATER_TEMP", 120) == pytest.approx(90)
    assert -90 + ang("WATER_TEMP", 80) == pytest.approx(0)
    full = physics.PHYS["fuel_l"]
    assert -67.5 + ang("FUEL_INDICATOR", 0) == pytest.approx(-90) and -67.5 + ang("FUEL_INDICATOR", full) == pytest.approx(90)
    assert ang("FUEL_INDICATOR", full / 8) == pytest.approx(0)                         # ⅛ が静止の向き
    assert "OIL" not in (four / "analog_instruments.ini").read_text()
