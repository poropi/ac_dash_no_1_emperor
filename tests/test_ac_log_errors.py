"""M5 の試走で AC のログに毎回出た、この車のファイルによる ERROR を再発させない。

ログの文言（accel_ks_drag_20261130_000647・drive_yabitsu_20261130_001914／003219・susp_drift_20261130_005424 の aclog）:
  ERROR: GEAR COULD NOT FIND GEAR_1 … GEAR_6                 （setup.ini の読み込みの直後）
  ERROR: INIReader: content/cars/dash_emperor/data/analog_instruments.ini > KEY_NOT_FOUND: [WATER_TEMP] LUT
文言から「どのファイルのどの節・鍵が要るか」を読み、生成した data/ にそれがあるかを確かめる。
"""
import re

import pytest

import own_values
import physics
import spec

N_GEARS = int(spec.load()["gear_count"])
LOG_ERRORS = (["ERROR: GEAR COULD NOT FIND GEAR_%d" % i for i in range(1, N_GEARS + 1)] +
              ["ERROR: INIReader: content/cars/dash_emperor/data/analog_instruments.ini > KEY_NOT_FOUND: [WATER_TEMP] LUT"])


@pytest.fixture(scope="module")
def data(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    physics.build(out, lods=physics.EXTERIOR_LODS)
    return out


def _needs(msg):
    """ログの 1 行 -> (ファイル, 節, 鍵 or None)。"""
    m = re.fullmatch(r"ERROR: GEAR COULD NOT FIND (GEAR_\d+)", msg)
    if m:
        return "setup.ini", m.group(1), None
    m = re.fullmatch(r"ERROR: INIReader: content/cars/[^/]+/data/(\S+) > KEY_NOT_FOUND: \[(\w+)\] (\w+)", msg)
    assert m, msg
    return m.groups()


@pytest.mark.parametrize("msg", LOG_ERRORS)
def test_log_error_cannot_recur(data, msg):
    f, sec, key = _needs(msg)
    ini = physics.read_ini(data / f, strict=True)
    assert sec in ini, msg
    if key:
        assert ini[sec].get(key), msg


def test_gear_sections_follow_drivetrain(data):
    """[GEARS] USE_GEARSET=0（段ごとのスライダー）。各段の rto があり、drivetrain.ini の比が 1 文字も違わずに候補に入っている
    （無いとセットアップの既定が別の比になり、最高速が変わる）。候補は今の比の上下に 3 つずつ、4% 刻み。"""
    setup = physics.read_ini(data / "setup.ini", strict=True)
    dt = physics.read_ini(data / "drivetrain.ini", strict=True)["GEARS"]
    assert setup["GEARS"]["USE_GEARSET"] == "0"
    assert int(dt["COUNT"]) == N_GEARS and "GEAR_%d" % (N_GEARS + 1) not in setup
    for i in range(1, N_GEARS + 1):
        g = setup["GEAR_%d" % i]
        assert set(g) == {"RATIOS", "NAME", "POS_X", "POS_Y", "HELP"}
        rto = data / g["RATIOS"]
        lines = rto.read_bytes().decode().split("\r\n")
        assert lines[-1] == "" and all(re.fullmatch(r"\d+//\d+\|[0-9.]+", ln) for ln in lines[:-1]), rto.name
        vals = [ln.split("|")[1] for ln in lines[:-1]]
        assert dt["GEAR_%d" % i] in vals, (i, dt["GEAR_%d" % i], vals)
        assert len(vals) == 2 * own_values.SPAN + 1 and vals.index(dt["GEAR_%d" % i]) == own_values.SPAN
        x = [float(v) for v in vals]
        assert x == sorted(x, reverse=True)
        for a, b in zip(x, x[1:]):
            assert a / b == pytest.approx(own_values.STEP, abs=0.003)


def test_rto_files_follow_gearing(tmp_path):
    """rto は physics.gearing から毎回作る（物理の担当が spec を変えても、既定の比が rto に入ったままになる）。"""
    s = spec.load()
    ratios, _, _ = physics.gearing(s, s["mass_body"] + s["driver_mass"])
    files = own_values.ratio_files(ratios)
    assert sorted(files) == ["ratios_%d.rto" % i for i in range(1, len(ratios) + 1)]
    for i, g in enumerate(ratios, 1):
        assert "|%s\r\n" % physics._f(g) in files["ratios_%d.rto" % i]
    other = own_values.ratio_files([3.1, 1.0])
    assert "|3.1\r\n" in other["ratios_1.rto"] and "|1\r\n" in other["ratios_2.rto"]


def test_water_temp_lut_matches_dial(data):
    """LUT は「°C=静止からの角度」。文字盤（design/cockpit/report.md「文字盤の角度と針の初期位置」）は 40・60・80・100・120 °C が
    −90°・−45°・0°・+45°・+90°、静止は 40 °C。LUT と STEP のどちらで読んでも同じ角度になる。"""
    w = physics.read_ini(data / "analog_instruments.ini", strict=True)["WATER_TEMP"]
    assert w["LUT"] == "(40=0|120=180)"
    pts = [tuple(float(x) for x in p.split("=")) for p in w["LUT"].strip("()").split("|")]
    lut = lambda v: pts[0][1] + (v - pts[0][0]) * (pts[1][1] - pts[0][1]) / (pts[1][0] - pts[0][0])
    step = lambda v: float(w["ZERO"]) + (v - float(w["MIN_VALUE"])) * float(w["STEP"])
    for c, dial in ((40, -90), (60, -45), (80, 0), (100, 45), (120, 90)):
        assert -90 + lut(c) == pytest.approx(dial) and -90 + step(c) == pytest.approx(dial), c
