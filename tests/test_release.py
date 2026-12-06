"""配布の準備（2026-11-30）: 名前の定数、Kunos の車と同じだった値の作り直し、readme.txt、配る物の検査（validate.release_problems）。"""
import json
import re
import zipfile
from pathlib import Path

import pytest

import naming
import own_values
import paths
import physics
import readme
import spec
import ui
import validate

ROOT = paths.WORK
BORROWED = ROOT / "refs" / "borrowed"
MX5_ACD = BORROWED / "ks_mazda_mx5_nd" / "data.acd"
QUATTRO = BORROWED / "ks_audi_sport_quattro" / "data"
GUIDS = ROOT / "audio" / "build" / "GUIDs.txt"
# Kunos と同じ値でもよい物（理由つき）
SAME_OK = {
    ("LOD_0", "IN"): "最初の LOD は 0 m から（決まり）",
    ("BODY_WORK", "GAIN"): "倍率 1（掛けない）",
    ("BACKFIRE", "MAXGAS"): "0 でバックファイアを鳴らさない（音の素材が無い）",
}


def _parse_ini(text):
    path = Path(__import__("tempfile").mkdtemp()) / "x.ini"
    path.write_text(text.replace("\r", ""), encoding="utf8")
    return physics.read_ini(path)


def kunos_inis(name):
    """[(車, ini の dict)]。refs/borrowed（git に入れない）が無ければ skip。"""
    out = []
    if MX5_ACD.is_file():
        import acd
        d = dict(acd.read_acd(MX5_ACD, "ks_mazda_mx5_nd"))
        out.append(("ks_mazda_mx5_nd", _parse_ini(d[name].decode("latin-1"))))
    if (QUATTRO / name).is_file():
        out.append(("ks_audi_sport_quattro", _parse_ini((QUATTRO / name).read_text(encoding="latin-1"))))
    if not out:
        pytest.skip("refs/borrowed が無い（Kunos の車と比べられない）")
    return out


@pytest.fixture(scope="module")
def data(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    physics.build(out, lods=physics.EXTERIOR_LODS)
    return out


def _num(v):
    try:
        return float(v)
    except ValueError:
        return v


@pytest.mark.parametrize("name", ["lods.ini", "sounds.ini"])
def test_not_same_as_kunos(data, name):
    """lods.ini（LOD の距離と DISTANCE_SWITCH）と sounds.ini の係数は、Kunos の MX-5・quattro のどちらとも一致しない
    （同じ節・同じ鍵で値が同じ物が、SAME_OK の外に無い）。"""
    mine = physics.read_ini(data / name, strict=True)
    same = []
    for car, ini in kunos_inis(name):
        for sec, kv in mine.items():
            for k, v in kv.items():
                if k == "FILE" or (sec, k) in SAME_OK:
                    continue
                if sec in ini and k in ini[sec] and _num(ini[sec][k]) == _num(v):
                    same.append((car, sec, k, v))
    assert same == []


def test_lod_distances_from_size():
    """画面の画素で決める: 縦 1,080 px・縦の画角 60° で、全長 3.64 m の車が 300・80・16・2 px になる距離。全長に比例する。"""
    import math
    f = 540 / math.tan(math.radians(30))
    assert own_values.lod_distances(3.64) == [(0, 11), (11, 43), (43, 213), (213, 1702)]
    for (_, out), px in zip(own_values.lod_distances(3.64), own_values.LOD_PX):
        assert 3.64 * f / out == pytest.approx(px, rel=0.05)
    assert own_values.lod_distances(7.28)[0][1] == 23                     # 2 倍の車は 2 倍の距離
    assert [(a, b) for _, a, b in physics.EXTERIOR_LODS] == own_values.lod_distances(spec.load()["length"])
    assert own_values.cockpit_switch(physics.EXTERIOR_LODS) == physics.EXTERIOR_LODS[1][2]
    assert own_values.cockpit_switch([("a.kn5", 0, 2000)]) == 2000


def test_sound_coefficients_derivation(data):
    """風: 30 km/h で 0.10、最高速で 0.90 の 2 次式。転がり: 最高速で 0.85 の 1 次。鳴きの音程: 0.30 m / 平均の半径。
    小さい係数を指数（3.59e-05 など）で書かない。"""
    s = spec.load()
    snd = physics.read_ini(data / "sounds.ini", strict=True)
    w, r, k = snd["WIND"], snd["TYRE_ROLLING"], snd["SKIDS"]
    vol = lambda sec, v: float(sec["SPEED_GAIN_0"]) * v + float(sec["SPEED_GAIN_1"]) * v * v
    top = s["top_speed_kmh"]
    assert vol(w, 30) == pytest.approx(own_values.WIND_AT_30, abs=0.003)
    assert vol(w, top) == pytest.approx(float(w["VOLUME_GAIN"]), abs=0.01) and float(w["VOLUME_GAIN"]) < 1.0
    assert vol(r, top) == pytest.approx(float(r["VOLUME_GAIN"]), abs=0.01)
    assert float(k["PITCH_BASE"]) == pytest.approx(0.30 / ((s["tyre_diameter_f"] + s["tyre_diameter_r"]) / 4), abs=0.005)
    assert "e-" not in (data / "sounds.ini").read_text()
    assert snd["ENGINE"]["POSITION"] == "rear" and snd["BACKFIRE"]["MAXRPM"] == str(int(s["limiter_rpm"]))


def test_name_is_one_constant(tmp_path):
    """名前は tools/naming.py の 1 か所（2026-11-30 ユーザー決定「Dash No01 Emperor」）。ui_car.json の name・car.ini の
    SCREEN_NAME・readme.txt の日本語と英語が同じ。フォルダ名・ブランド・「ミニ四駆」は変えない。"""
    assert naming.CAR_TITLE == "Dash No01 Emperor"
    card = ui.card()
    assert card["name"] == naming.CAR_TITLE and card["brand"] == naming.BRAND == "Original"
    assert paths.CAR_NAME == "dash_emperor"
    physics.build(tmp_path, lods=physics.EXTERIOR_LODS)
    assert physics.read_ini(tmp_path / "car.ini")["INFO"]["SCREEN_NAME"] == naming.CAR_TITLE
    ja, en = readme.text(30, TYRE).split("=" * 72)
    assert ja.startswith(naming.CAR_TITLE + "（") and en.strip().startswith(naming.CAR_TITLE + " (")
    assert "「%s」を選ぶ" % naming.CAR_TITLE in ja and 'Pick "%s"' % naming.CAR_TITLE in en
    assert "ミニ四駆" in card["description"]
    assert card["author"] == naming.AUTHOR == "poropi"                 # 2026-11-30 ユーザー決定


TYRE = {"tyre": "Dirt", "tyre_short": "DT", "hint": "GRAVEL", "p_static": "13", "p_min": "8", "p_max": "22"}


@pytest.mark.skipif(not GUIDS.is_file(), reason="audio/build/GUIDs.txt が無い")
def test_readme_contents(tmp_path):
    """readme.txt: 作者 poropi・許諾 CC BY-NC 4.0（2026-11-30 ユーザー決定）、エンジン音の Pixabay の条件は別、入れ方・CSP の版・
    ダートのタイヤ（TYPE_HINT=GRAVEL は CSP 0.2.4 から、SurfacesFX の推奨）・空気圧の幅・CSP なしの範囲・クレジット・
    文字盤の書体は描き直し中・自作の物・AC と同じ値の説明。タイヤの値は組み上げた data/ から読む。
    UTF-8（BOM 付き）・CRLF。GUID のミキサーの行（bus:/・vca:/・bank:/common）は 30 行。"""
    (tmp_path / "sfx").mkdir()
    (tmp_path / "sfx" / "GUIDs.txt").write_bytes(GUIDS.read_bytes())
    physics.build(tmp_path / "data", lods=physics.EXTERIOR_LODS)
    facts = readme.tyre_facts(tmp_path / "data")
    t = physics.read_ini(tmp_path / "data" / "tyres.ini")["FRONT"]
    sp = physics.read_ini(tmp_path / "data" / "setup.ini")["PRESSURE_LF"]
    assert facts == {"tyre": t["NAME"], "tyre_short": t["SHORT_NAME"], "hint": t["TYPE_HINT"],
                     "p_static": t["PRESSURE_STATIC"], "p_min": sp["MIN"], "p_max": sp["MAX"]}
    body = readme.build(tmp_path)
    raw = (tmp_path / readme.NAME).read_bytes()
    assert raw.startswith(b"\xef\xbb\xbf") and b"\r\n" in raw and b"\r\r" not in raw
    assert readme.mixer_lines(GUIDS.read_text()) == 30
    ja, en = body.split("=" * 72)
    for x in (ja, en):
        for w in ("0.3.0-preview619", "163936", "Mt9", "u_mhcrj9o8m3", "Pixabay Content License",
                  "https://pixabay.com/sound-effects/city-mt9-163936/", "https://creativecommons.org/licenses/by-nc/4.0/",
                  "CC BY-NC 4.0", "poropi", "content/cars/dash_emperor/", "content/driver/dash_emperor_driver.kn5",
                  "bus:/", "vca:/", "bank:/common", "Kunos", "30 ", "CSP", "SurfacesFX", "TYPE_HINT=%s" % facts["hint"],
                  readme.CSP_GRAVEL, "%s (%s)" % (facts["tyre"], facts["tyre_short"]) if x is en else
                  "%s（%s）" % (facts["tyre"], facts["tyre_short"])):
            assert w in x, (w, x[:40])
    assert "%s〜%s psi" % (facts["p_min"], facts["p_max"]) in ja and "from %s to %s psi" % (facts["p_min"], facts["p_max"]) in en
    assert "\n作者: poropi\n" in ja and "\nAuthor: poropi\n" in en
    assert "配布・改変の条件: " + naming.LICENSE_NAME_JA in ja
    assert "Terms for redistribution and modification: " + naming.LICENSE_NAME_EN in en
    assert "営利目的では使えない" in ja and "not for commercial purposes" in en
    assert "作者（poropi）の表示" in ja and "Keep the author credit (poropi)" in en
    # エンジン音は CC BY-NC とは別に Pixabay の条件
    assert "これとは別に Pixabay Content License の条件" in ja and "additionally under the Pixabay Content License" in en
    # 文字盤の書体（依頼 04f で描き直し）: Barlow の 2 書体・v1.408・SIL OFL 1.1。描き直す前の macOS の書体の名前は残さない
    assert readme.FONT_JA in ja and readme.FONT_EN in en
    for x in (ja, en):
        for w in ("Barlow Condensed SemiBold", "Barlow Semi Condensed Medium", "1.408", "The Barlow Project Authors",
                  "SIL Open Font License 1.1", "https://openfontlicense.org/", "interior_dial_print"):
            assert w in x, w
    for w in ("Arial", "DIN Alternate", "描き直し"):
        assert w not in body, w
    for w in readme.FORBIDDEN:
        assert w not in body, w


def test_readme_says_dirt_untested():
    """「遊び方」に、ダートの路面は未確認・舗装路は確認済み・作者 poropi へ、を日英で書く（2026-11-30 ユーザー決定）。"""
    facts = {"tyre": "T", "tyre_short": "t", "hint": "GRAVEL", "p_static": "1", "p_min": "1", "p_max": "2"}
    ja, en = readme.text(30, facts).split("=" * 72)
    assert "- " + readme.DIRT_NOTE_JA in ja.split("■ 遊び方")[1].split("■ クレジット")[0]
    assert "- " + readme.DIRT_NOTE_EN in en.split("* Driving")[1].split("* Credits")[0]
    for w in ("まだ確かめていない", "舗装路", "poropi"):
        assert w in readme.DIRT_NOTE_JA
    for w in ("untested", "paved", "poropi"):
        assert w in readme.DIRT_NOTE_EN


# ---- validate.release_problems（配る物の検査）----
def _car(tmp_path, desc="ok", with_readme=True):
    car = tmp_path / paths.CAR_NAME
    (car / "ui").mkdir(parents=True)
    (car / "ui" / "ui_car.json").write_text(json.dumps({"description": desc}, ensure_ascii=False), encoding="utf8")
    if with_readme:
        (car / readme.NAME).write_text("readme", encoding="utf8")
    return car


def test_release_clean(tmp_path):
    warns = []
    assert validate.release_problems(_car(tmp_path), warns, borrowed={"0" * 64: "x"}) == [] and warns == []


@pytest.mark.parametrize("word", readme.FORBIDDEN)
def test_release_flags_no_redistribution(tmp_path, word):
    bad = validate.release_problems(_car(tmp_path, desc="説明。" + word), borrowed={"0" * 64: "x"})
    assert any(word in b for b in bad), bad


def test_release_flags_borrowed_file(tmp_path):
    car = _car(tmp_path)
    (car / "data").mkdir()
    (car / "data" / "tyres.ini").write_bytes(b"kunos bytes")
    bad = validate.release_problems(car, borrowed={validate._sha(b"kunos bytes"): "ks_x/data/tyres.ini"})
    assert bad == ["借り物と同じファイル: data/tyres.ini（ks_x/data/tyres.ini と SHA256 が同じ）"]


def test_release_warns_without_borrowed_table(tmp_path):
    warns = []
    assert validate.release_problems(_car(tmp_path), warns, borrowed={}) == []
    assert len(warns) == 1 and "照合" in warns[0]


def test_release_checks_zip(tmp_path):
    car = _car(tmp_path)
    zp = tmp_path / "x.zip"
    with zipfile.ZipFile(zp, "w") as z:
        z.writestr("content/cars/%s/ui/ui_car.json" % paths.CAR_NAME, "{}")
        z.writestr("content/cars/%s/x.bin" % paths.CAR_NAME, b"kunos bytes")
    bad = validate.release_problems(car, zip_path=zp, borrowed={validate._sha(b"kunos bytes"): "k"})
    assert "zip の直下に readme.txt が無い: x.zip" in bad and "zip の車のフォルダに readme.txt が無い: x.zip" in bad
    assert any("zip:content/cars/%s/x.bin" % paths.CAR_NAME in b for b in bad)


def test_release_missing_readme_is_required():
    assert readme.NAME in validate.FIXED


@pytest.mark.skipif(not (BORROWED.is_dir() and (ROOT / "build" / paths.CAR_NAME).is_dir()), reason="build/ か refs/borrowed が無い")
def test_built_release_clean():
    """組み立て済みの build/（python3 tools/assemble.py の後）に、借り物のファイル・配布できない文言が無く、readme がある。"""
    car = ROOT / "build" / paths.CAR_NAME
    if not (car / readme.NAME).is_file():
        pytest.skip("build/ が readme.txt を入れる前の物（assemble.py を流し直す）")
    assert validate.release_problems(car) == []


@pytest.mark.skipif(not (ROOT / "build" / paths.CAR_NAME / validate.MAIN).is_file(), reason="build/ が無い")
def test_built_dial_is_redrawn_print():
    """主 kn5 の文字盤のテクスチャ（interior_dial_print.dds）が、依頼 04f で配布してよい書体（Barlow、SIL OFL 1.1）で描き直した
    design/cockpit/interior_dial_print.png と画素で同じ（readme の書体の行の前提。design a6f7334）。"""
    import numpy as np
    from PIL import Image
    import kn5io
    k = kn5io.read(ROOT / "build" / paths.CAR_NAME / validate.MAIN)
    tex = [t for t in k.textures if t.name == "interior_dial_print.dds"]
    assert len(tex) == 1
    got = validate._dds_rgb(tex[0].data)
    want = np.asarray(Image.open(ROOT / "design" / "cockpit" / "interior_dial_print.png").convert("RGB"))
    assert got.shape == want.shape and np.array_equal(got, want)
