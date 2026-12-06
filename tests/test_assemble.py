import json
import shutil
import zipfile
from pathlib import Path

import numpy as np
import pytest

import assemble
import csp
import hardpoints
import kn5io
import ksanim
import paths
import spec
import ui
import validate

ROOT = Path(__file__).resolve().parent.parent
HAVE_BLENDER = bool(paths.BLENDER and Path(paths.BLENDER).exists())
HAVE_SOUND = (ROOT / "audio" / "build" / (paths.CAR_NAME + ".bank")).exists()   # 自作の bank（git に入っている。tools/fmod_build.py）
WHEELS = ("LF", "RF", "LR", "RR")


@pytest.fixture(scope="module")
def built(tmp_path_factory):
    if not (HAVE_BLENDER and HAVE_SOUND):
        pytest.skip("Blender or audio/build bank missing")
    out = tmp_path_factory.mktemp("asm") / paths.CAR_NAME
    assemble.assemble(out, zip_path=out.parent / "car.zip", model="box")
    return out


def test_box_build_has_required_files(built):
    assert validate.validate(built, box=True) == []
    assert (built / "data").is_dir() and not (built / "data.acd").exists()
    for f in ["body_shadow.png"] + ["tyre_%d_shadow.png" % i for i in range(4)]:
        assert (built / f).exists()


def test_spring_animations(built):
    text = (built / "extension" / "ext_config.ini").read_text(encoding="utf8")
    assert text == csp.ext_config()
    for i, w in enumerate(WHEELS):
        assert "[ANIMATION_%d]" % i in text and "FILE=spring_%s.ksanim" % w in text
    assert "INPUT=SUSP_TRAVEL" in text and "INPUT_SELECTOR=3" in text


def test_spring_ksanim_exists(built):
    """2 コマ: 0 = 伸び切り Y = L伸び/L静止、1 = 縮み切り Y = L縮み/L静止。回転・位置は kn5 の SPRING_<w> の静止位置、X・Z のスケールは 1。"""
    s = spec.load()
    k = kn5io.read(built / (paths.CAR_NAME + ".kn5"))
    nodes = {n.name: n for n in kn5io.walk(k.root)}
    files = sorted(p.name for p in (built / "animations").glob("spring_*.ksanim"))
    assert files == sorted("spring_%s.ksanim" % w for w in WHEELS)
    for w in WHEELS:
        tr = ksanim.read(built / "animations" / ("spring_%s.ksanim" % w))
        assert list(tr) == ["SPRING_" + w]
        f0, f1 = tr["SPRING_" + w]
        bump, rest, droop = hardpoints.damper_lengths(s, w)
        rest_frame = ksanim.from_matrix(np.array(nodes["SPRING_" + w].matrix).reshape(4, 4))
        assert f0.scale[1] == pytest.approx(droop / rest, abs=1e-4)
        assert f1.scale[1] == pytest.approx(bump / rest, abs=1e-4)
        assert f0.scale[1] > 1.0 > f1.scale[1]
        for fr in (f0, f1):
            assert fr.scale[0] == pytest.approx(1.0, abs=1e-4) and fr.scale[2] == pytest.approx(1.0, abs=1e-4)
            assert np.allclose(fr.pos, rest_frame.pos, atol=1e-4)
            assert abs(np.dot(fr.rot, rest_frame.rot)) == pytest.approx(1.0, abs=1e-4)


def test_wheels_open(built):
    text = (built / "extension" / "ext_config.ini").read_text(encoding="utf8")
    for w in WHEELS:
        assert "[WHEEL_%s]\nIS_OPEN=1" % w in text.replace("\r\n", "\n")


def test_sfx_is_own_bank(built):
    """sfx/ は自作の bank と GUIDs.txt（audio/build/ の写し）。この車の行だけで、借り物（Kunos の車）の名前は無い。"""
    for f in (paths.CAR_NAME + ".bank", "GUIDs.txt"):
        assert (built / "sfx" / f).read_bytes() == (ROOT / "audio" / "build" / f).read_bytes()
    g = (built / "sfx" / "GUIDs.txt").read_text()
    assert "event:/cars/%s/engine_ext" % paths.CAR_NAME in g and "bank:/%s" % paths.CAR_NAME in g
    assert "ks_" not in g and "mx5" not in g and "tatuus" not in g
    assert sorted(p.name for p in (built / "sfx").iterdir()) == sorted([paths.CAR_NAME + ".bank", "GUIDs.txt"])


def test_ui_card_plain(built):
    j = json.loads((built / "ui" / "ui_car.json").read_text(encoding="utf8"))
    assert j["name"] == "Dash No01 Emperor" and j["brand"] == "Original"     # 2026-11-30 ユーザー決定の名前（tools/naming.py）
    sk = [d for d in (built / "skins").iterdir() if d.is_dir()]
    assert len(sk) == 1 and sk[0].name == ui.SKIN
    # 絵は design/ui のものがバイト列のまま入っている（仮の単色の絵ではない）
    for name, dst in ui.IMAGES.items():
        assert (built / dst).read_bytes() == (ui.DESIGN_UI / name).read_bytes(), dst
    assert not (built / "ui" / "logo.png").exists()     # logo.png は車フォルダの直下（validate.COMMON_FILES）
    assert j["description"] == ui.description()


def test_zip_layout(built):
    """zip は AC の content/ の形: 車は content/cars/dash_emperor/、運転手の体は content/driver/dash_emperor_driver.kn5（車のフォルダに入れない）。"""
    names = zipfile.ZipFile(built.parent / "car.zip").namelist()
    assert "content/cars/dash_emperor/dash_emperor.kn5" in names
    assert "content/driver/dash_emperor_driver.kn5" in names
    # 直下は説明書き readme.txt だけ（2026-11-30 配布の準備。車のフォルダにも同じ物）
    assert all(n.startswith(("content/cars/dash_emperor/", "content/driver/")) for n in names if n != "readme.txt")
    assert "readme.txt" in names and "content/cars/dash_emperor/readme.txt" in names
    assert [n for n in names if n.startswith("content/driver/")] == ["content/driver/dash_emperor_driver.kn5"]
    z = zipfile.ZipFile(built.parent / "car.zip")
    assert z.read("readme.txt") == z.read("content/cars/dash_emperor/readme.txt")
    assert validate.release_problems(built, zip_path=built.parent / "car.zip") == []


def test_driver_files_present(built):
    """運転手は自作（tools/driver.py）: 車のフォルダに 3 点、隣の driver/ に体の kn5。借り物の Kunos の運転手（driver_no_HANS）は使わない。"""
    for f in validate.DRIVER_FILES:
        assert (built / f).stat().st_size > 0, f
    assert (built.parent / "driver" / "dash_emperor_driver.kn5").stat().st_size > 0
    assert validate.driver_problems(built) == []
    ini = (built / "data" / "driver3d.ini").read_text()
    assert "NAME=dash_emperor_driver" in ini and "driver_no_HANS" not in ini


def test_driver3d_ini_values():
    """driver3d.ini: 体は content/driver/dash_emperor_driver.kn5、LOCK は steer.ksanim の動きの範囲 = 車のハンドルが回る
    片側の角度（PHYS["steer_lock_wheel"] = 270°。AC は LOCK を超えるとコマを端で止めず戻すので、2026-11-29 試走
    susp_drift_20261129_203116）。下がる側の手が握っていられる cockpit_points.GRIP_DOWN_DEG（持ち替える角度）とは別、
    頭の動きは首を傾けず顔を向けるだけ（神奈中バス MOD と同じ）、運転席の視点でヘルメット・バイザー・首を隠す。"""
    import tempfile
    import driver
    import physics
    with tempfile.TemporaryDirectory() as t:
        f = Path(t) / "driver3d.ini"
        f.write_text(driver.driver3d_ini(), encoding="utf8")
        ini = physics.read_ini(f)
    assert ini["MODEL"] == {"NAME": "dash_emperor_driver", "POSITION": "0,0,0"}
    import cockpit_points
    assert ini["STEER_ANIMATION"] == {"NAME": "steer.ksanim", "LOCK": "270"} and physics.PHYS["steer_lock_wheel"] == 270
    assert cockpit_points.GRIP_DOWN_DEG == 50.0 and driver.STEER_ANIM_LOCK_DEG == 270.0   # 持ち替える角度は別の値
    assert ini["HEAD_MOVEMENT"] == {"FILTER": "0.15", "MAX_G": "0.3", "ROLL_MAX_DEG": "0", "PITCH_MAX_DEG": "0", "YAW_MAX_DEG": "5"}
    assert [ini["HIDE_OBJECT_%d" % i]["NAME"] for i in range(3)] == ["DRIVER:HELMET", "DRIVER:VISOR", "DRIVER:NECK"]
    assert ini["SHIFT_ANIMATION"]["PRELOAD_RPM"] == str(physics.PHYS["shift_up_rpm"] - 300)
