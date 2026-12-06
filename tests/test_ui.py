"""選択画面の絵と ui_car.json（tools/ui.py）。Blender の要らない部分だけ。組み立てた build/ の中は test_assemble.py の test_ui_card_plain。"""
import json
import shutil

import pytest
from PIL import Image

import naming
import physics
import readme
import spec
import ui

# 前の説明（M1 の箱の試作段階）に入っていた、今は正しくない言い方
STALE = ["箱のモデル", "試作段階", "借り", "box-model", "box model", "prototype", "borrowed", "temporary"]


def test_design_images_have_report_size():
    """design/ui の絵が report.md のとおりの大きさと色の形式（badge・logo 128×128 RGBA、livery 64×64、preview 1022×575）。"""
    assert set(ui.IMAGES) == set(ui.IMAGE_FORMAT)
    for name, (size, mode) in ui.IMAGE_FORMAT.items():
        im = Image.open(ui.DESIGN_UI / name)
        assert (im.size, im.mode) == (size, mode), name


def test_build_copies_design_images(tmp_path):
    ui.build(tmp_path)
    for name, dst in ui.IMAGES.items():
        assert (tmp_path / dst).read_bytes() == (ui.DESIGN_UI / name).read_bytes(), dst
        size, mode = ui.IMAGE_FORMAT[name]
        im = Image.open(tmp_path / dst)
        assert (im.size, im.mode) == (size, mode), dst
    assert ui.IMAGES["badge.png"] == "ui/badge.png" and ui.IMAGES["logo.png"] == "logo.png"
    assert (tmp_path / "skins" / ui.SKIN / "paint.dds").is_file() and (tmp_path / "skins" / ui.SKIN / "ui_skin.json").is_file()


def test_build_stops_without_images(tmp_path):
    """絵が 1 つでも無ければ止まる（仮の絵へ戻らない）。何も書かない。"""
    src = tmp_path / "src"
    src.mkdir()
    for name in ui.IMAGES:
        if name != "logo.png":
            shutil.copyfile(ui.DESIGN_UI / name, src / name)
    out = tmp_path / "out"
    with pytest.raises(FileNotFoundError, match="logo.png"):
        ui.build(out, src=src)
    assert not out.exists()


def test_description_current():
    d = ui.card()["description"]
    ja, en = d.split("\n")                       # 日本語と英語の 2 段落
    for w in STALE:
        assert w not in d, w
    # 配布の前提（2026-11-30）: 「個人利用のみ・再配布不可」を外し、readme.txt を指す
    for w in readme.FORBIDDEN:
        assert w not in d, w
    assert ja.endswith(naming.TERMS_JA) and en.endswith(naming.TERMS_EN) and "readme.txt" in naming.TERMS_JA
    assert naming.CONCEPT_JA % {"drive": "4WD"} in ja and naming.CONCEPT_EN % {"drive": "4WD"} in en
    assert "ミニ四駆" in ja and "mini 4WD" in en        # 商標の扱いが決まるまで今のまま（ユーザーが確かめている）
    assert ui.SOUND_JA in ja and ui.SOUND_EN in en
    # エンジン音は自作（8d496f3）。素材の許諾の名前を書き、作り替え中の文は残さない
    assert "自作" in ui.SOUND_JA and "Pixabay Content License" in ui.SOUND_JA and "作り替え" not in ja
    assert "original" in ui.SOUND_EN and "Pixabay Content License" in ui.SOUND_EN and "reworked" not in en
    assert "外装・運転席・運転手" in ja and "exterior, cockpit and driver" in en
    # 寸法・性能は spec（×1.30 の後）から
    s = spec.load()
    for text in (ja, en):
        for v in ("3.64", "2.02", "1.82", "2.28", "775", "104", "130"):
            assert v in text, (v, text)
    assert s["length"] == pytest.approx(3.64) and s["width"] == pytest.approx(2.015)
    assert s["mass_body"] + s["driver_mass"] == 775 and s["power_kw"] == 104 and s["torque_peak"] == 130


def test_specs_topspeed_from_physics():
    s = spec.load()
    c = ui.card()["specs"]
    kmh = physics.top_speed(s, s["mass_body"] + s["driver_mass"])[0]
    assert c["topspeed"] == "%dkm/h" % int(kmh) == "133km/h"
    assert "%d km/h" % int(kmh) in ui.card()["description"]
    assert c["acceleration"] == "--s"          # 今の車での drag400 の試走が無い（ui.card のコメント）
    assert c["weight"] == "775kg"


def test_card_is_json():
    json.loads(json.dumps(ui.card(), ensure_ascii=False))
