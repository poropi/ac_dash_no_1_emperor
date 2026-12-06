"""ui/ui_car.json・ui/badge.png・車フォルダの logo.png と、既定スキン 1 つ（skins/0_default/）。

絵はデザイン担当の design/ui/ のもの（依頼 05、コミット 8237c4b、design/ui/report.md）をバイト列のまま写す:
  design/ui/badge.png   → ui/badge.png                  （128×128 RGBA）
  design/ui/logo.png    → logo.png（車フォルダの直下）  （128×128 RGBA）
  design/ui/livery.png  → skins/0_default/livery.png    （64×64 RGB）
  design/ui/preview.jpg → skins/0_default/preview.jpg   （1022×575 RGB）
logo.png は車フォルダの直下に置く。動く 3 台（ks_toyota_ae86・tky_bus_jetset・nix_suzuki_swift_sport_ht81s）に共通の置き場所で、
validate.COMMON_FILES もそこを要る。神奈中バス MOD（tools/ui.py）も同じ。絵が 1 つでも無ければ止める（仮の絵は作らない）。

スキンの paint.dds は、主 kn5 の paint マテリアルの txDiffuse（paint.dds）と同名なので AC がこれで差し替える
（バス MOD の tools/skins.py と同じ作り）。外装では主 kn5 に入れた塗装（外装の paint_livery.png）と同じバイト列を渡す。
渡さないとき（M1 の箱）は橙の 1 色。"""
import argparse
import json
import math
import shutil
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path

import naming
import paths
import physics
import spec
import textures

DESIGN_UI = paths.WORK / "design" / "ui"
SKIN = "0_default"
# design/ui のファイル -> 組み立て先（車フォルダからの相対）
IMAGES = {
    "badge.png": "ui/badge.png",
    "logo.png": "logo.png",
    "livery.png": "skins/%s/livery.png" % SKIN,
    "preview.jpg": "skins/%s/preview.jpg" % SKIN,
}
# 絵の大きさと色の形式（design/ui/report.md）。tests/test_ui.py が design/ui と組み立て後の両方で確かめる
IMAGE_FORMAT = {"badge.png": ((128, 128), "RGBA"), "logo.png": ((128, 128), "RGBA"),
                "livery.png": ((64, 64), "RGB"), "preview.jpg": ((1022, 575), "RGB")}

# 音の一文。エンジン音は別の担当が自作の音へ替えている途中なので、何が入っているかを断定しない。
# 自作の音が入ったら、この 2 つだけを書き直す（説明のほかの文は spec から作る）
# エンジン音は自作の bank（8d496f3。素材は design/sound/samples.md の Pixabay の録音、Pixabay Content License で改変して使う）
SOUND_JA = "エンジン音は自作（Pixabay Content License の素材を加工）。"
SOUND_EN = "The engine sound is original, made from material under the Pixabay Content License."
# 説明の最後の一文。配布の前提（2026-11-30 に「個人利用のみ・再配布不可」から替えた）。許諾の中身は readme.txt（tools/readme.py）
TERMS_JA = naming.TERMS_JA
TERMS_EN = naming.TERMS_EN


def _m(v, nd=2):
    """長さを小数 nd 桁の文字列に（四捨五入。2.015 → 2.02、2.275 → 2.28。'%.2f' は浮動小数の端数で切り捨てになる）。"""
    return str(Decimal(repr(v)).quantize(Decimal(1).scaleb(-nd), rounding=ROUND_HALF_UP))


def _total(s):
    return s["mass_body"] + s["driver_mass"]


def top_speed_kmh(s=None):
    """最高速の机上の値（physics.top_speed、6 速で駆動力と抵抗が釣り合う速さ）を整数の km/h に。
    ×1.30 の車での試走（drag400）はまだ無い（export/ac/accel_* はどれも拡大と物理の決め直しの前）。"""
    s = s or spec.load()
    return int(physics.top_speed(s, _total(s))[0])


def description(s=None):
    """ui_car.json の説明。日本語と英語の 2 段落（改行 1 つで区切る）。寸法・性能は spec.json（倍率を掛けた値）から作る。"""
    s = s or spec.load()
    drive = {"AWD": "4WD", "RWD": "RWD", "FWD": "FWD"}[s["drive"]]
    box_ja = {"sequential": "シーケンシャル"}.get(s["gearbox"], s["gearbox"])
    v = dict(L=_m(s["length"]), W=_m(s["width"]), H=_m(s["height"]), WB=_m(s["wheelbase"]), M=round(_total(s)),
             kw=round(s["power_kw"]), nm=round(s["torque_peak"]), g=int(s["gear_count"]), top=top_speed_kmh(s), drive=drive)
    ja = (naming.CONCEPT_JA % v +
          "外装・運転席・運転手まで作り込んだ。全長 %(L)s m・全幅 %(W)s m・全高 %(H)s m、ホイールベース %(WB)s m、"
          "重さ %(M)d kg（運転手込み）。%(kw)d kW・%(nm)d N·m、%(g)d 速" % v + box_ja +
          "、最高速は計算で約 %(top)d km/h。諸元は想定の値で、実測ではない。" % v + SOUND_JA + TERMS_JA)
    en = (naming.CONCEPT_EN % v +
          "The exterior, cockpit and driver are fully modelled. Length %(L)s m, width %(W)s m, height %(H)s m, "
          "wheelbase %(WB)s m, %(M)d kg with the driver. %(kw)d kW and %(nm)d Nm, %(g)d-speed " % v + s["gearbox"] +
          ", top speed about %(top)d km/h (calculated). The figures are assumptions, not measurements. " % v
          + SOUND_EN + " " + TERMS_EN)
    return ja + "\n" + en


def card():
    s = spec.load()
    lut = physics.make_power_lut(s, factor=1.0)
    torque = [[0.0, 0.0]] + [[float(r), float(nm)] for r, nm in lut]
    power = [[0.0, 0.0]] + [[float(r), round(nm * r * 2 * math.pi / 60 / 745.7, 1)] for r, nm in lut]
    mass = _total(s)
    bhp = s["power_kw"] * 1.341
    return {
        "name": naming.CAR_TITLE,
        "brand": naming.BRAND,
        "description": description(s),
        "tags": ["#buggy", "4wd", "open wheel", "original"],
        "class": "street",
        # acceleration（0-100 km/h）は "--" のまま: 今の車（×1.30・775 kg・104 kW）での drag400 の試走が無く、
        # 発進の空転・変速の時間を含む計算も tools に無い（top_speed_kmh の docstring）
        "specs": {"bhp": "%dbhp" % round(bhp), "torque": "%dNm" % round(s["torque_peak"]), "weight": "%dkg" % round(mass),
                  "topspeed": "%dkm/h" % top_speed_kmh(s), "acceleration": "--s", "pwratio": "%.1fkg/HP" % (mass / bhp)},
        "torqueCurve": torque, "powerCurve": power,
        "country": "Japan", "author": naming.AUTHOR, "version": naming.VERSION, "year": 2026,
    }


def missing_images(src=None):
    src = Path(src or DESIGN_UI)
    return [n for n in IMAGES if not (src / n).is_file()]


def build(out=None, paint_dds=None, src=None):
    """paint_dds: スキンの paint.dds に書くバイト列（外装の塗装。None なら M1 の箱の橙の 1 色）。
    src: 絵の置き場（既定は design/ui）。絵が 1 つでも無ければ FileNotFoundError で止める。"""
    src = Path(src or DESIGN_UI)
    miss = missing_images(src)
    if miss:
        raise FileNotFoundError("選択画面の絵が %s に無い: %s（デザイン担当の design/ui/ の絵が要る。仮の絵は作らない）"
                                % (src, ", ".join(miss)))
    out = Path(out or paths.BUILD)
    sk = out / "skins" / SKIN
    (out / "ui").mkdir(parents=True, exist_ok=True)
    sk.mkdir(parents=True, exist_ok=True)
    (out / "ui" / "ui_car.json").write_text(json.dumps(card(), ensure_ascii=False, indent=2), encoding="utf8")
    for name, dst in IMAGES.items():
        shutil.copyfile(src / name, out / dst)
    (sk / "paint.dds").write_bytes(paint_dds if paint_dds is not None else textures.dds_bytes(64, (235, 120, 20, 255)))
    (sk / "ui_skin.json").write_text(json.dumps({"skinname": "Default", "drivername": "", "country": "Japan", "team": "",
                                                 "number": "", "priority": 0}, indent=2), encoding="utf8")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(paths.BUILD))
    build(ap.parse_args().out)
