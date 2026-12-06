"""配る zip に入れる説明書き readme.txt（日本語と英語）を作る。

置き場: 車のフォルダの直下（content/cars/dash_emperor/readme.txt。入れた後も残る）と、zip の直下（開いてすぐ見える）。
assemble.py が両方に書き、validate.py が両方にあることを確かめる。名前・版・作者・許諾は tools/naming.py。

- 作者 poropi、許諾 CC BY-NC 4.0（2026-11-30 ユーザー決定）。エンジン音の素材の Pixabay Content License は別にかかると書き分ける。
- CSP の版は、試走で確かめた版だけを書く（export/ac/*/csplog の 1 行目 `CSP v0.3.0-preview619`）。CSP なしは試していない。
  ダートのタイヤの TYPE_HINT=GRAVEL は CSP 0.2.4 から（tools/tyres.py の注記、CSP の wiki「Cars – Tyre Types」）。
- タイヤの名前・空気圧・TYPE_HINT は、組み上げた data/tyres.ini・data/setup.ini から読む（物理の値が変わっても追従する）。
- エンジン音の素材は design/sound/samples.md の表。
- 文字盤の書体: Barlow Condensed SemiBold・Barlow Semi Condensed Medium（SIL OFL 1.1。2026-11-30 依頼 04f で macOS の書体から描き直した）。
- 物理の数値は「想定の値」とだけ書く。
"""
from pathlib import Path

import naming
import paths

NAME = "readme.txt"
CSP_TESTED = "0.3.0-preview619"
CSP_GRAVEL = "0.2.4"             # TYPE_HINT=GRAVEL を CSP が読む最初の版（0.2.4-preview1）
# AC 本体と同じでないと鳴らない、音のミキサーの GUID（sfx/GUIDs.txt の行の頭）
MIXER_PREFIXES = ("bus:/", "vca:/", "bank:/common")
SOUND = {"id": 163936, "title": "Mt9", "user": "u_mhcrj9o8m3",
         "url": "https://pixabay.com/sound-effects/city-mt9-163936/",
         "license": "Pixabay Content License", "license_url": "https://pixabay.com/service/license-summary/"}
# 文字盤の書体（2026-11-30 依頼 04f で描き直し、design a6f7334。design/cockpit/report.md・scripts/fonts/OFL.txt。
# 版と著作権は TTF の name 表で確かめた: Version 1.408、Copyright 2017 The Barlow Project Authors）
FONTS = ("Barlow Condensed SemiBold", "Barlow Semi Condensed Medium")
FONT_VERSION = "1.408"
FONT_COPYRIGHT = "Copyright 2017 The Barlow Project Authors (https://github.com/jpt/barlow)"
FONT_LICENSE = "SIL Open Font License 1.1"
FONT_LICENSE_URL = "https://openfontlicense.org/"
FONT_JA = ("計器の文字盤の数字と文字: 書体 %s・%s（v%s、%s）で描いた画像（主 kn5 の interior_dial_print）。"
           "書体の許諾は %s（%s）。書体のファイルは入っていない。"
           % (FONTS[0], FONTS[1], FONT_VERSION, FONT_COPYRIGHT, FONT_LICENSE, FONT_LICENSE_URL))
FONT_EN = ("Gauge numerals and lettering: an image drawn with the fonts %s and %s (v%s, %s), in the main kn5 as "
           "interior_dial_print. The fonts are under the %s (%s). No font files are included."
           % (FONTS[0], FONTS[1], FONT_VERSION, FONT_COPYRIGHT, FONT_LICENSE, FONT_LICENSE_URL))
# ダートの路面での走りは確かめていない（2026-11-30 ユーザー決定: ゲーム PC に未舗装路のコースが無かった）
DIRT_NOTE_JA = ("ダート（未舗装路）の路面での走りは、作者の環境にダートのコースが無かったため、まだ確かめていない。"
                "舗装路（峠・直線・平地）では確かめた。感想や不具合があれば作者（poropi）へ。")
DIRT_NOTE_EN = ("Driving on dirt (unpaved) surfaces is untested, because the author's setup has no dirt track. "
                "It was tested on paved roads (mountain pass, straight, flat). Feedback and bug reports are welcome; "
                "please send them to the author (poropi).")
# 文言の中で、配布できない前提を書いていないかを validate が見る語
FORBIDDEN = ("再配布不可", "個人利用のみ", "not for redistribution", "Personal use only")


def mixer_lines(guids_text):
    """GUIDs.txt のうち、AC 本体のミキサーの行の数。"""
    return sum(1 for ln in guids_text.splitlines() if ln.split()[1:2] and ln.split()[1].startswith(MIXER_PREFIXES))


def tyre_facts(data_dir):
    """組み上げた data/ から、readme に書くタイヤの事実: {name, short, hint, p_static, p_min, p_max}。"""
    import physics
    t = physics.read_ini(Path(data_dir) / "tyres.ini")["FRONT"]
    p = physics.read_ini(Path(data_dir) / "setup.ini")["PRESSURE_LF"]
    return {"tyre": t["NAME"], "tyre_short": t["SHORT_NAME"], "hint": t.get("TYPE_HINT", ""),
            "p_static": t["PRESSURE_STATIC"], "p_min": p["MIN"], "p_max": p["MAX"]}


def text(n_mixer, tyre):
    """tyre は tyre_facts の dict。"""
    car, drv = paths.CAR_NAME, "dash_emperor_driver"
    s = dict(SOUND, title_car=naming.CAR_TITLE, ver=naming.VERSION, author=naming.AUTHOR, car=car, drv=drv,
             csp=CSP_TESTED, csp_gravel=CSP_GRAVEL, n=n_mixer, lic_ja=naming.LICENSE_NAME_JA, lic_en=naming.LICENSE_NAME_EN,
             lic_url=naming.LICENSE_URL, font_ja=FONT_JA, font_en=FONT_EN, dirt_ja=DIRT_NOTE_JA, dirt_en=DIRT_NOTE_EN, **tyre)
    ja = """%(title_car)s（Assetto Corsa 用の車 MOD）
版: %(ver)s
作者: %(author)s
配布・改変の条件: %(lic_ja)s
  %(lic_url)s
  改変・再配布してよい。営利目的では使えない。配るときは、作者（%(author)s）の表示とこの許諾を残すこと。
  エンジン音の素材には、これとは別に %(license)s の条件がかかる（下の「クレジットと許諾」。音だけを単体で配ってはいけない）。

■ 中身
- content/cars/%(car)s/ … 車
- content/driver/%(drv)s.kn5 … この車の運転手の体

■ 入れ方
1. zip を開き、中の content フォルダを Assetto Corsa のフォルダ（例: steamapps/common/assettocorsa）に重ねて置く。
   Content Manager を使っているなら、zip を Content Manager の窓にドラッグしてもよい。
2. 車の一覧で「%(title_car)s」を選ぶ。

■ 必要な物
- Assetto Corsa（PC 版）。
- Custom Shaders Patch（CSP）を推奨。動作を確かめた版は %(csp)s。ほかの版は確かめていない。
- タイヤはダート用（CSP のタイヤの種類 TYPE_HINT=%(hint)s）。この種類を CSP が読むのは %(csp_gravel)s 以降。
  ダートのコースで走るときは、CSP の SurfacesFX を有効にしておくことを推奨する。
- CSP なしでは試していない。作りの上では、読み込み・走り・エンジン音・計器の針・ハンドルは AC 本体の機能で動く。
  次は CSP に頼るので、CSP なしでは動かないか、見え方が変わる。
  - コイルばねの伸び縮み（CSP なしでは長さが変わらない。アーム・ダンパー・ドライブシャフトは AC 本体の機能で動く）
  - 灯火の光り方と路面の照らし（AC 本体の lights.ini にも書いたが、CSP なしで光るかは確かめていない）
  - 材質の見え方（塗装・キャノピー・発光する部分）
  - ダートのタイヤの種類（AC 本体は TYPE_HINT を読まないとみている。確かめていない）

■ 遊び方
- ダート（未舗装路）を走ることを前提にした車。
- %(dirt_ja)s
- タイヤは %(tyre)s（%(tyre_short)s）の 1 種。空気圧はセットアップで %(p_min)s〜%(p_max)s psi（既定は冷えた状態で %(p_static)s psi）。
- ギア比はセットアップで段ごとに選べる（既定の比の上下に 4%% 刻みで 3 つずつ）。

■ クレジットと許諾
- エンジン音: Pixabay の素材「%(title)s」（ID %(id)d、作者 %(user)s、%(url)s）。
  許諾は %(license)s（%(license_url)s）。移調・混ぜ合わせ・EQ・音量で加工し、この車の音の bank（sfx/%(car)s.bank）に組み込んだ。
  加工していない素材を切り出して単体で配ることは、この許諾で禁じられている。
- %(font_ja)s
- 3D モデル・テクスチャ・塗装・運転手の体・アニメーション・選択画面の絵は、この MOD のために作った物。
- 物理の数値（重さ・エンジン・ばね・タイヤ）は想定の値で、実車の資料と比べていない。
- 非公式の MOD で、Kunos Simulazioni とは関係が無い。

■ AC の決まりで、本体と同じ値を使っている物
- sfx/GUIDs.txt のうち %(n)d 行（bus:/・vca:/・bank:/common）: AC 本体の音のミキサーの番号。本体と同じでないと音が鳴らないので、
  AC の音の SDK（Kunos が MOD 作りのために配っているひな形）のまま。この車の音のイベントの番号は、この車のために作った。
- シェーダーの名前（ksPerPixel など）、ini の節・鍵の名前、ファイルの組と名前: AC が読むための決まり。
- ini のうち、どの車でも同じになる既定の値（ピットの秒数、カメラの画角など）。
""" % s
    en = """%(title_car)s (a car mod for Assetto Corsa)
Version: %(ver)s
Author: %(author)s
Terms for redistribution and modification: %(lic_en)s
  %(lic_url)s
  You may modify and redistribute it, but not for commercial purposes. Keep the author credit (%(author)s) and this licence
  when you share it. The engine sound material is additionally under the %(license)s (see "Credits and licences";
  do not distribute the sound on its own).

* Contents
- content/cars/%(car)s/ ... the car
- content/driver/%(drv)s.kn5 ... the driver's body for this car

* Installation
1. Open the zip and copy its content folder onto your Assetto Corsa folder (for example steamapps/common/assettocorsa).
   With Content Manager you can also drag the zip onto the Content Manager window.
2. Pick "%(title_car)s" in the car list.

* Requirements
- Assetto Corsa (PC).
- Custom Shaders Patch (CSP) is recommended. Tested with %(csp)s only; other versions are untested.
- The tyres are for dirt (CSP tyre type TYPE_HINT=%(hint)s), which CSP reads from %(csp_gravel)s onwards.
  On dirt tracks, enabling CSP's SurfacesFX is recommended.
- Not tested without CSP. By design, loading, driving, the engine sound, the gauge needles and the steering wheel use
  plain AC features. These rely on CSP and will not work or will look different without it:
  - the coil springs compressing and extending (fixed length without CSP; the arms, dampers and drive shafts move with plain AC)
  - how the lamps glow and light the road (also written to AC's own lights.ini, but untested without CSP)
  - how the materials look (paint, canopy, emissive parts)
  - the dirt tyre type (plain AC is assumed to ignore TYPE_HINT; untested)

* Driving
- The car is set up for dirt (unpaved) roads.
- %(dirt_en)s
- One tyre compound: %(tyre)s (%(tyre_short)s). Pressure can be set from %(p_min)s to %(p_max)s psi in the setup
  (default %(p_static)s psi cold).
- Each gear ratio can be chosen in the setup (three steps of 4%% above and below the default).

* Credits and licences
- Engine sound: "%(title)s" from Pixabay (ID %(id)d, by %(user)s, %(url)s),
  under the %(license)s (%(license_url)s). Pitch-shifted, mixed, equalised and level-shaped, and built into this car's
  sound bank (sfx/%(car)s.bank). The licence forbids redistributing the material on its own in unmodified form.
- %(font_en)s
- The 3D models, textures, paint, driver body, animations and selection-screen images were made for this mod.
- The physics figures (mass, engine, springs, tyres) are assumptions, not compared with any real vehicle.
- This is an unofficial mod, not affiliated with Kunos Simulazioni.

* Values shared with AC by convention
- %(n)d lines of sfx/GUIDs.txt (bus:/, vca:/, bank:/common): AC's own sound mixer IDs. Sounds only play when they match AC,
  so they are kept as in the AC audio SDK (the template Kunos provides for modders). The IDs of this car's sound events
  were made for this car.
- Shader names (ksPerPixel and so on), ini section and key names, and the set and names of files: what AC needs to read the car.
- ini defaults that are the same for every car (pit stop times, camera field of view and so on).
""" % s
    return ja + "\n" + "=" * 72 + "\n\n" + en


def build(car_dir):
    """car_dir/readme.txt を書き、本文を返す（UTF-8 の BOM 付き・CRLF。Windows のメモ帳でも文字化けしないように）。
    car_dir の sfx/GUIDs.txt と data/（tyres.ini・setup.ini）を読むので、音と物理を組んだ後に呼ぶ。"""
    car_dir = Path(car_dir)
    body = text(mixer_lines((car_dir / "sfx" / "GUIDs.txt").read_text(encoding="utf8")), tyre_facts(car_dir / "data"))
    (car_dir / NAME).write_bytes(body.replace("\n", "\r\n").encode("utf-8-sig"))
    return body
