"""車の名前・ブランド・説明の文言（1 か所にまとめる）。

ui_car.json（tools/ui.py）・car.ini の SCREEN_NAME（tools/physics.py）・配る zip の readme.txt（tools/readme.py）がここを読む。
名前を変えるときは、このファイルだけを直す（フォルダ名 dash_emperor は paths.CAR_NAME で、ここでは変えない）。

- CAR_TITLE: 2026-11-30 ユーザー決定「Dash No01 Emperor」（配布するときの名前）。
- AUTHOR・許諾（CC BY-NC 4.0）: 2026-11-30 ユーザー決定。
- BRAND・説明の「ミニ四駆」の言葉は、ユーザーが商標の扱いを別に確かめているので、決まるまで今のまま変えない。
"""

CAR_TITLE = "Dash No01 Emperor"
SHORT_NAME = "Emperor"
BRAND = "Original"
VERSION = "0.1"
AUTHOR = "poropi"            # 2026-11-30 ユーザー決定。ui_car.json の author と readme.txt の作者の行

# 配布・改変の条件（2026-11-30 ユーザー決定: 改変・再配布は可、営利は不可）。readme.txt に日本語と英語で書く
LICENSE_NAME_JA = "クリエイティブ・コモンズ 表示 - 非営利 4.0 国際 パブリック・ライセンス（CC BY-NC 4.0）"
LICENSE_NAME_EN = "Creative Commons Attribution-NonCommercial 4.0 International Public License (CC BY-NC 4.0)"
LICENSE_URL = "https://creativecommons.org/licenses/by-nc/4.0/"

# 説明の書き出し（%(drive)s は 4WD など）。ミニ四駆の言葉はここだけにある
CONCEPT_JA = "ミニ四駆のバギーが実車だったら、という想定で作った 1 人乗りのフルサイズ %(drive)s バギー。"
CONCEPT_EN = "A full-size single-seat %(drive)s buggy, imagined as if a mini 4WD buggy were a real car. "

# 説明の最後の一文（配布の前提。許諾の中身は readme.txt に書く）
TERMS_JA = "クレジットと許諾は同梱の readme.txt を参照。"
TERMS_EN = "See the included readme.txt for credits and terms."
