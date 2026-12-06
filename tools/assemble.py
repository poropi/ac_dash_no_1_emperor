#!/usr/bin/env python3
"""build/dash_emperor/ を作り直し、build/dash_emperor.zip を作る。

使い方: python3 tools/assemble.py [--model exterior|box]
既定の exterior（M2）: 主 kn5 は外装 design/exterior/dash_emperor_exterior.blend を tools/prepare_blend.py で書き出し用に整えてから、
LOD B/C/D（dash_emperor_lod_{b,c,d}.kn5）は tools/lods.py、collider.kn5 は blender/collider_from_exterior.py で、同じ整えた .blend から作る。
塗装は外装にパックされた paint_livery.png を paint.dds（2048x2048、ミップ付き）にし、主 kn5 とスキン skins/0_default/ の両方に入れる
（スキンの paint.dds は kn5 の同名の絵を AC が差し替えるので、ここが 1 色だと帯・数字が消える）。外装のファイルは書き換えない。
box（M1 の箱。回帰の確認用）: 主 kn5 は blender/m1_box.blend、collider.kn5 は blender/m1_collider.py から作った .blend から（LOD は 1 段）。
Blender が要る。data/ は physics.build、ばねの ksanim と extension/ext_config.ini は csp.build、音は sfx.build（自作の bank。tools/fmod_build.py が audio/build/ に作ったもの）、UI とスキンは ui.build。
運転手は自作（tools/driver.py、design/driver/dash_emperor_driver.blend）: 体の kn5 は out の隣の driver/dash_emperor_driver.kn5、
車のフォルダには driver3d.ini・driver_base_pos.knh・animations/steer.ksanim（無いと CSP が落ちる）。座らせ方は tools/cockpit_points.py の
取付点（骨盤の関節 DRIVER_HIP・肩・目・ハンドル・ペダル）で決める（box でも同じ。M1 の箱には運転席が無いので見た目は合わない）。
zip は AC の content/ の形（content/cars/<車名>/… と content/driver/dash_emperor_driver.kn5）と、直下の readme.txt（tools/readme.py。車のフォルダにも同じ物）。
出典: ~/Documents/develop/ac_kanachu_bus/tools/assemble.py
"""
import argparse
import shutil
import subprocess
import tempfile
import zipfile
from pathlib import Path

from PIL import Image, ImageDraw, ImageFilter

import csp
import driver
import paths
import physics
import readme
import sfx
import textures
import ui

ROOT = paths.WORK
EXTERIOR_BLEND = ROOT / "design" / "exterior" / "dash_emperor_exterior.blend"
PAINT_SIZE = (2048, 2048)       # 塗装の UV は正方形（外装の report.md: 3,072 × 3,072 px の配置図）


def export_kn5(blend, out, tex_dir):
    r = subprocess.run([paths.BLENDER, "-b", str(blend), "--python", str(ROOT / "tools/blend_to_kn5.py"), "--",
                        "--materials", str(ROOT / "tools/materials.json"),
                        "--tex-dir", str(tex_dir), "--out", str(out)], capture_output=True, text=True)
    if r.returncode != 0 or not Path(out).exists():
        raise RuntimeError("kn5 書き出しに失敗: %s\n%s%s" % (blend, r.stdout[-800:], r.stderr[-800:]))


def make_blend(script, out, src=None):
    """blender/<script> で .blend を作る。src を渡すとその .blend を開いてから走らせる。"""
    r = subprocess.run([paths.BLENDER, "-b"] + ([str(src)] if src else []) +
                       ["--python", str(ROOT / "blender" / script), "--", "--out", str(out)],
                       capture_output=True, text=True)
    if r.returncode != 0 or not Path(out).exists():
        raise RuntimeError(".blend の作成に失敗: %s\n%s%s" % (script, r.stdout[-800:], r.stderr[-800:]))


def blender_tool(blend, script, *args):
    """tools/<script> を blend の中で走らせ、標準出力を返す。"""
    r = subprocess.run([paths.BLENDER, "-b", str(blend), "--python", str(ROOT / "tools" / script), "--"] + [str(a) for a in args],
                       capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError("%s に失敗: %s\n%s%s" % (script, blend, r.stdout[-1500:], r.stderr[-800:]))
    return r.stdout


def export_exterior(out, tex, work):
    """外装を整え（prepare_blend）、塗装を paint.dds にし、主 kn5・LOD B/C/D・collider.kn5 を out に書く。"""
    work = Path(work)
    prepared = work / "exterior_prepared.blend"
    blender_tool(EXTERIOR_BLEND, "prepare_blend.py", "--out", prepared, "--tex-dir", tex)
    if not prepared.exists():
        raise RuntimeError("外装の準備で .blend ができなかった: %s" % prepared)
    textures.write_paint(Path(tex) / "paint_livery.png", Path(tex) / "paint.dds", PAINT_SIZE)
    export_kn5(prepared, out / (paths.CAR_NAME + ".kn5"), tex)
    for line in blender_tool(prepared, "lods.py", "--materials", ROOT / "tools/materials.json", "--out", out).splitlines():
        if line.startswith(("LOD ", "WROTE")):
            print(line)
    col = work / "exterior_collider.blend"
    make_blend("collider_from_exterior.py", col, prepared)
    export_kn5(col, out / "collider.kn5", tex)


def blurred_ellipse(size, fx, fy, sigma, peak=191):
    """上から見た外形の楕円（画像の上が前）。fx, fy は画像に占める幅・高さの割合。灰色 + A=255。"""
    m = Image.new("L", (size, size), 0)
    w, h = size * fx / 2, size * fy / 2
    ImageDraw.Draw(m).ellipse([size / 2 - w, size / 2 - h, size / 2 + w, size / 2 + h], fill=peak)
    m = m.filter(ImageFilter.GaussianBlur(sigma))
    return Image.merge("RGBA", (m, m, m, Image.new("L", (size, size), 255)))


def write_shadows(out):
    blurred_ellipse(128, 0.62, 0.86, 5).save(out / "body_shadow.png")
    for i in range(4):
        blurred_ellipse(64, 0.6, 0.8, 4).save(out / ("tyre_%d_shadow.png" % i))


def assemble(out=None, zip_path=None, model="exterior"):
    """out を消して作り直す（運転手の kn5 は out.parent/driver/ に置く）。model は exterior（既定、M2 の外装）か box（M1 の箱）。
    zip_path があれば zip も作る（None なら作らない）。"""
    if model not in ("exterior", "box"):
        raise ValueError("model は exterior か box: %r" % model)
    out = Path(out or paths.BUILD)
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)
    paint_dds = None                     # スキンの paint.dds（None は M1 の箱の橙の 1 色）
    with tempfile.TemporaryDirectory() as t:
        tex = Path(t) / "tex"
        textures.make_default_textures(tex)
        main_kn5 = out / (paths.CAR_NAME + ".kn5")
        if model == "exterior":
            export_exterior(out, tex, t)
            paint_dds = (tex / "paint.dds").read_bytes()   # 主 kn5 に入れたのと同じ塗装
        else:
            export_kn5(ROOT / "blender/m1_box.blend", main_kn5, tex)
            col = Path(t) / "m1_collider.blend"
            make_blend("m1_collider.py", col)
            export_kn5(col, out / "collider.kn5", tex)
    physics.build(out / "data", lods=physics.EXTERIOR_LODS if model == "exterior" else None)
    csp.build(out, main_kn5, seats=(model == "exterior"))   # 外装のばねは受けの間、M1 の箱は取付アイ間
    sfx.build(out)
    drv = driver.build(out, out.parent / "driver")
    print("DRIVER hip %s helmet-eye %.3f m grip %g deg palm-circle %s vertices %d" % (
        [round(x, 4) for x in drv["hip"]], drv["helmet_to_eye_m"], drv["grip_deg"],
        {k.split()[-1]: {a: round(v, 4) for a, v in d.items()} for k, d in drv.items() if k.startswith("palm_to_grip_circle_m")},
        drv["vertices_total"]))
    ui.build(out, paint_dds)
    write_shadows(out)
    readme.build(out)                    # 説明書き（車のフォルダの直下。zip の直下にも同じ物を入れる）
    if zip_path:
        Path(zip_path).parent.mkdir(parents=True, exist_ok=True)
        with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as z:
            for f in sorted(out.rglob("*")):
                if f.is_file():
                    z.write(f, Path("content/cars") / out.name / f.relative_to(out))
            z.write(out.parent / "driver" / (driver.DRIVER_NAME + ".kn5"), "content/driver/%s.kn5" % driver.DRIVER_NAME)
            z.write(out / readme.NAME, readme.NAME)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", choices=["exterior", "box"], default="exterior")
    o = assemble(paths.BUILD, paths.BUILD.parent / (paths.CAR_NAME + ".zip"), ap.parse_args().model)
    print("WROTE", o)
