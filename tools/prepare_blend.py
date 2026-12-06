"""外装 .blend から、kn5 書き出し用の一時 .blend を作る（Blender の中で実行）。

blender -b design/exterior/dash_emperor_exterior.blend --python tools/prepare_blend.py -- --out X.blend --tex-dir DIR [--cockpit C.blend]
- 撮影用の物（カメラ・ライト・`photography_only` の付いた物）と、ROOT の外にある物を消す。外装はカメラ・ライトも ROOT の下に置いている。
- モディファイアは適用する。複数マテリアルのメッシュは、マテリアルごとに別オブジェクトへ分ける（kn5 のメッシュは 1 マテリアル）。
- 5 角以上の面を三角形にする（blend_to_kn5 の接線の計算は三角面・四角面だけ）。
- 全オブジェクトに kn5_name＝オブジェクト名（ROOT は車名）、メッシュには kn5_material＝マテリアル名を入れる。
  半透明のマテリアル（materials.json で blend=1: canopy_blue・glass_light など）のメッシュには kn5_transparent=1 を入れる
  （動いている MOD nix_suzuki_swift_sport_ht81s の主 kn5 では、blend=1 のガラスのメッシュがすべて transparent=1・cast=1 だった）。
- マテリアル paint のパック画像を、元の PNG のまま DIR/paint_livery.png に書く（tools/assemble.py が paint.dds にする）。
  ほかのパック画像（World の courtyard.exr など）は書かない。
- 運転席（M3）: design/cockpit/dash_emperor_cockpit.blend の全オブジェクト（COCKPIT_HR 以下）を読み込み、COCKPIT_HR を ROOT の子にする
  （バス MOD と同じ。運転席の作者の座標は外装と同じなので変換は無い）。外装の仮の床 INTERIOR_PLACEHOLDER は残す（運転席の作者の
  report.md: 縞板の下面は仮の床の 3 mm 上で、外装の床を付けたまま重ねる作り。LOD C・D では運転席を捨てるので、そこでの床にもなる）。
  UV の無い運転席のメッシュ（計器の縁・ガラスなど 28 個。どれも単色の材質）には既定の UV を作る（blend_to_kn5 が UV を要る）。
- interior_* マテリアルには kn5_tex（txDiffuse の DDS 名）・kn5_alpha・kn5_emissive を入れ、DDS を DIR に書く（バス MOD の流儀を、
  この運転席の作りに合わせて変えた）。運転席のパック画像 5 枚のうち 4 枚は凹凸（Bump）と色の濃淡（Color Ramp）用の灰色の絵なので:
  - 画像が Base Color に直接つながる材質（interior_gauge_face の文字盤）: その画像を DDS（<画像名>.dds）にする。
  - 画像 → Color Ramp → Base Color の材質（革・布・ベルト・ヘアライン）: 画像の明るさを Color Ramp に通した色の絵を DDS（<材質名>.dds）にする。
  - それ以外（画像が Bump だけの材質を含む）: 基本色の単色 DDS（<材質名>.dds）。凹凸（Bump）は書き出さない。
  半透明の材質（計器のガラス interior_gauge_crystal、.blend の Alpha 0.045 は Cycles/EEVEE 用）は不透明度 COCKPIT_GLASS_ALPHA の
  単色にし、メッシュに kn5_transparent=1 を入れる。
外装・運転席のファイル（design/exterior/・design/cockpit/）は書き換えない（--out に別名で保存）。
出典: ~/Documents/develop/ac_kanachu_bus/tools/prepare_blend.py（glass_tint の振り分けを外し、interior_* のテクスチャの作り方を変えた）
"""
import json
import os
import sys

import bmesh
import bpy
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import textures  # noqa: E402

CAR_NAME = "dash_emperor"
COCKPIT_BLEND = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "design", "cockpit",
                             "dash_emperor_cockpit.blend")
# 依頼 02 の受け渡しの決まりで、運転席の .blend に必ずある空
COCKPIT_NODES = ("COCKPIT_HR", "STEER_HR", "ARROW_RPM", "ARROW_OIL", "ARROW_TEMP", "ARROW_FUEL", "DRIVER_EYE", "SEAT_H_POINT")
COCKPIT_GLASS_ALPHA = 0.12   # 計器のガラスの不透明度（.blend の 0.045 ではゲームで見えない。濃いと文字盤が青く曇る）
PAINT_MATERIAL = "paint"
PAINT_PNG = "paint_livery.png"      # --tex-dir に書く塗装の元画像の名前
MATERIALS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "materials.json")
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
opt = lambda f, d=None: argv[argv.index(f) + 1] if f in argv else d


def under(ob, root):
    p = ob
    while p is not None:
        if p is root:
            return True
        p = p.parent
    return False


def remove_extras(root):
    """ROOT の外の物と、撮影用の物（カメラ・ライト・photography_only）を消す。消した名前のリストを返す。
    撮影用の物に子があれば、子は残さない（撮影用の物の子は撮影用）。"""
    gone = []
    for ob in list(bpy.data.objects):
        if ob is root:
            continue
        if not under(ob, root) or ob.type in ("CAMERA", "LIGHT") or ob.get("photography_only"):
            for c in list(ob.children_recursive):
                gone.append(c.name)
                bpy.data.objects.remove(c)
            gone.append(ob.name)
            bpy.data.objects.remove(ob)
    return gone


def apply_modifiers():
    dg = bpy.context.evaluated_depsgraph_get()
    for ob in list(bpy.data.objects):
        if ob.type == "MESH" and ob.modifiers:
            new = bpy.data.meshes.new_from_object(ob.evaluated_get(dg))
            old = ob.data
            ob.modifiers.clear()
            ob.data = new
            if old.users == 0:
                bpy.data.meshes.remove(old)


def split_by_material(ob):
    """複数マテリアルのメッシュをマテリアルごとの別オブジェクト（同じ親・同じ配置）に分ける。名前は <元の名前>.<マテリアル名>。"""
    used = sorted({p.material_index for p in ob.data.polygons})
    if len(used) <= 1:
        return
    base = ob.name
    if ob.data.users > 1:
        ob.data = ob.data.copy()
    before = set(bpy.data.objects)
    ob.hide_set(False)
    for o in bpy.context.view_layer.objects:
        o.select_set(False)
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.mesh.separate(type="MATERIAL")
    bpy.ops.object.mode_set(mode="OBJECT")
    for o in [ob] + sorted(set(bpy.data.objects) - before, key=lambda x: x.name):
        if not len(o.data.polygons):
            raise SystemExit("分けた結果が空: " + o.name)
        mat = o.material_slots[o.data.polygons[0].material_index].material
        o["kn5_material"] = mat.name
        o.name = "%s.%s" % (base, mat.name)


def triangulate_ngons(ob):
    """5 角以上の面を三角形にする（接線の計算が三角面・四角面だけなので）。三角形にした面の数を返す。"""
    me = ob.data
    if me.users > 1:
        ob.data = me = me.copy()
    ngons = [p.index for p in me.polygons if len(p.vertices) > 4]
    if not ngons:
        return 0
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.faces.ensure_lookup_table()
    bmesh.ops.triangulate(bm, faces=[bm.faces[i] for i in ngons])
    bm.to_mesh(me)
    bm.free()
    return len(ngons)


def mesh_material(ob):
    """メッシュが使っている（唯一の）マテリアル。複数なら分け忘れ。"""
    used = {p.material_index for p in ob.data.polygons}
    if len(used) > 1:
        raise SystemExit("複数マテリアルのメッシュ: " + ob.name)
    if used:
        i = used.pop()
        if i < len(ob.material_slots) and ob.material_slots[i].material:
            return ob.material_slots[i].material
    return ob.active_material


def export_paint(tex_dir):
    """マテリアル paint のパック画像を、パックされた元のバイト列のまま tex_dir/paint_livery.png に書く。書いたパスを返す。"""
    m = bpy.data.materials.get(PAINT_MATERIAL)
    if m is None or not m.node_tree:
        raise SystemExit("マテリアル %s が無い" % PAINT_MATERIAL)
    ims = [n.image for n in m.node_tree.nodes if n.type == "TEX_IMAGE" and n.image and n.image.packed_file]
    if len(ims) != 1:
        raise SystemExit("%s のパック画像が 1 枚でない: %s" % (PAINT_MATERIAL, [i.name for i in ims]))
    im = ims[0]
    if im.file_format != "PNG":
        raise SystemExit("%s の画像 %s が PNG でない（%s）" % (PAINT_MATERIAL, im.name, im.file_format))
    os.makedirs(tex_dir, exist_ok=True)
    path = os.path.join(tex_dir, PAINT_PNG)
    with open(path, "wb") as fh:
        fh.write(im.packed_file.data)
    return path


def append_cockpit(root, path):
    """運転席の .blend の全オブジェクトを読み込み、COCKPIT_HR を ROOT の子にする。読み込んだオブジェクトのリストを返す。"""
    with bpy.data.libraries.load(path, link=False) as (src, dst):
        dst.objects = list(src.objects)
        wanted = list(src.objects)
    objs = list(dst.objects)
    renamed = [(w, o.name) for w, o in zip(wanted, objs) if w != o.name]
    if renamed:
        raise SystemExit("運転席の名前が外装とぶつかった: %s" % renamed)
    for o in objs:
        o["kn5_interior"] = 1   # マテリアルで分けた部品にも引き継がれる
        bpy.context.scene.collection.objects.link(o)
    top = bpy.data.objects.get("COCKPIT_HR")
    if top is None or top.parent is not None:
        raise SystemExit("運転席に親の無い COCKPIT_HR が無い")
    if not top.matrix_world.is_identity:   # 依頼 02: 原点は原点のまま回転 0
        raise SystemExit("COCKPIT_HR が原点・回転 0 でない")
    top.parent = root
    top.matrix_parent_inverse.identity()
    for n in COCKPIT_NODES:
        o = bpy.data.objects.get(n)
        if o is None or not under(o, top):
            raise SystemExit("運転席に %s が無い（または COCKPIT_HR の下でない）" % n)
    return objs


def ensure_uv(ob):
    """UV の無いメッシュに既定の UV（面ごとに 0〜1）を作る。作ったら True。"""
    me = ob.data
    if me.uv_layers:
        return False
    if me.users > 1:
        ob.data = me = me.copy()
    me.uv_layers.new(name="UVMap", do_init=True)
    return True


def srgb_byte(c):
    """リニアの 0〜1 を sRGB の 0〜255 に（numpy の配列も可）。"""
    c = np.clip(np.asarray(c, "f8"), 0.0, 1.0)
    v = np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1 / 2.4) - 0.055)
    return (v * 255 + 0.5).astype(np.uint8)


def image_rgba(im):
    """パック画像の画素 (h, w, 4) float（上の行から）。"""
    w, h = im.size
    px = np.empty(w * h * 4, "f4")
    im.pixels.foreach_get(px)
    return px.reshape(h, w, 4)[::-1]   # Blender は下の行から並ぶ。DDS は上の行から


def image_linear_luma(im):
    """画像の明るさ（シーンリニア、Rec.709 の重み）。Color 出力を Color Ramp の Factor へつないだときに Blender が使う値。"""
    a = image_rgba(im)[..., :3].astype("f8")
    if im.colorspace_settings.name == "sRGB":
        a = np.where(a <= 0.04045, a / 12.92, np.power((a + 0.055) / 1.055, 2.4))
    return a @ np.array([0.2126, 0.7152, 0.0722])


def source_of(sock):
    """入力ソケットにつながる（Reroute を飛ばした）ノード。つながっていなければ None。"""
    while sock.is_linked:
        n = sock.links[0].from_node
        if n.type != "REROUTE":
            return n
        sock = n.inputs[0]
    return None


def tag_interior_materials(tex_dir):
    """使われている interior_* マテリアルに kn5_tex・kn5_alpha・kn5_emissive を入れ、その DDS を tex_dir に書く。
    {材質名: 作り方（"image" / "ramp" / "flat"）} を返す。"""
    os.makedirs(tex_dir, exist_ok=True)
    used = {s.material.name for ob in bpy.data.objects if ob.type == "MESH" for s in ob.material_slots if s.material}
    out = {}
    for name in sorted(n for n in used if n.startswith("interior_")):
        m = bpy.data.materials[name]
        nodes = m.node_tree.nodes if m.node_tree else []
        bsdf = next((n for n in nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is None:
            raise SystemExit("%s に Principled BSDF が無い" % name)
        alpha = float(bsdf.inputs["Alpha"].default_value)
        alpha = COCKPIT_GLASS_ALPHA if alpha < 0.999 else 1.0
        src = source_of(bsdf.inputs["Base Color"])
        ramp_img = source_of(src.inputs["Fac"]) if src is not None and src.type == "VALTORGB" else None
        if src is not None and src.type == "TEX_IMAGE" and src.image is not None and src.image.packed_file:
            rgba = image_rgba(src.image)
            a = np.clip(rgba * 255.0 + 0.5, 0, 255).astype(np.uint8)
            fn, how = os.path.splitext(src.image.name)[0] + ".dds", "image"
        elif ramp_img is not None and ramp_img.type == "TEX_IMAGE" and ramp_img.image is not None and ramp_img.image.packed_file:
            luma = image_linear_luma(ramp_img.image)
            lut = np.array([src.color_ramp.evaluate(i / 255.0)[:3] for i in range(256)])   # 256 段で引く（リニア）
            rgb = srgb_byte(lut[np.clip(np.rint(luma * 255), 0, 255).astype(int)])
            a = np.dstack([rgb, np.full(rgb.shape[:2], 255, np.uint8)])
            fn, how = name + ".dds", "ramp"
        else:
            if src is not None and src.type not in ("TEX_IMAGE", "VALTORGB"):
                raise SystemExit("%s の Base Color が想定外のノード %s につながっている" % (name, src.type))
            rgb = srgb_byte(bsdf.inputs["Base Color"].default_value[:3])
            a = np.broadcast_to(np.array(list(rgb) + [int(alpha * 255 + 0.5)], np.uint8), (4, 4, 4))
            fn, how = name + ".dds", "flat"
        with open(os.path.join(tex_dir, fn), "wb") as fh:
            fh.write(textures.dds_from_rgba(a))
        m["kn5_tex"] = fn
        m["kn5_alpha"] = alpha
        m["kn5_emissive"] = 0.0
        out[name] = how
    return out


def main():
    out, tex_dir = opt("--out"), opt("--tex-dir")
    if not out or not tex_dir:
        raise SystemExit("--out and --tex-dir are required")
    root = bpy.data.objects.get("ROOT")
    if root is None:
        raise SystemExit("ROOT がありません")
    gone = remove_extras(root)
    cockpit = append_cockpit(root, opt("--cockpit", COCKPIT_BLEND))
    apply_modifiers()
    for ob in list(bpy.data.objects):
        if ob.type == "MESH":
            split_by_material(ob)
    tri = sum(triangulate_ngons(ob) for ob in bpy.data.objects if ob.type == "MESH")
    uv = sum(ensure_uv(ob) for ob in bpy.data.objects if ob.type == "MESH" and ob.get("kn5_interior"))
    with open(MATERIALS, encoding="utf8") as fh:
        blended = {k for k, v in json.load(fh).items() if v.get("blend", 0)}
    interior = tag_interior_materials(tex_dir)
    for ob in bpy.data.objects:
        ob["kn5_name"] = CAR_NAME if ob is root else ob.name
        if ob.type == "MESH":
            mat = mesh_material(ob)
            if not mat:
                raise SystemExit("マテリアルが無い: " + ob.name)
            ob["kn5_material"] = mat.name
            if mat.name in blended or float(mat.get("kn5_alpha", 1.0)) < 0.999:
                ob["kn5_transparent"] = 1
    paint = export_paint(tex_dir)
    bpy.ops.wm.save_as_mainfile(filepath=out)
    print("PREPARED", out, "removed:", gone, "cockpit objects:", len(cockpit), "ngons triangulated:", tri,
          "uv made:", uv, "interior materials:", interior, "paint:", paint)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception:
        import traceback; traceback.print_exc(); sys.exit(1)
