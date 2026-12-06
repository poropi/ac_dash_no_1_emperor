# blender -b <prepared.blend> --python tools/lods.py -- --materials tools/materials.json --out DIR
# 外装の LOD B/C/D（DIR/dash_emperor_lod_{b,c,d}.kn5）を書く。入力は tools/prepare_blend.py で整えた .blend。blend は保存しない。
# 書き出しは blend_to_kn5.build をそのまま使い、Decimate モディファイア（Collapse）で三角形数を目安に合わせる。
# 目安（計画 Task M2-1）: B 80,000・C 25,000・D 6,000 三角形（±10%）。
# - B は A と同じダミーの名前と階層（設計書 §5「LOD」）。メッシュは削るだけで、どれも捨てない。
# - C・D は足まわりの動く部品（アーム・ダンパー・ばね・駆動軸・タイロッド／トーリンク）を静止の位置のまま車体（ROOT）へ溶接し、
#   その空と DIR_ を消す。WHEEL_*・SUSP_* は残す（車輪の上下・操舵・回転は C・D でも動く）。
#   表面積の小さい部品（C 0.01 m² 未満・D 0.15 m² 未満。D ではばね・アーム・アップライトも消える。ねじ・ボルト・ピン・留め具など。島が車じゅうに散っていて外接箱では拾えない）と
#   タイヤのブロック（TreadBlocks_*）を捨てる。タイヤの胴・リム（TyreCarcass_*・SteelRim_*）と灯火（LIGHT_*）と塗装（paint）はどの LOD でも残す。
# 塗装（paint。合わせて 172 三角形で、帯と数字の UV を持つ）・灯火（LIGHT_*）は形を崩さないよう削らない。ガラス（canopy_blue・glass_light など材質名に glass を含むもの）はどの LOD でも捨てない（形は削る。14,800 三角形あり、削らないと D の目安に届かない）。
# テクスチャは入れない（LOD の kn5 は主 kn5 のテクスチャを名前で使う。動いている他の MOD（nix_suzuki_swift_sport_ht81s）の LOD も 0 枚）。
# 運転席（M3、prepare_blend が kn5_interior を付けたメッシュ）: B は外装とは別の目安 COCKPIT_B 三角形まで削って残す（ダミーの名前と階層は A と同じ）。
# C・D では運転席のメッシュを全部捨てる（Kunos の決まりでも COCKPIT_HR は A だけ。キャノピー越しに見えるのは B まで）。
# 針・ハンドルの軸の向け直し（kn5_axes.reorient）は主 kn5 と同じく B〜D にも掛ける。
# 出典: ~/Documents/develop/ac_swift_zc32s/tools/lods.py（溶接・表面積で捨てる・全段で空を残すのはこの車用に変えた）
import bpy, sys, os, traceback
import numpy as np
from mathutils import Vector
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kn5io
import kn5_axes
import blend_to_kn5 as b2k
import spec

CAR = "dash_emperor"
TARGETS = {"b": 80000, "c": 25000, "d": 6000}     # 外装の目安
COCKPIT_B = 8000                                   # LOD B の運転席の目安（A は 66,164）
TOL = 0.10
# これ未満の表面積 [m²] のメッシュを捨てる（D はばね・アーム・アップライトも捨てる）。値は倍率 1（2.80 m の車）の面積で、
# 車全体の倍率 spec.scale()（1.30）の 2 乗を掛ける（部品の面積は倍率の 2 乗で大きくなるので、同じ部品が捨てられる）
DROP_AREA = {k: v * spec.scale() ** 2 for k, v in {"b": 0.0, "c": 0.01, "d": 0.15}.items()}
MIN_TRIS = 12          # 残すメッシュ 1 つあたりの下限（これ未満まで削ると形が崩れる）
MOD = "LOD_DECIMATE"
WELD = "LOD_WELD"      # 縁で割れた頂点を先にくっつける（くっつけないと Decimate が途中で止まる）
RIG = ("ARM_UP_", "ARM_LO_", "DAMPER_TOP_", "DAMPER_ROD_", "SPRING_", "SHAFT_", "TIEROD_", "TOELINK_")


def area(o):
    M = o.matrix_world.to_3x3()
    me = o.data
    me.calc_loop_triangles()
    co = [M @ v.co for v in me.vertices]
    return sum(((co[t.vertices[1]] - co[t.vertices[0]]).cross(co[t.vertices[2]] - co[t.vertices[0]])).length / 2
               for t in me.loop_triangles)


def tri_count(o):
    dg = bpy.context.evaluated_depsgraph_get()
    eo = o.evaluated_get(dg); me = eo.to_mesh(); me.calc_loop_triangles()
    n = len(me.loop_triangles); eo.to_mesh_clear()
    return n


GLASS_MATERIALS = ("canopy_blue", "glass_light")   # ガラス（風防・キャノピー・灯火のレンズ）。捨てない（形は削る。14,800 三角形あり、削らないと D の 6,000 に届かない）


def is_glass(o):
    m = str(o.get("kn5_material", ""))
    return m in GLASS_MATERIALS or "glass" in m


class Info:
    def __init__(s, o):
        s.o = o; s.n = tri_count(o); s.area = area(o)
        s.fixed = o.name.startswith("LIGHT_") or o.get("kn5_material") == "paint"     # 削らない
        s.protected = s.fixed or is_glass(o) or o.name.startswith(("TyreCarcass_", "SteelRim_"))   # 捨てない
        s.tread = o.name.startswith("TreadBlocks_")
        s.interior = bool(o.get("kn5_interior"))

    def drop(s, lod):
        if s.interior:
            return lod != "b"
        if s.protected or lod == "b":
            return False
        return s.tread or s.area < DROP_AREA[lod]


def set_ratio(o, ratio):
    if ratio >= 0.999:
        for n in (MOD, WELD):
            if o.modifiers.get(n):
                o.modifiers.remove(o.modifiers.get(n))
        return
    m = o.modifiers.get(MOD)
    if not m:
        w = o.modifiers.new(WELD, "WELD"); w.merge_threshold = 1e-5; w.mode = "ALL"
        m = o.modifiers.new(MOD, "DECIMATE"); m.decimate_type = "COLLAPSE"; m.use_collapse_triangulate = True
    m.ratio = max(ratio, 0.0001)


def clear_mods():
    for o in bpy.data.objects:
        if o.type == "MESH":
            set_ratio(o, 1.0)


def targets_for(infos, r):
    return [i.n if i.fixed else min(i.n, max(min(i.n, MIN_TRIS), r * i.n)) for i in infos]


def solve_r(infos, want):
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if sum(targets_for(infos, mid)) < want: lo = mid
        else: hi = mid
    return hi


def floor_min_tris(keep):
    """Decimate は頼んだ比より少し多く削ることがある（2026-11-30、依頼 04e で守るガラスが増えて比が下がり、LOD D の風防
    Formed windscreen が下限 12 を頼んで 10 になった）。下限 min(元の数, MIN_TRIS) を割ったメッシュだけ、比を 1.25 倍ずつ上げて戻す。"""
    for i in keep:
        need = min(i.n, MIN_TRIS)
        m = i.o.modifiers.get(MOD)
        for _ in range(20):
            if m is None or m.ratio >= 1.0 or tri_count(i.o) >= need:
                break
            set_ratio(i.o, min(1.0, m.ratio * 1.25))


def make_lod(lod, infos, target):
    """捨てないメッシュの Decimate の比を、三角形の合計が目安 target に入るまで合わせる。残したメッシュの名前の集合を返す。"""
    keep = [i for i in infos if not i.drop(lod)]
    want = float(target)
    actual = None
    for it in range(10):
        r = solve_r(keep, want)
        for i, t in zip(keep, targets_for(keep, r)):
            set_ratio(i.o, t / i.n)
        floor_min_tris(keep)
        actual = sum(tri_count(i.o) for i in keep)
        print("LOD %s iter %d: r=%.5f request=%.0f actual=%d target=%d" % (lod, it, r, want, actual, target), flush=True)
        if abs(actual - target) <= target * 0.03:
            break
        want *= target / max(actual, 1)
    if abs(actual - target) > target * TOL:
        raise SystemExit("LOD %s: %d 三角形（目安 %d ±%d%%）に合わせられない" % (lod, actual, target, TOL * 100))
    return {i.o.name for i in keep}


def weld_rig(root):
    """足まわりの動く部品のメッシュを静止の位置のまま ROOT の子にし、その空と全ての DIR_ を消す（LOD C・D）。"""
    rig = [o for o in bpy.data.objects if o.type == "EMPTY" and o.name.startswith(RIG)]
    for d in rig:
        for o in d.children_recursive:
            if o.type == "MESH":
                mw = o.matrix_world.copy()
                o.parent = root
                o.matrix_parent_inverse.identity()
                o.matrix_world = mw
    bpy.context.view_layer.update()
    for o in list(bpy.data.objects):
        if o.type == "EMPTY" and (o.name.startswith(RIG) or o.name.startswith("DIR_")):
            if any(c.type == "MESH" for c in o.children_recursive):
                raise SystemExit("溶接し残したメッシュがある: %s" % o.name)
            bpy.data.objects.remove(o)


def build_lod(root, kept):
    def keep(c):
        return c.type != "MESH" or c.name in kept
    n = b2k.build(root, keep)
    kn5_axes.reorient(n)
    tris = sum(len(x.indices) // 3 for x in kn5io.walk(n) if x.cls == 2)
    return kn5io.Kn5(5, None, [], b2k.mats, n), tris


def main():
    out = b2k.opt("--out")
    if not out:
        raise SystemExit("--materials and --out are required")
    os.makedirs(out, exist_ok=True)
    b2k.init()
    root = bpy.data.objects.get("ROOT")
    if root is None or root.parent is not None:
        raise SystemExit("ROOT がありません")
    for lod in "bcd":
        if lod == "c":
            weld_rig(root)
        clear_mods()
        infos = [Info(o) for o in bpy.data.objects if o.type == "MESH"]
        kept = make_lod(lod, [i for i in infos if not i.interior], TARGETS[lod])
        target = TARGETS[lod]
        if lod == "b":
            kept |= make_lod(lod, [i for i in infos if i.interior], COCKPIT_B)
            target += COCKPIT_B
        k, tris = build_lod(root, kept)
        if abs(tris - target) > target * TOL:
            raise SystemExit("LOD %s: %d 三角形（目安 %d）" % (lod, tris, target))
        path = os.path.join(out, "%s_lod_%s.kn5" % (CAR, lod))
        kn5io.write(k, path)
        print("WROTE", path, "tris=%d target=%d meshes=%d" % (tris, target, len(kept)), flush=True)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except BaseException:
        traceback.print_exc(); sys.exit(1)
