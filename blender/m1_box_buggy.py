# blender -b --python blender/m1_box_buggy.py -- --out blender/m1_box.blend
# M1 の箱のバギー。足まわり（DIR_ 方式）の仕組みを実機で確かめるための仮の車体と試験棒。Blender: Z 上, +Y 前, +X 右（車の左 = -X）。
# 動く部品はすべてダミー（空）で、メッシュはその子（<名前>_GEO）。ダミーの原点がピボット。
# 本命の部品の棒は「Blender のローカル −X（= kn5 のローカル +X）が向ける先（DIR_）を向く」姿勢で、棒も −X 側に作る。
# 試走 1 本目（2026-11-29）で、AC はダミーの kn5 ローカル +X を DIR_ へ向けると分かった（4 輪とも、左右同じ）。
# 試験棒 PROBE_PX/NX だけは 1 本目と同じ作り（Blender +X が DIR_ を向く。PX の棒は Blender +X = kn5 −X 側、NX は kn5 +X 側）で残し、
# 2 本目でも向く軸を確かめ直す。SPRING はローカル Z（kn5 の Y）がダンパーの軸。
import bpy, sys, os, math
from mathutils import Matrix, Vector
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import spec, hardpoints

argv = sys.argv[sys.argv.index("--") + 1:]
OUT = argv[argv.index("--out") + 1]
S = spec.load(); D = spec.derived(S); TBL = hardpoints.table(S)

BODY_L, BODY_W, BODY_H = S["length"], 0.26, 0.60       # 全長 2.80・幅 0.26・高さ 0.60
# 幅は 0.26（|x| ≤ 0.13）: 駆動軸の内側（|x| 0.15）・アームの内側ピボット（0.22/0.28）・ダンパーの上（0.30）より内側に収め、
# 試走の写真で足まわりを箱が隠さないようにする（2026-11-29 コントローラーの決定。計画の 0.90 より優先）。
# 当たり判定（m1_collider.py・physics の colliders.ini）は 0.90 のまま。後ろの目印の板 ENDPLATE は元から厚さ 0.03。
CLR = S["ground_clearance"]
PLATE_TOP = 1.40                                       # 翼端板の目印の高さ
PROBE_EXTRA = 0.08                                     # 試験棒は腕より 0.08 m 長く、先が球関節の外へ出る
PROBE_STICK = 0.045                                    # 試験棒は腕（STICK）より太くして重ならず見分けられるように
DAMPER_MARGIN = 0.03                                   # ダンパーの 2 本の重なり: 各 = 伸び端の長さ/2 + これ
STICK = 0.025                                          # 棒の太さ
WHEELS = hardpoints.WHEELS

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
WORLD = {}                                             # name -> 世界行列（親の逆行列を毎回引くため自前で持つ）


def place(ob, parent, world):
    """world（Blender の世界行列）に置き、parent の子にする。親の逆行列は単位のまま、matrix_basis に差分を持たせる。"""
    ob.parent = parent
    ob.matrix_parent_inverse = Matrix.Identity(4)
    ob.matrix_basis = (WORLD[parent.name].inverted() if parent else Matrix.Identity(4)) @ world
    WORLD[ob.name] = world


def frame(origin, d, axis="X"):
    """origin に置き、ローカルの axis（X か Z）が方向 d を向く行列。"""
    d = Vector(d).normalized()
    ref = Vector((0, 0, 1)) if axis == "X" else Vector((1, 0, 0))
    if abs(d.dot(ref)) > 0.99: ref = Vector((0, 1, 0))
    if axis == "X":
        x = d; y = ref.cross(x).normalized(); z = x.cross(y)
    else:
        z = d; y = z.cross(ref).normalized(); x = y.cross(z)
    M = Matrix((x, y, z)).transposed().to_4x4()
    M.translation = Vector(origin)
    return M


def empty(name, world, parent, kn5_name=None):
    o = bpy.data.objects.new(name, None)
    scene.collection.objects.link(o)
    o["kn5_name"] = kn5_name or name
    place(o, parent, world)
    return o


def mesh(name, mat, parent, local, shape="box"):
    """parent（ダミー）の子のメッシュ。local は頂点に掛ける変換。kn5 名は <name>。"""
    if shape == "box":
        bpy.ops.mesh.primitive_cube_add(size=1.0)
    else:
        bpy.ops.mesh.primitive_cylinder_add(vertices=24, radius=0.5, depth=1.0)
    o = bpy.context.active_object
    o.name = name
    o.data.transform(local)
    o["kn5_name"] = name; o["kn5_material"] = mat
    o.data.materials.append(bpy.data.materials.get(mat) or bpy.data.materials.new(mat))
    o.modifiers.new("Tri", "TRIANGULATE")   # 円柱の蓋の n 角形対策（タンジェント計算は三角/四角のみ）
    place(o, parent, WORLD[parent.name])
    return o


def stick(name, mat, parent, length, sign=1.0, thick=STICK):
    """ローカル X に沿う棒（sign=-1 は -X 側）。原点が一端。"""
    M = Matrix.Translation((sign * length / 2, 0, 0)) @ Matrix.Diagonal((length, thick, thick, 1))
    return mesh(name + "_GEO", mat, parent, M)


def coil(name, mat, parent, length, radius=hardpoints.SPRING_COIL_R, wire=hardpoints.SPRING_WIRE, turns=8, seg=12):
    """細い角線材の螺旋（ローカル Z に沿って 0〜length）。中の棒が見えるよう中空。1 メッシュ。"""
    n = turns * seg
    vs, fs = [], []
    for i in range(n + 1):
        t = i / n; a = 2 * math.pi * turns * t
        c = Vector((radius * math.cos(a), radius * math.sin(a), wire + (length - 2 * wire) * t))
        rad = Vector((math.cos(a), math.sin(a), 0))
        for dr, dz in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            vs.append(c + rad * (dr * wire / 2) + Vector((0, 0, dz * wire / 2)))
    for i in range(n):
        for k in range(4):
            fs.append((4 * i + k, 4 * i + (k + 1) % 4, 4 * (i + 1) + (k + 1) % 4, 4 * (i + 1) + k))
    fs.append((3, 2, 1, 0)); fs.append((4 * n, 4 * n + 1, 4 * n + 2, 4 * n + 3))
    me = bpy.data.meshes.new(name)
    me.from_pydata([tuple(v) for v in vs], [], fs)
    uv = me.uv_layers.new(name="UVMap")
    for lp in me.loops:
        uv.data[lp.index].uv = [(0, 0), (1, 0), (1, 1), (0, 1)][lp.index % 4]
    o = bpy.data.objects.new(name, me)
    scene.collection.objects.link(o)
    o["kn5_name"] = name; o["kn5_material"] = mat
    me.materials.append(bpy.data.materials.get(mat) or bpy.data.materials.new(mat))
    place(o, parent, WORLD[parent.name])
    return o


root = bpy.data.objects.new("ROOT", None)
scene.collection.objects.link(root)
root["kn5_name"] = "dash_emperor"
WORLD["ROOT"] = Matrix.Identity(4)

# 車体
body = mesh("BODY", "paint", root, Matrix.Translation((0, 0, CLR + BODY_H / 2)) @ Matrix.Diagonal((BODY_W, BODY_L, BODY_H, 1)))
plate_h = PLATE_TOP - (CLR + BODY_H)
plate = mesh("ENDPLATE", "paint", root, Matrix.Translation((0, -BODY_L / 2 + 0.30, CLR + BODY_H + plate_h / 2)) @ Matrix.Diagonal((0.03, 0.50, plate_h, 1)))

R_ALL = {"F": D["r_f"], "R": D["r_r"]}
TW = {"F": S["tyre_width_f"], "R": S["tyre_width_r"]}


def wheel(w):
    h = TBL[w]
    a = w[1]
    cx, cy, cz = hardpoints.wheel_centre(S, w)
    cen = Matrix.Translation((cx, cy, cz))
    # 車輪とアップライト
    wh = empty("WHEEL_" + w, cen, root)
    turn = Matrix.Rotation(math.radians(90), 4, "Y")
    mesh("TYRE_" + w, "tyre", wh, turn @ Matrix.Diagonal((2 * R_ALL[a], 2 * R_ALL[a], TW[a], 1)), "cyl")
    mesh("RIM_" + w, "rim", wh, turn @ Matrix.Diagonal((S["rim_inch"] * 0.0254,) * 2 + (TW[a] + 0.002, 1)), "cyl")
    su = empty("SUSP_" + w, cen, root)
    mesh("SUSP_%s_GEO" % w, "frame_black", su, Matrix.Diagonal((0.06, 0.10, 0.20, 1)))

    def pv(k): return Vector(h[k])
    def mid(a_, b_): return (pv(a_) + pv(b_)) / 2

    def link(name, origin, target, dir_parent, mat, parent=root, scale=1.0, length=None):
        """ダミー <name>_<w>（原点 origin、Blender のローカル −X = kn5 のローカル +X が target を向く）と
        DIR_<name>_<w>（target、dir_parent の子）。棒も −X 側に伸びるので、静止時に AC が向け直しても向きは変わらない。"""
        d = Vector(target) - Vector(origin)
        n = empty(f"{name}_{w}", frame(origin, -d, "X"), parent)
        stick(f"{name}_{w}", mat, n, length if length is not None else d.length * scale, sign=-1.0)
        empty(f"DIR_{name}_{w}", Matrix.Translation(target), dir_parent)
        return n

    # 試験 1: 向く軸。同じ原点・同じ向き（Blender +X が DIR_ を向く。1 本目と同じ）、PX は Blender +X（kn5 −X）側、NX は Blender −X（kn5 +X）側に棒
    o_lo = mid("ARM_LO_IN_F", "ARM_LO_IN_R")
    d = pv("ARM_LO_OUT") - o_lo
    for tag, sign, m in (("PX", 1.0, "probe_red"), ("NX", -1.0, "probe_blue")):
        n = empty(f"PROBE_{tag}_{w}", frame(o_lo, d, "X"), root)
        stick(f"PROBE_{tag}_{w}", m, n, d.length + PROBE_EXTRA, sign, PROBE_STICK)
        empty(f"DIR_PROBE_{tag}_{w}", Matrix.Translation(pv("ARM_LO_OUT")), su)
    # アーム
    link("ARM_UP", mid("ARM_UP_IN_F", "ARM_UP_IN_R"), pv("ARM_UP_OUT"), su, "frame_black")
    lo = link("ARM_LO", o_lo, pv("ARM_LO_OUT"), su, "frame_black")
    # ダンパー。試験 2: 左は連鎖（DIR_DAMPER_TOP と DAMPER_ROD が ARM_LO の子）、右は SUSP の子
    low_parent = lo if w[0] == "L" else su
    top, bot = pv("DAMPER_TOP"), pv("DAMPER_BOT")
    half = max(hardpoints.damper_lengths(S, w)) / 2 + DAMPER_MARGIN   # 伸び端でも 2 本が重なる長さ
    dt = link("DAMPER_TOP", top, bot, low_parent, "damper_yellow", length=half)
    link("DAMPER_ROD", bot, top, root, "chrome", parent=low_parent, length=half)
    # 試験 3: ばね。DAMPER_TOP の子。ローカル Z（kn5 の Y）が上から下の取付への軸。DAMPER_TOP の kn5 +X も同じ軸なので、
    # 親のローカルで見たばねの軸は親の kn5 +X（AC が DAMPER_TOP を下の取付へ向けると、ばねもダンパーの軸に沿う）
    sp = empty("SPRING_" + w, frame(top, bot - top, "Z"), dt)
    L = (bot - top).length
    coil("SPRING_%s_GEO" % w, "chrome", sp, L)
    # ドライブシャフト（車体側が原点、先は SUSP の子の DIR_）
    link("SHAFT", pv("SHAFT_IN"), pv("SHAFT_OUT"), su, "chrome")
    # タイロッド／トーリンク（SUSP 側の外側が原点、先は車体側の DIR_）
    nm = "TIEROD" if a == "F" else "TOELINK"
    link(nm, pv("TIEROD_OUT"), pv("TIEROD_IN"), root, "frame_black", parent=su)


for w in WHEELS:
    wheel(w)

bpy.ops.wm.save_as_mainfile(filepath=OUT)
